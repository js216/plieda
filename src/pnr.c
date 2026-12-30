// SPDX-License-Identifier: GPL-3.0-only
// pnr.c -- Place the unplaced parts of a board and join its open nets
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: pnr [-h hints] [-o out.pcb] [-L lib]... [-g group]... board.pcb
//
// Reads the board source (pcb(5)) with the parts no part statement
// places left unplaced, and the hints (pnrhint(5)); runs pcbcheck on the
// source, and stops on a fault it cannot mend (never the silkscreen's;
// with -g, only one pcbcheck -g of the groups tells);
// places each unplaced part greedily (near its hint's thing, else its
// nets' placed pads), silk left out of it; joins the pieces of each net
// by a tree of connections, each searched on a lattice and tested
// exactly (pnrroute.c); writes the source's bytes and then its part,
// ref, via and track lines to a file beside it, runs pcbcheck on that,
// moves each designator a silk fault names to a spot beside its part and checks
// again, and renames it over the source (or -o) if it passes, silk
// faults aside, else to the name with .fail before .pcb.  All or
// nothing: a part not placed or a connection not made fails the run
// too.  With -g, only the parts of the groups are placed and only their
// nets joined, and the check after leaves out what lies outside them
// and the faults the board had before outside them.

#include "pnr.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#define BUDGET 20000000000L // Search steps of a run, at most.
#define ROUNDS 3 // Runs of the routing, the failed first in the next.
#define PASSES 8 // Passes of a round: the copper joined anew, and again.
#define RIPS 2 // Rip-ups round a pad that failed, at most.
#define RIP_NEAR 1.5 // How far round it the first rips, mm; the next twice.
#define PLACE_STEP 0.05 // The lattice of the places of a part, mm.
#define PLACE_MORE 0.5 // Rings searched past the first that fits, mm.
#define PLACE_FAR 30.0 // The farthest a part is placed from its anchor, mm.
#define INK 0.005 // Inked strokes this far into each other overlap.
#define INK_NEAR 2.0 // Courtyards this far off a ref's window pass, mm.

// ---- Stopping

// The signals that stop a run, its temporary file removed first.
static const int stop_sig[] = { SIGHUP, SIGINT, SIGTERM, SIGXCPU };

// The temporary file being written, or NULL; the runs of pcbcheck
// under way (0: none).
static char *volatile tmp_now;
static volatile pid_t check_now[2];

// Stops the run on signal sig: its runs of pcbcheck stopped, its
// temporary file removed, then as sig would have stopped it.
static void on_stop(int sig)
{
	for (int i = 0; i < 2; i++) {
		if (check_now[i] > 0) {
			(void)kill(check_now[i], SIGTERM);
		}
	}
	if (tmp_now) {
		(void)unlink(tmp_now);
	}
	(void)signal(sig, SIG_DFL);
	(void)raise(sig);
}

// Catches the signals of stop_sig but those ignored.
static void catch_stops(void)
{
	for (size_t i = 0; i < sizeof stop_sig / sizeof *stop_sig; i++) {
		struct sigaction a;

		if (sigaction(stop_sig[i], NULL, &a) == 0 &&
		    a.sa_handler != SIG_IGN) {
			memset(&a, 0, sizeof a);
			a.sa_handler = on_stop;
			(void)sigemptyset(&a.sa_mask);
			(void)sigaction(stop_sig[i], &a, NULL);
		}
	}
}

// Blocks the signals of stop_sig (block) or lets them through again.
static void hold_stops(int block)
{
	sigset_t m;

	(void)sigemptyset(&m);
	for (size_t i = 0; i < sizeof stop_sig / sizeof *stop_sig; i++) {
		(void)sigaddset(&m, stop_sig[i]);
	}
	(void)sigprocmask(block ? SIG_BLOCK : SIG_UNBLOCK, &m, NULL);
}

static void pnr_say(const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	(void)fputs("pnr: ", stderr);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
}

// ---- The hints

static const char *const HINT_WORDS[] = {
	"near", "skip", "first", "chain", "layer", "width", "via", "keepout"
};

// Tells of hint line what it does not do, not a fault.
static void hint_note(const struct pnr *p, int line, const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	(void)fprintf(stderr, "%s:%d: ", p->hints, line);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
}

static void hint_fault(struct pnr *p, int line, const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	(void)fprintf(stderr, "%s:%d: ", p->hints, line);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
	p->failed = 1;
}

// Reads the hint file: its statements, words and lines, not yet
// resolved.  A missing default file is no hints.
static void read_hints(struct pnr *p, int given)
{
	FILE *f = fopen(p->hints, "r");
	char buf[4096];
	int line = 0;

	if (!f) {
		if (given) {
			pcb_die("pnr: %s: cannot read", p->hints);
		}
		return;
	}
	while (fgets(buf, sizeof buf, f)) {
		char *c = strchr(buf, '#');
		char *tok = NULL;
		char *save = NULL;
		struct pnr_hint h;
		size_t k = 0;

		line++;
		if (c) {
			*c = 0;
		}
		memset(&h, 0, sizeof h);
		h.line = line;
		h.layer = -1;
		for (tok = strtok_r(buf, " \t\r\n", &save); tok;
		     tok = strtok_r(NULL, " \t\r\n", &save)) {
			h.w = (char **)pcb_grow((void *)h.w, (size_t)h.n,
						sizeof *h.w);
			h.w[h.n++] = pcb_strdup(tok);
		}
		if (!h.n) {
			continue;
		}
		while (k < sizeof HINT_WORDS / sizeof HINT_WORDS[0] &&
		       strcmp(HINT_WORDS[k], h.w[0]) != 0) {
			k++;
		}
		if (k == sizeof HINT_WORDS / sizeof HINT_WORDS[0]) {
			hint_fault(p, line, "no statement %s (pnrhint(5))",
				   h.w[0]);
		}
		h.kind = (int)k;
		p->h = pcb_grow(p->h, p->nh, sizeof *p->h);
		p->h[p->nh++] = h;
	}
	(void)fclose(f);
}

static long part_named(const struct pcb *b, const char *name)
{
	for (size_t q = 0; q < b->npart; q++) {
		if (!strcmp(b->part[q].name, name)) {
			return (long)q;
		}
	}
	return -1;
}

// Finds pin w (PART.PIN) of the netlist into *k; whether there is one.
static int pin_named(const struct pcb *b, const char *w, struct pnr_pin *k)
{
	const char *dot = strrchr(w, '.');
	char *name = pcb_strdup(w);
	long q = -1;

	if (dot) {
		name[dot - w] = 0;
		q = part_named(b, name);
	}
	free(name);
	for (size_t i = 0; q >= 0 && b->part[q].fp && i < b->part[q].fp->npad;
	     i++) {
		if (!strcmp(b->part[q].fp->pad[i].name, dot + 1)) {
			k->part = (size_t)q;
			k->pad = i;
			k->net = pcb_net_of(b, (size_t)q, i);
			return 1;
		}
	}
	return 0;
}

// The pads pin word w (PART.PIN) names by the symbol's pin name, by the
// part's netlist key pins: their number into *n (each pad once), the
// first into *k.
static void pin_by_name(const struct pcb *b, const char *w, struct pnr_pin *k,
			int *n)
{
	const char *dot = strrchr(w, '.');
	char *name = pcb_strdup(w);
	long q = -1;

	*n = 0;
	if (dot) {
		name[dot - w] = 0;
		q = part_named(b, name);
	}
	if (q >= 0 && b->part[q].pins) {
		char *pins = pcb_strdup(b->part[q].pins);
		char *save = NULL;

		for (char *t = strtok_r(pins, ",", &save); t;
		     t = strtok_r(NULL, ",", &save)) {
			char *colon = strrchr(t, ':');
			char *pin = NULL;
			struct pnr_pin x;

			if (!colon) {
				continue;
			}
			*colon = 0;
			if (strcmp(t, dot + 1) != 0) {
				continue;
			}
			pin = pcb_alloc(strlen(name) + strlen(colon + 1) + 2);
			(void)sprintf(pin, "%s.%s", name, colon + 1);
			if (pin_named(b, pin, &x) && (!*n || x.pad != k->pad)) {
				if (!*n) {
					*k = x;
				}
				++*n;
			}
			free(pin);
		}
		free(pins);
	}
	free(name);
}

// Resolves pin word w of hint h, by the pin's number or name; whether it
// is one pin of the netlist.
static int pin_word(struct pnr *p, struct pnr_hint *h, const char *w,
		    struct pnr_pin *k)
{
	struct pnr_pin x;
	int num = pin_named(&p->b, w, k);
	int n = 0;

	pin_by_name(&p->b, w, &x, &n);
	if (n > 1 || (num && n && x.pad != k->pad)) {
		hint_fault(p, h->line, "%s: pin %s names more than one pad",
			   h->w[0], w);
		return 0;
	}
	if (num || n) {
		if (!num) {
			*k = x;
		}
		return 1;
	}
	hint_fault(p, h->line, "%s: no pin %s of the netlist", h->w[0], w);
	return 0;
}

static int add_pin(struct pnr *p, struct pnr_hint *h, const char *w)
{
	struct pnr_pin k;

	if (!pin_word(p, h, w, &k)) {
		return 0;
	}
	h->pin = pcb_grow(h->pin, h->npin, sizeof *h->pin);
	h->pin[h->npin++] = k;
	return 1;
}

static int way_word(const char *w)
{
	static const char *const ways[] = { "right", "up", "left", "down" };

	for (int i = 0; i < 4; i++) {
		if (!strcmp(w, ways[i])) {
			return i;
		}
	}
	return -1;
}

static int layer_word(const struct pcb *b, const char *w)
{
	for (size_t l = 0; l < b->nlayer; l++) {
		if (!strcmp(pcb_layer_name(b, (int)l), w)) {
			return (int)l;
		}
	}
	return -1;
}

static int num_word(const char *w, double *v)
{
	char *end = NULL;

	*v = strtod(w, &end);
	return end != w && !*end && isfinite(*v);
}

// Whether the pins of h are all of one net.
static int one_net(struct pnr *p, struct pnr_hint *h)
{
	for (size_t i = 1; i < h->npin; i++) {
		if (h->pin[i].net != h->pin[0].net) {
			hint_fault(p, h->line, "%s: pins of two nets", h->w[0]);
			return 0;
		}
	}
	if (h->npin && h->pin[0].net < 0) {
		hint_fault(p, h->line, "%s: a pin of no net", h->w[0]);
		return 0;
	}
	return 1;
}

// Resolves the hints against the board read.
static void resolve(struct pnr *p)
{
	for (size_t i = 0; i < p->nh; i++) {
		struct pnr_hint *h = &p->h[i];
		int bad = 0;

		switch (h->kind) {
		case H_NEAR: {
			long q = h->n >= 3 ? part_named(&p->b, h->w[1]) : -1;
			long t = h->n >= 3 ? part_named(&p->b, h->w[2]) : -1;
			int k = 3;

			h->way = -1;
			if (q < 0) {
				hint_fault(p, h->line, "near: no part %s",
					   h->n >= 2 ? h->w[1] : "");
				break;
			}
			h->part = (size_t)q;
			if (t >= 0) {
				h->thing = (size_t)t;
			} else {
				struct pnr_pin pin;

				if (!pin_word(p, h, h->w[2], &pin)) {
					break;
				}
				h->thing_pin = 1;
				h->pin = pcb_grow(h->pin, h->npin,
						  sizeof *h->pin);
				h->pin[h->npin++] = pin;
			}
			h->rot = -1;
			while (k < h->n && !bad) {
				double v = 0;

				if (way_word(h->w[k]) >= 0) {
					h->way = way_word(h->w[k++]);
				} else if (!strcmp(h->w[k], "bottom")) {
					h->bottom = 1;
					k++;
				} else if (!strcmp(h->w[k], "rot") &&
					   k + 1 < h->n &&
					   num_word(h->w[k + 1], &v) &&
					   (v == 0 || v == 90 || v == 180 ||
					    v == 270)) {
					h->rot = (int)v;
					k += 2;
				} else if (num_word(h->w[k], &v) && v >= 0) {
					h->gap = v;
					k++;
				} else {
					bad = 1;
				}
			}
			break;
		}
		case H_SKIP:
			bad = h->n < 2;
			for (int k = 1; k < h->n && !bad; k++) {
				bad = !add_pin(p, h, h->w[k]);
			}
			break;
		case H_FIRST:
		case H_CHAIN:
			bad = h->kind == H_FIRST ? h->n != 3 : h->n < 3;
			for (int k = 1; k < h->n && !bad; k++) {
				bad = !add_pin(p, h, h->w[k]);
			}
			bad = bad || !one_net(p, h);
			break;
		case H_LAYER:
			bad = h->n != 4 ||
			      (h->layer = layer_word(&p->b, h->w[1])) < 0 ||
			      !add_pin(p, h, h->w[2]) ||
			      !add_pin(p, h, h->w[3]) || !one_net(p, h);
			break;
		case H_WIDTH:
			bad = h->n != 4 || !add_pin(p, h, h->w[1]) ||
			      !add_pin(p, h, h->w[2]) || !one_net(p, h) ||
			      !num_word(h->w[3], &h->width) || !(h->width > 0);
			break;
		case H_VIA:
			h->way = -1;
			bad = h->n < 2 || h->n > 3 || !add_pin(p, h, h->w[1]) ||
			      (h->n == 3 && (h->way = way_word(h->w[2])) < 0);
			break;
		case H_KEEPOUT:
			bad = h->n < 6;
			if (!bad && strcmp(h->w[1], "all") != 0) {
				bad = (h->layer = layer_word(&p->b, h->w[1])) <
				      0;
			}
			for (int k = 0; k < 4 && !bad; k++) {
				bad = !num_word(h->w[2 + k], &h->box[k]);
			}
			if (!bad) {
				double t;

				if (h->box[0] > h->box[2]) {
					t = h->box[0];
					h->box[0] = h->box[2];
					h->box[2] = t;
				}
				if (h->box[1] > h->box[3]) {
					t = h->box[1];
					h->box[1] = h->box[3];
					h->box[3] = t;
				}
			}
			for (int k = 6; k < h->n && !bad; k++) {
				bad = !add_pin(p, h, h->w[k]);
			}
			break;
		default:
			break;
		}
		if (bad) {
			hint_fault(p, h->line, "%s: malformed (pnrhint(5))",
				   h->w[0]);
		}
	}
	// Two chains, or a first and a chain, of one net, either way round:
	// the later line is the fault.
	for (size_t i = 0; i < p->nh; i++) {
		for (size_t j = 0; j < i; j++) {
			const struct pnr_hint *a = &p->h[i];
			const struct pnr_hint *c = &p->h[j];
			int ka = a->kind;
			int kc = c->kind;

			if (a->npin && c->npin &&
			    a->pin[0].net == c->pin[0].net &&
			    (ka == H_CHAIN || ka == H_FIRST) &&
			    (kc == H_CHAIN || kc == H_FIRST) &&
			    (ka == H_CHAIN || kc == H_CHAIN)) {
				hint_fault(p, a->line,
					   "%s: the net of %s is in the %s "
					   "at line %d; a chained net takes no "
					   "other chain or first",
					   a->w[0], a->w[1], c->w[0], c->line);
			}
		}
	}
}

int pnr_hint_keeps(const struct pnr *p, size_t i, int n, int l, double x,
		   double y, double r)
{
	const struct pnr_hint *h = &p->h[i];

	if (h->kind != H_KEEPOUT ||
	    (h->layer >= 0 && l >= 0 && h->layer != l) || x < h->box[0] - r ||
	    x > h->box[2] + r || y < h->box[1] - r || y > h->box[3] + r) {
		return 0;
	}
	for (size_t k = 0; k < h->npin; k++) {
		if (h->pin[k].net == n) {
			return 0;
		}
	}
	return 1;
}

// ---- pcbcheck

// A run of pcbcheck under way: its process, the read end of its
// stdout and stderr, the lines read and the bytes of a line not yet
// ended.
struct check_run {
	pid_t pid;
	int slot; // Its place in check_now.
	int fd;
	char **out;
	size_t n;
	char *part;
	size_t npart, cap;
};

// Starts pcbcheck -k on file, with scoped -g of each group, into r.
static void check_start(const struct pnr *p, const char *file, int scoped,
			struct check_run *r)
{
	int fd[2];
	char **argv = NULL;
	size_t n = 0;
	char *path = NULL;
	const char *slash = strrchr(p->self, '/');

	if (slash) {
		size_t len = (size_t)(slash - p->self) + sizeof "/pcbcheck";

		path = pcb_alloc(len);
		(void)snprintf(path, len, "%.*s/pcbcheck",
			       (int)(slash - p->self), p->self);
		if (access(path, X_OK) != 0) {
			free(path);
			path = NULL;
		}
	}
	argv = (char **)pcb_alloc((2 * p->nlib + 2 * p->ngroup + 4) *
				  sizeof *argv);
	argv[n++] = path ? path : pcb_strdup("pcbcheck");
	argv[n++] = pcb_strdup("-k");
	for (size_t i = 0; i < p->nlib; i++) {
		argv[n++] = pcb_strdup("-L");
		argv[n++] = pcb_strdup(p->lib[i]);
	}
	for (size_t i = 0; scoped && i < p->ngroup; i++) {
		argv[n++] = pcb_strdup("-g");
		argv[n++] = pcb_strdup(p->group[i]);
	}
	argv[n++] = pcb_strdup(file);
	argv[n] = NULL;
	if (pipe(fd) != 0) {
		pcb_die("pnr: pipe: %s", strerror(errno));
	}
	(void)fflush(stdout);
	(void)fflush(stderr);
	memset(r, 0, sizeof *r);
	hold_stops(1);
	r->pid = fork();
	if (r->pid < 0) {
		pcb_die("pnr: fork: %s", strerror(errno));
	}
	if (r->pid == 0) {
		for (size_t i = 0; i < sizeof stop_sig / sizeof *stop_sig;
		     i++) {
			struct sigaction a;

			if (sigaction(stop_sig[i], NULL, &a) == 0 &&
			    a.sa_handler == on_stop) {
				(void)signal(stop_sig[i], SIG_DFL);
			}
		}
		hold_stops(0);
		(void)dup2(fd[1], 1);
		(void)dup2(fd[1], 2);
		(void)close(fd[0]);
		(void)close(fd[1]);
		(void)execvp(argv[0], argv);
		(void)fprintf(stderr, "source pnr: cannot run %s\n", argv[0]);
		_exit(127);
	}
	r->slot = check_now[0] ? 1 : 0;
	check_now[r->slot] = r->pid;
	hold_stops(0);
	(void)close(fd[1]);
	r->fd = fd[0];
	for (size_t i = 0; argv[i]; i++) {
		free(argv[i]);
	}
	free((void *)argv);
}

// Ends the line of r read so far: to its first NUL, less the newlines
// and returns that end it.
static void check_line(struct check_run *r)
{
	size_t m = strnlen(r->part, r->npart);
	char *l = pcb_alloc(m + 1);

	memcpy(l, r->part, m);
	while (m && (l[m - 1] == '\n' || l[m - 1] == '\r')) {
		m--;
	}
	l[m] = 0;
	r->out = (char **)pcb_grow((void *)r->out, r->n, sizeof *r->out);
	r->out[r->n++] = l;
	r->npart = 0;
}

// Reads what the runs r (n of them) write until each has ended its
// output, together, so that neither waits on the other.
static void check_read(struct check_run *r, size_t n)
{
	struct pollfd pf[2];
	size_t open = n;

	if (n > 2) {
		pcb_die("pnr: %zu checks at once", n);
	}
	while (open) {
		size_t m = 0;

		for (size_t i = 0; i < n; i++) {
			if (r[i].fd >= 0) {
				pf[m].fd = r[i].fd;
				pf[m].events = POLLIN;
				pf[m++].revents = 0;
			}
		}
		if (poll(pf, (nfds_t)m, -1) < 0) {
			if (errno == EINTR) {
				continue;
			}
			pcb_die("pnr: poll: %s", strerror(errno));
		}
		for (size_t i = 0; i < n; i++) {
			char buf[4096];
			ssize_t got = 0;
			int ready = 0;

			for (size_t k = 0; k < m && r[i].fd >= 0; k++) {
				ready |= pf[k].fd == r[i].fd &&
					 pf[k].revents != 0;
			}
			if (!ready) {
				continue;
			}
			got = read(r[i].fd, buf, sizeof buf);
			if (got < 0 && errno == EINTR) {
				continue;
			}
			if (got <= 0) {
				if (r[i].npart) {
					check_line(&r[i]);
				}
				(void)close(r[i].fd);
				r[i].fd = -1;
				open--;
				continue;
			}
			for (ssize_t k = 0; k < got; k++) {
				if (r[i].npart + 1 >= r[i].cap) {
					r[i].cap = 2 * r[i].cap + 256;
					r[i].part =
						realloc(r[i].part, r[i].cap);
					if (!r[i].part) {
						pcb_die("pnr: out of memory");
					}
				}
				r[i].part[r[i].npart++] = buf[k];
				if (buf[k] == '\n') {
					check_line(&r[i]);
				}
			}
		}
	}
}

// Waits for run r: its lines into *out (their number returned), its
// exit status into *st (-1 if it did not exit).
static size_t check_end(struct check_run *r, char ***out, int *st)
{
	int ws = 0;

	(void)waitpid(r->pid, &ws, 0);
	check_now[r->slot] = 0;
	*st = WIFEXITED(ws) ? WEXITSTATUS(ws) : -1;
	free(r->part);
	*out = r->out;
	return r->n;
}

// Runs pcbcheck -k on file, with scoped -g of each group, its lines
// into *out (their number returned), stdout and stderr; its exit status
// into *st (-1 if it did not exit).
static size_t check(const struct pnr *p, const char *file, int scoped,
		    char ***out, int *st)
{
	struct check_run r;

	check_start(p, file, scoped, &r);
	check_read(&r, 1);
	return check_end(&r, out, st);
}

// Whether line is a fault (not a note, a warning or a length).
static int is_fault(const char *line)
{
	return strncmp(line, "note ", 5) != 0 &&
	       strncmp(line, "warning ", 8) != 0 &&
	       strncmp(line, "length ", 7) != 0;
}

// Whether line is a fault of the silkscreen, which never stops pnr.
static int is_silk(const char *line)
{
	return !strncmp(line, "silk ", 5);
}

// A fault line less its kind and file name: from its line number.
static const char *after_file(const char *line, const char *file)
{
	const char *s = strchr(line, ' ');
	size_t n = strlen(file);

	s = s ? s + 1 : line;
	if (!strncmp(s, file, n) && s[n] == ':') {
		return s + n;
	}
	return s;
}

static void free_lines(char **l, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(l[i]);
	}
	free((void *)l);
}

// With -g, notes which piece of copper each placed pad outside the
// groups is in before the run (p->was).
static void was_joined(struct pnr *p)
{
	const struct pcb *b = &p->b;

	pnr_begin(p);
	p->was = pcb_alloc((b->nnet + 1) * sizeof *p->was);
	for (size_t n = 0; n < b->nnet; n++) {
		const struct pcb_net *t = &b->net[n];

		p->was[n] = pcb_alloc((t->nend + 1) * sizeof **p->was);
		for (size_t j = 0; j < t->nend; j++) {
			const struct pcb_end *e = &t->end[j];
			size_t i = p->cu.padbase[e->part] + e->pad;

			p->was[n][j] = SIZE_MAX;
			if (b->part[e->part].placed && !p->partin[e->part]) {
				p->was[n][j] = pnr_find(p, p->piece[i]);
			}
		}
	}
}

// With -g, marks each net with a connection of the run left unmade
// (p->left).
static void left_conns(struct pnr *p)
{
	size_t nc = 0;
	struct pnr_conn *cs = NULL;

	p->left = pcb_alloc(p->b.nnet + 1);
	memset(p->left, 0, p->b.nnet + 1);
	pnr_begin(p);
	cs = pnr_conns(p, &nc);
	for (size_t i = 0; i < nc; i++) {
		p->left[cs[i].net] = 1;
	}
	free(cs);
}

// Whether fault line of file is the run's to answer for: not one of
// the silkscreen; with -g, not a part not placed outside the groups,
// nor a net in pieces or a decoupling capacitor too far whose pad named
// first is of a net with no pin in them, nor a net in pieces with no
// connection of the run left unmade (pnr_conns); else every fault.
static int is_ours(const struct pnr *p, const char *line, const char *file)
{
	int unplaced = !strncmp(line, "unplaced ", 9);
	const char *s = NULL;
	char *name = NULL;
	size_t n = 0;
	int ours = 1;

	if (!is_fault(line) || is_silk(line)) {
		return 0;
	}
	if (!p->partin || (!unplaced && strncmp(line, "pieces ", 7) != 0 &&
			   strncmp(line, "decap ", 6) != 0)) {
		return 1;
	}
	s = strstr(after_file(line, file), ": ");
	if (!s || (!unplaced && strncmp(s + 2, "pad ", 4) != 0)) {
		return 1;
	}
	s += unplaced ? 2 : 6;
	n = strcspn(s, " ");
	name = pcb_alloc(n + 1);
	memcpy(name, s, n);
	name[n] = 0;
	if (unplaced) {
		long q = part_named(&p->b, name);

		ours = q < 0 || p->partin[q];
	} else {
		struct pnr_pin k;

		ours = !pin_named(&p->b, name, &k) || k.net < 0 ||
		       (p->netin[k.net] && (strncmp(line, "pieces ", 7) != 0 ||
					    !p->left || p->left[k.net]));
	}
	free(name);
	return ours;
}

// Whether fault lines a of file fa and c of file fc are one fault: of
// one kind, with the same words from the line number on (with near,
// the words before the place, " at X Y", only).
static int same_fault(const char *a, const char *fa, const char *c,
		      const char *fc, int near)
{
	const char *ra = after_file(a, fa);
	const char *rc = after_file(c, fc);
	const char *pa = near ? strstr(ra, " at ") : NULL;
	const char *pc = near ? strstr(rc, " at ") : NULL;
	size_t ka = strcspn(a, " ");

	if (ka != strcspn(c, " ") || strncmp(a, c, ka) != 0) {
		return 0;
	}
	for (const char *s = pa; s; s = strstr(s + 1, " at ")) {
		pa = s;
	}
	for (const char *s = pc; s; s = strstr(s + 1, " at ")) {
		pc = s;
	}
	if (pa && pc) {
		size_t na = (size_t)(pa - ra);

		return na == (size_t)(pc - rc) && !strncmp(ra, rc, na);
	}
	return !strcmp(ra, rc);
}

// Whether fault line of file is one the board had before that lies
// outside the groups (p->stand).
static int is_standing(const struct pnr *p, const char *line, const char *file)
{
	for (size_t k = 0; is_fault(line) && k < p->nstand; k++) {
		if (same_fault(line, file, p->stand[k], p->src, 0)) {
			return 1;
		}
	}
	return 0;
}

static int by_str(const void *lhs, const void *rhs)
{
	const char *const *a = lhs;
	const char *const *c = rhs;

	return strcmp(*a, *c);
}

// Of the check before of the source (before, nb), prints each fault
// that stops the run and returns how many: of a kind pnr cannot mend
// (not unplaced, pieces, decap or silk), and with -g a fault of the
// source or one the check of the groups (in, ni; NULL if it did not
// judge) tells; the rest of those kinds go into p->stand, and with -g
// each silk fault, less its kind and file name, into p->silk0, sorted.
static size_t stops(struct pnr *p, char **before, size_t nb, char **in,
		    size_t ni)
{
	size_t n = 0;

	for (size_t k = 0; k < nb; k++) {
		const char *l = before[k];
		int stop = !p->ngroup || !in || !strncmp(l, "source ", 7);

		if (p->partin && is_silk(l)) {
			p->silk0 = (const char **)pcb_grow(
				(void *)p->silk0, p->nsilk0, sizeof *p->silk0);
			p->silk0[p->nsilk0++] = after_file(l, p->src);
		}
		if (!is_fault(l) || !strncmp(l, "unplaced ", 9) ||
		    !strncmp(l, "pieces ", 7) || !strncmp(l, "decap ", 6) ||
		    is_silk(l)) {
			continue;
		}
		for (size_t i = 0; !stop && i < ni; i++) {
			stop = same_fault(l, p->src, in[i], p->src, 1);
		}
		if (stop) {
			printf("%s\n", strchr(l, ' ') ? strchr(l, ' ') + 1 : l);
			n++;
		} else {
			p->stand = (const char **)pcb_grow(
				(void *)p->stand, p->nstand, sizeof *p->stand);
			p->stand[p->nstand++] = l;
		}
	}
	if (p->nsilk0) {
		qsort((void *)p->silk0, p->nsilk0, sizeof *p->silk0, by_str);
	}
	return n;
}

// Marks the parts of the groups of -g and the nets with a pin of one;
// whether each group has a part.
static int scope(struct pnr *p)
{
	const struct pcb *b = &p->b;
	int ok = 1;

	if (!p->ngroup) {
		return 1;
	}
	p->partin = pcb_alloc(b->npart + 1);
	p->netin = pcb_alloc(b->nnet + 1);
	memset(p->partin, 0, b->npart + 1);
	memset(p->netin, 0, b->nnet + 1);
	for (size_t g = 0; g < p->ngroup; g++) {
		int any = 0;

		for (size_t q = 0; q < b->npart; q++) {
			if (pcb_in_group(b->part[q].name, p->group[g])) {
				p->partin[q] = 1;
				any = 1;
			}
		}
		if (!any) {
			pnr_say("%s: no part of the netlist in group %s",
				p->src, p->group[g]);
			ok = 0;
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0;
		     p->partin[q] && b->part[q].fp && k < b->part[q].fp->npad;
		     k++) {
			int t = pcb_net_of(b, q, k);

			if (t >= 0) {
				p->netin[t] = 1;
			}
		}
	}
	return ok;
}

// ---- Placing

// The point of the courtyard's middle of placed part q.
static void court_mid(const struct pcb_part *q, double m[2])
{
	double c[4];

	pcb_court(q, c);
	m[0] = (c[0] + c[2]) / 2;
	m[1] = (c[1] + c[3]) / 2;
}

// The cost of part q where it stands: over its pads, the distance to
// the nearest placed pad of their net on another part, and from the
// thing of its near hint h.
static double place_cost(const struct pnr *p, size_t q,
			 const struct pnr_hint *h)
{
	const struct pcb *b = &p->b;
	const struct pcb_part *pt = &b->part[q];
	double cost = 0;

	for (size_t k = 0; k < pt->fp->npad; k++) {
		int n = pcb_net_of(b, q, k);
		struct pcb_spot s;
		double best = HUGE_VAL;

		if (n < 0) {
			continue;
		}
		pcb_spot(b, pt, k, &s);
		for (size_t j = 0; j < b->net[n].nend; j++) {
			const struct pcb_end *e = &b->net[n].end[j];
			struct pcb_spot o;

			if (e->part == q || !b->part[e->part].placed) {
				continue;
			}
			pcb_spot(b, &b->part[e->part], e->pad, &o);
			best = fmin(best, hypot(o.x - s.x, o.y - s.y));
		}
		cost += best < HUGE_VAL ? best : 0;
	}
	if (h && h->thing_pin) {
		struct pcb_spot o;
		double best = HUGE_VAL;

		pcb_spot(b, &b->part[h->pin[0].part], h->pin[0].pad, &o);
		for (size_t k = 0; k < pt->fp->npad; k++) {
			struct pcb_spot s;

			pcb_spot(b, pt, k, &s);
			best = fmin(best,
				    hypot(o.x - s.x, o.y - s.y) +
					    (pcb_net_of(b, q, k) ==
							     h->pin[0].net ?
						     0 :
						     1000));
		}
		cost += best;
	} else if (h) {
		double m[2];
		double t[2];

		court_mid(pt, m);
		court_mid(&b->part[h->thing], t);
		cost += hypot(m[0] - t[0], m[1] - t[1]);
	}
	return cost;
}

// The pins part q shares with placed parts.
static size_t shared(const struct pcb *b, size_t q)
{
	size_t n = 0;

	for (size_t k = 0; b->part[q].fp && k < b->part[q].fp->npad; k++) {
		int t = pcb_net_of(b, q, k);

		for (size_t j = 0; t >= 0 && j < b->net[t].nend; j++) {
			n += b->part[b->net[t].end[j].part].placed != 0;
		}
	}
	return n;
}

// The near hint of part q, or NULL.
static const struct pnr_hint *near_of(const struct pnr *p, size_t q)
{
	for (size_t i = 0; i < p->nh; i++) {
		if (p->h[i].kind == H_NEAR && p->h[i].part == q &&
		    p->h[i].n >= 3) {
			return &p->h[i];
		}
	}
	return NULL;
}

// The anchor of part q: its hint's thing, else the middle of the placed
// pads of its nets, else the board's.
static void anchor(const struct pnr *p, size_t q, const struct pnr_hint *h,
		   double a[2])
{
	const struct pcb *b = &p->b;
	size_t n = 0;

	a[0] = (b->board[0] + b->board[2]) / 2;
	a[1] = (b->board[1] + b->board[3]) / 2;
	if (h && h->thing_pin) {
		struct pcb_spot s;

		pcb_spot(b, &b->part[h->pin[0].part], h->pin[0].pad, &s);
		a[0] = s.x;
		a[1] = s.y;
		return;
	}
	if (h) {
		court_mid(&b->part[h->thing], a);
		return;
	}
	for (size_t k = 0; k < b->part[q].fp->npad; k++) {
		int t = pcb_net_of(b, q, k);

		for (size_t j = 0; t >= 0 && j < b->net[t].nend; j++) {
			const struct pcb_end *e = &b->net[t].end[j];
			struct pcb_spot s;

			if (e->part == q || !b->part[e->part].placed) {
				continue;
			}
			pcb_spot(b, &b->part[e->part], e->pad, &s);
			a[0] = n ? a[0] + s.x : s.x;
			a[1] = n ? a[1] + s.y : s.y;
			n++;
		}
	}
	if (n) {
		a[0] /= (double)n;
		a[1] /= (double)n;
	}
}

// Whether point (x, y) is on side way of the thing of hint h, gap off.
static int on_way(const struct pnr *p, const struct pnr_hint *h, double x,
		  double y)
{
	double c[4];

	if (!h || h->way < 0) {
		return 1;
	}
	if (h->thing_pin) {
		struct pcb_spot s;

		pcb_spot(&p->b, &p->b.part[h->pin[0].part], h->pin[0].pad, &s);
		pcb_spot_box(&s, c);
	} else {
		pcb_court(&p->b.part[h->thing], c);
	}
	switch (h->way) {
	case 0:
		return x >= c[2] + h->gap;
	case 1:
		return y >= c[3] + h->gap;
	case 2:
		return x <= c[0] - h->gap;
	default:
		return y <= c[1] - h->gap;
	}
}

// Places part q: the legal spot of least cost in the rings out from its
// anchor, searched to PLACE_MORE past the first ring that holds one.
static int place_one(struct pnr *p, size_t q)
{
	struct pcb *b = &p->b;
	struct pcb_part *pt = &b->part[q];
	const struct pnr_hint *h = near_of(p, q);
	double a[2];
	double best = HUGE_VAL;
	double bx = 0;
	double by = 0;
	int brot = 0;
	long found = -1;
	long rings = (long)(PLACE_FAR / PLACE_STEP);

	anchor(p, q, h, a);
	a[0] = round(a[0] / PLACE_STEP) * PLACE_STEP;
	a[1] = round(a[1] / PLACE_STEP) * PLACE_STEP;
	pt->bottom = h ? h->bottom : 0;
	pnr_reach(p, q);
	pt->placed = 1;
	pt->line = ++p->lines;
	for (long r = 0; r <= rings; r++) {
		if (found >= 0 &&
		    (double)(r - found) * PLACE_STEP > PLACE_MORE) {
			break;
		}
		for (long k = 0; k < (r ? 8 * r : 1); k++) {
			long side = r ? k / (2 * r) : 0;
			long t = r ? (k % (2 * r)) - r : 0;
			long i = side == 0 ? r :
				 side == 1 ? -t :
				 side == 2 ? -r :
					     t;
			long j = side == 0 ? t :
				 side == 1 ? r :
				 side == 2 ? -t :
					     -r;
			double x = a[0] + ((double)i * PLACE_STEP);
			double y = a[1] + ((double)j * PLACE_STEP);

			for (int rot = 0; rot < 360; rot += 90) {
				double c = 0;
				double m[2];

				if (h && h->rot >= 0 && rot != h->rot) {
					continue;
				}
				pt->x = round(x / 0.001) * 0.001;
				pt->y = round(y / 0.001) * 0.001;
				pt->rot = rot;
				court_mid(pt, m);
				if (!on_way(p, h, m[0], m[1]) ||
				    !pnr_part_fits(p, q)) {
					continue;
				}
				c = place_cost(p, q, h);
				if (c < best - 1e-9) {
					best = c;
					bx = pt->x;
					by = pt->y;
					brot = rot;
					found = found < 0 ? r : found;
				}
			}
		}
	}
	free((void *)p->reach);
	p->reach = NULL;
	if (found < 0) {
		pt->placed = 0;
		pt->line = 0;
		return 0;
	}
	pt->x = bx;
	pt->y = by;
	pt->rot = brot;
	return 1;
}

static int by_place(const struct pnr *p, size_t a, size_t c)
{
	const struct pnr_hint *ha = near_of(p, a);
	const struct pnr_hint *hc = near_of(p, c);
	size_t sa = 0;
	size_t sc = 0;

	if ((ha != NULL) != (hc != NULL)) {
		return ha ? -1 : 1;
	}
	if (ha) {
		return ha->line - hc->line;
	}
	sa = shared(&p->b, a);
	sc = shared(&p->b, c);
	if (sa != sc) {
		return sa > sc ? -1 : 1;
	}
	return (p->b.part[a].seq > p->b.part[c].seq) -
	       (p->b.part[a].seq < p->b.part[c].seq);
}

// The part of the thing of part q's near hint, or npart if none.
static size_t near_part(const struct pnr *p, size_t q)
{
	const struct pnr_hint *h = near_of(p, q);

	if (!h) {
		return p->b.npart;
	}
	return h->thing_pin ? h->pin[0].part : h->thing;
}

// Whether part q is one to place still.
static int to_place(const struct pnr *p, size_t q)
{
	const struct pcb_part *pt = &p->b.part[q];

	return !pt->placed && pt->fp && pt->line >= 0 &&
	       (!p->partin || p->partin[q]);
}

// Places each part to place, in turn: those near a thing first, in hint
// order; then by pins shared with placed parts; then netlist order.  A
// part near a thing not placed waits for it; one whose thing is not
// to be placed, or waits for it in a ring, is a fault.
static void place(struct pnr *p)
{
	struct pcb *b = &p->b;

	for (;;) {
		size_t q = b->npart;
		int waits = 0;

		for (size_t i = 0; i < b->npart; i++) {
			size_t t = 0;

			if (!to_place(p, i)) {
				continue;
			}
			t = near_part(p, i);
			if (t < b->npart && !b->part[t].placed) {
				if (t != i && to_place(p, t)) {
					waits = 1;
					continue;
				}
				hint_fault(p, near_of(p, i)->line,
					   "near: %s is not placed, and %s "
					   "near it not placed",
					   b->part[t].name, b->part[i].name);
				b->part[i].line = -1; // Tried.
				continue;
			}
			if (q == b->npart || by_place(p, i, q) < 0) {
				q = i;
			}
		}
		if (q == b->npart && waits) {
			// Parts that wait for each other.
			for (size_t i = 0; i < b->npart; i++) {
				size_t t = to_place(p, i) ? near_part(p, i) :
							    b->npart;

				if (t < b->npart && !b->part[t].placed) {
					hint_fault(p, near_of(p, i)->line,
						   "near: %s and the parts "
						   "near it wait for each "
						   "other; %s not placed",
						   b->part[t].name,
						   b->part[i].name);
					b->part[i].line = -1;
				}
			}
			continue;
		}
		if (q == b->npart) {
			break;
		}
		pnr_begin(p);
		if (place_one(p, q)) {
			p->placed = pcb_grow(p->placed, p->nplaced,
					     sizeof *p->placed);
			p->placed[p->nplaced++] = q;
		} else {
			pnr_say("%s: no place", b->part[q].name);
			b->part[q].line = -1; // Tried.
			p->failed = 1;
		}
	}
	for (size_t i = 0; i < b->npart; i++) {
		if (b->part[i].line < 0) {
			b->part[i].line = 0;
		}
	}
}

// ---- Routing

// Takes back pnr's copper: the board's own tracks and vias alone.
static void unroute(struct pnr *p)
{
	struct pcb *b = &p->b;

	for (size_t i = p->ntrack0; i < b->ntrack; i++) {
		free(b->track_[i].xy);
	}
	b->ntrack = p->ntrack0;
	b->nvia = p->nvia0;
}

// The pad of the piece connection c is to join nearest its pad, or
// SIZE_MAX.
static size_t target_pad(const struct pnr *p, const struct pnr_conn *c)
{
	double best = HUGE_VAL;
	size_t to = c->to;

	for (size_t k = 0; c->to == SIZE_MAX && k < p->nit; k++) {
		double at[2];
		double d = 0;

		if (p->it[k].kind != PCB_PAD || p->it[k].net != c->net ||
		    pnr_find(p, p->piece[k]) != pnr_find(p, c->c)) {
			continue;
		}
		d = pcb_gap(&p->it[k], &p->it[c->from], at);
		if (d < best) {
			best = d;
			to = k;
		}
	}
	return to;
}

// Whether point (x, y) on layer l of net n lies on a track or via of a
// way gone, in its copper (where a way joining it may end), and in no
// pad.
static int on_gone(const struct pnr *p, const uint8_t *gone, int n, int l,
		   double x, double y)
{
	const struct pcb *b = &p->b;
	size_t at = 0;
	int on = 0;

	for (size_t i = p->ntrack0; i < b->ntrack && !on; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t k = 0;
		     t->net == n && t->layer == l &&
		     gone[p->tway[i - p->ntrack0]] && !on && k + 1 < t->n;
		     k++) {
			double a[2];

			on = pcb_seg_dist((const double[2]){ x, y },
					  &t->xy[2 * k], &t->xy[(2 * k) + 2],
					  a) <= (t->w / 2) + PCB_TOUCH;
		}
	}
	for (size_t i = p->nvia0; i < b->nvia && !on; i++) {
		on = b->via[i].net == n && gone[p->vway[i - p->nvia0]] &&
		     hypot(b->via[i].x - x, b->via[i].y - y) <=
			     (b->via[i].dia / 2) + PCB_TOUCH;
	}
	return on && !pcb_pad_at(&p->cu, n, l, x, y, &at);
}

// Marks gone each way that starts or ends on a way gone, in no pad,
// which would hang without it; whether any.
static int rip_hung(const struct pnr *p, uint8_t *gone)
{
	const struct pcb *b = &p->b;
	int any = 0;

	for (size_t i = p->ntrack0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		size_t w = p->tway[i - p->ntrack0];

		for (int e = 0; !gone[w] && e < 2; e++) {
			const double *q = e ? &t->xy[(2 * t->n) - 2] : t->xy;

			if (on_gone(p, gone, t->net, t->layer, q[0], q[1])) {
				gone[w] = 1;
				any = 1;
			}
		}
	}
	return any;
}

// Whether point at lies in item z, of the net of item x and on the
// layers of x and y.
static int fills_at(const struct pcb_item *z, const struct pcb_item *x,
		    const struct pcb_item *y, const double at[2])
{
	return z->net == x->net && pcb_same_layer(z, x) &&
	       pcb_same_layer(z, y) &&
	       pcb_disk_gap(z, at[0], at[1], 0) <= PCB_TOUCH;
}

// Whether item x lies within d of the box of item z, on a layer of it.
static int item_by(const struct pcb_item *x, const struct pcb_item *z, double d)
{
	return x->net == z->net && pcb_same_layer(x, z) &&
	       x->box[0] <= z->box[2] + d && x->box[2] >= z->box[0] - d &&
	       x->box[1] <= z->box[3] + d && x->box[3] >= z->box[1] - d;
}

// Marks gone each way with copper that, the ways gone taken away, comes
// nearer other copper of its net than the net's clearance without
// touching it, where only copper of a way gone filled the gap at the
// point midway (pnr(1)); whether any.
static int rip_near(const struct pnr *p, uint8_t *gone)
{
	const struct pcb *b = &p->b;
	const struct pcb_copper *cu = &p->cu;
	struct pcb_item *it = NULL; // Copper of ways gone, then near them.
	size_t *way = NULL; // Of each, its way, or SIZE_MAX.
	size_t ng = 0;
	size_t n = 0;
	int any = 0;

	// The copper of the ways gone first, then that of the ways left,
	// then the board's own.
	for (int pass = 0; pass < 2; pass++) {
		for (size_t i = p->ntrack0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];
			size_t w = p->tway[i - p->ntrack0];

			if (t->net < 0 || (gone[w] != 0) != (pass == 0)) {
				continue;
			}
			for (size_t k = 1; k < t->n; k++) {
				it = pcb_grow(it, n, sizeof *it);
				way = pcb_grow(way, n, sizeof *way);
				it[n] = pcb_seg_item(b, i, k);
				pcb_item_box(&it[n]);
				way[n++] = w;
			}
		}
		for (size_t i = p->nvia0; i < b->nvia; i++) {
			size_t w = p->vway[i - p->nvia0];

			if (b->via[i].net < 0 ||
			    (gone[w] != 0) != (pass == 0)) {
				continue;
			}
			it = pcb_grow(it, n, sizeof *it);
			way = pcb_grow(way, n, sizeof *way);
			it[n] = pcb_via_item(b, i);
			pcb_item_box(&it[n]);
			way[n++] = w;
		}
		if (pass == 0) {
			ng = n;
		}
	}
	if (ng == 0) {
		free(it);
		free(way);
		return 0;
	}
	for (size_t i = 0; i < cu->nit; i++) {
		const struct pcb_item *x = &cu->it[i];

		if (x->net < 0 ||
		    (x->kind == PCB_SEG && x->track >= p->ntrack0) ||
		    (x->kind == PCB_VIA && x->via >= p->nvia0)) {
			continue;
		}
		it = pcb_grow(it, n, sizeof *it);
		way = pcb_grow(way, n, sizeof *way);
		it[n] = *x;
		way[n++] = SIZE_MAX;
	}
	// Of the copper left, only that by copper gone counts: the point
	// midway of a pair it fills lies within clearance of both.
	{
		size_t m = ng;

		for (size_t i = ng; i < n; i++) {
			int by = 0;

			for (size_t k = 0; k < ng && !by; k++) {
				by = item_by(&it[i], &it[k],
					     b->net[it[k].net].clearance);
			}
			if (by) {
				it[m] = it[i];
				way[m++] = way[i];
			}
		}
		n = m;
	}
	for (size_t i = ng; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			const struct pcb_item *x = &it[i];
			const struct pcb_item *y = &it[j];
			double at[2][2];
			double g = 0;
			int gap = 0;

			if ((way[i] == SIZE_MAX && way[j] == SIZE_MAX) ||
			    x->net != y->net || !pcb_same_layer(x, y)) {
				continue;
			}
			g = pcb_gap_mids(x, y, at);
			if (g <= PCB_TOUCH ||
			    g >= b->net[x->net].clearance - PCB_TOUCH) {
				continue;
			}
			// Filled at either end of a stretch they run side by
			// side along (pcb_gap_mids).
			for (int e = 0; e < 2 && !gap; e++) {
				for (size_t k = 0; k < ng && !gap; k++) {
					gap = fills_at(&it[k], x, y, at[e]);
				}
				for (size_t k = ng; k < n && gap; k++) {
					gap = k == i || k == j ||
					      !fills_at(&it[k], x, y, at[e]);
				}
			}
			if (gap) {
				for (int e = 0; e < 2; e++) {
					size_t w = way[e ? j : i];

					if (w != SIZE_MAX && !gone[w]) {
						gone[w] = 1;
						any = 1;
					}
				}
			}
		}
	}
	free(it);
	free(way);
	return any;
}

// Takes away the tracks and vias of the ways gone; whether any.
static int drop_ways(struct pnr *p, const uint8_t *gone)
{
	struct pcb *b = &p->b;
	size_t n = p->ntrack0;
	size_t m = p->nvia0;
	int any = 0;

	for (size_t i = p->ntrack0; i < b->ntrack; i++) {
		if (gone[p->tway[i - p->ntrack0]]) {
			free(b->track_[i].xy);
			any = 1;
		} else {
			p->tway[n - p->ntrack0] = p->tway[i - p->ntrack0];
			b->track_[n++] = b->track_[i];
		}
	}
	b->ntrack = n;
	for (size_t i = p->nvia0; i < b->nvia; i++) {
		if (gone[p->vway[i - p->nvia0]]) {
			any = 1;
		} else {
			p->vway[m - p->nvia0] = p->vway[i - p->nvia0];
			b->via[m++] = b->via[i];
		}
	}
	b->nvia = m;
	return any;
}

// Takes away the ways pnr laid with a track or via that comes within r
// of the line from (x, y) to (u, v), each whole, and those that would
// hang without them (rip_hung) or come near their net's copper
// (rip_near); whether any.
static int rip(struct pnr *p, double x, double y, double u, double v, double r)
{
	const struct pcb *b = &p->b;
	uint8_t *gone = pcb_alloc(p->nway + 1); // Of each way.
	int any = 0;

	for (size_t i = p->ntrack0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t k = 0; k + 1 < t->n; k++) {
			double at[2];

			if (pcb_seg_seg((const double[2]){ x, y },
					(const double[2]){ u, v },
					&t->xy[2 * k], &t->xy[(2 * k) + 2],
					at) < r + (t->w / 2)) {
				gone[p->tway[i - p->ntrack0]] = 1;
				break;
			}
		}
	}
	for (size_t i = p->nvia0; i < b->nvia; i++) {
		double at[2];

		if (pcb_seg_dist((const double[2]){ b->via[i].x, b->via[i].y },
				 (const double[2]){ x, y },
				 (const double[2]){ u, v },
				 at) < r + (b->via[i].dia / 2)) {
			gone[p->vway[i - p->nvia0]] = 1;
		}
	}
	while (rip_hung(p, gone) || rip_near(p, gone)) {
	}
	any = drop_ways(p, gone);
	free(gone);
	return any;
}

// The root of node i in the union-find up.
static size_t up_find(size_t *up, size_t i)
{
	while (up[i] != i) {
		up[i] = up[up[i]];
		i = up[i];
	}
	return i;
}

// Whether the nodes of cu that are pads of a net or kept pieces of a
// pour (into term), joined as was gives their roots, are joined as
// before by the joins of log but those of an item dead: up and first
// of nodes, worked in.
static int joined_as_was(const struct pcb_copper *cu,
			 const struct pcb_joinlog *log, const size_t *was,
			 const uint8_t *term, const uint8_t *dead, size_t *up,
			 size_t *first)
{
	for (size_t i = 0; i < cu->nnode; i++) {
		up[i] = i;
		first[i] = SIZE_MAX;
	}
	for (size_t k = 0; k < log->n; k++) {
		size_t a = log->pair[k][0];
		size_t c = log->pair[k][1];

		if (!dead[a] && !dead[c]) {
			a = up_find(up, a);
			c = up_find(up, c);
			up[a] = c;
		}
	}
	for (size_t i = 0; i < cu->nnode; i++) {
		size_t r = 0;

		if (!term[i]) {
			continue;
		}
		r = up_find(up, i);
		if (first[was[i]] == SIZE_MAX) {
			first[was[i]] = r;
		} else if (first[was[i]] != r) {
			return 0;
		}
	}
	return 1;
}

// Takes away each way pnr laid that its net is joined without, the
// last laid first: where, it and the ways that would hang without it
// (rip_hung) or come near their net's copper (rip_near) gone, the
// copper as pcbcheck joins it (pcb_connect_pours) joins
// each pad and kept piece of a pour to what it joined before; but no
// way of a decoupling capacitor's join or shaped by a hint.
static void prune(struct pnr *p)
{
	const struct pcb *b = &p->b;
	struct pcb_copper *cu = &p->cu;
	uint8_t *gone = pcb_alloc(p->nway + 1); // Of each way.
	uint8_t *now = pcb_alloc(p->nway + 1);
	uint8_t *laid = pcb_alloc(p->nway + 1); // Of copper still.
	size_t nn = 0;
	size_t *was = NULL;
	size_t *up = NULL;
	size_t *first = NULL;
	uint8_t *term = NULL;
	uint8_t *dead = NULL;
	int any = 0;

	pnr_begin(p); // For rip_hung, and the copper as joined.
	nn = cu->nnode;
	was = pcb_alloc((nn + 1) * sizeof *was);
	up = pcb_alloc((nn + 1) * sizeof *up);
	first = pcb_alloc((nn + 1) * sizeof *first);
	term = pcb_alloc(nn + 1);
	dead = pcb_alloc(nn + 1);
	for (size_t i = 0; i < nn; i++) {
		was[i] = pcb_find(cu, i);
	}
	for (size_t i = 0; i < cu->nit; i++) {
		term[i] = cu->it[i].kind == PCB_PAD && cu->it[i].net >= 0;
	}
	for (size_t r = 0; r < b->npour; r++) {
		for (size_t k = cu->pbase[r]; k < cu->pbase[r + 1]; k++) {
			term[k] = cu->pours[r].kept[k - cu->pbase[r]] != 0;
		}
	}
	for (size_t i = p->ntrack0; i < b->ntrack; i++) {
		laid[p->tway[i - p->ntrack0]] = 1;
	}
	for (size_t i = p->nvia0; i < b->nvia; i++) {
		laid[p->vway[i - p->nvia0]] = 1;
	}
	for (size_t w = p->nway; w-- > 0;) {
		int ok = 1;

		if (!laid[w] || gone[w] || p->whint[w] || p->wdecap[w]) {
			continue;
		}
		memcpy(now, gone, p->nway);
		now[w] = 1;
		while (rip_hung(p, now) || rip_near(p, now)) {
		}
		for (size_t k = 0; k < p->nway && ok; k++) {
			ok = !now[k] || gone[k] ||
			     (!p->whint[k] && !p->wdecap[k]);
		}
		if (!ok) {
			continue;
		}
		for (size_t i = 0; i < cu->nit; i++) {
			const struct pcb_item *x = &cu->it[i];

			dead[i] =
				(uint8_t)((x->kind == PCB_SEG &&
					   x->track >= p->ntrack0 &&
					   now[p->tway[x->track - p->ntrack0]]) ||
					  (x->kind == PCB_VIA &&
					   x->via >= p->nvia0 &&
					   now[p->vway[x->via - p->nvia0]]));
		}
		if (joined_as_was(cu, &p->log, was, term, dead, up, first)) {
			memcpy(gone, now, p->nway);
			any = 1;
		}
	}
	if (any) {
		(void)drop_ways(p, gone);
	}
	free(was);
	free(up);
	free(first);
	free(term);
	free(dead);
	free(gone);
	free(now);
	free(laid);
}

// A pin of item i, for a message: PART.PIN.
static void pin_name(const struct pnr *p, size_t i, char *buf, size_t n)
{
	const struct pcb_item *t = &p->it[i];
	const struct pcb_part *q = &p->b.part[t->part];

	(void)snprintf(buf, n, "%s.%s", q->name, q->fp->pad[t->pad].name);
}

// What stands in the way of net n from pad item a to item c, into buf:
// of the copper of other nets the straight line between them comes
// within clearance of, the nearest a; "" for none.
static void blocker(const struct pnr *p, size_t a, size_t c, int n, char *buf,
		    size_t len)
{
	const struct pcb_item *x = &p->it[a];
	const struct pcb_item *y = &p->it[c];
	struct pcb_item l;
	double best = HUGE_VAL;
	size_t got = SIZE_MAX;
	double at[2];

	memset(&l, 0, sizeof l);
	l.ax = (x->ax + x->bx) / 2;
	l.ay = (x->ay + x->by) / 2;
	l.bx = (y->ax + y->bx) / 2;
	l.by = (y->ay + y->by) / 2;
	l.r = p->b.net[n].width / 2;
	pcb_item_box(&l);
	buf[0] = 0;
	for (size_t i = 0; i < p->nit; i++) {
		const struct pcb_item *o = &p->it[i];
		double d = 0;

		if (o->net == n ||
		    pcb_gap(o, &l, at) >=
			    fmax(p->b.clearance,
				 o->kind == PCB_PAD ? p->b.padgap : 0)) {
			continue;
		}
		d = hypot(at[0] - l.ax, at[1] - l.ay);
		if (d < best) {
			best = d;
			got = i;
		}
	}
	if (got == SIZE_MAX) {
		return;
	}
	if (p->it[got].kind == PCB_PAD) {
		char pin[512];

		pin_name(p, got, pin, sizeof pin);
		(void)snprintf(buf, len, ", past pad %s", pin);
	} else {
		(void)snprintf(buf, len, ", past a %s of %s at %.3f %.3f",
			       p->it[got].kind == PCB_VIA ? "via" : "track",
			       p->it[got].net >= 0 ?
				       p->b.net[p->it[got].net].name :
				       "no net",
			       p->it[got].ax, p->it[got].ay);
	}
}

// Of pad items a and c of a connection not made, where either is of a
// part a near hint put on side WAY of a pin, and another pad of the
// pin's part lies that way of it (by the board's axes, the nearest so,
// across its span), words naming the hint and that pad, into buf; else
// "".
static void near_said(const struct pnr *p, size_t a, size_t c, char *buf,
		      size_t len)
{
	static const char *const ways[] = { "right", "up", "left", "down" };
	const struct pcb *b = &p->b;

	buf[0] = 0;
	for (int e = 0; e < 2; e++) {
		size_t i = e ? c : a;
		const struct pnr_hint *h = NULL;
		const struct pcb_part *t = NULL;
		struct pcb_spot o;
		double best = HUGE_VAL;
		size_t got = SIZE_MAX;

		if (i >= p->nit || p->it[i].kind != PCB_PAD) {
			continue;
		}
		h = near_of(p, p->it[i].part);
		if (!h || !h->thing_pin || h->way < 0) {
			continue;
		}
		t = &b->part[h->pin[0].part];
		pcb_spot(b, t, h->pin[0].pad, &o);
		for (size_t k = 0; k < t->fp->npad; k++) {
			struct pcb_spot s;
			int along = h->way == 0 || h->way == 2;
			double d = 0;
			double across = 0;

			if (k == h->pin[0].pad) {
				continue;
			}
			pcb_spot(b, t, k, &s);
			d = along ? s.x - o.x : s.y - o.y;
			d = h->way >= 2 ? -d : d;
			across = along ? fabs(s.y - o.y) : fabs(s.x - o.x);
			if (d > 0 &&
			    across < (along ? (o.h + s.h) / 2 :
					      (o.w + s.w) / 2) &&
			    d < best) {
				best = d;
				got = k;
			}
		}
		if (got != SIZE_MAX) {
			(void)snprintf(buf, len,
				       "; %s:%d puts %s %s of %s.%s (by the "
				       "board's axes), toward its pad %s",
				       p->hints, h->line,
				       b->part[p->it[i].part].name,
				       ways[h->way], t->name,
				       t->fp->pad[h->pin[0].pad].name,
				       t->fp->pad[got].name);
			return;
		}
	}
}

// The root of the piece of the plane under pad item i, SIZE_MAX if
// none.
static size_t plane_of(const struct pnr *p, size_t i)
{
	struct pcb_spot s = pcb_spot_of(&p->cu, i);

	return pnr_plane_at(p, p->it[i].net, s.x, s.y);
}

// Whether the piece of pad item i holds a pad of another pin of its
// part, of another part, or a plane.
static int pad_joined(const struct pnr *p, size_t i)
{
	const struct pcb_item *t = &p->it[i];
	size_t r = pnr_find(p, p->piece[i]);

	if (plane_of(p, i) == r) {
		return 1;
	}
	for (size_t k = 0; k < p->nit; k++) {
		const struct pcb_item *o = &p->it[k];

		if (k != i && o->kind == PCB_PAD && o->net == t->net &&
		    pnr_find(p, p->piece[k]) == r &&
		    (o->part != t->part ||
		     strcmp(p->b.part[o->part].fp->pad[o->pad].name,
			    p->b.part[t->part].fp->pad[t->pad].name) != 0)) {
			return 1;
		}
	}
	return 0;
}

// Marks in joined the via hints whose pads are joined to their nets
// before routing.
static void via_start(struct pnr *p, uint8_t *joined)
{
	pnr_begin(p);
	for (size_t k = 0; k < p->nh; k++) {
		const struct pnr_hint *h = &p->h[k];

		joined[k] = h->kind == H_VIA && h->npin &&
			    p->b.part[h->pin[0].part].placed &&
			    pad_joined(p, p->cu.padbase[h->pin[0].part] +
						  h->pin[0].pad);
	}
}

// Tells of each via hint whose pad has no via of its own, by its line,
// why: a fault where pnr was to lay it and could not.
static void via_check(struct pnr *p, const uint8_t *joined)
{
	pnr_begin(p);
	for (size_t k = 0; k < p->nh; k++) {
		const struct pnr_hint *h = &p->h[k];
		const struct pcb *b = &p->b;
		size_t i = 0;
		int n = 0;
		int skip = 0;
		char a[512];

		if (h->kind != H_VIA || !h->npin || h->told) {
			continue;
		}
		n = h->pin[0].net;
		if (!b->part[h->pin[0].part].placed) {
			hint_note(p, h->line, "via: %s: its part is not placed",
				  h->w[1]);
			continue;
		}
		i = p->cu.padbase[h->pin[0].part] + h->pin[0].pad;
		if (pnr_via_own(p, i)) {
			continue;
		}
		pin_name(p, i, a, sizeof a);
		for (size_t j = 0; j < p->nh && !skip; j++) {
			for (size_t m = 0;
			     p->h[j].kind == H_SKIP && m < p->h[j].npin; m++) {
				skip = p->h[j].pin[m].net == n ? p->h[j].line :
								 skip;
			}
		}
		if (skip) {
			hint_note(p, h->line,
				  "via: %s: no via, its net %s is left as it "
				  "is (line %d)",
				  a, b->net[n].name, skip);
		} else if (p->netin && !p->netin[n]) {
			hint_note(p, h->line,
				  "via: %s: no via, its net %s has no pin "
				  "in the groups",
				  a, b->net[n].name);
		} else if (joined[k]) {
			hint_note(p, h->line,
				  "via: %s: no via, it is joined to its "
				  "net %s already",
				  a, b->net[n].name);
		} else if (h->noroom) {
			hint_fault(
				p, h->line,
				"via: %s: no room for a via beside the pad%s%s "
				"(%.1f mm past its stub at most)",
				a, h->way >= 0 ? " to the " : "",
				h->way >= 0 ? h->w[2] : "", PNR_VIA_OUT);
		} else {
			hint_fault(p, h->line,
				   "via: %s: no way from a via beside it to "
				   "the rest of %s%s",
				   a, b->net[n].name,
				   plane_of(p, i) == SIZE_MAX ?
					   ", which has no plane under it" :
					   "");
		}
	}
}

// Whether connection c is one of the failed (net, from).
static int was_failed(const size_t (*f)[2], size_t nf, const struct pnr_conn *c)
{
	for (size_t i = 0; i < nf; i++) {
		if (f[i][0] == (size_t)c->net && f[i][1] == c->from) {
			return 1;
		}
	}
	return 0;
}

// Tells each width or layer hint on a net pnr routes whose pins no way
// pnr laid joins to each other: their connection was not made as one,
// so the hint shaped nothing.
static void tell_unmet(const struct pnr *p)
{
	const struct pcb *b = &p->b;

	for (size_t k = 0; k < p->nh; k++) {
		const struct pnr_hint *h = &p->h[k];
		struct pcb_end e[2];
		int met = 0;

		if ((h->kind != H_WIDTH && h->kind != H_LAYER) || h->npin < 2 ||
		    !b->part[h->pin[0].part].placed ||
		    !b->part[h->pin[1].part].placed ||
		    (p->netin && !p->netin[h->pin[0].net])) {
			continue;
		}
		for (int j = 0; j < 2; j++) {
			e[j].part = h->pin[j].part;
			e[j].pad = h->pin[j].pad;
		}
		for (size_t i = 0; i < b->ntrack - p->ntrack0 && !met; i++) {
			const struct pcb_end *w = p->wpad[p->tway[i]];

			for (int j = 0; j < 2 && !met; j++) {
				met = w[0].part == e[j].part &&
				      w[0].pad == e[j].pad &&
				      w[1].part == e[1 - j].part &&
				      w[1].pad == e[1 - j].pad;
			}
		}
		if (!met) {
			pnr_say("%s:%d: %s %s to %s: no track of pnr joins them "
				"pad to pad, so the hint shapes nothing",
				p->hints, h->line, h->w[0],
				h->w[h->kind == H_WIDTH ? 1 : 2],
				h->w[h->kind == H_WIDTH ? 2 : 3]);
		}
	}
}

// Routes the board: rounds of passes, each joining the copper anew and
// making the connections; the connections that failed go first in the
// next round, from the board's own copper again.  Whether every net is
// joined.
static int route(struct pnr *p)
{
	size_t(*failed)[2] = NULL;
	size_t nfailed = 0;
	size_t(*rips)[3] = NULL; // Of a connection (net, from), its rips.
	size_t nrip = 0;
	int done = 0;

	for (int round = 0; round < ROUNDS && !done; round++) {
		size_t(*now)[3] = NULL; // net, from, the pad it was to join
		size_t nnow = 0;

		if (round) {
			unroute(p);
		}
		for (int pass = 0; pass < PASSES; pass++) {
			size_t nc = 0;
			struct pnr_conn *cs = NULL;
			size_t made = 0;

			pnr_begin(p);
			cs = pnr_conns(p, &nc);
			if (!nc) {
				free(cs);
				done = 1;
				break;
			}
			for (size_t i = 0; i < nc; i++) {
				cs[i].rank -=
					was_failed((const size_t(*)[2])failed,
						   nfailed, &cs[i]) ?
						10 :
						0;
			}
			for (size_t i = 1; i < nc; i++) {
				for (size_t k = i;
				     k > 0 && cs[k - 1].rank > cs[k].rank;
				     k--) {
					struct pnr_conn t = cs[k];

					cs[k] = cs[k - 1];
					cs[k - 1] = t;
				}
			}
			free((void *)now);
			now = NULL;
			nnow = 0;
			for (size_t i = 0; i < nc; i++) {
				int ok = pnr_route(p, &cs[i], 0);

				if (ok) {
					made++;
					continue;
				}
				now = pcb_grow((void *)now, nnow, sizeof *now);
				now[nnow][0] = (size_t)cs[i].net;
				now[nnow][2] = target_pad(p, &cs[i]);
				now[nnow++][1] = cs[i].from;
			}
			free(cs);
			// Rip up what pnr laid round each pad that failed,
			// for it to go first in the next pass.
			for (size_t i = 0; i < nnow; i++) {
				const struct pcb_item *x = &p->it[now[i][1]];
				const struct pcb_item *y =
					&p->it[now[i][2] != SIZE_MAX ?
						       now[i][2] :
						       now[i][1]];
				size_t k = 0;

				while (k < nrip && !(rips[k][0] == now[i][0] &&
						     rips[k][1] == now[i][1])) {
					k++;
				}
				if (k == nrip) {
					rips = pcb_grow((void *)rips, nrip,
							sizeof *rips);
					rips[nrip][0] = now[i][0];
					rips[nrip][1] = now[i][1];
					rips[nrip++][2] = 0;
				}
				if (rips[k][2]++ < RIPS &&
				    rip(p, (x->ax + x->bx) / 2,
					(x->ay + x->by) / 2,
					(y->ax + y->bx) / 2,
					(y->ay + y->by) / 2,
					RIP_NEAR * (double)rips[k][2])) {
					made++;
				}
				if (!was_failed((const size_t(*)[2])failed,
						nfailed,
						&(struct pnr_conn){
							.net = (int)now[i][0],
							.from = now[i][1] })) {
					failed = pcb_grow((void *)failed,
							  nfailed,
							  sizeof *failed);
					failed[nfailed][0] = now[i][0];
					failed[nfailed++][1] = now[i][1];
				}
			}
			if (!made) {
				break;
			}
		}
		for (size_t i = 0; i < nnow; i++) {
			if (!was_failed(
				    (const size_t(*)[2])failed, nfailed,
				    &(struct pnr_conn){ .net = (int)now[i][0],
							.from = now[i][1] })) {
				failed = pcb_grow((void *)failed, nfailed,
						  sizeof *failed);
				failed[nfailed][0] = now[i][0];
				failed[nfailed++][1] = now[i][1];
			}
		}
		free((void *)now);
	}
	tell_unmet(p);
	free((void *)failed);
	free((void *)rips);
	if (!done) {
		// Tell what is left, each with a hint that keeps it shut.
		size_t nc = 0;
		struct pnr_conn *cs = NULL;

		pnr_begin(p);
		cs = pnr_conns(p, &nc);
		done = 1;
		for (size_t i = 0; i < nc; i++) {
			char a[512];
			char c[512];
			size_t to = cs[i].to;
			int hinted = 0;
			double within = 0;
			int capped = 0;

			if (pnr_route(p, &cs[i], 0)) {
				continue;
			}
			within = p->within;
			capped = p->capped;
			done = 0;
			if (to == SIZE_MAX) {
				double best = HUGE_VAL;

				for (size_t k = 0; k < p->nit; k++) {
					double at[2];
					double d = 0;

					if (p->it[k].kind != PCB_PAD ||
					    p->it[k].net != cs[i].net ||
					    pnr_find(p, p->piece[k]) !=
						    pnr_find(p, cs[i].c)) {
						continue;
					}
					d = pcb_gap(&p->it[k],
						    &p->it[cs[i].from], at);
					if (d < best) {
						best = d;
						to = k;
					}
				}
			}
			pin_name(p, cs[i].from, a, sizeof a);
			if (cs[i].to == SIZE_MAX &&
			    plane_of(p, cs[i].from) == pnr_find(p, cs[i].c)) {
				(void)snprintf(c, sizeof c, "its plane");
				to = SIZE_MAX;
			} else if (to != SIZE_MAX) {
				pin_name(p, to, c, sizeof c);
			} else {
				(void)snprintf(c, sizeof c, "its copper");
			}
			for (size_t k = 0; k < p->nh; k++) {
				hinted |= p->h[k].kind == H_KEEPOUT ||
					  p->h[k].kind == H_LAYER ||
					  p->h[k].kind == H_VIA;
			}
			if (hinted) {
				unsigned long saved =
					(unsigned long)p->b.ntrack;

				if (pnr_route(p, &cs[i], 1)) {
					for (size_t k = 0; k < p->nh; k++) {
						const struct pnr_hint *h =
							&p->h[k];

						if (h->kind == H_KEEPOUT ||
						    (h->kind == H_LAYER &&
						     h->line ==
							     cs[i].hintline) ||
						    (h->kind == H_VIA &&
						     k == pnr_via_hint(
								  p,
								  cs[i].from))) {
							pnr_say("%s:%d: %s keeps the only "
								"way of %s to %s shut%s",
								p->hints,
								h->line,
								h->w[0], a, c,
								h->noroom ?
									": no room for a via beside the pad" :
									"");
							p->h[k].told = 1;
						}
					}
					(void)saved;
					continue;
				}
			}
			// Across a plane of another net, laid in the result.
			p->planes = 1;
			if (pnr_route(p, &cs[i], 0)) {
				p->planes = 0;
				pnr_say("%s: %s to %s: no way off the planes of "
					"other nets; one across them is in the "
					"result",
					p->b.net[cs[i].net].name, a, c);
				continue;
			}
			p->planes = 0;
			{
				char why[1024];
				char far[64];
				char way[1024];

				why[0] = 0;
				far[0] = 0;
				if (to != SIZE_MAX) {
					blocker(p, cs[i].from, to, cs[i].net,
						why, sizeof why);
				}
				if (capped) {
					(void)snprintf(far, sizeof far,
						       " within %ld steps",
						       (long)PNR_JOIN_STEPS);
				} else if (within > 0) {
					(void)snprintf(far, sizeof far,
						       " within %.0f mm",
						       within);
				}
				near_said(p, cs[i].from, to, way, sizeof way);
				pnr_say("%s: %s to %s: no way%s%s%s",
					p->b.net[cs[i].net].name, a, c, far,
					why, way);
			}
		}
		free(cs);
	}
	return done;
}

// ---- Designators

#define REF_GRID 0.25 // The spots tried for a designator, this far apart, mm.
#define REF_GIVE 4 // Neighbours' designators that give way to one, at most.
#define REF_CLEAR 1e-6 // Clear of a keep surely, beyond its gap, mm.
#define REF_CELL 1.0 // The side of a cell of the grid of keeps, mm.
#define REF_CELLS 1024.0 // Cells of that grid along x or y, at most.
#define REF_ROUNDS 3 // Checks after that designators are moved off, at most.

// Whether part q gets a ref line of pnr before the check after: placed,
// with no ref line of its own, and in the groups.
static int gets_ref(const struct pnr *p, size_t q)
{
	const struct pcb_part *pt = &p->b.part[q];

	return pt->placed && pt->fp && !pt->refline &&
	       (!p->partin || p->partin[q]);
}

// Whether pnr gives part q a ref line.
static int has_ref(const struct pnr *p, size_t q)
{
	for (size_t i = 0; i < p->nrefs; i++) {
		if (p->refs[i] == q) {
			return 1;
		}
	}
	return 0;
}

// Of a silk fault line of pcbcheck, the next part whose designator it
// names from *s on, *s moved past its name: -1 if no such part is
// placed with a footprint, -2 if it names no more.
static long ref_named(const struct pnr *p, const char **s)
{
	static const char of[] = "the designator of ";
	size_t n = 0;
	char *name = NULL;
	long q = 0;

	*s = strstr(*s, of);
	if (!*s) {
		return -2;
	}
	*s += sizeof of - 1;
	n = strcspn(*s, " ");
	name = pcb_alloc(n + 1);
	memcpy(name, *s, n);
	name[n] = 0;
	q = part_named(&p->b, name);
	free(name);
	if (q < 0 || !p->b.part[q].placed || !p->b.part[q].fp) {
		return -1;
	}
	return q;
}

// Of a silk fault line of pcbcheck that moving a designator mends (not
// one of the height of its text), the placed part whose designator to
// move: of those it names but the parts skip (NULL none) and, with -g,
// but those that may not move (refmay), the first with no ref
// statement in the result (none of its own, and none of pnr), else the
// first, those in the groups before those out of them; -1 if none.  By
// the board as written only: a run on the result, with the ref lines
// of this one as its own and its groups, must choose as this one did.
static long ref_to_move_but(const struct pnr *p, const char *line,
			    const uint8_t *skip)
{
	const char *s = line;
	long first = -1;
	int best = 4;
	long q = 0;

	if (strncmp(line, "silk ", 5) != 0 || strstr(line, "rule silktext")) {
		return -1;
	}
	while ((q = ref_named(p, &s)) != -2) {
		int rank = 0;

		if (q < 0 || (skip && skip[q]) ||
		    (p->refmay && !p->refmay[q])) {
			continue;
		}
		rank = 2 * (p->partin && !p->partin[q]) +
		       (p->b.part[q].refline || has_ref(p, (size_t)q));
		if (rank < best) {
			best = rank;
			first = q;
		}
	}
	return first;
}

static long ref_to_move(const struct pnr *p, const char *line)
{
	return ref_to_move_but(p, line, NULL);
}

// With -g, whether silk fault line of file is one the board had before
// (p->silk0).
static int silk_before(const struct pnr *p, const char *line, const char *file)
{
	const char *k = after_file(line, file);

	return bsearch(&k, (const void *)p->silk0, p->nsilk0, sizeof *p->silk0,
		       by_str) != NULL;
}

// The gap between boxes a and c, 0 where they meet.
static double box_gap(const double a[4], const double c[4])
{
	double dx = fmax(0, fmax(a[0] - c[2], c[0] - a[2]));
	double dy = fmax(0, fmax(a[1] - c[3], c[1] - a[3]));

	return hypot(dx, dy);
}

// What a designator must clear near a part: ink (a segment, its half
// width), mask openings, silk fills and the courtyards of the side
// (boxes, the gap kept), unplated holes (disks).
struct ref_keep {
	double s[4], r; // A segment and its half width, or a box and gap.
	double bb[4]; // The box of the segment, or the box.
	int box, court; // A box; a courtyard (kept off, not a fault).
	size_t ref; // The part whose designator's ink it is, or SIZE_MAX.
};

// A spot of a designator: its middle, turn, box and cost.
struct ref_spot {
	double x, y, cost, t[4];
	int rot;
};

// Designators to move at once, the first off a fault, the others out of
// its way: their parts and spots; the costs of all added up.
struct ref_moves {
	size_t part[1 + REF_GIVE];
	struct ref_spot to[1 + REF_GIVE];
	size_t n;
	double cost;
};

static int by_spot(const void *lhs, const void *rhs)
{
	const struct ref_spot *a = lhs;
	const struct ref_spot *c = rhs;

	if (a->cost != c->cost) {
		return a->cost < c->cost ? -1 : 1;
	}
	if (a->rot != c->rot) {
		return a->rot - c->rot;
	}
	if (a->y != c->y) {
		return a->y > c->y ? -1 : 1;
	}
	return (a->x > c->x) - (a->x < c->x);
}

static void add_keep(struct ref_keep **k, size_t *n, const double s[4],
		     double r, int box, int court, size_t ref)
{
	*k = pcb_grow(*k, *n, sizeof **k);
	memcpy((*k)[*n].s, s, sizeof(*k)[*n].s);
	(*k)[*n].bb[0] = fmin(s[0], box ? s[0] : s[2]);
	(*k)[*n].bb[1] = fmin(s[1], box ? s[1] : s[3]);
	(*k)[*n].bb[2] = fmax(s[2], box ? s[2] : s[0]);
	(*k)[*n].bb[3] = fmax(s[3], box ? s[3] : s[1]);
	(*k)[*n].r = r;
	(*k)[*n].box = box;
	(*k)[*n].court = court;
	(*k)[*n].ref = ref;
	++*n;
}

// Adds the courtyard of part pt, piece by piece; of court none, its
// extent.
static void add_court(struct ref_keep **k, size_t *n, const struct pcb_part *pt)
{
	size_t nc = pcb_ncourt(pt);

	for (size_t i = 0; i < (nc ? nc : 1); i++) {
		struct fp_court a = pcb_court_piece(pt, i);
		double r = 0;

		if (a.round) {
			r = a.v[2];
			a.v[2] = a.v[0];
			a.v[3] = a.v[1];
		} else if (a.diag) {
			// Turned: the box round it.
			pcb_box_bounds((const double[4]){ a.v[0], a.v[1],
							  a.v[2], a.v[3] },
				       1, a.v);
		}
		add_keep(k, n, a.v, r, !a.round, 1, SIZE_MAX);
	}
}

// What the designator of part q must clear within box w, of the ink ss
// but the designators of the parts still pend: with -g too, any
// designator may give way, in the groups or out of them, so that what
// the run puts at fault is mended as without -g.
static struct ref_keep *ref_keeps(const struct pnr *p, size_t q,
				  const struct pcb_strokes *ss,
				  const uint8_t *pend, const double w[4],
				  size_t *nk)
{
	const struct pcb *b = &p->b;
	int side = b->part[q].refside ? b->part[q].refside == 2 :
					b->part[q].bottom;
	struct ref_keep *k = NULL;

	*nk = 0;
	for (size_t i = 0; i < ss->n; i++) {
		const struct pcb_stroke *s = &ss->s[i];
		const double e[4] = { fmin(s->x0, s->x1), fmin(s->y0, s->y1),
				      fmax(s->x0, s->x1), fmax(s->y0, s->y1) };
		// The part whose designator it is, which may give way.
		size_t of = s->ref == 1 && s->part < b->npart ? s->part :
								SIZE_MAX;

		if (s->bottom != side || (s->part == q && s->ref) ||
		    (s->ref == 1 && s->part < b->npart && pend[s->part]) ||
		    box_gap(e, w) > s->w) {
			continue;
		}
		add_keep(&k, nk,
			 (const double[4]){ s->x0, s->y0, s->x1, s->y1 },
			 (s->w / 2) + INK, 0, 0, of);
	}
	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *pt = &b->part[o];
		double c[4];

		if (!pt->placed) {
			continue;
		}
		pcb_court(pt, c);
		if (box_gap(c, w) > INK_NEAR) {
			continue;
		}
		if (pt->bottom == side) {
			add_court(&k, nk, pt);
		}
		for (size_t i = 0; i < pt->fp->npad; i++) {
			struct pcb_end e = { o, i };
			double m[4];

			if (pcb_opening(b, e, side, m)) {
				add_keep(&k, nk, m, b->silkgap, 1, 0, SIZE_MAX);
			}
		}
		for (size_t i = 0; i < pt->fp->nnpth; i++) {
			struct pcb_disk d;

			pcb_npth_at(pt, i, &d);
			add_keep(&k, nk,
				 (const double[4]){ d.x, d.y, d.x, d.y },
				 d.r + b->silkgap, 0, 0, SIZE_MAX);
		}
		for (size_t i = 0; pt->bottom == side && i < pt->fp->nfill;
		     i++) {
			struct pg_set f = pcb_fill_set(pt, i);

			for (size_t r = 0; r < f.n; r++) {
				const double fb[4] = {
					(double)f.r[r].box[0] * PG_UNIT,
					(double)f.r[r].box[1] * PG_UNIT,
					(double)f.r[r].box[2] * PG_UNIT,
					(double)f.r[r].box[3] * PG_UNIT
				};

				add_keep(&k, nk, fb, INK, 1, 0, SIZE_MAX);
			}
			pg_free(&f);
		}
	}
	return k;
}

// The parts, into who, whose designators a designator of box t meets
// among the keeps k, with court the courtyards too; their number, or -1
// if it meets anything else, the edge or more than most of them.  Of k
// only the nk keeps ix names, in its order, if ix is not NULL.
static int ref_meets_of(const struct pnr *p, const double t[4],
			const struct ref_keep *k, const size_t *ix, size_t nk,
			int court, size_t *who, int most)
{
	int n = 0;

	if (pcb_edge_dist(&p->b, 1, t, 0, NULL) < 0) {
		return -1;
	}
	for (size_t x = 0; x < nk; x++) {
		size_t i = ix ? ix[x] : x;
		double at[2];
		int j = 0;

		if (k[i].court && !court) {
			continue;
		}
		// A segment no nearer than its box.
		if (k[i].box ? box_gap(t, k[i].s) >= k[i].r &&
				       (!k[i].court || box_gap(t, k[i].s) > 0) :
			       box_gap(t, k[i].bb) >= k[i].r ||
				       pcb_seg_box(k[i].s, k[i].s + 2, t, at) >=
					       k[i].r) {
			continue;
		}
		while (j < n && who[j] != k[i].ref) {
			j++;
		}
		if (k[i].ref == SIZE_MAX || j == most) {
			return -1;
		}
		if (j == n) {
			who[n++] = k[i].ref;
		}
	}
	return n;
}

static int ref_meets(const struct pnr *p, const double t[4],
		     const struct ref_keep *k, size_t nk, int court,
		     size_t *who, int most)
{
	return ref_meets_of(p, t, k, NULL, nk, court, who, most);
}

// The keeps k of nk by the cells of a grid of side REF_CELL from (x0,
// y0), nx by ny: of cell c those from at[c] to at[c + 1] of idx, each in
// every cell its box grown by its gap and REF_CLEAR meets; a keep apart
// from all cells a box meets is clear of it.  seen and got: of a query.
struct ref_grid {
	const struct ref_keep *k;
	double x0, y0;
	size_t nx, ny;
	size_t *at, *idx, *got;
	unsigned *seen;
	unsigned mark;
};

// The cells, into c (i0 j0 i1 j1), that box b meets, clamped to g.
static void grid_cells(const struct ref_grid *g, const double b[4], long c[4])
{
	c[0] = (long)floor((b[0] - g->x0) / REF_CELL);
	c[1] = (long)floor((b[1] - g->y0) / REF_CELL);
	c[2] = (long)floor((b[2] - g->x0) / REF_CELL);
	c[3] = (long)floor((b[3] - g->y0) / REF_CELL);
	for (int a = 0; a < 4; a++) {
		long most = (long)(a % 2 ? g->ny : g->nx) - 1;

		c[a] = c[a] < 0 ? 0 : c[a] > most ? most : c[a];
	}
}

// The box of keep e grown by its gap and REF_CLEAR, into b.
static void keep_reach(const struct ref_keep *e, double b[4])
{
	double r = fmax(e->r, 0) + REF_CLEAR;

	b[0] = e->bb[0] - r;
	b[1] = e->bb[1] - r;
	b[2] = e->bb[2] + r;
	b[3] = e->bb[3] + r;
}

// The box of the n spots sp, into w.
static void spots_box(const struct ref_spot *sp, size_t n, double w[4])
{
	memset(w, 0, 4 * sizeof *w);
	for (size_t i = 0; i < n; i++) {
		w[0] = i ? fmin(w[0], sp[i].t[0]) : sp[i].t[0];
		w[1] = i ? fmin(w[1], sp[i].t[1]) : sp[i].t[1];
		w[2] = i ? fmax(w[2], sp[i].t[2]) : sp[i].t[2];
		w[3] = i ? fmax(w[3], sp[i].t[3]) : sp[i].t[3];
	}
}

// The grid of the keeps k of nk over the box of the n spots sp, which
// those spots are tested in; a keep beyond it in the cells at its edge.
static struct ref_grid ref_grid(const struct ref_keep *k, size_t nk,
				const struct ref_spot *sp, size_t n)
{
	struct ref_grid g;
	double w[4];
	size_t *cur = NULL;

	memset(&g, 0, sizeof g);
	g.k = k;
	spots_box(sp, n, w);
	g.x0 = w[0];
	g.y0 = w[1];
	g.nx = (size_t)fmin(REF_CELLS, floor((w[2] - w[0]) / REF_CELL) + 1);
	g.ny = (size_t)fmin(REF_CELLS, floor((w[3] - w[1]) / REF_CELL) + 1);
	g.at = pcb_alloc(((g.nx * g.ny) + 1) * sizeof *g.at);
	memset(g.at, 0, ((g.nx * g.ny) + 1) * sizeof *g.at);
	cur = pcb_alloc(((g.nx * g.ny) + 1) * sizeof *cur);
	for (int pass = 0; pass < 2; pass++) {
		for (size_t i = 0; i < nk; i++) {
			double b[4];
			long c[4];

			keep_reach(&k[i], b);
			grid_cells(&g, b, c);
			for (long j = c[1]; j <= c[3]; j++) {
				for (long x = c[0]; x <= c[2]; x++) {
					size_t q =
						((size_t)j * g.nx) + (size_t)x;

					if (pass) {
						g.idx[cur[q]++] = i;
					} else {
						g.at[q + 1]++;
					}
				}
			}
		}
		if (!pass) {
			for (size_t q = 0; q < g.nx * g.ny; q++) {
				g.at[q + 1] += g.at[q];
			}
			g.idx = pcb_alloc((g.at[g.nx * g.ny] + 1) *
					  sizeof *g.idx);
			memcpy(cur, g.at, (g.nx * g.ny) * sizeof *cur);
		}
	}
	free(cur);
	g.seen = pcb_alloc((nk + 1) * sizeof *g.seen);
	memset(g.seen, 0, (nk + 1) * sizeof *g.seen);
	g.got = pcb_alloc((nk + 1) * sizeof *g.got);
	return g;
}

static void grid_free(struct ref_grid *g)
{
	free(g->at);
	free(g->idx);
	free(g->seen);
	free(g->got);
}

static int by_size(const void *lhs, const void *rhs)
{
	size_t a = *(const size_t *)lhs;
	size_t c = *(const size_t *)rhs;

	return (a > c) - (a < c);
}

// ref_meets of the keeps of g: only those whose cells box t meets, in
// their order.
static int ref_meets_grid(const struct pnr *p, const double t[4],
			  struct ref_grid *g, int court, size_t *who, int most)
{
	long c[4];
	size_t n = 0;

	if (++g->mark == 0) {
		g->mark = 1;
	}
	grid_cells(g, t, c);
	for (long j = c[1]; j <= c[3]; j++) {
		for (long x = c[0]; x <= c[2]; x++) {
			size_t q = ((size_t)j * g->nx) + (size_t)x;

			for (size_t e = g->at[q]; e < g->at[q + 1]; e++) {
				size_t i = g->idx[e];

				if (g->seen[i] != g->mark) {
					g->seen[i] = g->mark;
					g->got[n++] = i;
				}
			}
		}
	}
	if (n > 1) {
		qsort(g->got, n, sizeof *g->got, by_size);
	}
	return ref_meets_of(p, t, g->k, g->got, n, court, who, most);
}

// The box of the designator of part q with its middle at (0, 0), turned
// rot, of its size and side, into r.
static void ref_rel(struct pnr *p, size_t q, int rot, double r[4])
{
	struct pcb_part *pt = &p->b.part[q];
	struct pcb_part keep = *pt;
	struct pcb_strokes ss = { NULL, 0, NULL, 0 };

	pt->refmode = 1;
	pt->refx = pt->refy = 0;
	pt->refrot = rot;
	pcb_part_silk(&p->b, q, &ss);
	if (!pcb_ref_box(&ss, q, r)) {
		memset(r, 0, 4 * sizeof *r);
	}
	pcb_free_silk(&ss);
	*pt = keep;
}

// The spots of the designator of part q beside it, off its courtyard by
// no more than its text is long, nor than its text is high and the
// courtyard long together, cheapest first, their number into *n: from
// NULL, by that distance, level before turned; else by the move from
// that spot, no longer than its text is high, its turn before the
// other, as far off the courtyard as that spot where it is further.
static struct ref_spot *ref_spots(struct pnr *p, size_t q,
				  const struct ref_spot *from, size_t *n)
{
	struct ref_spot *sp = NULL;
	double c[4];

	*n = 0;
	pcb_court(&p->b.part[q], c);
	for (int r = 0; r < 2; r++) {
		int rot = from ? from->rot : 0;
		double ox = from ? from->x : 0;
		double oy = from ? from->y : 0;
		double rel[4];
		double len = 0;
		double high = 0;
		double near = 0;
		long i0 = 0;
		long i1 = 0;
		long j1 = 0;

		rot = !r ? rot : rot % 180 ? 0 : 90;
		ref_rel(p, q, rot, rel);
		len = fmax(rel[2] - rel[0], rel[3] - rel[1]);
		high = fmin(rel[2] - rel[0], rel[3] - rel[1]);
		near = fmin(len, high + fmax(c[2] - c[0], c[3] - c[1]));
		near = from ? fmax(near, box_gap(from->t, c)) : near;
		i0 = (long)floor((c[0] - near - rel[2] - ox) / REF_GRID);
		i1 = (long)ceil((c[2] + near - rel[0] - ox) / REF_GRID);
		j1 = (long)ceil((c[3] + near - rel[1] - oy) / REF_GRID);
		for (long j = (long)floor((c[1] - near - rel[3] - oy) /
					  REF_GRID);
		     j <= j1; j++) {
			for (long i = i0; i <= i1; i++) {
				double x = ox + ((double)i * REF_GRID);
				double y = oy + ((double)j * REF_GRID);
				struct ref_spot s = { x,
						      y,
						      r ? REF_GRID : 0,
						      { x + rel[0], y + rel[1],
							x + rel[2],
							y + rel[3] },
						      rot };
				double g = box_gap(s.t, c);
				double d = from ? hypot(x - ox, y - oy) : g;

				if (g > near || (from && d > high)) {
					continue;
				}
				s.cost += d;
				sp = pcb_grow(sp, *n, sizeof *sp);
				sp[(*n)++] = s;
			}
		}
	}
	if (*n) {
		qsort(sp, *n, sizeof *sp, by_spot);
	}
	return sp;
}

// What the designator of part q must clear at any of the n spots sp.
static struct ref_keep *ref_spot_keeps(const struct pnr *p, size_t q,
				       const struct pcb_strokes *ss,
				       const uint8_t *pend,
				       const struct ref_spot *sp, size_t n,
				       size_t *nk)
{
	double w[4];

	spots_box(sp, n, w);
	return ref_keeps(p, q, ss, pend, w, nk);
}

// Where the designator of part q is, of the ink ss; whether it has one.
static int ref_now(struct pnr *p, size_t q, const struct pcb_strokes *ss,
		   struct ref_spot *s)
{
	const struct pcb_part *pt = &p->b.part[q];
	double rel[4];

	memset(s, 0, sizeof *s);
	if (!pcb_ref_box(ss, q, s->t)) {
		return 0;
	}
	s->rot = pt->refmode == 1 ? pt->refrot : 0;
	ref_rel(p, q, s->rot, rel);
	s->x = s->t[0] - rel[0];
	s->y = s->t[1] - rel[1];
	return 1;
}

// A designator in the way: its part, and the spots it may go to, clear
// of all but the one it gives way to.
struct ref_yield {
	size_t part, n;
	struct ref_spot *sp;
};

// The yield of part o in y (of *ny), found if not there yet.
static const struct ref_yield *ref_yield_of(struct pnr *p, size_t o,
					    const struct pcb_strokes *ss,
					    const uint8_t *pend, int court,
					    struct ref_yield **y, size_t *ny)
{
	struct ref_spot at;
	struct ref_keep *k = NULL;
	struct ref_yield *e = NULL;
	struct ref_grid g;
	size_t nk = 0;
	size_t n = 0;

	for (size_t i = 0; i < *ny; i++) {
		if ((*y)[i].part == o) {
			return &(*y)[i];
		}
	}
	*y = pcb_grow(*y, *ny, sizeof **y);
	e = &(*y)[(*ny)++];
	memset(e, 0, sizeof *e);
	e->part = o;
	if (!ref_now(p, o, ss, &at)) {
		return e;
	}
	e->sp = ref_spots(p, o, &at, &n);
	k = ref_spot_keeps(p, o, ss, pend, e->sp, n, &nk);
	g = ref_grid(k, nk, e->sp, n);
	for (size_t i = 0; i < n; i++) {
		if (ref_meets_grid(p, e->sp[i].t, &g, court, NULL, 0) == 0) {
			e->sp[e->n++] = e->sp[i];
		}
	}
	grid_free(&g);
	free(k);
	return e;
}

// Adds to m the cheapest spot of y at least gap off those in m; whether
// there is one.
static int ref_give(const struct ref_yield *y, double gap, struct ref_moves *m)
{
	for (size_t i = 0; i < y->n; i++) {
		size_t j = 0;

		while (j < m->n && box_gap(y->sp[i].t, m->to[j].t) >= gap) {
			j++;
		}
		if (j == m->n) {
			m->part[m->n] = y->part;
			m->to[m->n++] = y->sp[i];
			m->cost += y->sp[i].cost;
			return 1;
		}
	}
	return 0;
}

// What a search for the spot of a part's designator reads: its spots,
// what they must clear, and of each spot, off the courtyards or not
// (court), the designators in its way, -1 if it is no spot, -2 not
// known yet.
struct ref_memo {
	struct ref_spot *sp;
	struct ref_keep *k;
	struct ref_grid g;
	size_t ns;
	signed char *n[2];
	size_t (*who[2])[REF_GIVE];
};

// The ink and the memos of the parts searched, kept while no designator
// moves (ver, of refmoved) and the parts pend stay but as they move.
struct ref_cache {
	struct pcb_strokes ss;
	size_t ver;
	int have;
	struct ref_memo **mo; // Of each part, or NULL.
};

static void memo_free(struct ref_memo *mo)
{
	if (!mo) {
		return;
	}
	grid_free(&mo->g);
	free(mo->k);
	free(mo->sp);
	for (int c = 0; c < 2; c++) {
		free(mo->n[c]);
		free(mo->who[c]);
	}
	free(mo);
}

static void cache_start(const struct pnr *p, struct ref_cache *c)
{
	memset(c, 0, sizeof *c);
	c->mo = pcb_alloc((p->b.npart + 1) * sizeof *c->mo);
	memset(c->mo, 0, (p->b.npart + 1) * sizeof *c->mo);
}

static void cache_drop(const struct pnr *p, struct ref_cache *c)
{
	for (size_t q = 0; q < p->b.npart; q++) {
		memo_free(c->mo[q]);
		c->mo[q] = NULL;
	}
	if (c->have) {
		pcb_free_silk(&c->ss);
	}
	c->have = 0;
}

static void cache_end(const struct pnr *p, struct ref_cache *c)
{
	cache_drop(p, c);
	free(c->mo);
}

// The memo of part q in c, made anew where a designator moved since.
static struct ref_memo *memo_of(struct pnr *p, size_t q, const uint8_t *pend,
				struct ref_cache *c)
{
	struct ref_memo *mo = NULL;
	size_t nk = 0;

	if (c->have && c->ver != p->nrefmoved) {
		cache_drop(p, c);
	}
	if (!c->have) {
		c->ss = pcb_silk(&p->b);
		c->ver = p->nrefmoved;
		c->have = 1;
	}
	if (c->mo[q]) {
		return c->mo[q];
	}
	mo = pcb_alloc(sizeof *mo);
	memset(mo, 0, sizeof *mo);
	mo->sp = ref_spots(p, q, NULL, &mo->ns);
	mo->k = ref_spot_keeps(p, q, &c->ss, pend, mo->sp, mo->ns, &nk);
	mo->g = ref_grid(mo->k, nk, mo->sp, mo->ns);
	for (int k = 0; k < 2; k++) {
		mo->n[k] = pcb_alloc(mo->ns + 1);
		memset(mo->n[k], -2, mo->ns + 1);
		mo->who[k] = pcb_alloc((mo->ns + 1) * sizeof *mo->who[k]);
	}
	c->mo[q] = mo;
	return mo;
}

// What ref_meets_grid tells of spot i of mo, at most most in its way.
static int memo_meets(const struct pnr *p, struct ref_memo *mo, size_t i,
		      int court, size_t *who, int most)
{
	int n = mo->n[court][i];

	if (n == -2) {
		n = ref_meets_grid(p, mo->sp[i].t, &mo->g, court,
				   mo->who[court][i], REF_GIVE);
		mo->n[court][i] = (signed char)n;
	}
	if (n > most) {
		return -1;
	}
	memcpy(who, mo->who[court][i], (size_t)(n > 0 ? n : 0) * sizeof *who);
	return n;
}

// The cheapest way, into m, to a spot for the designator of part q
// beside it, where at most most designators of other parts, of those
// not still pend, give way, each to a spot beside its own part: with
// off 1 or more, it off the courtyards, with off 2, they too; whether
// there is one.  What it reads is kept in c, if not NULL, for searches
// after while pend does not change but as designators move.
static int ref_find(struct pnr *p, size_t q, uint8_t *pend, int off, int most,
		    struct ref_moves *m, struct ref_cache *c)
{
	struct ref_cache own;
	struct ref_cache *use = c;
	uint8_t was = pend[q];
	struct ref_yield *y = NULL;
	struct ref_memo *mo = NULL;
	size_t ny = 0;

	pend[q] = 1;
	m->n = 0;
	if (!use) {
		cache_start(p, &own);
		use = &own;
	}
	mo = memo_of(p, q, pend, use);
	for (size_t i = 0; i < mo->ns && (!m->n || mo->sp[i].cost < m->cost);
	     i++) {
		size_t who[REF_GIVE];
		int n = memo_meets(p, mo, i, off > 0, who, most);
		struct ref_moves t = { { q }, { mo->sp[i] }, 1, mo->sp[i].cost };
		int ok = n >= 0;

		for (int j = 0; j < n && ok; j++) {
			ok = ref_give(ref_yield_of(p, who[j], &use->ss, pend,
						   off > 1, &y, &ny),
				      p->b.silkgap, &t);
		}
		if (ok && (!m->n || t.cost < m->cost)) {
			*m = t;
		}
	}
	pend[q] = was;
	for (size_t i = 0; i < ny; i++) {
		free(y[i].sp);
	}
	free(y);
	if (!c) {
		cache_end(p, &own);
	}
	return m->n > 0;
}

// The box of the designator of part q where it is, into t; whether it
// has one.
static int ref_box(struct pnr *p, size_t q, double t[4])
{
	struct pcb_strokes ss = { NULL, 0, NULL, 0 };
	int ok = 0;

	pcb_part_silk(&p->b, q, &ss);
	ok = pcb_ref_box(&ss, q, t);
	pcb_free_silk(&ss);
	return ok;
}

// The box of the spots of the designator of part q beside it, grown by
// how far a designator that gives way to it and what that one must
// clear may lie off them, into r: what a search for its spot reads.
static void ref_reach(struct pnr *p, size_t q, double r[4])
{
	size_t ns = 0;
	struct ref_spot *sp = ref_spots(p, q, NULL, &ns);
	double t[4];
	double far = p->b.silkgap + 1.0;

	if (ref_box(p, q, t)) {
		far += 3 * fmax(t[2] - t[0], t[3] - t[1]);
		memcpy(r, t, sizeof t);
	} else {
		r[0] = r[1] = HUGE_VAL;
		r[2] = r[3] = -HUGE_VAL;
	}
	for (size_t i = 0; i < ns; i++) {
		r[0] = fmin(r[0], sp[i].t[0]);
		r[1] = fmin(r[1], sp[i].t[1]);
		r[2] = fmax(r[2], sp[i].t[2]);
		r[3] = fmax(r[3], sp[i].t[3]);
	}
	free(sp);
	r[0] -= far;
	r[1] -= far;
	r[2] += far;
	r[3] += far;
}

// v as a run on the result reads it: written in mm to 0.000001
// (put_num) and read back.
static double as_written(double v)
{
	char buf[64];

	(void)snprintf(buf, sizeof buf, "%.6f", fabs(v) < 5e-7 ? 0.0 : v);
	return strtod(buf, NULL);
}

// Puts each part pnr placed where a run on the result reads it, for
// its designator to be judged there.
static void places_written(struct pnr *p)
{
	for (size_t i = 0; i < p->nplaced; i++) {
		struct pcb_part *pt = &p->b.part[p->placed[i]];

		pt->x = as_written(pt->x);
		pt->y = as_written(pt->y);
	}
}

// Puts the designator of part q at s, a ref line of pnr written for it,
// where a run on the result reads it.
static void ref_put(struct pnr *p, size_t q, const struct ref_spot *s)
{
	struct pcb_part *pt = &p->b.part[q];
	double *m = NULL;
	double t[4];

	p->refmoved = pcb_grow(p->refmoved, p->nrefmoved, sizeof *p->refmoved);
	m = p->refmoved[p->nrefmoved++];
	if (!ref_box(p, q, m)) {
		memcpy(m, s->t, 4 * sizeof *m);
	}
	m[0] = fmin(m[0], s->t[0]);
	m[1] = fmin(m[1], s->t[1]);
	m[2] = fmax(m[2], s->t[2]);
	m[3] = fmax(m[3], s->t[3]);
	pt->refmode = 1;
	pt->refx = as_written(s->x);
	pt->refy = as_written(s->y);
	pt->refrot = s->rot;
	if (ref_box(p, q, t)) {
		m[0] = fmin(m[0], t[0]);
		m[1] = fmin(m[1], t[1]);
		m[2] = fmax(m[2], t[2]);
		m[3] = fmax(m[3], t[3]);
	}
	if (!has_ref(p, q)) {
		p->refs = pcb_grow(p->refs, p->nrefs, sizeof *p->refs);
		p->refs[p->nrefs++] = q;
	}
}

// Makes the moves m; tells each out of the groups.
static void ref_move(struct pnr *p, const struct ref_moves *m)
{
	const struct pcb_part *pt = p->b.part;
	const struct pcb_part *a = &pt[m->part[0]];

	for (size_t i = 0; i < m->n; i++) {
		size_t q = m->part[i];

		ref_put(p, q, &m->to[i]);
		if (!p->partin || p->partin[q]) {
			continue;
		}
		if (i) {
			pnr_say("%s (%s): its designator moved to make room "
				"for that of %s (%s), out of the groups",
				pt[q].name, pcb_ref(&pt[q]), a->name,
				pcb_ref(a));
		} else {
			pnr_say("%s (%s): its designator moved off a silk "
				"fault, out of the groups",
				a->name, pcb_ref(a));
		}
	}
}

// Whether pnr placed part q.
static int placed_now(const struct pnr *p, size_t q)
{
	for (size_t i = 0; i < p->nplaced; i++) {
		if (p->placed[i] == q) {
			return 1;
		}
	}
	return 0;
}

// Gives part q, placed, its designator's spot: where it is if that is
// clear of all else but the designators of the parts pend, else beside
// it, off the courtyards (ref_move, told out of the groups); whether
// it found one.
static int ref_give_spot(struct pnr *p, size_t q, uint8_t *pend)
{
	struct pcb_strokes ss = pcb_silk(&p->b);
	struct ref_keep *k = NULL;
	struct ref_spot at;
	struct ref_moves m;
	size_t nk = 0;
	int ok = 0;

	if (ref_now(p, q, &ss, &at)) {
		k = ref_spot_keeps(p, q, &ss, pend, &at, 1, &nk);
		if (ref_meets(p, at.t, k, nk, 0, NULL, 0) == 0) {
			ref_put(p, q, &at);
			ok = 1;
		} else if (ref_find(p, q, pend, 2, 0, &m, NULL)) {
			ref_move(p, &m);
			ok = 1;
		}
	}
	free(k);
	pcb_free_silk(&ss);
	return ok;
}

// Gives each part that gets a ref line its designator's spot, in the
// order of the netlist (ref_give_spot), clear of all but the
// designators of the parts pnr placed that are yet to come: those are
// yet to find theirs, while the board's own are where they are.  One
// with no spot is left to ref_mend.
static void refs(struct pnr *p)
{
	const struct pcb *b = &p->b;
	uint8_t *pend = pcb_alloc(b->npart + 1);

	for (size_t q = 0; q < b->npart; q++) {
		pend[q] = (uint8_t)(gets_ref(p, q) && placed_now(p, q));
	}
	for (size_t q = 0; q < b->npart; q++) {
		if (!gets_ref(p, q)) {
			continue;
		}
		pend[q] = 0;
		(void)ref_give_spot(p, q, pend);
	}
	free(pend);
}

// Gives each placed part with no ref statement, its own or of pnr (with
// -g, of the groups), its designator's spot where it is clear of all
// else, else beside it off the courtyards (ref_give_spot), a ref line
// there, in the order of the netlist, again as long as any found one:
// so that a run on the result, whose refs finds none on the board as
// it is, writes none.  Whether any.
static int refs_settle(struct pnr *p)
{
	const struct pcb *b = &p->b;
	uint8_t *pend = pcb_alloc(b->npart + 1);
	int any = 0;
	int more = 1;

	memset(pend, 0, b->npart + 1);
	while (more) {
		more = 0;
		for (size_t q = 0; q < b->npart; q++) {
			const struct pcb_part *pt = &b->part[q];

			if (pt->placed && pt->fp && !pt->refline &&
			    (!p->partin || p->partin[q]) && !has_ref(p, q) &&
			    ref_give_spot(p, q, pend)) {
				more = any = 1;
			}
		}
	}
	free(pend);
	return any;
}

// A designator to move, and the cost of its way.
struct ref_turn {
	size_t part;
	double cost;
};

static int by_turn(const void *lhs, const void *rhs)
{
	const struct ref_turn *a = lhs;
	const struct ref_turn *c = rhs;

	if (a->cost != c->cost) {
		return a->cost < c->cost ? -1 : 1;
	}
	return (a->part > c->part) - (a->part < c->part);
}

// Tells that part q's designator has no spot beside it.
static void ref_none(const struct pnr *p, size_t q)
{
	pnr_say("%s (%s): no place for its designator beside it; left where "
		"it is, on a silk fault",
		p->b.part[q].name, pcb_ref(&p->b.part[q]));
}

// Tells each designator that found no spot when the faults were last
// mended (ref_mend) and that a silk fault of the check after, its n
// lines l, still names; each once.
static void ref_left(const struct pnr *p, char **l, size_t n)
{
	uint8_t *seen = NULL;

	if (!p->refnone) {
		return;
	}
	seen = pcb_alloc(p->b.npart + 1);
	for (size_t i = 0; i < n; i++) {
		long q = 0;

		memset(seen, 0, p->b.npart + 1);
		while ((q = ref_to_move_but(p, l[i], seen)) >= 0) {
			seen[q] = 1;
			if (p->refnone[q]) {
				p->refnone[q] = 0;
				ref_none(p, (size_t)q);
			}
		}
	}
	free(seen);
}

// Whether a designator moved within r, what a search for part q's spot
// reads (ref_reach), since q's last found no spot with none other
// pending near (refalone); yes if it never did.
static int moved_near(const struct pnr *p, size_t q, const double r[4])
{
	if (!p->refalone || !p->refalone[q]) {
		return 1;
	}
	for (size_t m = p->refalone[q] - 1; m < p->nrefmoved; m++) {
		if (box_gap(r, p->refmoved[m]) <= 0) {
			return 1;
		}
	}
	return 0;
}

// Whether a search for part q's spot finds none, as when it last found
// none with none other pending near: nothing moved near it since, and
// none of the parts pend but q is near it now.
static int ref_futile(struct pnr *p, size_t q, const uint8_t *pend)
{
	double r[4];

	if (!p->refalone || !p->refalone[q]) {
		return 0;
	}
	ref_reach(p, q, r);
	if (moved_near(p, q, r)) {
		return 0;
	}
	for (size_t o = 0; o < p->b.npart; o++) {
		double t[4];

		if (o != q && pend[o] && ref_box(p, o, t) &&
		    box_gap(r, t) <= 0) {
			return 0;
		}
	}
	return 1;
}

// Moves each designator of the parts pend that it can to a spot beside
// its part, by the first of the ways that has one (ref_mend), the
// moved no longer pend; whether any moved.  One whose search is futile
// is not tried.
static int ref_ways(struct pnr *p, uint8_t *pend, struct ref_turn *turn)
{
	static const int ways[5][2] = { { 2, 0 },
					{ 2, REF_GIVE },
					{ 1, REF_GIVE },
					{ 0, 0 },
					{ 0, REF_GIVE } };
	const struct pcb *b = &p->b;
	struct ref_cache cache;
	int any = 0;

	cache_start(p, &cache);
	for (int way = 0; way < 5; way++) {
		int off = ways[way][0];
		int most = ways[way][1];
		size_t nt = 0;

		for (size_t q = 0; q < b->npart; q++) {
			struct ref_moves m;

			if (!pend[q] || ref_futile(p, q, pend) ||
			    !ref_find(p, q, pend, off, most, &m, &cache)) {
				continue;
			}
			if (!most) {
				pend[q] = 0;
				any = 1;
				ref_move(p, &m);
				continue;
			}
			turn[nt].part = q;
			turn[nt++].cost = m.cost;
		}
		if (nt) {
			qsort(turn, nt, sizeof *turn, by_turn);
		}
		for (size_t i = 0; i < nt; i++) {
			size_t q = turn[i].part;
			struct ref_moves m;

			if (ref_find(p, q, pend, off, most, &m, &cache)) {
				pend[q] = 0;
				any = 1;
				ref_move(p, &m);
			}
		}
	}
	cache_end(p, &cache);
	return any;
}

// Whether the designator of part a is where that of w is.
static int ref_same(const struct pcb_part *a, const struct pcb_part *w)
{
	return a->refmode == w->refmode && a->refx == w->refx &&
	       a->refy == w->refy && a->refrot == w->refrot;
}

// Puts the designator of part q back as was has it, at the start of
// ref_mend, when pnr gave the first nrefs0 of its ref lines (refs).
static void ref_back(struct pnr *p, size_t q, const struct pcb_part *was,
		     size_t nrefs0)
{
	struct pcb_part *pt = &p->b.part[q];
	double t[4];
	double *m = NULL;
	int had = ref_box(p, q, t);

	pt->refmode = was->refmode;
	pt->refx = was->refx;
	pt->refy = was->refy;
	pt->refrot = was->refrot;
	for (size_t i = nrefs0; i < p->nrefs; i++) {
		if (p->refs[i] == q) {
			memmove(&p->refs[i], &p->refs[i + 1],
				(p->nrefs - i - 1) * sizeof *p->refs);
			p->nrefs--;
			break;
		}
	}
	p->refmoved = pcb_grow(p->refmoved, p->nrefmoved, sizeof *p->refmoved);
	m = p->refmoved[p->nrefmoved++];
	if (!ref_box(p, q, m)) {
		memcpy(m, t, sizeof t);
	} else if (had) {
		m[0] = fmin(m[0], t[0]);
		m[1] = fmin(m[1], t[1]);
		m[2] = fmax(m[2], t[2]);
		m[3] = fmax(m[3], t[3]);
	}
}

// Whether a part but q whose designator box is in box (none: box[0]
// HUGE_VAL) lies within what a search for q's spot reads (ref_reach).
static int pend_near(struct pnr *p, size_t q, double (*box)[4])
{
	double r[4];

	ref_reach(p, q, r);
	for (size_t o = 0; o < p->b.npart; o++) {
		if (o != q && box[o][0] != HUGE_VAL &&
		    box_gap(r, box[o]) <= 0) {
			return 1;
		}
	}
	return 0;
}

// With -g, into *n boxes, where each designator of a part the board
// had placed before was then and is no longer: room the run may have
// left.
static double (*ref_room(struct pnr *p, size_t *n))[4]
{
	struct pcb *b = &p->b;
	double(*left)[4] = NULL;

	*n = 0;
	for (size_t o = 0; o < b->npart; o++) {
		struct pcb_part now = b->part[o];
		double t[4];
		double c[4];
		int had = 0;

		if (!p->part0[o].placed || !p->part0[o].fp ||
		    (ref_same(&now, &p->part0[o]) && now.x == p->part0[o].x &&
		     now.y == p->part0[o].y && now.rot == p->part0[o].rot)) {
			continue;
		}
		b->part[o] = p->part0[o];
		had = ref_box(p, o, t);
		b->part[o] = now;
		if (had && (!ref_box(p, o, c) || memcmp(t, c, sizeof t))) {
			left = pcb_grow(left, *n, sizeof *left);
			memcpy(left[(*n)++], t, sizeof t);
		}
	}
	return left;
}

// Whether a search for the spot of part q's designator may take room
// some of the nleft boxes left (ref_room): one of them within rule
// silkgap of a spot beside its part, or within that and its text's
// height of a designator in the way of one, which may give way by
// that much (ref_ways); ref the box of each part's designator (none:
// its first HUGE_VAL), span the most any is wide and high together.
static int room_near(struct pnr *p, size_t q, double (*left)[4], size_t nleft,
		     double (*ref)[4], double span)
{
	const struct pcb *b = &p->b;
	double gap = b->silkgap;
	size_t ns = 0;
	struct ref_spot *sp = ref_spots(p, q, NULL, &ns);
	double w[4];
	int near = 0;

	spots_box(sp, ns, w);
	free(sp);
	if (!ns) {
		return 0;
	}
	// None near enough for a designator in the way to reach: none.
	for (size_t m = 0; m < nleft && !near; m++) {
		near = box_gap(w, left[m]) < 2 * (gap + span);
	}
	if (!near) {
		return 0;
	}
	near = 0;
	for (size_t m = 0; m < nleft && !near; m++) {
		near = box_gap(w, left[m]) < gap;
	}
	for (size_t o = 0; o < b->npart && !near; o++) {
		const double *t = ref[o];
		double h = fmin(t[2] - t[0], t[3] - t[1]);

		if (o == q || t[0] == HUGE_VAL || box_gap(w, t) >= gap) {
			continue;
		}
		for (size_t m = 0; m < nleft && !near; m++) {
			near = box_gap(t, left[m]) < gap + h;
		}
	}
	return near;
}

// With -g, marks the parts whose designators may move off a silk fault
// while those of the check after of file, its n lines l, are mended
// (p->refmay): those of the groups, those a silk fault names that the
// board did not have before (but for the height of its text), and
// those an old one names whose search for a spot may take room a
// designator the board had placed before left (room_near), as a run on
// the whole board would.  Any may give way to them.
static void ref_may(struct pnr *p, char **l, size_t n, const char *file)
{
	size_t np = p->b.npart;
	uint8_t *seen = NULL;
	double(*left)[4] = NULL;
	double(*ref)[4] = NULL;
	double span = 0;
	size_t nleft = 0;

	if (!p->partin) {
		return;
	}
	if (!p->refmay) {
		p->refmay = pcb_alloc(np + 1);
	}
	memcpy(p->refmay, p->partin, np);
	for (size_t i = 0; i < n; i++) {
		const char *s = l[i];
		long q = 0;

		if (!is_silk(l[i]) || strstr(l[i], "rule silktext") ||
		    silk_before(p, l[i], file)) {
			continue;
		}
		while ((q = ref_named(p, &s)) != -2) {
			if (q >= 0) {
				p->refmay[q] = 1;
			}
		}
	}
	left = ref_room(p, &nleft);
	if (!nleft) {
		return;
	}
	seen = pcb_alloc(np + 1);
	memset(seen, 0, np + 1);
	ref = pcb_alloc((np + 1) * sizeof *ref);
	for (size_t o = 0; o < np; o++) {
		if (!p->b.part[o].placed || !p->b.part[o].fp ||
		    !ref_box(p, o, ref[o])) {
			ref[o][0] = HUGE_VAL;
			continue;
		}
		span = fmax(span,
			    ref[o][2] - ref[o][0] + ref[o][3] - ref[o][1]);
	}
	for (size_t i = 0; i < n; i++) {
		const char *s = l[i];
		long q = 0;

		if (!is_silk(l[i]) || strstr(l[i], "rule silktext")) {
			continue;
		}
		while ((q = ref_named(p, &s)) != -2) {
			if (q < 0 || p->refmay[q] || seen[q]) {
				continue;
			}
			seen[q] = 1;
			p->refmay[q] = (uint8_t)room_near(p, (size_t)q, left,
							  nleft, ref, span);
		}
	}
	free(ref);
	free(left);
	free(seen);
}

// Moves each designator that a silk fault of the check after of file,
// its n lines l, names (ref_to_move; with -g, of those that may move,
// ref_may) to a spot beside its part, by the first
// of the ways that has one: off the courtyards before over them, where
// no other gives way before where some do: without, in the order of the
// netlist, with, the cheapest first.  A designator that finds no spot
// stays where it is: of a fault that names it another part the fault
// names moves instead (ref_to_move_but); one that moved, now nearer a
// designator that stays than rule silkgap, moves again, clear of it, or
// with no such spot goes back where it was and stays; and each that
// stays, but one that only gave way, is tried again alone, in the order
// of the netlist, but where nothing moved near it since it last found
// no spot so.  Marks each with no such spot, left where it is, for
// ref_left; whether any moved.  What it moves depends on the board and
// l alone, not on earlier calls (refalone only spares searches that
// would find nothing), so that a run on the result, which l leaves
// unchanged, moves none.
static int ref_mend(struct pnr *p, char **l, size_t n, const char *file)
{
	const struct pcb *b = &p->b;
	uint8_t *first = pcb_alloc(b->npart + 1);
	uint8_t *pend = pcb_alloc(b->npart + 1);
	uint8_t *stay = pcb_alloc(b->npart + 1);
	uint8_t *done = pcb_alloc(b->npart + 1);
	struct ref_turn *turn = pcb_alloc((b->npart + 1) * sizeof *turn);
	struct pcb_part *was = pcb_alloc((b->npart + 1) * sizeof *was);
	double(*box)[4] = pcb_alloc((b->npart + 1) * sizeof *box);
	size_t nrefs0 = p->nrefs;
	int any = 0;
	int more = 1;

	memset(first, 0, b->npart + 1);
	memset(stay, 0, b->npart + 1);
	memset(done, 0, b->npart + 1);
	memset(pend, 0, b->npart + 1);
	if (!p->refnone) {
		p->refnone = pcb_alloc(b->npart + 1);
		p->refalone = pcb_alloc((b->npart + 1) * sizeof *p->refalone);
		memset(p->refalone, 0, (b->npart + 1) * sizeof *p->refalone);
	}
	ref_may(p, l, n, file);
	for (size_t i = 0; i < n; i++) {
		long q = ref_to_move(p, l[i]);

		if (q >= 0) {
			first[q] = 1;
		}
	}
	memcpy(was, b->part, b->npart * sizeof *was);
	while (more) {
		size_t j0 = p->nrefmoved;

		more = 0;
		// Of a fault whose part stays, another part it names moves.
		for (size_t i = 0; i < n; i++) {
			long q = ref_to_move_but(p, l[i], stay);

			if (q >= 0 && !first[q]) {
				first[q] = 1;
			}
		}
		for (size_t q = 0; q < b->npart; q++) {
			pend[q] = first[q] && !stay[q] && !done[q];
			done[q] = done[q] || pend[q];
			if (!(pend[q] && ref_box(p, q, box[q]))) {
				box[q][0] = HUGE_VAL;
			}
		}
		any |= ref_ways(p, pend, turn);
		for (size_t q = 0; q < b->npart; q++) {
			if (pend[q]) {
				stay[q] = 1;
				more = 1;
				// Found none with no other pending near: alone
				// it finds none either, till one moves near.
				if (!pend_near(p, q, box)) {
					p->refalone[q] = j0 + 1;
				}
			}
		}
		for (size_t q = 0; q < b->npart; q++) {
			pend[q] = 0;
		}
	}
	// Moved while one that stays still pended, and now too near it:
	// moved again, clear of it, as often as one gives way.
	for (int r = 0; r <= REF_GIVE; r++) {
		int near = 0;

		for (size_t q = 0; q < b->npart; q++) {
			if (!(stay[q] && ref_box(p, q, box[q]))) {
				box[q][0] = HUGE_VAL;
			}
		}
		for (size_t q = 0; q < b->npart; q++) {
			double t[4];
			const struct pcb_part *a = &b->part[q];

			pend[q] = 0;
			if (stay[q] || ref_same(a, &was[q]) ||
			    !ref_box(p, q, t)) {
				continue;
			}
			for (size_t o = 0; o < b->npart && !pend[q]; o++) {
				pend[q] = box[o][0] != HUGE_VAL &&
					  box_gap(t, box[o]) < b->silkgap;
			}
			near |= pend[q];
		}
		if (!near) {
			break;
		}
		any |= ref_ways(p, pend, turn);
		// One with no spot clear of them goes back where it was and
		// stays, as when it was tried with those that stay in its way;
		// one no fault named, that only gave way, is then off all
		// faults (2: kept clear of, but not tried again or told).
		for (size_t q = 0; q < b->npart; q++) {
			if (pend[q]) {
				ref_back(p, q, &was[q], nrefs0);
				stay[q] = first[q] ? 1 : 2;
				pend[q] = 0;
			}
		}
	}
	// Each that stays, tried again alone, may find a spot now that
	// none other pends; not if nothing moved near it since it last
	// found none so.
	for (size_t q = 0; q < b->npart; q++) {
		pend[q] = 0;
		if (stay[q] != 1) {
			continue;
		}
		pend[q] = 1;
		if (ref_futile(p, q, pend)) {
			pend[q] = 0;
			continue;
		}
		if (ref_ways(p, pend, turn)) {
			stay[q] = 0;
			any = 1;
		} else {
			p->refalone[q] = p->nrefmoved + 1;
		}
		pend[q] = 0;
	}
	// Moved, but not all back where they were.
	any = 0;
	for (size_t q = 0; q < b->npart && !any; q++) {
		any = !ref_same(&b->part[q], &was[q]);
	}
	// Told by ref_left if a fault of the check after still names it.
	for (size_t q = 0; q < b->npart; q++) {
		p->refnone[q] = stay[q] == 1;
	}
	free(box);
	free(was);
	free(turn);
	free(done);
	free(stay);
	free(pend);
	free(first);
	return any;
}

// ---- Writing

// Writes v in mm, to 0.000001, without trailing zeros.
static void put_num(FILE *f, double v)
{
	char buf[64];
	size_t n = 0;

	(void)snprintf(buf, sizeof buf, "%.6f", fabs(v) < 5e-7 ? 0.0 : v);
	n = strlen(buf);
	while (n && buf[n - 1] == '0') {
		buf[--n] = 0;
	}
	if (n && buf[n - 1] == '.') {
		buf[--n] = 0;
	}
	(void)fprintf(f, " %s", buf);
}

// Writes a word, quoted if it holds a blank, a quote or #.
static void put_word(FILE *f, const char *w)
{
	if (!*w || strpbrk(w, " \t\"#")) {
		(void)fputs(" \"", f);
		for (; *w; w++) {
			if (*w == '"') {
				(void)fputc('"', f);
			}
			(void)fputc(*w, f);
		}
		(void)fputc('"', f);
	} else {
		(void)fprintf(f, " %s", w);
	}
}

static const struct pcb *sorting_board;

static int by_net_name(const void *lhs, const void *rhs)
{
	const int *a = lhs;
	const int *c = rhs;
	int k = strcmp(sorting_board->net[a[0]].name,
		       sorting_board->net[c[0]].name);

	return k ? k : (a[1] > c[1]) - (a[1] < c[1]);
}

// Writes the result into f: the source's bytes, a newline if it ends
// without, then the part lines, then per net by name its vias and
// tracks.
// Writes the result to f, the line of each track pnr laid into tline;
// whether it could.
// Writes the ref statement of part q, with no line end.
static void put_ref(FILE *f, const struct pcb_part *q)
{
	(void)fputs("ref", f);
	put_word(f, q->name);
	put_num(f, q->refx);
	put_num(f, q->refy);
	if (q->refsize > 0) {
		(void)fputs(" size", f);
		put_num(f, q->refsize);
	}
	if (q->refrot) {
		(void)fprintf(f, " rot %d", q->refrot);
	}
	if (q->refside) {
		(void)fputs(q->refside == 2 ? " bottom" : " top", f);
	}
}

// The part pnr gives a ref line whose own ref statement starts at line,
// or SIZE_MAX if none.
static size_t ref_at(const struct pnr *p, int line)
{
	for (size_t i = 0; i < p->nrefs; i++) {
		if (p->b.part[p->refs[i]].refline == line) {
			return p->refs[i];
		}
	}
	return SIZE_MAX;
}

// Writes the source's bytes, each ref statement of a part pnr gives a
// ref line replaced by it, the statement's other lines left empty.
static void write_text(const struct pnr *p, FILE *f)
{
	size_t i = 0;
	int line = 1;
	int skip = 0; // In a statement replaced, on its next line.

	while (i < p->len) {
		size_t e = i;
		size_t m = 0;
		size_t q = 0;

		while (e < p->len && p->text[e] != '\n') {
			e++;
		}
		m = e;
		while (m > i && p->text[m - 1] == '\r') {
			m--;
		}
		q = skip ? SIZE_MAX : ref_at(p, line);
		if (q != SIZE_MAX) {
			put_ref(f, &p->b.part[q]);
		} else if (!skip) {
			(void)fwrite(p->text + i, 1, m - i, f);
		}
		if (q != SIZE_MAX || skip) {
			skip = m > i && p->text[m - 1] == '\\';
		}
		(void)fwrite(p->text + m, 1, e - m + (e < p->len), f);
		i = e + 1;
		line++;
	}
}

static int write_result(const struct pnr *p, FILE *f, int *tline)
{
	const struct pcb *b = &p->b;
	size_t nt = b->ntrack - p->ntrack0;
	size_t nv = b->nvia - p->nvia0;
	int(*o)[2] = NULL;
	size_t no = 0;
	int line = 0; // The lines written.

	write_text(p, f);
	if (!p->nplaced && !p->nrefs && !nt && !nv) {
		return !ferror(f);
	}
	for (size_t i = 0; i < p->len; i++) {
		line += p->text[i] == '\n';
	}
	if (p->len && p->text[p->len - 1] != '\n') {
		(void)fputc('\n', f);
		line++;
	}
	line += (int)p->nplaced;
	for (size_t i = 0; i < p->nrefs; i++) {
		line += !b->part[p->refs[i]].refline;
	}
	for (size_t i = 0; i < p->nplaced; i++) {
		const struct pcb_part *q = &b->part[p->placed[i]];

		(void)fputs("part", f);
		put_word(f, q->name);
		put_num(f, q->x);
		put_num(f, q->y);
		if (q->rot) {
			(void)fprintf(f, " rot %d", q->rot);
		}
		if (q->bottom) {
			(void)fputs(" bottom", f);
		}
		(void)fputc('\n', f);
	}
	for (size_t i = 0; i < p->nrefs; i++) {
		const struct pcb_part *q = &b->part[p->refs[i]];

		if (!q->refline) {
			put_ref(f, q);
			(void)fputc('\n', f);
		}
	}
	o = pcb_alloc((nt + nv + 1) * sizeof *o);
	for (size_t i = 0; i < nv; i++) {
		o[no][0] = b->via[p->nvia0 + i].net;
		o[no++][1] = (int)i;
	}
	for (size_t i = 0; i < nt; i++) {
		o[no][0] = b->track_[p->ntrack0 + i].net;
		o[no++][1] = (int)(nv + i);
	}
	sorting_board = b;
	qsort(o, no, sizeof *o, by_net_name);
	for (size_t i = 0; i < no; i++) {
		if (o[i][1] < (int)nv) {
			const struct pcb_via *v =
				&b->via[p->nvia0 + (size_t)o[i][1]];

			(void)fputs("via", f);
			put_word(f, b->net[v->net].name);
			put_num(f, v->x);
			put_num(f, v->y);
			(void)fputc('\n', f);
		} else {
			const struct pcb_track *t =
				&b->track_[p->ntrack0 + (size_t)o[i][1] - nv];

			tline[(size_t)o[i][1] - nv] = line + (int)i + 1;
			(void)fputs("track", f);
			put_word(f, b->net[t->net].name);
			(void)fprintf(f, " %s", pcb_layer_name(b, t->layer));
			for (size_t k = 0; k < t->n; k++) {
				put_num(f, t->xy[2 * k]);
				put_num(f, t->xy[(2 * k) + 1]);
			}
			if (fabs(t->w - b->net[t->net].width) > 5e-4) {
				(void)fputs(" width", f);
				put_num(f, t->w);
			}
			(void)fputc('\n', f);
		}
	}
	free((void *)o);
	return !ferror(f);
}

// ---- The brief (-n)

#define BRIEF_NEAR 5.0 // Parts this near what the groups hold are told, mm.

// Whether net n has a pour or plane.
static int poured(const struct pcb *b, int n)
{
	for (size_t i = 0; i < b->npour; i++) {
		if (b->pour[i].net == n) {
			return 1;
		}
	}
	return 0;
}

// Prints the place of placed part q: at X Y and its words.
static void brief_place(const struct pcb_part *q)
{
	(void)fputs(" at", stdout);
	put_num(stdout, q->x);
	put_num(stdout, q->y);
	if (q->rot) {
		printf(" rot %d", q->rot);
	}
	printf("%s%s%s", q->bottom ? " bottom" : "", q->solid ? " solid" : "",
	       q->overedge ? " overedge" : "");
}

// The name of pin num of part q by its netlist key pins, or NULL; into
// buf of n.
static const char *pin_label(const struct pcb_part *q, const char *num,
			     char *buf, size_t n)
{
	const char *s = q->pins;

	while (s && *s) {
		size_t len = strcspn(s, ",");
		const char *colon = NULL;

		for (const char *c = s; c < s + len; c++) {
			colon = *c == ':' ? c : colon;
		}
		if (colon && strlen(num) == (size_t)(s + len - colon - 1) &&
		    !strncmp(colon + 1, num, strlen(num)) &&
		    (size_t)(colon - s) < n) {
			memcpy(buf, s, (size_t)(colon - s));
			buf[colon - s] = 0;
			return buf;
		}
		s += len + (s[len] == ',');
	}
	return NULL;
}

// Prints the brief of the groups: their parts, layout notes, nets, and
// the parts placed near them.
static void brief(const struct pnr *p)
{
	const struct pcb *b = &p->b;
	double(*box)[4] = NULL; // What the groups hold, placed.
	size_t nbox = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		if (!p->partin[q]) {
			continue;
		}
		printf("part %s %s %s", pt->name, pcb_ref(pt),
		       pt->fpname ? pt->fpname : "-");
		if (pt->placed) {
			brief_place(pt);
		} else {
			(void)fputs(" unplaced", stdout);
		}
		(void)fputc(':', stdout);
		for (size_t k = 0; pt->fp && k < pt->fp->npad; k++) {
			const char *num = pt->fp->pad[k].name;
			int n = pcb_net_of(b, q, k);
			char lb[256];
			const char *name = pin_label(pt, num, lb, sizeof lb);
			int first = 1;

			for (size_t e = 0; e < k && first; e++) {
				first = strcmp(pt->fp->pad[e].name, num) != 0;
			}
			if (!first || !*num) {
				continue;
			}
			printf(" %s", num);
			if (name && strcmp(name, num) != 0) {
				printf(":%s", name);
			}
			printf("=%s", n >= 0 ? b->net[n].name : "-");
		}
		(void)fputc('\n', stdout);
	}
	for (size_t i = 0; i < b->nlayout; i++) {
		const char *g = b->layout[2 * i];

		for (size_t k = 0; k < p->ngroup; k++) {
			if (pcb_in_group(g, p->group[k]) ||
			    pcb_in_group(p->group[k], g)) {
				printf("note %s %s\n", g,
				       b->layout[(2 * i) + 1]);
				break;
			}
		}
	}
	for (size_t n = 0; n < b->nnet; n++) {
		const struct pcb_net *t = &b->net[n];
		size_t out = 0;
		size_t nt = 0;
		size_t nv = 0;

		if (!p->netin[n]) {
			continue;
		}
		for (size_t j = 0; j < t->nend; j++) {
			out += !p->partin[t->end[j].part] &&
			       b->part[t->end[j].part].placed;
		}
		for (size_t i = 0; i < b->ntrack; i++) {
			nt += b->track_[i].net == (int)n;
		}
		for (size_t i = 0; i < b->nvia; i++) {
			nv += b->via[i].net == (int)n;
		}
		printf("net %s: %zu pads, %zu placed outside; %zu tracks, "
		       "%zu vias",
		       t->name, t->nend, out, nt, nv);
		for (size_t i = 0; i < b->npour; i++) {
			if (b->pour[i].net == (int)n) {
				printf("; %s %s",
				       b->pour[i].plane ? "plane" : "pour",
				       pcb_layer_name(b, b->pour[i].layer));
			}
		}
		(void)fputc('\n', stdout);
	}
	// What the groups hold: their parts placed, and the placed pads of
	// their nets but those of a pour or plane.
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		if (!pt->placed) {
			continue;
		}
		if (p->partin[q]) {
			box = pcb_grow((void *)box, nbox, sizeof *box);
			pcb_court(pt, box[nbox++]);
			continue;
		}
		for (size_t k = 0; k < pt->fp->npad; k++) {
			int n = pcb_net_of(b, q, k);
			struct pcb_spot s;

			if (n < 0 || !p->netin[n] || poured(b, n)) {
				continue;
			}
			pcb_spot(b, pt, k, &s);
			box = pcb_grow((void *)box, nbox, sizeof *box);
			box[nbox][0] = s.x - (s.w / 2);
			box[nbox][1] = s.y - (s.h / 2);
			box[nbox][2] = s.x + (s.w / 2);
			box[nbox++][3] = s.y + (s.h / 2);
		}
	}
	if (!nbox) {
		printf("near: nothing placed in the groups or on their nets\n");
	}
	for (size_t q = 0; nbox && q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];
		double c[4];
		int near = 0;
		int any = 0;

		if (!pt->placed || p->partin[q]) {
			continue;
		}
		pcb_court(pt, c);
		for (size_t i = 0; i < nbox && !near; i++) {
			near = box_gap(c, box[i]) <= BRIEF_NEAR;
		}
		if (!near) {
			continue;
		}
		printf("near %s %s %s", pt->name, pcb_ref(pt),
		       pt->fpname ? pt->fpname : "-");
		brief_place(pt);
		for (size_t k = 0; k < pt->fp->npad; k++) {
			int n = pcb_net_of(b, q, k);
			int seen = 0;

			for (size_t e = 0; e < k && n >= 0; e++) {
				seen |= pcb_net_of(b, q, e) == n;
			}
			if (n >= 0 && p->netin[n] && !seen) {
				printf("%s%s", any ? "," : " on ",
				       b->net[n].name);
				any = 1;
			}
		}
		(void)fputc('\n', stdout);
	}
	free((void *)box);
}

// Reads the source's bytes.
static void read_text(struct pnr *p)
{
	FILE *f = fopen(p->src, "rb");
	size_t cap = 0;

	if (!f) {
		pcb_die("pnr: %s: cannot read", p->src);
	}
	for (;;) {
		size_t got = 0;

		cap = cap ? 2 * cap : 65536;
		p->text = realloc(p->text, cap + 1);
		if (!p->text) {
			pcb_die("pnr: out of memory");
		}
		got = fread(p->text + p->len, 1, cap - p->len, f);
		p->len += got;
		if (p->len < cap) {
			break;
		}
	}
	(void)fclose(f);
	p->lines = 0;
	for (size_t i = 0; i < p->len; i++) {
		p->lines += p->text[i] == '\n';
	}
	p->lines += p->len && p->text[p->len - 1] != '\n';
}

// Whether the last line of the source goes on with a backslash.
static int ends_open(const struct pnr *p)
{
	size_t n = p->len;

	while (n && (p->text[n - 1] == '\n' || p->text[n - 1] == '\r')) {
		n--;
	}
	return n && p->text[n - 1] == '\\';
}

// name with .fail before its .pcb (or after it).
static char *fail_name(const char *name)
{
	size_t n = strlen(name);
	char *s = pcb_alloc(n + 8);

	if (n > 4 && !strcmp(name + n - 4, ".pcb")) {
		(void)snprintf(s, n + 8, "%.*s.fail.pcb", (int)(n - 4), name);
	} else {
		(void)snprintf(s, n + 8, "%s.fail", name);
	}
	return s;
}

// The directory of path, with its slash, or "".
static char *dir_of(const char *path)
{
	const char *s = strrchr(path, '/');
	size_t n = s ? (size_t)(s - path) + 1 : 0;
	char *d = pcb_alloc(n + 1);

	memcpy(d, path, n);
	d[n] = 0;
	return d;
}

// Whether directories a and c (with their slash, "" for the current
// one) are one directory, however spelled.
static int same_dir(const char *a, const char *c)
{
	struct stat sa;
	struct stat sc;

	return stat(*a ? a : ".", &sa) == 0 && stat(*c ? c : ".", &sc) == 0 &&
	       sa.st_dev == sc.st_dev && sa.st_ino == sc.st_ino;
}

// Of a fault told at rest (":LINE: ..."), of a track pnr laid, the
// connection its way made and the hint line that shaped it: words to
// append to the fault, "" for none.
static const char *way_said(const struct pnr *p, const char *rest)
{
	static char buf[1024];
	char end[2][512];
	const struct pcb *b = &p->b;
	long line = strtol(rest + 1, NULL, 10);
	size_t w = SIZE_MAX;
	int n = 0;

	for (size_t i = 0; p->tline && i < b->ntrack - p->ntrack0; i++) {
		if (p->tline[i] == line) {
			w = p->tway[i];
		}
	}
	if (rest[0] != ':' || w == SIZE_MAX) {
		return "";
	}
	for (int e = 0; e < 2; e++) {
		const struct pcb_end *d = &p->wpad[w][e];

		if (d->part == SIZE_MAX) {
			(void)snprintf(end[e], sizeof end[e], "%s",
				       e ? "its net's copper" : "copper");
		} else {
			(void)snprintf(end[e], sizeof end[e], "%s.%s",
				       b->part[d->part].name,
				       b->part[d->part].fp->pad[d->pad].name);
		}
	}
	n = snprintf(buf, sizeof buf, "; laid by pnr from %s to %s", end[0],
		     end[1]);
	if (p->whint[w] && n > 0 && (size_t)n < sizeof buf) {
		(void)snprintf(buf + n, sizeof buf - (size_t)n,
			       ", shaped by %s:%d", p->hints, p->whint[w]);
	}
	return buf;
}

// Prints the faults of the result the run answers for and those it
// passes as the board's before outside the groups, those the source
// had marked (before pnr), with name for the temporary file's; returns
// how many.
static size_t tell(const struct pnr *p, char **l, size_t n, const char *tmp,
		   const char *name, char **before, size_t nb)
{
	size_t faults = 0;

	for (size_t i = 0; i < n; i++) {
		const char *rest = after_file(l[i], tmp);
		int old = 0;

		if (!is_ours(p, l[i], tmp) && !is_standing(p, l[i], tmp)) {
			continue;
		}
		faults++;
		for (size_t k = 0; k < nb && !old; k++) {
			old = is_fault(before[k]) &&
			      !strcmp(after_file(before[k], p->src), rest);
		}
		printf("%s%s%s%s\n", name, rest, old ? " (before pnr)" : "",
		       way_said(p, rest));
	}
	return faults;
}

// Prints the notes of the result (pcbcheck's, of file, in l) at the
// lines pnr wrote, past line last of the source, with name for the
// file's; returns how many.
static size_t tell_notes(const struct pnr *p, char **l, size_t n,
			 const char *file, const char *name, int last)
{
	size_t notes = 0;

	for (size_t i = 0; i < n; i++) {
		const char *rest = after_file(l[i], file);

		if (!strncmp(l[i], "note ", 5) && rest[0] == ':' &&
		    strtol(rest + 1, NULL, 10) > last) {
			printf("%s%s%s\n", name, rest, way_said(p, rest));
			notes++;
		}
	}
	return notes;
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pnr [-n] [-h hints] [-o out.pcb] [-L lib]... "
		"[-g group]... board.pcb";
	struct pnr p;
	int given = 0;
	int only_brief = 0;
	int i = 1;
	char **before = NULL;
	size_t nb = 0;
	int st = 0;
	int ok = 0;
	char *dir = NULL;
	char *tmp = NULL;
	char *fail = NULL;
	FILE *f = NULL;
	char **after = NULL;
	size_t na = 0;
	size_t nt = 0;
	uint8_t *joined = NULL;
	int last = 0; // The source's last line.

	memset(&p, 0, sizeof p);
	catch_stops();
	p.self = argv[0];
	p.budget = BUDGET;
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-n")) {
			only_brief = 1;
		} else if (!strcmp(argv[i], "-h") && i + 1 < argc) {
			p.hints = argv[++i];
			given = 1;
		} else if (!strcmp(argv[i], "-o") && i + 1 < argc) {
			p.out = argv[++i];
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			p.lib = (char **)pcb_grow((void *)p.lib, p.nlib,
						  sizeof *p.lib);
			p.lib[p.nlib++] = argv[++i];
			pcb_add_lib(&p.b, argv[i]);
		} else if (!strcmp(argv[i], "-g") && i + 1 < argc) {
			p.group = (char **)pcb_grow((void *)p.group, p.ngroup,
						    sizeof *p.group);
			p.group[p.ngroup++] = argv[++i];
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1 || (only_brief && !p.ngroup)) {
		pcb_die("%s", usage);
	}
	p.src = argv[i];
	p.out = p.out ? p.out : p.src;
	dir = dir_of(p.src);
	{
		char *od = dir_of(p.out);

		if (!same_dir(od, dir)) {
			pcb_die("pnr: %s: not in the directory of %s, which "
				"its netlist and footprints are found from",
				p.out, p.src);
		}
		free(od);
	}
	if (!p.hints) {
		size_t n = strlen(p.src);
		char *h = pcb_alloc(n + 5);

		if (n > 4 && !strcmp(p.src + n - 4, ".pcb")) {
			(void)snprintf(h, n + 5, "%.*s.pnr", (int)(n - 4),
				       p.src);
		} else {
			(void)snprintf(h, n + 5, "%s.pnr", p.src);
		}
		p.hints = h;
	}
	read_text(&p);
	if (ends_open(&p)) {
		pcb_die("%s:%d: the last line goes on with a backslash", p.src,
			p.lines);
	}
	read_hints(&p, given);
	p.b.unplaced = 1;
	pcb_read(&p.b, p.src);
	if (p.b.failed) {
		return EXIT_FAILURE;
	}
	resolve(&p);
	if (!scope(&p)) {
		p.failed = 1;
	}
	if (only_brief) {
		if (!p.failed) {
			brief(&p);
		}
		return p.failed ? EXIT_FAILURE : EXIT_SUCCESS;
	}
	for (size_t q = 0; q < p.b.npart; q++) {
		if (!p.b.part[q].placed && !p.b.part[q].fp &&
		    (!p.partin || p.partin[q])) {
			pnr_say("%s (%s): no footprint to place it with",
				p.b.part[q].name, pcb_ref(&p.b.part[q]));
			p.failed = 1;
		}
	}
	if (p.failed) {
		return EXIT_FAILURE;
	}
	// A run places a small section, not a whole block.
	{
		size_t n = 0;

		for (size_t q = 0; q < p.b.npart; q++) {
			n += (size_t)to_place(&p, q);
		}
		if (n > PNR_MOST_PLACED) {
			pnr_say("%s: %zu parts to place, more than %d in one "
				"run: place a section at a time (-g, or "
				"place some by hand)",
				p.src, n, PNR_MOST_PLACED);
			return EXIT_FAILURE;
		}
	}
	// The check before: faults pnr cannot mend stop it, with -g only
	// those of the groups; the silkscreen never does.
	{
		char **in = NULL;
		size_t ni = 0;
		size_t n = 0;
		struct check_run r[2];

		// With -g, the check of the groups at the same time.
		check_start(&p, p.src, 0, &r[0]);
		if (p.ngroup) {
			check_start(&p, p.src, 1, &r[1]);
		}
		check_read(r, p.ngroup ? 2 : 1);
		nb = check_end(&r[0], &before, &st);
		if (p.ngroup) {
			ni = check_end(&r[1], &in, &st);
		}
		n = stops(&p, before, nb, st == 0 || st == 1 ? in : NULL, ni);
		free_lines(in, ni);
		if (n) {
			pnr_say("%s: faults pnr cannot mend; nothing done",
				p.src);
			return EXIT_FAILURE;
		}
	}
	p.ntrack0 = p.b.ntrack;
	p.nvia0 = p.b.nvia;
	last = p.lines;
	if (p.partin) {
		was_joined(&p);
		p.part0 = pcb_alloc((p.b.npart + 1) * sizeof *p.part0);
		memcpy(p.part0, p.b.part, p.b.npart * sizeof *p.part0);
	}
	place(&p);
	joined = pcb_alloc(p.nh + 1);
	via_start(&p, joined);
	if (!route(&p)) {
		p.failed = 1;
	}
	prune(&p);
	pnr_mend_noted(&p);
	via_check(&p, joined);
	free(joined);
	places_written(&p);
	refs(&p);
	if (p.partin) {
		left_conns(&p);
	}
	nt = p.b.ntrack - p.ntrack0;
	// Write beside the source, check, and rename.
	{
		size_t n = strlen(dir) + 16;
		int fd = -1;

		tmp = pcb_alloc(n);
		(void)snprintf(tmp, n, "%s.pnrXXXXXX", dir);
		// Removed if a signal stops the run (on_stop).
		hold_stops(1);
		fd = mkstemp(tmp);
		tmp_now = fd < 0 ? NULL : tmp;
		hold_stops(0);
		if (fd < 0 || !(f = fdopen(fd, "w"))) {
			pcb_die("pnr: %s: cannot write", tmp);
		}
		p.tline = pcb_alloc((nt + 1) * sizeof *p.tline);
		if (!write_result(&p, f, p.tline) || fclose(f) != 0) {
			(void)unlink(tmp);
			pcb_die("pnr: %s: cannot write", tmp);
		}
	}
	na = check(&p, tmp, 0, &after, &st);
	// Designators move off the silk faults of the result: with -g, of
	// the groups, or named by a fault the board did not have before.
	for (int r = 0; r < REF_ROUNDS && ref_mend(&p, after, na, tmp); r++) {
		f = fopen(tmp, "w");
		if (!f || !write_result(&p, f, p.tline) || fclose(f) != 0) {
			(void)unlink(tmp);
			pcb_die("pnr: %s: cannot write", tmp);
		}
		free_lines(after, na);
		na = check(&p, tmp, 0, &after, &st);
	}
	if (refs_settle(&p)) {
		f = fopen(tmp, "w");
		if (!f || !write_result(&p, f, p.tline) || fclose(f) != 0) {
			(void)unlink(tmp);
			pcb_die("pnr: %s: cannot write", tmp);
		}
		free_lines(after, na);
		na = check(&p, tmp, 0, &after, &st);
	}
	ref_left(&p, after, na);
	fail = fail_name(p.out);
	// Faults outside the groups (with -g) and of the silkscreen pass,
	// but not a check that did not judge (exit status other than 0 or
	// 1).
	ok = st == 0 || st == 1;
	for (size_t k = 0; k < na && ok; k++) {
		ok = !is_ours(&p, after[k], tmp) ||
		     is_standing(&p, after[k], tmp);
	}
	if (!ok || p.failed) {
		size_t k = tell(&p, after, na, tmp, fail, before, nb);
		size_t m = tell_notes(&p, after, na, tmp, fail, last);

		if (st < 0 || st > 1) {
			pnr_say("%s: pcbcheck did not judge it (exit status %d)",
				fail, st);
		}

		if (rename(tmp, fail) != 0) {
			(void)unlink(tmp);
			pcb_die("pnr: %s: cannot write", fail);
		}
		tmp_now = NULL;
		pnr_say("%zu fault%s, %zu note%s; %s left as it was, the "
			"result in %s",
			k, k == 1 ? "" : "s", m, m == 1 ? "" : "s", p.out,
			fail);
		return EXIT_FAILURE;
	}
	if (rename(tmp, p.out) != 0) {
		(void)unlink(tmp);
		pcb_die("pnr: %s: cannot write", p.out);
	}
	tmp_now = NULL;
	{
		size_t m = 0;

		(void)tell(&p, after, na, tmp, p.out, before, nb);
		m = tell_notes(&p, after, na, tmp, p.out, last);

		pnr_say("%zu part%s placed, %zu track%s and %zu via%s laid, "
			"%zu note%s, %ld steps",
			p.nplaced, p.nplaced == 1 ? "" : "s", nt,
			nt == 1 ? "" : "s", p.b.nvia - p.nvia0,
			p.b.nvia - p.nvia0 == 1 ? "" : "s", m,
			m == 1 ? "" : "s", p.steps);
	}
	free_lines(before, nb);
	free_lines(after, na);
	free((void *)p.stand);
	free((void *)p.silk0);
	free(p.refmay);
	free(p.part0);
	pnr_end(&p);
	free(p.tway);
	free(p.tried);
	free(p.vway);
	free((void *)p.wpad);
	free(p.whint);
	free(p.wdecap);
	free(p.tline);
	free(p.left);
	for (size_t n = 0; p.was && n < p.b.nnet; n++) {
		free(p.was[n]);
	}
	free((void *)p.was);
	free(tmp);
	free(fail);
	free(dir);
	return EXIT_SUCCESS;
}
