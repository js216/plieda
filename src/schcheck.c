// SPDX-License-Identifier: GPL-3.0-only
// schcheck.c -- Check a netlist for what a schematic leaves undone
// Copyright (c) 2026 Jakob Kastelic

// Usage: schcheck [FILE.nl]
//
// Reads a netlist (netlist(5)), from FILE or stdin, and tells each
// fault on a line, FILE: and the fault (stdin for none):
//   a pin on no net, but one the source marks unconnected (pin REF.PIN
//   nc), as schnet lists them (pin REF.PIN -);
//   a net of one pin alone;
//   a part with two pins or more, all of them on one net (a part
//   shorted);
//   a net of two classes, told by its line (FILE:LINE:);
//   two pins on a net whose electrical types (the part key types) may
//   not meet, a fault or a warning as KiCad's default ERC pin matrix
//   has the pair (erc_settings.cpp, m_defaultPinMap), once for each
//   pair of types on the net;
//   an input on a net no output, passive, tristate or bidirectional pin
//   drives, or a power input on one no power output drives (KiCad's
//   pin not driven and power pin not driven): a net of class power
//   or power.NAME, a supply flag's, is driven as by a power output,
//   but meets no pin;
//   a pin typed nc on no net needs no nc of the source;
//   a part, but one marked dnp yes or bom no, without a field the
//   require record names, or with it empty.
// The exit status is 1 on a fault, 2 if the file cannot be read.

#include "util.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { LINE = 1U << 16U, WORDS = 4096, MSG_LEN = 2100 };

// The electrical types of pins, as schsym(5) has them, passive for an
// untyped pin; NTYPES of them.
enum { IN, OUT, BIDIR, TRI, PASSIVE, FREE, PWRIN, PWROUT, OC, OE, NC, NTYPES };
static const char *const type_word[NTYPES] = { "in",	"out",	   "bidir",
					       "tri",	"passive", "free",
					       "pwrin", "pwrout",  "oc",
					       "oe",	"nc" };

// What two pins of types a and b on one net are: KiCad's default ERC pin
// matrix (eeschema/erc/erc_settings.cpp, m_defaultPinMap), its column
// and row unspecified left out: 0 well, W a warning, F a fault.
enum { W = 1, F = 2 };
static const unsigned char pin_map[NTYPES][NTYPES] = {
	/*        in out bi tri pas free pwi pwo oc oe nc */
	/* in */ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, F },
	/* out */ { 0, F, 0, W, 0, 0, 0, F, F, F, F },
	/* bidir */ { 0, 0, 0, 0, 0, 0, 0, W, 0, W, F },
	/* tri */ { 0, W, 0, 0, 0, 0, W, F, W, W, F },
	/* passive */ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, F },
	/* free */ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, F },
	/* pwrin */ { 0, 0, 0, W, 0, 0, 0, 0, 0, 0, F },
	/* pwrout */ { 0, F, W, F, 0, 0, 0, F, F, F, F },
	/* oc */ { 0, F, 0, W, 0, 0, 0, F, 0, 0, F },
	/* oe */ { 0, F, W, W, 0, 0, 0, F, 0, 0, F },
	/* nc */ { F, F, F, F, F, F, F, F, F, F, F },
};

// A part: its designator and the value of its key types (NULL for
// none), NUMBER:TYPE,...; its fields not empty, NAME=VALUE as written,
// nfields of them; and whether it is of the bill of materials (not dnp
// yes, nor bom no).
struct part {
	char *ref, *types;
	char **fields;
	size_t nfields;
	int listed;
	// Its type, its keys pins, table and untested (NULL for none), and
	// the line of its record.
	char *type, *pins, *table, *untested;
	int line;
};

// A pin of a part: its part's designator, its number, its net (NULL for
// none) and the net's index, and its type.
struct pin {
	char *ref, *num;
	const char *net;
	size_t at;
	int type;
};

// The check under way: the parts, the pins and the nets so far, whether
// each net is of class power, the file and its line, and whether a
// fault has come.
struct check {
	struct part *parts;
	size_t nparts;
	char **require;
	size_t nrequire;
	struct pin *pins;
	size_t npins;
	char **nets;
	char *power;
	size_t nnets;
	const char *file;
	int line;
	int faults;
};

// Splits a line into words at blanks, up to a #.
static size_t split(char *s, char **w)
{
	size_t n = 0;

	for (;;) {
		s += strspn(s, " \t\r\n");
		if (!*s || *s == '#' || n == WORDS) {
			return n;
		}
		w[n++] = s;
		s += strcspn(s, " \t\r\n");
		if (*s) {
			*s++ = 0;
		}
	}
}

// The type of pin num by the key types of a part, t (NULL for none).
static int type_of(const char *t, const char *num)
{
	size_t len = strlen(num);

	while (t && *t) {
		size_t n = strcspn(t, ",");
		const char *colon = memchr(t, ':', n);

		if (colon && (size_t)(colon - t) == len &&
		    !strncmp(t, num, len)) {
			for (int k = 0; k < NTYPES; k++) {
				if (strlen(type_word[k]) == n - len - 1 &&
				    !strncmp(colon + 1, type_word[k],
					     n - len - 1)) {
					return k;
				}
			}
		}
		t += n + (t[n] == ',');
	}
	return PASSIVE;
}

// Notes a pin of a part, REF.PIN, on no net; returns it, for its net.
static struct pin *add_pin(struct check *ck, const char *refpin)
{
	const char *dot = strrchr(refpin, '.');
	size_t n = dot ? (size_t)(dot - refpin) : strlen(refpin);
	struct pin *p = NULL;
	const char *types = NULL;

	ck->pins = xrealloc(ck->pins, (ck->npins + 1) * sizeof *ck->pins);
	p = &ck->pins[ck->npins++];
	p->ref = xmalloc(n + 1);
	memcpy(p->ref, refpin, n);
	p->ref[n] = 0;
	p->num = xstrdup(dot ? dot + 1 : "");
	p->net = NULL;
	p->at = 0;
	for (size_t i = 0; i < ck->nparts; i++) {
		if (!strcmp(ck->parts[i].ref, p->ref)) {
			types = ck->parts[i].types;
		}
	}
	p->type = type_of(types, p->num);
	return p;
}

// Takes the part record w[0] .. w[n-1]: its designator and its types.
static void read_part(struct check *ck, char **w, size_t n)
{
	struct part *q = NULL;

	ck->parts = xrealloc(ck->parts, (ck->nparts + 1) * sizeof *ck->parts);
	q = &ck->parts[ck->nparts++];
	memset(q, 0, sizeof *q);
	q->ref = xstrdup(w[1]);
	q->type = xstrdup(w[2]);
	q->line = ck->line;
	q->listed = 1;
	for (size_t i = 3; i + 1 < n; i += 2) {
		const char *k = w[i];
		const char *v = w[i + 1];
		const char *eq = strchr(v, '=');
		char *f = NULL;

		if (!strcmp(k, "types")) {
			q->types = xstrdup(v);
		} else if (!strcmp(k, "pins") || !strcmp(k, "table") ||
			   !strcmp(k, "untested")) {
			char **to = k[0] == 'p' ? &q->pins :
				    k[0] == 't' ? &q->table :
						  &q->untested;

			free(*to);
			*to = xstrdup(v);
		} else if ((!strcmp(k, "dnp") && !strcmp(v, "yes")) ||
			   (!strcmp(k, "bom") && !strcmp(v, "no"))) {
			q->listed = 0;
		} else if (!strcmp(k, "field") && eq && eq[1]) {
			f = xstrdup(v);
		} else if (!strcmp(k, "mpn") || !strcmp(k, "rating")) {
			// Of an older netlist, a field.
			f = xmalloc(strlen(k) + strlen(v) + 2);
			(void)sprintf(f, "%s=%s", k, v);
		}
		if (f) {
			q->fields = (char **)xrealloc(
				(void *)q->fields,
				(q->nfields + 1) * sizeof *q->fields);
			q->fields[q->nfields++] = f;
		}
	}
}

// Takes the require record w[0] .. w[n-1]: the fields required.
static void read_require(struct check *ck, char **w, size_t n)
{
	for (size_t i = 1; i < n; i++) {
		ck->require = (char **)xrealloc((void *)ck->require,
						(ck->nrequire + 1) *
							sizeof *ck->require);
		ck->require[ck->nrequire++] = xstrdup(w[i]);
	}
}

static void fault(struct check *ck, const char *msg)
{
	printf("%s: %s\n", ck->file, msg);
	ck->faults = 1;
}

static void caution(const struct check *ck, const char *msg)
{
	printf("%s: warning: %s\n", ck->file, msg);
}

// The first pin of the net record w[0] .. w[n-1], past its words global
// and class CLASS; a second class is a fault of the line.  *power is set
// if a class is power or power.NAME.
static size_t first_pin(struct check *ck, char **w, size_t n, char *power)
{
	size_t first = 2;
	const char *c = NULL;

	if (first < n && !strcmp(w[first], "global")) {
		first++;
	}
	for (; first + 1 < n && !strcmp(w[first], "class"); first += 2) {
		if (c && strcmp(c, w[first + 1]) != 0) {
			printf("%s:%d: net %.1000s is of class %.1000s and of "
			       "class %.1000s\n",
			       ck->file, ck->line, w[1], c, w[first + 1]);
			ck->faults = 1;
		}
		c = w[first + 1];
		*power = *power || !strcmp(c, "power") ||
			 !strncmp(c, "power.", strlen("power."));
	}
	return first;
}

// Takes the net record w[0] .. w[n-1]: the net, and its pins.
static void read_net(struct check *ck, char **w, size_t n)
{
	char power = 0;
	size_t first = first_pin(ck, w, n, &power);
	char *name = xstrdup(w[1]);
	size_t at = ck->nnets;

	ck->nets = (char **)xrealloc((void *)ck->nets,
				     (ck->nnets + 1) * sizeof *ck->nets);
	ck->power = xrealloc(ck->power, ck->nnets + 1);
	ck->power[ck->nnets] = power;
	ck->nets[ck->nnets++] = name;
	if (n - first == 1) {
		char msg[MSG_LEN];

		xsnprintf(msg, "net %.1000s has one pin alone, %.1000s", name,
			  w[first]);
		fault(ck, msg);
	}
	for (size_t i = first; i < n; i++) {
		struct pin *p = add_pin(ck, w[i]);

		p->net = name;
		p->at = at;
	}
}

// Reads the netlist: its nets and their pins, and the pins on none.
static void read_netlist(struct check *ck, FILE *in)
{
	char *buf = xmalloc(LINE);
	char **w = (char **)xmalloc(WORDS * sizeof *w);

	while (fgets(buf, LINE, in)) {
		size_t n = split(buf, w);

		ck->line++;
		if (n >= 3 && !strcmp(w[0], "part")) {
			read_part(ck, w, n);
		} else if (n >= 1 && !strcmp(w[0], "require")) {
			read_require(ck, w, n);
		} else if (n >= 2 && !strcmp(w[0], "net")) {
			read_net(ck, w, n);
		} else if (n == 3 && !strcmp(w[0], "pin")) {
			// A pin typed nc needs no nc.
			if (strcmp(w[2], "nc") != 0 &&
			    add_pin(ck, w[1])->type != NC) {
				char msg[MSG_LEN];

				xsnprintf(msg,
					  "%.1000s is on no net, and not "
					  "marked nc",
					  w[1]);
				fault(ck, msg);
			} else if (!strcmp(w[2], "nc")) {
				add_pin(ck, w[1]);
			}
		}
	}
	free(buf);
	free((void *)w);
}

// Each part of two pins or more, all of them on one net.
static void check_parts(struct check *ck)
{
	const struct pin *pins = ck->pins;
	char *done = xmalloc(ck->npins + 1);

	memset(done, 0, ck->npins + 1);
	for (size_t i = 0; i < ck->npins; i++) {
		size_t count = 0;
		int one = 1;

		if (done[i]) {
			continue;
		}
		for (size_t j = i; j < ck->npins; j++) {
			if (strcmp(pins[j].ref, pins[i].ref) != 0) {
				continue;
			}
			done[j] = 1;
			count++;
			one = one && pins[i].net && pins[j].net &&
			      !strcmp(pins[j].net, pins[i].net);
		}
		if (count >= 2 && one) {
			char msg[MSG_LEN];

			xsnprintf(msg,
				  "%.1000s has all its pins on net %.1000s",
				  pins[i].ref, pins[i].net);
			fault(ck, msg);
		}
	}
	free(done);
}

// Each part of the bill of materials without a field required.
static void check_fields(struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];

		for (size_t r = 0; q->listed && r < ck->nrequire; r++) {
			const char *name = ck->require[r];
			size_t len = strlen(name);
			int has = 0;

			for (size_t f = 0; f < q->nfields; f++) {
				has = has ||
				      (!strncmp(q->fields[f], name, len) &&
				       q->fields[f][len] == '=');
			}
			if (!has) {
				char msg[MSG_LEN];

				xsnprintf(msg, "%.1000s has no field %.1000s",
					  q->ref, name);
				fault(ck, msg);
			}
		}
	}
}

// Tells the pins of two types of net t that may not meet, once a pair,
// the first pin of each (p[k] that of type k, or SIZE_MAX).
static void check_pairs(struct check *ck, size_t t, const size_t *p)
{
	const struct pin *pins = ck->pins;

	for (int a = 0; a < NTYPES; a++) {
		for (int b = a; b < NTYPES && p[a] != SIZE_MAX; b++) {
			size_t pb = p[b];
			char msg[MSG_LEN];

			if (a == b) {
				// A second pin of the type.
				pb = SIZE_MAX;
				for (size_t i = p[a] + 1; i < ck->npins; i++) {
					if (pins[i].net && pins[i].at == t &&
					    pins[i].type == a) {
						pb = i;
						break;
					}
				}
			}
			if (pb == SIZE_MAX || !pin_map[a][b]) {
				continue;
			}
			xsnprintf(msg,
				  "net %.1000s joins %s %.400s.%.100s and "
				  "%s %.400s.%.100s",
				  ck->nets[t], type_word[a], pins[p[a]].ref,
				  pins[p[a]].num, type_word[b], pins[pb].ref,
				  pins[pb].num);
			if (pin_map[a][b] == F) {
				fault(ck, msg);
			} else {
				caution(ck, msg);
			}
		}
	}
}

// Tells an input of net t that nothing drives (p as for check_pairs):
// on a net with a power input only a power output drives, on another
// an output, power output, passive, tristate or bidirectional pin; a
// net of class power is driven.
static void check_driven(struct check *ck, size_t t, const size_t *p)
{
	static const int drivers[] = { OUT, PWROUT, PASSIVE, TRI, BIDIR };
	const struct pin *pins = ck->pins;
	char msg[MSG_LEN];
	int driven = ck->power[t] || p[PWROUT] != SIZE_MAX;

	if (p[PWRIN] != SIZE_MAX) {
		if (!driven) {
			xsnprintf(msg,
				  "net %.1000s: power input %.400s.%.100s, "
				  "and no power output or class power",
				  ck->nets[t], pins[p[PWRIN]].ref,
				  pins[p[PWRIN]].num);
			fault(ck, msg);
		}
		return;
	}
	for (size_t k = 0; k < sizeof drivers / sizeof *drivers; k++) {
		driven = driven || p[drivers[k]] != SIZE_MAX;
	}
	if (p[IN] != SIZE_MAX && !driven) {
		xsnprintf(msg,
			  "net %.1000s: input %.400s.%.100s, and no driver",
			  ck->nets[t], pins[p[IN]].ref, pins[p[IN]].num);
		fault(ck, msg);
	}
}

// Checks the types of the pins of each net.
static void check_types(struct check *ck)
{
	size_t *first = xmalloc((ck->nnets + 1) * NTYPES * sizeof *first);

	for (size_t i = 0; i < (ck->nnets + 1) * NTYPES; i++) {
		first[i] = SIZE_MAX;
	}
	for (size_t i = 0; i < ck->npins; i++) {
		const struct pin *p = &ck->pins[i];
		size_t *f = &first[(p->at * NTYPES) + (size_t)p->type];

		if (p->net && *f == SIZE_MAX) {
			*f = i;
		}
	}
	for (size_t t = 0; t < ck->nnets; t++) {
		check_pairs(ck, t, &first[t * NTYPES]);
		check_driven(ck, t, &first[t * NTYPES]);
	}
	free(first);
}

// The pins of a key pins or table, NAME:NUMBER,...: their names and
// numbers, into *name and *num, n of them.
static size_t pin_list(const char *v, char ***name, char ***num)
{
	char *buf = xstrdup(v ? v : "");
	char *s = buf;
	size_t n = 0;

	*name = NULL;
	*num = NULL;
	for (char *w = token(&s, ","); w; w = token(&s, ",")) {
		char *colon = strrchr(w, ':');

		*name = (char **)xrealloc((void *)*name,
					  (n + 1) * sizeof **name);
		*num = (char **)xrealloc((void *)*num, (n + 1) * sizeof **num);
		(*num)[n] = xstrdup(colon ? colon + 1 : w);
		if (colon) {
			*colon = 0;
		}
		(*name)[n++] = xstrdup(w);
	}
	free(buf);
	return n;
}

static void free_pin_list(char **name, char **num, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(name[i]);
		free(num[i]);
	}
	free((void *)name);
	free((void *)num);
}

// Whether num is one of the n numbers nums.
static int has_num(char **nums, size_t n, const char *num)
{
	for (size_t i = 0; i < n; i++) {
		if (!strcmp(nums[i], num)) {
			return 1;
		}
	}
	return 0;
}

// Each part of a pin table: its units together draw each pin of the
// table once, and no pin of none.
static void check_tables(struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];
		char **dname = NULL;
		char **dnum = NULL;
		char **tname = NULL;
		char **tnum = NULL;
		size_t nd = 0;
		size_t nt = 0;
		char msg[MSG_LEN];

		if (!q->table) {
			continue;
		}
		nd = pin_list(q->pins, &dname, &dnum);
		nt = pin_list(q->table, &tname, &tnum);
		for (size_t a = 0; a < nd; a++) {
			for (size_t b = 0; b < a; b++) {
				if (!strcmp(dnum[a], dnum[b])) {
					xsnprintf(msg,
						  "%.400s: pin %.100s is drawn "
						  "twice, as %.400s and %.400s",
						  q->ref, dnum[a], dname[b],
						  dname[a]);
					fault(ck, msg);
				}
			}
			if (!has_num(tnum, nt, dnum[a])) {
				xsnprintf(msg,
					  "%.400s: pin %.400s (%.100s) is no "
					  "pin of pin table %.400s",
					  q->ref, dname[a], dnum[a], q->type);
				fault(ck, msg);
			}
		}
		for (size_t t = 0; t < nt; t++) {
			if (!has_num(dnum, nd, tnum[t])) {
				xsnprintf(msg,
					  "%.400s: pin %.400s (%.100s) of pin "
					  "table %.400s is on no unit",
					  q->ref, tname[t], tnum[t], q->type);
				fault(ck, msg);
			}
		}
		free_pin_list(dname, dnum, nd);
		free_pin_list(tname, tnum, nt);
	}
}

// Notes each untested symbol and pin table (key untested), at the line
// of the first part of it, with the designators of all its parts.
static void note_untested(const struct check *ck)
{
	char **item = NULL;
	size_t nitem = 0;

	for (size_t i = 0; i < ck->nparts; i++) {
		char *buf = xstrdup(
			ck->parts[i].untested ? ck->parts[i].untested : "");
		char *s = buf;

		for (char *w = token(&s, ","); w; w = token(&s, ",")) {
			size_t k = 0;

			while (k < nitem && strcmp(item[k], w)) {
				k++;
			}
			if (k < nitem) {
				continue;
			}
			item = (char **)xrealloc((void *)item,
						 (nitem + 1) * sizeof *item);
			item[nitem++] = xstrdup(w);
		}
		free(buf);
	}
	for (size_t k = 0; k < nitem; k++) {
		char *colon = strchr(item[k], ':');
		int first = 1;

		if (colon) {
			*colon = ' ';
		}
		for (size_t i = 0; i < ck->nparts; i++) {
			const struct part *q = &ck->parts[i];
			char *buf = xstrdup(q->untested ? q->untested : "");
			char *s = buf;
			int has = 0;

			for (char *w = token(&s, ","); w; w = token(&s, ",")) {
				char *c = strchr(w, ':');

				if (c) {
					*c = ' ';
				}
				has = has || !strcmp(w, item[k]);
			}
			free(buf);
			if (has && first) {
				printf("%s:%d: note: untested %s: %s", ck->file,
				       q->line, item[k], q->ref);
				first = 0;
			} else if (has) {
				printf(" %s", q->ref);
			}
		}
		printf("\n");
		free(item[k]);
	}
	free((void *)item);
}

int main(int argc, char **argv)
{
	struct check ck = { .file = "stdin" };

	if (argc > 2 || (argc == 2 && argv[1][0] == '-')) {
		(void)fprintf(stderr, "usage: schcheck [FILE.nl]\n");
		return 2;
	}
	if (argc == 2) {
		FILE *in = fopen(argv[1], "r");

		if (!in) {
			(void)fprintf(stderr, "%s: cannot read\n", argv[1]);
			return 2;
		}
		ck.file = argv[1];
		read_netlist(&ck, in);
		(void)fclose(in);
	} else {
		read_netlist(&ck, stdin);
	}
	check_parts(&ck);
	check_types(&ck);
	check_fields(&ck);
	check_tables(&ck);
	note_untested(&ck);
	for (size_t i = 0; i < ck.nparts; i++) {
		free(ck.parts[i].ref);
		free(ck.parts[i].type);
		free(ck.parts[i].pins);
		free(ck.parts[i].table);
		free(ck.parts[i].untested);
		free(ck.parts[i].types);
		for (size_t f = 0; f < ck.parts[i].nfields; f++) {
			free(ck.parts[i].fields[f]);
		}
		free((void *)ck.parts[i].fields);
	}
	free(ck.parts);
	for (size_t i = 0; i < ck.nrequire; i++) {
		free(ck.require[i]);
	}
	free((void *)ck.require);
	for (size_t i = 0; i < ck.npins; i++) {
		free(ck.pins[i].ref);
		free(ck.pins[i].num);
	}
	free(ck.pins);
	for (size_t i = 0; i < ck.nnets; i++) {
		free(ck.nets[i]);
	}
	free((void *)ck.nets);
	free(ck.power);
	return ck.faults;
}
