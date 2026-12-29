// SPDX-License-Identifier: GPL-3.0-only
// pcbsrc.c -- Read a board source, its netlist and footprints
// Copyright (c) 2026 Stanford Research Systems, Inc.

// See pcb(5) for the source, pcbfp(5) for the footprints and netlist(5)
// for the netlist.  Each fault names its file and line and the reading
// goes on, so one run lists them all.

#include "pcbsrc.h"
#include "util.h"
#include <ctype.h>
#include <dirent.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	TURN = 360, // A whole turn, a quarter and an eighth, in degrees.
	QUARTER = 90,
	EIGHTH = 45,
	POLY_LEAST = 3, // The least corners of a polygon.
	MOST_LAYERS = 32, // The most copper layers.
	LAYER_NAME = 16, // Room for the name of a layer.
	PAD_REC_WORDS = 7, // The words of a pad record of a footprint,
	HOLE_REC_WORDS = 6, // the least of a hole record,
	NPTH_REC_WORDS = 4, // of an unplated hole's (drill X Y DRILL),
	SILK_REC_WORDS = 6, // the least of a silk record,
	COURT_REC_WORDS = 5, // of a court record,
	ASM_REC_WORDS = 6, // and of an assembly record,
	ASM_ROT = 4, // its word rot.
	BOX_WORDS = 5, // The words of board X0 Y0 X1 Y1.
	TRACK_WORDS = 7, // The least words of a track,
	POUR_WORDS = 9, // and of a pour.
	WORD_LEN = 600 // Room for a word of a fab statement.
};
#define EPS 1e-9 // Lengths closer than this are one, in mm.
#define RRECT_CORNER 0.25 // An rrect's corner radius, to its shorter side,
#define RRECT_MOST 0.25 // and the most it is, mm.
#define ROOT_HALF 0.70710678118654752440 // The cosine of 45 degrees.

void *pcb_alloc(size_t n)
{
	void *p = calloc(1, n ? n : 1);

	if (!p) {
		pcb_die("out of memory");
	}
	return p;
}

void *pcb_grow(void *p, size_t n, size_t size)
{
	void *q = realloc(p, (n + 1) * size);

	if (!q) {
		pcb_die("out of memory");
	}
	memset((char *)q + (n * size), 0, size);
	return q;
}

char *pcb_strdup(const char *s)
{
	size_t n = strlen(s) + 1;
	char *d = pcb_alloc(n);

	memcpy(d, s, n);
	return d;
}

void pcb_warn(const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
}

// Tells a fault of file (NULL: the source) at line (0 for none) on
// stderr, FILE:LINE: and the words, with kinds after its kind; marks b
// failed.
static void pcb_vfault(struct pcb *b, const char *kind, const char *file,
		       int line, const char *fmt, va_list ap)
{
	b->failed = 1;
	(void)fflush(stdout);
	if (b->kinds) {
		(void)fprintf(stderr, "%s ", kind);
	}
	if (line) {
		(void)fprintf(stderr, "%s:%d: ", file ? file : b->file, line);
	} else {
		(void)fprintf(stderr, "%s: ", file ? file : b->file);
	}
	(void)vfprintf(stderr, fmt, ap);
	(void)fputc('\n', stderr);
}

static void pcb_fault(struct pcb *b, const char *file, int line,
		      const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	pcb_vfault(b, "source", file, line, fmt, ap);
	va_end(ap);
}

static void pcb_unplaced(struct pcb *b, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	pcb_vfault(b, "unplaced", NULL, b->netline, fmt, ap);
	va_end(ap);
}

// Splits s into words at blanks, in place, into w (room for max), up to
// a word that starts with #; with quotes, a word in double quotes may
// hold blanks, a quote in it doubled.  Returns the number of words, or
// -1 for a quote not closed.
static int split(char *s, char **w, int max, int quotes)
{
	int n = 0;

	for (;;) {
		while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
			s++;
		}
		if (!*s || *s == '#' || n == max) {
			return n;
		}
		if (quotes && *s == '"') {
			char *o = ++s;

			w[n++] = o;
			for (;;) {
				if (!*s) {
					return -1;
				}
				if (*s == '"' && s[1] == '"') {
					*o++ = '"';
					s += 2;
				} else if (*s == '"') {
					break;
				} else {
					*o++ = *s++;
				}
			}
			*o = 0;
			s++;
			continue;
		}
		w[n++] = s;
		while (*s && *s != ' ' && *s != '\t' && *s != '\r' &&
		       *s != '\n') {
			s++;
		}
		if (*s) {
			*s++ = 0;
		}
	}
}

static int number(const char *s, double *v)
{
	char *end = NULL;

	*v = strtod(s, &end);
	return end != s && !*end && isfinite(*v);
}

// Whether the n words w are all numbers, into v.
static int numbers(char **w, int n, double *v)
{
	for (int i = 0; i < n; i++) {
		if (!number(w[i], &v[i])) {
			return 0;
		}
	}
	return 1;
}

// Whether the point t lies on the segment u-v, a point or longer.
static int on_segment(const double *t, const double *u, const double *v)
{
	double dx = v[0] - u[0];
	double dy = v[1] - u[1];
	double len = hypot(dx, dy);
	double along = (dx * (t[0] - u[0])) + (dy * (t[1] - u[1]));

	if (len < EPS) {
		return hypot(t[0] - u[0], t[1] - u[1]) < EPS;
	}
	return fabs((dx * (t[1] - u[1])) - (dy * (t[0] - u[0]))) < EPS * len &&
	       along > -EPS * len && along < (len + EPS) * len;
}

// Whether the segment u-v is a point.
static int is_point(const double *u, const double *v)
{
	return fabs(v[0] - u[0]) < EPS && fabs(v[1] - u[1]) < EPS;
}

// The side of the point t from the line through u and v: the cross
// product of v - u and t - u.
static double side(const double *u, const double *v, const double *t)
{
	return ((v[0] - u[0]) * (t[1] - u[1])) -
	       ((v[1] - u[1]) * (t[0] - u[0]));
}

// Whether the segments a-b and c-d of the points p (x and y by turns)
// meet.
static int edges_meet(const double *p, size_t a, size_t bb, size_t c, size_t d)
{
	const double *e[4] = { &p[2 * a], &p[2 * bb], &p[2 * c], &p[2 * d] };
	double o0;
	double o1;

	// A segment that is a point has no line: it meets the other where
	// it lies on it.
	if (is_point(e[0], e[1])) {
		return on_segment(e[0], e[2], e[3]);
	}
	if (is_point(e[2], e[3])) {
		return on_segment(e[2], e[0], e[1]);
	}
	// The side of each end of one segment from the line of the other.
	o0 = side(e[2], e[3], e[0]);
	o1 = side(e[2], e[3], e[1]);
	if (fabs(o0) < EPS && fabs(o1) < EPS) {
		// In one line: they meet where they overlap.
		int k = fabs(e[1][0] - e[0][0]) > fabs(e[1][1] - e[0][1]) ? 0 :
									    1;

		return fmax(e[0][k], e[1][k]) > fmin(e[2][k], e[3][k]) + EPS &&
		       fmax(e[2][k], e[3][k]) > fmin(e[0][k], e[1][k]) + EPS;
	}
	return o0 * o1 <= 0 &&
	       side(e[0], e[1], e[2]) * side(e[0], e[1], e[3]) <= 0;
}

// Whether the closed polygon of the n points p crosses itself: two of
// its edges that are not side by side meet.
static int poly_crosses(const double *p, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			size_t i1 = (i + 1) % n;
			size_t j1 = (j + 1) % n;

			if (j != i1 && i != j1 && edges_meet(p, i, i1, j, j1)) {
				return 1;
			}
		}
	}
	return 0;
}

// The path of name relative to the directory of the source, unless it
// is absolute, a new string.
static char *beside(const struct pcb *b, const char *name)
{
	const char *slash = strrchr(b->file, '/');
	size_t d = name[0] == '/' || !slash ? 0 : (size_t)(slash - b->file) + 1;
	size_t m = strlen(name) + 1;
	char *p = pcb_alloc(d + m);

	memcpy(p, b->file, d);
	memcpy(p + d, name, m);
	return p;
}

void pcb_add_lib(struct pcb *b, const char *path)
{
	static const char fps[] = "/footprints";
	size_t room = strlen(path) + sizeof(fps);

	b->lib = (char **)pcb_grow((void *)b->lib, b->nlib, sizeof *b->lib);
	b->lib[b->nlib] = pcb_alloc(room);
	(void)snprintf(b->lib[b->nlib++], room, "%s%s", path, fps);
}

const char *pcb_layer_name(const struct pcb *b, int l)
{
	static char name[MOST_LAYERS][LAYER_NAME];

	if (l == 0) {
		return "top";
	}
	if (l + 1 == (int)b->nlayer) {
		return "bottom";
	}
	if (l < 0 || l >= MOST_LAYERS) {
		return "?";
	}
	(void)snprintf(name[l], sizeof name[l], "in%d", l);
	return name[l];
}

// The layer of the name, -1 for none.
static int layer_of(const struct pcb *b, const char *name)
{
	for (size_t l = 0; l < b->nlayer; l++) {
		if (!strcmp(pcb_layer_name(b, (int)l), name)) {
			return (int)l;
		}
	}
	return -1;
}

const char *pcb_ref(const struct pcb_part *q)
{
	return q->ref && *q->ref ? q->ref : q->name;
}

#define CONN_REF "J" // The designators of connectors begin so.

int pcb_th_connector(const struct pcb_part *q)
{
	if (strncmp(pcb_ref(q), CONN_REF, strlen(CONN_REF)) != 0) {
		return 0;
	}
	for (size_t k = 0; k < q->fp->npad; k++) {
		if (q->fp->pad[k].hole) {
			return 1;
		}
	}
	return 0;
}

int pcb_smt(const struct pcb_part *q)
{
	int soldered = 0;

	for (size_t k = 0; k < q->fp->npad; k++) {
		if (q->fp->pad[k].hole) {
			return 0;
		}
		soldered |= !q->fp->pad[k].nopaste;
	}
	return soldered;
}

int pcb_conngap_pair(const struct pcb *b, size_t q, size_t o)
{
	const struct pcb_part *x = &b->part[q];
	const struct pcb_part *y = &b->part[o];

	if (x->bottom != y->bottom || !((pcb_th_connector(x) && pcb_smt(y)) ||
					(pcb_th_connector(y) && pcb_smt(x)))) {
		return 0;
	}
	for (size_t i = 0; i < b->noverlap; i++) {
		const struct pcb_overlap *v = &b->overlap[i];

		if ((v->a == q && v->c == o) || (v->a == o && v->c == q)) {
			return 0;
		}
	}
	return 1;
}

int pcb_assembled(const struct pcb_part *q)
{
	return q->fp && !q->dnp && !q->nobom && !q->fp->nobom &&
	       !q->fp->nocpl &&
	       (!q->nmpn ||
		q->mpn[mpn_chosen(q->mpn, q->nmpn)].v[MPN_SUPPLIER] != NULL);
}

int pcb_in_group(const char *name, const char *g)
{
	size_t n = strlen(g);

	return !strncmp(name, g, n) && (name[n] == 0 || name[n] == '.');
}

// ---- Footprints

// The shape of a pad of the word w.
static int pad_shape(const char *w)
{
	if (!strcmp(w, "rect")) {
		return PAD_RECT;
	}
	if (!strcmp(w, "oval")) {
		return PAD_OVAL;
	}
	return !strcmp(w, "rrect") ? PAD_RRECT : PAD_CIRCLE;
}

// Reads the words of a hole record past its drill (w[0] on, n of
// them: [rect|rrect|oval [H]] [keep K]) into hole p; returns 0 if they
// are bad.
static int hole_rest(char **w, int n, struct fp_pad *p)
{
	int i = 0;

	p->shape = PAD_CIRCLE;
	if (i < n && (!strcmp(w[i], "rect") || !strcmp(w[i], "rrect") ||
		      !strcmp(w[i], "oval"))) {
		p->shape = pad_shape(w[i++]);
		if (i < n && strcmp(w[i], "keep") != 0) {
			if (!number(w[i++], &p->h) || !(p->h > 0)) {
				return 0;
			}
		}
	}
	if (i + 2 == n && !strcmp(w[i], "keep") && number(w[i + 1], &p->keep) &&
	    p->keep > 0) {
		i += 2;
	}
	return i == n;
}

// Reads the words of a pad record past its box (w[0] on, n of them:
// [bottom] [nopaste] [mask M|none]) into pad p; returns 0 if they are
// bad, if the opening would be no wider or higher than nothing, or if
// a pad of mask none takes paste.
static int pad_rest(char **w, int n, struct fp_pad *p)
{
	int i = 0;

	if (i < n && !strcmp(w[i], "bottom")) {
		p->far = 1;
		i++;
	}
	if (i < n && !strcmp(w[i], "nopaste")) {
		p->nopaste = 1;
		i++;
	}
	if (i + 2 == n && !strcmp(w[i], "mask") && !strcmp(w[i + 1], "none")) {
		p->tent = 1;
		return p->nopaste;
	}
	if (i + 2 == n && !strcmp(w[i], "mask") && number(w[i + 1], &p->mask) &&
	    fmin(p->w, p->h) + (2 * p->mask) > 0) {
		i += 2;
	}
	return i == n;
}

// Reads a record of a pad (pad NAME rect|rrect|circle|oval X Y W H
// [bottom] [nopaste] [mask M|none]) or a hole (hole NAME X Y D DRILL [rect|rrect|oval [H]]
// [keep K]) of the n words w into p, its mask mask unless it says one;
// returns 0 if it is neither.
static int pad_record(char **w, int n, struct fp_pad *p, double mask)
{
	double v[4];

	p->mask = mask;
	if (!strcmp(w[0], "pad") && n >= PAD_REC_WORDS &&
	    (!strcmp(w[2], "rect") || !strcmp(w[2], "rrect") ||
	     !strcmp(w[2], "circle") || !strcmp(w[2], "oval")) &&
	    numbers(w + 3, 4, v)) {
		p->w = v[2];
		p->h = v[3];
		if (!pad_rest(w + PAD_REC_WORDS, n - PAD_REC_WORDS, p)) {
			return 0;
		}
		p->shape = pad_shape(w[2]);
		p->x = v[0];
		p->y = v[1];
		return 1;
	}
	if (!strcmp(w[0], "hole") && n >= HOLE_REC_WORDS &&
	    numbers(w + 2, 4, v)) {
		p->w = p->h = v[2];
		if (!hole_rest(w + HOLE_REC_WORDS, n - HOLE_REC_WORDS, p)) {
			return 0;
		}
		p->hole = 1;
		p->x = v[0];
		p->y = v[1];
		p->drill = v[3];
		return 1;
	}
	return 0;
}

// Reads a record of an unplated hole (drill X Y DRILL [keep K]) of the
// n words w into f; returns 0 if it is bad.
static int npth_record(struct fp *f, char **w, int n)
{
	struct fp_npth h = { 0, 0, 0, 0 };

	if ((n != NPTH_REC_WORDS &&
	     (n != NPTH_REC_WORDS + 2 ||
	      strcmp(w[NPTH_REC_WORDS], "keep") != 0 ||
	      !number(w[NPTH_REC_WORDS + 1], &h.keep) || !(h.keep > 0))) ||
	    !number(w[1], &h.x) || !number(w[2], &h.y) ||
	    !number(w[3], &h.drill) || !(h.drill > 0)) {
		return 0;
	}
	f->npth = pcb_grow(f->npth, f->nnpth, sizeof *f->npth);
	f->npth[f->nnpth++] = h;
	return 1;
}

// Reads a silk record (silk W X Y X Y...) of the n words w into f;
// returns 0 if it is bad.
static int silk_record(struct fp *f, char **w, int n)
{
	struct fp_line ln = { 0, NULL, 0 };

	if (n < SILK_REC_WORDS || n % 2) {
		return 0;
	}
	ln.xy = pcb_alloc((size_t)(n - 2) * sizeof *ln.xy);
	if (!number(w[1], &ln.w) || !numbers(w + 2, n - 2, ln.xy)) {
		free(ln.xy);
		return 0;
	}
	ln.n = (size_t)(n - 2) / 2;
	f->silk = pcb_grow(f->silk, f->nsilk, sizeof *f->silk);
	f->silk[f->nsilk++] = ln;
	return 1;
}

// Reads a filled silk record (silk fill X Y... [hole X Y...]...) of the
// n words w, line at of the file, into f; returns 0 if it is bad: a
// ring of fewer than POLY_LEAST points.
static int fill_record(struct fp *f, char **w, int n, int at)
{
	struct fp_fill fl = { NULL, NULL, 0, at };
	size_t np = 0;
	int ok = 1;

	fl.xy = pcb_alloc((size_t)n * sizeof *fl.xy);
	fl.at = pcb_alloc((size_t)n * sizeof *fl.at);
	for (int i = 2; ok && i <= n; i++) {
		if (i == n || !strcmp(w[i], "hole")) {
			ok = np - fl.at[fl.nring] >= POLY_LEAST;
			fl.at[++fl.nring] = np;
		} else if (i + 1 < n && number(w[i], &fl.xy[2 * np]) &&
			   number(w[i + 1], &fl.xy[(2 * np) + 1])) {
			np++;
			i++;
		} else {
			ok = 0;
		}
	}
	if (!ok) {
		free(fl.xy);
		free(fl.at);
		return 0;
	}
	f->fill = pcb_grow(f->fill, f->nfill, sizeof *f->fill);
	f->fill[f->nfill++] = fl;
	return 1;
}

// Grows the box c (x0 y0 x1 y1, or c[0] > c[2] for none yet) by the
// box x0 y0 x1 y1.
static void box_grow(double c[4], double x0, double y0, double x1, double y1)
{
	int none = c[0] > c[2];

	c[0] = none ? x0 : fmin(c[0], x0);
	c[1] = none ? y0 : fmin(c[1], y0);
	c[2] = none ? x1 : fmax(c[2], x1);
	c[3] = none ? y1 : fmax(c[3], y1);
}

// Reads a court record (court X0 Y0 X1 Y1, or court circle X Y R) of
// the n words w into f, a piece more of its courtyard; returns 0 if it
// is bad.
static int court_record(struct fp *f, char **w, int n)
{
	struct fp_court c = { 0, { 0, 0, 0, 0 }, 0 };

	if (n != COURT_REC_WORDS) {
		return 0;
	}
	c.round = !strcmp(w[1], "circle");
	if (!numbers(w + 1 + c.round, 4 - c.round, c.v) ||
	    (c.round && !(c.v[2] > 0))) {
		return 0;
	}
	if (c.round) {
		box_grow(f->court, c.v[0] - c.v[2], c.v[1] - c.v[2],
			 c.v[0] + c.v[2], c.v[1] + c.v[2]);
	} else {
		const double b[4] = { fmin(c.v[0], c.v[2]),
				      fmin(c.v[1], c.v[3]),
				      fmax(c.v[0], c.v[2]),
				      fmax(c.v[1], c.v[3]) };

		memcpy(c.v, b, sizeof b);
		box_grow(f->court, b[0], b[1], b[2], b[3]);
	}
	f->court_piece =
		pcb_grow(f->court_piece, f->ncourt, sizeof *f->court_piece);
	f->court_piece[f->ncourt++] = c;
	return 1;
}

// Reads an assembly record (assembly at DX DY rot R) of the n words w
// into f; returns 0 if it is bad or a second.
static int assembly_record(struct fp *f, char **w, int n)
{
	if (f->has_asm || n != ASM_REC_WORDS || strcmp(w[1], "at") != 0 ||
	    strcmp(w[ASM_ROT], "rot") != 0 || !number(w[2], &f->asm_x) ||
	    !number(w[3], &f->asm_y) || !number(w[ASM_ROT + 1], &f->asm_rot)) {
		return 0;
	}
	f->has_asm = 1;
	return 1;
}

// Marks the pads of the pins the n words w of a joined record (joined
// NAME...), a tie record (tie NAME NAME...) or a hot record (hot
// NAME...) of f name; a name of no pin (of a joined record, of two pads
// or more; of a tie record, or one tied before) is a fault of line at.
static void pins_record(struct pcb *b, struct fp *f, char **w, int n, int at)
{
	int tie = !strcmp(w[0], "tie");
	int hot = !strcmp(w[0], "hot");

	if (n < 2 + tie) {
		pcb_fault(b, f->path, at, "%s NAME...", w[0]);
		return;
	}
	f->ntie += tie;
	for (int i = 1; i < n; i++) {
		size_t pads = 0;
		int twice = 0;

		for (size_t k = 0; k < f->npad; k++) {
			if (strcmp(f->pad[k].name, w[i]) != 0) {
				continue;
			}
			twice |= tie && f->pad[k].tie != 0;
			if (tie) {
				f->pad[k].tie = f->ntie;
			} else if (hot) {
				f->pad[k].hot = 1;
			} else {
				f->pad[k].joined = 1;
			}
			pads++;
		}
		if (twice) {
			pcb_fault(b, f->path, at, "tie %s: tied before", w[i]);
		} else if (pads < (size_t)(tie || hot ? 1 : 2)) {
			pcb_fault(b, f->path, at,
				  "%s %s: no pin%s of that name before it",
				  w[0], w[i],
				  tie || hot ? "" : " of two pads or more");
		}
	}
}

// Reads a lead record (lead D [square|rect H] [NAME...]) of the n words
// w, line at, into f: the widest section of the lead into the pads of
// the pins it names, or, naming none, into f for the other holes.
static void lead_record(struct pcb *b, struct fp *f, char **w, int n, int at)
{
	double d = 0;
	double h = 0;
	int i = 2;

	if (n < 2 || !number(w[1], &d) || !(d > 0)) {
		pcb_fault(b, f->path, at, "lead D [square|rect H] [NAME...]");
		return;
	}
	if (i < n && !strcmp(w[i], "square")) {
		d *= M_SQRT2;
		i++;
	} else if (i < n && !strcmp(w[i], "rect")) {
		if (i + 1 >= n || !number(w[i + 1], &h) || !(h > 0)) {
			pcb_fault(b, f->path, at,
				  "lead D [square|rect H] [NAME...]");
			return;
		}
		d = hypot(d, h);
		i += 2;
	}
	if (i == n && f->leadline) {
		pcb_fault(b, f->path, at, "a second lead record of no pin");
	} else if (i == n) {
		f->lead = d;
		f->leadline = at;
	}
	for (; i < n; i++) {
		size_t holes = 0;

		for (size_t k = 0; k < f->npad; k++) {
			struct fp_pad *p = &f->pad[k];

			if (!p->hole || strcmp(p->name, w[i]) != 0) {
				continue;
			}
			if (p->leadline) {
				pcb_fault(b, f->path, at,
					  "lead %s: named before, line %d",
					  w[i], p->leadline);
			}
			p->lead = d;
			p->leadline = at;
			holes++;
		}
		if (!holes) {
			pcb_fault(b, f->path, at,
				  "lead %s: no hole of that name before it",
				  w[i]);
		}
	}
}

// Reads the words of what a keepout forbids (tracks, vias, pours, in
// that order, all for none) of the n words w from w[*i] into k, *i past
// them.
static void keep_forbid(char **w, int n, int *i, struct fp_keep *k)
{
	static const char *const what[] = { "tracks", "vias", "pours" };

	for (int j = 0; *i < n && j < 3; j++) {
		if (!strcmp(w[*i], what[j])) {
			k->forbid |= 1 << j;
			(*i)++;
		}
	}
	if (!k->forbid) {
		k->forbid = PCB_KEEP_TRACKS | PCB_KEEP_VIAS | PCB_KEEP_POURS;
	}
}

// Reads the outline of a keepout (rect X0 Y0 X1 Y1, or poly X Y X Y X
// Y...), the n words w from w[i] to the last, into k; returns 0 if it
// is not one.
static int keep_shape(char **w, int n, int i, struct fp_keep *k)
{
	int m = n - i - 1;

	if (i >= n || (strcmp(w[i], "rect") != 0 && strcmp(w[i], "poly")) ||
	    (!strcmp(w[i], "rect") && m != 4) ||
	    (!strcmp(w[i], "poly") && (m < 2 * POLY_LEAST || m % 2))) {
		return 0;
	}
	k->xy = pcb_alloc(((size_t)m + 4) * sizeof *k->xy);
	if (!numbers(&w[i + 1], m, k->xy)) {
		free(k->xy);
		return 0;
	}
	k->n = (size_t)m / 2;
	if (!strcmp(w[i], "rect")) {
		const double c[4] = { fmin(k->xy[0], k->xy[2]),
				      fmin(k->xy[1], k->xy[3]),
				      fmax(k->xy[0], k->xy[2]),
				      fmax(k->xy[1], k->xy[3]) };
		const double xy[8] = { c[0], c[1], c[2], c[1],
				       c[2], c[3], c[0], c[3] };

		if (!(c[2] > c[0]) || !(c[3] > c[1])) {
			free(k->xy);
			return 0;
		}
		memcpy(k->xy, xy, sizeof xy);
		k->n = 4;
	} else if (poly_crosses(k->xy, k->n)) {
		free(k->xy);
		return 0;
	}
	return 1;
}

// Reads a keepout record (keepout [tracks] [vias] [pours] [top|bottom]
// rect X0 Y0 X1 Y1, or poly X Y X Y X Y...), of the n words w, line at
// of the file, into f; returns 0 if it is not one.
static int keep_record(struct fp *f, char **w, int n, int at)
{
	struct fp_keep k = { NULL, 0, 0, 0, at };
	int i = 1;

	keep_forbid(w, n, &i, &k);
	if (i < n && (!strcmp(w[i], "top") || !strcmp(w[i], "bottom"))) {
		k.side = !strcmp(w[i++], "top") ? 1 : 2;
	}
	if (!keep_shape(w, n, i, &k)) {
		return 0;
	}
	f->keep = pcb_grow(f->keep, f->nkeep, sizeof *f->keep);
	f->keep[f->nkeep++] = k;
	return 1;
}

// The box of a footprint of no courtyard (court none) into its court:
// of its pads, its silk lines and its silk fills' outlines, the
// origin's point for none.
static void extent(struct fp *f)
{
	double c[4] = { 1, 0, 0, 0 };

	for (size_t k = 0; k < f->npad; k++) {
		const struct fp_pad *p = &f->pad[k];
		double w = fmax(p->w, p->drill) / 2;
		double h = fmax(p->h, p->drill) / 2;

		box_grow(c, p->x - w, p->y - h, p->x + w, p->y + h);
	}
	for (size_t i = 0; i < f->nsilk; i++) {
		const struct fp_line *l = &f->silk[i];
		double h = l->w / 2;

		for (size_t k = 0; k < l->n; k++) {
			double x = l->xy[2 * k];
			double y = l->xy[(2 * k) + 1];

			box_grow(c, x - h, y - h, x + h, y + h);
		}
	}
	for (size_t i = 0; i < f->nfill; i++) {
		const struct fp_fill *l = &f->fill[i];

		for (size_t k = 0; k < l->at[1]; k++) {
			double x = l->xy[2 * k];
			double y = l->xy[(2 * k) + 1];

			box_grow(c, x, y, x, y);
		}
	}
	if (c[0] > c[2]) {
		memset(c, 0, sizeof c);
	}
	memcpy(f->court, c, sizeof c);
}

// Reads the record of the n words w, line at of footprint f, remark
// whether the line before it is a comment line.
static void fp_record(struct pcb *b, struct fp *f, char **w, int n, int at,
		      int remark)
{
	struct fp_pad p;
	int ok = 1;

	memset(&p, 0, sizeof p);
	if (pad_record(w, n, &p, b->maskmargin)) {
		p.name = pcb_strdup(w[1]);
		f->pad = pcb_grow(f->pad, f->npad, sizeof *f->pad);
		f->pad[f->npad++] = p;
	} else if (n >= 2 && !strcmp(w[0], "silk") && !strcmp(w[1], "fill")) {
		if (!fill_record(f, w, n, at)) {
			pcb_fault(b, f->path, at,
				  "a bad silk fill record (silk fill X Y X Y X "
				  "Y... [hole X Y X Y X Y...]...)");
		}
	} else if (!strcmp(w[0], "silk")) {
		ok = silk_record(f, w, n);
	} else if (!strcmp(w[0], "drill")) {
		ok = npth_record(f, w, n);
	} else if (n == 2 && !strcmp(w[0], "court") && !strcmp(w[1], "none")) {
		f->nocourt = 1;
	} else if (!strcmp(w[0], "court")) {
		ok = court_record(f, w, n);
	} else if (!strcmp(w[0], "keepout")) {
		ok = keep_record(f, w, n, at);
	} else if (!strcmp(w[0], "assembly")) {
		ok = assembly_record(f, w, n);
	} else if (!strcmp(w[0], "joined") || !strcmp(w[0], "tie") ||
		   !strcmp(w[0], "hot")) {
		pins_record(b, f, w, n, at);
	} else if (!strcmp(w[0], "lead")) {
		lead_record(b, f, w, n, at);
	} else if (n == 2 && !strcmp(w[0], "bom") && !strcmp(w[1], "no")) {
		f->nobom = 1;
	} else if (n == 2 && !strcmp(w[0], "cpl") && !strcmp(w[1], "no")) {
		f->nocpl = 1;
	} else if (n == 1 && !strcmp(w[0], "maskbridge")) {
		f->maskbridge = 1;
	} else if (n == 2 && !strcmp(w[0], "pin1") && !strcmp(w[1], "none")) {
		f->pin1none = 1;
		if (!remark) {
			pcb_fault(b, f->path, at,
				  "pin1 none without a comment line before "
				  "it giving the reason (pcbfp(5))");
		}
	} else if (n == 2 && !strcmp(w[0], "status") && f->untested < 0 &&
		   (!strcmp(w[1], "tested") || !strcmp(w[1], "untested"))) {
		f->untested = w[1][0] == 'u';
	} else {
		ok = 0;
	}
	if (!ok) {
		pcb_fault(b, f->path, at, "a bad %s record (pcbfp(5))", w[0]);
	}
}

// Joins the pads of each pin of f with pads on both sides, one of
// them on the far side (bottom): the part's body joins them.
static void both_sides(struct fp *f)
{
	for (size_t k = 0; k < f->npad; k++) {
		for (size_t m = 0; f->pad[k].far && m < f->npad; m++) {
			if (!f->pad[m].far &&
			    !strcmp(f->pad[k].name, f->pad[m].name)) {
				f->pad[k].joined = f->pad[m].joined = 1;
			}
		}
	}
	for (size_t k = 0; k < f->npad; k++) {
		for (size_t m = 0; f->pad[k].joined && m < f->npad; m++) {
			if (!strcmp(f->pad[k].name, f->pad[m].name)) {
				f->pad[m].joined = 1;
			}
		}
	}
}

// Reads the footprint f from in.
static void read_fp(struct pcb *b, FILE *in, struct fp *f)
{
	char *buf = NULL;
	size_t cap = 0;
	int at = 0;
	int remark = 0; // The line before is a comment line.

	f->court[0] = 1; // No box yet.
	f->untested = -1;
	while (get_line(&buf, &cap, in) >= 0) {
		size_t room = (strlen(buf) / 2) + 2;
		char **w = (char **)pcb_alloc(room * sizeof *w);
		size_t lead = strspn(buf, " \t");
		int note = buf[lead] == '#';
		int n = split(buf, w, (int)room, 0);

		at++;
		if (n > 0) {
			fp_record(b, f, w, n, at, remark);
		}
		remark = note;
		free((void *)w);
	}
	free(buf);
	both_sides(f);
	if (f->nocourt && f->ncourt) {
		pcb_fault(b, f->path, 0, "court none and a court record");
	}
	if (f->nocourt || !f->ncourt) {
		extent(f);
	}
}

// The footprint of the name, read once, or NULL (a fault of line).
static struct fp *footprint(struct pcb *b, const char *name, int line)
{
	struct fp *f = NULL;
	FILE *in = NULL;
	char *path = NULL;

	for (size_t i = 0; i < b->nfp; i++) {
		if (!strcmp(b->fps[i]->name, name)) {
			return b->fps[i];
		}
	}
	size_t lib = 0;

	for (; !in && !strchr(name, '/') && lib < b->nlib; lib++) {
		size_t room = strlen(b->lib[lib]) + strlen(name) + 5;

		free(path);
		path = pcb_alloc(room);
		(void)snprintf(path, room, "%s/%s.fp", b->lib[lib], name);
		in = fopen(path, "r");
	}
	if (!in) {
		free(path);
		pcb_fault(b, NULL, line, "no footprint %s", name);
		return NULL;
	}
	f = pcb_alloc(sizeof *f);
	f->name = pcb_strdup(name);
	f->path = path;
	read_fp(b, in, f);
	(void)fclose(in);
	// The source's own footprints (the first library) may say no
	// status, untested; a library's must.
	if (f->untested < 0 && lib > 1) {
		pcb_fault(b, f->path, 0, "no status record (pcbfp(5))");
	}
	f->untested = f->untested != 0;
	b->fps = (struct fp **)pcb_grow((void *)b->fps, b->nfp, sizeof *b->fps);
	b->fps[b->nfp++] = f;
	return f;
}

// ---- The netlist

// The pins of a net, by part and pin number, until the footprints say
// which pads they are.
struct pins {
	size_t *part, n;
	char **num;
};

static void add_field(struct pcb_part *q, char *name, char *v)
{
	q->field = (char **)pcb_grow((void *)q->field, 2 * q->nfield,
				     2 * sizeof *q->field);
	q->field[2 * q->nfield] = name;
	q->field[(2 * q->nfield) + 1] = v;
	q->nfield++;
}

// Reads a field word NAME=VALUE of part q; returns 0 if it is bad.
static int field_word(struct pcb_part *q, const char *word)
{
	const char *eq = strchr(word, '=');
	char *name = NULL;
	char *v = NULL;

	if (!eq || eq == word) {
		return 0;
	}
	name = pcb_strdup(word);
	name[eq - word] = 0;
	v = pcb_strdup(eq + 1);
	if (!field_unput(name) || !field_unput(v)) {
		free(name);
		free(v);
		return 0;
	}
	add_field(q, name, v);
	return 1;
}

// Sets *s to a copy of v, the old freed.
static void set_word(char **s, const char *v)
{
	free(*s);
	*s = pcb_strdup(v);
}

// Takes the word k of value v of a part record, an mpn or a subfield of
// the last, into q; returns 0 on a fault.
static int mpn_take(struct pcb_part *q, const char *k, const char *v)
{
	int i = mpn_word(k);
	char *t = NULL;

	if (i == MPN_NAME) {
		q->mpn = pcb_grow(q->mpn, q->nmpn, sizeof *q->mpn);
		q->nmpn++;
	} else if (!q->nmpn || q->mpn[q->nmpn - 1].v[i]) {
		return 0;
	}
	t = pcb_strdup(v);
	q->mpn[q->nmpn - 1].v[i] = t;
	return field_unput(t);
}

// Reads a part record of the netlist, of the n words w, line at of
// path: of board no into the parts off the board.
static void netlist_part(struct pcb *b, const char *path, int at, char **w,
			 int n)
{
	struct pcb_part q;
	int off = 0;

	memset(&q, 0, sizeof q);
	q.hotvias = -1;
	q.ref = pcb_strdup(w[1]);
	q.type = pcb_strdup(w[2]);
	q.name = pcb_strdup(w[1]);
	q.seq = b->npart + b->noff;
	for (int i = 3; i + 1 < n; i += 2) {
		if (!strcmp(w[i], "name")) {
			set_word(&q.name, w[i + 1]);
		} else if (!strcmp(w[i], "value")) {
			set_word(&q.value, w[i + 1]);
			if (!field_unput(q.value)) {
				pcb_fault(b, path, at, "a bad value %s",
					  w[i + 1]);
			}
		} else if (!strcmp(w[i], "footprint")) {
			set_word(&q.fpname, w[i + 1]);
			if (!field_unput(q.fpname)) {
				pcb_fault(b, path, at, "a bad footprint %s",
					  w[i + 1]);
			}
		} else if (!strcmp(w[i], "hotvias")) {
			if (!hot_vias(w[i + 1], &q.hotvias)) {
				pcb_fault(b, path, at, "a bad hotvias %s",
					  w[i + 1]);
			}
		} else if (mpn_word(w[i]) >= 0) {
			if (!mpn_take(&q, w[i], w[i + 1])) {
				pcb_fault(b, path, at, "a bad %s %s", w[i],
					  w[i + 1]);
			}
		} else if (!strcmp(w[i], "rating")) {
			add_field(&q, pcb_strdup(w[i]), pcb_strdup(w[i + 1]));
		} else if (!strcmp(w[i], "field")) {
			if (!field_word(&q, w[i + 1])) {
				pcb_fault(b, path, at, "a bad field %s",
					  w[i + 1]);
			}
		} else if (!strcmp(w[i], "dnp")) {
			q.dnp = !strcmp(w[i + 1], "yes");
		} else if (!strcmp(w[i], "bom")) {
			q.nobom = !strcmp(w[i + 1], "no");
		} else if (!strcmp(w[i], "board")) {
			off = !strcmp(w[i + 1], "no");
		} else if (!strcmp(w[i], "untested")) {
			set_word(&q.untested, w[i + 1]);
		} else if (!strcmp(w[i], "table")) {
			set_word(&q.table, w[i + 1]);
		} else if (!strcmp(w[i], "swap")) {
			set_word(&q.swap, w[i + 1]);
		} else if (!strcmp(w[i], "pins")) {
			set_word(&q.pins, w[i + 1]);
		}
	}
	if (off) {
		b->off = pcb_grow(b->off, b->noff, sizeof *b->off);
		b->off[b->noff++] = q;
		return;
	}
	b->part = pcb_grow(b->part, b->npart, sizeof *b->part);
	b->part[b->npart++] = q;
}

// Adds the pin REF.NUM of word w to pins pn; a pin of a part off the
// board is passed over.
static void add_pin(const struct pcb *b, struct pins *pn, const char *w)
{
	const char *dot = strrchr(w, '.');
	size_t q = 0;

	if (!dot) {
		return;
	}
	while (q < b->npart &&
	       (strlen(b->part[q].ref) != (size_t)(dot - w) ||
		strncmp(b->part[q].ref, w, (size_t)(dot - w)))) {
		q++;
	}
	if (q < b->npart) {
		pn->part = pcb_grow(pn->part, pn->n, sizeof *pn->part);
		pn->num = (char **)pcb_grow((void *)pn->num, pn->n,
					    sizeof *pn->num);
		pn->part[pn->n] = q;
		pn->num[pn->n++] = pcb_strdup(dot + 1);
	}
}

// Reads a net record of the n words w into a net more, its pins into
// (*pins)[nnet].
static void netlist_net(struct pcb *b, char **w, int n, struct pins **pins)
{
	struct pcb_net t;
	int i = 2;

	memset(&t, 0, sizeof t);
	t.name = pcb_strdup(w[1]);
	i += i < n && !strcmp(w[i], "global");
	if (i + 1 < n && !strcmp(w[i], "class")) {
		t.klass = pcb_strdup(w[i + 1]);
		i += 2;
	}
	b->net = pcb_grow(b->net, b->nnet, sizeof *b->net);
	*pins = pcb_grow(*pins, b->nnet, sizeof **pins);
	for (; i < n; i++) {
		add_pin(b, &(*pins)[b->nnet], w[i]);
	}
	b->net[b->nnet++] = t;
}

// Reads a class record, class CLASS width W, into a class more of no
// line.
static void netlist_class(struct pcb *b, char **w)
{
	struct pcb_class c = { NULL, 0, 0, 0 };

	if (!number(w[3], &c.width) || !(c.width > 0)) {
		return;
	}
	c.name = pcb_strdup(w[1]);
	b->klass = pcb_grow(b->klass, b->nclass, sizeof *b->klass);
	b->klass[b->nclass++] = c;
}

// Reads a title record of the netlist of the path, at line at, past its
// first word: KEY, escaped, and TEXT to the end of the line.
static void netlist_title(struct pcb *b, const char *path, int at,
			  const char *rec)
{
	size_t n = strcspn(rec, " \t\r\n");
	char *key = pcb_alloc(n + 1);
	const char *text = rec + n + (rec[n] == ' ' || rec[n] == '\t');

	memcpy(key, rec, n);
	key[n] = 0;
	if (!n || !field_unput(key)) {
		pcb_fault(b, path, at, "a bad title record");
		free(key);
		return;
	}
	b->title = pcb_grow(b->title, (2 * b->ntitle) + 1, sizeof *b->title);
	b->title[2 * b->ntitle] = key;
	b->title[(2 * b->ntitle) + 1] = pcb_strdup(text);
	b->title[(2 * b->ntitle) + 1][strcspn(text, "\r\n")] = 0;
	b->ntitle++;
}

// Reads a layout record of the netlist past its first word: GROUP and
// TEXT to the end of the line.
static void netlist_layout(struct pcb *b, const char *rec)
{
	size_t n = strcspn(rec, " \t\r\n");
	const char *text = rec + n + (rec[n] == ' ' || rec[n] == '\t');
	char *g = pcb_alloc(n + 1);

	memcpy(g, rec, n);
	g[n] = 0;
	b->layout =
		pcb_grow(b->layout, (2 * b->nlayout) + 1, sizeof *b->layout);
	b->layout[2 * b->nlayout] = g;
	b->layout[(2 * b->nlayout) + 1] = pcb_strdup(text);
	b->layout[(2 * b->nlayout) + 1][strcspn(text, "\r\n")] = 0;
	b->nlayout++;
}

// Reads the netlist of the path, named at line of the source: its parts
// and nets, the pins of each net into (*pins)[net] and those of no net
// into (*pins)[nnet].
static void read_netlist(struct pcb *b, const char *path, int line,
			 struct pins **pins)
{
	FILE *f = fopen(path, "r");
	char *buf = NULL;
	size_t cap = 0;
	int at = 0;
	struct pins lone = { NULL, 0, NULL };

	if (!f) {
		pcb_fault(b, NULL, line, "cannot read %s", path);
		return;
	}
	while (get_line(&buf, &cap, f) >= 0) {
		size_t room = (strlen(buf) / 2) + 2;
		char **w = NULL;
		int n = 0;

		if (!strncmp(buf, "rev ", 4)) { // Text to the end of the line.
			free(b->rev);
			b->rev = pcb_strdup(buf + 4);
			b->rev[strcspn(b->rev, "\r\n")] = 0;
		} else if (!strncmp(buf, "title ", 6)) {
			netlist_title(b, path, at + 1, buf + 6);
		} else if (!strncmp(buf, "layout ", 7)) {
			netlist_layout(b, buf + 7);
		}
		w = (char **)pcb_alloc(room * sizeof *w);
		n = split(buf, w, (int)room, 0);
		at++;
		if (n >= 3 && !strcmp(w[0], "part")) {
			netlist_part(b, path, at, w, n);
		} else if (n >= 2 && !strcmp(w[0], "net")) {
			netlist_net(b, w, n, pins);
		} else if (n == 4 && !strcmp(w[0], "class") &&
			   !strcmp(w[2], "width")) {
			netlist_class(b, w);
		} else if (n == 3 && !strcmp(w[0], "pin")) {
			add_pin(b, &lone, w[1]);
		}
		free((void *)w);
	}
	free(buf);
	(void)fclose(f);
	*pins = pcb_grow(*pins, b->nnet, sizeof **pins);
	(*pins)[b->nnet] = lone;
}

// Whether pins pn hold a pin of part q, numbered num (any, if NULL).
static int has_pin(const struct pins *pn, size_t q, const char *num)
{
	for (size_t j = 0; j < pn->n; j++) {
		if (pn->part[j] == q && (!num || !strcmp(pn->num[j], num))) {
			return 1;
		}
	}
	return 0;
}

// Whether pad p of footprint f is the first of its pin.
static int first_pad(const struct fp *f, size_t p)
{
	for (size_t e = 0; e < p; e++) {
		if (!strcmp(f->pad[e].name, f->pad[p].name)) {
			return 0;
		}
	}
	return 1;
}

// Tells each pad of a footprint of no pin of its part, of a part with
// pins.
static void pads_of_no_pin(struct pcb *b, const struct pins *pins)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct fp *f = b->part[q].fp;
		int any = 0;

		for (size_t k = 0; !any && k <= b->nnet; k++) {
			any = has_pin(&pins[k], q, NULL);
		}
		for (size_t p = 0; any && f && p < f->npad; p++) {
			int pin = 0;

			for (size_t k = 0; !pin && k <= b->nnet; k++) {
				pin = has_pin(&pins[k], q, f->pad[p].name);
			}
			if (!pin && first_pad(f, p)) {
				pcb_fault(b, NULL, b->part[q].line,
					  "%s (%s) pad %s of footprint %s: "
					  "no pin",
					  b->part[q].name, pcb_ref(&b->part[q]),
					  f->pad[p].name, f->name);
			}
		}
	}
}

// Gives each net the pads of its pins, every pad of the footprint that
// bears the pin's number, and frees the pins; tells each pin its part's
// footprint has no pad of, and each pad of no pin.
static void give_pads(struct pcb *b, struct pins *pins)
{
	for (size_t k = 0; pins && k <= b->nnet; k++) {
		const struct pins *pn = &pins[k];

		for (size_t j = 0; j < pn->n; j++) {
			const struct pcb_part *q = &b->part[pn->part[j]];
			size_t hit = 0;

			for (size_t p = 0; q->fp && p < q->fp->npad; p++) {
				struct pcb_net *t = &b->net[k];

				if (strcmp(q->fp->pad[p].name, pn->num[j])) {
					continue;
				}
				hit++;
				if (k < b->nnet) {
					t->end = pcb_grow(t->end, t->nend,
							  sizeof *t->end);
					t->end[t->nend].part = pn->part[j];
					t->end[t->nend++].pad = p;
				}
			}
			if (q->fp && !hit) {
				pcb_fault(b, NULL, q->line,
					  "%s (%s) pin %s: no pad of "
					  "footprint %s",
					  q->name, pcb_ref(q), pn->num[j],
					  q->fp->name);
			}
		}
	}
	if (pins) {
		pads_of_no_pin(b, pins);
	}
	for (size_t k = 0; pins && k <= b->nnet; k++) {
		for (size_t j = 0; j < pins[k].n; j++) {
			free(pins[k].num[j]);
		}
		free((void *)pins[k].num);
		free(pins[k].part);
	}
	free(pins);
}

int pcb_net_of(const struct pcb *b, size_t q, size_t k)
{
	if (!b->netbase || q >= b->npart ||
	    b->netbase[q] + k >= b->netbase[q + 1]) {
		return -1;
	}
	return b->netat[b->netbase[q] + k];
}

// The net of each pad, for pcb_net_of: the first net with an end at it.
static void net_at_pads(struct pcb *b)
{
	b->netbase = pcb_alloc((b->npart + 1) * sizeof *b->netbase);
	for (size_t q = 0; q < b->npart; q++) {
		const struct fp *f = b->part[q].fp;

		b->netbase[q + 1] = b->netbase[q] + (f ? f->npad : 0);
	}
	b->netat = pcb_alloc((b->netbase[b->npart] + 1) * sizeof *b->netat);
	for (size_t i = 0; i < b->netbase[b->npart]; i++) {
		b->netat[i] = -1;
	}
	for (size_t i = b->nnet; i-- > 0;) {
		for (size_t j = 0; j < b->net[i].nend; j++) {
			const struct pcb_end *e = &b->net[i].end[j];

			b->netat[b->netbase[e->part] + e->pad] = (int)i;
		}
	}
}

// ---- The source

// A statement: its words, in the buffer of its text, and its line.
struct stmt {
	char **w, *text;
	int n, line;
};

// The index of the part of the name, -1 for none.
static long part_named(const struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->npart; i++) {
		if (!strcmp(b->part[i].name, name)) {
			return (long)i;
		}
	}
	return -1;
}

static long net_named(const struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->nnet; i++) {
		if (!strcmp(b->net[i].name, name)) {
			return (long)i;
		}
	}
	return -1;
}

// Reads a turn, 0, 90, 180 or 270, of the word w into r; returns 0 if
// it is none.
static int turn_word(const char *w, int step, int *r)
{
	double v = 0;

	if (!number(w, &v) || fmod(v, step) != 0 || v < 0 || v >= TURN) {
		return 0;
	}
	*r = (int)v;
	return 1;
}

// Reads the points of statement st from word *i on, up to the first
// word that is no number, into a new array *xy (x and y by turns);
// returns their number, -1 for an odd count of numbers.
static long points(const struct stmt *st, int *i, double **xy)
{
	int k = *i;
	double v = 0;

	while (k < st->n && number(st->w[k], &v)) {
		k++;
	}
	*xy = pcb_alloc((size_t)(k - *i + 1) * sizeof **xy);
	if ((k - *i) % 2) {
		return -1;
	}
	(void)numbers(st->w + *i, k - *i, *xy);
	k -= *i;
	*i += k;
	return k / 2;
}

// Reads the option of words st->w[*i] on: the word alone, or the word
// and n numbers into v; returns 0 if word *i is not it, or if its
// numbers are bad, a fault.
static int option(struct pcb *b, const struct stmt *st, int *i,
		  const char *word, int n, double *v)
{
	if (*i >= st->n || strcmp(st->w[*i], word) != 0) {
		return 0;
	}
	if (*i + n >= st->n || !numbers(st->w + *i + 1, n, v)) {
		pcb_fault(b, NULL, st->line, "%s: %s takes %d number%s",
			  st->w[0], word, n, n == 1 ? "" : "s");
		*i = st->n;
		return 0;
	}
	*i += n + 1;
	return 1;
}

// Reads the option rot R of words st->w[*i] on into *r, a fault if R
// is no turn of a multiple of step degrees (QUARTER, or EIGHTH of a
// part); returns 0 if word *i is not rot.
static int rot_option(struct pcb *b, const struct stmt *st, int *i, int step,
		      int *r)
{
	double v = 0;

	if (!option(b, st, i, "rot", 1, &v)) {
		return 0;
	}
	if (!turn_word(st->w[*i - 1], step, r)) {
		pcb_fault(b, NULL, st->line,
			  step == QUARTER ?
				  "%s: rot 0, 90, 180 or 270" :
				  "%s: rot 0, 45, 90, 135, 180, 225, 270 or "
				  "315",
			  st->w[0]);
	}
	return 1;
}

static void bad(struct pcb *b, const struct stmt *st, const char *form)
{
	pcb_fault(b, NULL, st->line, "%s: not %s", st->w[0], form);
}

// Tells the words of st from i on that no option took.
static void rest(struct pcb *b, const struct stmt *st, int i)
{
	if (i < st->n) {
		pcb_fault(b, NULL, st->line, "%s: what is %s?", st->w[0],
			  st->w[i]);
	}
}

// Reads a box X0 Y0 X1 Y1 of words w into c, ordered; returns 0 if it
// is bad or empty.
static int box_words(char **w, double c[4])
{
	double v[4];

	if (!numbers(w, 4, v)) {
		return 0;
	}
	c[0] = fmin(v[0], v[2]);
	c[1] = fmin(v[1], v[3]);
	c[2] = fmax(v[0], v[2]);
	c[3] = fmax(v[1], v[3]);
	return c[2] > c[0] && c[3] > c[1];
}

static void st_board(struct pcb *b, const struct stmt *st)
{
	if (st->n != BOX_WORDS || !box_words(st->w + 1, b->board)) {
		bad(b, st, "board X0 Y0 X1 Y1");
	}
}

static void st_cutout(struct pcb *b, const struct stmt *st)
{
	double c[4];
	double r = 0;
	int i = BOX_WORDS;

	if (st->n < BOX_WORDS || !box_words(st->w + 1, c)) {
		bad(b, st, "cutout X0 Y0 X1 Y1 [round R]");
		return;
	}
	(void)option(b, st, &i, "round", 1, &r);
	rest(b, st, i);
	if (r < 0 || r > fmin(c[2] - c[0], c[3] - c[1]) / 2) {
		pcb_fault(b, NULL, st->line,
			  "cutout: round R from 0 to half its narrower side");
		r = 0;
	}
	b->cut = pcb_grow((void *)b->cut, b->ncut, sizeof *b->cut);
	b->cutr = pcb_grow(b->cutr, b->ncut, sizeof *b->cutr);
	memcpy(b->cut[b->ncut], c, sizeof c);
	b->cutr[b->ncut++] = r;
}

static void st_layers(struct pcb *b, const struct stmt *st)
{
	double v = 0;

	if (st->n != 2 || !number(st->w[1], &v) || v < 2 || v > MOST_LAYERS ||
	    fmod(v, 2) != 0) {
		bad(b, st, "layers N, N even from 2 to 32");
		return;
	}
	b->nlayer = (size_t)v;
}

static void st_rule(struct pcb *b, const struct stmt *st)
{
	static const char *const name[] = {
		"clearance",   "track",	       "trackmin",   "edge",
		"viagap",      "maskweb",      "drillgap",   "holegap",
		"ring",	       "viaring",      "drill",	     "unplated",
		"zonegap",     "fillwidth",    "thermalgap", "spokewidth",
		"refsize",     "silkwidth",    "silktext",   "silkgap",
		"neck",	       "decap",	       "probe",	     "fidedge",
		"conngap",     "hotpitch",     "gndprobe",   "viadrillgap",
		"viaholegap",  "unplatedring", "ringnote",   "holenote",
		"viaringnote", "holetol",      "holepos",    "aspect",
		"tentdrill",   "padgap",       "maskmargin", "masktrack",
		"pourgap",
	};
	double *const at[] = {
		&b->clearance,	 &b->track,	 &b->trackmin,
		&b->edge,	 &b->viagap,	 &b->maskweb,
		&b->drillgap,	 &b->holegap,	 &b->ring,
		&b->viaring,	 &b->drillmin,	 &b->unplated,
		&b->zonegap,	 &b->fillwidth,	 &b->thermalgap,
		&b->spokewidth,	 &b->refsize,	 &b->silkwidth,
		&b->silktext,	 &b->silkgap,	 &b->neck,
		&b->decap,	 &b->probe,	 &b->fidedge,
		&b->conngap,	 &b->hotpitch,	 &b->gndprobe,
		&b->viadrillgap, &b->viaholegap, &b->unplatedring,
		&b->ringnote,	 &b->holenote,	 &b->viaringnote,
		&b->holetol,	 &b->holepos,	 &b->aspect,
		&b->tentdrill,	 &b->padgap,	 &b->maskmargin,
		&b->masktrack,	 &b->pourgap,
	};
	double v[2];

	if (st->n == 4 && !strcmp(st->w[1], "via") &&
	    numbers(st->w + 2, 2, v) && v[1] > 0 && v[0] > v[1]) {
		b->via_dia = v[0];
		b->via_drill = v[1];
		return;
	}
	if (st->n == 3 && !strcmp(st->w[1], "spokes") && number(st->w[2], v) &&
	    v[0] >= 0 && v[0] <= PCB_SPOKES && fmod(v[0], 1) == 0) {
		b->spokes = (int)v[0];
		return;
	}
	if (st->n == 3 && !strcmp(st->w[1], "fiducials") &&
	    number(st->w[2], v) && v[0] >= 0 && v[0] <= INT_MAX &&
	    fmod(v[0], 1) == 0) {
		b->fiducials = (int)v[0];
		return;
	}
	for (size_t i = 0; st->n == 3 && i < sizeof at / sizeof at[0]; i++) {
		if (!strcmp(st->w[1], name[i]) && number(st->w[2], v) &&
		    v[0] >= 0) {
			*at[i] = v[0];
			return;
		}
	}
	bad(b, st, "rule NAME VALUE of pcb(5), nor rule via DIA DRILL");
}

// class CLASS clearance D: of a class of the netlist, if it has it.
static void st_class(struct pcb *b, const struct stmt *st)
{
	struct pcb_class *c = NULL;
	double d = 0;
	int i = 2;

	if (st->n >= 4 && !strcmp(st->w[2], "width")) {
		pcb_fault(b, NULL, st->line,
			  "class %s: a class's width is the schematic's, "
			  "class CLASS width W of sch(5)",
			  st->w[1]);
		return;
	}
	if (st->n != 4 || !option(b, st, &i, "clearance", 1, &d)) {
		bad(b, st, "class CLASS clearance D");
		return;
	}
	for (size_t k = 0; k < b->nclass; k++) {
		if (!strcmp(b->klass[k].name, st->w[1])) {
			c = &b->klass[k];
		}
	}
	if (c && c->line) {
		pcb_fault(b, NULL, st->line, "class %s: said at line %d",
			  st->w[1], c->line);
		return;
	}
	if (!c) {
		b->klass = pcb_grow(b->klass, b->nclass, sizeof *b->klass);
		c = &b->klass[b->nclass++];
		c->name = pcb_strdup(st->w[1]);
		c->width = 0;
	}
	c->clearance = d;
	c->line = st->line;
}

// part NAME X Y [rot R] [bottom] [solid] [overedge] [spokewidth W]
// [spokes N], of the footprint the netlist gives the part.
static void st_part(struct pcb *b, const struct stmt *st)
{
	long q = st->n >= 4 ? part_named(b, st->w[1]) : -1;
	struct pcb_part *p = NULL;
	double v[2];
	int i = 4;

	// Of the old form, part NAME FOOTPRINT X Y: no word of the new
	// is a number after Y.
	if (st->n >= BOX_WORDS && numbers(st->w + 3, 2, v)) {
		pcb_fault(b, NULL, st->line,
			  "part %s: its footprint %s is named in the schematic "
			  "(sch(5)), not here",
			  st->w[1], st->w[2]);
		return;
	}
	if (st->n < 4 || !numbers(st->w + 2, 2, v)) {
		bad(b, st,
		    "part NAME X Y [rot R] [bottom] [solid] [overedge] "
		    "[spokewidth W] [spokes N]");
		return;
	}
	if (q < 0) {
		pcb_fault(b, NULL, st->line, "part %s: no part of the netlist",
			  st->w[1]);
		return;
	}
	p = &b->part[q];
	if (p->line) {
		pcb_fault(b, NULL, st->line, "part %s: placed at line %d",
			  st->w[1], p->line);
		return;
	}
	p->line = st->line;
	p->x = v[0];
	p->y = v[1];
	for (;;) {
		if (option(b, st, &i, "bottom", 0, v)) {
			p->bottom = 1;
		} else if (option(b, st, &i, "solid", 0, v)) {
			p->solid = 1;
		} else if (option(b, st, &i, "overedge", 0, v)) {
			p->overedge = 1;
		} else if (option(b, st, &i, "spokewidth", 1, v)) {
			if (v[0] <= 0) {
				pcb_fault(b, NULL, st->line,
					  "part %s: spokewidth %s, not over 0",
					  p->name, st->w[i - 1]);
			}
			p->spokewidth = fmax(v[0], 0);
		} else if (option(b, st, &i, "spokes", 1, v)) {
			if (v[0] < 1 || v[0] > PCB_SPOKES ||
			    fmod(v[0], 1) != 0) {
				pcb_fault(b, NULL, st->line,
					  "part %s: spokes %s, not 1 to %d",
					  p->name, st->w[i - 1], PCB_SPOKES);
			} else {
				p->spokes = (int)v[0];
			}
		} else if (!rot_option(b, st, &i, EIGHTH, &p->rot)) {
			break;
		}
	}
	rest(b, st, i);
	if (!p->fpname) {
		pcb_fault(b, NULL, st->line,
			  "part %s (%s): no footprint in the netlist (sch(5))",
			  p->name, pcb_ref(p));
		return;
	}
	p->fp = footprint(b, p->fpname, st->line);
	p->placed = p->fp != NULL;
}

static void st_ref(struct pcb *b, const struct stmt *st)
{
	long q = st->n >= 3 ? part_named(b, st->w[1]) : -1;
	struct pcb_part *p = NULL;
	double v[2];
	int i = 4;

	if (q < 0) {
		pcb_fault(b, NULL, st->line, "ref: no part %s",
			  st->n > 1 ? st->w[1] : "named");
		return;
	}
	p = &b->part[q];
	if (p->refline) {
		pcb_fault(b, NULL, st->line, "ref %s: said at line %d",
			  st->w[1], p->refline);
		return;
	}
	p->refline = st->line;
	if (st->n == 3 && !strcmp(st->w[2], "off")) {
		p->refmode = 2;
		return;
	}
	if (st->n < 4 || !numbers(st->w + 2, 2, v)) {
		bad(b, st,
		    "ref PART X Y [size H] [rot R] [top|bottom], nor ref PART "
		    "off");
		return;
	}
	p->refmode = 1;
	p->refx = v[0];
	p->refy = v[1];
	for (;;) {
		if (option(b, st, &i, "top", 0, v)) {
			p->refside = 1;
		} else if (option(b, st, &i, "bottom", 0, v)) {
			p->refside = 2;
		} else if (!option(b, st, &i, "size", 1, &p->refsize) &&
			   !rot_option(b, st, &i, QUARTER, &p->refrot)) {
			break;
		}
	}
	rest(b, st, i);
}

// The net of the word w of st, a fault if none.
static int net_word(struct pcb *b, const struct stmt *st, const char *w)
{
	long n = net_named(b, w);

	if (n < 0) {
		pcb_fault(b, NULL, st->line, "%s: no net %s in the netlist",
			  st->w[0], w);
	}
	return (int)n;
}

// width NET W, said no more: a fault naming the schematic.
static void st_width(struct pcb *b, const struct stmt *st)
{
	pcb_fault(b, NULL, st->line,
		  "width: a track's width is its class's, class CLASS width "
		  "W of sch(5)");
}

// The pad of the pin word w, PART.PIN: the first of the part's pads
// named PIN, into e; 0, a fault, if there is none.
static int pin_word(struct pcb *b, const struct stmt *st, const char *w,
		    struct pcb_end *e)
{
	const char *dot = strrchr(w, '.');
	char *name = pcb_strdup(w);
	long q = -1;

	if (dot) {
		name[dot - w] = 0;
		q = part_named(b, name);
	}
	free(name);
	for (size_t k = 0;
	     q >= 0 && b->part[q].placed && k < b->part[q].fp->npad; k++) {
		if (!strcmp(b->part[q].fp->pad[k].name, dot + 1)) {
			e->part = (size_t)q;
			e->pad = k;
			return 1;
		}
	}
	pcb_fault(b, NULL, st->line, "%s: no pad %s of a part placed", st->w[0],
		  w);
	return 0;
}

static void st_decap(struct pcb *b, const struct stmt *st)
{
	struct pcb_decap d;

	memset(&d, 0, sizeof d);
	d.line = st->line;
	if (st->n != 4 || !number(st->w[3], &d.len) || !(d.len > 0)) {
		bad(b, st, "decap CAP.PIN PIN L");
		return;
	}
	if (!pin_word(b, st, st->w[1], &d.cap) ||
	    !pin_word(b, st, st->w[2], &d.pin)) {
		return;
	}
	if (b->part[d.cap.part].fp->npad != 2 ||
	    pcb_net_of(b, d.cap.part, d.cap.pad) < 0 ||
	    pcb_net_of(b, d.cap.part, d.cap.pad) !=
		    pcb_net_of(b, d.pin.part, d.pin.pad) ||
	    d.cap.part == d.pin.part) {
		pcb_fault(b, NULL, st->line,
			  "decap %s %s: a pin of a part of two pins and a "
			  "pin of another part on its net",
			  st->w[1], st->w[2]);
		return;
	}
	b->decaps = pcb_grow(b->decaps, b->ndecap, sizeof *b->decaps);
	b->decaps[b->ndecap++] = d;
}

static int layer_word(struct pcb *b, const struct stmt *st, const char *w)
{
	int l = layer_of(b, w);

	if (l < 0) {
		pcb_fault(b, NULL, st->line, "%s: no copper layer %s", st->w[0],
			  w);
	}
	return l;
}

static void st_track(struct pcb *b, const struct stmt *st)
{
	struct pcb_track t = { -1, -1, st->line, 0, NULL, 0 };
	int i = 3;
	long m = 0;

	if (st->n < TRACK_WORDS) {
		bad(b, st, "track NET LAYER X Y X Y... [width W]");
		return;
	}
	t.net = net_word(b, st, st->w[1]);
	t.layer = layer_word(b, st, st->w[2]);
	m = points(st, &i, &t.xy);
	if (m < 2) {
		bad(b, st, "track NET LAYER X Y X Y... [width W]");
		free(t.xy);
		return;
	}
	t.n = (size_t)m;
	if (option(b, st, &i, "width", 1, &t.w) && !(t.w > 0)) {
		pcb_fault(b, NULL, st->line, "track: width W above 0");
	}
	rest(b, st, i);
	if (t.net < 0 || t.layer < 0) {
		free(t.xy);
		return;
	}
	b->track_ = pcb_grow(b->track_, b->ntrack, sizeof *b->track_);
	b->track_[b->ntrack++] = t;
}

static void st_via(struct pcb *b, const struct stmt *st)
{
	struct pcb_via v = { -1, st->line, 0, 0, b->via_dia, b->via_drill };
	double d[2];
	int i = 4;

	if (st->n < 4 || !numbers(st->w + 2, 2, d)) {
		bad(b, st, "via NET X Y [size DIA DRILL]");
		return;
	}
	v.net = net_word(b, st, st->w[1]);
	v.x = d[0];
	v.y = d[1];
	if (option(b, st, &i, "size", 2, d)) {
		v.dia = d[0];
		v.drill = d[1];
		if (!(d[1] > 0) || !(d[0] > d[1])) {
			pcb_fault(b, NULL, st->line,
				  "via: size DIA DRILL, DIA past DRILL");
		}
	}
	rest(b, st, i);
	if (v.net >= 0) {
		b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
		b->via[b->nvia++] = v;
	}
}

// Reads the options of pour or plane r from words st->w[*i] on: solid
// (of a pour), gap D.
static void pour_options(struct pcb *b, const struct stmt *st, int *i,
			 struct pcb_pour *r)
{
	double v = 0;

	for (;;) {
		if (!r->plane && option(b, st, i, "solid", 0, &v)) {
			r->solid = 1;
		} else if (option(b, st, i, "gap", 1, &v)) {
			if (!(v >= 0)) {
				pcb_fault(b, NULL, st->line,
					  "%s: gap D, D 0 or more", st->w[0]);
			}
			r->gap = fmax(v, 0);
		} else {
			return;
		}
	}
}

static void st_pour(struct pcb *b, const struct stmt *st)
{
	struct pcb_pour r = {
		-1, -1, 0, st->line, 0, NULL, 0, { 1, 0, 0, 0 }, 0
	};
	int i = 3;
	long m = 0;

	if (st->n < POUR_WORDS) {
		bad(b, st, "pour NET LAYER X Y X Y X Y... [solid] [gap D]");
		return;
	}
	r.net = net_word(b, st, st->w[1]);
	r.layer = layer_word(b, st, st->w[2]);
	m = points(st, &i, &r.xy);
	if (m < POLY_LEAST || poly_crosses(r.xy, (size_t)m)) {
		pcb_fault(b, NULL, st->line,
			  "pour: a polygon of 3 corners or more, its edges "
			  "not crossing");
		free(r.xy);
		return;
	}
	r.n = (size_t)m;
	pour_options(b, st, &i, &r);
	rest(b, st, i);
	if (r.net < 0 || r.layer < 0) {
		free(r.xy);
		return;
	}
	for (size_t k = 0; k < r.n; k++) {
		box_grow(r.box, r.xy[2 * k], r.xy[(2 * k) + 1], r.xy[2 * k],
			 r.xy[(2 * k) + 1]);
	}
	b->pour = pcb_grow(b->pour, b->npour, sizeof *b->pour);
	b->pour[b->npour++] = r;
}

static void st_plane(struct pcb *b, const struct stmt *st)
{
	struct pcb_pour r = {
		-1, -1, 0, st->line, 0, NULL, 0, { 1, 0, 0, 0 }, 0
	};
	int i = 3;
	long m = 0;

	if (st->n < 3) {
		bad(b, st, "plane NET LAYER [X Y X Y X Y...] [gap D]");
		return;
	}
	r.plane = PCB_PLANE;
	r.net = net_word(b, st, st->w[1]);
	r.layer = layer_word(b, st, st->w[2]);
	if (st->n == 3 || !strcmp(st->w[3], "gap")) {
		const double *c = b->board;
		const double xy[8] = { c[0], c[1], c[2], c[1],
				       c[2], c[3], c[0], c[3] };

		r.plane = PCB_WHOLE;
		m = 4;
		r.xy = pcb_alloc(sizeof xy);
		memcpy(r.xy, xy, sizeof xy);
	} else {
		m = points(st, &i, &r.xy);
		if (m < POLY_LEAST || poly_crosses(r.xy, (size_t)m)) {
			pcb_fault(b, NULL, st->line,
				  "plane: a polygon of 3 corners or more, its "
				  "edges not crossing");
			free(r.xy);
			return;
		}
	}
	pour_options(b, st, &i, &r);
	rest(b, st, i);
	r.n = (size_t)m;
	if (r.net < 0 || r.layer < 0) {
		free(r.xy);
		return;
	}
	for (size_t k = 0; k < r.n; k++) {
		box_grow(r.box, r.xy[2 * k], r.xy[(2 * k) + 1], r.xy[2 * k],
			 r.xy[(2 * k) + 1]);
	}
	b->pour = pcb_grow(b->pour, b->npour, sizeof *b->pour);
	b->pour[b->npour++] = r;
}

// keepout [tracks] [vias] [pours] [LAYER...] rect X0 Y0 X1 Y1 | poly X
// Y X Y X Y... | net NET D; the net form forbids pours only.
static void st_keepout(struct pcb *b, const struct stmt *st)
{
	static const char *form = "keepout [tracks] [vias] [pours] [LAYER...] "
				  "rect X0 Y0 X1 Y1 | poly X Y X Y X Y... | "
				  "net NET D";
	struct fp_keep k = { NULL, 0, 0, 0, st->line };
	struct pcb_keep e = { NULL, 0, 0, 0, -1, 0, st->line };
	int i = 1;

	keep_forbid(st->w, st->n, &i, &k);
	e.forbid = k.forbid;
	while (i < st->n && layer_of(b, st->w[i]) >= 0) {
		e.layers |= 1UL << layer_of(b, st->w[i++]);
	}
	if (i < st->n && !strcmp(st->w[i], "net")) {
		if (i + 3 != st->n || !number(st->w[i + 2], &e.margin) ||
		    !(e.margin >= 0)) {
			bad(b, st, form);
			return;
		}
		if (e.forbid != PCB_KEEP_POURS) {
			pcb_fault(b, NULL, st->line,
				  "keepout: the net form forbids pours only");
			return;
		}
		e.net = net_word(b, st, st->w[i + 1]);
		if (e.net < 0) {
			return;
		}
	} else if (keep_shape(st->w, st->n, i, &k)) {
		e.xy = k.xy;
		e.n = k.n;
	} else {
		bad(b, st, form);
		return;
	}
	b->keep = pcb_grow(b->keep, b->nkeep, sizeof *b->keep);
	b->keep[b->nkeep++] = e;
}

static void st_overlap(struct pcb *b, const struct stmt *st)
{
	long q[2] = { -1, -1 };

	if (st->n != 3) {
		bad(b, st, "overlap PART PART");
		return;
	}
	for (int k = 0; k < 2; k++) {
		q[k] = part_named(b, st->w[k + 1]);
		if (q[k] < 0) {
			pcb_fault(b, NULL, st->line, "overlap: no part %s",
				  st->w[k + 1]);
		}
	}
	if (q[0] >= 0 && q[1] >= 0) {
		b->overlap =
			pcb_grow(b->overlap, b->noverlap, sizeof *b->overlap);
		b->overlap[b->noverlap++] = (struct pcb_overlap){ (size_t)q[0],
								  (size_t)q[1],
								  st->line };
	}
}

// The text of the netlist's title field of key, its first len bytes,
// Rev its rev record; NULL if it has none.
static const char *title_of(const struct pcb *b, const char *key, size_t len)
{
	if (len == strlen("Rev") && !strncmp(key, "Rev", len)) {
		return b->rev;
	}
	for (size_t i = 0; i < b->ntitle; i++) {
		if (strlen(b->title[2 * i]) == len &&
		    !strncmp(b->title[2 * i], key, len)) {
			return b->title[(2 * i) + 1];
		}
	}
	return NULL;
}

// The length of the key of a $KEY at s: a letter, then letters, digits
// and _; 0 if s holds none.
static size_t key_len(const char *s)
{
	size_t n = 0;

	if (s[0] != '$' || !isalpha((unsigned char)s[1])) {
		return 0;
	}
	while (isalnum((unsigned char)s[n + 1]) || s[n + 1] == '_') {
		n++;
	}
	return n;
}

// A copy of s, each $KEY the netlist's title field KEY ($Rev its rev);
// for a KEY it has not, a fault of st, the $KEY left as it is.
static char *with_titles(struct pcb *b, const struct stmt *st, const char *s)
{
	size_t room = 1;
	char *t = NULL;
	char *e = NULL;

	for (const char *a = s; *a;) {
		size_t n = key_len(a);
		const char *v = n ? title_of(b, a + 1, n) : NULL;

		if (n && !v) {
			int rev = n == strlen("Rev") &&
				  !strncmp(a + 1, "Rev", n);

			pcb_fault(b, NULL, st->line,
				  "text: $%.*s, but the netlist has no %s%.*s",
				  (int)n, a + 1, rev ? "rev" : "title ",
				  rev ? 0 : (int)n, a + 1);
		}
		room += v ? strlen(v) : n ? n + 1 : 1;
		a += n ? n + 1 : 1;
	}
	t = pcb_alloc(room);
	e = t;
	for (const char *a = s; *a;) {
		size_t n = key_len(a);
		const char *v = n ? title_of(b, a + 1, n) : NULL;

		if (v) {
			strcpy(e, v);
			e += strlen(v);
		} else {
			memcpy(e, a, n ? n + 1 : 1);
			e += n ? n + 1 : 1;
		}
		a += n ? n + 1 : 1;
	}
	*e = 0;
	return t;
}

static void st_text(struct pcb *b, const struct stmt *st)
{
	struct pcb_label t = { NULL, NULL, 0, 0, b->silktext, 0, 0, st->line };
	double v[2];
	int i = 4;

	if (st->n < 4 || !numbers(st->w + 1, 2, v) || !*st->w[3]) {
		bad(b, st, "text X Y TEXT [size H] [rot R] [bottom]");
		return;
	}
	t.x = v[0];
	t.y = v[1];
	for (;;) {
		if (option(b, st, &i, "bottom", 0, v)) {
			t.bottom = 1;
		} else if (!option(b, st, &i, "size", 1, &t.size) &&
			   !rot_option(b, st, &i, QUARTER, &t.rot)) {
			break;
		}
	}
	rest(b, st, i);
	t.text = with_titles(b, st, st->w[3]);
	t.said = pcb_strdup(st->w[3]);
	b->label = pcb_grow(b->label, b->nlabel, sizeof *b->label);
	b->label[b->nlabel++] = t;
}

static void st_silk(struct pcb *b, const struct stmt *st)
{
	struct pcb_silkline s = { b->silkwidth, NULL, 0, 0, st->line };
	int i = 1;
	long m = points(st, &i, &s.xy);
	double v = 0;

	if (m < 2) {
		bad(b, st, "silk X Y X Y... [width W] [bottom]");
		free(s.xy);
		return;
	}
	s.n = (size_t)m;
	for (;;) {
		if (option(b, st, &i, "bottom", 0, &v)) {
			s.bottom = 1;
		} else if (!option(b, st, &i, "width", 1, &s.w)) {
			break;
		}
	}
	rest(b, st, i);
	b->silk = pcb_grow(b->silk, b->nsilk, sizeof *b->silk);
	b->silk[b->nsilk++] = s;
}

const char *const pcb_fab_key[FAB_KEYS] = {
	"Layers", "Stackup",	 "Material",   "Thickness", "Copper",
	"Finish", "Solder mask", "Silkscreen", "Impedance", "Vias",
	"Holes",  "Outline",	 "Assembly"
};

// Whether the words of st from 1 on begin with the words of key; their
// number into *n.
static int fab_key_words(const struct stmt *st, const char *key, int *n)
{
	int i = 1;

	for (;;) {
		size_t len = strcspn(key, " ");

		if (i >= st->n || strlen(st->w[i]) != len ||
		    strncmp(st->w[i], key, len) != 0) {
			return 0;
		}
		i++;
		key += len;
		if (!*key) {
			*n = i - 1;
			return 1;
		}
		key++;
	}
}

// fab KEY TEXT: the text joins that of the fab statements of the key
// before it, after a space.
static void st_fab(struct pcb *b, const struct stmt *st)
{
	size_t k = 0;
	int n = 0;
	size_t len = 0;
	char *t = NULL;

	while (k < FAB_KEYS && !fab_key_words(st, pcb_fab_key[k], &n)) {
		k++;
	}
	if (k == FAB_KEYS || n + 1 >= st->n) {
		bad(b, st, "fab KEY TEXT, a KEY of pcb(5)");
		return;
	}
	len = b->fab[k] ? strlen(b->fab[k]) : 0;
	b->fabst = pcb_grow(b->fabst, b->nfabst, sizeof *b->fabst);
	b->fabst[b->nfabst].key = (int)k;
	b->fabst[b->nfabst].line = st->line;
	b->fabst[b->nfabst++].at = len + (len > 0);
	for (int i = n + 1; i < st->n; i++) {
		size_t m = strlen(st->w[i]);

		t = xrealloc(b->fab[k], len + m + 2);
		if (len) {
			t[len++] = ' ';
		}
		memcpy(t + len, st->w[i], m + 1);
		len += m;
		b->fab[k] = t;
	}
}

// The statements, by their first words, and the passes they are read
// in: the board and its rules before the nets take them, the parts
// before what names them.  The netlist is read in the first pass, and
// a class statement after it, of a class it may have.
struct kind {
	const char *name;
	int pass;
	void (*read)(struct pcb *b, const struct stmt *st);
};

static const struct kind kinds[] = {
	{ "netlist", 0, NULL },	    { "board", 0, st_board },
	{ "cutout", 0, st_cutout }, { "layers", 0, st_layers },
	{ "rule", 0, st_rule },	    { "class", 1, st_class },
	{ "part", 1, st_part },	    { "ref", 2, st_ref },
	{ "track", 2, st_track },   { "via", 2, st_via },
	{ "pour", 2, st_pour },	    { "overlap", 2, st_overlap },
	{ "text", 2, st_text },	    { "silk", 2, st_silk },
	{ "plane", 2, st_plane },   { "width", 1, st_width },
	{ "decap", 2, st_decap },   { "keepout", 2, st_keepout },
	{ "fab", 0, st_fab },
};

// The widths and clearance of each net: of its class, else the rules;
// and each track's width, where its statement says none.
static void net_rules(struct pcb *b)
{
	for (size_t k = 0; k < b->nnet; k++) {
		struct pcb_net *t = &b->net[k];
		const struct pcb_class *c = NULL;

		for (size_t i = 0; t->klass && i < b->nclass; i++) {
			if (!strcmp(b->klass[i].name, t->klass)) {
				c = &b->klass[i];
			}
		}
		t->width = c && c->width > 0 ? c->width : b->track;
		t->neckmin = b->trackmin;
		t->minwidth = c && c->width > 0 ? c->width : b->trackmin;
		t->clearance = fmax(b->clearance, c ? c->clearance : 0);
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		struct pcb_track *t = &b->track_[i];

		if (!(t->w > 0)) {
			t->w = b->net[t->net].width;
		}
	}
}

// Reads the source's lines into statements, a line ending in a
// backslash going on on the next; returns them, their number into *n.
static struct stmt *read_lines(struct pcb *b, FILE *f, size_t *n)
{
	struct stmt *st = pcb_alloc(sizeof *st);
	char *buf = NULL;
	char *all = NULL;
	size_t cap = 0;
	size_t len = 0;
	int at = 0;
	int first = 0;

	*n = 0;
	while (get_line(&buf, &cap, f) >= 0) {
		size_t m = strlen(buf);
		size_t room = 0;
		char **w = NULL;
		int k = 0;

		at++;
		while (m && (buf[m - 1] == '\n' || buf[m - 1] == '\r')) {
			buf[--m] = 0;
		}
		first = len ? first : at;
		all = xrealloc(all, len + m + 2);
		memcpy(all + len, buf, m + 1);
		len += m;
		if (m && buf[m - 1] == '\\') {
			all[len - 1] = ' ';
			continue;
		}
		room = (len / 2) + 2;
		w = (char **)pcb_alloc(room * sizeof *w);
		k = split(all, w, (int)room, 1);
		len = 0;
		if (k < 0) {
			pcb_fault(b, NULL, first, "a quote not closed");
		}
		if (k <= 0) {
			free((void *)w);
			continue;
		}
		st = pcb_grow(st, *n, sizeof *st);
		st[*n].w = w;
		st[*n].text = all;
		st[*n].n = k;
		st[(*n)++].line = first;
		all = NULL;
	}
	free(all);
	free(buf);
	return st;
}

// The defaults of the rules (pcb(5)).
static void defaults(struct pcb *b)
{
	b->nlayer = 2;
	b->clearance = 0.2;
	b->padgap = -1; // The clearance (layer_rules).
	b->track = 0.25;
	b->trackmin = 0.15;
	b->via_dia = 0.6;
	b->via_drill = 0.3;
	b->edge = 0.5;
	b->viagap = 0.3;
	b->maskweb = 0.1;
	b->maskmargin = 0.05;
	b->masktrack = 0.09;
	b->drillgap = 0.45;
	b->viadrillgap = 0.2;
	b->holegap = 0.28;
	b->viaholegap = 0.2;
	b->ring = -1; // By the layers (layer_rules).
	b->viaring = 0.1;
	b->unplatedring = 0.45;
	b->ringnote = -1;
	b->holenote = 0.35;
	b->viaringnote = 0.075;
	b->holetol = 0.08;
	b->holepos = 0.075;
	b->aspect = 10;
	b->drillmin = 0.3;
	b->unplated = 0.5;
	b->zonegap = 0.5;
	b->pourgap = 0;
	b->fillwidth = 0.25;
	b->thermalgap = 0.5;
	b->spokewidth = 0.5;
	b->spokes = 2;
	b->refsize = 1.0;
	b->silkwidth = 0.15;
	b->silktext = 1.0;
	b->silkgap = 0.15;
	b->neck = 1.0;
	b->decap = 2.5;
	b->probe = 1.5;
	b->fidedge = 5;
	b->fiducials = 3;
	b->conngap = 1;
	b->hotpitch = 1.2;
	b->gndprobe = 50;
	b->tentdrill = 0.5;
}

// The defaults of the rules that go by the number of copper layers or
// by other rules, where the source sets none.
static void layer_rules(struct pcb *b)
{
	if (b->padgap < 0) {
		b->padgap = b->clearance;
	}
	if (b->ring < 0) {
		b->ring = b->nlayer > 2 ? 0.15 : 0.18;
	}
	if (b->ringnote < 0) {
		b->ringnote = b->nlayer > 2 ? 0.2 : 0.25;
	}
}

// Reads statement st of pass; *pins gets the pins of the netlist's
// nets.
static void statement(struct pcb *b, const struct stmt *st, int pass,
		      struct pins **pins)
{
	size_t k = 0;

	while (k < sizeof kinds / sizeof kinds[0] &&
	       strcmp(kinds[k].name, st->w[0]) != 0) {
		k++;
	}
	if (k == sizeof kinds / sizeof kinds[0]) {
		if (pass == 0) {
			pcb_fault(b, NULL, st->line, "no statement %s (pcb(5))",
				  st->w[0]);
		}
	} else if (kinds[k].pass != pass) {
		return;
	} else if (kinds[k].read) {
		kinds[k].read(b, st);
	} else if (st->n != 2) {
		bad(b, st, "netlist FILE");
	} else if (b->netline) {
		pcb_fault(b, NULL, st->line, "netlist: said at line %d",
			  b->netline);
	} else {
		char *path = beside(b, st->w[1]);

		b->netline = st->line;
		read_netlist(b, path, st->line, pins);
		free(path);
	}
}

// Faults each file of a footprint directory not NAME.fp (pcbfp(5)).
static void check_layout(struct pcb *b)
{
	for (size_t i = 0; i < b->nlib; i++) {
		DIR *d = opendir(b->lib[i]);
		const struct dirent *e = NULL;

		while (d && (e = readdir(d)) != NULL) {
			size_t n = strlen(e->d_name);

			if (e->d_name[0] != '.' &&
			    (n < 4 || strcmp(e->d_name + n - 3, ".fp") != 0)) {
				pcb_fault(b, b->lib[i], 0,
					  "%s: a footprint is NAME.fp "
					  "(pcbfp(5))",
					  e->d_name);
			}
		}
		if (d) {
			(void)closedir(d);
		}
	}
}

void pcb_read(struct pcb *b, const char *file)
{
	FILE *f = fopen(file, "r");
	struct stmt *st = NULL;
	struct pins *pins = NULL;
	size_t n = 0;

	if (!f) {
		pcb_die("%s: cannot read", file);
	}
	b->file = file;
	defaults(b);
	// The source's own footprints first.
	b->lib = (char **)pcb_grow((void *)b->lib, b->nlib, sizeof *b->lib);
	memmove((void *)(b->lib + 1), (void *)b->lib, b->nlib * sizeof *b->lib);
	b->lib[0] = beside(b, "footprints");
	b->nlib++;
	check_layout(b);
	st = read_lines(b, f, &n);
	(void)fclose(f);
	for (int pass = 0; pass < 3; pass++) {
		for (size_t i = 0; i < n; i++) {
			statement(b, &st[i], pass, &pins);
		}
		if (pass == 0 && !b->netline) {
			pcb_fault(b, NULL, 0, "no netlist statement");
		}
		if (pass == 0 && !(b->board[2] > b->board[0])) {
			pcb_fault(b, NULL, 0, "no board statement");
		}
		if (pass == 0) {
			layer_rules(b);
		}
		for (size_t q = 0; pass == 1 && b->unplaced && q < b->npart;
		     q++) {
			struct pcb_part *p = &b->part[q];

			if (!p->line && p->fpname) {
				p->fp = footprint(b, p->fpname, b->netline);
			}
		}
		if (pass == 1) {
			give_pads(b, pins);
			net_at_pads(b);
		}
	}
	net_rules(b);
	for (size_t q = 0; q < b->npart; q++) {
		if (!b->part[q].line && !b->unplaced) {
			pcb_unplaced(b, "%s (%s): no part statement places it",
				     b->part[q].name, pcb_ref(&b->part[q]));
		}
	}
	for (size_t i = 0; i < n; i++) {
		free((void *)st[i].w);
		free(st[i].text);
	}
	free(st);
}

void pcb_untested(const struct pcb_part *q, char *buf, size_t n)
{
	int fp = q->fp && q->fp->untested;
	int net = q->untested && *q->untested;

	(void)snprintf(buf, n, "%s%s%s%s", net ? q->untested : "",
		       net && fp ? "," : "", fp ? "footprint:" : "",
		       fp ? q->fp->name : "");
}

static void free_part(struct pcb_part *q)
{
	free(q->name);
	free(q->ref);
	free(q->type);
	free(q->value);
	free(q->fpname);
	free(q->table);
	free(q->untested);
	free(q->swap);
	free(q->pins);
	for (size_t k = 0; k < 2 * q->nfield; k++) {
		free(q->field[k]);
	}
	free((void *)q->field);
	mpn_free(q->mpn, q->nmpn);
}

static void free_fp(struct fp *f)
{
	for (size_t k = 0; k < f->npad; k++) {
		free(f->pad[k].name);
	}
	for (size_t k = 0; k < f->nsilk; k++) {
		free(f->silk[k].xy);
	}
	for (size_t k = 0; k < f->nfill; k++) {
		free(f->fill[k].xy);
		free(f->fill[k].at);
	}
	for (size_t k = 0; k < f->nkeep; k++) {
		free(f->keep[k].xy);
	}
	free(f->name);
	free(f->path);
	free(f->pad);
	free(f->npth);
	free(f->court_piece);
	free(f->silk);
	free(f->fill);
	free(f->keep);
	free(f);
}

void pcb_free(struct pcb *b)
{
	for (size_t q = 0; q < b->npart; q++) {
		free_part(&b->part[q]);
	}
	for (size_t q = 0; q < b->noff; q++) {
		free_part(&b->off[q]);
	}
	for (size_t k = 0; k < b->nnet; k++) {
		free(b->net[k].name);
		free(b->net[k].klass);
		free(b->net[k].end);
	}
	for (size_t k = 0; k < b->nclass; k++) {
		free(b->klass[k].name);
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		free(b->track_[i].xy);
	}
	for (size_t i = 0; i < b->npour; i++) {
		free(b->pour[i].xy);
	}
	for (size_t i = 0; i < b->nsilk; i++) {
		free(b->silk[i].xy);
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		free(b->label[i].text);
		free(b->label[i].said);
	}
	for (size_t i = 0; i < b->nfp; i++) {
		free_fp(b->fps[i]);
	}
	for (size_t i = 0; i < b->nlib; i++) {
		free(b->lib[i]);
	}
	free(b->part);
	free(b->off);
	free((void *)b->cut);
	free(b->cutr);
	free(b->net);
	free(b->klass);
	free(b->track_);
	free(b->via);
	free(b->pour);
	free(b->overlap);
	for (size_t i = 0; i < b->nkeep; i++) {
		free(b->keep[i].xy);
	}
	free(b->keep);
	free(b->silk);
	free(b->label);
	free(b->rev);
	for (size_t i = 0; i < 2 * b->ntitle; i++) {
		free(b->title[i]);
	}
	free((void *)b->title);
	for (size_t i = 0; i < 2 * b->nlayout; i++) {
		free(b->layout[i]);
	}
	free((void *)b->layout);
	for (size_t k = 0; k < FAB_KEYS; k++) {
		free(b->fab[k]);
	}
	free(b->fabst);
	free(b->decaps);
	free((void *)b->fps);
	free((void *)b->lib);
	free(b->netat);
	free(b->netbase);
	memset(b, 0, sizeof *b);
}

// ---- Where the parts' things stand

// The point p turned by rot degrees, a multiple of 45.
static struct pcb_pt turn(int rot, struct pcb_pt p)
{
	int r = ((rot % TURN) + TURN) % TURN;

	if (r % QUARTER) {
		p = (struct pcb_pt){ ROOT_HALF * (p.x - p.y),
				     ROOT_HALF * (p.x + p.y) };
		r -= EIGHTH;
	}
	switch (r) {
	case QUARTER:
		return (struct pcb_pt){ -p.y, p.x };
	case 2 * QUARTER:
		return (struct pcb_pt){ -p.x, -p.y };
	case 3 * QUARTER:
		return (struct pcb_pt){ p.y, -p.x };
	default:
		return p;
	}
}

// Whether q is turned by an odd multiple of 45 degrees: the boxes of its
// footprint stand diag.
static int pcb_diag(const struct pcb_part *q)
{
	return ((q->rot % TURN) + TURN) % TURN % QUARTER != 0;
}

// The corner (x, y) of a box of middle (mx, my), turned 45 degrees
// about it if diag, into k.
static void box_corner(double x, double y, double mx, double my, int diag,
		       double k[2])
{
	double dx = x - mx;
	double dy = y - my;

	k[0] = diag ? mx + (ROOT_HALF * (dx - dy)) : x;
	k[1] = diag ? my + (ROOT_HALF * (dx + dy)) : y;
}

void pcb_box_corners(const double c[4], int diag, double k[8])
{
	double mx = (c[0] + c[2]) / 2;
	double my = (c[1] + c[3]) / 2;

	box_corner(c[0], c[1], mx, my, diag, &k[0]);
	box_corner(c[2], c[1], mx, my, diag, &k[2]);
	box_corner(c[2], c[3], mx, my, diag, &k[4]);
	box_corner(c[0], c[3], mx, my, diag, &k[6]);
}

void pcb_box_bounds(const double c[4], int diag, double out[4])
{
	double k[8];

	pcb_box_corners(c, diag, k);
	out[0] = fmin(fmin(k[0], k[2]), fmin(k[4], k[6]));
	out[1] = fmin(fmin(k[1], k[3]), fmin(k[5], k[7]));
	out[2] = fmax(fmax(k[0], k[2]), fmax(k[4], k[6]));
	out[3] = fmax(fmax(k[1], k[3]), fmax(k[5], k[7]));
}

struct pcb_pt pcb_unturn(const double c[4], double x, double y)
{
	double mx = (c[0] + c[2]) / 2;
	double my = (c[1] + c[3]) / 2;
	double dx = x - mx;
	double dy = y - my;

	return (struct pcb_pt){ mx + (ROOT_HALF * (dx + dy)),
				my + (ROOT_HALF * (dy - dx)) };
}

struct pcb_pt pcb_returned(const double c[4], double x, double y)
{
	double mx = (c[0] + c[2]) / 2;
	double my = (c[1] + c[3]) / 2;
	double dx = x - mx;
	double dy = y - my;

	return (struct pcb_pt){ mx + (ROOT_HALF * (dx - dy)),
				my + (ROOT_HALF * (dx + dy)) };
}

struct pcb_pt pcb_part_pt(const struct pcb_part *q, double x, double y)
{
	// On the bottom mirrored about the footprint's x axis (y for -y),
	// as the part is seen from the top through the board, then turned.
	struct pcb_pt p =
		turn(q->rot, (struct pcb_pt){ x, q->bottom ? -y : y });

	return (struct pcb_pt){ q->x + p.x, q->y + p.y };
}

void pcb_spot(const struct pcb *b, const struct pcb_part *q, size_t k,
	      struct pcb_spot *s)
{
	const struct fp_pad *p = &q->fp->pad[k];
	struct pcb_pt d = pcb_part_pt(q, p->x, p->y);
	int quarter = ((((q->rot % TURN) + TURN) % TURN) / QUARTER) % 2;

	s->x = d.x;
	s->y = d.y;
	s->w = quarter ? p->h : p->w;
	s->h = quarter ? p->w : p->h;
	s->drill = p->drill;
	s->shape = p->shape;
	s->diag = pcb_diag(q);
	s->layer = (q->bottom != 0) != p->far ? (int)b->nlayer - 1 : 0;
	if (p->hole) {
		s->layer = -1;
	}
}

void pcb_spot_box(const struct pcb_spot *s, double t[4])
{
	t[0] = s->x - (s->w / 2);
	t[1] = s->y - (s->h / 2);
	t[2] = s->x + (s->w / 2);
	t[3] = s->y + (s->h / 2);
	if (s->diag) {
		pcb_box_bounds((const double[4]){ t[0], t[1], t[2], t[3] }, 1,
			       t);
	}
}

double pcb_spot_corner(const struct pcb_spot *s)
{
	return s->shape == PAD_RRECT ?
		       fmin(RRECT_CORNER * fmin(s->w, s->h), RRECT_MOST) :
		       0;
}

int pcb_spot_oval(const struct pcb_spot *s, double xy[4], double *r)
{
	double u = fabs(s->w - s->h) / 2;

	if (s->shape != PAD_CIRCLE && s->shape != PAD_OVAL) {
		return 0;
	}
	if (s->shape == PAD_CIRCLE) {
		u = 0;
	}
	*r = (s->shape == PAD_CIRCLE ? s->w : fmin(s->w, s->h)) / 2;
	if (s->diag) {
		// Its length along (1, 1), or (-1, 1).
		double ux = (s->w > s->h ? u : -u) * ROOT_HALF;
		double uy = u * ROOT_HALF;

		xy[0] = s->x - ux;
		xy[1] = s->y - uy;
		xy[2] = s->x + ux;
		xy[3] = s->y + uy;
		return 1;
	}
	xy[0] = s->x - (s->w > s->h ? u : 0);
	xy[1] = s->y - (s->w > s->h ? 0 : u);
	xy[2] = s->x + (s->w > s->h ? u : 0);
	xy[3] = s->y + (s->w > s->h ? 0 : u);
	return 1;
}

int pcb_keepout(const struct pcb *b, const struct pcb_part *q, size_t k,
		struct pcb_disk *d)
{
	struct pcb_spot s;

	if (!q->fp->pad[k].hole || !(q->fp->pad[k].keep > 0)) {
		return 0;
	}
	pcb_spot(b, q, k, &s);
	d->x = s.x;
	d->y = s.y;
	d->r = q->fp->pad[k].keep / 2;
	return 1;
}

void pcb_npth_at(const struct pcb_part *q, size_t k, struct pcb_disk *d)
{
	const struct fp_npth *h = &q->fp->npth[k];
	struct pcb_pt p = pcb_part_pt(q, h->x, h->y);

	d->x = p.x;
	d->y = p.y;
	d->r = h->drill / 2;
}

int pcb_npth_keepout(const struct pcb_part *q, size_t k, struct pcb_disk *d)
{
	if (!(q->fp->npth[k].keep > 0)) {
		return 0;
	}
	pcb_npth_at(q, k, d);
	d->r = q->fp->npth[k].keep / 2;
	return 1;
}

int pcb_soldered(const struct pcb_part *q, size_t k)
{
	return q->fp->pad[k].hole || !q->fp->pad[k].nopaste;
}

// Whether word w (lower case) is of filling, plugging or capping:
// fill, plug or cap, then nothing or an ending (filled, capping).
static int closing(const char *w)
{
	static const char *const stem[] = { "fill", "plug", "cap" };
	static const char *const end[] = { "",	  "s",	  "ed",	 "ing",
					   "ped", "ping", "ged", "ging" };

	for (size_t i = 0; i < sizeof stem / sizeof stem[0]; i++) {
		size_t n = strlen(stem[i]);

		for (size_t k = 0;
		     !strncmp(w, stem[i], n) && k < sizeof end / sizeof end[0];
		     k++) {
			if (!strcmp(w + n, end[k])) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether word w (lower case) is of tenting: tent, then nothing or an
// ending (tented).
static int tenting(const char *w)
{
	return !strcmp(w, "tent") || !strcmp(w, "tents") ||
	       !strcmp(w, "tented") || !strcmp(w, "tenting");
}

// What the board's fab Vias says the vias are (pcb(5)), by the words
// that word tells: 2 that they are, a word of it with no not or no
// before it in its clause (up to a comma, semicolon or period); 1 that
// they are not, a word of it only after a not or no, or with un before
// it (unfilled); 0 nothing, no word of it.
static int vias_said(const struct pcb *b, int (*word)(const char *))
{
	const char *t = b->fab[FAB_VIAS];
	int neg = 0; // A not or no before, in the clause.
	int said = 0;

	while (t && *t) {
		char w[WORD_LEN];
		size_t n = 0;

		if (strchr(",;.", *t)) {
			neg = 0;
		}
		if (!isalpha((unsigned char)*t)) {
			t++;
			continue;
		}
		while (isalpha((unsigned char)*t)) {
			if (n + 1 < sizeof w) {
				w[n++] = (char)tolower((unsigned char)*t);
			}
			t++;
		}
		w[n] = 0;
		if (!strcmp(w, "not") || !strcmp(w, "no")) {
			neg = 1;
		} else if (word(w) && !neg) {
			return 2;
		} else if (word(w) || (!strncmp(w, "un", 2) && word(w + 2))) {
			said = 1;
		}
	}
	return said;
}

int pcb_vias_closed(const struct pcb *b)
{
	return vias_said(b, closing);
}

int pcb_vias_tented(const struct pcb *b)
{
	return vias_said(b, tenting);
}

int pcb_pad_via(const struct pcb_part *q, size_t k)
{
	const struct fp_pad *h = &q->fp->pad[k];

	// A hole with a keep-out takes a screw: never a via.
	for (size_t j = 0; h->hole && !h->keep && j < q->fp->npad; j++) {
		const struct fp_pad *s = &q->fp->pad[j];

		if (!s->hole && !strcmp(s->name, h->name) &&
		    fabs(h->x - s->x) <= s->w / 2 &&
		    fabs(h->y - s->y) <= s->h / 2) {
			return 1;
		}
	}
	return 0;
}

double pcb_pad_hole_rule(const struct pcb *b, const struct pcb_part *q,
			 size_t k)
{
	return pcb_pad_via(q, k) ? b->viaholegap : b->holegap;
}

// Whether net n has a plane (not a pour).
static int pcb_has_plane(const struct pcb *b, int n)
{
	for (size_t r = 0; r < b->npour; r++) {
		if (b->pour[r].net == n && b->pour[r].plane != PCB_POUR) {
			return 1;
		}
	}
	return 0;
}

int pcb_heat_pad(const struct pcb *b, size_t q, size_t k)
{
	const struct pcb_part *p = &b->part[q];
	int n = 0;
	int o = 0;

	if (!p->fp || p->fp->npad != 2 || p->fp->ntie || k > 1) {
		return 0;
	}
	for (size_t i = 0; i < 2; i++) {
		const struct fp_pad *d = &p->fp->pad[i];

		if (d->hole || d->w * d->h > PCB_SMALL_PAD + 1e-6) {
			return 0;
		}
	}
	n = pcb_net_of(b, q, k);
	o = pcb_net_of(b, q, 1 - k);
	return n >= 0 && o >= 0 && pcb_has_plane(b, n) && !pcb_has_plane(b, o);
}

int pcb_opening(const struct pcb *b, struct pcb_end at, int bottom,
		double box[4])
{
	struct pcb_spot s;
	double mask = b->part[at.part].fp->pad[at.pad].mask;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	if (b->part[at.part].fp->pad[at.pad].tent ||
	    (s.layer >= 0 && (s.layer != 0) != bottom)) {
		return 0;
	}
	box[0] = s.x - (s.w / 2) - mask;
	box[1] = s.y - (s.h / 2) - mask;
	box[2] = s.x + (s.w / 2) + mask;
	box[3] = s.y + (s.h / 2) + mask;
	if (s.diag) {
		pcb_box_bounds((const double[4]){ box[0], box[1], box[2],
						  box[3] },
			       1, box);
	}
	return 1;
}

// The box v of the footprint of q where it stands, x0 y0 x1 y1 into
// out: turned 45 degrees (pcb_box_corners) where the part is, *diag
// set.
static void place_box(const struct pcb_part *q, const double v[4],
		      double out[4], int *diag)
{
	struct pcb_pt a = pcb_part_pt(q, v[0], v[1]);
	struct pcb_pt e = pcb_part_pt(q, v[2], v[3]);

	*diag = pcb_diag(q);
	if (*diag) {
		int quarter = ((((q->rot % TURN) + TURN) % TURN) / QUARTER) % 2;
		double hw = fabs(v[2] - v[0]) / 2;
		double hh = fabs(v[3] - v[1]) / 2;
		struct pcb_pt m =
			pcb_part_pt(q, (v[0] + v[2]) / 2, (v[1] + v[3]) / 2);

		out[0] = m.x - (quarter ? hh : hw);
		out[1] = m.y - (quarter ? hw : hh);
		out[2] = m.x + (quarter ? hh : hw);
		out[3] = m.y + (quarter ? hw : hh);
		return;
	}
	out[0] = fmin(a.x, e.x);
	out[1] = fmin(a.y, e.y);
	out[2] = fmax(a.x, e.x);
	out[3] = fmax(a.y, e.y);
}

void pcb_court(const struct pcb_part *q, double c[4])
{
	int diag = 0;

	place_box(q, q->fp->court, c, &diag);
	if (diag) {
		pcb_box_bounds((const double[4]){ c[0], c[1], c[2], c[3] }, 1,
			       c);
	}
}

size_t pcb_ncourt(const struct pcb_part *q)
{
	if (q->fp->nocourt) {
		return 0;
	}
	return q->fp->ncourt ? q->fp->ncourt : 1;
}

struct fp_court pcb_court_piece(const struct pcb_part *q, size_t i)
{
	struct fp_court c = { 0, { 0, 0, 0, 0 }, 0 };

	if (!q->fp->ncourt) {
		place_box(q, q->fp->court, c.v, &c.diag);
		return c;
	}
	c = q->fp->court_piece[i];
	if (c.round) {
		struct pcb_pt a = pcb_part_pt(q, c.v[0], c.v[1]);

		c.v[0] = a.x;
		c.v[1] = a.y;
		return c;
	}
	place_box(q, q->fp->court_piece[i].v, c.v, &c.diag);
	return c;
}

// The distance from (x, y) to the box c, 0 inside it.
static double box_dist(const double c[4], double x, double y)
{
	return hypot(fmax(fmax(c[0] - x, x - c[2]), 0),
		     fmax(fmax(c[1] - y, y - c[3]), 0));
}

// The distance from (x, y) to piece c, 0 inside it.
static double piece_dist(const struct fp_court *c, double x, double y)
{
	struct pcb_pt p = c->diag ? pcb_unturn(c->v, x, y) :
				    (struct pcb_pt){ x, y };

	return c->round ? fmax(hypot(x - c->v[0], y - c->v[1]) - c->v[2], 0) :
			  box_dist(c->v, p.x, p.y);
}

// Whether the convex polygons k and l of 4 corners each, counterclockwise,
// overlap: no side of either has the other wholly on or past it.
static int quads_overlap(const double k[8], const double l[8])
{
	for (int s = 0; s < 2; s++) {
		const double *p = s ? l : k;
		const double *o = s ? k : l;

		for (int i = 0; i < 4; i++) {
			const double *u = &p[2 * i];
			const double *v = &p[2 * ((i + 1) % 4)];
			int out = 1;

			for (int j = 0; j < 4 && out; j++) {
				out = ((v[0] - u[0]) *
				       (o[(2 * j) + 1] - u[1])) -
					      ((v[1] - u[1]) *
					       (o[2 * j] - u[0])) <=
				      0;
			}
			if (out) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether pieces a and c overlap by more than eps.
static int pieces_meet(const struct fp_court *a, const struct fp_court *c,
		       double eps)
{
	if (a->round && c->round) {
		return hypot(a->v[0] - c->v[0], a->v[1] - c->v[1]) <
		       a->v[2] + c->v[2] - eps;
	}
	if (a->round || c->round) {
		const struct fp_court *o = a->round ? a : c;
		const struct fp_court *x = a->round ? c : a;

		return piece_dist(x, o->v[0], o->v[1]) < o->v[2] - eps;
	}
	if (a->diag || c->diag) {
		// Each less eps / 2 round, overlapping.
		double h = eps / 2;
		double k[8];
		double l[8];

		pcb_box_corners((const double[4]){ a->v[0] + h, a->v[1] + h,
						   a->v[2] - h, a->v[3] - h },
				a->diag, k);
		pcb_box_corners((const double[4]){ c->v[0] + h, c->v[1] + h,
						   c->v[2] - h, c->v[3] - h },
				c->diag, l);
		return a->v[2] - a->v[0] > eps && a->v[3] - a->v[1] > eps &&
		       c->v[2] - c->v[0] > eps && c->v[3] - c->v[1] > eps &&
		       quads_overlap(k, l);
	}
	return a->v[0] < c->v[2] - eps && c->v[0] < a->v[2] - eps &&
	       a->v[1] < c->v[3] - eps && c->v[1] < a->v[3] - eps;
}

int pcb_courts_meet(const struct pcb_part *q, const struct pcb_part *o,
		    double eps)
{
	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		for (size_t k = 0; k < pcb_ncourt(o); k++) {
			struct fp_court e = pcb_court_piece(o, k);

			if (pieces_meet(&a, &e, eps)) {
				return 1;
			}
		}
	}
	return 0;
}

int pcb_far_meets(const struct pcb *b, const struct pcb_part *q, size_t k,
		  const struct pcb_part *o, double eps)
{
	struct pcb_spot s;
	struct fp_court a = { 0, { 0, 0, 0, 0 }, 0 };

	if (!q->fp->pad[k].far || (q->bottom != 0) == (o->bottom != 0) ||
	    o->fp->nocourt) {
		return 0;
	}
	pcb_spot(b, q, k, &s);
	a.v[0] = s.x - (s.w / 2);
	a.v[1] = s.y - (s.h / 2);
	a.v[2] = s.x + (s.w / 2);
	a.v[3] = s.y + (s.h / 2);
	a.diag = s.diag;
	for (size_t i = 0; i < pcb_ncourt(o); i++) {
		struct fp_court e = pcb_court_piece(o, i);

		if (pieces_meet(&a, &e, eps)) {
			return 1;
		}
	}
	return 0;
}

double pcb_court_dist(const struct pcb_part *q, double x, double y)
{
	double d = HUGE_VAL;

	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		d = fmin(d, piece_dist(&a, x, y));
	}
	return d;
}

// The distance from (x, y) to the segment a-b; its point nearest goes
// to at.
static double seg_near(double x, double y, const double *a, const double *b,
		       double at[2])
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	double t = l > 0 ? ((x - a[0]) * dx + (y - a[1]) * dy) / l : 0;

	t = fmin(fmax(t, 0), 1);
	at[0] = a[0] + t * dx;
	at[1] = a[1] + t * dy;
	return hypot(x - at[0], y - at[1]);
}

// The distance from p to a shape v of n corners, a segment (2) or a
// filled box (4 in turn, counterclockwise), 0 inside; its point
// nearest into at.
static double shape_near(const double *v, int n, struct pcb_pt p, double at[2])
{
	if (n == 4 && (v[1] != v[3] || v[2] != v[4])) {
		// Turned: its nearest side, or p inside it.
		double best = HUGE_VAL;
		int in = 1;

		for (int i = 0; i < 4; i++) {
			const double *u = &v[2 * i];
			const double *w = &v[2 * ((i + 1) % 4)];
			double q[2];
			double d = seg_near(p.x, p.y, u, w, q);

			in = in &&
			     ((w[0] - u[0]) * (p.y - u[1])) -
					     ((w[1] - u[1]) * (p.x - u[0])) >=
				     0;
			if (d < best) {
				best = d;
				at[0] = q[0];
				at[1] = q[1];
			}
		}
		if (in) {
			at[0] = p.x;
			at[1] = p.y;
			return 0;
		}
		return best;
	}
	if (n == 4) {
		const double *far = v + 4; // The corner across from v.

		at[0] = fmin(fmax(p.x, fmin(v[0], far[0])), fmax(v[0], far[0]));
		at[1] = fmin(fmax(p.y, fmin(v[1], far[1])), fmax(v[1], far[1]));
		return hypot(p.x - at[0], p.y - at[1]);
	}
	return seg_near(p.x, p.y, v, v + 2, at);
}

// The distance between shapes s (n corners) and t (m corners), 0 where
// they meet: the least from a corner of one to the other, as both are
// convex; the point of s nearest t goes to at.
static double shapes_dist(const double *s, int n, const double *t, int m,
			  double at[2])
{
	double best = HUGE_VAL;
	double p[2];

	at[0] = s[0];
	at[1] = s[1];
	for (int i = 0; i < n; i++) {
		struct pcb_pt c = { s[2 * i], s[(2 * i) + 1] };
		double d = shape_near(t, m, c, p);

		if (d < best) {
			best = d;
			at[0] = c.x;
			at[1] = c.y;
		}
	}
	for (int j = 0; j < m; j++) {
		struct pcb_pt c = { t[2 * j], t[(2 * j) + 1] };
		double d = shape_near(s, n, c, p);

		if (d < best) {
			best = d;
			at[0] = p[0];
			at[1] = p[1];
		}
	}
	for (int i = 0; i < (n == 4 ? 4 : 1); i++) {
		for (int j = 0; j < (m == 4 ? 4 : 1); j++) {
			double e[8];

			memcpy(e, s + (2 * i), 2 * sizeof *e);
			memcpy(e + 2, s + (2 * ((i + 1) % n)), 2 * sizeof *e);
			memcpy(e + 4, t + (2 * j), 2 * sizeof *e);
			memcpy(e + 6, t + (2 * ((j + 1) % m)), 2 * sizeof *e);
			if (edges_meet(e, 0, 1, 2, 3)) {
				return 0;
			}
		}
	}
	return best;
}

// Whether an edge dx, dy is a point or longer than 1e-3.
static int edge_long(double dx, double dy)
{
	return (dx == 0 && dy == 0) || fabs(dx) > 1e-3 || fabs(dy) > 1e-3;
}

// Of pcb_edge_dist, with only whether below lim exact: a cutout whose
// distance is lim or more may go uncounted.
static double edge_dist(const struct pcb *b, int box, const double s[4],
			double r, double at[2], double lim)
{
	// A segment's corners are its two ends, the rest of v unused.
	double v[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
	double p[2];
	double here[2];
	double best = HUGE_VAL;
	int n = box ? 4 : 2;

	at = at ? at : here;
	if (box == 2) {
		pcb_box_corners(s, 1, v);
	} else if (box) {
		const double c[8] = { s[0], s[1], s[2], s[1],
				      s[2], s[3], s[0], s[3] };

		memcpy(v, c, sizeof c);
	} else {
		memcpy(v, s, 4 * sizeof *v);
	}
	// The outline, a rectangle round the copper: from its side nearest a
	// corner or end.
	for (int i = 0; i < n; i++) {
		double x = v[2 * i];
		double y = v[(2 * i) + 1];
		double d = fmin(fmin(x - b->board[0], b->board[2] - x),
				fmin(y - b->board[1], b->board[3] - y)) -
			   r;

		if (d < best) {
			best = d;
			at[0] = x;
			at[1] = y;
		}
	}
	// A cutout: the box of its corners' centers, grown by their radius.
	for (size_t k = 0; k < b->ncut; k++) {
		const double *c = b->cut[k];
		double cr = b->cutr[k];
		const double in[8] = { c[0] + cr, c[1] + cr, c[2] - cr,
				       c[1] + cr, c[2] - cr, c[3] - cr,
				       c[0] + cr, c[3] - cr };
		const double *far = v + (n == 4 ? 4 : 2);
		double d = 0;

		// Apart along x or y by well over best or lim: not nearer.
		// edges_meet meets edges only within 1e-6 of each other
		// where each is a point or longer than 1e-3.
		if (box != 2 && in[2] - in[0] > 1e-3 && in[5] - in[1] > 1e-3 &&
		    edge_long(far[0] - v[0], n == 4 ? 0 : far[1] - v[1]) &&
		    edge_long(n == 4 ? 0 : far[0] - v[0], far[1] - v[1])) {
			double gx = fmax(in[0] - fmax(v[0], far[0]),
					 fmin(v[0], far[0]) - in[2]);
			double gy = fmax(in[1] - fmax(v[1], far[1]),
					 fmin(v[1], far[1]) - in[5]);

			if (fmax(gx, gy) - r - cr > fmin(best, lim) + 1e-5) {
				continue;
			}
		}
		d = shapes_dist(v, n, in, 4, p) - r - cr;
		if (d < best) {
			best = d;
			at[0] = p[0];
			at[1] = p[1];
		}
	}
	return best;
}

double pcb_edge_dist(const struct pcb *b, int box, const double s[4], double r,
		     double at[2])
{
	return edge_dist(b, box, s, r, at, HUGE_VAL);
}

int pcb_edge_near(const struct pcb *b, int box, const double s[4], double r,
		  double lim)
{
	return edge_dist(b, box, s, r, NULL, lim) < lim;
}
