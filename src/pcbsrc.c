// SPDX-License-Identifier: GPL-3.0-only
// pcbsrc.c -- Read a board source, its netlist, footprints and layout
// Copyright (c) 2026 Jakob Kastelic

// See pcb(5) for the source and the layout, pcbfp(5) for the footprints
// and netlist(5) for the netlist.  Each fault names its file and line
// and the reading goes on, so one run lists them all.

#include "pcbsrc.h"
#include "stroke.h"
#include "util.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	LINE = 1U << 16U, // Room for a line.
	WORDS = 4096, // The most words of a line.
	NAME_LEN = 1024, // Room for a pin, PART.PIN.
	PIN_NAME_LEN = 64, // Room for the number of a pin of a name.
	TURN = 360, // A whole turn, and a quarter, in degrees.
	QUARTER = 90,
	KEY_SPARE = 32, // Room in a key beyond its names.
	RECT_WORDS = 6, // The words of board rect and cutout rect,
	ROUND_WORDS = 8, // and of cutout rect with round R.
	PART_WORDS = 7, // The words of a part record of the layout, past them
	// the words of what placed it;
	PAD_WORDS = 6, // of a pad record kept, of the REF left out;
	LINK_WORDS = 5, // of a link record, and of a tee's (at X Y more);
	TEE_WORDS = 8,
	TRACK_WORDS = 8, // the least of a track record;
	VIA_WORDS = 6, // of a via record.
	VIA_AT_WORDS = 7, // of via PIN at DX DY of PART.
	PLACE_OF_WORDS = 5, // The words of place PART WAY of PART,
	PASS_WORDS = 5, // and of pass NET WAY of THING, a cutout's N more;
	FIX_AT_WORDS = 5, // of fix PART at X Y, before rot and bottom.
	OVER_WORDS = 5, // The words of layer NAME plane NET over, things more.
	ON_WORDS =
		4, // The words of on LAYER PIN PIN; of on LAYER NET, one less.
	AREA_WORDS = 6, // The least words of area NET on LAYER over THING.
	POLY_LEAST = 3, // The least points of an area's polygon.
	DECIMAL = 10, // The base of a count.
	WHY_LEN = 2048, // Room for a fault of a copy.
	PAD_REC_WORDS = 7, // The words of a pad record of a footprint,
	HOLE_REC_WORDS = 6, // of a hole record,
	NPTH_REC_WORDS = 4, // of an unplated hole's (drill X Y DRILL),
	SILK_REC_WORDS = 6, // the least of a silk record,
	COURT_REC_WORDS = 5, // of a court record,
	ASM_REC_WORDS = 6, // and of an assembly record,
	ASM_ROT = 4, // its word rot.
	BY_SPARE = 16, // Room in the words of what placed a part beyond them.
	BOX_PTS = 4, // The corners of a box.
	// The word of a part record of the layout where its place starts
	// (X Y ROT), and its side.
	LAYOUT_X = 3,
	LAYOUT_SIDE = 6,
	VIA_X = 2 // The word of a via record where its center starts.
};
#define EPS 1e-9 // Lengths closer than this are one, in mm.
#define REF_MIN 0.5 // The least size of a designator a source asks, in mm,
#define REF_MAX 2.0 // and the most.
// The silkscreen at JLCPCB's least: a line's width, a text's height,
// and ink to a mask opening or unplated hole; a designator and a text
// statement's text are as tall as the least, stroked STROKE_PEN of it.
#define SILKWIDTH 0.15
#define SILKTEXT 1.0
#define SILKGAP 0.15
#define REFSIZE SILKTEXT
// The narrowest copper of an area: KiCad's zone minimum width
// (ZONE_THICKNESS_MM, pcbnew/zones.h).
#define FILLWIDTH 0.25
// A thermal relief as KiCad's zones make it: the gap round a pad and
// the width of a spoke (ZONE_THERMAL_RELIEF_GAP_MM and
// ZONE_THERMAL_RELIEF_COPPER_WIDTH_MM, pcbnew/zones.h), and the least
// spokes that join it, fewer a starved thermal (DEFAULT_MINRESOLVEDSPOKES,
// include/board_design_settings.h).
#define THERMALGAP 0.5
#define SPOKEWIDTH 0.5
#define SPOKES 2
#define FAR 1e300 // Beyond any box, for a box of nothing yet.
#define HALF_PI 1.57079632679489661923 // A quarter turn, in radians.
#define OUT 1e4 // Past the edge of any board, in mm.
#define PARALLEL 0.05 // The sine of the angle of two segments run parallel.
#define GROUND "GND" // A net whose name holds this is a ground.
#define POWER "power" // The class of a supply net.
#define CAPACITOR "capacitor" // The symbol of a capacitor.
#define KEY_LEN 16 // The longest word an unknown one is matched against.
#define KEY_NEAR 2 // The most edits of a word to the keyword it suggests.
#define SUPPLY_PINS 3 // A part of this many pads or more has supply pins.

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

// The length of the name of a thing of the board that word w, n long,
// is or starts: a net, a part or a group of parts, or of a pin, its
// part's; 0 for none.
static size_t name_len(const struct pcb *b, const char *w, size_t n)
{
	size_t d = n;

	while (d && w[d - 1] != '.') {
		d--;
	}
	for (size_t k = 0; k < b->nnet; k++) {
		if (strlen(b->net[k].name) == n &&
		    !strncmp(b->net[k].name, w, n)) {
			return n;
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const char *s = b->part[q].name;

		if (!strncmp(s, w, n) && (!s[n] || s[n] == '.')) {
			return n;
		}
		if (d > 1 && strlen(s) == d - 1 && !strncmp(s, w, d - 1)) {
			return d - 1;
		}
	}
	return 0;
}

int pcb_named(FILE *f, const struct pcb *b, const char *s, const char *w)
{
	for (size_t n = 0; *w; w += n) {
		size_t m = 0;

		w += strspn(w, " (");
		n = strcspn(w, " ");
		while (n && strchr(":,;)", w[n - 1])) {
			n--;
		}
		m = n ? name_len(b, w, n) : 0;
		if (m) {
			(void)fprintf(f, "%.*s: %s", (int)m, w, s);
			return 1;
		}
		n += !n;
	}
	return 0;
}

// The stream each fault is copied to (pcb_fault_copy), or NULL.
static FILE *fault_copy;

void pcb_fault_copy(FILE *f)
{
	fault_copy = f;
}

void pcb_error(struct pcb *b, int line, const char *fmt, ...)
{
	va_list ap;
	char *s = NULL;
	const char *own = NULL;
	int n = 0;

	b->failed = 1;
	if (b->mute) {
		return;
	}
	(void)fflush(stdout);
	n = line ? snprintf(NULL, 0, "%s:%d: ", b->file, line) :
		   snprintf(NULL, 0, "%s: ", b->file);
	va_start(ap, fmt);
	s = pcb_alloc((size_t)n + (size_t)vsnprintf(NULL, 0, fmt, ap) + 2);
	va_end(ap);
	(void)(line ? sprintf(s, "%s:%d: ", b->file, line) :
		      sprintf(s, "%s: ", b->file));
	va_start(ap, fmt);
	(void)vsprintf(s + n, fmt, ap);
	va_end(ap);
	(void)strcat(s, "\n");
	// The fault's own words, past the statement it quotes.
	own = strstr(s + n, ": ");
	for (int k = 0; k < 2; k++) {
		FILE *f = k ? fault_copy : stderr;

		if (f && !(own && pcb_named(f, b, s, own + 2)) &&
		    !pcb_named(f, b, s, s + n)) {
			(void)fputs(s, f);
		}
	}
	free(s);
}

// Splits a line into words at blanks, up to a #.
static int split(char *s, char **w)
{
	int n = 0;

	for (;;) {
		while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
			s++;
		}
		if (!*s || *s == '#' || n == WORDS) {
			return n;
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

char *pcb_words(char **w, int n)
{
	size_t len = 1;
	char *s = NULL;

	for (int i = 0; i < n; i++) {
		len += strlen(w[i]) + 1;
	}
	s = pcb_alloc(len);
	len = 0;
	for (int i = 0; i < n; i++) {
		size_t m = strlen(w[i]);

		if (i) {
			s[len++] = ' ';
		}
		memcpy(s + len, w[i], m);
		len += m;
	}
	return s;
}

static int number(const char *s, double *v)
{
	char *end = NULL;

	*v = strtod(s, &end);
	return end != s && !*end && isfinite(*v);
}

// Reads the n numbers of the words w into v, up to the first that is
// none; returns whether all are.
static int numbers(char **w, int n, double *v)
{
	for (int i = 0; i < n; i++) {
		if (!number(w[i], &v[i])) {
			return 0;
		}
	}
	return 1;
}

int pcb_layer(const struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->nlayer; i++) {
		if (!strcmp(b->layer[i].name, name)) {
			return (int)i;
		}
	}
	return -1;
}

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

void pcb_add_lib(struct pcb_lib *l, const char *path)
{
	static const char fps[] = "/footprints";
	size_t room = strlen(path) + sizeof(fps);

	l->dir = (char **)pcb_grow((void *)l->dir, l->ndir, sizeof *l->dir);
	l->dir[l->ndir] = pcb_alloc(room);
	(void)snprintf(l->dir[l->ndir++], room, "%s%s", path, fps);
}

void pcb_free_lib(struct pcb_lib *l)
{
	for (size_t k = 0; k < l->ndir; k++) {
		free(l->dir[k]);
	}
	free((void *)l->dir);
	l->dir = NULL;
	l->ndir = 0;
}

// Where the footprints of a source are read from: the directories, the
// project's own next to the source first, and the library, which keeps
// those read.
struct fp_search {
	char **dir;
	size_t ndir;
	struct pcb_lib *lib;
};

static FILE *open_in(const struct fp_search *fs, const char *name)
{
	for (size_t i = 0; i < fs->ndir; i++) {
		size_t room = strlen(fs->dir[i]) + strlen(name) + 2;
		char *p = pcb_alloc(room);
		FILE *f = NULL;

		(void)snprintf(p, room, "%s/%s", fs->dir[i], name);
		f = fopen(p, "r");
		free(p);
		if (f) {
			return f;
		}
	}
	return NULL;
}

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
// them: [rect|rrect|oval [H]] [keep K]) into hole p, its land D wide
// and H high (D unless given); returns 0 if they are bad.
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
// [nopaste] [mask M]) into pad p; returns 0 if they are bad, or if the
// opening would be no wider or higher than nothing.
static int pad_rest(char **w, int n, struct fp_pad *p)
{
	int i = 0;

	p->mask = PCB_MASK_GROW;
	if (i < n && !strcmp(w[i], "nopaste")) {
		p->nopaste = 1;
		i++;
	}
	if (i + 2 == n && !strcmp(w[i], "mask") && number(w[i + 1], &p->mask) &&
	    fmin(p->w, p->h) + (2 * p->mask) > 0) {
		i += 2;
	}
	return i == n;
}

// Reads a record of a pad (pad NAME SHAPE X Y W H [nopaste] [mask M]) or
// a hole (hole NAME X Y D DRILL [rect|rrect|oval [H]] [keep K]) of the n
// words w into p; returns 0 if it is neither.
static int pad_record(char **w, int n, struct fp_pad *p)
{
	double v[4];

	if (!strcmp(w[0], "pad") && n >= PAD_REC_WORDS &&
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
		p->mask = PCB_MASK_GROW;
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
	int ok = number(w[1], &ln.w);

	ln.xy = pcb_alloc((size_t)(n - 2) * sizeof *ln.xy);
	for (int i = 2; ok && i < n; i++) {
		ok = number(w[i], &ln.xy[i - 2]);
	}
	if (!ok) {
		free(ln.xy);
		return 0;
	}
	ln.n = (size_t)(n - 2) / 2;
	f->silk = pcb_grow(f->silk, f->nsilk, sizeof *f->silk);
	f->silk[f->nsilk++] = ln;
	return 1;
}

// Reads a filled silk record (silk fill X Y... [hole X Y...]...) of the
// n words w, line line of the file, into f; returns 0 if it is bad: a
// ring of fewer than POLY_LEAST points.
static int fill_record(struct fp *f, char **w, int n, int line)
{
	struct fp_fill fl = { NULL, NULL, 0, line };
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

// Reads a court record (court X0 Y0 X1 Y1, or court circle X Y R) of
// the n words w into f, a piece more of its courtyard, and grows the
// box of it; returns 0 if it is bad.
static int court_record(struct fp *f, char **w, int n)
{
	struct fp_court c = { 0, { 0, 0, 0, 0 } };
	double b[4];

	if (n != COURT_REC_WORDS) {
		return 0;
	}
	c.round = !strcmp(w[1], "circle");
	if (!numbers(w + 1 + c.round, 4 - c.round, c.v) ||
	    (c.round && !(c.v[2] > 0))) {
		return 0;
	}
	if (c.round) {
		b[0] = c.v[0] - c.v[2];
		b[1] = c.v[1] - c.v[2];
		b[2] = c.v[0] + c.v[2];
		b[3] = c.v[1] + c.v[2];
	} else {
		b[0] = fmin(c.v[0], c.v[2]);
		b[1] = fmin(c.v[1], c.v[3]);
		b[2] = fmax(c.v[0], c.v[2]);
		b[3] = fmax(c.v[1], c.v[3]);
		memcpy(c.v, b, sizeof b);
	}
	for (int i = 0; i < 4; i++) {
		f->court[i] = !f->ncourt ? b[i] :
			      i < 2	 ? fmin(f->court[i], b[i]) :
					   fmax(f->court[i], b[i]);
	}
	f->court_piece =
		pcb_grow(f->court_piece, f->ncourt, sizeof *f->court_piece);
	f->court_piece[f->ncourt++] = c;
	return 1;
}

// Reads an assembly record (assembly at DX DY rot R) of the n words w
// into f; a bad one, or a second, is a fault of the line of b.
static void assembly_record(struct pcb *b, int line, struct fp *f, char **w,
			    int n)
{
	if (f->has_asm) {
		pcb_error(b, line, "%s: assembly twice", f->name);
	} else if (n != ASM_REC_WORDS || strcmp(w[1], "at") != 0 ||
		   strcmp(w[ASM_ROT], "rot") != 0 || !number(w[2], &f->asm_x) ||
		   !number(w[3], &f->asm_y) ||
		   !number(w[ASM_ROT + 1], &f->asm_rot)) {
		pcb_error(b, line, "%s: a bad assembly line", f->name);
	} else {
		f->has_asm = 1;
	}
}

// Marks joined the pads of each pin the n words w of a joined record
// (joined NAME...) of f name; a name of no pin of two pads or more is a
// fault of the line of b.  The pads come before.
static void joined_record(struct pcb *b, int line, struct fp *f, char **w,
			  int n)
{
	if (n < 2) {
		pcb_error(b, line, "%s: joined NAME...", f->name);
	}
	for (int i = 1; i < n; i++) {
		size_t pads = 0;

		for (size_t k = 0; k < f->npad; k++) {
			if (!strcmp(f->pad[k].name, w[i])) {
				f->pad[k].joined = 1;
				pads++;
			}
		}
		if (pads < 2) {
			pcb_error(b, line,
				  "%s: joined %s: no pin of two pads or more "
				  "before it",
				  f->name, w[i]);
		}
	}
}

// Marks the pads of the pins the n words w of a tie record (tie
// NAME NAME...) of f name with its number: a name of no pin, or of a
// pin named before in it or in another tie record, is a fault of the
// line of b.  The pads come before.
static void tie_record(struct pcb *b, int line, struct fp *f, char **w, int n)
{
	if (n < 3) {
		pcb_error(b, line, "%s: tie NAME NAME...", f->name);
		return;
	}
	f->ntie++;
	for (int i = 1; i < n; i++) {
		size_t pads = 0;
		int twice = 0;

		for (size_t k = 0; k < f->npad; k++) {
			if (!strcmp(f->pad[k].name, w[i])) {
				twice |= f->pad[k].tie != 0;
				f->pad[k].tie = (int)f->ntie;
				pads++;
			}
		}
		if (twice) {
			pcb_error(b, line, "%s: tie %s: tied before", f->name,
				  w[i]);
		} else if (!pads) {
			pcb_error(b, line, "%s: tie %s: no pin before it",
				  f->name, w[i]);
		}
	}
}

static int poly_crosses(const double *p, size_t n);

// Reads a keepout record (keepout [tracks] [vias] [pours] [top|bottom]
// rect X0 Y0 X1 Y1, or poly X Y X Y X Y...), of the n words w, line at
// of the file, into f; returns 0 if it is not one.
static int keep_record(struct fp *f, char **w, int n, int at)
{
	static const char *const what[] = { "tracks", "vias", "pours" };
	struct fp_keep k = { NULL, 0, 0, 0, at };
	int i = 1;
	int m = 0;

	for (int j = 0; i < n && j < 3; j++) {
		if (!strcmp(w[i], what[j])) {
			k.forbid |= 1 << j;
			i++;
		}
	}
	if (!k.forbid) {
		k.forbid = PCB_KEEP_TRACKS | PCB_KEEP_VIAS | PCB_KEEP_POURS;
	}
	if (i < n && (!strcmp(w[i], "top") || !strcmp(w[i], "bottom"))) {
		k.side = !strcmp(w[i++], "top") ? 1 : 2;
	}
	m = n - i - 1;
	if (i >= n || (strcmp(w[i], "rect") != 0 && strcmp(w[i], "poly")) ||
	    (!strcmp(w[i], "rect") && m != 4) ||
	    (!strcmp(w[i], "poly") && (m < 2 * POLY_LEAST || m % 2))) {
		return 0;
	}
	k.xy = pcb_alloc(((size_t)m + 4) * sizeof *k.xy);
	if (!numbers(&w[i + 1], m, k.xy)) {
		free(k.xy);
		return 0;
	}
	k.n = (size_t)m / 2;
	if (!strcmp(w[i], "rect")) {
		const double c[4] = { fmin(k.xy[0], k.xy[2]),
				      fmin(k.xy[1], k.xy[3]),
				      fmax(k.xy[0], k.xy[2]),
				      fmax(k.xy[1], k.xy[3]) };
		const double xy[8] = { c[0], c[1], c[2], c[1],
				       c[2], c[3], c[0], c[3] };

		if (!(c[2] > c[0]) || !(c[3] > c[1])) {
			free(k.xy);
			return 0;
		}
		memcpy(k.xy, xy, sizeof xy);
		k.n = 4;
	} else if (poly_crosses(k.xy, k.n)) {
		free(k.xy);
		return 0;
	}
	f->keep = pcb_grow(f->keep, f->nkeep, sizeof *f->keep);
	f->keep[f->nkeep++] = k;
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

// The box of a footprint of no courtyard (court none) into its court:
// of its pads, its silk lines and its silk fills, the origin's point
// for none.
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

// Reads the footprint of the name from in into f, the faults told at
// the line of b.
static void read_fp(struct pcb *b, int line, FILE *in, struct fp *f)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	int at = 0;

	while (fgets(buf, LINE, in)) {
		int n = split(buf, w);
		struct fp_pad p;

		at++;
		if (!n) {
			continue;
		}
		memset(&p, 0, sizeof p);
		if (pad_record(w, n, &p)) {
			p.name = pcb_strdup(w[1]);
			f->pad = pcb_grow(f->pad, f->npad, sizeof *f->pad);
			f->pad[f->npad++] = p;
		} else if (n >= 2 && !strcmp(w[0], "silk") &&
			   !strcmp(w[1], "fill")) {
			if (!fill_record(f, w, n, at)) {
				pcb_error(b, line,
					  "%s: a bad silk fill line %d (silk "
					  "fill X Y X Y X Y... [hole X Y X Y "
					  "X Y...]...)",
					  f->name, at);
			}
		} else if (!strcmp(w[0], "silk") && n >= SILK_REC_WORDS &&
			   n % 2 == 0) {
			if (!silk_record(f, w, n)) {
				pcb_error(b, line, "%s: a bad silk line",
					  f->name);
			}
		} else if (!strcmp(w[0], "drill")) {
			if (!npth_record(f, w, n)) {
				pcb_error(b, line, "%s: a bad drill line",
					  f->name);
			}
		} else if (n == 2 && !strcmp(w[0], "court") &&
			   !strcmp(w[1], "none")) {
			f->nocourt = 1;
		} else if (!strcmp(w[0], "court")) {
			if (!court_record(f, w, n)) {
				pcb_error(b, line, "%s: a bad courtyard",
					  f->name);
			}
		} else if (!strcmp(w[0], "keepout")) {
			if (!keep_record(f, w, n, at)) {
				pcb_error(b, line,
					  "%s: a bad keepout line %d (keepout "
					  "[tracks] [vias] [pours] "
					  "[top|bottom] rect X0 Y0 X1 Y1, or "
					  "poly X Y X Y X Y..., not crossing)",
					  f->name, at);
			}
		} else if (!strcmp(w[0], "assembly")) {
			assembly_record(b, line, f, w, n);
		} else if (!strcmp(w[0], "joined")) {
			joined_record(b, line, f, w, n);
		} else if (!strcmp(w[0], "tie")) {
			tie_record(b, line, f, w, n);
		} else if (n == 2 && !strcmp(w[0], "bom") &&
			   !strcmp(w[1], "no")) {
			f->nobom = 1;
		} else if (n == 2 && !strcmp(w[0], "cpl") &&
			   !strcmp(w[1], "no")) {
			f->nocpl = 1;
		} else {
			pcb_error(b, line, "%s: a bad record %s", f->name,
				  w[0]);
		}
	}
	free(buf);
	free((void *)w);
	if (f->nocourt && f->ncourt) {
		pcb_error(b, line, "%s: court none and a court record",
			  f->name);
	}
	if (f->nocourt) {
		extent(f);
	}
}

static struct fp *footprint(struct pcb *b, const struct fp_search *fs,
			    const char *name, int line)
{
	struct pcb_lib *lib = fs->lib;
	struct fp *f = NULL;
	FILE *in = NULL;

	for (size_t i = 0; i < lib->nfp; i++) {
		if (!strcmp(lib->fp[i]->name, name)) {
			return lib->fp[i];
		}
	}
	in = open_in(fs, name);
	if (!in) {
		pcb_error(b, line, "no footprint %s", name);
		return NULL;
	}
	f = pcb_alloc(sizeof *f);
	f->name = pcb_strdup(name);
	read_fp(b, line, in, f);
	(void)fclose(in);
	lib->fp = (struct fp **)pcb_grow((void *)lib->fp, lib->nfp,
					 sizeof *lib->fp);
	lib->fp[lib->nfp++] = f;
	return f;
}

// The pins of each net as the netlist gives them: part and number,
// until the footprints say which pads they are.
struct pend_net {
	size_t *part;
	char **num;
	size_t n;
};

// The pins pending, net by net, and the pins on no net (the netlist's
// pin records).
struct pending {
	struct pend_net *net;
	struct pend_net lone;
};

// Sets the word *field to v, a new string, the old one freed.
static void set_word(char **field, char *v)
{
	free(*field);
	*field = v;
}

// Adds the field of the name and value, both new strings, to q; a
// name q has already is a fault of the line of b.
static void add_field(struct pcb *b, int line, struct pcb_part *q, char *name,
		      char *v)
{
	for (size_t i = 0; i < q->nfield; i++) {
		if (!strcmp(q->field[2 * i], name)) {
			pcb_error(b, line, "%s: field %s twice", q->ref, name);
			free(name);
			free(v);
			return;
		}
	}
	q->field = (char **)pcb_grow((void *)q->field, q->nfield,
				     2 * sizeof *q->field);
	q->field[2 * q->nfield] = name;
	q->field[(2 * q->nfield) + 1] = v;
	q->nfield++;
}

// Reads the word of a field, NAME=VALUE, of the part q; a bad one is a
// fault of the line of b.
static void field_word(struct pcb *b, int line, struct pcb_part *q,
		       const char *word)
{
	const char *eq = strchr(word, '=');
	char *name = NULL;
	char *v = NULL;

	if (!eq || eq == word) {
		pcb_error(b, line, "%s: a bad field %s", q->ref, word);
		return;
	}
	name = pcb_strdup(word);
	name[eq - word] = 0;
	v = pcb_strdup(eq + 1);
	if (!field_unput(name) || !field_unput(v)) {
		pcb_error(b, line, "%s: a bad field %s", q->ref, word);
		free(name);
		free(v);
		return;
	}
	add_field(b, line, q, name, v);
}

static void free_part(struct pcb_part *q)
{
	if (q->name != q->ref) {
		free(q->name);
	}
	free(q->ref);
	free(q->type);
	free(q->value);
	free(q->mpn);
	free(q->pins);
	free(q->by);
	for (size_t k = 0; k < 2 * q->nfield; k++) {
		free(q->field[k]);
	}
	free((void *)q->field);
}

// Reads a part record of the netlist, of the n words w, the line of b
// that names it: of a part marked board no into the parts off the
// board.  Its part number, for the footprint statements, is its field
// mpn (or, of an older netlist, its key mpn, which with rating is taken
// for a field too).
static void netlist_part(struct pcb *b, int line, char **w, int n)
{
	struct pcb_part q;
	int off = 0;

	memset(&q, 0, sizeof q);
	q.ref = pcb_strdup(w[1]);
	q.type = pcb_strdup(w[2]);
	q.name = q.ref;
	q.seq = b->npart + b->noff;
	for (int i = 3; i + 1 < n; i += 2) {
		char *v = pcb_strdup(w[i + 1]);

		if (!strcmp(w[i], "name")) {
			if (q.name != q.ref) {
				free(q.name);
			}
			q.name = v;
		} else if (!strcmp(w[i], "value")) {
			if (!field_unput(v)) {
				pcb_error(b, line, "%s: a bad value %s", q.ref,
					  w[i + 1]);
			}
			set_word(&q.value, v);
		} else if (!strcmp(w[i], "mpn") || !strcmp(w[i], "rating")) {
			add_field(b, line, &q, pcb_strdup(w[i]), v);
		} else if (!strcmp(w[i], "field")) {
			field_word(b, line, &q, v);
			free(v);
		} else if (!strcmp(w[i], "pins")) {
			set_word(&q.pins, v);
		} else if (!strcmp(w[i], "dnp")) {
			q.dnp = !strcmp(v, "yes");
			free(v);
		} else if (!strcmp(w[i], "bom")) {
			q.nobom = !strcmp(v, "no");
			free(v);
		} else {
			// A part of the bill of materials alone is not on
			// the board.
			off = off ||
			      (!strcmp(w[i], "board") && !strcmp(v, "no"));
			free(v);
		}
	}
	for (size_t i = 0; i < q.nfield; i++) {
		if (!strcmp(q.field[2 * i], "mpn")) {
			q.mpn = pcb_strdup(q.field[(2 * i) + 1]);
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

// Reads the net record r of the netlist of path: the net, and its pins
// pending in pd; a pin of no part is a fault of the line of b.
static void netlist_net(struct pcb *b, const struct pcb_stmt *r,
			const char *path, struct pending *pd)
{
	char **w = r->w;
	int n = r->n;
	struct pcb_net t;
	struct pend_net *pn = NULL;
	size_t k = b->nnet;
	int first = 2;

	memset(&t, 0, sizeof t);
	t.name = pcb_strdup(w[1]);
	t.plane = -1;
	if (first < n && !strcmp(w[first], "global")) {
		t.global = 1;
		first++;
	}
	if (first + 1 < n && !strcmp(w[first], "class")) {
		t.klass = pcb_strdup(w[first + 1]);
		first += 2;
	}
	b->net = pcb_grow(b->net, k, sizeof *b->net);
	b->net[b->nnet++] = t;
	pd->net = pcb_grow(pd->net, k, sizeof *pd->net);
	pn = &pd->net[k];
	pn->part = pcb_alloc((size_t)n * sizeof *pn->part);
	pn->num = (char **)pcb_alloc((size_t)n * sizeof *pn->num);
	for (int i = first; i < n; i++) {
		char *dot = strrchr(w[i], '.');
		size_t q = 0;

		if (!dot) {
			continue;
		}
		*dot = 0;
		while (q < b->npart && strcmp(b->part[q].ref, w[i]) != 0) {
			q++;
		}
		if (q == b->npart) {
			pcb_error(b, r->line, "%s: a pin of no part, %s", path,
				  w[i]);
			continue;
		}
		pn->part[pn->n] = q;
		pn->num[pn->n++] = pcb_strdup(dot + 1);
	}
}

// Reads the pin record w, pin REF.PIN nc|-, of a pin on no net, into
// the pins pd->lone.
static void netlist_pin(const struct pcb *b, char **w, struct pending *pd)
{
	struct pend_net *pn = &pd->lone;
	char *dot = strrchr(w[1], '.');
	size_t q = 0;

	if (!dot) {
		return;
	}
	*dot = 0;
	while (q < b->npart && strcmp(b->part[q].ref, w[1]) != 0) {
		q++;
	}
	if (q == b->npart) {
		return; // Off the board.
	}
	pn->part = pcb_grow(pn->part, pn->n, sizeof *pn->part);
	pn->num = (char **)pcb_grow((void *)pn->num, pn->n, sizeof *pn->num);
	pn->part[pn->n] = q;
	pn->num[pn->n++] = pcb_strdup(dot + 1);
}

// Reads the netlist: the parts and their nets, the pins pending in pd.
static void read_netlist(struct pcb *b, const char *path, int line,
			 struct pending *pd)
{
	char *buf = NULL;
	char **w = NULL;
	FILE *f = fopen(path, "r");

	if (!f) {
		pcb_error(b, line, "cannot read %s", path);
		return;
	}
	buf = pcb_alloc(LINE);
	w = (char **)pcb_alloc(WORDS * sizeof *w);
	while (fgets(buf, LINE, f)) {
		struct pcb_stmt r = { w, split(buf, w), line };

		if (r.n >= 3 && !strcmp(w[0], "part")) {
			netlist_part(b, line, w, r.n);
		} else if (r.n >= 2 && !strcmp(w[0], "net")) {
			netlist_net(b, &r, path, pd);
		} else if (r.n == 3 && !strcmp(w[0], "pin")) {
			netlist_pin(b, w, pd);
		}
	}
	(void)fclose(f);
	free(buf);
	free((void *)w);
}

// Gives each net the pads of its pins: every pad of the footprint that
// bears the pin number.
// The parts of each group an unplaced statement names (by its name at a
// dot) are not on the board: no footprint, so no pads, so no copper; a
// net that had pins on them waits for them.
static void leave_unplaced(struct pcb *b, const struct pending *pd)
{
	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		size_t n = st->n == 2 ? strlen(st->w[1]) : 0;
		size_t hit = 0;

		if (strcmp(st->w[0], "unplaced") != 0) {
			continue;
		}
		for (size_t i = 0; n && i < b->npart; i++) {
			if (!strncmp(b->part[i].name, st->w[1], n) &&
			    b->part[i].name[n] == '.') {
				b->part[i].fp = NULL;
				b->part[i].unplaced = 1;
				hit++;
			}
		}
		if (!hit) {
			pcb_error(b, st->line, "unplaced GROUP, of parts");
		}
	}
	// The nets and their pins pending come of the netlist together.
	for (size_t k = 0; pd->net && k < b->nnet; k++) {
		const struct pend_net *pn = &pd->net[k];

		for (size_t j = 0; j < pn->n; j++) {
			b->net[k].waits = b->net[k].waits ||
					  b->part[pn->part[j]].unplaced;
		}
	}
}

// Whether pn holds a pin of part q, numbered num (any, if NULL).
static int has_pin(const struct pend_net *pn, size_t q, const char *num)
{
	for (size_t j = 0; j < pn->n; j++) {
		if (pn->part[j] == q && (!num || !strcmp(pn->num[j], num))) {
			return 1;
		}
	}
	return 0;
}

// Tells each pin of the netlist pending in pd that its part's footprint
// has no pad of, and each pad of a footprint of no pin of its part; a
// part with no pin is passed over.
static void match_pads(struct pcb *b, const struct pending *pd)
{
	for (size_t k = 0; pd->net && k <= b->nnet; k++) {
		const struct pend_net *pn = k < b->nnet ? &pd->net[k] :
							  &pd->lone;

		for (size_t j = 0; j < pn->n; j++) {
			const struct pcb_part *q = &b->part[pn->part[j]];
			size_t p = 0;

			while (q->fp && p < q->fp->npad &&
			       strcmp(q->fp->pad[p].name, pn->num[j]) != 0) {
				p++;
			}
			if (q->fp && p == q->fp->npad) {
				pcb_error(b, 0,
					  "%s (%s) pin %s: no pad of "
					  "footprint %s",
					  q->name, pcb_ref(q), pn->num[j],
					  q->fp->name);
			}
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct fp *f = b->part[q].fp;
		int any = has_pin(&pd->lone, q, NULL);

		for (size_t k = 0; pd->net && !any && k < b->nnet; k++) {
			any = has_pin(&pd->net[k], q, NULL);
		}
		for (size_t p = 0; any && f && p < f->npad; p++) {
			const char *num = f->pad[p].name;
			int pin = has_pin(&pd->lone, q, num);
			int seen = 0;

			for (size_t k = 0; pd->net && !pin && k < b->nnet;
			     k++) {
				pin = has_pin(&pd->net[k], q, num);
			}
			for (size_t e = 0; e < p; e++) {
				seen = seen || !strcmp(f->pad[e].name, num);
			}
			if (!pin && !seen) {
				pcb_error(b, 0,
					  "%s (%s) pad %s of footprint %s: "
					  "no pin",
					  b->part[q].name, pcb_ref(&b->part[q]),
					  num, f->name);
			}
		}
	}
}

static void give_pads(struct pcb *b, struct pending *pd)
{
	for (size_t k = 0; pd->net && k < b->nnet; k++) {
		struct pcb_net *t = &b->net[k];
		struct pend_net *pn = &pd->net[k];

		for (size_t j = 0; j < pn->n; j++) {
			const struct pcb_part *q = &b->part[pn->part[j]];

			for (size_t p = 0; q->fp && p < q->fp->npad; p++) {
				if (!strcmp(q->fp->pad[p].name, pn->num[j])) {
					t->end = pcb_grow(t->end, t->nend,
							  sizeof *t->end);
					t->end[t->nend].part = pn->part[j];
					t->end[t->nend++].pad = p;
				}
			}
			free(pn->num[j]);
		}
		free((void *)pn->num);
		free(pn->part);
	}
	free(pd->net);
	pd->net = NULL;
	for (size_t j = 0; j < pd->lone.n; j++) {
		free(pd->lone.num[j]);
	}
	free((void *)pd->lone.num);
	free(pd->lone.part);
	b->netby = (char **)pcb_alloc((b->nnet + 1) * sizeof *b->netby);
	b->netpad = (char ***)pcb_alloc((b->nnet + 1) * sizeof *b->netpad);
	b->nnetpad = pcb_alloc((b->nnet + 1) * sizeof *b->nnetpad);
}

int pcb_net_of(const struct pcb *b, size_t q, size_t k)
{
	if (q >= b->nnetbase || b->netbase[q] + k >= b->netbase[q + 1]) {
		return -1;
	}
	return b->netat[b->netbase[q] + k];
}

// The net of each pad, for pcb_net_of: the first net with an end at it,
// as the nets give no pad more ends after they are read.
static void net_at_pads(struct pcb *b)
{
	b->nnetbase = b->npart;
	b->netbase = pcb_alloc((b->npart + 1) * sizeof *b->netbase);
	b->netbase[0] = 0;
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

			if (e->part < b->npart &&
			    b->netbase[e->part] + e->pad <
				    b->netbase[e->part + 1]) {
				b->netat[b->netbase[e->part] + e->pad] = (int)i;
			}
		}
	}
}

int pcb_pin(const struct pcb *b, const char *s, struct pcb_end *at)
{
	char name[NAME_LEN];
	char *dot = NULL;
	char *slash = NULL;
	long q = 0;
	long nth = 1;
	const char *num = NULL;

	if (strlen(s) >= sizeof name) {
		return 0;
	}
	(void)snprintf(name, sizeof name, "%s", s);
	dot = strrchr(name, '.');
	if (!dot) {
		return 0;
	}
	*dot++ = 0;
	// One pad of a pin of several, by its place among them (j.2/1).
	slash = strchr(dot, '/');
	if (slash) {
		char *end = NULL;

		*slash++ = 0;
		nth = strtol(slash, &end, 10);
		if (!isdigit((unsigned char)*slash) || *end || nth < 1) {
			return 0;
		}
	}
	q = part_named(b, name);
	if (q < 0 || !b->part[q].fp) {
		return 0;
	}
	num = dot;
	// A pin name, from the pins of the netlist (in-:2,out:6).
	if (b->part[q].pins) {
		const char *p = b->part[q].pins;
		size_t len = strlen(dot);
		static char buf[PIN_NAME_LEN];

		while (*p) {
			const char *c = strchr(p, ':');
			const char *e = strchr(p, ',');

			if (!e) {
				e = p + strlen(p);
			}
			if (c && (size_t)(c - p) == len &&
			    !strncmp(p, dot, len) &&
			    (size_t)(e - c - 1) < sizeof buf) {
				memcpy(buf, c + 1, (size_t)(e - c - 1));
				buf[e - c - 1] = 0;
				num = buf;
				break;
			}
			p = *e ? e + 1 : e;
		}
	}
	for (size_t k = 0; k < b->part[q].fp->npad; k++) {
		if (!strcmp(b->part[q].fp->pad[k].name, num) && --nth == 0) {
			at->part = (size_t)q;
			at->pad = k;
			return 1;
		}
	}
	return 0;
}

int pcb_one_pad(const char *s)
{
	const char *dot = strrchr(s, '.');

	return dot && strchr(dot, '/') != NULL;
}

// The point p turned by rot degrees, a multiple of 90.
static struct pcb_pt turn(int rot, struct pcb_pt p)
{
	switch (((rot % TURN) + TURN) % TURN) {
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

// Where the point p of the footprint of part q stands from the part's
// origin: on the bottom mirrored about the footprint's x axis (y for
// -y), as the part is seen from the top through the board, then turned
// by its rot (pcb(5)).
static struct pcb_pt fp_at(const struct pcb_part *q, struct pcb_pt p)
{
	return turn(q->rot, (struct pcb_pt){ p.x, q->bottom ? -p.y : p.y });
}

void pcb_spot(const struct pcb *b, const struct pcb_part *q, size_t k,
	      struct pcb_spot *s)
{
	const struct fp_pad *p = &q->fp->pad[k];
	struct pcb_pt d = fp_at(q, (struct pcb_pt){ p->x, p->y });
	int quarter = (q->rot / QUARTER) % 2;

	s->x = q->x + d.x;
	s->y = q->y + d.y;
	s->w = quarter ? p->h : p->w;
	s->h = quarter ? p->w : p->h;
	s->drill = p->drill;
	s->shape = p->shape;
	s->layer = q->bottom ? (int)b->nlayer - 1 : 0;
	if (p->hole) {
		s->layer = -1;
	}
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
	struct pcb_pt p = fp_at(q, (struct pcb_pt){ h->x, h->y });

	d->x = q->x + p.x;
	d->y = q->y + p.y;
	d->r = h->drill / 2;
}

struct pg_set pcb_fill_set(const struct pcb_part *q, size_t i)
{
	const struct fp_fill *fl = &q->fp->fill[i];
	struct pg_set outline = { NULL, 0, 0 };
	struct pg_set holes = { NULL, 0, 0 };
	struct pg_set s;

	for (size_t r = 0; r < fl->nring; r++) {
		size_t n = fl->at[r + 1] - fl->at[r];
		double *xy = pcb_alloc(2 * n * sizeof *xy);

		for (size_t k = 0; k < n; k++) {
			const double *v = &fl->xy[2 * (fl->at[r] + k)];
			struct pcb_pt p =
				fp_at(q, (struct pcb_pt){ v[0], v[1] });

			xy[2 * k] = q->x + p.x;
			xy[(2 * k) + 1] = q->y + p.y;
		}
		pg_poly(r ? &holes : &outline, xy, n);
		free(xy);
	}
	s = pg_op(&outline, &holes, PG_DIFF);
	pg_free(&outline);
	pg_free(&holes);
	return s;
}

// Puts the point p of a ring, in units, as point m of xy.
static void fill_pt(double *xy, size_t m, struct pg_pt p)
{
	xy[2 * m] = (double)p.x;
	xy[(2 * m) + 1] = (double)p.y;
}

double *pcb_fill_outline(const struct pg_set *s, size_t r, size_t *n)
{
	const struct pg_ring *o = &s->r[r];
	size_t nh = 0;
	size_t room = o->n + 1;
	size_t m = 0;
	size_t *h = NULL;
	double *xy = NULL;

	while (r + 1 + nh < s->n && s->r[r + 1 + nh].hole) {
		room += s->r[r + 1 + nh].n + 3;
		nh++;
	}
	xy = pcb_alloc(2 * room * sizeof *xy);
	h = pcb_alloc((nh + 1) * sizeof *h);
	for (size_t k = 0; k < o->n; k++) {
		fill_pt(xy, m++, o->p[k]);
	}
	// The holes from the left, by their leftmost corners.
	for (size_t k = 0; k < nh; k++) {
		size_t j = k;

		while (j > 0 &&
		       s->r[h[j - 1]].box[0] > s->r[r + 1 + k].box[0]) {
			h[j] = h[j - 1];
			j--;
		}
		h[j] = r + 1 + k;
	}
	for (size_t k = 0; k < nh; k++) {
		const struct pg_ring *g = &s->r[h[k]];
		size_t lm = 0;
		size_t best = m;
		double mx = 0;
		double my = 0;
		double bx = 0;

		for (size_t j = 1; j < g->n; j++) {
			lm = g->p[j].x < g->p[lm].x ? j : lm;
		}
		mx = (double)g->p[lm].x;
		my = (double)g->p[lm].y;
		// The first edge to the left of the corner, along x.
		for (size_t e = 0; e < m; e++) {
			const double *a = &xy[2 * e];
			const double *c = &xy[2 * ((e + 1) % m)];
			double x = 0;

			if ((a[1] > my) == (c[1] > my)) {
				continue;
			}
			x = a[0] +
			    ((c[0] - a[0]) * (my - a[1]) / (c[1] - a[1]));
			if (x <= mx && (best == m || x > bx)) {
				best = e;
				bx = x;
			}
		}
		if (best == m) {
			continue;
		}
		// After corner best: the point on its edge, the hole from
		// its leftmost corner round to it again, the point again.
		memmove(&xy[2 * (best + 1 + g->n + 3)], &xy[2 * (best + 1)],
			2 * (m - best - 1) * sizeof *xy);
		xy[2 * (best + 1)] = bx;
		xy[(2 * (best + 1)) + 1] = my;
		for (size_t j = 0; j <= g->n; j++) {
			fill_pt(xy, best + 2 + j, g->p[(lm + j) % g->n]);
		}
		xy[2 * (best + g->n + 3)] = bx;
		xy[(2 * (best + g->n + 3)) + 1] = my;
		m += g->n + 3;
	}
	xy[2 * m] = xy[0];
	xy[(2 * m) + 1] = xy[1];
	m++;
	for (size_t k = 0; k < 2 * m; k++) {
		xy[k] *= PG_UNIT;
	}
	free(h);
	*n = m;
	return xy;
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

void pcb_npth_name(const struct pcb_part *q, char *buf, size_t n)
{
	(void)snprintf(buf, n, "the unplated hole of %s (%s)", q->name,
		       pcb_ref(q));
}

// The distance from (x, y) to the box c, 0 inside it.
static double box_dist(const double c[4], double x, double y)
{
	return hypot(fmax(fmax(c[0] - x, x - c[2]), 0),
		     fmax(fmax(c[1] - y, y - c[3]), 0));
}

static char *pad_key(const struct pcb_part *p, size_t k);

// Whether a keep-out of part h, a circle, overlaps the courtyard of
// part o; what, for the message, goes to why.
static int keep_in(const struct pcb *b, const struct pcb_part *h,
		   const struct pcb_part *o, char *why, size_t n)
{
	for (size_t k = 0; k < h->fp->npad; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_keepout(b, h, k, &d) &&
		    pcb_court_dist(o, d.x, d.y) < d.r - EPS) {
			char *key = pad_key(h, k);

			(void)snprintf(
				why, n,
				"the courtyard of %s (%s) in the keep-out of "
				"hole %s (%s)",
				o->name, pcb_ref(o), key, pcb_ref(h));
			free(key);
			return 1;
		}
	}
	for (size_t k = 0; k < h->fp->nnpth; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_npth_keepout(h, k, &d) &&
		    pcb_court_dist(o, d.x, d.y) < d.r - EPS) {
			char hole[WHY_LEN];

			pcb_npth_name(h, hole, sizeof hole);
			(void)snprintf(
				why, n,
				"the courtyard of %s (%s) in the keep-out of "
				"%s",
				o->name, pcb_ref(o), hole);
			return 1;
		}
	}
	return 0;
}

int pcb_clash(const struct pcb *b, const struct pcb_part *q,
	      const struct pcb_part *o, char *why, size_t n)
{
	if (!q->placed || !o->placed || !q->fp || !o->fp || q == o) {
		return 0;
	}
	if (q->bottom == o->bottom && !pcb_overlap_of(b, q, o) &&
	    pcb_courts_meet(q, o, EPS)) {
		(void)snprintf(why, n,
			       "the courtyards of %s (%s) and %s (%s) overlap",
			       q->name, pcb_ref(q), o->name, pcb_ref(o));
		return 1;
	}
	return keep_in(b, o, q, why, n) || keep_in(b, q, o, why, n);
}

const struct pcb_overlap *pcb_overlap_of(const struct pcb *b,
					 const struct pcb_part *q,
					 const struct pcb_part *o)
{
	size_t a = (size_t)(q - b->part);
	size_t c = (size_t)(o - b->part);

	for (size_t i = 0; i < b->noverlap; i++) {
		const struct pcb_overlap *v = &b->overlap[i];

		if ((v->a == a && v->o == c) || (v->a == c && v->o == a)) {
			return v;
		}
	}
	return NULL;
}

int pcb_keeps(const struct pcb *b, const struct pcb_part *o, double x, double y,
	      double rad, char *why, size_t n)
{
	for (size_t k = 0; o->placed && o->fp && k < o->fp->npad; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_keepout(b, o, k, &d) &&
		    hypot(x - d.x, y - d.y) < d.r + rad - EPS) {
			char *key = pad_key(o, k);

			(void)snprintf(why, n, "the keep-out of hole %s (%s)",
				       key, pcb_ref(o));
			free(key);
			return 1;
		}
	}
	for (size_t k = 0; o->placed && o->fp && k < o->fp->nnpth; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_npth_keepout(o, k, &d) &&
		    hypot(x - d.x, y - d.y) < d.r + rad - EPS) {
			char hole[WHY_LEN];

			pcb_npth_name(o, hole, sizeof hole);
			(void)snprintf(why, n, "the keep-out of %s", hole);
			return 1;
		}
	}
	return 0;
}

int pcb_in_keepout(const struct pcb *b, double x, double y, double rad,
		   char *why, size_t n)
{
	for (size_t i = 0; i < b->npart; i++) {
		if (pcb_keeps(b, &b->part[i], x, y, rad, why, n)) {
			return 1;
		}
	}
	return 0;
}

// The distance from (x, y) to the segment a-b; its point nearest goes
// to at.
static double seg_near(double x, double y, const double *a, const double *b,
		       double at[2])
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	double t = NAN;

	t = l > 0 ? ((x - a[0]) * dx + (y - a[1]) * dy) / l : 0;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	at[0] = a[0] + t * dx;
	at[1] = a[1] + t * dy;
	return hypot(x - at[0], y - at[1]);
}

// A shape: a segment of its two ends, or a box of its four corners in
// turn (filled).  The distance from p to it, 0 inside; its point
// nearest goes to at.
static double shape_near(const double *v, int n, struct pcb_pt p, double at[2])
{
	double x = p.x;
	double y = p.y;

	if (n == 4) {
		const double *far = v + 4; // The corner across from v.

		at[0] = fmin(fmax(x, fmin(v[0], far[0])), fmax(v[0], far[0]));
		at[1] = fmin(fmax(y, fmin(v[1], far[1])), fmax(v[1], far[1]));
		return hypot(x - at[0], y - at[1]);
	}
	return seg_near(x, y, v, v + 2, at);
}

// Whether segments a-b and c-d cross.
static int crosses(const double *a, const double *b, const double *c,
		   const double *d)
{
	double d1 = ((b[0] - a[0]) * (c[1] - a[1])) -
		    ((b[1] - a[1]) * (c[0] - a[0]));
	double d2 = ((b[0] - a[0]) * (d[1] - a[1])) -
		    ((b[1] - a[1]) * (d[0] - a[0]));
	double d3 = ((d[0] - c[0]) * (a[1] - c[1])) -
		    ((d[1] - c[1]) * (a[0] - c[0]));
	double d4 = ((d[0] - c[0]) * (b[1] - c[1])) -
		    ((d[1] - c[1]) * (b[0] - c[0]));

	return d1 * d2 < 0 && d3 * d4 < 0;
}

// The distance between shapes s (n corners) and t (m corners), 0 where
// they meet: the least from a corner of one to the other, as both are
// convex; the point of s nearest t goes to at.
static double shapes_dist(const double *s, int n, const double *t, int m,
			  double at[2])
{
	double best = HUGE_VAL;
	double p[2];
	size_t ns = (size_t)n;
	size_t ms = (size_t)m;

	for (size_t i = 0; i < ns; i++) {
		struct pcb_pt c = { s[2 * i], s[(2 * i) + 1] };
		double d = shape_near(t, m, c, p);

		if (d < best) {
			best = d;
			at[0] = s[2 * i];
			at[1] = s[(2 * i) + 1];
		}
	}
	for (size_t j = 0; j < ms; j++) {
		struct pcb_pt c = { t[2 * j], t[(2 * j) + 1] };
		double d = shape_near(s, n, c, p);

		if (d < best) {
			best = d;
			at[0] = p[0];
			at[1] = p[1];
		}
	}
	for (size_t i = 0; i < (ns == 4 ? 4 : 1); i++) {
		for (size_t j = 0; j < (ms == 4 ? 4 : 1); j++) {
			if (crosses(s + (2 * i), s + (2 * ((i + 1) % ns)),
				    t + (2 * j), t + (2 * ((j + 1) % ms)))) {
				return 0;
			}
		}
	}
	return best;
}

double pcb_edge_dist(const struct pcb *b, int box, const double s[4], double r,
		     double at[2])
{
	double v[2 * BOX_PTS];
	double p[2];
	double here[2];
	double best = HUGE_VAL;
	int n = box ? BOX_PTS : 2;

	at = at ? at : here;
	if (box) {
		const double c[2 * BOX_PTS] = { s[0], s[1], s[2], s[1],
						s[2], s[3], s[0], s[3] };

		memcpy(v, c, sizeof c);
	} else {
		memcpy(v, s, 4 * sizeof *v);
	}
	// The outline, a rectangle round the copper: from its side nearest a
	// corner or end.
	for (size_t i = 0; i < (size_t)n; i++) {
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
		double d = NAN;
		const double in[2 * BOX_PTS] = { c[0] + cr, c[1] + cr,
						 c[2] - cr, c[1] + cr,
						 c[2] - cr, c[3] - cr,
						 c[0] + cr, c[3] - cr };

		d = shapes_dist(v, n, in, 4, p) - r - cr;
		if (d < best) {
			best = d;
			at[0] = p[0];
			at[1] = p[1];
		}
	}
	return best;
}

void pcb_court(const struct pcb_part *q, double c[4])
{
	const double *k = q->fp->court;
	struct pcb_pt a = fp_at(q, (struct pcb_pt){ k[0], k[1] });
	struct pcb_pt e = fp_at(q, (struct pcb_pt){ k[2], k[3] });

	c[0] = q->x + fmin(a.x, e.x);
	c[1] = q->y + fmin(a.y, e.y);
	c[2] = q->x + fmax(a.x, e.x);
	c[3] = q->y + fmax(a.y, e.y);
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
	struct fp_court c = { 0, { 0, 0, 0, 0 } };

	if (!q->fp->ncourt) {
		pcb_court(q, c.v);
		return c;
	}
	c = q->fp->court_piece[i];
	if (c.round) {
		struct pcb_pt a = fp_at(q, (struct pcb_pt){ c.v[0], c.v[1] });

		c.v[0] = q->x + a.x;
		c.v[1] = q->y + a.y;
	} else {
		struct pcb_pt a = fp_at(q, (struct pcb_pt){ c.v[0], c.v[1] });
		struct pcb_pt e = fp_at(q, (struct pcb_pt){ c.v[2], c.v[3] });

		c.v[0] = q->x + fmin(a.x, e.x);
		c.v[1] = q->y + fmin(a.y, e.y);
		c.v[2] = q->x + fmax(a.x, e.x);
		c.v[3] = q->y + fmax(a.y, e.y);
	}
	return c;
}

// The distance from (x, y) to piece c, 0 inside it.
static double piece_dist(const struct fp_court *c, double x, double y)
{
	return c->round ? fmax(hypot(x - c->v[0], y - c->v[1]) - c->v[2], 0) :
			  box_dist(c->v, x, y);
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

		return box_dist(x->v, o->v[0], o->v[1]) < o->v[2] - eps;
	}
	return a->v[0] < c->v[2] - eps && c->v[0] < a->v[2] - eps &&
	       a->v[1] < c->v[3] - eps && c->v[1] < a->v[3] - eps;
}

int pcb_courts_meet(const struct pcb_part *q, const struct pcb_part *o,
		    double eps)
{
	double c[4];
	double d[4];

	pcb_court(q, c);
	pcb_court(o, d);
	if (!(c[0] < d[2] - eps && d[0] < c[2] - eps && c[1] < d[3] - eps &&
	      d[1] < c[3] - eps)) {
		return 0;
	}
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

int pcb_court_meets_box(const struct pcb_part *q, const double c[4], double eps)
{
	struct fp_court x = { 0, { c[0], c[1], c[2], c[3] } };

	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		if (pieces_meet(&a, &x, eps)) {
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

double pcb_court_edge(const struct pcb *b, const struct pcb_part *q, double in)
{
	double d = HUGE_VAL;

	if (q->fp->nocourt) {
		double c[4];

		pcb_court(q, c);
		c[0] += in;
		c[1] += in;
		c[2] -= in;
		c[3] -= in;
		return pcb_edge_dist(b, 1, c, 0, NULL);
	}

	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		if (a.round) {
			const double s[4] = { a.v[0], a.v[1], a.v[0], a.v[1] };

			d = fmin(d, pcb_edge_dist(b, 0, s, a.v[2] - in, NULL));
		} else {
			const double s[4] = { a.v[0] + in, a.v[1] + in,
					      a.v[2] - in, a.v[3] - in };

			d = fmin(d, pcb_edge_dist(b, 1, s, 0, NULL));
		}
	}
	return d;
}

char *pcb_net_words(const struct pcb *b, size_t k)
{
	char *s = pcb_strdup("");

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int about = 0;

		if ((!strcmp(st->w[0], "path") || !strcmp(st->w[0], "fork")) &&
		    st->n >= 2) {
			about = !strcmp(st->w[1], b->net[k].name);
		} else if (!strcmp(st->w[0], "pair") && st->n >= 3) {
			// The second net's copper is made beside the first's.
			about = !strcmp(st->w[2], b->net[k].name);
		} else if (pcb_is_via(st) || pcb_is_via_by(st)) {
			struct pcb_end at = { 0, 0 };

			about = pcb_pin(b, st->w[1], &at) &&
				pcb_net_of(b, at.part, at.pad) == (int)k;
		} else if (!strcmp(st->w[0], "on") && st->n == ON_WORDS) {
			struct pcb_end at = { 0, 0 };

			about = pcb_pin(b, st->w[2], &at) &&
				pcb_net_of(b, at.part, at.pad) == (int)k;
		} else if (!strcmp(st->w[0], "on") && st->n == ON_WORDS - 1) {
			about = !strcmp(st->w[2], b->net[k].name);
		} else if (!strcmp(st->w[0], "hop") && st->n >= 4) {
			struct pcb_end at = { 0, 0 };

			about = !strcmp(st->w[1], b->net[k].name) ||
				(pcb_pin(b, st->w[1], &at) &&
				 pcb_net_of(b, at.part, at.pad) == (int)k);
		} else if (!strcmp(st->w[0], "track") && st->n >= 3) {
			struct pcb_end at = { 0, 0 };

			about = pcb_pin(b, st->w[1], &at) &&
				pcb_net_of(b, at.part, at.pad) == (int)k;
		}
		if (about) {
			char *w = pcb_words(st->w, st->n);
			size_t room = strlen(s) + strlen(w) + 4;
			char *t = pcb_alloc(room);

			(void)snprintf(t, room, "%s%s%s", s, *s ? " ; " : "",
				       w);
			free(s);
			free(w);
			s = t;
		}
	}
	return s;
}

static int st_pass(struct pcb *b, const struct pcb_stmt *st);

#define UNSETTLED "unsettled" // The mark of a failed round's copper.

char *pcb_net_unsettled(const char *words)
{
	size_t room = strlen(UNSETTLED) + strlen(words) + 4;
	char *s = pcb_alloc(room);

	(void)snprintf(s, room, "%s%s%s", UNSETTLED, *words ? " ; " : "",
		       words);
	return s;
}

int pcb_net_is_unsettled(const char *by)
{
	size_t n = strlen(UNSETTLED);

	return !strncmp(by, UNSETTLED, n) && (!by[n] || by[n] == ' ');
}

#define ANEWED "anewed:" // The mark of an anew statement acted on.

// Whether the word at s, up to a blank or the end, ends in a colon: the
// first word of a mark, which no statement's is.
static int mark_word(const char *s)
{
	size_t n = strcspn(s, " ");

	return n > 0 && s[n - 1] == ':';
}

char *pcb_net_settled(const char *by)
{
	size_t n = strlen(UNSETTLED);
	char *s = NULL;

	if (!strncmp(by, UNSETTLED, n) && (!by[n] || by[n] == ' ')) {
		by = !strncmp(by + n, " ; ", 3) ? by + n + 3 : by + n;
	}
	s = pcb_strdup(by);
	// The marks come last, each a piece of its own.
	for (char *p = s; p; p = strstr(p, " ; ")) {
		const char *w = p == s ? p : p + 3;

		if (mark_word(w)) {
			*p = 0;
			break;
		}
		if (p != s) {
			p++;
		}
	}
	return s;
}

// Whether by marks statement st with mark (a piece "MARK WORDS").
static int marked(const char *by, const char *mark, const struct pcb_stmt *st)
{
	char *w = pcb_words(st->w, st->n);
	size_t n = strlen(w);
	size_t m = strlen(mark);
	int hit = 0;

	for (const char *at = by ? strstr(by, mark) : NULL; at && !hit;
	     at = strstr(at + 1, mark)) {
		const char *p = at + m;

		hit = (at == by || !strncmp(at - 3, " ; ", 3)) && *p == ' ' &&
		      !strncmp(p + 1, w, n) &&
		      (!p[n + 1] || !strncmp(p + n + 1, " ; ", 3));
	}
	free(w);
	return hit;
}

// Whether anew statement st names net k.
static int anew_of(const struct pcb *b, const struct pcb_stmt *st, size_t k)
{
	for (int j = 1; !strcmp(st->w[0], "anew") && j < st->n; j++) {
		if (!strcmp(st->w[j], b->net[k].name)) {
			return 1;
		}
	}
	return 0;
}

#define UNMET "unmet:" // The mark of a hint the router laid without.

char *pcb_net_unmet(char *words, const struct pcb_stmt *st)
{
	char *w = pcb_words(st->w, st->n);
	size_t room = strlen(words) + strlen(w) + strlen(UNMET) + 5;
	char *s = pcb_alloc(room);

	(void)snprintf(s, room, "%s%s%s %s", words, *words ? " ; " : "", UNMET,
		       w);
	free(w);
	free(words);
	return s;
}

long pcb_hint_net(const struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int i = 0;

	if ((!strcmp(st->w[0], "pass") && st->n >= PASS_WORDS) ||
	    (!strcmp(st->w[0], "path") && st->n >= 4)) {
		i = 1;
	} else if (!strcmp(st->w[0], "on") && (st->n == 3 || st->n == 4)) {
		i = 2;
	} else {
		return -1;
	}
	if (net_named(b, st->w[i]) >= 0) {
		return net_named(b, st->w[i]);
	}
	return pcb_pin(b, st->w[i], &at) ? pcb_net_of(b, at.part, at.pad) : -1;
}

int pcb_unmet(const struct pcb *b, const struct pcb_stmt *st)
{
	long k = pcb_hint_net(b, st);

	return k >= 0 && b->netby && b->netby[k] &&
	       marked(b->netby[k], UNMET, st);
}

int pcb_closed_one(struct pcb *b, const struct pcb_stmt *st)
{
	return st_pass(b, st);
}

int pcb_net_anew(const struct pcb *b, size_t k, const char *by)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		if (anew_of(b, &b->stmt[i], k) &&
		    !marked(by, ANEWED, &b->stmt[i])) {
			return 1;
		}
	}
	return 0;
}

int pcb_net_restated(const char *by, const char *words)
{
	char *was = pcb_net_settled(by);
	int other = strcmp(was, words) != 0;

	free(was);
	return other;
}

int pcb_net_stale(const struct pcb *b, size_t k, const char *by,
		  const char *words)
{
	return !by || pcb_net_is_unsettled(by) || pcb_net_restated(by, words) ||
	       pcb_net_anew(b, k, by);
}

char *pcb_net_anewed(const struct pcb *b, size_t k, char *words)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		char *w = NULL;
		char *t = NULL;
		size_t room = 0;

		if (!anew_of(b, st, k)) {
			continue;
		}
		w = pcb_words(st->w, st->n);
		room = strlen(words) + strlen(w) + strlen(ANEWED) + 5;
		t = pcb_alloc(room);
		(void)snprintf(t, room, "%s%s%s %s", words, *words ? " ; " : "",
			       ANEWED, w);
		free(w);
		free(words);
		words = t;
	}
	return words;
}

// The key of pad k of part p, as pcb_pad_key gives it.
static char *pad_key(const struct pcb_part *p, size_t k)
{
	size_t room = strlen(p->name) + strlen(p->fp->pad[k].name) + KEY_SPARE;
	char *s = pcb_alloc(room);
	size_t same = 0;
	size_t nth = 0;

	// A pin of several pads: each by its place among them, j.2/1.
	for (size_t i = 0; i < p->fp->npad; i++) {
		if (!strcmp(p->fp->pad[i].name, p->fp->pad[k].name)) {
			same++;
			nth += i <= k;
		}
	}
	if (same > 1) {
		(void)snprintf(s, room, "%s.%s/%zu", p->name,
			       p->fp->pad[k].name, nth);
	} else {
		(void)snprintf(s, room, "%s.%s", p->name, p->fp->pad[k].name);
	}
	return s;
}

char *pcb_pad_key(const struct pcb *b, size_t q, size_t k)
{
	return pad_key(&b->part[q], k);
}

// The key (PART.PAD) of the pad of pin s (PART.PIN), or NULL; a new
// string.
static char *pin_key(const struct pcb *b, const char *s)
{
	struct pcb_end at = { 0, 0 };

	return pcb_pin(b, s, &at) ? pcb_pad_key(b, at.part, at.pad) : NULL;
}

// Whether the keys of a statement's two pins, k1 and k2, are a and bb,
// either way.
static int keys_are(const char *const k[2], const char *a, const char *bb)
{
	return k[0] && k[1] &&
	       ((!strcmp(k[0], a) && !strcmp(k[1], bb)) ||
		(!strcmp(k[0], bb) && !strcmp(k[1], a)));
}

// The word W of statement st, a track statement saying width W
// (track PIN PIN [on LAYER] width W poly ...), or NULL.
static const char *track_width_word(const struct pcb_stmt *st)
{
	if (strcmp(st->w[0], "track") != 0) {
		return NULL;
	}
	for (int i = 3; i + 1 < st->n && i < 6; i++) {
		if (!strcmp(st->w[i], "width")) {
			return st->w[i + 1];
		}
	}
	return NULL;
}

// The width W of the first statement width PIN PIN W naming pads a and
// bb into *w, and 1; else 0.  A track statement's width W holds over a
// width statement's: it is *w, and 2.
static int stated_width(const struct pcb *b, const char *a, const char *bb,
			double *w)
{
	int stated = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		const char *tw = track_width_word(st);
		char *k[2] = { NULL, NULL };
		int hit = 0;

		if ((stated || strcmp(st->w[0], "width") != 0 || st->n != 4) &&
		    !tw) {
			continue;
		}
		k[0] = pin_key(b, st->w[1]);
		k[1] = pin_key(b, st->w[2]);
		hit = keys_are((const char *const *)k, a, bb);
		free(k[0]);
		free(k[1]);
		if (hit && tw) {
			*w = strtod(tw, NULL);
			return 2;
		}
		if (hit) {
			*w = strtod(st->w[3], NULL);
			stated = 1;
		}
	}
	return stated;
}

// Of a fork of net n (fork NET PIN to PIN PIN) whose pin and first
// target are pads a and bb, either way, the keys of the pads of its pin
// and of its second target into k, new strings, and 1; else 0.
static int fork_other(const struct pcb *b, int n, const char *a, const char *bb,
		      char *k[2])
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int hit = 0;

		if (strcmp(st->w[0], "fork") != 0 || st->n != 6 ||
		    strcmp(st->w[3], "to") != 0 ||
		    strcmp(st->w[1], b->net[n].name) != 0) {
			continue;
		}
		k[0] = pin_key(b, st->w[2]);
		k[1] = pin_key(b, st->w[4]);
		hit = keys_are((const char *const *)k, a, bb);
		free(k[1]);
		k[1] = hit ? pin_key(b, st->w[5]) : NULL;
		if (hit && k[1]) {
			return 1;
		}
		free(k[0]);
		free(k[1]);
		k[0] = k[1] = NULL;
	}
	return 0;
}

double pcb_link_width(const struct pcb *b, int n, const char *a, const char *bb)
{
	double w = b->net[n].width;
	char *k[2] = { NULL, NULL };

	if (stated_width(b, a, bb, &w)) {
		return w;
	}
	// The branch of a fork from its pin to the copper joining its two
	// targets, which the layout names by the first, takes the width
	// said of the pin and the second when none is said of the first.
	if (fork_other(b, n, a, bb, k)) {
		(void)stated_width(b, k[0], k[1], &w);
		free(k[0]);
		free(k[1]);
	}
	return w;
}

// The width of the copper that joins pad k of part q on net o, not a
// plane's: the widest of its tracks, each of a width statement naming the
// pad, else of the net's width.
static double joint_width(const struct pcb *b, size_t q, size_t k, int o)
{
	char *key = pcb_pad_key(b, q, k);
	double w = 0;
	size_t named = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		char *e[2] = { NULL, NULL };

		if (strcmp(st->w[0], "width") != 0 || st->n != 4) {
			continue;
		}
		e[0] = pin_key(b, st->w[1]);
		e[1] = pin_key(b, st->w[2]);
		if ((e[0] && !strcmp(e[0], key)) ||
		    (e[1] && !strcmp(e[1], key))) {
			w = fmax(w, strtod(st->w[3], NULL));
			named++;
		}
		free(e[0]);
		free(e[1]);
	}
	free(key);
	if (named + 1 < b->net[o].nend) {
		w = fmax(w, b->net[o].width);
	}
	return w;
}

double pcb_neck_width(const struct pcb *b, size_t q, size_t k, int n)
{
	const struct pcb_part *p = &b->part[q];
	double w = b->net[n].width;
	int o = -1;

	if (!p->fp) {
		return w;
	}
	// No wider than the pad it leaves, so it clears the next.
	w = fmin(w, fmin(p->fp->pad[k].w, p->fp->pad[k].h));
	if (p->fp->npad != 2 || p->fp->ntie || b->net[n].plane < 0) {
		return w;
	}
	// A part of two pins heats alike at its pads: no wider than the
	// copper of its other pad.
	o = pcb_net_of(b, q, 1 - k);
	if (o < 0) {
		return w;
	}
	if (b->net[o].plane >= 0) {
		return fmin(w, b->net[o].width);
	}
	return fmin(w, joint_width(b, q, 1 - k, o));
}

// Whether a statement that lays a track from pad to pad names pads a
// and bb, either way: on LAYER PIN PIN, or path naming them one after
// the other.
static int on_names(const struct pcb *b, const char *a, const char *bb)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int on = !strcmp(st->w[0], "on") && st->n == ON_WORDS;
		int path = !strcmp(st->w[0], "path") && st->n >= 4;
		int hit = 0;

		for (int j = 2; (on || path) && !hit && j + 1 < st->n; j++) {
			char *k[2] = { NULL, NULL };

			k[0] = pin_key(b, st->w[j]);
			k[1] = pin_key(b, st->w[j + 1]);
			hit = keys_are((const char *const *)k, a, bb);
			free(k[0]);
			free(k[1]);
		}
		if (hit) {
			return 1;
		}
	}
	return 0;
}

double pcb_pads_width(const struct pcb *b, int n, struct pcb_end e,
		      const char *a, const char *bb)
{
	if (b->net[n].plane >= 0 && !on_names(b, a, bb)) {
		return pcb_neck_width(b, e.part, e.pad, n);
	}
	return pcb_link_width(b, n, a, bb);
}

int pcb_add_link(struct pcb *b, int n, const char *a, const char *bb, double w)
{
	struct pcb_link l;

	l.net = n;
	l.a = pcb_strdup(a);
	l.b = pcb_strdup(bb);
	l.w = w;
	l.tee = 0;
	l.at.x = 0;
	l.at.y = 0;
	b->link = pcb_grow(b->link, b->nlink, sizeof *b->link);
	b->link[b->nlink] = l;
	return (int)b->nlink++;
}

const char *pcb_ref(const struct pcb_part *q)
{
	return q->ref && *q->ref ? q->ref : q->name;
}

// Whether a connection of net k joins the pad of key.
static int joined(const struct pcb *b, size_t k, const char *key)
{
	for (size_t l = 0; l < b->nlink; l++) {
		if (b->link[l].net == (int)k && (!strcmp(b->link[l].a, key) ||
						 !strcmp(b->link[l].b, key))) {
			return 1;
		}
	}
	return 0;
}

char **pcb_net_pads(const struct pcb *b, size_t k, size_t *n)
{
	char **p = (char **)pcb_alloc((b->net[k].nend + 1) * sizeof *p);

	*n = 0;
	for (size_t j = 0; j < b->net[k].nend; j++) {
		const struct pcb_part *q = &b->part[b->net[k].end[j].part];
		size_t pad = b->net[k].end[j].pad;
		struct pcb_spot s;
		char *key = NULL;
		const char *side = "bottom";
		int len = 0;

		// A plane's pads fixed outside the group are not its own: each
		// joins its plane on its own, but one a connection of the
		// group's joins (a capacitor's joined by an on statement); an
		// obstacle's are none.
		if (!q->placed || q->outside == PCB_FOREIGN_PART) {
			continue;
		}
		key = pcb_pad_key(b, b->net[k].end[j].part, pad);
		if (q->outside && b->net[k].plane >= 0 && !joined(b, k, key)) {
			free(key);
			continue;
		}
		pcb_spot(b, q, pad, &s);
		if (s.layer < 0) {
			side = "all";
		} else if (s.layer == 0) {
			side = "top";
		}
		len = snprintf(NULL, 0, "%s %.4f %.4f %.4f %.4f %s", key, s.x,
			       s.y, s.w, s.h, side);
		if (len < 0) {
			pcb_die("%s: a pad that cannot be told", key);
		}
		p[*n] = pcb_alloc((size_t)len + 1);
		(void)snprintf(p[(*n)++], (size_t)len + 1,
			       "%s %.4f %.4f %.4f %.4f %s", key, s.x, s.y, s.w,
			       s.h, side);
		free(key);
	}
	return p;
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
	xy[0] = s->x - (s->w > s->h ? u : 0);
	xy[1] = s->y - (s->w > s->h ? 0 : u);
	xy[2] = s->x + (s->w > s->h ? u : 0);
	xy[3] = s->y + (s->w > s->h ? 0 : u);
	return 1;
}

double pcb_spot_dist(const struct pcb_spot *s, double x, double y)
{
	double xy[4];
	double r = 0;

	if (pcb_spot_oval(s, xy, &r)) {
		double dx = xy[2] - xy[0];
		double dy = xy[3] - xy[1];
		double ll = (dx * dx) + (dy * dy);
		double t = ll > 0 ? (((x - xy[0]) * dx) + ((y - xy[1]) * dy)) /
					    ll :
				    0;

		t = fmin(fmax(t, 0), 1);
		return fmax(hypot(x - xy[0] - (t * dx), y - xy[1] - (t * dy)) -
				    r,
			    0);
	}
	return hypot(fmax(fabs(x - s->x) - (s->w / 2), 0),
		     fmax(fabs(y - s->y) - (s->h / 2), 0));
}

int pcb_pad_ends(const struct pcb_spot *s, double p[2][2])
{
	double lo = fmin(s->w, s->h);
	double hi = fmax(s->w, s->h);
	double u = (hi - lo) / 2;

	if (s->shape == PAD_CIRCLE || hi < 2 * lo) {
		p[0][0] = s->x;
		p[0][1] = s->y;
		return 1;
	}
	p[0][0] = s->x - (s->w > s->h ? u : 0);
	p[0][1] = s->y - (s->w > s->h ? 0 : u);
	p[1][0] = s->x + (s->w > s->h ? u : 0);
	p[1][1] = s->y + (s->w > s->h ? 0 : u);
	return 2;
}

int pcb_soldered(const struct pcb_part *q, size_t k)
{
	return q->fp->pad[k].hole || !q->fp->pad[k].nopaste;
}

// Whether drill a is one in the n drills of d already: at its point.
static int drill_known(const struct pcb_drill *d, size_t n,
		       const struct pcb_drill *a)
{
	for (size_t i = 0; i < n; i++) {
		if (hypot(d[i].x - a->x, d[i].y - a->y) < EPS) {
			return 1;
		}
	}
	return 0;
}

struct pcb_drill *pcb_drills(const struct pcb *b, size_t *n)
{
	size_t m = b->nvia + 1;
	struct pcb_drill *d = NULL;

	for (size_t q = 0; q < b->npart; q++) {
		m += b->part[q].fp ?
			     b->part[q].fp->npad + b->part[q].fp->nnpth :
			     0;
	}
	d = pcb_alloc(m * sizeof *d);
	*n = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_drill a = { b->via[i].x,
					     b->via[i].y,
					     b->via[i].drill,
					     (long)i,
					     0,
					     0,
					     0 };

		if (!drill_known(d, *n, &a)) {
			d[(*n)++] = a;
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;
			struct pcb_drill a = { 0, 0, 0, -1, q, k, 0 };

			pcb_spot(b, p, k, &s);
			a.x = s.x;
			a.y = s.y;
			a.d = s.drill;
			if (s.drill > 0 && !drill_known(d, *n, &a)) {
				d[(*n)++] = a;
			}
		}
		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_drill a = { 0, 0, 0, -1, q, k, 1 };
			struct pcb_disk c;

			pcb_npth_at(p, k, &c);
			a.x = c.x;
			a.y = c.y;
			a.d = 2 * c.r;
			if (!drill_known(d, *n, &a)) {
				d[(*n)++] = a;
			}
		}
	}
	return d;
}

double pcb_box_disk_gap(const double c[4], double x, double y, double r)
{
	return fmax(box_dist(c, x, y) - r, 0);
}

double pcb_drill_web(const struct pcb_drill *a, const struct pcb_drill *c)
{
	return hypot(a->x - c->x, a->y - c->y) - (a->d / 2) - (c->d / 2);
}

int pcb_small_two_pin(const struct pcb_part *q)
{
	if (!q->fp || q->fp->npad != 2 || q->fp->ntie) {
		return 0;
	}
	for (size_t k = 0; k < 2; k++) {
		const struct fp_pad *p = &q->fp->pad[k];

		if (p->hole || p->w * p->h > 1.0 + EPS) {
			return 0;
		}
	}
	return 1;
}

int pcb_relieved(const struct pcb *b, size_t q, size_t k)
{
	struct pcb_spot s;
	int n = pcb_net_of(b, q, k);

	if (n < 0 || b->net[n].plane < 0 || !pcb_small_two_pin(&b->part[q])) {
		return 0;
	}
	pcb_spot(b, &b->part[q], k, &s);
	return s.layer >= 0 && pcb_region_at(b, n, s.layer, s.x, s.y, 0);
}

// Whether pad k of part q joins its zone solid: a solid statement names
// it or its part.
static int solid_pad(const struct pcb *b, size_t q, size_t k)
{
	const struct fp *f = b->part[q].fp;

	for (size_t i = 0; i < b->nsolid; i++) {
		const struct pcb_end *e = &b->solid[i];

		if (e->part == q &&
		    (e->pad == PCB_ALL_PADS ||
		     !strcmp(f->pad[e->pad].name, f->pad[k].name))) {
			return 1;
		}
	}
	return 0;
}

int pcb_spoked(const struct pcb *b, const struct pcb_region *r, size_t q,
	       size_t k)
{
	struct pcb_spot s;

	if (r->net < 0 || !b->part[q].placed || !b->part[q].fp ||
	    pcb_net_of(b, q, k) != r->net) {
		return 0;
	}
	pcb_spot(b, &b->part[q], k, &s);
	return (s.layer < 0 || s.layer == r->layer) && !solid_pad(b, q, k) &&
	       !pcb_relieved(b, q, k);
}

int pcb_ground(const struct pcb *b, int n)
{
	return n >= 0 && strstr(b->net[n].name, GROUND) != NULL;
}

// Whether net n is a supply: of class power, and no ground.
static int is_supply(const struct pcb *b, int n)
{
	return n >= 0 && b->net[n].klass && !strcmp(b->net[n].klass, POWER) &&
	       !pcb_ground(b, n);
}

// Whether part q is a load on supply net n: of SUPPLY_PINS pads or
// more, and with a pad on a ground or but one pin on n; a part of two
// pins or more on n and none on a ground (a trimmer as a rheostat) is
// no load.
static int load_on(const struct pcb *b, size_t q, int n)
{
	const struct pcb_part *p = &b->part[q];
	const char *on = NULL;
	int two = 0;

	if (!p->placed || !p->fp || p->fp->npad < SUPPLY_PINS) {
		return 0;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		int m = pcb_net_of(b, q, k);

		if (pcb_ground(b, m)) {
			return 1;
		}
		if (m == n) {
			two = two || (on && strcmp(on, p->fp->pad[k].name));
			on = p->fp->pad[k].name;
		}
	}
	return !two;
}

// The pin a decap statement, decap CAP.PIN PIN L, names for the
// capacitor of dc (CAP.PIN its pad on its supply), PIN on its supply,
// into dc with how far its nearest pad is from (x, y); 0 if none does.
static int stated_pin(const struct pcb *b, struct pcb_decap *dc, double x,
		      double y)
{
	const struct fp *cf = b->part[dc->part].fp;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end c = { 0, 0 };
		struct pcb_end e = { 0, 0 };
		const struct fp *f = NULL;
		int found = 0;

		if (strcmp(st->w[0], "decap") != 0 || st->n != 4 ||
		    !pcb_pin(b, st->w[1], &c) || c.part != dc->part ||
		    strcmp(cf->pad[c.pad].name, cf->pad[dc->pad].name) != 0 ||
		    !pcb_pin(b, st->w[2], &e) || e.part == dc->part ||
		    !b->part[e.part].placed || !b->part[e.part].fp ||
		    pcb_net_of(b, e.part, e.pad) != dc->net) {
			continue;
		}
		f = b->part[e.part].fp;
		dc->far = FAR;
		for (size_t k = 0; k < f->npad; k++) {
			struct pcb_spot s;
			double d = 0;

			if (strcmp(f->pad[k].name, f->pad[e.pad].name) != 0) {
				continue;
			}
			pcb_spot(b, &b->part[e.part], k, &s);
			d = pcb_spot_dist(&s, x, y);
			if (d < dc->far) {
				dc->far = d;
				dc->pin = (struct pcb_end){ e.part, k };
				found = 1;
			}
		}
		if (found) {
			return 1;
		}
	}
	return 0;
}

// Whether part q is a capacitor: its symbol capacitor, or with any, its
// reference C and a number.
static int is_capacitor(const struct pcb_part *q, int any)
{
	const char *r = q->ref;

	return !strcmp(q->type, CAPACITOR) ||
	       (any && r && r[0] == 'C' && isdigit((unsigned char)r[1]));
}

// Whether part name n lies in group g (len its length): g, a dot, more.
static int in_group(const char *n, const char *g, size_t len)
{
	return len && !strncmp(n, g, len) && n[len] == '.';
}

// The pad on the net of dc nearest the center (x, y) of its capacitor,
// of a load on it (load_on) with loads set, else of a part but a
// capacitor, in group g (its first len characters; with len 0,
// anywhere), into dc; whether there is one.
static int nearest_pin(const struct pcb *b, struct pcb_decap *dc, double x,
		       double y, const char *g, size_t len, int loads)
{
	const struct pcb_net *nt = &b->net[dc->net];
	int found = 0;

	dc->far = FAR;
	for (size_t i = 0; i < nt->nend; i++) {
		const struct pcb_part *p = &b->part[nt->end[i].part];
		struct pcb_spot s;
		double d = 0;

		if (nt->end[i].part == dc->part || !p->placed || !p->fp ||
		    (len && !in_group(p->name, g, len)) ||
		    (loads ? !load_on(b, nt->end[i].part, dc->net) :
			     is_capacitor(p, 1))) {
			continue;
		}
		pcb_spot(b, p, nt->end[i].pad, &s);
		d = pcb_spot_dist(&s, x, y);
		if (d < dc->far) {
			dc->far = d;
			dc->pin = nt->end[i];
			found = 1;
		}
	}
	return found;
}

// Of pin words cw and pw: whether cw names the supply pin of the
// capacitor of dc and pw a pin on its supply of a load on it (load_on);
// if so its pad nearest (x, y), into dc.
static int joined_to(const struct pcb *b, struct pcb_decap *dc, const char *cw,
		     const char *pw, double x, double y)
{
	const struct fp *cf = b->part[dc->part].fp;
	struct pcb_end c = { 0, 0 };
	struct pcb_end e = { 0, 0 };
	const struct fp *f = NULL;
	int found = 0;

	if (!pcb_pin(b, cw, &c) || c.part != dc->part ||
	    strcmp(cf->pad[c.pad].name, cf->pad[dc->pad].name) != 0 ||
	    !pcb_pin(b, pw, &e) || e.part == dc->part ||
	    !b->part[e.part].placed || !b->part[e.part].fp ||
	    pcb_net_of(b, e.part, e.pad) != dc->net ||
	    !load_on(b, e.part, dc->net)) {
		return 0;
	}
	f = b->part[e.part].fp;
	dc->far = FAR;
	for (size_t k = 0; k < f->npad; k++) {
		struct pcb_spot s;
		double d = 0;

		if (strcmp(f->pad[k].name, f->pad[e.pad].name) != 0) {
			continue;
		}
		pcb_spot(b, &b->part[e.part], k, &s);
		d = pcb_spot_dist(&s, x, y);
		if (d < dc->far) {
			dc->far = d;
			dc->pin = (struct pcb_end){ e.part, k };
			found = 1;
		}
	}
	return found;
}

// The pin a statement joins the supply pin of the capacitor of dc to,
// the first in the source: on LAYER PIN PIN, track PIN PIN, path NET
// PIN..., the pins beside each other, or via PIN by PIN2 (joined_to),
// its pad nearest (x, y), into dc; whether one does.
static int joined_pin(const struct pcb *b, struct pcb_decap *dc, double x,
		      double y)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int path = !strcmp(st->w[0], "path") && st->n >= 4;
		int a = path ? 2 : 0;
		int z = path ? st->n - 1 : 0;

		if (!strcmp(st->w[0], "on") && st->n == ON_WORDS) {
			a = 2;
			z = 3;
		} else if (!strcmp(st->w[0], "track") && st->n >= 3) {
			a = 1;
			z = 2;
		} else if (pcb_is_via_by(st)) {
			a = 1;
			z = 3;
		}
		for (int k = a; a && k < z; k++) {
			int m = path ? k + 1 : z;

			if (joined_to(b, dc, st->w[k], st->w[m], x, y) ||
			    joined_to(b, dc, st->w[m], st->w[k], x, y)) {
				return 1;
			}
			if (!path) {
				break;
			}
		}
	}
	return 0;
}

// The pin of the place statement of the capacitor of dc, place CAP WAY
// from PIN, where PIN is on its supply: its pad nearest (x, y), into
// dc; whether there is one.
static int placed_pin(const struct pcb *b, struct pcb_decap *dc, double x,
		      double y)
{
	const struct pcb_stmt *st = pcb_placed_by(b, dc->part);
	struct pcb_end e = { 0, 0 };
	const struct fp *f = NULL;
	int found = 0;

	if (!st || strcmp(st->w[0], "place") != 0 || st->n < PLACE_OF_WORDS ||
	    strcmp(st->w[1], b->part[dc->part].name) != 0 ||
	    strcmp(st->w[3], "from") != 0 || !pcb_pin(b, st->w[4], &e) ||
	    e.part == dc->part || !b->part[e.part].placed ||
	    !b->part[e.part].fp || pcb_net_of(b, e.part, e.pad) != dc->net) {
		return 0;
	}
	f = b->part[e.part].fp;
	dc->far = FAR;
	for (size_t k = 0; k < f->npad; k++) {
		struct pcb_spot s;
		double d = 0;

		if (strcmp(f->pad[k].name, f->pad[e.pad].name) != 0) {
			continue;
		}
		pcb_spot(b, &b->part[e.part], k, &s);
		d = pcb_spot_dist(&s, x, y);
		if (d < dc->far) {
			dc->far = d;
			dc->pin = (struct pcb_end){ e.part, k };
			found = 1;
		}
	}
	return found;
}

// The supply pin the capacitor of dc decouples, centered at (x, y): the
// pin a statement joins it to (joined_pin); else the pin its place
// statement puts it from (placed_pin); else the nearest
// of a load on its net (load_on) in its own group, else of another part
// there but a capacitor; else of a load in the group round that, and so
// out to its top group; else of a load anywhere.  0 if there is none.
static int supply_pin(const struct pcb *b, struct pcb_decap *dc, double x,
		      double y)
{
	const char *n = b->part[dc->part].name;
	const char *dot = strrchr(n, '.');
	size_t len = dot ? (size_t)(dot - n) : 0;

	if (joined_pin(b, dc, x, y) || placed_pin(b, dc, x, y) ||
	    (len && (nearest_pin(b, dc, x, y, n, len, 1) ||
		     nearest_pin(b, dc, x, y, n, len, 0)))) {
		return 1;
	}
	while (len) {
		while (len && n[--len] != '.') {
		}
		if (len && nearest_pin(b, dc, x, y, n, len, 1)) {
			return 1;
		}
	}
	return nearest_pin(b, dc, x, y, n, 0, 1);
}

// pcb_decap, of any capacitor (is_capacitor).
static int decap_of(const struct pcb *b, size_t q, struct pcb_decap *dc,
		    int any)
{
	const struct pcb_part *p = &b->part[q];
	int n0 = 0;
	int n1 = 0;
	struct pcb_spot s0;
	struct pcb_spot s1;

	if (!p->placed || !p->fp || p->fp->npad != 2 || !is_capacitor(p, any)) {
		return 0;
	}
	n0 = pcb_net_of(b, q, 0);
	n1 = pcb_net_of(b, q, 1);
	if (is_supply(b, n0) && pcb_ground(b, n1)) {
		dc->pad = 0;
	} else if (pcb_ground(b, n0) && is_supply(b, n1)) {
		dc->pad = 1;
	} else {
		return 0;
	}
	dc->part = q;
	dc->net = dc->pad ? n1 : n0;
	pcb_spot(b, p, 0, &s0);
	pcb_spot(b, p, 1, &s1);
	dc->len = fmax(fabs(s0.x - s1.x) + ((s0.w + s1.w) / 2),
		       fabs(s0.y - s1.y) + ((s0.h + s1.h) / 2));
	return stated_pin(b, dc, (s0.x + s1.x) / 2, (s0.y + s1.y) / 2) ||
	       supply_pin(b, dc, (s0.x + s1.x) / 2, (s0.y + s1.y) / 2);
}

int pcb_decap(const struct pcb *b, size_t q, struct pcb_decap *dc)
{
	return decap_of(b, q, dc, 0);
}

int pcb_decap_any(const struct pcb *b, size_t q, struct pcb_decap *dc)
{
	return decap_of(b, q, dc, 1);
}

double pcb_seg_dist(struct pcb_pt p, struct pcb_seg s)
{
	double x = p.x;
	double y = p.y;
	double ax = s.a.x;
	double ay = s.a.y;
	double bx = s.b.x;
	double by = s.b.y;
	double dx = bx - ax;
	double dy = by - ay;
	double l = (dx * dx) + (dy * dy);
	double t = NAN;

	t = l > 0 ? ((x - ax) * dx + (y - ay) * dy) / l : 0;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	return hypot(x - (ax + t * dx), y - (ay + t * dy));
}

// A segment of a track and its width.
struct wide_seg {
	struct pcb_seg s;
	double w;
};

// The stretch of segment s beside segment o, both parallel and their
// copper closer than the narrower width apart: its ends along s, in mm
// from s.a, into t; whether it is longer than the narrower width.  A
// gap or length within EPS of that width is that width, so rounding
// makes no copper exactly that far apart closer.
static int seg_beside(const struct wide_seg *s, const struct wide_seg *o,
		      double t[2])
{
	double dx = s->s.b.x - s->s.a.x;
	double dy = s->s.b.y - s->s.a.y;
	double ex = o->s.b.x - o->s.a.x;
	double ey = o->s.b.y - o->s.a.y;
	double l = hypot(dx, dy);
	double m = hypot(ex, ey);
	double narrow = fmin(s->w, o->w);
	double near = ((s->w + o->w) / 2) + narrow;
	double u0 = NAN;
	double u1 = NAN;

	if (l < EPS || m < EPS ||
	    fabs((dx * ey) - (dy * ex)) / (l * m) > PARALLEL) {
		return 0;
	}
	u0 = (((o->s.a.x - s->s.a.x) * dx) + ((o->s.a.y - s->s.a.y) * dy)) / l;
	u1 = (((o->s.b.x - s->s.a.x) * dx) + ((o->s.b.y - s->s.a.y) * dy)) / l;
	t[0] = fmax(fmin(u0, u1), 0);
	t[1] = fmin(fmax(u0, u1), l);
	if (t[1] - t[0] <= narrow + EPS) {
		return 0;
	}
	for (int k = 0; k < 2; k++) {
		struct pcb_pt p = { s->s.a.x + (dx * t[k] / l),
				    s->s.a.y + (dy * t[k] / l) };

		if (pcb_seg_dist(p, o->s) >= near - EPS) {
			return 0;
		}
	}
	return 1;
}

// Segment j of track t.
static struct wide_seg seg_of(const struct pcb_track *t, size_t j)
{
	struct wide_seg s = { { { t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] } },
			      t->w };

	return s;
}

// The longest stretch of a segment of t beside track u, each segment's
// the span of all its stretches beside u, into *best, its length *len.
static void beside_track(const struct pcb_track *t, const struct pcb_track *u,
			 struct pcb_seg *best, double *len)
{
	for (size_t j = 1; j < t->n; j++) {
		struct wide_seg s = seg_of(t, j);
		double l = hypot(s.s.b.x - s.s.a.x, s.s.b.y - s.s.a.y);
		double span[2] = { FAR, -FAR };

		for (size_t k = 1; k < u->n; k++) {
			struct wide_seg o = seg_of(u, k);
			double at[2];

			if (seg_beside(&s, &o, at)) {
				span[0] = fmin(span[0], at[0]);
				span[1] = fmax(span[1], at[1]);
			}
		}
		if (span[1] - span[0] > *len) {
			*len = span[1] - span[0];
			best->a.x =
				s.s.a.x + ((s.s.b.x - s.s.a.x) * span[0] / l);
			best->a.y =
				s.s.a.y + ((s.s.b.y - s.s.a.y) * span[0] / l);
			best->b.x =
				s.s.a.x + ((s.s.b.x - s.s.a.x) * span[1] / l);
			best->b.y =
				s.s.a.y + ((s.s.b.y - s.s.a.y) * span[1] / l);
		}
	}
}

int pcb_side_by_side(const struct pcb_track *t, const struct pcb_track *u,
		     struct pcb_seg *s)
{
	struct pcb_seg best = { { 0, 0 }, { 0, 0 } };
	double len = 0;

	beside_track(t, u, &best, &len);
	beside_track(u, t, &best, &len);
	if (s) {
		*s = best;
	}
	return len > 0;
}

// The silkscreen a ref statement's last word puts its designator on:
// 0 the top, 1 the bottom; -1 if it says none.  Of ref PART at ... of
// THING, the word past THING.
static int ref_layer_words(char **w, int n)
{
	int at = n > 2 && !strcmp(w[2], "at");

	if (n < 3 || (at && strcmp(w[n - 3], "of") != 0)) {
		return -1;
	}
	if (!strcmp(w[n - 1], "top")) {
		return 0;
	}
	return !strcmp(w[n - 1], "bottom") ? 1 : -1;
}

// The words of a ref statement: whether they are as pcb(5) says.
static int ref_words(char **w, int n)
{
	int k = 3;
	char *e = NULL;

	if (n == 3 && !strcmp(w[2], "off")) {
		return 1;
	}
	if (ref_layer_words(w, n) >= 0) {
		n--;
		if (n == 2) {
			return 1; // ref PART|GROUP top|bottom
		}
	}
	if (n >= 7 && !strcmp(w[2], "at")) {
		// ref PART at DX DY [rot R] [size H] of THING
		(void)strtod(w[3], &e);
		k = *e ? n : 5;
		(void)strtod(w[4], &e);
		k = *e ? n : k;
		if (k + 1 < n && !strcmp(w[k], "rot")) {
			long r = strtol(w[k + 1], &e, DECIMAL);

			k = *e || r < 0 || r >= TURN || r % QUARTER ? n : k + 2;
		}
		if (k + 1 < n && !strcmp(w[k], "size")) {
			double h = strtod(w[k + 1], &e);

			k = *e || h < REF_MIN || h > REF_MAX ? n : k + 2;
		}
		return k + 2 == n && !strcmp(w[k], "of");
	}
	if (n < 3 ||
	    (strcmp(w[2], "above") != 0 && strcmp(w[2], "below") != 0 &&
	     strcmp(w[2], "left") != 0 && strcmp(w[2], "right") != 0)) {
		return 0;
	}
	if (k < n && (!strcmp(w[k], "start") || !strcmp(w[k], "middle") ||
		      !strcmp(w[k], "end"))) {
		k++;
	}
	if (k + 1 < n && !strcmp(w[k], "rot") && !strcmp(w[k + 1], "90")) {
		k += 2;
	}
	if (k + 1 < n && !strcmp(w[k], "size")) {
		double h = strtod(w[k + 1], &e);

		if (*e || h < REF_MIN || h > REF_MAX) {
			return 0;
		}
		k += 2;
	}
	return k == n;
}

// A place of a text on the silkscreen: the lower left of its box, the
// box's size, the capital height of its text, and whether it is turned
// to read upward.
struct place {
	double x, y, w, h, size;
	int rot;
};

static char *free_text(const struct pcb_stmt *st, struct place *at, int *bottom,
		       const char **of, int *deg);
static int silk_words(const struct pcb_stmt *st, int *npt, const char **of,
		      int *bottom);

// Whether a text statement is as pcb(5) says.
static int text_ok(const struct pcb_stmt *st)
{
	struct place at;
	int bottom = 0;
	const char *of = NULL;
	int deg = 0;
	char *t = free_text(st, &at, &bottom, &of, &deg);

	free(t);
	return t != NULL;
}

// Reads one statement of the source that the reader itself carries out:
// the netlist, the board, layers, rules, footprints and widths.  The
// rest are kept for the programs.
// The statement board rect X0 Y0 X1 Y1.
static void st_board(struct pcb *b, const struct pcb_stmt *st)
{
	for (int i = 0; i < 4; i++) {
		if (!number(st->w[i + 2], &b->board[i])) {
			pcb_error(b, st->line, "board rect X0 Y0 X1 Y1");
		}
	}
}

// The statement cutout rect X0 Y0 X1 Y1 [round R].
static void st_cutout(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	size_t k = b->ncut < PCB_CUTS ? b->ncut : PCB_CUTS - 1;
	double *c = b->cut[k];

	b->cutr[k] = 0;
	for (int i = 0; i < 4; i++) {
		if (!number(w[i + 2], &c[i])) {
			pcb_error(b, st->line,
				  "cutout rect X0 Y0 X1 Y1 [round R]");
		}
	}
	if (st->n == ROUND_WORDS &&
	    (strcmp(w[RECT_WORDS], "round") != 0 ||
	     !number(w[RECT_WORDS + 1], &b->cutr[k]) || b->cutr[k] < 0 ||
	     2 * b->cutr[k] > fmin(c[2] - c[0], c[3] - c[1]))) {
		pcb_error(b, st->line, "cutout rect X0 Y0 X1 Y1 [round R]");
	}
	if (b->ncut == PCB_CUTS) {
		pcb_error(b, st->line, "more than 8 cutouts");
	}
	b->ncut += b->ncut < PCB_CUTS;
}

// The statement layer NAME signal | plane [NET [over THING...]]: a copper
// layer (a plane with no net holds regions alone); or, of a plane, a
// region of the layer, one more of a layer whose planes are all laid
// over things.
static void st_layer(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	int plane = !strcmp(w[2], "plane");
	int over = st->n > OVER_WORDS && !strcmp(w[OVER_WORDS - 1], "over");
	int l = pcb_layer(b, w[1]);
	struct pcb_layer ly = { NULL, plane ? LAYER_PLANE : LAYER_SIGNAL, 0,
				0 };
	struct pcb_region r = { 0,    -1,   st->line, !over, 0,
				NULL, NULL, NULL,     0,     { 0 },
				0,    0,    NULL,     0,     { NULL, 0, 0 } };

	if ((!plane && strcmp(w[2], "signal") != 0) ||
	    (plane && st->n >= OVER_WORDS && !over)) {
		pcb_error(b, st->line,
			  "layer NAME signal | plane [NET [over THING...]]");
		return;
	}
	for (size_t i = 0; l >= 0 && i < b->nregion; i++) {
		over = over && !(b->region[i].layer == l && b->region[i].whole);
	}
	if (l >= 0 && (!over || b->layer[l].kind != LAYER_PLANE)) {
		pcb_error(b, st->line,
			  "layer %s again: only planes laid over things "
			  "share a layer",
			  w[1]);
		return;
	}
	if (l < 0) {
		ly.name = pcb_strdup(w[1]);
		b->layer = pcb_grow(b->layer, b->nlayer, sizeof *b->layer);
		l = (int)b->nlayer;
		b->layer[b->nlayer++] = ly;
	}
	if (!plane || st->n < OVER_WORDS - 1) {
		return;
	}
	r.layer = l;
	r.name = pcb_strdup(w[3]);
	r.by = pcb_words(w, st->n);
	r.thing = (char **)pcb_alloc((size_t)st->n * sizeof *r.thing);
	for (int i = OVER_WORDS; i < st->n; i++) {
		r.thing[r.nthing++] = pcb_strdup(w[i]);
	}
	b->region = pcb_grow(b->region, b->nregion, sizeof *b->region);
	b->region[b->nregion++] = r;
}

// Whether the segments a-b and c-d of the points p (x and y by turns)
// meet.
static int edges_meet(const double *p, size_t a, size_t bb, size_t c, size_t d)
{
	const double *e[4] = { &p[2 * a], &p[2 * bb], &p[2 * c], &p[2 * d] };
	double o[4];

	// The side of each end of one segment from the line of the other.
	for (int i = 0; i < 4; i++) {
		const double *u = e[i < 2 ? 2 : 0];
		const double *v = e[i < 2 ? 3 : 1];
		const double *t = e[i];

		o[i] = ((v[0] - u[0]) * (t[1] - u[1])) -
		       ((v[1] - u[1]) * (t[0] - u[0]));
	}
	if (fabs(o[0]) < EPS && fabs(o[1]) < EPS) {
		// In one line: they meet where they overlap.
		int k = fabs(e[1][0] - e[0][0]) > fabs(e[1][1] - e[0][1]) ? 0 :
									    1;

		return fmax(e[0][k], e[1][k]) > fmin(e[2][k], e[3][k]) + EPS &&
		       fmax(e[2][k], e[3][k]) > fmin(e[0][k], e[1][k]) + EPS;
	}
	return o[0] * o[1] <= 0 && o[2] * o[3] <= 0;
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

// The form area NET on LAYER poly X Y... of PART, of n words, into r;
// returns 0, telling why, if it is not one.
static int area_poly(struct pcb *b, const struct pcb_stmt *st, int n,
		     struct pcb_region *r)
{
	char **w = st->w;
	int m = n - AREA_WORDS - 1; // The numbers, between poly and of.

	if (m < 2 * POLY_LEAST || m % 2 || strcmp(w[n - 2], "of") != 0) {
		pcb_error(b, st->line,
			  "area NET on LAYER poly X Y X Y X Y... of PART, "
			  "three points or more");
		return 0;
	}
	r->poly = pcb_alloc((size_t)m * sizeof *r->poly);
	r->npoly = (size_t)m / 2;
	if (!numbers(&w[AREA_WORDS - 1], m, r->poly)) {
		pcb_error(b, st->line,
			  "area NET on LAYER poly X Y X Y X Y... of PART, "
			  "three points or more");
	} else if (poly_crosses(r->poly, r->npoly)) {
		pcb_error(b, st->line,
			  "area: its outline crosses itself (no two of its "
			  "edges but those side by side may meet)");
	} else {
		r->gap = 0;
		r->thing = (char **)pcb_alloc(sizeof *r->thing);
		r->thing[r->nthing++] = pcb_strdup(w[n - 1]);
		return 1;
	}
	free(r->poly);
	r->poly = NULL;
	return 0;
}

// The statement area NET on LAYER over THING... [GAP], or area NET on
// LAYER poly X Y... of PART: a region of a signal layer filled with
// copper of the net.
static void st_area(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	int n = st->n;
	struct pcb_region r = { 0,    -1,   st->line, 0, 0,
				NULL, NULL, NULL,     0, { 0 },
				1,    -1,   NULL,     0, { NULL, 0, 0 } };
	int poly = n >= AREA_WORDS && !strcmp(w[4], "poly");

	if (!poly && n > AREA_WORDS && number(w[n - 1], &r.gap)) {
		n--;
	}
	r.layer = n > AREA_WORDS - 1 ? pcb_layer(b, w[3]) : -1;
	if (n < AREA_WORDS || strcmp(w[2], "on") != 0 ||
	    (!poly && strcmp(w[4], "over") != 0)) {
		pcb_error(b, st->line,
			  "area NET on LAYER over THING... [GAP], or area NET "
			  "on LAYER poly X Y... of PART");
		return;
	}
	if (r.layer < 0 || b->layer[r.layer].kind != LAYER_SIGNAL) {
		pcb_error(b, st->line,
			  "area: no signal layer %s (the layers come first)",
			  w[3]);
		return;
	}
	if (poly && !area_poly(b, st, n, &r)) {
		return;
	}
	r.name = pcb_strdup(w[1]);
	r.by = pcb_words(w, st->n);
	for (int i = AREA_WORDS - 1; !poly && i < n; i++) {
		r.thing = pcb_grow(r.thing, r.nthing, sizeof *r.thing);
		r.thing[r.nthing++] = pcb_strdup(w[i]);
	}
	b->region = pcb_grow(b->region, b->nregion, sizeof *b->region);
	b->region[b->nregion++] = r;
}

// The statement rule edge D [except NET]...: the nets the edge rule
// leaves alone.
static void rule_except(struct pcb *b, const struct pcb_stmt *st)
{
	for (int i = 3; i < st->n; i++) {
		if (!strcmp(st->w[i], "except")) {
			continue;
		}
		b->edge_except = (char **)pcb_grow((void *)b->edge_except,
						   b->nexcept,
						   sizeof *b->edge_except);
		b->edge_except[b->nexcept++] = pcb_strdup(st->w[i]);
	}
}

static void keep_stmt(struct pcb *b, const struct pcb_stmt *st);

// The statement rule NAME V [V], or rule zonegap D on LAYER, which is
// kept for layer_zonegaps.
static void st_rule(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	int n = st->n;
	double v[2] = { NAN, NAN };
	int ok = 1;

	int on = n == 5 && !strcmp(w[1], "zonegap") && !strcmp(w[3], "on");

	for (int i = 2; i < n && i < (on ? 3 : 4); i++) {
		ok = number(w[i], &v[i - 2]) && ok;
	}
	if (!ok && strcmp(w[1], "edge") != 0) {
		pcb_error(b, st->line, "a rule takes numbers");
	} else if (!strcmp(w[1], "clearance")) {
		b->clearance = v[0];
	} else if (!strcmp(w[1], "track")) {
		b->track = v[0];
	} else if (!strcmp(w[1], "via") && n == 4) {
		b->via_dia = v[0];
		b->via_drill = v[1];
	} else if (!strcmp(w[1], "viagap") && n == 3) {
		b->viagap = v[0];
	} else if (!strcmp(w[1], "maskweb") && n == 3) {
		b->maskweb = v[0];
	} else if (!strcmp(w[1], "drillgap") && n == 3) {
		b->drillgap = v[0];
	} else if (!strcmp(w[1], "holegap") && n == 3) {
		b->holegap = v[0];
	} else if (!strcmp(w[1], "ring") && n == 3) {
		b->ring = v[0];
	} else if (!strcmp(w[1], "viaring") && n == 3) {
		b->viaring = v[0];
	} else if (!strcmp(w[1], "drill") && n == 3) {
		b->drillmin = v[0];
	} else if (!strcmp(w[1], "unplated") && n == 3) {
		b->unplated = v[0];
	} else if (!strcmp(w[1], "planemargin") && n == 3) {
		b->planemargin = v[0];
	} else if (!strcmp(w[1], "railtrack") && n == 3) {
		b->railtrack = v[0];
	} else if (!strcmp(w[1], "decap") && n == 3) {
		b->decap = v[0];
	} else if (!strcmp(w[1], "probe") && n == 3) {
		b->probe = v[0];
	} else if (!strcmp(w[1], "refsize") && n == 3) {
		b->refsize = v[0];
		if (!(v[0] >= REF_MIN - EPS && v[0] <= REF_MAX + EPS)) {
			pcb_error(
				b, st->line,
				"rule refsize %s: a designator's size, %.1f to "
				"%.1f mm",
				w[2], REF_MIN, REF_MAX);
			b->refsize = REFSIZE;
		}
	} else if (!strcmp(w[1], "silkwidth") && n == 3) {
		b->silkwidth = v[0];
	} else if (!strcmp(w[1], "silktext") && n == 3) {
		b->silktext = v[0];
	} else if (!strcmp(w[1], "silkgap") && n == 3) {
		b->silkgap = v[0];
	} else if (!strcmp(w[1], "zonegap") && n == 3) {
		b->zonegap = v[0];
		b->zoneline = st->line;
	} else if (!strcmp(w[1], "thermalgap") && n == 3 && v[0] >= 0) {
		b->thermalgap = v[0];
	} else if (!strcmp(w[1], "spokewidth") && n == 3 && v[0] > 0) {
		b->spokewidth = v[0];
	} else if (!strcmp(w[1], "spokes") && n == 3 && v[0] >= 0 &&
		   v[0] <= PCB_SPOKES && v[0] == floor(v[0])) {
		b->spokes = (int)v[0];
	} else if (!strcmp(w[1], "fillwidth") && n == 3) {
		b->fillwidth = v[0];
		if (v[0] < 0) {
			pcb_error(b, st->line,
				  "rule fillwidth %s: a width, 0 or more",
				  w[2]);
			b->fillwidth = FILLWIDTH;
		}
	} else if (on) {
		keep_stmt(b, st);
	} else if (!strcmp(w[1], "edge") && number(w[2], &b->edge)) {
		rule_except(b, st);
	} else {
		pcb_error(
			b, st->line,
			"rule clearance|track|via|viagap|maskweb|drillgap|"
			"holegap|ring|viaring|drill|unplated|planemargin|railtrack|decap|probe|refsize|"
			"silkwidth|silktext|silkgap|zonegap|fillwidth|thermalgap|"
			"spokewidth|spokes|edge ... (rule zonegap D [on LAYER]; "
			"rule spokes 0 to 4)");
	}
}

// The class of the name, made if new, by index.
static size_t class_of(struct pcb *b, const char *name)
{
	size_t k = b->nclass;

	for (size_t i = 0; i < k; i++) {
		if (!strcmp(b->klass[i], name)) {
			return i;
		}
	}
	b->klass = (char **)pcb_grow((void *)b->klass, k, sizeof *b->klass);
	b->class_width = pcb_grow(b->class_width, k, sizeof *b->class_width);
	b->class_clear = pcb_grow(b->class_clear, k, sizeof *b->class_clear);
	b->class_line = pcb_grow(b->class_line, k, sizeof *b->class_line);
	b->klass[k] = pcb_strdup(name);
	b->class_width[k] = 0;
	b->class_clear[k] = 0;
	b->class_line[k] = 0;
	b->nclass++;
	return k;
}

// The statement class CLASS width W or class CLASS clearance D: the
// width of the tracks of the nets of a class, or the least gap from
// their copper to copper of other nets; each said once of a class.
static void st_class(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	double v = NAN;
	size_t k = 0;
	int width = 0;

	if (st->n != 4 ||
	    (!(width = !strcmp(w[2], "width")) &&
	     strcmp(w[2], "clearance") != 0) ||
	    !number(w[3], &v) || v <= 0) {
		pcb_error(b, st->line,
			  "class CLASS width W, or class CLASS clearance D");
		return;
	}
	k = class_of(b, w[1]);
	if ((width ? b->class_width : b->class_clear)[k] > 0) {
		pcb_error(b, st->line, "class %s %s again", w[1], w[2]);
		return;
	}
	if (width) {
		b->class_width[k] = v;
	} else {
		b->class_clear[k] = v;
		b->class_line[k] = st->line;
	}
}

// The statement netlist FILE, the file next to the source unless it is
// absolute.
static void st_netlist(struct pcb *b, const struct pcb_stmt *st,
		       struct pending *pd)
{
	const char *name = st->w[1];
	size_t room = strlen(b->file) + strlen(name) + 2;
	char *path = pcb_alloc(room);
	const char *slash = strrchr(b->file, '/');

	if (name[0] != '/' && slash) {
		(void)snprintf(path, room, "%.*s/%s", (int)(slash - b->file),
			       b->file, name);
	} else {
		(void)snprintf(path, room, "%s", name);
	}
	b->netline = st->line;
	read_netlist(b, path, st->line, pd);
	free(path);
}

// How closely the key of a footprint statement names part q: by its
// name (FP_BY_NAME), a group holding it (FP_BY_GROUP and the group's
// depth, the deeper the closer), its part number (FP_BY_MPN) or, with
// none, its type (FP_BY_TYPE); 0 if not at all.
enum { FP_BY_TYPE = 1, FP_BY_MPN, FP_BY_GROUP, FP_BY_NAME = 1 << 20 };
static size_t depth(const char *g);
static int of_group(const char *name, const char *group);
static int fp_rank(const struct pcb_part *q, const char *key)
{
	if (!strcmp(q->name, key)) {
		return FP_BY_NAME;
	}
	if (of_group(q->name, key)) {
		return FP_BY_GROUP + (int)depth(key);
	}
	if (q->mpn) {
		return strcmp(q->mpn, key) ? 0 : FP_BY_MPN;
	}
	return strcmp(q->type, key) ? 0 : FP_BY_TYPE;
}

// Whether two words are one but for case.
static int same_word(const char *a, const char *c)
{
	for (; *a && tolower((unsigned char)*a) == tolower((unsigned char)*c);
	     a++, c++) {
	}
	return !*a && !*c;
}

// Tells that no part is named by the key of a footprint statement: a
// fault if the key is a slip, the value of a part, its type after its
// maker, or its mpn or type but for case, with that part's names for
// it; else a note, as the key may name a part, group or mpn the
// schematic has not yet, or no longer.
static void fp_unknown(struct pcb *b, const struct pcb_stmt *st)
{
	const char *key = st->w[1];

	for (size_t i = 0; i < b->npart; i++) {
		const struct pcb_part *q = &b->part[i];
		const char *slash = strrchr(q->type, '/');

		if ((q->value && !strcmp(q->value, key)) ||
		    (slash && same_word(slash + 1, key)) ||
		    (q->mpn && same_word(q->mpn, key)) ||
		    (same_word(q->type, key) && strcmp(q->type, key) != 0)) {
			pcb_error(b, st->line,
				  "footprint %s: no part, group, mpn or type "
				  "of that name; %s (%s) is %s, of %s %s: "
				  "name it, its group or that",
				  key, q->name, pcb_ref(q),
				  q->value ? q->value : "of no value",
				  q->mpn ? "mpn" : "type",
				  q->mpn ? q->mpn : q->type);
			return;
		}
	}
	if (!b->mute) {
		(void)fflush(stdout);
		(void)fprintf(stderr,
			      "%s:%d: note: footprint %s: no part, group, mpn "
			      "or (of a part with no mpn) type of that name; "
			      "the statement gives no footprint\n",
			      b->file, st->line, key);
	}
}

// The statement footprint KEY NAME: the footprint of the part KEY
// names (fp_rank), unless a closer key names it too; of two as close,
// the later.
static void st_footprint(struct pcb *b, const struct pcb_stmt *st,
			 const struct fp_search *fs)
{
	char **w = st->w;
	struct fp *f = footprint(b, fs, w[2], st->line);
	int used = 0;

	for (size_t i = 0; i < b->npart; i++) {
		struct pcb_part *q = &b->part[i];
		int r = fp_rank(q, w[1]);

		if (r) {
			used = 1;
		}
		if (r && r >= q->fprank) {
			q->fp = f;
			q->given = f;
			q->fprank = r;
		}
	}
	for (size_t k = 0; used && f && k < f->npad; k++) {
		b->maskgrow = fmax(b->maskgrow, f->pad[k].mask - PCB_MASK_GROW);
	}
	for (size_t i = 0; i < b->noff; i++) {
		struct pcb_part *q = &b->off[i];
		int r = fp_rank(q, w[1]);

		if (r && r >= q->fprank) {
			q->given = f;
			q->fprank = r;
		}
	}
	if (!used) {
		fp_unknown(b, st);
	}
}

// Keeps a statement for the programs: a copy of its words.
static void keep_stmt(struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_stmt k = { NULL, st->n, st->line };

	k.w = (char **)pcb_alloc((size_t)st->n * sizeof *k.w);
	for (int i = 0; i < st->n; i++) {
		k.w[i] = pcb_strdup(st->w[i]);
	}
	b->stmt = pcb_grow(b->stmt, b->nstmt, sizeof *b->stmt);
	b->stmt[b->nstmt++] = k;
}

// row A B C... [GAP], or column: kept as place B row of A [GAP], place
// C row of B [GAP] and so on, on its line.
static void st_row(struct pcb *b, const struct pcb_stmt *st)
{
	char place[] = "place";
	char of[] = "of";
	double gap = 0;
	int n = st->n - (number(st->w[st->n - 1], &gap) ? 1 : 0);
	char *w[] = { place, NULL, st->w[0], of, NULL, st->w[st->n - 1] };
	struct pcb_stmt k = { w, PLACE_OF_WORDS + (n < st->n), st->line };

	if (n < 3) {
		pcb_error(b, st->line, "%s A B... [GAP]", st->w[0]);
	}
	for (int i = 2; i < n; i++) {
		w[1] = st->w[i];
		w[4] = st->w[i - 1];
		keep_stmt(b, &k);
	}
}

// The first words of the statements of pcb(5).
static const char *const keywords[] = {
	"netlist", "board", "cutout", "layer", "rule",	   "footprint",
	"block",   "fix",   "place",  "row",   "column",   "overlap",
	"width",   "class", "path",   "fork",  "pair",	   "pass",
	"via",	   "on",    "decap",  "hop",   "track",	   "area",
	"solid",   "anew",  "clear",  "probe", "unplaced", "ref",
	"text",	   "silk",  "note"
};

// The edit distance of a and c, the least insertions, deletions and
// changes of a letter that make one the other, up to KEY_NEAR + 1.
static size_t edits(const char *a, const char *c)
{
	size_t la = strlen(a);
	size_t lc = strlen(c);
	size_t row[KEY_LEN + 1];

	if (la > KEY_LEN || lc > KEY_LEN) {
		return KEY_NEAR + 1;
	}
	for (size_t j = 0; j <= lc; j++) {
		row[j] = j;
	}
	for (size_t i = 1; i <= la; i++) {
		size_t diag = row[0];

		row[0] = i;
		for (size_t j = 1; j <= lc; j++) {
			size_t up = row[j];
			size_t best = diag + (a[i - 1] != c[j - 1]);

			best = up + 1 < best ? up + 1 : best;
			best = row[j - 1] + 1 < best ? row[j - 1] + 1 : best;
			diag = up;
			row[j] = best;
		}
	}
	return row[lc];
}

// Faults a statement whose first word is no statement's of pcb(5),
// naming the nearest that is, if one is near.
static void unknown_word(struct pcb *b, const struct pcb_stmt *st)
{
	const char *near = NULL;
	size_t best = KEY_NEAR + 1;

	for (size_t i = 0; i < sizeof keywords / sizeof *keywords; i++) {
		size_t d = 0;

		if (!strcmp(st->w[0], keywords[i])) {
			return;
		}
		d = edits(st->w[0], keywords[i]);
		if (d < best) {
			best = d;
			near = keywords[i];
		}
	}
	if (near) {
		pcb_error(b, st->line, "%s: no statement; did you mean %s?",
			  st->w[0], near);
	} else {
		pcb_error(b, st->line, "%s: no statement", st->w[0]);
	}
}

// Reads one statement of the source that the reader itself carries out:
// the netlist, the board, layers, rules, footprints and widths.  The
// rest are kept for the programs, the footprints read from fs and the
// pins of the netlist pending in pd.
static void statement(struct pcb *b, const struct pcb_stmt *st,
		      const struct fp_search *fs, struct pending *pd)
{
	char **w = st->w;
	int n = st->n;

	unknown_word(b, st);
	if (!strcmp(w[0], "board") && n == RECT_WORDS &&
	    !strcmp(w[1], "rect")) {
		st_board(b, st);
	} else if (!strcmp(w[0], "cutout") &&
		   (n == RECT_WORDS || n == ROUND_WORDS) &&
		   !strcmp(w[1], "rect")) {
		st_cutout(b, st);
	} else if (!strcmp(w[0], "layer") && n >= 3) {
		st_layer(b, st);
	} else if (!strcmp(w[0], "area")) {
		st_area(b, st);
	} else if (!strcmp(w[0], "rule") && n >= 3) {
		st_rule(b, st);
	} else if (!strcmp(w[0], "class")) {
		st_class(b, st);
	} else if (!strcmp(w[0], "netlist") && n == 2) {
		st_netlist(b, st, pd);
	} else if (!strcmp(w[0], "footprint") && n == 3) {
		st_footprint(b, st, fs);
	} else if (!strcmp(w[0], "note")) {
		return;
	} else if (!strcmp(w[0], "row") || !strcmp(w[0], "column")) {
		st_row(b, st);
	} else if (!strcmp(w[0], "text") && !text_ok(st)) {
		pcb_error(b, st->line,
			  "text TEXT at X Y [size H] [of PART] [bottom]");
	} else if (!strcmp(w[0], "silk") && !silk_words(st, NULL, NULL, NULL)) {
		pcb_error(b, st->line,
			  "silk W X Y X Y... [of PART] [bottom]: W over 0, "
			  "two points or more");
	} else if (!strcmp(w[0], "ref") && !ref_words(w, n)) {
		pcb_error(
			b, st->line,
			"ref PART|GROUP [above|below|left|right "
			"[start|middle|end] [rot 90] [size 0.5 to 2.0]] "
			"[top|bottom], ref PART|GROUP off, or ref PART at DX "
			"DY [rot 0|90|180|270] [size H] of PART [top|bottom]");
	} else {
		keep_stmt(b, st);
	}
}

// The record part NAME REF X Y ROT SIDE [BY...] of the layout: where the
// part was placed.
static void layout_part(struct pcb *b, const struct pcb_stmt *r)
{
	char **w = r->w;
	int n = r->n;
	double v[3] = { NAN, NAN, NAN };
	long q = 0;

	// The designator (w[2]) is for the reader; the name keys.
	if (!numbers(w + LAYOUT_X, 3, v)) {
		return;
	}
	q = part_named(b, w[1]);
	if (q < 0 || !b->part[q].fp) {
		return; // Stale: told by pcbcheck.
	}
	b->part[q].x = v[0];
	b->part[q].y = v[1];
	b->part[q].rot = (int)v[2];
	b->part[q].bottom = !strcmp(w[LAYOUT_SIDE], "bottom");
	b->part[q].placed = 1;
	b->part[q].by = n > PART_WORDS ?
				pcb_words(w + PART_WORDS, n - PART_WORDS) :
				pcb_strdup("");
}

// The record pad NET PART.PIN REF X Y W H LAYER of the layout, the REF
// left out.
static void layout_pad(struct pcb *b, const struct pcb_stmt *r)
{
	char **w = r->w;
	long k = net_named(b, w[1]);

	if (k >= 0) {
		char *t[PAD_WORDS];

		// The pad, then its center, size and layer.
		t[0] = w[2];
		for (int i = 1; i < PAD_WORDS; i++) {
			t[i] = w[3 + i];
		}

		b->netpad[k] = (char **)pcb_grow((void *)b->netpad[k],
						 b->nnetpad[k],
						 sizeof *b->netpad[k]);
		b->netpad[k][b->nnetpad[k]++] = pcb_words(t, PAD_WORDS);
	}
}

// The record track NET LAYER W X Y X Y... of the layout, of the connection
// link (or -1).
static void layout_track(struct pcb *b, const struct pcb_stmt *r, int link)
{
	char **w = r->w;
	struct pcb_track t;
	long k = net_named(b, w[1]);
	double v = NAN;

	if (k < 0 || pcb_layer(b, w[2]) < 0 || !number(w[3], &v)) {
		return;
	}
	t.net = (int)k;
	t.link = link >= 0 && b->link[link].net == k ? link : -1;
	t.layer = pcb_layer(b, w[2]);
	t.w = v;
	t.n = (size_t)(r->n - 4) / 2;
	t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
	for (size_t i = 0; i < 2 * t.n; i++) {
		t.xy[i] = strtod(w[4 + i], NULL);
	}
	b->track_ = pcb_grow(b->track_, b->ntrack, sizeof *b->track_);
	b->track_[b->ntrack++] = t;
}

// The record via NET X Y DIA DRILL of the layout, of the connection link
// (or -1).
static void layout_via(struct pcb *b, const struct pcb_stmt *r, int link)
{
	char **w = r->w;
	struct pcb_via vi;
	long k = net_named(b, w[1]);

	if (k < 0) {
		return;
	}
	vi.net = (int)k;
	vi.link = link >= 0 && b->link[link].net == k ? link : -1;
	vi.x = strtod(w[VIA_X], NULL);
	vi.y = strtod(w[VIA_X + 1], NULL);
	vi.dia = strtod(w[VIA_X + 2], NULL);
	vi.drill = strtod(w[VIA_X + 3], NULL);
	b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
	b->via[b->nvia++] = vi;
}

// The record link NET PAD PAD|via|plane W [at X Y] of the layout, W read
// as width; returns the connection, or -1.
static int layout_link(struct pcb *b, const struct pcb_stmt *r, double width)
{
	char **w = r->w;
	long k = net_named(b, w[1]);
	int l = -1;
	double at[2] = { 0, 0 };

	if (k < 0) {
		return -1;
	}
	if (r->n == TEE_WORDS && (strcmp(w[LINK_WORDS], "at") != 0 ||
				  !number(w[LINK_WORDS + 1], &at[0]) ||
				  !number(w[LINK_WORDS + 2], &at[1]))) {
		return -1;
	}
	l = pcb_add_link(b, (int)k, w[2], w[3], width);
	if (r->n == TEE_WORDS) {
		b->link[l].tee = 1;
		b->link[l].at.x = at[0];
		b->link[l].at.y = at[1];
	}
	return l;
}

// Reads the record r of the layout; returns the connection the copper
// that follows is of, link before it.
static int layout_record(struct pcb *b, const struct pcb_stmt *r, int link)
{
	char **w = r->w;
	int n = r->n;
	double v = NAN;

	if (!strcmp(w[0], "part") && n >= PART_WORDS) {
		layout_part(b, r);
	} else if (!strcmp(w[0], "net") && n >= 3 && !strcmp(w[2], "by")) {
		long k = net_named(b, w[1]);

		if (k >= 0) {
			b->netby[k] = pcb_words(w + 3, n - 3);
		}
		return -1;
	} else if (!strcmp(w[0], "link") &&
		   (n == LINK_WORDS || n == TEE_WORDS) && number(w[4], &v)) {
		return layout_link(b, r, v);
	} else if (!strcmp(w[0], "pad") && n == PAD_WORDS + 3) {
		layout_pad(b, r);
	} else if (!strcmp(w[0], "track") && n >= TRACK_WORDS &&
		   (n - 4) % 2 == 0) {
		layout_track(b, r, link);
	} else if (!strcmp(w[0], "via") && n == VIA_WORDS) {
		layout_via(b, r, link);
	}
	return link;
}

// Reads the layout: parts where they were placed, and copper.
static void read_lock(struct pcb *b, FILE *f)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	int ln = 0;
	int link = -1; // The connection the copper read is of.

	while (fgets(buf, LINE, f)) {
		struct pcb_stmt r = { w, split(buf, w), 0 };

		ln++;
		r.line = ln;
		if (r.n) {
			link = layout_record(b, &r, link);
		}
	}
	free(buf);
	free((void *)w);
}

// The store of the section of a name, made if new.
static size_t store_of(struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->nsec; i++) {
		if (!strcmp(b->sec_name[i], name)) {
			return i;
		}
	}
	b->sec_name = (char **)pcb_grow((void *)b->sec_name, b->nsec,
					sizeof *b->sec_name);
	b->sec_text = (char **)pcb_grow((void *)b->sec_text, b->nsec,
					sizeof *b->sec_text);
	b->sec_name[b->nsec] = pcb_strdup(name);
	b->sec_text[b->nsec] = pcb_strdup("");
	return b->nsec++;
}

// Splits the layout into its sections: the group's (the board's, "",
// for none) goes to the stream returned, the rest to the stores.
static FILE *sections(struct pcb *b, FILE *layout, const char *group)
{
	static const char head[] = "# layout of ";
	static const char old[] = "# lock of "; // As it was named before.
	char *line = pcb_alloc(LINE);
	char name[NAME_LEN] = "";
	FILE *mine = tmpfile();

	if (!mine) {
		pcb_die("cannot write a temporary file");
	}
	while (fgets(line, LINE, layout)) {
		size_t k = 0;
		size_t room = 0;
		char *t = NULL;

		if (sscanf(line, "group %1023s", name) == 1 ||
		    !strncmp(line, head, sizeof(head) - 1) ||
		    !strncmp(line, old, sizeof(old) - 1)) {
			continue; // A section begins; the header is written anew.
		}
		if (!strcmp(name, group ? group : "")) {
			(void)fputs(line, mine);
			continue;
		}
		k = store_of(b, name);
		room = strlen(b->sec_text[k]) + strlen(line) + 1;
		t = pcb_alloc(room);
		(void)snprintf(t, room, "%s%s", b->sec_text[k], line);
		free(b->sec_text[k]);
		b->sec_text[k] = t;
	}
	free(line);
	if (!stream_rewind(mine)) {
		pcb_die("cannot write a temporary file");
	}
	return mine;
}

// The depth of a group: its dots.
static size_t depth(const char *g)
{
	size_t n = 0;

	for (; *g; g++) {
		n += *g == '.';
	}
	return n;
}

// Whether a name is of a group: GROUP.REST.
static int of_group(const char *name, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(name, group, n) && name[n] == '.';
}

// A name of the source in the copy: the copy's group for the source's,
// GROUP.REST of the copy for GROUP.REST of the source; any other name
// as it is.
static char *moved(const struct pcb_copy *cp, const char *w)
{
	char *s = NULL;
	size_t room = 0;

	if (strcmp(w, cp->src) != 0 && !of_group(w, cp->src)) {
		return pcb_strdup(w);
	}
	room = strlen(cp->group) + strlen(w) + 1;
	s = pcb_alloc(room);
	(void)snprintf(s, room, "%s%s", cp->group, w + strlen(cp->src));
	return s;
}

// A word of the source in the copy: a net of the source, the copy's
// net; else as moved.
static char *in_copy(const struct pcb *b, const struct pcb_copy *cp,
		     const char *w)
{
	long k = net_named(b, w);

	if (k >= 0 && cp->net[k] >= 0) {
		return pcb_strdup(b->net[cp->net[k]].name);
	}
	return moved(cp, w);
}

// The name of the net of pad p of part q, "-" for none.
static const char *net_word(const struct pcb *b, size_t q, size_t p)
{
	int n = pcb_net_of(b, q, p);

	return n >= 0 ? b->net[n].name : "-";
}

// A check of the groups of a copy cp of board b: the map back from the
// nets of the copy to the source's, and the fault found ("" for none).
struct alike {
	struct pcb *b;
	struct pcb_copy *cp;
	long *back;
	char why[WHY_LEN];
};

// The fault of the groups of the copy themselves, if any, to why: one
// holds the other, the source is or holds a copy, is no block, or is
// shallower.
static void groups_fault(struct alike *al)
{
	const struct pcb *b = al->b;
	const char *c = al->cp->group;
	const char *s = al->cp->src;
	int block = 0;
	int held = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		block = block ||
			(!strcmp(b->stmt[i].w[0], "block") &&
			 b->stmt[i].n == 2 && !strcmp(b->stmt[i].w[1], s));
	}
	for (size_t i = 0; i < b->ncopy; i++) {
		held = held || !strcmp(b->copy[i].group, s) ||
		       of_group(b->copy[i].group, s);
	}
	if (!strcmp(c, s) || of_group(c, s) || of_group(s, c)) {
		(void)snprintf(al->why, sizeof al->why,
			       "the one holds the other");
	} else if (held) {
		(void)snprintf(al->why, sizeof al->why,
			       "%s is or holds a copy; copy a block that is "
			       "none",
			       s);
	} else if (!block) {
		(void)snprintf(al->why, sizeof al->why, "%s is no block", s);
	} else if (depth(s) < depth(c)) {
		(void)snprintf(al->why, sizeof al->why,
			       "%s is shallower than %s, so laid out after it",
			       s, c);
	}
}

// Maps the nets of the pads of part tw[0] of the source to those of its
// twin tw[1] of the copy, or tells to why where they differ.
static int leaves(const struct pcb *b, int n, const char *group)
{
	for (size_t j = 0; n >= 0 && j < b->net[n].nend; j++) {
		if (!of_group(b->part[b->net[n].end[j].part].name, group)) {
			return 1;
		}
	}
	return 0;
}

static void twin_nets(struct alike *al, const size_t tw[2])
{
	const struct pcb *b = al->b;
	long *net = al->cp->net;
	const struct fp *f = b->part[tw[0]].fp;

	for (size_t p = 0; !*al->why && f && p < f->npad; p++) {
		int ns = pcb_net_of(b, tw[0], p);
		int nc = pcb_net_of(b, tw[1], p);
		// A net that leaves both blocks is matched pad for pad: the
		// copy's may be another net than the source's, the first pad's
		// naming it in the statements.
		int out = leaves(b, ns, al->cp->src) &&
			  leaves(b, nc, al->cp->group);

		if ((ns < 0) != (nc < 0) ||
		    (ns >= 0 && !out &&
		     ((net[ns] >= 0 && net[ns] != nc) ||
		      (al->back[nc] >= 0 && al->back[nc] != ns)))) {
			char *ks = pcb_pad_key(b, tw[0], p);
			char *kc = pcb_pad_key(b, tw[1], p);

			(void)snprintf(al->why, sizeof al->why,
				       "not of the same nets (%s on %s, %s "
				       "on %s)",
				       ks, net_word(b, tw[0], p), kc,
				       net_word(b, tw[1], p));
			free(ks);
			free(kc);
		} else if (ns >= 0 && net[ns] < 0) {
			net[ns] = nc;
			al->back[nc] = al->back[nc] < 0 ? ns : al->back[nc];
		}
	}
}

// Checks part i, of either group of the copy, against its twin in the
// other: there, of the same footprint, and of the source, its pads on
// nets that go with the twin's.
static void part_twin(struct alike *al, size_t i)
{
	const struct pcb *b = al->b;
	const char *c = al->cp->group;
	const char *s = al->cp->src;
	const char *name = b->part[i].name;
	int mine = of_group(name, c);
	size_t room = strlen(name) + strlen(c) + strlen(s);
	char *o = NULL;
	long j = 0;

	if (!mine && !of_group(name, s)) {
		return;
	}
	o = pcb_alloc(room);
	(void)snprintf(o, room, "%s%s", mine ? s : c,
		       name + strlen(mine ? c : s));
	j = part_named(b, o);
	if (j < 0 || b->part[j].fp != b->part[i].fp) {
		(void)snprintf(al->why, sizeof al->why,
			       "not of the same parts (%s %s %s)", name,
			       j < 0 ? "and no" : "of another footprint than",
			       o);
	}
	free(o);
	if (!*al->why && !mine) {
		const size_t tw[2] = { i, (size_t)j };

		twin_nets(al, tw);
	}
}

// Whether the two groups of a copy are of the same parts (by name past
// the group, of one footprint) and nets, pad for pad, making the map of
// the nets; the fault, if any, told if tell is set.
static int copy_alike(struct pcb *b, struct pcb_copy *cp, int tell)
{
	struct alike al;

	al.b = b;
	al.cp = cp;
	al.back = pcb_alloc((b->nnet + 1) * sizeof *al.back);
	al.why[0] = 0;
	free(cp->net);
	cp->net = pcb_alloc((b->nnet + 1) * sizeof *cp->net);
	for (size_t k = 0; k < b->nnet; k++) {
		cp->net[k] = al.back[k] = -1;
	}
	groups_fault(&al);
	for (size_t i = 0; !*al.why && i < b->npart; i++) {
		part_twin(&al, i);
	}
	if (*al.why && tell) {
		pcb_error(b, cp->line, "block %s as %s: %s", cp->group, cp->src,
			  al.why);
	}
	free(al.back);
	return !*al.why;
}

// Whether statement st of the source is the copy's too, renamed: a
// block statement of a group in the source; a place statement of a
// part or group of the source against one of it; a ref, width, path,
// fork, pair, pass, clear, via, on, area, hop, track, overlap or probe
// statement naming a part, pin or net of the source (a net the copy has another
// of) and no part or pin outside it.
static int copied(const struct pcb *b, const struct pcb_copy *cp,
		  const struct pcb_stmt *st)
{
	const char *k = st->w[0];
	int in = 0;

	if (!strcmp(k, "block")) {
		return st->n == 2 && of_group(st->w[1], cp->src);
	}
	if (!strcmp(k, "place")) {
		const char *to = st->n >= PLACE_OF_WORDS ? st->w[4] : "";

		if (st->n < 4 || !of_group(st->w[1], cp->src)) {
			return 0;
		}
		if (!strcmp(st->w[2], "near")) {
			to = st->w[3];
		} else if (!strcmp(st->w[2], "at")) {
			to = st->w[st->n - 1];
		}
		return of_group(to, cp->src);
	}
	if (strcmp(k, "ref") != 0 && strcmp(k, "width") != 0 &&
	    strcmp(k, "path") != 0 && strcmp(k, "fork") != 0 &&
	    strcmp(k, "pair") != 0 && strcmp(k, "pass") != 0 &&
	    strcmp(k, "clear") != 0 && strcmp(k, "via") != 0 &&
	    strcmp(k, "on") != 0 && strcmp(k, "area") != 0 &&
	    strcmp(k, "hop") != 0 && strcmp(k, "track") != 0 &&
	    strcmp(k, "overlap") != 0 && strcmp(k, "probe") != 0) {
		return 0;
	}
	for (int i = 1; i < st->n; i++) {
		long n = net_named(b, st->w[i]);
		struct pcb_end at = { 0, 0 };

		if (of_group(st->w[i], cp->src) || !strcmp(st->w[i], cp->src) ||
		    (n >= 0 && cp->net[n] >= 0 && cp->net[n] != n)) {
			in = 1;
		} else if (part_named(b, st->w[i]) >= 0 ||
			   pcb_pin(b, st->w[i], &at)) {
			return 0;
		}
	}
	return in;
}

// Whether two statements place the same thing (place or fix), or its
// designator (ref), or make the same block.
static int same_place(const struct pcb_stmt *a, const struct pcb_stmt *o)
{
	int pa = !strcmp(a->w[0], "place") || !strcmp(a->w[0], "fix");
	int po = !strcmp(o->w[0], "place") || !strcmp(o->w[0], "fix");

	int same = 0;

	if (pa) {
		same = po;
	} else {
		same = (!strcmp(a->w[0], "ref") || !strcmp(a->w[0], "block")) &&
		       !strcmp(a->w[0], o->w[0]);
	}
	return a->n >= 2 && o->n >= 2 && !strcmp(a->w[1], o->w[1]) && same;
}

// Reads the copies (block GROUP as GROUP), each its statement made
// block GROUP; then gives each copy of the same parts and nets as its
// source the source's statements, renamed, on the copy's line, each in
// place of the copy's own statement placing the same (a fault).
static void read_copies(struct pcb *b)
{
	size_t n0 = b->nstmt;

	b->nown = n0;
	for (size_t i = 0; i < n0; i++) {
		struct pcb_stmt *st = &b->stmt[i];
		struct pcb_copy cp;

		if (strcmp(st->w[0], "block") != 0 || st->n != 4 ||
		    strcmp(st->w[2], "as") != 0) {
			continue;
		}
		memset(&cp, 0, sizeof cp);
		cp.group = pcb_strdup(st->w[1]);
		cp.src = st->w[3];
		cp.line = st->line;
		free(st->w[2]);
		st->n = 2;
		b->copy = pcb_grow(b->copy, b->ncopy, sizeof *b->copy);
		b->copy[b->ncopy++] = cp;
	}
	for (size_t c = 0; c < b->ncopy; c++) {
		struct pcb_copy *cp = &b->copy[c];

		cp->ok = copy_alike(b, cp, 0);
		for (size_t i = 0; cp->ok && i < n0; i++) {
			struct pcb_stmt st;
			size_t u = 0;

			if (!copied(b, cp, &b->stmt[i])) {
				continue;
			}
			st.n = b->stmt[i].n;
			st.line = cp->line;
			st.w = (char **)pcb_alloc((size_t)st.n * sizeof *st.w);
			for (int j = 0; j < st.n; j++) {
				st.w[j] = in_copy(b, cp, b->stmt[i].w[j]);
			}
			while (u < n0 && !same_place(&b->stmt[u], &st)) {
				u++;
			}
			if (u < n0) {
				cp->dup = pcb_grow(cp->dup, cp->ndup,
						   sizeof *cp->dup);
				cp->dup_line = pcb_grow(cp->dup_line, cp->ndup,
							sizeof *cp->dup_line);
				cp->dup[cp->ndup] = u;
				cp->dup_line[cp->ndup++] = b->stmt[u].line;
				for (int j = 0; j < b->stmt[u].n; j++) {
					free(b->stmt[u].w[j]);
				}
				free((void *)b->stmt[u].w);
				b->stmt[u] = st;
				continue;
			}
			b->stmt = pcb_grow(b->stmt, b->nstmt, sizeof *b->stmt);
			b->stmt[b->nstmt++] = st;
		}
	}
}

void pcb_strip(double box[4], int way)
{
	box[(way + 2) % 4] = box[way];
	box[way] = way < 2 ? -OUT : OUT;
}

static int thing_box(const struct pcb *b, const char *thing, double box[4]);

// Whether thing is a pin of a part the layout does not place yet.
static int pin_unplaced(const struct pcb *b, const char *thing)
{
	struct pcb_end at = { 0, 0 };

	return part_named(b, thing) < 0 && pcb_pin(b, thing, &at) &&
	       !b->part[at.part].placed;
}

// The box of the thing of a pass statement at its word *i, cutout [N]
// (a group alone knows none), a part, a group or a pin, into box (the
// box of nothing, if it is not here), *i moved past it.  Returns 0 if
// it names none.
static int pass_box(const struct pcb *b, const struct pcb_stmt *st, int *i,
		    double box[4])
{
	const char *w = st->w[(*i)++];
	long k = 1;

	box[0] = box[1] = FAR;
	box[2] = box[3] = -FAR;
	if (strcmp(w, "cutout") != 0) {
		return thing_box(b, w, box);
	}
	if (*i < st->n && strcmp(st->w[*i], "to") != 0) {
		k = strtol(st->w[(*i)++], NULL, DECIMAL);
	}
	if (k < 1 || (size_t)k > b->ncut) {
		return 0;
	}
	if (!b->group || b->onboard) {
		memcpy(box, b->cut[k - 1], 4 * sizeof *box);
	}
	return 1;
}

// Of a pass of the closed box c, on the way, whose thing is a pin of all
// pads on c's net: sets c's own and way, and its mid, the farthest the
// centers of the pin's pads reach the way opposite the way.
static void own_pin(const struct pcb *b, const char *thing,
		    struct pcb_closed *c, int way)
{
	struct pcb_end at = { 0, 0 };
	const struct fp *f = NULL;
	int ax = way % 2;
	double mid = way < 2 ? FAR : -FAR;

	if (part_named(b, thing) >= 0 || !pcb_pin(b, thing, &at) ||
	    !b->part[at.part].placed) {
		return;
	}
	f = b->part[at.part].fp;
	for (size_t k = 0; k < f->npad; k++) {
		struct pcb_spot s;

		if (strcmp(f->pad[k].name, f->pad[at.pad].name) != 0) {
			continue;
		}
		if (pcb_net_of(b, at.part, k) != c->net) {
			return;
		}
		pcb_spot(b, &b->part[at.part], k, &s);
		mid = way < 2 ? fmin(mid, ax ? s.y : s.x) :
				fmax(mid, ax ? s.y : s.x);
	}
	c->own = 1;
	c->way = way;
	c->mid = mid;
}

void pcb_closed_box(const struct pcb_closed *c, double r, double box[4])
{
	memcpy(box, c->box, 4 * sizeof *box);
	if (c->own) {
		int near = (c->way + 2) % 4;

		box[near] = c->way < 2 ? fmin(box[near], c->mid - r) :
					 fmax(box[near], c->mid + r);
	}
}

// The statement pass NET WAY of THING [to THING2]: closes to the net
// the strip from the box of THING out, the way opposite WAY, to the
// edge, or to the near side of THING2's box.  Returns 0 if it names no
// net, way or thing, -1 if THING2 does not lie that way of THING.
static int st_pass(struct pcb *b, const struct pcb_stmt *st)
{
	static const char *const ways[] = { "right", "up", "left", "down" };
	struct pcb_closed c = { { 0 }, -1, st->line, NULL, 0, -1, 0, 0, 0 };
	double to[4];
	int way = 0;
	int i = PASS_WORDS - 1;
	int far = 0;

	if (st->n < PASS_WORDS || strcmp(st->w[3], "of") != 0) {
		return 0;
	}
	c.net = (int)net_named(b, st->w[1]);
	while (way < 4 && strcmp(st->w[2], ways[way]) != 0) {
		way++;
	}
	if (c.net < 0 || way == 4 || !pass_box(b, st, &i, c.box)) {
		return 0;
	}
	if (i < st->n) {
		i++;
		if (strcmp(st->w[i - 1], "to") != 0 || i >= st->n ||
		    !pass_box(b, st, &i, to) || i < st->n) {
			return 0;
		}
		far = 1;
	}
	if (c.box[2] < c.box[0] || (far && to[2] < to[0])) {
		return 1;
	}
	if (far && (way < 2 ? to[(way + 2) % 4] > c.box[way] + EPS :
			      to[(way + 2) % 4] < c.box[way] - EPS)) {
		return -1;
	}
	own_pin(b, st->w[PASS_WORDS - 1], &c, way);
	pcb_strip(c.box, way);
	if (far) {
		c.box[way] = to[(way + 2) % 4];
	}
	c.by = pcb_words(st->w, st->n);
	b->closed = pcb_grow(b->closed, b->nclosed, sizeof *b->closed);
	b->closed[b->nclosed++] = c;
	return 1;
}

// The statement clear PART|GROUP: closes the courtyard of the part, or
// of each part of the group, on the layer of its side, to the nets with
// no pad on it.  Returns 0 if it names no part.
static int st_clear(struct pcb *b, const struct pcb_stmt *st)
{
	int any = 0;

	for (size_t q = 0; st->n == 2 && q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		struct pcb_closed c = {
			{ 0 }, -1, st->line, NULL, q, 0, 0, 0, 0
		};

		if (strcmp(p->name, st->w[1]) != 0 &&
		    !of_group(p->name, st->w[1])) {
			continue;
		}
		any = 1;
		if (p->placed && p->fp) {
			c.layer = p->bottom ? (int)b->nlayer - 1 : 0;
			pcb_court(p, c.box);
			c.by = pcb_words(st->w, st->n);
			b->closed = pcb_grow(b->closed, b->nclosed,
					     sizeof *b->closed);
			b->closed[b->nclosed++] = c;
		}
	}
	return any;
}

// Tells the fault of pass NET WAY of THING to THING2 whose THING2 does
// not lie on the side of THING its strip runs to.
static void pass_wrong(struct pcb *b, const struct pcb_stmt *st)
{
	static const char *const beside[] = { "left of", "below", "right of",
					      "above" };
	static const char *const ways[] = { "right", "up", "left", "down" };
	int way = 0;
	int to = PASS_WORDS;
	char *two = NULL;

	while (strcmp(st->w[2], ways[way]) != 0) {
		way++;
	}
	while (strcmp(st->w[to], "to") != 0) {
		to++;
	}
	two = pcb_words(st->w + to + 1, st->n - to - 1);
	pcb_error(b, st->line,
		  "%s does not lie %s %s, where the strip the statement "
		  "closes runs; name a thing on that side",
		  two, beside[way], st->w[4]);
	free(two);
}

// Adds r to the n rule areas *a, of the polygon xy of m corners.
static void add_rulearea(struct pcb_rulearea **a, size_t *n,
			 struct pcb_rulearea r, const double *xy, size_t m)
{
	r.xy = pcb_alloc(2 * m * sizeof *r.xy);
	memcpy(r.xy, xy, 2 * m * sizeof *r.xy);
	r.n = m;
	r.box[0] = r.box[1] = FAR;
	r.box[2] = r.box[3] = -FAR;
	for (size_t k = 0; k < m; k++) {
		r.box[0] = fmin(r.box[0], xy[2 * k]);
		r.box[1] = fmin(r.box[1], xy[(2 * k) + 1]);
		r.box[2] = fmax(r.box[2], xy[2 * k]);
		r.box[3] = fmax(r.box[3], xy[(2 * k) + 1]);
	}
	*a = pcb_grow(*a, *n, sizeof **a);
	(*a)[(*n)++] = r;
}

// Adds to the n rule areas *a those of the keepout records of the
// footprints of the parts placed.
static void fp_ruleareas(const struct pcb *b, struct pcb_rulearea **a,
			 size_t *n)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->nkeep;
		     k++) {
			const struct fp_keep *fk = &p->fp->keep[k];
			struct pcb_rulearea r;
			int own = p->bottom ? (int)b->nlayer - 1 : 0;
			double *xy = pcb_alloc(2 * fk->n * sizeof *xy);

			memset(&r, 0, sizeof r);
			r.forbid = fk->forbid;
			r.layer = fk->side == 0 ? -1 :
				  fk->side == 1 ? own :
						  (int)b->nlayer - 1 - own;
			r.part = q;
			r.fp = p->fp;
			r.line = fk->line;
			for (size_t j = 0; j < fk->n; j++) {
				struct pcb_pt at =
					fp_at(p, (struct pcb_pt){
							 fk->xy[2 * j],
							 fk->xy[(2 * j) + 1] });

				xy[2 * j] = p->x + at.x;
				xy[(2 * j) + 1] = p->y + at.y;
			}
			add_rulearea(a, n, r, xy, fk->n);
			free(xy);
		}
	}
}

// Frees the n rule areas a.
static void free_ruleareas(struct pcb_rulearea *a, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(a[i].xy);
	}
	free(a);
}

// The rule areas of b, as pcb_closed makes them, into *a; returns how
// many.
static size_t make_ruleareas(const struct pcb *b, struct pcb_rulearea **a)
{
	size_t n = 0;

	*a = NULL;
	fp_ruleareas(b, a, &n);
	return n;
}

// Whether (x, y) lies inside the polygon xy of n corners.
static int in_poly(const double *xy, size_t n, double x, double y)
{
	int in = 0;

	for (size_t i = 0, j = n - 1; i < n; j = i++) {
		const double *u = &xy[2 * i];
		const double *v = &xy[2 * j];

		if ((u[1] > y) != (v[1] > y) &&
		    x < ((v[0] - u[0]) * (y - u[1]) / (v[1] - u[1])) + u[0]) {
			in = !in;
		}
	}
	return in;
}

// The distance from the segment s (x0 y0 x1 y1) to the polygon xy of n
// corners, 0 where it is inside or crosses it; its point nearest goes
// to at.
static double poly_seg_dist(const double *xy, size_t n, const double s[4],
			    double at[2])
{
	double best = HUGE_VAL;
	double p[2];

	for (int e = 0; e < 2; e++) {
		if (in_poly(xy, n, s[2 * e], s[(2 * e) + 1])) {
			at[0] = s[2 * e];
			at[1] = s[(2 * e) + 1];
			return 0;
		}
	}
	for (size_t i = 0; i < n; i++) {
		const double *u = &xy[2 * i];
		const double *v = &xy[2 * ((i + 1) % n)];
		double d = seg_near(u[0], u[1], s, s + 2, p);

		if (crosses(s, s + 2, u, v)) {
			(void)seg_near((u[0] + v[0]) / 2, (u[1] + v[1]) / 2, s,
				       s + 2, at);
			return 0;
		}
		if (d < best) {
			best = d;
			memcpy(at, p, sizeof p);
		}
		for (int e = 0; e < 2; e++) {
			d = seg_near(s[2 * e], s[(2 * e) + 1], u, v, p);
			if (d < best) {
				best = d;
				at[0] = s[2 * e];
				at[1] = s[(2 * e) + 1];
			}
		}
	}
	return best;
}

// Clips the segment s (x0 y0 x1 y1) to the box c, into t; returns 0 if
// none of it lies in it.
static int clip_seg(const double s[4], const double c[4], double t[4])
{
	double lo = 0;
	double hi = 1;
	const double d[2] = { s[2] - s[0], s[3] - s[1] };

	for (int k = 0; k < 2; k++) {
		if (fabs(d[k]) < EPS) {
			if (s[k] < c[k] || s[k] > c[k + 2]) {
				return 0;
			}
			continue;
		}
		double a = (c[k] - s[k]) / d[k];
		double z = (c[k + 2] - s[k]) / d[k];

		lo = fmax(lo, fmin(a, z));
		hi = fmin(hi, fmax(a, z));
	}
	if (lo > hi) {
		return 0;
	}
	t[0] = s[0] + (lo * d[0]);
	t[1] = s[1] + (lo * d[1]);
	t[2] = s[0] + (hi * d[0]);
	t[3] = s[1] + (hi * d[1]);
	return 1;
}

// The way in to pad e of a track on layer l, r from its middle to its
// edge, through rule area a, into c: the strip, as wide as the pad,
// from the pad's far side straight out of a by the side of a's box
// nearest the pad's center (of sides as near, the first of right, up,
// left, down).  Returns 0 if the pad is not on l, or a's box grown by
// r holds none of it.
static int way_box(const struct pcb *b, const struct pcb_rulearea *a,
		   struct pcb_end e, int l, double r, double c[4])
{
	struct pcb_spot sp;
	double d[4];
	int way = 0;

	if (!b->part[e.part].placed || !b->part[e.part].fp) {
		return 0;
	}
	pcb_spot(b, &b->part[e.part], e.pad, &sp);
	c[0] = sp.x - (sp.w / 2);
	c[1] = sp.y - (sp.h / 2);
	c[2] = sp.x + (sp.w / 2);
	c[3] = sp.y + (sp.h / 2);
	if ((sp.layer >= 0 && sp.layer != l) || c[0] > a->box[2] + r ||
	    c[2] < a->box[0] - r || c[1] > a->box[3] + r ||
	    c[3] < a->box[1] - r) {
		return 0;
	}
	d[0] = a->box[2] - sp.x;
	d[1] = a->box[3] - sp.y;
	d[2] = sp.x - a->box[0];
	d[3] = sp.y - a->box[1];
	for (int k = 1; k < 4; k++) {
		way = d[k] < d[way] ? k : way;
	}
	c[way < 2 ? way + 2 : way - 2] = way < 2 ? OUT : -OUT;
	return 1;
}

size_t pcb_rulearea_ways(const struct pcb *b, const struct pcb_rulearea *a,
			 int n, int l, double r, double **c)
{
	size_t m = 0;

	*c = NULL;
	for (size_t j = 0; n >= 0 && j < b->net[n].nend; j++) {
		double w[4];

		if (way_box(b, a, b->net[n].end[j], l, r, w)) {
			*c = pcb_grow(*c, m, 4 * sizeof **c);
			memcpy(*c + (4 * m++), w, sizeof w);
		}
	}
	return m;
}

double pcb_rulearea_dist(const struct pcb_rulearea *a, const double s[4],
			 double at[2])
{
	return poly_seg_dist(a->xy, a->n, s, at);
}

// Whether the segment s of a track of net n on layer l, r from its
// middle to its edge, is the net's way into rule area a to its own pad
// (way_box): the part of it within r of a's box lies in that way.
static int way_in(const struct pcb *b, const struct pcb_rulearea *a, int n,
		  int l, const double s[4], double r)
{
	const double g[4] = { a->box[0] - r, a->box[1] - r, a->box[2] + r,
			      a->box[3] + r };
	double t[4];

	if (n < 0 || !clip_seg(s, g, t)) {
		return 0;
	}
	for (size_t j = 0; j < b->net[n].nend; j++) {
		double c[4];

		if (way_box(b, a, b->net[n].end[j], l, r, c) &&
		    t[0] >= c[0] - EPS && t[0] <= c[2] + EPS &&
		    t[1] >= c[1] - EPS && t[1] <= c[3] + EPS &&
		    t[2] >= c[0] - EPS && t[2] <= c[2] + EPS &&
		    t[3] >= c[1] - EPS && t[3] <= c[3] + EPS) {
			return 1;
		}
	}
	return 0;
}

const struct pcb_rulearea *pcb_in_rulearea(const struct pcb *b, int n, int l,
					   const double s[4], double r,
					   double at[2])
{
	double here[2];

	at = at ? at : here;
	for (size_t i = 0; i < b->nrulearea; i++) {
		const struct pcb_rulearea *a = &b->rulearea[i];
		const double v[4] = { s[0], s[1], l < 0 ? s[0] : s[2],
				      l < 0 ? s[1] : s[3] };

		if (!(a->forbid & (l < 0 ? PCB_KEEP_VIAS : PCB_KEEP_TRACKS)) ||
		    (l >= 0 && a->layer >= 0 && a->layer != l) ||
		    fmin(v[0], v[2]) > a->box[2] + r ||
		    fmax(v[0], v[2]) < a->box[0] - r ||
		    fmin(v[1], v[3]) > a->box[3] + r ||
		    fmax(v[1], v[3]) < a->box[1] - r) {
			continue;
		}
		if (poly_seg_dist(a->xy, a->n, v, at) < r - EPS &&
		    (l < 0 || !way_in(b, a, n, l, v, r))) {
			return a;
		}
	}
	return NULL;
}

void pcb_rulearea_name(const struct pcb *b, const struct pcb_rulearea *a,
		       char *buf, size_t m)
{
	const struct pcb_part *p = &b->part[a->part];

	(void)snprintf(buf, m,
		       "the keepout of line %d of footprint %s, of %s (%s)",
		       a->line, a->fp->name, p->name, pcb_ref(p));
}

void pcb_closed(struct pcb *b)
{
	free_ruleareas(b->rulearea, b->nrulearea);
	b->rulearea = NULL;
	b->nrulearea = 0;
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int tell = !b->group && i < b->nown;

		int ps = strcmp(st->w[0], "pass") != 0 ? 1 : st_pass(b, st);

		for (int k = PASS_WORDS - 1; ps == 0 && tell && k < st->n;
		     k++) {
			if (pin_unplaced(b, st->w[k])) {
				char *all = pcb_words(st->w, st->n);

				pcb_error(b, st->line,
					  "%s: no place yet for the part of "
					  "pin %s",
					  all, st->w[k]);
				free(all);
				ps = 1;
			}
		}
		if (ps == 0 && tell) {
			pcb_error(b, st->line,
				  "pass NET WAY of THING [to THING]: a net, "
				  "up, down, left or right, and cutout [N], a "
				  "part, a group or a pin");
		}
		if (ps < 0 && tell) {
			pass_wrong(b, st);
		}
		if (!strcmp(st->w[0], "clear") && !st_clear(b, st) && tell) {
			pcb_error(b, st->line,
				  "clear PART|GROUP: a part or a group");
		}
	}
	fp_ruleareas(b, &b->rulearea, &b->nrulearea);
}

int pcb_closed_to(const struct pcb *b, const struct pcb_closed *c, int n)
{
	const struct pcb_part *p = &b->part[c->part];

	if (c->net >= 0) {
		return c->net == n;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (pcb_net_of(b, c->part, k) == n) {
			return 0;
		}
	}
	return 1;
}

const struct pcb_closed *pcb_in_closed(const struct pcb *b, int n, int l,
				       const double s[4], double r,
				       double at[2])
{
	double here[2];

	at = at ? at : here;
	for (size_t i = 0; i < b->nclosed; i++) {
		const struct pcb_closed *c = &b->closed[i];
		double x[4];
		double box[2 * BOX_PTS];

		pcb_closed_box(c, r, x);
		box[0] = box[6] = x[0];
		box[1] = box[3] = x[1];
		box[2] = box[4] = x[2];
		box[5] = box[7] = x[3];

		if ((c->layer < 0 || c->layer == l) &&
		    shapes_dist(s, 2, box, BOX_PTS, at) < r - EPS &&
		    pcb_closed_to(b, c, n)) {
			return c;
		}
	}
	return NULL;
}

void pcb_tell_copies(struct pcb *b)
{
	for (size_t c = 0; c < b->ncopy; c++) {
		struct pcb_copy *cp = &b->copy[c];

		if (!copy_alike(b, cp, 1)) {
			continue;
		}
		for (size_t i = 0; i < cp->ndup; i++) {
			pcb_error(b, cp->dup_line[i],
				  "%s is of the copy %s, laid out as in its "
				  "source %s",
				  b->stmt[cp->dup[i]].w[1], cp->group, cp->src);
		}
	}
}

const struct pcb_stmt *pcb_placed_by(const struct pcb *b, size_t k)
{
	const char *name = b->part[k].name;
	const struct pcb_stmt *by = NULL;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if ((!strcmp(st->w[0], "place") || !strcmp(st->w[0], "fix")) &&
		    st->n >= 2 && !strcmp(st->w[1], name)) {
			by = st;
		}
	}
	for (size_t s = 0; !by && s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if (!strcmp(st->w[0], "place") &&
		    ((st->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "from")) ||
		     (st->n >= 4 && !strcmp(st->w[2], "near"))) &&
		    of_group(name, st->w[1])) {
			by = st;
		}
	}
	return by;
}

// A part record of a section of the source's layout, in the copy, to f:
// the part renamed, by its statement now.
static void copy_part(const struct pcb *b, const struct pcb_copy *cp, char **w,
		      FILE *f)
{
	char *name = moved(cp, w[1]);
	long k = part_named(b, name);
	const struct pcb_stmt *st = k >= 0 ? pcb_placed_by(b, (size_t)k) : NULL;

	if (st) {
		char *by = pcb_by(b, (size_t)k, st);

		(void)fprintf(f, "part %s %s %s %s %s %s %s\n", name,
			      pcb_ref(&b->part[k]), w[LAYOUT_X],
			      w[LAYOUT_X + 1], w[LAYOUT_X + 2], w[LAYOUT_SIDE],
			      by);
		free(by);
	}
	free(name);
}

// A net record of a section of the source's layout, in the copy, to f: the
// net renamed, by its words now.
static void copy_net(const struct pcb *b, const struct pcb_copy *cp, char **w,
		     FILE *f)
{
	char *name = in_copy(b, cp, w[1]);
	long k = net_named(b, name);
	char *by = k >= 0 ? pcb_net_words(b, (size_t)k) : pcb_strdup("");

	(void)fprintf(f, "net %s by%s%s\n", name, *by ? " " : "", by);
	free(name);
	free(by);
}

// The designator, in the copy, of the part of the pad PART.PAD of the
// source: a new string.
static char *copy_ref(const struct pcb *b, const struct pcb_copy *cp,
		      const char *pad)
{
	char *part = in_copy(b, cp, pad);
	char *dot = strrchr(part, '.');
	long k = 0;
	char *ref = NULL;

	if (dot) {
		*dot = 0;
	}
	k = part_named(b, part);
	ref = pcb_strdup(k >= 0 ? pcb_ref(&b->part[k]) : "-");
	free(part);
	return ref;
}

// The net in the copy of a record, the copper of a pad (link, pad) of
// key the second word, or a track or via of the link before: the net of
// the pad's twin, so a net matched pad for pad (twin_nets) is each
// pad's own; -1 for the net map.
static long twin_net(const struct pcb *b, struct pcb_copy *cp, const char *kind,
		     const char *key)
{
	char *pin = NULL;
	char *slash = NULL;
	struct pcb_end at = { 0, 0 };
	long n = -1;

	if (!strcmp(kind, "track") || !strcmp(kind, "via")) {
		return cp->link_net;
	}
	if (strcmp(kind, "link") != 0 && strcmp(kind, "pad") != 0) {
		return -1;
	}
	pin = moved(cp, key);
	slash = strchr(pin, '/');
	if (slash) {
		*slash = 0;
	}
	if (pcb_pin(b, pin, &at)) {
		n = pcb_net_of(b, at.part, at.pad);
	}
	free(pin);
	if (!strcmp(kind, "link")) {
		cp->link_net = n;
	}
	return n;
}

// A line of a section of the source's layout, in the copy: its parts and
// nets renamed; a part by its statement now and a net by its words now.
static void copy_line(const struct pcb *b, struct pcb_copy *cp,
		      const struct pcb_stmt *r, FILE *f)
{
	char **w = r->w;
	int n = r->n;
	int last = 1;

	if (!strcmp(w[0], "part") && n >= PART_WORDS) {
		copy_part(b, cp, w, f);
		return;
	}
	if (!strcmp(w[0], "net") && n >= 3) {
		cp->link_net = -1;
		copy_net(b, cp, w, f);
		return;
	}
	if (!strcmp(w[0], "link")) {
		last = 3;
	} else if (!strcmp(w[0], "pad")) {
		last = 2;
	}
	for (int i = 0; i < n; i++) {
		char *t = NULL;
		long twin = i == 1 && n > 2 ? twin_net(b, cp, w[0], w[2]) : -1;

		// A pad's designator: its part's in the copy.
		if (!strcmp(w[0], "pad") && i == 3 && n == PAD_WORDS + 3) {
			t = copy_ref(b, cp, w[2]);
		} else if (twin >= 0) {
			t = pcb_strdup(b->net[twin].name);
		} else if (i && i <= last) {
			t = in_copy(b, cp, w[i]);
		} else {
			t = pcb_strdup(w[i]);
		}
		(void)fprintf(f, "%s%s", i ? " " : "", t);
		free(t);
	}
	(void)fputc('\n', f);
}

// The text of a section of the source's layout, in the copy.
static char *copy_text(const struct pcb *b, struct pcb_copy *cp,
		       const char *text)
{
	char *out = NULL;
	char *line = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	FILE *f = tmpfile();

	if (!f) {
		pcb_die("cannot write a temporary file");
	}
	while (*text) {
		size_t l = strcspn(text, "\n");
		struct pcb_stmt r = { w, 0, 0 };

		if (l >= LINE) {
			pcb_die("%s: a line of the layout is too long",
				b->file);
		}
		memcpy(line, text, l);
		line[l] = 0;
		text += l + (text[l] == '\n');
		r.n = split(line, w);
		if (r.n) {
			copy_line(b, cp, &r, f);
		}
	}
	out = stream_text(f);
	if (!out) {
		pcb_die("cannot write a temporary file");
	}
	free(line);
	free((void *)w);
	return out;
}

// The copy of a group, or NULL.
static const struct pcb_copy *copy_of(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->ncopy; i++) {
		if (!strcmp(b->copy[i].group, group)) {
			return &b->copy[i];
		}
	}
	return NULL;
}

// The pass of a copy: the layout with the copy's sections (its group's and
// those of groups in it) the source's, in the copy, in place of what
// they were; nothing is placed or routed.
static int copy_lock(const struct pcb_run *r)
{
	struct pcb b;
	struct pcb_copy *cp = NULL;
	const char *group = r->group;
	size_t n = 0;

	pcb_read(&b, r->file, r->lib, r->in, NULL);
	for (size_t i = 0; i < b.ncopy; i++) {
		cp = !strcmp(b.copy[i].group, group) ? &b.copy[i] : cp;
	}
	for (size_t i = 0; i < b.nsec; i++) {
		if (!strcmp(b.sec_name[i], group) ||
		    of_group(b.sec_name[i], group)) {
			free(b.sec_name[i]);
			free(b.sec_text[i]);
			continue;
		}
		b.sec_name[n] = b.sec_name[i];
		b.sec_text[n++] = b.sec_text[i];
	}
	b.nsec = n;
	for (size_t i = 0; cp && cp->ok && i < n; i++) {
		if (!strcmp(b.sec_name[i], cp->src) ||
		    of_group(b.sec_name[i], cp->src)) {
			char *name = moved(cp, b.sec_name[i]);
			char *text = copy_text(&b, cp, b.sec_text[i]);
			size_t k = store_of(&b, name);

			free(b.sec_text[k]);
			b.sec_text[k] = text;
			free(name);
		}
	}
	pcb_write_lock(&b, r->out);
	pcb_free(&b);
	return 0;
}

// Whether a group is laid out by no pass: a copy not alike its source,
// or a group in a copy.
static int no_pass(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->ncopy; i++) {
		if (of_group(group, b->copy[i].group) ||
		    (!b->copy[i].ok && !strcmp(group, b->copy[i].group))) {
			return 1;
		}
	}
	return 0;
}

// Whether a block statement (block GROUP) makes group a block.
static int is_block(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		if (!strcmp(b->stmt[i].w[0], "block") && b->stmt[i].n == 2 &&
		    !strcmp(b->stmt[i].w[1], group)) {
			return 1;
		}
	}
	return 0;
}

// Whether a part of the board is of group.
static int names_part(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->npart; i++) {
		if (of_group(b->part[i].name, group)) {
			return 1;
		}
	}
	return 0;
}

// Copies the layout from in to out as it is (nothing laid out yet if in is
// NULL).
static void layout_through(FILE *in, FILE *out)
{
	char buf[BUFSIZ];
	size_t n = 0;

	while (in && (n = fread(buf, 1, sizeof buf, in)) > 0) {
		if (fwrite(buf, 1, n, out) != n) {
			pcb_die("cannot write the layout");
		}
	}
}

int pcb_round(const struct pcb_run *r, pcb_pass *pass)
{
	struct pcb src;
	const struct pcb_copy *cp = NULL;
	int failed = 0;

	pcb_read(&src, r->file, r->lib, NULL, NULL);
	cp = r->group ? copy_of(&src, r->group) : NULL;
	if (cp && cp->ok) {
		failed = copy_lock(r);
	} else if (r->group && !names_part(&src, r->group)) {
		pcb_error(&src, 0,
			  "%s: no part of the board is of it; name a "
			  "group as schgroups(1) names it, or board",
			  r->group);
		failed = 1;
	} else if (r->group &&
		   (!is_block(&src, r->group) || no_pass(&src, r->group))) {
		// A group of no block is laid out in the round round it.
		(void)fprintf(stderr,
			      "%s: note: %s is no block laid out alone: "
			      "its parts are laid out in the round of the "
			      "block round it, or of the board; the layout "
			      "is as it was\n",
			      r->file, r->group);
		layout_through(r->in, r->out);
	} else {
		failed = pass(r);
	}
	pcb_free(&src);
	return failed;
}

void pcb_round_args(struct pcb_run *r, int argc, char **argv, int i,
		    const char *usage)
{
	FILE *f = i + 2 == argc || i + 3 == argc ? fopen(argv[i], "r") : NULL;
	const int file = f != NULL; // GROUP left out, the source named first.

	if (f) {
		(void)fclose(f);
	}
	if (file || (i + 2 != argc && i + 3 != argc)) {
		pcb_die("%s; GROUP, named first, is one group as schgroups(1) "
			"names it, or board for the board's round",
			usage);
	}
	r->group = strcmp(argv[i], "board") != 0 ? argv[i] : NULL;
	r->file = argv[i + 1];
	r->in = i + 3 == argc ? fopen(argv[i + 2], "r") : stdin;
}

char *pcb_section(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->nsec; i++) {
		if (!strcmp(b->sec_name[i], group ? group : "")) {
			return b->sec_text[i];
		}
	}
	return NULL;
}

// The defaults of the rules, in mm.
#define CLEARANCE 0.2
#define TRACK 0.2
#define VIA_DIA 0.6
#define VIA_DRILL 0.3
#define EDGE 0.5
#define VIAGAP 0.3
#define MASKWEB 0.1
#define DRILLGAP 0.25
#define HOLEGAP 0.25
// The fab's least, KiCad's board setup defaults raised to JLCPCB's
// least where they fall short: a plated hole's annular ring (KiCad
// 0.1, JLCPCB 0.18 on two layers), a via's (KiCad 0.1), a plated drill
// (KiCad's least through hole 0.3) and an unplated hole (JLCPCB 0.5).
#define RING 0.18
#define VIARING 0.1
#define DRILLMIN 0.3
#define UNPLATED 0.5
#define PLANEMARGIN 0.5
#define RAILTRACK 10.0
#define DECAP 2.5
#define PROBE 1.5
// Two zones of other nets on one layer, an ordinary pour or split
// plane's gap: KiCad's zone clearance, and room for the etch of wide
// copper and the registration of the inner layers.
#define ZONEGAP 0.5

// Reads the statements of the source f, the footprints from fs and the
// pins of the netlist pending in pd.
static void read_source(struct pcb *b, FILE *f, const struct fp_search *fs,
			struct pending *pd)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	int ln = 0;

	while (fgets(buf, LINE, f)) {
		struct pcb_stmt st = { w, split(buf, w), 0 };

		ln++;
		st.line = ln;
		if (st.n) {
			statement(b, &st, fs, pd);
		}
	}
	free(buf);
	free((void *)w);
}

// Gives each net its width, its class's or rule track, its clearance,
// its class's or rule clearance, and its plane.  A class's clearance
// under rule clearance is a fault.
static void net_widths(struct pcb *b)
{
	for (size_t i = 0; i < b->nclass; i++) {
		if (b->class_clear[i] > 0 &&
		    b->class_clear[i] < b->clearance - EPS) {
			pcb_error(b, b->class_line[i],
				  "class %s clearance %.3f: less than rule "
				  "clearance %.3f",
				  b->klass[i], b->class_clear[i], b->clearance);
			b->class_clear[i] = 0;
		}
	}
	for (size_t k = 0; k < b->nnet; k++) {
		b->net[k].width = b->track;
		b->net[k].minwidth = 0;
		b->net[k].clearance = b->clearance;
		for (size_t i = 0; b->net[k].klass && i < b->nclass; i++) {
			if (strcmp(b->klass[i], b->net[k].klass) != 0) {
				continue;
			}
			if (b->class_width[i] > 0) {
				b->net[k].width = b->class_width[i];
			}
			if (b->class_clear[i] > 0) {
				b->net[k].clearance = b->class_clear[i];
			}
		}
	}
	for (size_t i = 0; i < b->nregion; i++) {
		struct pcb_region *r = &b->region[i];

		r->net = (int)net_named(b, r->name);
		if (r->net >= 0 && !r->area &&
		    (r->whole || b->net[r->net].plane < 0)) {
			b->net[r->net].plane = r->layer;
		}
	}
}

// The box of the courtyards of the placed parts of thing, a part or a
// group, taken into box; or of the pads of the pin it names; returns 0
// if it names none.
static int thing_box(const struct pcb *b, const char *thing, double box[4])
{
	struct pcb_end at = { 0, 0 };
	int any = 0;

	if (part_named(b, thing) < 0 && pcb_pin(b, thing, &at) &&
	    b->part[at.part].placed) {
		const struct fp *f = b->part[at.part].fp;

		for (size_t k = 0; k < f->npad; k++) {
			struct pcb_spot s;

			if (strcmp(f->pad[k].name, f->pad[at.pad].name) != 0) {
				continue;
			}
			pcb_spot(b, &b->part[at.part], k, &s);
			box[0] = fmin(box[0], s.x - (s.w / 2));
			box[1] = fmin(box[1], s.y - (s.h / 2));
			box[2] = fmax(box[2], s.x + (s.w / 2));
			box[3] = fmax(box[3], s.y + (s.h / 2));
		}
		return 1;
	}

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (strcmp(p->name, thing) != 0 && !of_group(p->name, thing)) {
			continue;
		}
		any = 1;
		if (p->placed && p->fp) {
			double t[4];

			pcb_court(p, t);
			box[0] = fmin(box[0], t[0]);
			box[1] = fmin(box[1], t[1]);
			box[2] = fmax(box[2], t[2]);
			box[3] = fmax(box[3], t[3]);
		}
	}
	return any;
}

// Point i of the polygon of area r on the board, its part placed q.
static struct pcb_pt poly_at(const struct pcb_region *r,
			     const struct pcb_part *q, size_t i)
{
	return pcb_part_pt(q, r->poly[2 * i], r->poly[(2 * i) + 1]);
}

struct pcb_pt pcb_part_pt(const struct pcb_part *q, double x, double y)
{
	struct pcb_pt d = fp_at(q, (struct pcb_pt){ x, y });

	return (struct pcb_pt){ q->x + d.x, q->y + d.y };
}

// The box of the polygon of area r on the board, into its box (as it
// is, the box of nothing, if its part is not placed); returns 0 if r
// names no part.
static int poly_box(const struct pcb *b, struct pcb_region *r)
{
	long q = part_named(b, r->thing[0]);

	for (size_t i = 0; q >= 0 && b->part[q].placed && i < r->npoly; i++) {
		struct pcb_pt p = poly_at(r, &b->part[q], i);

		r->box[0] = fmin(r->box[0], p.x);
		r->box[1] = fmin(r->box[1], p.y);
		r->box[2] = fmax(r->box[2], p.x);
		r->box[3] = fmax(r->box[3], p.y);
	}
	return q >= 0;
}

// Whether a part of thing, a part, a group or a pin, is not placed: of
// a block laid out on the board, one of another block, whose round
// knows it not.
static int thing_unplaced(const struct pcb *b, const char *thing)
{
	struct pcb_end at = { 0, 0 };

	if (part_named(b, thing) < 0 && pcb_pin(b, thing, &at)) {
		return !b->part[at.part].placed;
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if ((!strcmp(p->name, thing) || of_group(p->name, thing)) &&
		    !p->unplaced && (!p->placed || !p->fp)) {
			return 1;
		}
	}
	return 0;
}

// How far region r reaches past its things: rule planemargin, or the
// gap of an area that says one.
static double margin(const struct pcb *b, const struct pcb_region *r)
{
	return r->area && r->gap >= 0 ? r->gap : b->planemargin;
}

// Whether region o, before region r, cuts it: a region of a plane
// laid, of another net on its layer.
static int cuts(const struct pcb_region *o, const struct pcb_region *r)
{
	return !o->area && !r->area && !o->whole && !r->whole && !o->open &&
	       !r->open && o->layer == r->layer &&
	       strcmp(o->name, r->name) != 0 && o->box[2] >= o->box[0];
}

// Region g of a plane over things as cut: its box less the box of each
// region before it that cuts it, grown by rule zonegap.
static void region_cut(const struct pcb *b, struct pcb_region *g)
{
	struct pg_set box = { NULL, 0, 0 };
	struct pg_set less = { NULL, 0, 0 };

	pg_free(&g->cut);
	if (g->area || g->whole || g->open || g->box[2] < g->box[0]) {
		return;
	}
	pg_box(&box, g->box, 0);
	for (const struct pcb_region *o = b->region; o < g; o++) {
		if (cuts(o, g)) {
			pg_box(&less, o->box, pcb_zonegap(b, g->layer));
		}
	}
	g->cut = pg_op(&box, &less, PG_DIFF);
	pg_free(&box);
	pg_free(&less);
}

void pcb_regions(struct pcb *b, int tell)
{
	for (size_t i = 0; i < b->nregion; i++) {
		struct pcb_region *r = &b->region[i];
		const double all[4] = { -OUT, -OUT, OUT, OUT };
		const double none[4] = { FAR, FAR, -FAR, -FAR };

		// A block laid out alone knows no region of a plane: its
		// vias are checked against them on the board.  A block's
		// round knows a region of things all placed in it, its own
		// parts and, on the board, the parts fixed.
		int open = b->group && !b->onboard && !r->area;

		for (size_t k = 0; !open && b->group && k < r->nthing; k++) {
			open = thing_unplaced(b, r->thing[k]);
		}
		r->open = open && !r->whole;
		memcpy(r->box, r->whole || open ? all : none, sizeof all);
		if (tell && r->net < 0 && !r->whole) {
			pcb_error(b, r->line, "%s: no net %s", r->by, r->name);
		}
		if (r->poly && !open) {
			if (!poly_box(b, r) && tell) {
				pcb_error(b, r->line, "%s: no part %s", r->by,
					  r->thing[0]);
			}
			continue;
		}
		for (size_t k = 0; !open && !r->whole && k < r->nthing; k++) {
			if (!thing_box(b, r->thing[k], r->box) && tell) {
				const char *why =
					pin_unplaced(b, r->thing[k]) ?
						"no place yet for the part of pin" :
						"no part, group or pin";

				pcb_error(b, r->line, "%s: %s %s", r->by, why,
					  r->thing[k]);
			}
		}
		if (r->whole || open || r->box[2] < r->box[0]) {
			continue;
		}
		r->box[0] -= margin(b, r);
		r->box[1] -= margin(b, r);
		r->box[2] += margin(b, r);
		r->box[3] += margin(b, r);
	}
	for (size_t i = 0; i < b->nregion; i++) {
		region_cut(b, &b->region[i]);
	}
}

int pcb_region_holds(const struct pcb *b, const struct pcb_region *g, double x,
		     double y, double r)
{
	(void)b;
	if (g->whole || g->open) {
		return x - r >= g->box[0] && x + r <= g->box[2] &&
		       y - r >= g->box[1] && y + r <= g->box[3];
	}
	return pg_holds(&g->cut, x, y, r);
}

const struct pcb_region *pcb_region_at(const struct pcb *b, int n, int l,
				       double x, double y, double r)
{
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *g = &b->region[i];

		if (g->net == n && n >= 0 && !g->area &&
		    (l < 0 || g->layer == l) &&
		    pcb_region_holds(b, g, x, y, r)) {
			return g;
		}
	}
	return NULL;
}

// Whether the width statement st, width PIN PIN W, is of two pins of one
// net.
static int pins_width_ok(const struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
	double v = NAN;

	return pcb_pin(b, st->w[1], &p[0]) && pcb_pin(b, st->w[2], &p[1]) &&
	       pcb_net_of(b, p[0].part, p[0].pad) >= 0 &&
	       pcb_net_of(b, p[0].part, p[0].pad) ==
		       pcb_net_of(b, p[1].part, p[1].pad) &&
	       number(st->w[3], &v);
}

// Carries out the width statements: width NET W sets the width of the
// net; width PIN PIN W, of a connection, is checked.
static void read_widths(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		double v = NAN;
		double m = NAN;
		long k = 0;

		if (strcmp(st->w[0], "width") != 0) {
			continue;
		}
		if (st->n == 4) {
			// The copper between two pins of one net.
			if (i < b->nown && !pins_width_ok(b, st)) {
				pcb_error(
					b, st->line,
					"width PIN PIN W, of two pins of one net");
			}
			continue;
		}
		k = st->n == 3 || (st->n == 5 && !strcmp(st->w[3], "min")) ?
			    net_named(b, st->w[1]) :
			    -1;
		if (k < 0 || !number(st->w[2], &v) ||
		    (st->n == 5 &&
		     (!number(st->w[4], &m) || m <= 0 || m > v))) {
			if (i >= b->nown) {
				continue;
			}
			pcb_error(
				b, st->line,
				"width NET W [min M], of a net of the netlist, M "
				"no more than W; or width PIN PIN W");
			continue;
		}
		b->net[k].width = v;
		b->net[k].minwidth = st->n == 5 ? m : 0;
	}
}

// Whether pads a and c are of one pin of one part.
static int same_pin(const struct pcb *b, struct pcb_end a, struct pcb_end c)
{
	const struct fp *f = b->part[a.part].fp;

	return a.part == c.part &&
	       !strcmp(f->pad[a.pad].name, f->pad[c.pad].name);
}

// The layer pad e stands on, -1 for a hole.
static int pad_layer(const struct pcb *b, struct pcb_end e)
{
	struct pcb_spot s;

	pcb_spot(b, &b->part[e.part], e.pad, &s);
	return s.layer;
}

// The signal layer of a name, or -1.
static int signal_layer(const struct pcb *b, const char *name)
{
	int l = pcb_layer(b, name);

	return l >= 0 && b->layer[l].kind == LAYER_SIGNAL ? l : -1;
}

int pcb_on_layer(const struct pcb *b, int n, struct pcb_end a, struct pcb_end c)
{
	int la = pad_layer(b, a);
	int lc = pad_layer(b, c);

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };
		struct pcb_end q = { 0, 0 };

		if (!strcmp(st->w[0], "on") && st->n == ON_WORDS &&
		    pcb_pin(b, st->w[2], &p) && pcb_pin(b, st->w[3], &q) &&
		    ((same_pin(b, p, a) && same_pin(b, q, c)) ||
		     (same_pin(b, p, c) && same_pin(b, q, a))) &&
		    signal_layer(b, st->w[1]) >= 0) {
			return signal_layer(b, st->w[1]);
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "on") && st->n == ON_WORDS - 1 &&
		    !strcmp(st->w[2], b->net[n].name) &&
		    signal_layer(b, st->w[1]) >= 0) {
			return signal_layer(b, st->w[1]);
		}
	}
	if (la >= 0) {
		return la;
	}
	return lc >= 0 ? lc : 0;
}

// Whether part q is a capacitor of two pads.
static int capacitor(const struct pcb *b, size_t q)
{
	const struct pcb_part *p = &b->part[q];

	return p->fp && p->fp->npad == 2 && p->type &&
	       !strcmp(p->type, CAPACITOR);
}

// Gives the pads of part p.part of the pin of p statement st in t, but
// those that have one.
static void on_mark(const struct pcb *b, const struct pcb_stmt ***t,
		    struct pcb_end p, const struct pcb_stmt *st)
{
	const struct fp *f = b->part[p.part].fp;

	for (size_t k = 0; k < f->npad; k++) {
		if (!t[p.part][k] &&
		    !strcmp(f->pad[k].name, f->pad[p.pad].name)) {
			t[p.part][k] = st;
		}
	}
}

const struct pcb_stmt ***pcb_on_table(const struct pcb *b)
{
	const struct pcb_stmt ***t = pcb_alloc((b->npart + 1) * sizeof *t);
	struct pcb_end *via = pcb_alloc((b->nstmt + 1) * sizeof *via);
	struct pcb_end *pin = NULL;
	int *ok = NULL;
	size_t nvia = 0;
	int most = 0;

	for (size_t q = 0; q < b->npart; q++) {
		size_t np = b->part[q].fp ? b->part[q].fp->npad : 0;

		t[q] = pcb_alloc((np + 1) * sizeof **t);
		memset((void *)t[q], 0, (np + 1) * sizeof **t);
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *v = &b->stmt[i];

		most = v->n > most ? v->n : most;
		if (pcb_is_via(v) && pcb_pin(b, v->w[1], &via[nvia])) {
			nvia++;
		}
	}
	pin = pcb_alloc(((size_t)most + 1) * sizeof *pin);
	ok = pcb_alloc(((size_t)most + 1) * sizeof *ok);
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };

		// The pin of via PIN by PIN2 shares PIN2's via; PIN/N, that
		// pad of it alone.
		if (pcb_is_via_by(st) && pcb_pin(b, st->w[1], &p)) {
			if (pcb_one_pad(st->w[1])) {
				t[p.part][p.pad] = st;
			} else {
				on_mark(b, t, p, st);
			}
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int on = !strcmp(st->w[0], "on") && st->n == ON_WORDS;
		long n = st->n >= 2 ? net_named(b, st->w[1]) : -1;
		int path = !strcmp(st->w[0], "path") && st->n >= 4 && n >= 0 &&
			   b->net[n].plane >= 0;
		int named = 0;
		int other = 0;

		if (!on && !path) {
			continue;
		}
		for (int j = 2; j < st->n; j++) {
			ok[j] = pcb_pin(b, st->w[j], &pin[j]);
			other = other || (ok[j] && !capacitor(b, pin[j].part));
			for (size_t u = 0; ok[j] && !named && u < nvia; u++) {
				named = same_pin(b, via[u], pin[j]) ? j : 0;
			}
		}
		for (int j = 2; j < st->n; j++) {
			if (named ? j != named && ok[j] :
				    other && ok[j] &&
					    capacitor(b, pin[j].part)) {
				on_mark(b, t, pin[j], st);
			}
		}
		if (!named && on && ok[2] &&
		    !(ok[3] && capacitor(b, pin[3].part) &&
		      !capacitor(b, pin[2].part))) {
			on_mark(b, t, pin[2], st);
		}
	}
	free(via);
	free(pin);
	free(ok);
	return t;
}

void pcb_free_on_table(const struct pcb *b, const struct pcb_stmt ***t)
{
	for (size_t q = 0; t && q < b->npart; q++) {
		free((void *)t[q]);
	}
	free((void *)t);
}

// The form of a track statement, for its faults.
#define TRACK_WHY 512 // Room for the fault of a track statement.
#define TRACK_FORM                                                     \
	"track PIN PIN [on LAYER] [width W] poly X Y [via X Y]... of " \
	"PART"

void pcb_free_trackst(struct pcb_trackst *t)
{
	free(t->xy);
	free(t->via);
	t->xy = NULL;
	t->via = NULL;
	t->n = 0;
}

// The layer a track statement's run goes on to at a via, from layer l:
// the bottom from the top, else the top.
static int trackst_other(const struct pcb *b, int l)
{
	return l == 0 ? (int)b->nlayer - 1 : 0;
}

// Reads the points of track statement st, from word i (after poly) up
// to its last two words (of PART), into t; returns 0 if they are no
// pairs of numbers, each pair after the word via or not.
static int track_points(const struct pcb_stmt *st, int i, struct pcb_trackst *t)
{
	size_t room = (size_t)st->n;

	t->xy = pcb_alloc(room * sizeof *t->xy);
	t->via = pcb_alloc(room);
	while (i < st->n - 2) {
		int via = !strcmp(st->w[i], "via");

		i += via;
		if (i + 1 >= st->n - 2 ||
		    !numbers(&st->w[i], 2, &t->xy[2 * t->n])) {
			return 0;
		}
		t->via[t->n++] = (char)via;
		i += 2;
	}
	return t->n > 0;
}

int pcb_is_stmt_track(const struct pcb *b, long l)
{
	const struct pcb_link *k =
		l >= 0 && (size_t)l < b->nlink ? &b->link[l] : NULL;
	int is = 0;

	for (size_t s = 0; k && !k->tee && !is && s < b->nstmt; s++) {
		struct pcb_trackst t;
		char *p[2] = { NULL, NULL };

		if (!pcb_trackst(b, &b->stmt[s], &t, NULL, 0)) {
			continue;
		}
		p[0] = pcb_pad_key(b, t.pin[0].part, t.pin[0].pad);
		p[1] = pcb_pad_key(b, t.pin[1].part, t.pin[1].pad);
		is = t.net == k->net &&
		     ((!strcmp(k->a, p[0]) && !strcmp(k->b, p[1])) ||
		      (!strcmp(k->a, p[1]) && !strcmp(k->b, p[0])));
		free(p[0]);
		free(p[1]);
		pcb_free_trackst(&t);
	}
	return is;
}

int pcb_trackst(const struct pcb *b, const struct pcb_stmt *st,
		struct pcb_trackst *t, char *why, size_t len)
{
	int i = 3;
	long q = -1;
	int k = -1;
	char scrap[2];

	memset(t, 0, sizeof *t);
	t->layer = -1;
	t->w = NAN;
	if (!why) {
		why = scrap;
		len = sizeof scrap;
	}
	*why = '\0';
	if (strcmp(st->w[0], "track") != 0) {
		return 0;
	}
	if (st->n > i + 1 && !strcmp(st->w[i], "on")) {
		t->layer = pcb_layer(b, st->w[i + 1]);
		if (t->layer < 0 || b->layer[t->layer].kind != LAYER_SIGNAL) {
			(void)snprintf(why, len, "track: no signal layer %s",
				       st->w[i + 1]);
			return 0;
		}
		i += 2;
	}
	if (st->n > i + 1 && !strcmp(st->w[i], "width")) {
		if (!number(st->w[i + 1], &t->w) || !(t->w > 0)) {
			(void)snprintf(why, len, "track: width %s: no width",
				       st->w[i + 1]);
			return 0;
		}
		i += 2;
	}
	if (st->n < i + 5 || strcmp(st->w[i], "poly") != 0 ||
	    strcmp(st->w[st->n - 2], "of") != 0 ||
	    !track_points(st, i + 1, t)) {
		(void)snprintf(why, len, "%s", TRACK_FORM);
		pcb_free_trackst(t);
		return 0;
	}
	q = part_named(b, st->w[st->n - 1]);
	if (q < 0 || !b->part[q].fp) {
		(void)snprintf(why, len, "track: %s is no part",
			       st->w[st->n - 1]);
		pcb_free_trackst(t);
		return 0;
	}
	t->part = (size_t)q;
	if (!pcb_pin(b, st->w[1], &t->pin[0]) ||
	    !pcb_pin(b, st->w[2], &t->pin[1]) ||
	    same_pin(b, t->pin[0], t->pin[1]) ||
	    (k = pcb_net_of(b, t->pin[0].part, t->pin[0].pad)) < 0 ||
	    k != pcb_net_of(b, t->pin[1].part, t->pin[1].pad)) {
		(void)snprintf(why, len, "%s, of two pins of one net",
			       TRACK_FORM);
		pcb_free_trackst(t);
		return 0;
	}
	t->net = k;
	if (b->net[k].plane >= 0) {
		(void)snprintf(why, len,
			       "track: %s has a plane; say on LAYER PIN PIN "
			       "for a track of it",
			       b->net[k].name);
		pcb_free_trackst(t);
		return 0;
	}
	return 1;
}

// Adds point p to run r, its xy with room for it.
static void run_add(struct pcb_trackrun *r, struct pcb_pt p)
{
	r->xy[2 * r->n] = p.x;
	r->xy[(2 * r->n) + 1] = p.y;
	r->n++;
}

int pcb_trackst_runs(const struct pcb *b, const struct pcb_trackst *t,
		     struct pcb_trackrun *run, size_t *nrun, char *why,
		     size_t len)
{
	const struct pcb_part *q = &b->part[t->part];
	struct pcb_spot s[2];
	size_t m = t->n + 2; // The most points of a run.
	int ly = t->layer;

	for (int k = 0; k < 2; k++) {
		pcb_spot(b, &b->part[t->pin[k].part], t->pin[k].pad, &s[k]);
	}
	if (ly < 0) {
		ly = s[0].layer >= 0 ? s[0].layer : 0;
	}
	*nrun = 1;
	run[0].layer = ly;
	run[0].n = 0;
	run[0].xy = pcb_alloc(2 * m * sizeof *run[0].xy);
	run_add(&run[0], (struct pcb_pt){ s[0].x, s[0].y });
	for (size_t i = 0; i < t->n; i++) {
		struct pcb_pt p =
			pcb_part_pt(q, t->xy[2 * i], t->xy[(2 * i) + 1]);
		struct pcb_trackrun *r = &run[*nrun - 1];

		run_add(r, p);
		if (t->via[i]) {
			r = &run[(*nrun)++];
			r->layer = trackst_other(b, r[-1].layer);
			r->n = 0;
			r->xy = pcb_alloc(2 * m * sizeof *r->xy);
			run_add(r, p);
		}
	}
	run_add(&run[*nrun - 1], (struct pcb_pt){ s[1].x, s[1].y });
	for (int k = 0; k < 2; k++) {
		int at = k ? run[*nrun - 1].layer : run[0].layer;

		if (s[k].layer >= 0 && s[k].layer != at) {
			char *key = pad_key(&b->part[t->pin[k].part],
					    t->pin[k].pad);

			(void)snprintf(why, len,
				       "track: the pad %s (%s) is on %s, the "
				       "track at it on %s; put a via X Y "
				       "among the points, or say on LAYER",
				       key, pcb_ref(&b->part[t->pin[k].part]),
				       b->layer[s[k].layer].name,
				       b->layer[at].name);
			free(key);
			for (size_t i = 0; i < *nrun; i++) {
				free(run[i].xy);
			}
			*nrun = 0;
			return 0;
		}
	}
	return 1;
}

// Checks the track statements (pcb_trackst); a copy's is told of its
// source's alone.
static void read_tracks(struct pcb *b)
{
	for (size_t i = 0; i < b->nown; i++) {
		struct pcb_trackst t;
		char why[TRACK_WHY];

		if (strcmp(b->stmt[i].w[0], "track") != 0) {
			continue;
		}
		if (pcb_trackst(b, &b->stmt[i], &t, why, sizeof why)) {
			pcb_free_trackst(&t);
		} else {
			pcb_error(b, b->stmt[i].line, "%s", why);
		}
	}
}

// Checks the on statements: on LAYER NET, of a signal layer and a net
// with no plane; on LAYER PIN PIN, of a signal layer and two pins of
// one net.  A copy's statement is told of its source's alone.
static void read_ons(struct pcb *b)
{
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		int l = st->n > 1 ? pcb_layer(b, st->w[1]) : -1;
		long k = st->n == ON_WORDS - 1 ? net_named(b, st->w[2]) : -1;

		if (strcmp(st->w[0], "on") != 0) {
			continue;
		}
		if (st->n != ON_WORDS && st->n != ON_WORDS - 1) {
			pcb_error(b, st->line,
				  "on LAYER NET, or on LAYER PIN PIN");
		} else if (l < 0 || b->layer[l].kind != LAYER_SIGNAL) {
			pcb_error(b, st->line, "on %s: no signal layer %s",
				  st->w[1], st->w[1]);
		} else if (st->n == ON_WORDS - 1 &&
			   (k < 0 || b->net[k].plane >= 0)) {
			pcb_error(b, st->line,
				  k < 0 ? "on LAYER NET: no net %s" :
					  "on LAYER NET: %s has a plane; say "
					  "on LAYER PIN PIN for a track of it",
				  st->w[2]);
		} else if (st->n == ON_WORDS &&
			   (!pcb_pin(b, st->w[2], &p[0]) ||
			    !pcb_pin(b, st->w[3], &p[1]) ||
			    same_pin(b, p[0], p[1]) ||
			    pcb_net_of(b, p[0].part, p[0].pad) < 0 ||
			    pcb_net_of(b, p[0].part, p[0].pad) !=
				    pcb_net_of(b, p[1].part, p[1].pad))) {
			pcb_error(b, st->line,
				  "on LAYER PIN PIN, of two pins of one net");
		}
	}
}

// The statements rule zonegap D on LAYER: each the zone gap of its
// layer, the last of a layer holding; a layer that is none, or a gap
// less than rule clearance, is a fault.
static void layer_zonegaps(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int l = st->n == 5 ? pcb_layer(b, st->w[4]) : -1;
		double d = NAN;

		if (strcmp(st->w[0], "rule") != 0 || st->n != 5 ||
		    strcmp(st->w[1], "zonegap") != 0 ||
		    strcmp(st->w[3], "on") != 0 || !number(st->w[2], &d)) {
			continue;
		}
		if (l < 0) {
			pcb_error(b, st->line,
				  "rule zonegap D on %s: no layer %s", st->w[4],
				  st->w[4]);
			continue;
		}
		if (d < b->clearance) {
			pcb_error(b, st->line,
				  "rule zonegap %.3f on %s: less than rule "
				  "clearance %.3f",
				  d, st->w[4], b->clearance);
			d = b->clearance;
		}
		b->layer[l].zonegap = d;
		b->layer[l].zoneline = st->line;
	}
}

double pcb_zonegap(const struct pcb *b, int l)
{
	return l >= 0 && (size_t)l < b->nlayer && b->layer[l].zoneline ?
		       b->layer[l].zonegap :
		       b->zonegap;
}

int pcb_is_via_by(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "via") && st->n == 4 &&
	       !strcmp(st->w[2], "by");
}

int pcb_is_via(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "via") && !pcb_is_via_by(st) &&
	       (st->n == 2 || st->n == 3 || st->n == 4 ||
		(st->n == VIA_AT_WORDS && !strcmp(st->w[2], "at") &&
		 !strcmp(st->w[5], "of")));
}

int pcb_via_point(const struct pcb *b, const struct pcb_stmt *st,
		  struct pcb_pt *p)
{
	double d[2] = { 0, 0 };
	long q = st->n == VIA_AT_WORDS && pcb_is_via(st) ?
			 part_named(b, st->w[6]) :
			 -1;

	if (q < 0 || !b->part[q].placed || !number(st->w[3], &d[0]) ||
	    !number(st->w[4], &d[1])) {
		return 0;
	}
	*p = pcb_part_pt(&b->part[q], d[0], d[1]);
	return 1;
}

double pcb_via_dist(const struct pcb_stmt *st)
{
	char *end = NULL;
	double d = st->n == 4 ? strtod(st->w[3], &end) : NAN;

	return end && end != st->w[3] && !*end && d > 0 && d < VIA_DIST_MAX ?
		       d :
		       NAN;
}

// Checks the via statements: via PIN WAY [DIST], of a pin, one of the
// four ways and a distance in mm.  A copy's statement is told of its
// source's alone.
// Whether statement st lays copper between the pins of pads a and c:
// decap, on LAYER PIN PIN, path, track or width naming the two.
static int joins_pins(const struct pcb *b, const struct pcb_stmt *st,
		      struct pcb_end a, struct pcb_end c)
{
	const char *k = st->w[0];
	int from = 0;
	int to = 0;
	int sa = 0;
	int sc = 0;

	if ((!strcmp(k, "decap") || !strcmp(k, "width")) && st->n == 4) {
		from = 1;
		to = 3;
	} else if (!strcmp(k, "on") && st->n == ON_WORDS) {
		from = 2;
		to = 4;
	} else if (!strcmp(k, "path") && st->n >= 4) {
		from = 2;
		to = st->n;
	} else if (!strcmp(k, "track") && st->n >= 3) {
		from = 1;
		to = 3;
	}
	for (int j = from; j < to; j++) {
		struct pcb_end p = { 0, 0 };

		if (pcb_pin(b, st->w[j], &p)) {
			sa = sa || same_pin(b, p, a);
			sc = sc || same_pin(b, p, c);
		}
	}
	return sa && sc;
}

// The faults of via PIN by PIN2, st: two pins of one net, PIN2 by no
// other pin, and a statement that joins the two.
static void read_via_by(struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
	int n[2] = { -1, -1 };
	int linked = 0;

	if (!pcb_pin(b, st->w[1], &p[0]) || !pcb_pin(b, st->w[3], &p[1])) {
		pcb_error(b, st->line, "via PIN by PIN2: two pins");
		return;
	}
	n[0] = pcb_net_of(b, p[0].part, p[0].pad);
	n[1] = pcb_net_of(b, p[1].part, p[1].pad);
	if (n[0] != n[1]) {
		pcb_error(b, st->line,
			  "via %s by %s: the two pins are of different nets "
			  "(%s, %s)",
			  st->w[1], st->w[3],
			  n[0] < 0 ? "none" : b->net[n[0]].name,
			  n[1] < 0 ? "none" : b->net[n[1]].name);
		return;
	}
	if (pcb_one_pad(st->w[1]) || pcb_one_pad(st->w[3]) ?
		    p[0].part == p[1].part && p[0].pad == p[1].pad :
		    same_pin(b, p[0], p[1])) {
		pcb_error(b, st->line, "via %s by %s: a pin by itself",
			  st->w[1], st->w[3]);
		return;
	}
	// Two pads of one pin join inside the part (pcbfp(5)): the tab
	// takes the via of its lead with no statement.
	linked = same_pin(b, p[0], p[1]);
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *o = &b->stmt[i];
		struct pcb_end e = { 0, 0 };

		if (o != st && pcb_is_via_by(o) && pcb_pin(b, o->w[1], &e) &&
		    (pcb_one_pad(o->w[1]) || pcb_one_pad(st->w[3]) ?
			     e.part == p[1].part && e.pad == p[1].pad :
			     same_pin(b, e, p[1]))) {
			pcb_error(b, st->line,
				  "via %s by %s: %s is itself by another pin "
				  "(line %d); no chains: name the pin whose "
				  "via it shares",
				  st->w[1], st->w[3], st->w[3], o->line);
			return;
		}
		linked = linked || joins_pins(b, o, p[0], p[1]);
	}
	if (!linked) {
		pcb_error(b, st->line,
			  "via %s by %s: no statement joins them; write one "
			  "(decap/on/track)",
			  st->w[1], st->w[3]);
	}
}

// Whether pin p, of net n, has a via for a via statement to turn: its
// net has a plane, or an on statement may lay its connection on a layer
// its pad is not on (on LAYER NET of n, or on LAYER PIN PIN of p).
static int via_to_turn(const struct pcb *b, struct pcb_end p, int n)
{
	for (size_t i = 0; n >= 0 && b->net[n].plane < 0 && i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end o = { 0, 0 };

		if (strcmp(st->w[0], "on") != 0) {
			continue;
		}
		if ((st->n == ON_WORDS - 1 &&
		     !strcmp(st->w[2], b->net[n].name)) ||
		    (st->n == ON_WORDS &&
		     ((pcb_pin(b, st->w[2], &o) && same_pin(b, o, p)) ||
		      (pcb_pin(b, st->w[3], &o) && same_pin(b, o, p))))) {
			return 1;
		}
	}
	return n < 0 || b->net[n].plane >= 0 || pcb_net_area(b, n);
}

int pcb_net_area(const struct pcb *b, int n)
{
	for (size_t l = 0; n >= 0 && l < b->nregion; l++) {
		if (b->region[l].area && b->region[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// Faults a via statement of a pin an earlier one names too: the last
// would hold, the earlier said for nothing.
static void via_twice(struct pcb *b, size_t i)
{
	const struct pcb_stmt *st = &b->stmt[i];
	struct pcb_end p = { 0, 0 };

	if (!pcb_pin(b, st->w[1], &p)) {
		return;
	}
	for (size_t j = 0; j < i; j++) {
		const struct pcb_stmt *o = &b->stmt[j];
		struct pcb_end e = { 0, 0 };

		if (o->n > 1 && !strcmp(o->w[0], "via") &&
		    pcb_pin(b, o->w[1], &e) && same_pin(b, e, p)) {
			pcb_error(b, st->line,
				  "via %s: its via is said by line %d too",
				  st->w[1], o->line);
			return;
		}
	}
}

static void read_vias(struct pcb *b)
{
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };
		double d[2] = { 0, 0 };

		if (strcmp(st->w[0], "via") != 0) {
			continue;
		}
		if (st->n > 1) {
			via_twice(b, i);
		}
		if (pcb_is_via_by(st)) {
			read_via_by(b, st);
		} else if (!pcb_is_via(st)) {
			pcb_error(b, st->line,
				  "via PIN, via PIN WAY, via PIN WAY DIST, via "
				  "PIN at DX DY of PART, or via PIN by PIN2");
		} else if (st->n == 3 && strcmp(st->w[2], "right") != 0 &&
			   strcmp(st->w[2], "up") != 0 &&
			   strcmp(st->w[2], "left") != 0 &&
			   strcmp(st->w[2], "down") != 0) {
			pcb_error(b, st->line,
				  "via PIN WAY: WAY right, up, left or down, "
				  "not %s; via PIN with no way takes the "
				  "shortest that fits",
				  st->w[2]);
		} else if (st->n == VIA_AT_WORDS &&
			   (!pcb_pin(b, st->w[1], &p) ||
			    !number(st->w[3], &d[0]) ||
			    !number(st->w[4], &d[1]) ||
			    part_named(b, st->w[6]) < 0)) {
			pcb_error(b, st->line,
				  "via PIN at DX DY of PART: a pin, the point "
				  "of the via in mm in PART's frame, and a "
				  "part");
		} else if (st->n == 4 && (!pcb_pin(b, st->w[1], &p) ||
					  (strcmp(st->w[2], "right") != 0 &&
					   strcmp(st->w[2], "up") != 0 &&
					   strcmp(st->w[2], "left") != 0 &&
					   strcmp(st->w[2], "down") != 0) ||
					  isnan(pcb_via_dist(st)))) {
			pcb_error(b, st->line,
				  "via PIN WAY DIST: a pin, right, up, left or "
				  "down, and the distance of the via from the "
				  "pad's center, in mm (above 0, below %g)",
				  (double)VIA_DIST_MAX);
		} else if (pcb_pin(b, st->w[1], &p) &&
			   !via_to_turn(b, p, pcb_net_of(b, p.part, p.pad))) {
			char *all = pcb_words(st->w, st->n);

			pcb_error(b, st->line,
				  "%s: %s has no via to turn: a via statement "
				  "turns a pad's via to its net's plane, or "
				  "gives it one to its net's areas, and net %s "
				  "has neither; a via to another layer is made "
				  "by on LAYER PIN PIN",
				  all, st->w[1],
				  b->net[pcb_net_of(b, p.part, p.pad)].name);
			free(all);
		}
	}
}

// Whether box c, grown by g, meets box d.
static int boxes_meet(const double c[4], double g, const double d[4])
{
	return c[0] - g <= d[2] && c[2] + g >= d[0] && c[1] - g <= d[3] &&
	       c[3] + g >= d[1];
}

// Takes into s what is cut from region r near box c: the pads, holes,
// tracks and vias of the other nets on its layer, each grown by the
// clearance (a pad by its shape, its corners round; a track a stadium
// along each segment; a via and a round pad a disk), and the plated
// holes of the other nets and all unplated holes by rule holegap (an
// unplated hole, of an area on an outer layer, no less than its
// keep-out); and of a region of a plane the pads of its net it
// relieves.
static void pour_cuts(const struct pcb *b, const struct pcb_region *r,
		      const double c[4], struct pg_set *s)
{
	double g = b->clearance;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot sp;
			struct pcb_disk d;
			int n = pcb_net_of(b, q, k);
			double t[4];

			pcb_spot(b, p, k, &sp);
			// No area of another net under a screw's head or washer,
			// on the outer layers.
			if (r->area && n != r->net &&
			    (r->layer == 0 || r->layer + 1 == (int)b->nlayer) &&
			    pcb_keepout(b, p, k, &d)) {
				const double at[4] = { d.x, d.y, d.x, d.y };

				if (boxes_meet(at, d.r, c)) {
					pg_disk(s, d.x, d.y, d.r);
				}
			}
			t[0] = sp.x - (sp.w / 2);
			t[1] = sp.y - (sp.h / 2);
			t[2] = sp.x + (sp.w / 2);
			t[3] = sp.y + (sp.h / 2);
			if ((sp.layer >= 0 && sp.layer != r->layer) ||
			    (n >= 0 && n == r->net &&
			     (r->area || !pcb_relieved(b, q, k))) ||
			    !boxes_meet(t, g, c)) {
				continue;
			}
			if (sp.shape == PAD_CIRCLE) {
				pg_disk(s, sp.x, sp.y, (sp.w / 2) + g);
			} else if (sp.shape == PAD_OVAL) {
				double xy[4];
				double ro = 0;

				(void)pcb_spot_oval(&sp, xy, &ro);
				pg_stadium(s, xy, ro + g);
			} else {
				pg_box(s, t, g);
			}
			if (sp.layer < 0 &&
			    (sp.drill / 2) + b->holegap >
				    (fmin(sp.w, sp.h) / 2) + g) {
				pg_disk(s, sp.x, sp.y,
					(sp.drill / 2) + b->holegap);
			}
		}
		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_disk d;
			double at[4];

			pcb_npth_at(p, k, &d);
			d.r += b->holegap;
			if (r->area &&
			    (r->layer == 0 || r->layer + 1 == (int)b->nlayer)) {
				struct pcb_disk e;

				if (pcb_npth_keepout(p, k, &e)) {
					d.r = fmax(d.r, e.r);
				}
			}
			at[0] = at[2] = d.x;
			at[1] = at[3] = d.y;
			if (boxes_meet(at, d.r, c)) {
				pg_disk(s, d.x, d.y, d.r);
			}
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		double w = (t->w / 2) + g;

		for (size_t j = 1;
		     t->net != r->net && t->layer == r->layer && j < t->n;
		     j++) {
			const double *e = &t->xy[(2 * j) - 2];
			const double d[4] = { fmin(e[0], e[2]),
					      fmin(e[1], e[3]),
					      fmax(e[0], e[2]),
					      fmax(e[1], e[3]) };

			if (boxes_meet(d, w, c)) {
				pg_stadium(s, e, w);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double d[4] = { v->x, v->y, v->x, v->y };

		double vr = fmax((v->dia / 2) + g, (v->drill / 2) + b->holegap);

		if (v->net != r->net && boxes_meet(d, vr, c)) {
			pg_disk(s, v->x, v->y, vr);
		}
	}
}

double pcb_relief(const struct pcb *b, const struct pcb_region *r, size_t q,
		  size_t k, struct pg_set *gap, struct pg_set *spokes,
		  double in[PCB_SPOKES][2], double out[PCB_SPOKES][2])
{
	struct pcb_spot s;
	double g = b->thermalgap;
	double w = 0;
	int round = 0;

	pcb_spot(b, &b->part[q], k, &s);
	round = s.shape == PAD_CIRCLE;
	if (round) {
		pg_disk(gap, s.x, s.y, (s.w / 2) + g);
	} else if (s.shape == PAD_OVAL) {
		double xy[4];
		double ro = 0;

		(void)pcb_spot_oval(&s, xy, &ro);
		pg_stadium(gap, xy, ro + g);
	} else {
		const double c[4] = { s.x - (s.w / 2), s.y - (s.h / 2),
				      s.x + (s.w / 2), s.y + (s.h / 2) };

		pg_box(gap, c, g);
	}
	w = fmin(b->spokewidth, fmin(s.w, s.h));
	if (r->area && b->fillwidth > 0 && w < b->fillwidth) {
		return 0;
	}
	for (int i = 0; i < PCB_SPOKES; i++) {
		// Along x and y, or of a round pad at 45 degrees.
		double a = (i * HALF_PI) + (round ? HALF_PI / 2 : 0);
		double dx = cos(a);
		double dy = sin(a);
		double e =
			round ? s.w / 2 :
				fmin(fabs(dx) > EPS ? s.w / 2 / fabs(dx) : FAR,
				     fabs(dy) > EPS ? s.h / 2 / fabs(dy) : FAR);
		double len = e + g + w;
		const double xy[2 * BOX_PTS] = {
			s.x - (dy * w / 2),
			s.y + (dx * w / 2),
			s.x + (dy * w / 2),
			s.y - (dx * w / 2),
			s.x + (dx * len) + (dy * w / 2),
			s.y + (dy * len) - (dx * w / 2),
			s.x + (dx * len) - (dy * w / 2),
			s.y + (dy * len) + (dx * w / 2),
		};

		pg_poly(spokes, xy, BOX_PTS);
		in[i][0] = s.x + (dx * (e + (g / 2)));
		in[i][1] = s.y + (dy * (e + (g / 2)));
		out[i][0] = s.x + (dx * (e + g + (w / 2)));
		out[i][1] = s.y + (dy * (e + g + (w / 2)));
	}
	return w;
}

// Takes into s the thermal reliefs of region r near box c: of each pad
// it joins by spokes (pcb_spoked), its gap less the spokes of them all.
static void pour_reliefs(const struct pcb *b, const struct pcb_region *r,
			 const double c[4], struct pg_set *s)
{
	struct pg_set gap = { NULL, 0, 0 };
	struct pg_set spokes = { NULL, 0, 0 };
	struct pg_set less = { NULL, 0, 0 };
	double in[PCB_SPOKES][2];
	double out[PCB_SPOKES][2];

	for (size_t q = 0; r->net >= 0 && q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot sp;
			double t[4];

			if (!pcb_spoked(b, r, q, k)) {
				continue;
			}
			pcb_spot(b, p, k, &sp);
			t[0] = sp.x - (sp.w / 2);
			t[1] = sp.y - (sp.h / 2);
			t[2] = sp.x + (sp.w / 2);
			t[3] = sp.y + (sp.h / 2);
			if (boxes_meet(t, b->thermalgap, c)) {
				(void)pcb_relief(b, r, q, k, &gap, &spokes, in,
						 out);
			}
		}
	}
	if (gap.n) {
		less = pg_op(&gap, &spokes, PG_DIFF);
		pg_add(s, &less);
	}
	pg_free(&gap);
	pg_free(&spokes);
	pg_free(&less);
}

// Takes into s the cutouts of the board grown by e: each the box of its
// corners' centers grown by their radius and e.
static void pour_cutouts(const struct pcb *b, double e, struct pg_set *s)
{
	for (size_t k = 0; k < b->ncut; k++) {
		const double *c = b->cut[k];
		double cr =
			fmin(b->cutr[k], fmin(c[2] - c[0], c[3] - c[1]) / 2);
		const double in[4] = { c[0] + cr, c[1] + cr, c[2] - cr,
				       c[3] - cr };

		pg_box(s, in, cr + e);
	}
}

// The box of the rings of s, in mm, into c.
static void set_box(const struct pg_set *s, double c[4])
{
	c[0] = c[1] = FAR;
	c[2] = c[3] = -FAR;
	for (size_t i = 0; i < s->n; i++) {
		c[0] = fmin(c[0], (double)s->r[i].box[0] * PG_UNIT);
		c[1] = fmin(c[1], (double)s->r[i].box[1] * PG_UNIT);
		c[2] = fmax(c[2], (double)s->r[i].box[2] * PG_UNIT);
		c[3] = fmax(c[3], (double)s->r[i].box[3] * PG_UNIT);
	}
}

// Takes into s the pieces of a kept grown by g, as far as they reach
// box c: each ring of them that comes within g of c, and a stadium
// along each of its edges that does; the rest is off c.
static void kept_grown(const struct pcb_area *a, double g, const double c[4],
		       struct pg_set *s)
{
	for (size_t i = 0; i < a->cut.n; i++) {
		const struct pg_ring *r = &a->cut.r[i];
		struct pg_set one = { &a->cut.r[i], 1, 0 };
		double rb[4];

		set_box(&one, rb);
		if (!a->kept[r->piece] || !boxes_meet(rb, g, c)) {
			continue;
		}
		pg_add(s, &one);
		for (size_t j = 0; j < r->n; j++) {
			const struct pg_pt *u = &r->p[j];
			const struct pg_pt *v = &r->p[(j + 1) % r->n];
			const double xy[4] = { (double)u->x * PG_UNIT,
					       (double)u->y * PG_UNIT,
					       (double)v->x * PG_UNIT,
					       (double)v->y * PG_UNIT };
			const double e[4] = { fmin(xy[0], xy[2]),
					      fmin(xy[1], xy[3]),
					      fmax(xy[0], xy[2]),
					      fmax(xy[1], xy[3]) };

			if (boxes_meet(e, g, c)) {
				pg_stadium(s, xy, g);
			}
		}
	}
}

// The statement's own shape of region r: an area's polygon or box, or a
// region's box as cut.
static void pour_shape(const struct pcb *b, const struct pcb_region *r,
		       struct pg_set *s)
{
	long q = r->poly ? part_named(b, r->thing[0]) : -1;

	if (!r->area) {
		pg_add(s, &r->cut);
	} else if (!r->poly) {
		pg_box(s, r->box, 0);
	} else if (q >= 0) {
		double *xy = pcb_alloc((2 * r->npoly + 1) * sizeof *xy);

		for (size_t i = 0; i < r->npoly; i++) {
			struct pcb_pt p = poly_at(r, &b->part[q], i);

			xy[2 * i] = p.x;
			xy[(2 * i) + 1] = p.y;
		}
		pg_poly(s, xy, r->npoly);
		free(xy);
	}
}

void pcb_pad_pieces(const struct pcb *b, const struct pg_set *cut, int layer,
		    struct pcb_end e, char *on)
{
	struct pcb_spot s;
	struct pg_set core = { NULL, 0, 0 };
	struct pg_ring *rs = NULL;
	double d = 0;
	double c[4];

	if (!b->part[e.part].placed) {
		return;
	}
	pcb_spot(b, &b->part[e.part], e.pad, &s);
	if (s.layer >= 0 && s.layer != layer) {
		return;
	}
	d = fmin(b->clearance, fmin(s.w, s.h) / 4);
	c[0] = s.x - (s.w / 2) + d;
	c[1] = s.y - (s.h / 2) + d;
	c[2] = s.x + (s.w / 2) - d;
	c[3] = s.y + (s.h / 2) - d;
	if (s.shape == PAD_CIRCLE) {
		pg_disk(&core, s.x, s.y, (s.w / 2) - d);
	} else if (s.shape == PAD_OVAL) {
		double xy[4];
		double ro = 0;

		(void)pcb_spot_oval(&s, xy, &ro);
		pg_stadium(&core, xy, ro - d);
	} else {
		pg_box(&core, c, 0);
	}
	// A copy of the rings, a piece of them a set of its own: its
	// outline, then its holes.
	rs = pcb_alloc((cut->n + 1) * sizeof *rs);
	if (cut->n) {
		memcpy(rs, cut->r, cut->n * sizeof *rs);
	}
	for (size_t i = 0; i < cut->n; i++) {
		struct pg_set piece = { &rs[i], 1, 1 };
		const int64_t *o = cut->r[i].box;

		while (i + piece.n < cut->n && cut->r[i + piece.n].hole) {
			piece.n++;
		}
		if (!on[cut->r[i].piece] && (double)o[0] * PG_UNIT < c[2] &&
		    (double)o[2] * PG_UNIT > c[0] &&
		    (double)o[1] * PG_UNIT < c[3] &&
		    (double)o[3] * PG_UNIT > c[1]) {
			struct pg_set both = pg_op(&core, &piece, PG_COMMON);

			on[cut->r[i].piece] = both.n > 0;
			pg_free(&both);
		}
		i += piece.n - 1;
	}
	free(rs);
	pg_free(&core);
}

// Adds to less the rule areas forbidding pours of the net of region r
// on its layer.
static void pour_kept_out(const struct pcb *b, const struct pcb_region *r,
			  struct pg_set *less)
{
	struct pcb_rulearea *a = NULL;
	size_t n = make_ruleareas(b, &a);

	for (size_t i = 0; i < n; i++) {
		if ((a[i].forbid & PCB_KEEP_POURS) &&
		    (a[i].layer < 0 || a[i].layer == r->layer)) {
			pg_poly(less, a[i].xy, a[i].n);
		}
	}
	free_ruleareas(a, n);
}

// The copper of region r as laid, done[i] that of each region i before
// it (no rings for none).
static struct pcb_area pour(const struct pcb *b, const struct pcb_region *r,
			    const struct pcb_area *done)
{
	struct pcb_area a = { { NULL, 0, 0 }, NULL };
	struct pg_set shape = { NULL, 0, 0 };
	struct pg_set edge = { NULL, 0, 0 };
	struct pg_set on;
	struct pg_set less = { NULL, 0, 0 };
	double e = r->area ? b->edge : PCB_PLANE_INSET;
	// A block laid out alone stands in its own frame, where the
	// outline and the cutouts are not.
	int alone = b->group && !b->onboard;
	const double in[4] = { alone ? -OUT : b->board[0] + e,
			       alone ? -OUT : b->board[1] + e,
			       alone ? OUT : b->board[2] - e,
			       alone ? OUT : b->board[3] - e };
	double c[4];

	pour_shape(b, r, &shape);
	pg_box(&edge, in, 0);
	on = pg_op(&shape, &edge, PG_COMMON);
	set_box(&on, c);
	if (!alone) {
		pour_cutouts(b, e, &less);
	}
	pour_cuts(b, r, c, &less);
	pour_reliefs(b, r, c, &less);
	for (const struct pcb_region *o = b->region; r->area && o < r; o++) {
		const struct pcb_area *d = &done[o - b->region];

		if (o->area && o->layer == r->layer && d->cut.n &&
		    strcmp(o->name, r->name) != 0 &&
		    boxes_meet(o->box, 2 * pcb_zonegap(b, r->layer), c)) {
			kept_grown(d, pcb_zonegap(b, r->layer), c, &less);
		}
	}
	pour_kept_out(b, r, &less);
	a.cut = pg_op(&on, &less, PG_DIFF);
	// An area keeps no copper narrower than rule fillwidth: what a disk
	// of that width inside it covers.
	if (r->area && b->fillwidth > 0) {
		struct pg_set wide = pg_open(&a.cut, b->fillwidth / 2);
		pg_straighten(&wide, 1);

		pg_free(&a.cut);
		a.cut = wide;
	}
	a.kept = pcb_alloc(a.cut.npiece + 1);
	memset(a.kept, !r->area, a.cut.npiece + 1);
	// A piece of an area is kept by a pad or hole of its net that it
	// holds (pcb_pad_pieces), or a via of a connection of the round,
	// which joins it to a pad.
	for (size_t j = 0; r->area && r->net >= 0 && j < b->net[r->net].nend;
	     j++) {
		pcb_pad_pieces(b, &a.cut, r->layer, b->net[r->net].end[j],
			       a.kept);
	}
	for (size_t i = 0; r->area && i < b->nvia; i++) {
		long p = b->via[i].net == r->net && b->via[i].link >= 0 ?
				 pg_piece_at(&a.cut, b->via[i].x, b->via[i].y) :
				 -1;

		if (p >= 0) {
			a.kept[p] = 1;
		}
	}
	pg_free(&shape);
	pg_free(&edge);
	pg_free(&on);
	pg_free(&less);
	return a;
}

struct pcb_area *pcb_areas(const struct pcb *b, int planes)
{
	return pcb_areas_of(b, planes, NULL);
}

struct pcb_area *pcb_areas_of(const struct pcb *b, int planes, const char *need)
{
	struct pcb_area *a = pcb_alloc((b->nregion + 1) * sizeof *a);
	char *lay = pcb_alloc(b->nregion + 1);

	memset(a, 0, (b->nregion + 1) * sizeof *a);
	// An area is laid round those before it on its layer, of another
	// net, that come near it (pour): each of them is laid too.  What
	// pour takes for its box lies within the area's own, to the units
	// it rounds to.
	for (size_t i = b->nregion; i-- > 0;) {
		const struct pcb_region *r = &b->region[i];

		lay[i] = (char)(!need || need[i]);
		for (size_t j = i + 1; !lay[i] && r->area && j < b->nregion;
		     j++) {
			const struct pcb_region *o = &b->region[j];

			lay[i] = (char)(lay[j] && o->area &&
					o->layer == r->layer &&
					strcmp(o->name, r->name) != 0 &&
					boxes_meet(
						r->box,
						(2 * pcb_zonegap(b, o->layer)) +
							PG_UNIT,
						o->box));
		}
	}
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];

		if (lay[i] && !r->open && !r->whole && r->box[2] >= r->box[0] &&
		    (r->area || planes)) {
			a[i] = pour(b, r, a);
		}
	}
	free(lay);
	return a;
}

int pcb_spokes_joined(const struct pcb *b, const struct pcb_region *r,
		      const struct pcb_area *a, size_t q, size_t k, int *all)
{
	struct pcb_spot s;
	struct pg_set gap = { NULL, 0, 0 };
	struct pg_set spokes = { NULL, 0, 0 };
	struct pg_set shape = { NULL, 0, 0 };
	struct pcb_area near = { { NULL, 0, 0 }, NULL };
	double in[PCB_SPOKES][2];
	double out[PCB_SPOKES][2];
	int held = 0;
	int inside = 1;

	pcb_spot(b, &b->part[q], k, &s);
	if (r->area) {
		pour_shape(b, r, &shape);
		inside = pg_piece_at(&shape, s.x, s.y) >= 0;
		pg_free(&shape);
	} else if (!r->whole) {
		inside = pcb_region_holds(b, r, s.x, s.y, 0);
	}
	*all = -1;
	if (!inside) {
		return 0;
	}
	*all = pcb_relief(b, r, q, k, &gap, &spokes, in, out) > 0 ? PCB_SPOKES :
								    0;
	if (!a) {
		// The plane round the pad as drawn: a region of a box that
		// holds the relief and some way past it.
		struct pcb_region here = *r;
		double m = (fmax(s.w, s.h) / 2) + b->thermalgap +
			   (2 * b->spokewidth);
		const double c[4] = { s.x - m, s.y - m, s.x + m, s.y + m };

		here.whole = 0;
		here.area = 0;
		here.cut = (struct pg_set){ NULL, 0, 0 };
		pg_box(&here.cut, c, 0);
		near = pour(b, &here, NULL);
		pg_free(&here.cut);
		a = &near;
	}
	for (int i = 0; i < *all; i++) {
		long p = pg_piece_at(&a->cut, in[i][0], in[i][1]);
		long o = pg_piece_at(&a->cut, out[i][0], out[i][1]);

		held += p >= 0 && p == o && a->kept[p];
	}
	pg_free(&gap);
	pg_free(&spokes);
	pg_free(&near.cut);
	free(near.kept);
	return held;
}

void pcb_free_areas(const struct pcb *b, struct pcb_area *a)
{
	for (size_t i = 0; a && i < b->nregion; i++) {
		pg_free(&a[i].cut);
		free(a[i].kept);
	}
	free(a);
}

// Reads the section of the group of the layout into b.
static void read_section(struct pcb *b, FILE *layout, const char *group)
{
	FILE *mine = sections(b, layout, group);

	read_lock(b, mine);
	(void)fclose(mine);
}

long pcb_block_stmt(const struct pcb *b, const char *name)
{
	long best = -1;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    strchr(st->w[1], '.') && of_group(name, st->w[1]) &&
		    (best < 0 || depth(st->w[1]) > depth(b->stmt[best].w[1]))) {
			best = (long)i;
		}
	}
	return best;
}

int pcb_fixed_in(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "fix") && st->n >= 2 &&
		    of_group(st->w[1], group) && part_named(b, st->w[1]) >= 0) {
			return 1;
		}
	}
	for (size_t i = 0; i < b->nrooted; i++) {
		if (!strcmp(b->rooted[i], group) ||
		    of_group(b->rooted[i], group)) {
			return 1;
		}
	}
	return 0;
}

// The group of a part's name below its page (PAGE.GROUP of
// PAGE.GROUP...PART) into g, n long; 0 for a part of no group.
static int top_group(const char *name, char *g, size_t n)
{
	const char *dot = strchr(name, '.');

	dot = dot ? strchr(dot + 1, '.') : NULL;
	if (!dot || (size_t)(dot - name) >= n) {
		return 0;
	}
	memcpy(g, name, (size_t)(dot - name));
	g[dot - name] = 0;
	return 1;
}

// The faults of a layout made in one go: a part of a group of the
// schematic placed by a place statement in the board's round, in no
// block, told once for each group below the page; and a block of a
// page, which is no group.  Either keeps the board's round from being
// laid out (loose).
static void loose_parts(struct pcb *b)
{
	char **told = NULL;
	size_t ntold = 0;

	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		long k = st->n >= 2 ? part_named(b, st->w[1]) : -1;
		char g[WHY_LEN];
		int again = 0;

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    !strchr(st->w[1], '.')) {
			b->loose = 1;
			pcb_error(b, st->line,
				  "block %s: %s is a page, not a group; write "
				  "a block for each group of it",
				  st->w[1], st->w[1]);
			continue;
		}
		if (strcmp(st->w[0], "place") != 0 || k < 0 ||
		    !top_group(st->w[1], g, sizeof g) ||
		    pcb_block_stmt(b, st->w[1]) >= 0) {
			continue;
		}
		b->loose = 1;
		for (size_t j = 0; j < ntold; j++) {
			again = again || !strcmp(told[j], g);
		}
		if (again) {
			continue;
		}
		told = (char **)pcb_grow((void *)told, ntold, sizeof *told);
		told[ntold++] = pcb_strdup(g);
		pcb_error(b, st->line,
			  "%s (%s) is placed in the board's round, but its "
			  "group %s is no block; a board is laid out block "
			  "by block (pcb(5), Blocks): write \"block %s\" and "
			  "lay it out first: pcbplace %s",
			  st->w[1], pcb_ref(&b->part[k]), g, g, g);
	}
	for (size_t j = 0; j < ntold; j++) {
		free(told[j]);
	}
	free((void *)told);
}

int pcb_net_routed(const struct pcb *b, const char *scope, size_t n)
{
	int own = !scope;
	int top = scope && b->onboard && pcb_block_stmt(b, scope) < 0;

	for (size_t j = 0; scope && j < b->net[n].nend; j++) {
		const struct pcb_part *q = &b->part[b->net[n].end[j].part];

		if (of_group(q->name, scope)) {
			own = 1;
		} else if (!top || !q->outside ||
			   pcb_block_stmt(b, q->name) >= 0) {
			return 0;
		}
	}
	return own;
}

// The group of the deepest block holding name, or NULL.
static const char *home_block(const struct pcb *b, const char *name)
{
	long s = pcb_block_stmt(b, name);

	return s < 0 ? NULL : b->stmt[s].w[1];
}

// Whether part q is fixed (a fix statement places it) and not of group.
static int fixed_outside(const struct pcb *b, size_t q, const char *group)
{
	const struct pcb_stmt *st = pcb_placed_by(b, q);

	return st && !strcmp(st->w[0], "fix") &&
	       !of_group(b->part[q].name, group);
}

// Whether group is a copy (block GROUP as SRC) or in one.
static int block_in_copy(const struct pcb *b, const char *group)
{
	for (size_t c = 0; c < b->ncopy; c++) {
		if (!strcmp(group, b->copy[c].group) ||
		    of_group(group, b->copy[c].group)) {
			return 1;
		}
	}
	return 0;
}

int pcb_round_knows(const struct pcb *b, const char *thing, const char *home)
{
	struct pcb_end at = { 0, 0 };
	long q = -1;

	if (!home || of_group(thing, home)) {
		return 1;
	}
	q = part_named(b, thing);
	if (q < 0 && pcb_pin(b, thing, &at)) {
		q = (long)at.part;
	}
	return q >= 0 && fixed_outside(b, (size_t)q, home) &&
	       pcb_block_stmt(b, home) < 0 && pcb_fixed_in(b, home) &&
	       !block_in_copy(b, home);
}

// Whether the round of block home, one with a fixed part and no copy,
// knows every pin statement st names, from word from to word to
// (pcb_round_knows).
static int stmt_held(const struct pcb *b, const struct pcb_stmt *st, int from,
		     int to, const char *home)
{
	for (int k = from; k < to; k++) {
		struct pcb_end at = { 0, 0 };

		if (pcb_pin(b, st->w[k], &at) &&
		    !pcb_round_knows(b, st->w[k], home)) {
			return 0;
		}
	}
	return pcb_fixed_in(b, home) && !block_in_copy(b, home);
}

const char *pcb_stmt_home(const struct pcb *b, const struct pcb_stmt *st)
{
	int track = !strcmp(st->w[0], "track");
	int from = strcmp(st->w[0], "width") != 0 && !track ? 2 : 1;
	int to = track ? 3 : st->n; // A track statement's pins alone.

	for (int j = from; j < to; j++) {
		struct pcb_end at = { 0, 0 };
		const char *home = NULL;

		if (!pcb_pin(b, st->w[j], &at)) {
			continue;
		}
		for (home = home_block(b, b->part[at.part].name); home;
		     home = home_block(b, home)) {
			if (stmt_held(b, st, from, to, home)) {
				return home;
			}
		}
	}
	return NULL;
}

// Places each part fixed outside the group laid out on the board, as
// its fix statement says: outside, so never written in the group's
// section.
static void fix_outside(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		long k = st->n >= FIX_AT_WORDS ? part_named(b, st->w[1]) : -1;
		struct pcb_part *q = NULL;

		if (strcmp(st->w[0], "fix") != 0 || k < 0 ||
		    strcmp(st->w[2], "at") != 0 || !b->part[k].fp ||
		    of_group(st->w[1], b->group)) {
			continue;
		}
		q = &b->part[k];
		q->x = strtod(st->w[3], NULL);
		q->y = strtod(st->w[4], NULL);
		q->rot = 0;
		for (int j = FIX_AT_WORDS; j + 1 < st->n; j++) {
			if (!strcmp(st->w[j], "rot")) {
				q->rot = (int)strtol(st->w[j + 1], NULL,
						     DECIMAL);
			}
		}
		q->bottom = !strcmp(st->w[st->n - 1], "bottom");
		q->placed = 1;
		q->outside = 1;
	}
}

// The record of a part in a section of the layout: where it stands, its
// turn, and the words of what placed it (nets ... by STATEMENT).
struct sec_rec {
	double x, y;
	int rot;
	char *by;
};

// The record of the part named in the section of group g (NULL, the
// board's) into r, its words allocated; 0 if the section has none.  The
// section of the round read is its own parts, as read.
static int sec_rec(const struct pcb *b, const char *g, const char *name,
		   struct sec_rec *r)
{
	size_t nl = strlen(name);
	const char *t = NULL;

	if (g ? b->group && !strcmp(g, b->group) : !b->group) {
		long q = part_named(b, name);
		const struct pcb_part *p = q >= 0 ? &b->part[q] : NULL;

		if (!p || !p->placed || p->outside || !p->by) {
			return 0;
		}
		r->x = p->x;
		r->y = p->y;
		r->rot = p->rot;
		r->by = pcb_strdup(p->by);
		return 1;
	}
	t = pcb_section(b, g ? g : "");
	while (t && *t) {
		const char *nl_at = strchr(t, '\n');
		size_t len = nl_at ? (size_t)(nl_at - t) : strlen(t);

		if (len > nl + 5 && !strncmp(t, "part ", 5) &&
		    !strncmp(t + 5, name, nl) && t[5 + nl] == ' ') {
			char *buf = pcb_alloc(len + 1);
			char **w = (char **)pcb_alloc(WORDS * sizeof *w);
			int n = 0;
			int ok = 0;

			memcpy(buf, t, len);
			buf[len] = 0;
			n = split(buf, w);
			ok = n >= PART_WORDS;
			if (ok) {
				r->x = strtod(w[LAYOUT_X], NULL);
				r->y = strtod(w[LAYOUT_X + 1], NULL);
				r->rot = (int)strtol(w[LAYOUT_X + 2], NULL,
						     DECIMAL);
				r->by = n > PART_WORDS ?
						pcb_words(w + PART_WORDS,
							  n - PART_WORDS) :
						pcb_strdup("");
			}
			free(buf);
			free((void *)w);
			return ok;
		}
		t = nl_at ? nl_at + 1 : t + len;
	}
	return 0;
}

// The word of statement st naming what it places against: the PART of
// place PART at DX DY [rot R] of PART, the THING of WAY of THING and of
// near THING, the PIN of WAY from PIN; NULL for none (a fix statement).
static const char *anchor_word(const struct pcb_stmt *st)
{
	if (!st || strcmp(st->w[0], "place") != 0 || st->n < 4) {
		return NULL;
	}
	if (!strcmp(st->w[2], "at")) {
		for (int i = 5; i + 1 < st->n; i++) {
			if (!strcmp(st->w[i], "of")) {
				return st->w[i + 1];
			}
		}
		return NULL;
	}
	if (!strcmp(st->w[2], "near") || !strcmp(st->w[2], "between")) {
		return st->w[3];
	}
	return st->n >= PLACE_OF_WORDS ? st->w[4] : NULL;
}

// The blocks laid out where they stand with no part fixed: two of
// their parts or more placed against parts fixed outside them.
static void read_rooted(struct pcb *b)
{
	size_t *n = pcb_alloc((b->nstmt + 1) * sizeof *n);
	char *fixed = pcb_alloc(b->npart + 1);

	for (size_t i = 0; i < b->nstmt; i++) {
		long q = !strcmp(b->stmt[i].w[0], "fix") && b->stmt[i].n > 1 ?
				 part_named(b, b->stmt[i].w[1]) :
				 -1;

		if (q >= 0) {
			fixed[q] = 1;
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		const char *a = anchor_word(st);
		struct pcb_end at = { 0, 0 };
		long q = a ? part_named(b, a) : -1;

		if (q < 0 && a && pcb_pin(b, a, &at)) {
			q = (long)at.part;
		}
		for (size_t g = 0; q >= 0 && fixed[q] && g < b->nstmt; g++) {
			const struct pcb_stmt *bs = &b->stmt[g];

			n[g] += !strcmp(bs->w[0], "block") && bs->n == 2 &&
				of_group(st->w[1], bs->w[1]) &&
				!of_group(b->part[q].name, bs->w[1]);
		}
	}
	for (size_t g = 0; g < b->nstmt; g++) {
		if (n[g] >= 2) {
			b->rooted = (char **)pcb_grow((void *)b->rooted,
						      b->nrooted,
						      sizeof *b->rooted);
			b->rooted[b->nrooted++] = b->stmt[g].w[1];
		}
	}
	free(fixed);
	free(n);
}

// The root of the movable block g: its part placed against what is
// outside it, by statement *by; -1 for none.
static long block_root(const struct pcb *b, const char *g,
		       const struct pcb_stmt **by)
{
	for (size_t k = 0; k < b->npart; k++) {
		const struct pcb_stmt *st = NULL;
		const char *a = NULL;

		if (!of_group(b->part[k].name, g) || !b->part[k].fp) {
			continue;
		}
		st = pcb_placed_by(b, k);
		a = anchor_word(st);
		if (a && strcmp(a, b->part[k].name) != 0 && !of_group(a, g)) {
			*by = st;
			return (long)k;
		}
	}
	return -1;
}

// How deep the places known lean on each other, at most: a chain longer
// is taken for a loop, and its places for not known.
enum { KNOWN_DEEP = 32 };

static int block_known(const struct pcb *b, const char *g, double off[2],
		       int deep);

// A part record of a section: its name (in the section's text, ended
// by a space), where it stands, its turn and side.
struct sec_part {
	const char *name;
	size_t len;
	double x, y;
	int rot, bottom;
};

static int by_sec_name(const void *lhs, const void *rhs)
{
	const struct sec_part *a = lhs;
	const struct sec_part *c = rhs;
	size_t n = a->len < c->len ? a->len : c->len;
	int d = strncmp(a->name, c->name, n);

	return d ? d : (a->len > c->len) - (a->len < c->len);
}

// The part records of section text t, in the order of their names;
// their number goes to *n.
static struct sec_part *sec_parts(const char *t, size_t *n)
{
	struct sec_part *p = NULL;

	*n = 0;
	while (t && *t) {
		const char *nl = strchr(t, '\n');
		size_t len = nl ? (size_t)(nl - t) : strlen(t);

		if (len > 5 && !strncmp(t, "part ", 5)) {
			struct sec_part q = { t + 5, 0, 0, 0, 0, 0 };
			const char *c = q.name;
			char *e = NULL;

			while ((size_t)(c - t) < len && *c != ' ') {
				c++;
			}
			q.len = (size_t)(c - q.name);
			// Past the designator: X Y ROT SIDE.
			c = strchr(c + 1, ' ');
			if (c && (size_t)(c - t) < len) {
				q.x = strtod(c, &e);
				q.y = strtod(e, &e);
				q.rot = (int)strtol(e, &e, DECIMAL);
				q.bottom = !strncmp(e, " bottom", 7);
				p = pcb_grow(p, *n, sizeof *p);
				p[(*n)++] = q;
			}
		}
		t = nl ? nl + 1 : t + len;
	}
	if (*n) {
		qsort(p, *n, sizeof *p, by_sec_name);
	}
	return p;
}

// How near two places of the layout are one, in mm: the layout writes
// 0.1 um, and a block moved whole adds the rounding of its offset.
#define SEC_SAME 2e-4

// Whether the parts q (nq of them) of a block's section stand in its
// round round's section, parts r (nr), as the block placed whole there:
// moved, unturned, all by one offset; or none of them, a block that
// round found no place for, which stands nowhere.
static int sec_holds(const struct sec_part *q, size_t nq,
		     const struct sec_part *r, size_t nr)
{
	double off[2] = { 0, 0 };
	size_t held = 0;

	for (size_t i = 0; i < nq; i++) {
		held += bsearch(&q[i], r, nr, sizeof *r, by_sec_name) ? 1 : 0;
	}
	if (!held) {
		return 1;
	}
	for (size_t i = 0; i < nq; i++) {
		const struct sec_part *at =
			bsearch(&q[i], r, nr, sizeof *r, by_sec_name);

		if (!at || at->rot != q[i].rot || at->bottom != q[i].bottom) {
			return 0;
		}
		if (!i) {
			off[0] = at->x - q[i].x;
			off[1] = at->y - q[i].y;
		} else if (fabs(at->x - q[i].x - off[0]) > SEC_SAME ||
			   fabs(at->y - q[i].y - off[1]) > SEC_SAME) {
			return 0;
		}
	}
	return 1;
}

// Whether the section of round (the board's, NULL) is current: every
// block its round places whole (its blocks in no deeper block of it)
// stands in it as the block's section has it now, so no block of it was
// laid out anew since that round ran.
static int section_current(const struct pcb *b, const char *round)
{
	const char *name = round ? round : "";
	size_t si = b->nsec;
	size_t nr = 0;
	struct sec_part *r = NULL;
	int ok = 1;

	for (size_t i = 0; i < b->nsec; i++) {
		si = !strcmp(b->sec_name[i], name) ? i : si;
	}
	if (si == b->nsec) {
		return 0;
	}
	if (si < b->nsec_now && b->sec_now[si]) {
		return b->sec_now[si] == 1;
	}
	r = sec_parts(b->sec_text[si], &nr);
	for (size_t s = 0; ok && s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		long up = -1;
		const char *t = NULL;
		struct sec_part *q = NULL;
		size_t nq = 0;

		if (strcmp(st->w[0], "block") != 0 || st->n < 2) {
			continue;
		}
		up = pcb_block_stmt(b, st->w[1]);
		if (up >= 0 ? !round || strcmp(b->stmt[up].w[1], round) != 0 :
			      round != NULL) {
			continue;
		}
		t = pcb_section(b, st->w[1]);
		q = sec_parts(t, &nq);
		ok = sec_holds(q, nq, r, nr);
		free(q);
	}
	free(r);
	if (si < b->nsec_now) {
		b->sec_now[si] = ok ? 1 : 2;
	}
	return ok;
}

// Whether the place on the board of part k is known before a round: a
// part fixed, where its fix statement puts it; of a block whose place
// is known, as the block's section has it; of no block, as the board's
// round placed it by its statement now.  Its place goes to p, its turn
// to *rot.
static int part_known(const struct pcb *b, size_t k, double p[2], int *rot,
		      int deep)
{
	const struct pcb_stmt *st = pcb_placed_by(b, k);
	long s = pcb_block_stmt(b, b->part[k].name);
	const char *g = s >= 0 ? b->stmt[s].w[1] : NULL;
	double off[2] = { 0, 0 };
	struct sec_rec r = { 0, 0, 0, NULL };
	int ok = 0;

	if (st && !strcmp(st->w[0], "fix") && st->n >= FIX_AT_WORDS &&
	    !strcmp(st->w[2], "at")) {
		p[0] = strtod(st->w[3], NULL);
		p[1] = strtod(st->w[4], NULL);
		*rot = 0;
		for (int j = FIX_AT_WORDS; j + 1 < st->n; j++) {
			if (!strcmp(st->w[j], "rot")) {
				*rot = (int)strtol(st->w[j + 1], NULL, DECIMAL);
			}
		}
		return 1;
	}
	if (deep > KNOWN_DEEP || !st ||
	    (g && !block_known(b, g, off, deep + 1)) ||
	    !sec_rec(b, g, b->part[k].name, &r)) {
		return 0;
	}
	ok = 1;
	if (!g) {
		char *by = pcb_by(b, k, st);

		ok = !strcmp(by, r.by);
		free(by);
	}
	p[0] = r.x + off[0];
	p[1] = r.y + off[1];
	*rot = r.rot;
	free(r.by);
	return ok;
}

// Whether the place on the board of block g is known before its round,
// and by how much its section is moved there, into off: a block with a
// fixed part, its section on the board; a movable block whose root (at
// the origin of its section) stands at an offset of a part whose place
// is known; or one whose root the section of the round round it (the
// board's, or its block's, of a place known) holds where the root's
// statement now placed it, that section current (section_current).
// Never a copy, nor a group in one.
static int block_known(const struct pcb *b, const char *g, double off[2],
		       int deep)
{
	const struct pcb_stmt *st = NULL;
	long k = -1;
	long s = -1;
	const char *round = NULL;
	double up[2] = { 0, 0 };
	struct sec_rec r = { 0, 0, 0, NULL };
	char *by = NULL;
	int ok = 0;

	off[0] = off[1] = 0;
	if (deep > KNOWN_DEEP || copy_of(b, g) || no_pass(b, g)) {
		return 0;
	}
	if (pcb_fixed_in(b, g)) {
		return 1;
	}
	k = block_root(b, g, &st);
	if (k < 0) {
		return 0;
	}
	if (!strcmp(st->w[2], "at") && st->n >= PLACE_OF_WORDS) {
		long a = part_named(b, anchor_word(st));
		double pa[2] = { 0, 0 };
		int ra = 0;
		struct pcb_pt d = { strtod(st->w[3], NULL),
				    strtod(st->w[4], NULL) };

		if (a < 0 || !part_known(b, (size_t)a, pa, &ra, deep + 1)) {
			return 0;
		}
		d = turn(ra, d);
		off[0] = pa[0] + d.x;
		off[1] = pa[1] + d.y;
		return 1;
	}
	s = pcb_block_stmt(b, g);
	round = s >= 0 ? b->stmt[s].w[1] : NULL;
	if ((round && !block_known(b, round, up, deep + 1)) ||
	    !section_current(b, round) ||
	    !sec_rec(b, round, b->part[k].name, &r)) {
		return 0;
	}
	by = pcb_by(b, (size_t)k, st);
	ok = !strcmp(by, r.by);
	off[0] = r.x + up[0];
	off[1] = r.y + up[1];
	free(by);
	free(r.by);
	return ok;
}

static int block_leans(const struct pcb *b, const char *o, const char *g,
		       int deep);

// Whether the place of thing a, a word naming what a part is placed
// against, leans on the parts of group g: a is of g, or holds it (a
// group's box), or its place leans so (block_leans); of a part of no
// block, by what its statement places it against.  out is the block
// whose root a is placed against, whose own parts lean on its place.
static int thing_leans(const struct pcb *b, const char *a, const char *g,
		       const char *out, int deep)
{
	long q = -1;
	long s = -1;
	const struct pcb_stmt *st = NULL;

	if (!a || deep > KNOWN_DEEP) {
		return 0;
	}
	if (!strcmp(a, g) || of_group(a, g) || of_group(g, a)) {
		return 1;
	}
	q = part_named(b, a);
	if (q < 0) {
		// A pin, PART.PIN, leans as its part does.
		const char *dot = strrchr(a, '.');
		char *part = dot ? pcb_strdup(a) : NULL;

		if (part) {
			part[dot - a] = 0;
			q = part_named(b, part);
			free(part);
		}
	}
	for (size_t i = 0; q < 0 && i < b->nstmt; i++) {
		// A block named whole: its box leans as its place does.
		if (!strcmp(b->stmt[i].w[0], "block") && b->stmt[i].n >= 2 &&
		    !strcmp(b->stmt[i].w[1], a)) {
			return block_leans(b, a, g, deep + 1);
		}
	}
	s = pcb_block_stmt(b, q >= 0 ? b->part[q].name : a);
	if (s >= 0 && !(out && (!strcmp(b->stmt[s].w[1], out) ||
				of_group(out, b->stmt[s].w[1])))) {
		return block_leans(b, b->stmt[s].w[1], g, deep + 1);
	}
	if (q < 0) {
		return 0;
	}
	// A part fixed is placed against nothing.
	st = pcb_placed_by(b, (size_t)q);
	return thing_leans(b, anchor_word(st), g, out, deep + 1);
}

// Whether the place of block o leans on the parts of group g: a block
// with no fixed part whose root, or the root of a block that holds it,
// is placed against a thing whose place does (thing_leans).
static int block_leans(const struct pcb *b, const char *o, const char *g,
		       int deep)
{
	const struct pcb_stmt *st = NULL;
	long s = pcb_block_stmt(b, o);

	if (deep > KNOWN_DEEP || pcb_fixed_in(b, o)) {
		return 0;
	}
	if (s >= 0 && block_leans(b, b->stmt[s].w[1], g, deep + 1)) {
		return 1;
	}
	return block_root(b, o, &st) >= 0 &&
	       thing_leans(b, anchor_word(st), g, o, deep + 1);
}

// Faults block g if its root stands at an offset of a part of another
// block whose place is not known yet: that block's round has not run,
// or ran on what has changed since, and the order of the rounds is the
// schematic's (schgroups).
static void anchor_unknown(struct pcb *b, const char *g)
{
	const struct pcb_stmt *st = NULL;
	long k = block_root(b, g, &st);
	long a = k >= 0 && !strcmp(st->w[2], "at") ?
			 part_named(b, anchor_word(st)) :
			 -1;
	long s = a >= 0 ? pcb_block_stmt(b, b->part[a].name) : -1;
	const char *h = s >= 0 ? b->stmt[s].w[1] : NULL;
	double p[2];
	int rot = 0;

	if (h && !of_group(g, h) && !part_known(b, (size_t)a, p, &rot, 0)) {
		// Of two depths, schgroups lays out the deeper first.
		int later = depth(h) < depth(g);

		pcb_error(b, st->line,
			  "%s (%s) stands at an offset of %s (%s), whose block "
			  "%s has no current section in the layout: lay out %s "
			  "first, %s",
			  b->part[k].name, pcb_ref(&b->part[k]),
			  b->part[a].name, pcb_ref(&b->part[a]), h, h,
			  later ? "which schgroups(1) puts after this one, "
				  "as it is shallower; or place this root of "
				  "a part laid out before it" :
				  "or move it before this one in the "
				  "schematic");
	}
}

int pcb_sees(const struct pcb *b, const char *g, const char *o)
{
	double off[2];

	if (!strcmp(g, o) || of_group(o, g) || of_group(g, o) ||
	    !block_known(b, g, off, 0) || !block_known(b, o, off, 0)) {
		return 0;
	}
	// Placing the parts of g anew, its round knows no place that leans
	// on them: the layout has it from their places before.
	if (b->placing && block_leans(b, o, g, 0)) {
		return 0;
	}
	// A block in another that the round sees is seen in that one's
	// section.
	for (size_t s = 0; s < b->nown; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    of_group(o, st->w[1]) && pcb_sees(b, g, st->w[1])) {
			return 0;
		}
	}
	return 1;
}

// Whether the parts q (nq of them) of a block's section all stand in
// the parts r (nr) of the section round it, moved unturned by one
// offset, which goes to off; 0 if any stands elsewhere or not at all.
static int sec_moved(const struct sec_part *q, size_t nq,
		     const struct sec_part *r, size_t nr, double off[2])
{
	for (size_t i = 0; i < nq; i++) {
		const struct sec_part *at =
			bsearch(&q[i], r, nr, sizeof *r, by_sec_name);

		if (!at || at->rot != q[i].rot || at->bottom != q[i].bottom) {
			return 0;
		}
		if (!i) {
			off[0] = at->x - q[i].x;
			off[1] = at->y - q[i].y;
		} else if (fabs(at->x - q[i].x - off[0]) > SEC_SAME ||
			   fabs(at->y - q[i].y - off[1]) > SEC_SAME) {
			return 0;
		}
	}
	return nq > 0;
}

// The part records of the board's section as read: its parts placed.
static struct sec_part *board_parts(const struct pcb *b, size_t *n)
{
	struct sec_part *p = pcb_alloc((b->npart + 1) * sizeof *p);

	*n = 0;
	for (size_t i = 0; i < b->npart; i++) {
		const struct pcb_part *q = &b->part[i];

		if (q->placed && !q->outside) {
			p[(*n)++] = (struct sec_part){ q->name, strlen(q->name),
						       q->x,	q->y,
						       q->rot,	q->bottom };
		}
	}
	if (*n) {
		qsort(p, *n, sizeof *p, by_sec_name);
	}
	return p;
}

// By how much the section of block g is moved on the board as the
// layout has it now, into off: as the section of the round round it
// holds it whole, plus that section's own; else, but for a copy or a
// group in one, none for a block with a fixed part, or as block_known
// has it.  0 if not known: a block was laid out anew since the round
// round it ran, whose name goes to *why.
static int sec_offset(const struct pcb *b, const char *g,
		      const struct sec_part *top, size_t ntop, double off[2],
		      const char **why, int deep)
{
	int held = 0;

	long s = pcb_block_stmt(b, g);
	const char *up = s >= 0 ? b->stmt[s].w[1] : NULL;
	double o[2] = { 0, 0 };
	struct sec_part *q = NULL;
	struct sec_part *r = NULL;
	size_t nq = 0;
	size_t nr = 0;
	int ok = 0;

	off[0] = off[1] = 0;
	if (deep > KNOWN_DEEP) {
		return 0;
	}
	q = sec_parts(pcb_section(b, g), &nq);
	r = up ? sec_parts(pcb_section(b, up), &nr) : NULL;
	held = sec_moved(q, nq, up ? r : top, up ? nr : ntop, off);
	ok = held && (!up || sec_offset(b, up, top, ntop, o, why, deep + 1));
	free(q);
	free(r);
	if (ok) {
		off[0] += o[0];
		off[1] += o[1];
		return 1;
	}
	off[0] = off[1] = 0;
	if (!block_in_copy(b, g) &&
	    (pcb_fixed_in(b, g) || block_known(b, g, off, 0))) {
		return 1;
	}
	if (!held) {
		*why = g;
	}
	return 0;
}

struct pcb_stale *pcb_newest(struct pcb *b, size_t *n)
{
	size_t ntop = 0;
	struct sec_part *top = board_parts(b, &ntop);
	// Each part's newest place, whether known, and whether it differs.
	struct sec_part *at = pcb_alloc((b->npart + 1) * sizeof *at);
	char *how = pcb_alloc(b->npart + 1);
	struct pcb_stale *stale = pcb_alloc((b->npart + 1) * sizeof *stale);

	*n = 0;
	for (size_t k = 0; k < b->npart; k++) {
		const struct pcb_part *p = &b->part[k];
		struct sec_part want = { p->name, strlen(p->name), 0, 0, 0, 0 };
		const struct sec_part *rec = NULL;
		struct sec_part *q = NULL;
		size_t nq = 0;
		long s = pcb_block_stmt(b, p->name);
		double off[2] = { 0, 0 };
		const char *why = NULL;

		if (!p->fp || p->unplaced) {
			continue;
		}
		// The deepest block whose section holds the part.
		for (; s >= 0; s = pcb_block_stmt(b, b->stmt[s].w[1])) {
			q = sec_parts(pcb_section(b, b->stmt[s].w[1]), &nq);
			rec = bsearch(&want, q, nq, sizeof *q, by_sec_name);
			if (rec) {
				break;
			}
			free(q);
			q = NULL;
		}
		if (!rec) {
			continue;
		}
		if (sec_offset(b, b->stmt[s].w[1], top, ntop, off, &why, 0)) {
			at[k] = *rec;
			at[k].x += off[0];
			at[k].y += off[1];
			how[k] = !p->placed || p->rot != at[k].rot ||
				 p->bottom != at[k].bottom ||
				 fabs(p->x - at[k].x) > SEC_SAME ||
				 fabs(p->y - at[k].y) > SEC_SAME;
		} else if (p->placed) {
			stale[(*n)++] = (struct pcb_stale){ k, why };
		}
		free(q);
	}
	for (size_t k = 0; k < b->npart; k++) {
		struct pcb_part *p = &b->part[k];

		if (how[k]) {
			p->x = at[k].x;
			p->y = at[k].y;
			p->rot = at[k].rot;
			p->bottom = at[k].bottom;
			p->placed = 1;
		}
	}
	free(how);
	free(at);
	free(top);
	return stale;
}

// Whether the pad of key (PART.PAD) of a part placed stands elsewhere
// than at x y, its center by the layout's record of the pad, the part
// moved by d since; 0 if no part placed has the pad.
static int pad_moved(const struct pcb *b, const char *key, double x, double y,
		     const double d[2])
{
	const char *dot = strrchr(key, '.');
	char *part = dot ? pcb_strdup(key) : NULL;
	long q = -1;

	if (!part) {
		return 0;
	}
	part[dot - key] = 0;
	q = part_named(b, part);
	free(part);
	for (size_t k = 0; q >= 0 && b->part[q].placed && b->part[q].fp &&
			   k < b->part[q].fp->npad;
	     k++) {
		char *pk = pad_key(&b->part[q], k);
		int same = !strcmp(pk, key);

		free(pk);
		if (same) {
			struct pcb_spot sp;

			pcb_spot(b, &b->part[q], k, &sp);
			return fabs(sp.x - d[0] - x) > SEC_SAME ||
			       fabs(sp.y - d[1] - y) > SEC_SAME;
		}
	}
	return 0;
}

// Whether the end key of a connection of the copper of a section, of
// the pad records pads (np of them, each pad NET KEY REF X Y W H SIDE,
// split into words), is a pad of a part of the section (its parts moved
// by d) that stands elsewhere now: the router makes the connection
// anew.  A via or plane end is none.
static int end_moved(const struct pcb *b, char ***pads, size_t np,
		     const char *key, const double d[2])
{
	for (size_t i = 0; i < np; i++) {
		if (!strcmp(pads[i][2], key)) {
			long q = -1;
			const char *dot = strrchr(key, '.');
			char *part = dot ? pcb_strdup(key) : NULL;

			if (part) {
				part[dot - key] = 0;
				q = part_named(b, part);
				free(part);
			}
			return q >= 0 &&
			       b->part[q].outside == PCB_FOREIGN_PART &&
			       pad_moved(b, key, strtod(pads[i][4], NULL),
					 strtod(pads[i][5], NULL), d);
		}
	}
	return 0;
}

// Whether pad key of net n stands elsewhere than its net's record has
// it from when its copper was made.
static int record_moved(const struct pcb *b, int n, const char *key)
{
	static const double none[2] = { 0, 0 };
	size_t len = strlen(key);

	for (size_t i = 0; b->netpad && i < b->nnetpad[n]; i++) {
		const char *p = b->netpad[n][i];

		if (!strncmp(p, key, len) && p[len] == ' ') {
			char *e = NULL;
			double x = strtod(p + len, &e);
			double y = strtod(e, NULL);

			return pad_moved(b, key, x, y, none);
		}
	}
	return 0;
}

int pcb_net_moved(const struct pcb *b, size_t k)
{
	static const double none[2] = { 0, 0 };

	for (size_t i = 0; b->netpad && i < b->nnetpad[k]; i++) {
		const char *p = b->netpad[k][i];
		size_t len = strcspn(p, " ");
		char *key = pcb_alloc(len + 1);
		char *e = NULL;
		double x = strtod(p + len, &e);
		double y = strtod(e, NULL);
		int off = 0;

		memcpy(key, p, len);
		key[len] = 0;
		off = pad_moved(b, key, x, y, none);
		free(key);
		if (off) {
			return 1;
		}
	}
	return 0;
}

int pcb_link_anew(const struct pcb *b, int l)
{
	const struct pcb_link *k = l >= 0 ? &b->link[l] : NULL;

	return k &&
	       (record_moved(b, k->net, k->a) || record_moved(b, k->net, k->b));
}

// The words of net k now (pcb_net_words), kept in words (one for each
// net, NULL until asked).
static const char *words_now(const struct pcb *b, char **words, long k)
{
	if (!words[k]) {
		words[k] = pcb_net_words(b, (size_t)k);
	}
	return words[k];
}

// Takes in, as obstacles of the round, the parts and copper of section
// t, moved by d: its parts not placed here outside (PCB_FOREIGN_PART),
// its copper of no connection here (link PCB_FOREIGN), so neither is
// written; but not the copper its block's round lays anew
// (pcb_net_stale; words, the words of each net now, words_now).
static void take_section(struct pcb *b, const char *t, const double d[2],
			 char **words)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	// The pad records of the net read, their lines and words, and
	// whether the connection read is made anew (its copper no obstacle).
	char **line = NULL;
	char ***pads = NULL;
	size_t np = 0;
	int anew = 0;
	int stale = 0;

	while (t && *t) {
		const char *nl = strchr(t, '\n');
		size_t len = nl ? (size_t)(nl - t) : strlen(t);
		struct pcb_stmt r = { w, 0, 0 };
		size_t nt = b->ntrack;
		size_t nv = b->nvia;
		long q = -1;
		const char *at = t;

		len = len < LINE - 1 ? len : LINE - 1;
		memcpy(buf, t, len);
		buf[len] = 0;
		t = nl ? nl + 1 : t + len;
		r.n = split(buf, w);
		q = r.n >= 2 ? part_named(b, w[1]) : -1;
		if (r.n >= PART_WORDS && !strcmp(w[0], "part") && q >= 0 &&
		    !b->part[q].placed) {
			layout_part(b, &r);
			b->part[q].outside = PCB_FOREIGN_PART;
			b->part[q].x += d[0];
			b->part[q].y += d[1];
		} else if (r.n >= 2 && !strcmp(w[0], "net")) {
			long k = net_named(b, w[1]);

			for (size_t i = 0; i < np; i++) {
				free(line[i]);
				free((void *)pads[i]);
			}
			np = 0;
			stale = 0;
			if (k >= 0 && r.n >= 3 && !strcmp(w[2], "by")) {
				char *by = pcb_words(w + 3, r.n - 3);

				stale = pcb_net_stale(b, (size_t)k, by,
						      words_now(b, words, k));
				free(by);
			}
			anew = stale;
		} else if (r.n == PAD_WORDS + 3 && !strcmp(w[0], "pad")) {
			line = (char **)pcb_grow((void *)line, np,
						 sizeof *line);
			pads = (char ***)pcb_grow((void *)pads, np,
						  sizeof *pads);
			line[np] = pcb_alloc(len + 1);
			memcpy(line[np], at, len);
			pads[np] = (char **)pcb_alloc(WORDS * sizeof **pads);
			(void)split(line[np], pads[np]);
			np++;
		} else if (r.n >= LINK_WORDS && !strcmp(w[0], "link")) {
			// Copper whose pads a part of the section no longer
			// has where it was made, the router makes anew.
			anew = stale || end_moved(b, pads, np, w[2], d) ||
			       end_moved(b, pads, np, w[3], d);
		} else if (anew) {
			continue;
		} else if (r.n >= TRACK_WORDS && !strcmp(w[0], "track") &&
			   (r.n - 4) % 2 == 0) {
			layout_track(b, &r, -1);
		} else if (r.n == VIA_WORDS && !strcmp(w[0], "via")) {
			layout_via(b, &r, -1);
		}
		for (; nt < b->ntrack; nt++) {
			b->track_[nt].link = PCB_FOREIGN;
			for (size_t j = 0; j < b->track_[nt].n; j++) {
				b->track_[nt].xy[2 * j] += d[0];
				b->track_[nt].xy[(2 * j) + 1] += d[1];
			}
		}
		for (; nv < b->nvia; nv++) {
			b->via[nv].link = PCB_FOREIGN;
			b->via[nv].x += d[0];
			b->via[nv].y += d[1];
		}
	}
	for (size_t i = 0; i < np; i++) {
		free(line[i]);
		free((void *)pads[i]);
	}
	free((void *)line);
	free((void *)pads);
	free(buf);
	free((void *)w);
}

// Takes in, as obstacles of the round of the group read, whose section
// is moved by own on the board, the parts and copper of every block
// whose place it knows (pcb_sees), as their sections have them, moved
// to where they stand: so they stand where it works.  Of a movable
// block, the parts fixed outside it are obstacles too, there.
static void known_blocks(struct pcb *b, const double own[2])
{
	char **words = (char **)pcb_alloc((b->nnet + 1) * sizeof *words);

	memset((void *)words, 0, (b->nnet + 1) * sizeof *words);
	if (!b->onboard) {
		for (size_t i = 0; i < b->npart; i++) {
			struct pcb_part *q = &b->part[i];

			if (q->outside) {
				q->outside = PCB_FOREIGN_PART;
				q->x -= own[0];
				q->y -= own[1];
			}
		}
	}
	for (size_t s = 0; s < b->nown; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		double off[2] = { 0, 0 };
		double d[2] = { 0, 0 };

		if (strcmp(st->w[0], "block") != 0 || st->n != 2 ||
		    !pcb_sees(b, b->group, st->w[1]) ||
		    !block_known(b, st->w[1], off, 0)) {
			continue;
		}
		d[0] = off[0] - own[0];
		d[1] = off[1] - own[1];
		take_section(b, pcb_section(b, st->w[1]), d, words);
	}
	for (size_t k = 0; k < b->nnet; k++) {
		free(words[k]);
	}
	free((void *)words);
}

// Reads the solid statements (solid PART|PIN...), the source's own told
// their faults: a word that is no part or pin.
static void read_solids(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int tell = i < b->nown;

		if (strcmp(st->w[0], "solid") != 0) {
			continue;
		}
		if (st->n < 2 && tell) {
			pcb_error(b, st->line, "solid PART|PIN...");
		}
		for (int j = 1; j < st->n; j++) {
			struct pcb_end e = { 0, PCB_ALL_PADS };
			long q = part_named(b, st->w[j]);

			if (q >= 0) {
				e.part = (size_t)q;
			} else if (!pcb_pin(b, st->w[j], &e)) {
				if (tell) {
					pcb_error(b, st->line,
						  "solid %s: no part or pin",
						  st->w[j]);
				}
				continue;
			}
			b->solid =
				pcb_grow(b->solid, b->nsolid, sizeof *b->solid);
			b->solid[b->nsolid++] = e;
		}
	}
}

// Checks the frames of the text and silk statements (of PART), the
// source's own told their faults: a word that is no part.
static void read_frames(struct pcb *b)
{
	for (size_t i = 0; i < b->nown && i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		const char *of = NULL;
		struct place at;
		int bottom = 0;
		int deg = 0;

		if (!strcmp(st->w[0], "text")) {
			free(free_text(st, &at, &bottom, &of, &deg));
		} else if (!strcmp(st->w[0], "silk")) {
			(void)silk_words(st, NULL, &of, NULL);
		}
		if (of && part_named(b, of) < 0) {
			pcb_error(b, st->line, "%s ... of %s: no part %s",
				  st->w[0], of, of);
		}
	}
}

// Checks the anew statements (anew NET...), the source's own told their
// faults: a word that is no net.  They do nothing else: each is one of
// the statements of the nets it names (pcb_net_words).
static void read_anews(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (strcmp(st->w[0], "anew") != 0 || i >= b->nown) {
			continue;
		}
		if (st->n < 2) {
			pcb_error(b, st->line, "anew NET...");
		}
		for (int j = 1; j < st->n; j++) {
			if (net_named(b, st->w[j]) < 0) {
				pcb_error(b, st->line, "anew NET...: no net %s",
					  st->w[j]);
			}
		}
	}
}

// Reads the probe statements (probe PART|GROUP... bottom), marking the
// parts named and those of the groups named; the source's own told
// their faults: malformed, or a word that is no part or group.
static void read_probes(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int tell = i < b->nown;

		if (strcmp(st->w[0], "probe") != 0) {
			continue;
		}
		if (st->n < 3 || strcmp(st->w[st->n - 1], "bottom") != 0) {
			if (tell) {
				pcb_error(b, st->line,
					  "probe PART|GROUP... bottom");
			}
			continue;
		}
		for (int j = 1; j < st->n - 1; j++) {
			int any = 0;

			for (size_t q = 0; q < b->npart; q++) {
				struct pcb_part *p = &b->part[q];

				if (!strcmp(p->name, st->w[j]) ||
				    of_group(p->name, st->w[j])) {
					p->probebottom = 1;
					any = 1;
				}
			}
			if (!any && tell) {
				pcb_error(b, st->line,
					  "probe %s: no part or group",
					  st->w[j]);
			}
		}
	}
}

// Reads the overlap statements, the source's own told their faults: a
// part not of the board, a part named twice, a pair stated twice.
static void read_overlaps(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int tell = i < b->nown;
		struct pcb_overlap v = { 0, 0, st->line };
		long a = -1;
		long o = -1;
		const struct pcb_overlap *was = NULL;

		if (strcmp(st->w[0], "overlap") != 0) {
			continue;
		}
		if (st->n != 3) {
			if (tell) {
				pcb_error(b, st->line, "overlap PART PART");
			}
			continue;
		}
		a = part_named(b, st->w[1]);
		o = part_named(b, st->w[2]);
		if (a < 0 || o < 0) {
			if (tell) {
				pcb_error(b, st->line,
					  "overlap %s %s: no part %s", st->w[1],
					  st->w[2], st->w[a < 0 ? 1 : 2]);
			}
			continue;
		}
		if (a == o) {
			if (tell) {
				pcb_error(b, st->line,
					  "overlap %s %s: one part twice",
					  st->w[1], st->w[2]);
			}
			continue;
		}
		was = pcb_overlap_of(b, &b->part[a], &b->part[o]);
		if (was) {
			if (tell) {
				pcb_error(b, st->line,
					  "overlap %s %s: the pair twice (line "
					  "%d)",
					  st->w[1], st->w[2], was->line);
			}
			continue;
		}
		v.a = (size_t)a;
		v.o = (size_t)o;
		b->overlap =
			pcb_grow(b->overlap, b->noverlap, sizeof *b->overlap);
		b->overlap[b->noverlap++] = v;
	}
}

void pcb_read(struct pcb *b, const char *file, struct pcb_lib *lib,
	      FILE *layout, const char *group)
{
	static const char own[] = "/footprints";
	struct fp_search fs = { NULL, lib->ndir + 1, lib };
	struct pending pd = { NULL, { NULL, NULL, 0 } };
	const char *slash = strrchr(file, '/');
	size_t dn = slash ? (size_t)(slash - file) : 1;
	FILE *f = fopen(file, "r");

	memset(b, 0, sizeof *b);
	b->file = file;
	b->group = group;
	b->placing = lib->placing;
	// Every pass reads the source anew: the first read tells its faults.
	b->mute = lib->told;
	lib->told = 1;
	b->clearance = CLEARANCE;
	b->track = TRACK;
	b->via_dia = VIA_DIA;
	b->via_drill = VIA_DRILL;
	b->edge = EDGE;
	b->viagap = VIAGAP;
	b->maskweb = MASKWEB;
	b->drillgap = DRILLGAP;
	b->holegap = HOLEGAP;
	b->ring = RING;
	b->viaring = VIARING;
	b->drillmin = DRILLMIN;
	b->unplated = UNPLATED;
	b->planemargin = PLANEMARGIN;
	b->railtrack = RAILTRACK;
	b->decap = DECAP;
	b->probe = PROBE;
	b->refsize = REFSIZE;
	b->silkwidth = SILKWIDTH;
	b->silktext = SILKTEXT;
	b->silkgap = SILKGAP;
	b->zonegap = NAN;
	b->fillwidth = FILLWIDTH;
	b->thermalgap = THERMALGAP;
	b->spokewidth = SPOKEWIDTH;
	b->spokes = SPOKES;
	// The project's own footprints come first: those next to the source.
	fs.dir = (char **)pcb_alloc(fs.ndir * sizeof *fs.dir);
	fs.dir[0] = pcb_alloc(dn + sizeof(own));
	memcpy(fs.dir[0], slash ? file : ".", dn);
	memcpy(fs.dir[0] + dn, own, sizeof(own));
	if (lib->ndir) {
		memcpy((void *)(fs.dir + 1), (const void *)lib->dir,
		       lib->ndir * sizeof *lib->dir);
	}
	if (!f) {
		pcb_die("%s: cannot read", file);
	}
	read_source(b, f, &fs, &pd);
	(void)fclose(f);
	// The copper lies on the layers the source names; with no signal
	// layer there is no layer for a track.
	size_t sig = 0;

	for (size_t i = 0; i < b->nlayer; i++) {
		sig += b->layer[i].kind == LAYER_SIGNAL;
	}
	if (!sig) {
		pcb_die("%s: no signal layer: name the copper layers, top "
			"first (layer top signal ... layer bottom signal)",
			file);
	}
	// The zones keep at least the clearance apart.
	if (isnan(b->zonegap)) {
		b->zonegap = fmax(ZONEGAP, b->clearance);
	} else if (b->zonegap < b->clearance) {
		pcb_error(b, b->zoneline,
			  "rule zonegap %.3f: less than rule clearance %.3f",
			  b->zonegap, b->clearance);
		b->zonegap = b->clearance;
	}
	layer_zonegaps(b);
	leave_unplaced(b, &pd);
	for (size_t i = 0; i < b->npart; i++) {
		if (!b->part[i].fp && !b->part[i].unplaced) {
			pcb_error(b, 0, "%s (%s, %s) has no footprint",
				  b->part[i].name, pcb_ref(&b->part[i]),
				  b->part[i].mpn ? b->part[i].mpn :
						   b->part[i].type);
		}
	}
	match_pads(b, &pd);
	give_pads(b, &pd);
	net_at_pads(b);
	read_copies(b);
	read_overlaps(b);
	read_probes(b);
	read_solids(b);
	read_anews(b);
	read_frames(b);
	read_rooted(b);
	net_widths(b);
	read_widths(b);
	read_ons(b);
	read_tracks(b);
	read_vias(b);
	loose_parts(b);
	b->mute = 0;
	if (layout) {
		read_section(b, layout, group);
	}
	b->nsec_now = b->nsec;
	b->sec_now = pcb_alloc((b->nsec + 1) * sizeof *b->sec_now);
	// A block with a fixed part is laid out where it stands, on the
	// board, among the parts fixed outside it; it, and a movable block
	// whose place is known, among the parts and copper of the blocks
	// whose places are known (pcb_sees), moved to stand where it works.
	if (group) {
		double at[2] = { 0, 0 };

		b->onboard = pcb_fixed_in(b, group);
		if (b->onboard || block_known(b, group, at, 0)) {
			fix_outside(b);
			known_blocks(b, at);
		} else {
			anchor_unknown(b, group);
		}
	}
	free(fs.dir[0]);
	free((void *)fs.dir);
}

void pcb_free(struct pcb *b)
{
	free(b->netat);
	free(b->netbase);
	free(b->sec_now);
	free((void *)b->rooted);
	for (size_t i = 0; i < b->nexcept; i++) {
		free(b->edge_except[i]);
	}
	free((void *)b->edge_except);
	for (size_t i = 0; i < b->nclass; i++) {
		free(b->klass[i]);
	}
	free((void *)b->klass);
	free(b->class_width);
	free(b->class_clear);
	free(b->class_line);
	for (size_t i = 0; i < b->nlayer; i++) {
		free(b->layer[i].name);
	}
	free(b->layer);
	for (size_t i = 0; i < b->nregion; i++) {
		struct pcb_region *r = &b->region[i];

		for (size_t k = 0; k < r->nthing; k++) {
			free(r->thing[k]);
		}
		free((void *)r->thing);
		free(r->name);
		free(r->by);
		free(r->poly);
		pg_free(&r->cut);
	}
	free(b->region);
	for (size_t i = 0; i < b->npart; i++) {
		free_part(&b->part[i]);
	}
	free(b->part);
	for (size_t i = 0; i < b->noff; i++) {
		free_part(&b->off[i]);
	}
	free(b->off);
	for (size_t k = 0; k < b->nnet; k++) {
		free(b->net[k].name);
		free(b->net[k].klass);
		free(b->net[k].end);
		if (b->netby) {
			free(b->netby[k]);
		}
		for (size_t j = 0; b->netpad && j < b->nnetpad[k]; j++) {
			free(b->netpad[k][j]);
		}
		if (b->netpad) {
			free((void *)b->netpad[k]);
		}
	}
	free(b->net);
	free((void *)b->netby);
	free((void *)b->netpad);
	free(b->nnetpad);
	for (size_t i = 0; i < b->ntrack; i++) {
		free(b->track_[i].xy);
	}
	free(b->track_);
	free(b->via);
	for (size_t i = 0; i < b->nlink; i++) {
		free(b->link[i].a);
		free(b->link[i].b);
	}
	free(b->link);
	for (size_t i = 0; i < b->nstmt; i++) {
		for (int j = 0; j < b->stmt[i].n; j++) {
			free(b->stmt[i].w[j]);
		}
		free((void *)b->stmt[i].w);
	}
	free(b->stmt);
	for (size_t i = 0; i < b->ncopy; i++) {
		free(b->copy[i].group);
		free(b->copy[i].src);
		free(b->copy[i].net);
		free(b->copy[i].dup);
		free(b->copy[i].dup_line);
	}
	free(b->copy);
	for (size_t i = 0; i < b->nclosed; i++) {
		free(b->closed[i].by);
	}
	free(b->closed);
	free_ruleareas(b->rulearea, b->nrulearea);
	free(b->overlap);
	free(b->solid);
	for (size_t i = 0; i < b->nsec; i++) {
		free(b->sec_name[i]);
		free(b->sec_text[i]);
	}
	free((void *)b->sec_name);
	free((void *)b->sec_text);
	memset(b, 0, sizeof *b);
}

// A part or a net by its name, to sort.
struct named {
	const char *name;
	size_t i;
};

static int by_name(const void *lhs, const void *rhs)
{
	const struct named *x = lhs;
	const struct named *y = rhs;
	int c = strcmp(x->name, y->name);

	if (c) {
		return c;
	}
	return (x->i > y->i) - (x->i < y->i);
}

// The parts or the nets in the order of their names, so a layout lists
// them the same way whatever the netlist's order.
static size_t *sorted(const struct pcb *b, int parts)
{
	size_t n = parts ? b->npart : b->nnet;
	struct named *v = pcb_alloc((n + 1) * sizeof *v);
	size_t *o = pcb_alloc((n + 1) * sizeof *o);

	for (size_t i = 0; i < n; i++) {
		v[i].name = parts ? b->part[i].name : b->net[i].name;
		v[i].i = i;
	}
	qsort(v, n, sizeof *v, by_name);
	for (size_t i = 0; i < n; i++) {
		o[i] = v[i].i;
	}
	free(v);
	return o;
}

// Writes the tracks and vias of net k of connection l (-1: of none).
static void write_copper(const struct pcb *b, FILE *f, int k, int l)
{
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->net != k || t->link != l) {
			continue;
		}
		(void)fprintf(f, "track %s %s %.4f", b->net[k].name,
			      b->layer[t->layer].name, t->w);
		for (size_t j = 0; j < t->n; j++) {
			(void)fprintf(f, " %.4f %.4f", t->xy[2 * j],
				      t->xy[(2 * j) + 1]);
		}
		(void)fprintf(f, "\n");
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		if (v->net == k && v->link == l) {
			(void)fprintf(f, "via %s %.4f %.4f %.4f %.4f\n",
				      b->net[k].name, v->x, v->y, v->dia,
				      v->drill);
		}
	}
}

static int by_text(const void *lhs, const void *rhs)
{
	return strcmp(*(char *const *)lhs, *(char *const *)rhs);
}

// Writes the section read, made anew.
static void write_section(const struct pcb *b, FILE *f);

// Whether the layout's section of group name is of a block now: the
// board's, one a block statement names (block GROUP, or block GROUP as
// SOURCE), or one of a group in a copy, which the copy's pass made.
static int live_section(const struct pcb *b, const char *name)
{
	if (!*name) {
		return 1;
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "block") && st->n >= 2 &&
		    (!strcmp(st->w[1], name) ||
		     (st->n == 4 && of_group(name, st->w[1])))) {
			return 1;
		}
	}
	return 0;
}

void pcb_write_lock(const struct pcb *b, FILE *f)
{
	const char **names =
		(const char **)pcb_alloc((b->nsec + 2) * sizeof *names);
	size_t n = 0;
	int mine_done = 0;

	(void)fprintf(
		f, "# layout of %s: made by the programs; edit the source\n",
		strrchr(b->file, '/') ? strrchr(b->file, '/') + 1 : b->file);
	for (size_t i = 0; i < b->nsec; i++) {
		// A section of a group that is no block, as the group is no
		// longer or its block statement went, is laid out by no round
		// and read by none: it goes, told.
		if (!live_section(b, b->sec_name[i]) &&
		    (!b->group || strcmp(b->sec_name[i], b->group) != 0)) {
			(void)fprintf(stderr,
				      "%s: note: the layout's section of group "
				      "%s is dropped: %s\n",
				      b->file, b->sec_name[i],
				      names_part(b, b->sec_name[i]) ?
					      "no block statement names it" :
					      "no part of the board is of it");
			continue;
		}
		names[n++] = b->sec_name[i];
	}
	names[n++] = b->group ? b->group : "";
	qsort((void *)names, n, sizeof *names, by_text);
	for (size_t i = 0; i < n; i++) {
		int mine = !strcmp(names[i], b->group ? b->group : "");
		const char *t = pcb_section(b, names[i]);

		if (i && !strcmp(names[i], names[i - 1])) {
			continue;
		}
		if (*names[i]) {
			(void)fprintf(f, "group %s\n", names[i]);
		}
		if (mine && !mine_done) {
			write_section(b, f);
			mine_done = 1;
		} else if (t) {
			(void)fputs(t, f);
		}
	}
	free((void *)names);
}

// Writes the pads of net k as they stood when its copper was made, each
// by its part and name, then its part's designator.
static void write_pads(const struct pcb *b, FILE *f, size_t k)
{
	for (size_t i = 0; i < b->nnetpad[k]; i++) {
		const char *p = b->netpad[k][i];
		const char *sp = strchr(p, ' ');
		char *part = NULL;
		char *dot = NULL;
		long q = 0;

		if (!sp) {
			continue;
		}
		part = pcb_strdup(p);
		part[sp - p] = 0;
		dot = strrchr(part, '.');
		if (dot) {
			*dot = 0;
		}
		q = part_named(b, part);
		free(part);
		(void)fprintf(f, "pad %s %.*s %s%s\n", b->net[k].name,
			      (int)(sp - p), p,
			      q >= 0 ? pcb_ref(&b->part[q]) : "-", sp);
	}
}

// Writes the copper of net k: of no connection, then of each of its
// connections, after the connection.
static void write_links(const struct pcb *b, FILE *f, size_t k)
{
	for (long l = -1; l < (long)b->nlink; l++) {
		if (l >= 0 && b->link[l].net != (int)k) {
			continue;
		}
		if (l >= 0) {
			const struct pcb_link *lk = &b->link[l];

			(void)fprintf(f, "link %s %s %s %.4f", b->net[k].name,
				      lk->a, lk->b, lk->w);
			if (lk->tee) {
				(void)fprintf(f, " at %.4f %.4f", lk->at.x,
					      lk->at.y);
			}
			(void)fprintf(f, "\n");
		}
		write_copper(b, f, (int)k, (int)l);
	}
}

static void write_section(const struct pcb *b, FILE *f)
{
	size_t *po = sorted(b, 1);
	size_t *no = sorted(b, 0);

	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *q = &b->part[po[o]];

		if (q->placed && !q->outside) {
			(void)fprintf(f, "part %s %s %.4f %.4f %d %s %s\n",
				      q->name, pcb_ref(q), q->x, q->y, q->rot,
				      q->bottom ? "bottom" : "top",
				      q->by ? q->by : "by");
		}
	}
	for (size_t o = 0; o < b->nnet; o++) {
		size_t k = no[o];

		if (!b->netby[k]) {
			continue;
		}
		(void)fprintf(f, "net %s by%s%s\n", b->net[k].name,
			      *b->netby[k] ? " " : "", b->netby[k]);
		write_pads(b, f, k);
		write_links(b, f, k);
	}
	free(po);
	free(no);
}

int pcb_opening(const struct pcb *b, struct pcb_end at, int bottom,
		double box[4])
{
	struct pcb_spot s;
	double mask = 0;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	if (s.layer >= 0 && (s.layer != 0) != bottom) {
		return 0;
	}
	mask = b->part[at.part].fp->pad[at.pad].mask;
	box[0] = s.x - (s.w / 2) - mask;
	box[1] = s.y - (s.h / 2) - mask;
	box[2] = s.x + (s.w / 2) + mask;
	box[3] = s.y + (s.h / 2) + mask;
	return 1;
}

// The box of unplated hole k of part q, its opening on both sides;
// returns 1.
static int npth_box(const struct pcb_part *q, size_t k, double box[4])
{
	struct pcb_disk d;

	pcb_npth_at(q, k, &d);
	box[0] = d.x - d.r;
	box[1] = d.y - d.r;
	box[2] = d.x + d.r;
	box[3] = d.y + d.r;
	return 1;
}

#define SILK_H SILKTEXT // The height of a text statement's text.
#define SILK_GAP 0.15 // From the courtyard to the designator.
#define SILK_STEP 0.1 // The step of the sizes and gaps a designator tries.
#define WIDE_STEP 0.25 // The step of the rings past those gaps.
#define NEAR_PADS 1.0 // How near a box of text a part's openings matter.

static int overlap(const double a[4], const double c[4])
{
	return a[0] < c[2] && c[0] < a[2] && a[1] < c[3] && c[1] < a[3];
}

// The boxes of text placed: their boxes, sides, and parts (owner, NULL
// for none), n of them.
struct texts {
	double (*box)[4];
	int *side;
	size_t *owner;
	size_t n;
};

// Whether box t of text is outside the board less the edge rule, of
// the outline and the cutouts.
static int off_board(const struct pcb *b, const double t[4])
{
	// A group laid out alone, with no fixed part, has no outline.
	if (b->group && !b->onboard) {
		return 0;
	}
	return pcb_edge_dist(b, 1, t, 0, NULL) < b->edge;
}

// Box c grown by d on each side.
static void grow_box(double c[4], double d)
{
	c[0] -= d;
	c[1] -= d;
	c[2] += d;
	c[3] += d;
}

// Whether box t of text on a side (bottom or not) runs into part p: its
// courtyard, but for part q's own, or its openings and unplated holes
// grown by rule silkgap.
static int part_in_way(const struct pcb *b, size_t q, int bottom,
		       const double t[4], size_t p)
{
	const struct pcb_part *o = &b->part[p];
	double oc[4];
	double g[4];

	if (!o->placed || !o->fp) {
		return 0;
	}
	pcb_court(o, oc);
	if (p != q && o->bottom == bottom && pcb_court_meets_box(o, t, 0)) {
		return 1;
	}
	// The openings of a part far from the box are no matter.
	g[0] = oc[0] - NEAR_PADS - b->maskgrow;
	g[1] = oc[1] - NEAR_PADS - b->maskgrow;
	g[2] = oc[2] + NEAR_PADS + b->maskgrow;
	g[3] = oc[3] + NEAR_PADS + b->maskgrow;
	for (size_t k = 0; overlap(t, g) && k < o->fp->npad; k++) {
		struct pcb_end at = { p, k };

		if (pcb_opening(b, at, bottom, oc)) {
			grow_box(oc, b->silkgap);
			if (overlap(t, oc)) {
				return 1;
			}
		}
	}
	for (size_t k = 0; overlap(t, g) && k < o->fp->nnpth; k++) {
		npth_box(o, k, oc);
		grow_box(oc, b->silkgap);
		if (overlap(t, oc)) {
			return 1;
		}
	}
	return 0;
}

static struct pcb_pt fp_at(const struct pcb_part *q, struct pcb_pt p);

// Whether the segment from a to e, w wide, meets box t.
static int seg_meets_box(struct pcb_pt a, struct pcb_pt e, double w,
			 const double t[4])
{
	double lo = 0;
	double hi = 1;
	const double d[2] = { e.x - a.x, e.y - a.y };
	const double o[2] = { a.x, a.y };

	// Clipped to the box grown by half the width (Liang and Barsky).
	for (int k = 0; k < 2; k++) {
		double mn = t[k] - (w / 2);
		double mx = t[k + 2] + (w / 2);

		if (fabs(d[k]) < EPS) {
			if (o[k] < mn || o[k] > mx) {
				return 0;
			}
			continue;
		}
		double u0 = (mn - o[k]) / d[k];
		double u1 = (mx - o[k]) / d[k];

		lo = fmax(lo, fmin(u0, u1));
		hi = fmin(hi, fmax(u0, u1));
	}
	return lo <= hi;
}

// How many times the ring of the n points xy winds round (x, y),
// counterclockwise.
static int winds(const double *xy, size_t n, double x, double y)
{
	int k = 0;

	for (size_t i = 0; i < n; i++) {
		const double *u = &xy[2 * i];
		const double *v = &xy[2 * ((i + 1) % n)];
		double c = ((v[0] - u[0]) * (y - u[1])) -
			   ((x - u[0]) * (v[1] - u[1]));

		if (u[1] <= y && v[1] > y && c > 0) {
			k++;
		} else if (u[1] > y && v[1] <= y && c < 0) {
			k--;
		}
	}
	return k;
}

// Whether filled polygon i of the silkscreen of part o meets box t:
// an edge of a ring of it meets the box, or a corner of the box is
// inside it (inside its outline and no hole, pcbfp(5)).
static int fill_meets_box(const struct pcb_part *o, size_t i, const double t[4])
{
	const struct fp_fill *fl = &o->fp->fill[i];
	int in = 0;

	for (size_t r = 0; r < fl->nring; r++) {
		size_t n = fl->at[r + 1] - fl->at[r];
		double *xy = pcb_alloc(2 * n * sizeof *xy);
		int meets = 0;
		int w = 0;

		for (size_t k = 0; k < n; k++) {
			const double *v = &fl->xy[2 * (fl->at[r] + k)];
			struct pcb_pt a =
				fp_at(o, (struct pcb_pt){ v[0], v[1] });

			xy[2 * k] = o->x + a.x;
			xy[(2 * k) + 1] = o->y + a.y;
		}
		for (size_t k = 0; !meets && k < n; k++) {
			const double *u = &xy[2 * k];
			const double *v = &xy[2 * ((k + 1) % n)];

			meets = seg_meets_box((struct pcb_pt){ u[0], u[1] },
					      (struct pcb_pt){ v[0], v[1] }, 0,
					      t);
		}
		w = winds(xy, n, t[0], t[1]);
		in = r == 0 ? w != 0 : in && w == 0;
		free(xy);
		if (meets) {
			return 1;
		}
	}
	return in;
}

// The part but q whose footprint's silkscreen lines or fills on a side
// (bottom or not) meet box t, or -1.
static long graphics_in_way(const struct pcb *b, size_t q, int bottom,
			    const double t[4])
{
	for (size_t p = 0; p < b->npart; p++) {
		const struct pcb_part *o = &b->part[p];

		for (size_t i = 0; p != q && o->placed && o->fp &&
				   o->bottom == bottom && i < o->fp->nfill;
		     i++) {
			if (fill_meets_box(o, i, t)) {
				return (long)p;
			}
		}

		for (size_t i = 0; p != q && o->placed && o->fp &&
				   o->bottom == bottom && i < o->fp->nsilk;
		     i++) {
			const struct fp_line *ln = &o->fp->silk[i];

			for (size_t j = 0; j + 1 < ln->n; j++) {
				const double *xy = ln->xy + (2 * j);
				struct pcb_pt a = fp_at(
					o, (struct pcb_pt){ xy[0], xy[1] });
				struct pcb_pt e = fp_at(
					o, (struct pcb_pt){ xy[2], xy[3] });

				a.x += o->x;
				a.y += o->y;
				e.x += o->x;
				e.y += o->y;
				if (seg_meets_box(a, e, ln->w, t)) {
					return (long)p;
				}
			}
		}
	}
	return -1;
}

// The statement whose text or silk lines, of the n strokes s of the
// board's own (of no part, pcb_silk), on a side (bottom or not) meet
// box t, or -1.
static long ink_in_way(const struct pcb *b, const struct pcb_stroke *s,
		       size_t n, int bottom, const double t[4])
{
	for (size_t i = 0; i < n; i++) {
		struct pcb_pt a = { s[i].x0, s[i].y0 };
		struct pcb_pt e = { s[i].x1, s[i].y1 };

		if (s[i].part >= b->npart && s[i].bottom == bottom &&
		    seg_meets_box(a, e, s[i].w, t)) {
			return (long)(s[i].part - b->npart);
		}
	}
	return -1;
}

// Whether a box of text on a side (bottom or not) is clear: of the
// openings, the courtyards of the parts of its side but part q (its
// own; b->npart for none), the boxes of text of its side placed (done),
// the board's own text and silk lines (the n strokes ink, ink_in_way),
// and inside the board by the edge rule.
static int text_clear(const struct pcb *b, size_t q, int bottom,
		      const double t[4], const struct texts *done,
		      const struct pcb_stroke *ink, size_t n)
{
	if (off_board(b, t)) {
		return 0;
	}
	for (size_t i = 0; i < done->n; i++) {
		if (done->side[i] == bottom && overlap(t, done->box[i])) {
			return 0;
		}
	}
	for (size_t p = 0; p < b->npart; p++) {
		if (part_in_way(b, q, bottom, t, p)) {
			return 0;
		}
	}
	return graphics_in_way(b, q, bottom, t) < 0 &&
	       ink_in_way(b, ink, n, bottom, t) < 0;
}

// The strokes of a silkscreen under way.
struct strokes {
	struct pcb_stroke *s;
	size_t n;
};

static void stroke(struct strokes *ss, struct pcb_stroke st)
{
	ss->s = pcb_grow(ss->s, ss->n, sizeof *ss->s);
	ss->s[ss->n++] = st;
}

// The ref statement of the part of the name, or NULL: its own, else
// that of its narrowest group (a word that names a part is no group).
static const struct pcb_stmt *ref_of(const struct pcb *b, const char *name)
{
	const struct pcb_stmt *group = NULL;
	size_t most = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		size_t n = 0;

		if (strcmp(st->w[0], "ref") != 0) {
			continue;
		}
		if (!strcmp(st->w[1], name)) {
			return st;
		}
		n = strlen(st->w[1]);
		if (n > most && of_group(name, st->w[1]) &&
		    part_named(b, st->w[1]) < 0) {
			group = st;
			most = n;
		}
	}
	return group;
}

// The height of the designator of a ref statement: its size, or else
// rule refsize's.
static double ref_size(const struct pcb *b, const struct pcb_stmt *rs)
{
	for (int k = 3; k + 1 < rs->n; k++) {
		if (!strcmp(rs->w[k], "size")) {
			return strtod(rs->w[k + 1], NULL);
		}
	}
	return b->refsize;
}

// The silkscreen a ref statement puts its designator on (ref_layer_words).
static int ref_layer(const struct pcb_stmt *rs)
{
	return ref_layer_words(rs->w, rs->n);
}

// Whether the designator of a ref statement (NULL for none) goes by
// rule: there is none, or it says only the side.
static int ref_ruled(const struct pcb_stmt *rs)
{
	return !rs || (rs->n == 3 && ref_layer(rs) >= 0);
}

// The side of the silkscreen the designator of part q is on (bottom or
// not): its ref statement's, else its part's.
static int ref_side(const struct pcb *b, size_t q)
{
	const struct pcb_stmt *rs = ref_of(b, b->part[q].name);
	int l = rs ? ref_layer(rs) : -1;

	return l >= 0 ? l : b->part[q].bottom;
}

// Whether a ref statement (NULL for none) leaves its designator off.
static int ref_off(const struct pcb_stmt *rs)
{
	return rs && rs->n == 3 && !strcmp(rs->w[2], "off");
}

// Whether a ref statement turns its designator.
static int ref_turned(const struct pcb_stmt *rs)
{
	for (int k = 3; k < rs->n; k++) {
		if (!strcmp(rs->w[k], "rot")) {
			return 1;
		}
	}
	return 0;
}

// Where a ref statement aligns its designator: 0 at the start of its
// side, 1 in the middle, 2 at the end.
static int ref_align(const struct pcb_stmt *rs)
{
	const char *al = rs->n > 3 ? rs->w[3] : "";

	if (!strcmp(al, "start")) {
		return 0;
	}
	return !strcmp(al, "end") ? 2 : 1;
}

// The size of a box.
struct dims {
	double w, h;
};

// Of a box of length len along the side from lo to hi, where it starts:
// at the start (a 0), the end (a 2) or in the middle.
static double aligned(int a, double lo, double hi, double len)
{
	if (a == 0) {
		return lo;
	}
	return a == 2 ? hi - len : (lo + hi - len) / 2;
}

// The box a designator stands by: of the courtyard of part p and its
// own silkscreen graphics (lines and fills) together, so it stands
// outside both.
static void ref_frame(const struct pcb_part *p, double c[4])
{
	pcb_court(p, c);
	for (size_t i = 0; i < p->fp->nsilk; i++) {
		const struct fp_line *l = &p->fp->silk[i];
		double h = l->w / 2;

		for (size_t k = 0; k < l->n; k++) {
			struct pcb_pt a =
				fp_at(p, (struct pcb_pt){ l->xy[2 * k],
							  l->xy[(2 * k) + 1] });

			c[0] = fmin(c[0], p->x + a.x - h);
			c[1] = fmin(c[1], p->y + a.y - h);
			c[2] = fmax(c[2], p->x + a.x + h);
			c[3] = fmax(c[3], p->y + a.y + h);
		}
	}
	for (size_t i = 0; i < p->fp->nfill; i++) {
		const struct fp_fill *l = &p->fp->fill[i];

		for (size_t k = 0; k < l->at[1]; k++) {
			struct pcb_pt a =
				fp_at(p, (struct pcb_pt){ l->xy[2 * k],
							  l->xy[(2 * k) + 1] });

			c[0] = fmin(c[0], p->x + a.x);
			c[1] = fmin(c[1], p->y + a.y);
			c[2] = fmax(c[2], p->x + a.x);
			c[3] = fmax(c[3], p->y + a.y);
		}
	}
}

// The lower left corner of a designator's box, of size d, by the
// box c (ref_frame): on the side sd, at the gap, from the start of the side
// (its left or top end), its middle or its end (a, as ref_align).
static void ref_at(const char *sd, int a, const double c[4], struct dims d,
		   double at[2])
{
	int across = !strcmp(sd, "above") || !strcmp(sd, "below");

	if (across) {
		at[0] = aligned(a, c[0], c[2], d.w);
		at[1] = !strcmp(sd, "above") ? c[3] + SILK_GAP :
					       c[1] - SILK_GAP - d.h;
	} else {
		at[0] = !strcmp(sd, "left") ? c[0] - SILK_GAP - d.w :
					      c[2] + SILK_GAP;
		at[1] = aligned(2 - a, c[1], c[3], d.h);
	}
}

enum {
	RULE_SIZES = 16, // The sizes a designator by rule tries, at most:
	// rule refsize, 2.0 at most, down by 0.1 to rule silktext.
	RULE_GAPS = 9, // The gaps it tries: SILK_GAP, out by 0.1 mm.
	// The places at a size: 4 sides, 2 ways, each gap; at all sizes.
	SIZE_PLACES = 8 * RULE_GAPS,
	RULE_PLACES = SIZE_PLACES * RULE_SIZES,
	// The places a hint tries on a side: 2 ways, 3 alignments.
	SIDE_TRIES = 6,
	// The rings past the gaps whose places run along a side too, each
	// a quarter mm out, and the places at a size of them: at the gaps,
	// at the start and end of each side, then on the rings, at the
	// start, middle and end.
	WIDE_RINGS = 5,
	WIDE_SIZE = 8 * ((2 * RULE_GAPS) + (3 * WIDE_RINGS)),
	WIDE_PLACES = WIDE_SIZE * RULE_SIZES
};

// The box of the text t at place q, of its capital height, turned or
// not.
static struct dims ref_dims(const char *t, const struct place *q)
{
	double h = q->size;
	double tw = stroke_width(t, h);
	double dn = stroke_descends(t) ? h / 3 : 0;
	struct dims d = { tw, h + dn };

	if (q->rot) {
		d.w = h + dn;
		d.h = tw;
	}
	return d;
}

// Sets the box of place q of the text t from its size and turn.
static void place_dims(struct place *q, const char *t)
{
	struct dims d = ref_dims(t, q);

	q->w = d.w;
	q->h = d.h;
}

// The places of a designator with no ref statement, in the order it
// takes them: from full size, top (rule refsize), down by 0.1 mm to no
// less than floor (rule silktext), top alone if under it, at each size
// on the long sides of its frame (ref_frame) first, then on the short
// ones; on either of a pair, its text along the long side (turned for
// a part taller than wide), then the other way, and so as near the
// frame as fits, centered on the side.  With wide, after those, from full size down again, rings
// widening out: at the gaps at the start and the end of each side, then
// past them (WIDE_RINGS) at the start, middle and end.  Returns their
// number.
static size_t ref_places(const struct pcb_part *p, const char *ref, double top,
			 double floor, struct place *o, int wide)
{
	double c[4];
	int tall = 0;
	int nz = 1;
	size_t n = 0;

	ref_frame(p, c);
	tall = c[3] - c[1] > c[2] - c[0];
	while (nz < RULE_SIZES && top - (SILK_STEP * nz) > floor - EPS) {
		nz++;
	}
	for (int k = 0; k < nz * SIZE_PLACES; k++) {
		struct place *q = &o[n++];
		int side = k % 2;
		int r = (k / (2 * RULE_GAPS)) % 2;
		double gap = SILK_GAP + (SILK_STEP * ((k / 2) % RULE_GAPS));
		// Across the long axis (the long sides) or along it.
		int across = tall == ((k / (4 * RULE_GAPS)) % 2);

		int z = k / SIZE_PLACES;

		q->size = top - (SILK_STEP * z);
		q->rot = tall != r;
		place_dims(q, ref);
		if (across) {
			q->x = (c[0] + c[2] - q->w) / 2;
			q->y = side ? c[1] - gap - q->h : c[3] + gap;
		} else {
			q->y = (c[1] + c[3] - q->h) / 2;
			q->x = side ? c[2] + gap : c[0] - gap - q->w;
		}
	}
	for (int z = 0; wide && z < nz; z++) {
		for (int g = 0; g < RULE_GAPS + WIDE_RINGS; g++) {
			int ring = g >= RULE_GAPS;
			double gap =
				ring ? SILK_GAP +
						(SILK_STEP * (RULE_GAPS - 1)) +
						(WIDE_STEP *
						 (g - RULE_GAPS + 1)) :
				       SILK_GAP + (SILK_STEP * g);

			for (int a = ring ? 0 : 1; a < 3; a++) {
				// The middle (ring only), the start, the end.
				int al = a == 0 ? 1 : a == 1 ? 0 : 2;

				for (int k = 0; k < 8; k++) {
					struct place *q = &o[n++];
					int side = k % 2;
					int r = (k / 2) % 2;
					int across = tall == (k / 4);
					const char *sd =
						across ? (side ? "below" :
								 "above") :
							 (side ? "right" :
								 "left");
					double at[2];
					double cc[4] = { c[0] - gap + SILK_GAP,
							 c[1] - gap + SILK_GAP,
							 c[2] + gap - SILK_GAP,
							 c[3] + gap -
								 SILK_GAP };

					q->size = top - (SILK_STEP * z);
					q->rot = tall != r;
					place_dims(q, ref);
					ref_at(sd, al, cc,
					       (struct dims){ q->w, q->h }, at);
					q->x = at[0];
					q->y = at[1];
				}
			}
		}
	}
	return n;
}

// The box of a place, its pen round it.
static void place_box(const struct place *q, double t[4])
{
	double pen = STROKE_PEN * q->size;

	t[0] = q->x - pen;
	t[1] = q->y - pen;
	t[2] = q->x + q->w + pen;
	t[3] = q->y + q->h + pen;
}

// The point (lx, ly) of a text's strokes in its place at, as
// text_strokes places it, into p.
static void text_point(const struct place *at, int bottom, double lx, double ly,
		       double p[2])
{
	p[0] = at->x + (at->rot ? at->w - ly : lx);
	p[1] = at->y + (at->rot ? lx : ly);
	if (bottom) {
		p[0] = (2 * at->x) + at->w - p[0];
	}
}

// Writes the strokes of a text in its place: from the box's lower left,
// its baseline a descender up; turned, reading upward; on the bottom,
// read from below, mirrored about the box's middle; of the part, side
// and kind (ref) of pen.
static void text_strokes(struct strokes *ss, const struct pcb_stroke *pen,
			 const char *text, const struct place *at)
{
	double *sg = NULL;
	double dn = stroke_descends(text) ? at->size / 3 : 0;
	size_t ns = stroke_text(text, at->size, &sg);

	for (size_t k = 0; k < ns; k++) {
		struct pcb_stroke st = *pen;
		double a[2];
		double b[2];

		text_point(at, pen->bottom, sg[4 * k], sg[(4 * k) + 1] + dn, a);
		text_point(at, pen->bottom, sg[(4 * k) + 2],
			   sg[(4 * k) + 3] + dn, b);
		st.w = STROKE_PEN * at->size;
		st.x0 = a[0];
		st.y0 = a[1];
		st.x1 = b[0];
		st.y1 = b[1];
		stroke(ss, st);
	}
	free(sg);
}

// The designator text of part q in its place, as text_strokes draws
// it: the baseline's left end a descender up from the box's lower left;
// turned, at its lower right, reading upward; on the bottom mirrored,
// from the right end of the box, or turned, from its lower left reading
// downward.
static struct pcb_text ref_text(const char *text, const struct place *at,
				size_t q, int bottom)
{
	double dn = stroke_descends(text) ? at->size / 3 : 0;
	struct pcb_text t = { q,	bottom, bottom, 0, text,
			      at->size, at->x,	at->y,	0 };

	if (!at->rot) {
		t.x = at->x + (bottom ? at->w : 0);
		t.y = at->y + dn;
	} else if (!bottom) {
		t.x = at->x + at->w - dn;
		t.angle = QUARTER;
	} else {
		t.x = at->x + dn;
		t.angle = -QUARTER;
	}
	return t;
}

// The words of a text statement: text TEXT at X Y [rot R] [size H]
// [of PART] [bottom]; its place goes to at (X Y as said, in PART's frame
// with of, unturned), its side to bottom, the word PART to of (NULL
// without), R to *deg (0 without), and its text to the caller to free.
// Returns NULL if they are not so.
static char *free_text(const struct pcb_stmt *st, struct place *at, int *bottom,
		       const char **of, int *deg)
{
	int k = st->n - 1;
	int a = 0;
	double v[3];
	char *t = NULL;
	char *e = NULL;

	*bottom = k >= 0 && !strcmp(st->w[k], "bottom");
	k -= *bottom;
	*of = NULL;
	if (k >= 1 && !strcmp(st->w[k - 1], "of")) {
		*of = st->w[k];
		k -= 2;
	}
	at->size = SILK_H;
	if (k >= 1 && !strcmp(st->w[k - 1], "size")) {
		if (!number(st->w[k], &v[2]) || !(v[2] > 0)) {
			return NULL;
		}
		at->size = v[2];
		k -= 2;
	}
	*deg = 0;
	if (k >= 1 && !strcmp(st->w[k - 1], "rot")) {
		long r = strtol(st->w[k], &e, DECIMAL);

		if (*e || r < 0 || r >= TURN || r % QUARTER) {
			return NULL;
		}
		*deg = (int)r;
		k -= 2;
	}
	a = k - 2;
	if (a < 2 || strcmp(st->w[a], "at") != 0 ||
	    !number(st->w[a + 1], &v[0]) || !number(st->w[a + 2], &v[1])) {
		return NULL;
	}
	t = pcb_words(st->w + 1, a - 1);
	at->x = v[0];
	at->rot = 0;
	place_dims(at, t);
	at->y = v[1] - (stroke_descends(t) ? at->size / 3 : 0);
	return t;
}

// The words of a silk statement: silk W X Y X Y... [of PART] [bottom];
// the number of its points to *npt, the word PART to *of (NULL without)
// and its side to *bottom, each unless NULL.  Returns 0 if they are not
// so: W over 0, two points or more.
static int silk_words(const struct pcb_stmt *st, int *npt, const char **of,
		      int *bottom)
{
	int k = st->n - 1;
	int down = k >= 0 && !strcmp(st->w[k], "bottom");
	const char *part = NULL;
	double v = 0;

	k -= down;
	if (k >= 1 && !strcmp(st->w[k - 1], "of")) {
		part = st->w[k];
		k -= 2;
	}
	// The width and the points: words 1 to k.
	if (k < 1 + 4 || (k - 1) % 2 != 0 || !number(st->w[1], &v) ||
	    !(v > 0)) {
		return 0;
	}
	for (int i = 2; i <= k; i++) {
		if (!number(st->w[i], &v)) {
			return 0;
		}
	}
	if (npt) {
		*npt = (k - 1) / 2;
	}
	if (of) {
		*of = part;
	}
	if (bottom) {
		*bottom = down;
	}
	return 1;
}

// The silkscreen under way: of board b, the boxes of the designators
// placed, the place of each part's (at), whether it has one (has: 1, 2
// for one that found no room) and placed it by rule, and the strokes;
// the strokes of the board's own text and silk lines (ink).
struct silk {
	const struct pcb *b;
	struct strokes ink;
	struct texts done;
	struct place *at;
	char *has;
	char *ruled;
	struct strokes out;
	struct pcb_text *ref;
	size_t nref;
	size_t *off;
	size_t noff;
};

// Takes the place at of a designator, of a side, among those done.
static void take_place(struct silk *sk, const struct place *at, int bottom)
{
	struct texts *d = &sk->done;

	place_box(at, d->box[d->n]);
	d->side[d->n++] = bottom;
}

// The place at, its size set, of the designator text of ref PART at DX
// DY [rot R] [size H] of THING: its middle at the point of THING's
// frame, turned with THING (mirrored too on the bottom, which keeps it
// reading upward); 0 if THING is no part placed, or the statement is of
// a group, not of the part named.
static int ref_framed(const struct pcb *b, const struct pcb_stmt *rs,
		      const char *name, const char *text, struct place *at)
{
	long t = part_named(b, rs->w[rs->n - 1 - (ref_layer(rs) >= 0)]);
	long r = !strcmp(rs->w[5], "rot") ? strtol(rs->w[6], NULL, DECIMAL) : 0;
	struct pcb_pt c;

	if (t < 0 || !b->part[t].placed || strcmp(rs->w[1], name) != 0) {
		return 0;
	}
	c = pcb_part_pt(&b->part[t], strtod(rs->w[3], NULL),
			strtod(rs->w[4], NULL));
	at->rot = (int)(((b->part[t].rot + r) / QUARTER) % 2);
	place_dims(at, text);
	at->x = c.x - (at->w / 2);
	at->y = c.y - (at->h / 2);
	return 1;
}

// Places the designators that a ref statement says where; returns the
// number of the rest, in order.
static size_t refs_by_statement(struct silk *sk, size_t *order)
{
	const struct pcb *b = sk->b;
	size_t nrule = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const char *ref = p->ref ? p->ref : "";
		const struct pcb_stmt *rs = ref_of(b, p->name);
		struct place *at = &sk->at[q];
		double ra[2];

		if (!p->placed || !p->fp || !*ref || ref_off(rs)) {
			continue;
		}
		if (ref_ruled(rs)) {
			order[nrule++] = q;
			continue;
		}
		at->size = ref_size(b, rs);
		if (!strcmp(rs->w[2], "at")) {
			if (!ref_framed(b, rs, p->name, ref, at)) {
				order[nrule++] = q;
				continue;
			}
		} else {
			double c[4];

			ref_frame(p, c);
			at->rot = ref_turned(rs);
			place_dims(at, ref);
			ref_at(rs->w[2], ref_align(rs), c,
			       (struct dims){ at->w, at->h }, ra);
			at->x = ra[0];
			at->y = ra[1];
		}
		take_place(sk, at, ref_side(b, q));
		sk->has[q] = 1;
	}
	return nrule;
}

// Orders the nrule parts of order, whose designators go by rule, the
// most cramped first: by the places each has clear of all but the
// designators, room for each.
static void rank_by_room(const struct silk *sk, size_t *order, size_t nrule,
			 struct place *o)
{
	const struct pcb *b = sk->b;
	static const struct texts none = { NULL, NULL, NULL, 0 };
	size_t *room = pcb_alloc((b->npart + 1) * sizeof *room);

	for (size_t i = 0; i < nrule; i++) {
		const struct pcb_part *p = &b->part[order[i]];
		size_t np =
			ref_places(p, p->ref, b->refsize, b->silktext, o, 0);
		int side = ref_side(b, order[i]);

		room[order[i]] = 0;
		for (size_t k = 0; k < np; k++) {
			double t[4];

			place_box(&o[k], t);
			room[order[i]] +=
				(size_t)text_clear(b, order[i], side, t, &none,
						   sk->ink.s, sk->ink.n);
		}
	}
	for (size_t i = 1; i < nrule; i++) {
		for (size_t j = i; j > 0 && room[order[j]] < room[order[j - 1]];
		     j--) {
			size_t t = order[j];

			order[j] = order[j - 1];
			order[j - 1] = t;
		}
	}
	free(room);
}

// Places the designator of part q by rule: the first place clear of
// those done, of the wide places (ref_places) too with wide; with none,
// 0, else 1.
static int ref_by_rule(struct silk *sk, size_t q, struct place *o, int wide)
{
	const struct pcb_part *p = &sk->b->part[q];
	size_t np =
		ref_places(p, p->ref, sk->b->refsize, sk->b->silktext, o, wide);
	size_t pick = np;
	int side = ref_side(sk->b, q);

	for (size_t k = 0; k < np; k++) {
		double t[4];

		place_box(&o[k], t);
		if (text_clear(sk->b, q, side, t, &sk->done, sk->ink.s,
			       sk->ink.n)) {
			pick = k;
			break;
		}
	}
	sk->ruled[q] = 1;
	if (pick == np) {
		return 0;
	}
	sk->has[q] = 1;
	sk->at[q] = o[pick];
	take_place(sk, &sk->at[q], side);
	return 1;
}

// The strokes of the silkscreen lines of the footprint of part q.
static void fp_strokes(struct silk *sk, size_t q)
{
	const struct pcb_part *p = &sk->b->part[q];

	for (size_t i = 0; p->placed && p->fp && i < p->fp->nsilk; i++) {
		const struct fp_line *ln = &p->fp->silk[i];

		for (size_t j = 0; j + 1 < ln->n; j++) {
			const double *xy = ln->xy + (2 * j);
			struct pcb_pt a =
				fp_at(p, (struct pcb_pt){ xy[0], xy[1] });
			struct pcb_pt e =
				fp_at(p, (struct pcb_pt){ xy[2], xy[3] });
			struct pcb_stroke st = { ln->w,	     a.x + p->x,
						 a.y + p->y, e.x + p->x,
						 e.y + p->y, q,
						 0,	     p->bottom };

			stroke(&sk->out, st);
		}
	}
}

// Point p turned n quarter turns counterclockwise about (cx, cy).
static void quarters(double p[2], double cx, double cy, int n)
{
	for (int i = 0; i < ((n % 4) + 4) % 4; i++) {
		double dx = p[0] - cx;

		p[0] = cx - (p[1] - cy);
		p[1] = cy + dx;
	}
}

// Turns the strokes of a text from stroke from on, written unturned in
// its place at, its baseline at y: by deg degrees about the baseline's
// left end of at (X Y), counterclockwise as its side is seen (on the
// bottom from below, so clockwise here).  Turned 180 or 270, its box
// turns, but the text in it is turned about the box's middle again to
// read left to right or upward, as a designator does.
static void turn_text(struct strokes *ss, size_t from, const struct place *at,
		      double y, int deg, int bottom)
{
	int n = (bottom ? -deg : deg) / QUARTER;
	int up = deg >= TURN / 2;
	double c[2] = { at->x + (at->w / 2), at->y + (at->h / 2) };

	quarters(c, at->x, y, n);
	for (size_t k = from; k < ss->n; k++) {
		struct pcb_stroke *st = &ss->s[k];
		double a[2] = { st->x0, st->y0 };
		double e[2] = { st->x1, st->y1 };

		quarters(a, at->x, y, n);
		quarters(e, at->x, y, n);
		if (up) {
			quarters(a, c[0], c[1], 2);
			quarters(e, c[0], c[1], 2);
		}
		st->x0 = a[0];
		st->y0 = a[1];
		st->x1 = e[0];
		st->y1 = e[1];
	}
}

// The strokes of the text statements of the source, of no part.
static void free_texts(struct silk *sk)
{
	const struct pcb *b = sk->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		struct place ta;
		int bottom = 0;
		int deg = 0;
		char *t = NULL;

		const char *of = NULL;
		long q = -1;

		if (strcmp(b->stmt[i].w[0], "text") != 0) {
			continue;
		}
		t = free_text(&b->stmt[i], &ta, &bottom, &of, &deg);
		q = of ? part_named(b, of) : -1;
		if (t && of && (q < 0 || !b->part[q].placed)) {
			free(t);
			t = NULL;
		}
		if (t && of) {
			// The baseline's left end, X Y in PART's frame.
			double dn = stroke_descends(t) ? ta.size / 3 : 0;
			struct pcb_pt c =
				pcb_part_pt(&b->part[q], ta.x, ta.y + dn);

			ta.x = c.x;
			ta.y = c.y - dn;
			deg += b->part[q].rot;
		}
		if (t) {
			struct pcb_stroke pen = { 0, 0,	    0,
						  0, 0,	    b->npart + i,
						  1, bottom };
			size_t from = sk->out.n;

			text_strokes(&sk->out, &pen, t, &ta);
			if (deg % TURN) {
				double dn = stroke_descends(t) ? ta.size / 3 :
								 0;

				turn_text(&sk->out, from, &ta, ta.y + dn,
					  deg % TURN, bottom);
			}
			free(t);
		}
	}
}

// The strokes of the silk statements of the source, of no part: each
// line W wide through the points, in PART's frame with of.
static void free_lines(struct silk *sk)
{
	const struct pcb *b = sk->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		const char *of = NULL;
		int bottom = 0;
		int npt = 0;
		long q = -1;
		struct pcb_pt e[2];

		if (strcmp(st->w[0], "silk") != 0 ||
		    !silk_words(st, &npt, &of, &bottom)) {
			continue;
		}
		q = of ? part_named(b, of) : -1;
		if (of && (q < 0 || !b->part[q].placed)) {
			continue;
		}
		for (int j = 0; j < npt; j++) {
			double x = strtod(st->w[2 + (2 * j)], NULL);
			double y = strtod(st->w[3 + (2 * j)], NULL);

			e[j > 0] = of ? pcb_part_pt(&b->part[q], x, y) :
					(struct pcb_pt){ x, y };
			if (j > 0) {
				struct pcb_stroke pen = { strtod(st->w[1], NULL),
							  e[0].x,
							  e[0].y,
							  e[1].x,
							  e[1].y,
							  b->npart + i,
							  0,
							  bottom };

				stroke(&sk->out, pen);
				e[0] = e[1];
			}
		}
	}
}

struct pcb_strokes pcb_silk(const struct pcb *b)
{
	size_t nt = b->npart + b->nstmt + 1;
	double(*box)[4] = pcb_alloc(nt * sizeof *box);
	int *side = pcb_alloc(nt * sizeof *side);
	struct place *at = pcb_alloc((b->npart + 1) * sizeof *at);
	char *has = pcb_alloc(b->npart + 1);
	char *ruled = pcb_alloc(b->npart + 1);
	struct silk sk = { b,
			   { NULL, 0 },
			   { box, side, NULL, 0 },
			   at,
			   has,
			   ruled,
			   { NULL, 0 },
			   NULL,
			   0,
			   NULL,
			   0 };
	struct place *o =
		pcb_alloc((size_t)(RULE_PLACES + WIDE_PLACES) * sizeof *o);
	size_t *order = pcb_alloc((b->npart + 1) * sizeof *order);
	size_t nrule = 0;
	size_t nwide = 0;
	struct pcb_strokes out = { NULL, 0, NULL, 0, NULL, 0 };

	// The board's own text and silk lines, which the designators placed
	// by rule keep off.
	free_texts(&sk);
	free_lines(&sk);
	sk.ink = sk.out;
	sk.out.s = NULL;
	sk.out.n = 0;
	// A ref statement says where; those first take their places.
	nrule = refs_by_statement(&sk, order);
	// The rest by rule: the most cramped first, the places each has
	// clear of all but the designators counted, each taking its room.
	rank_by_room(&sk, order, nrule, o);
	for (size_t i = 0; i < nrule; i++) {
		if (!ref_by_rule(&sk, order[i], o, 0)) {
			order[nwide++] = order[i];
		}
	}
	// Those with no room by their frame, in turn, along the sides
	// and further out; with none still, left off, which pcbcheck notes.
	for (size_t i = 0; i < nwide; i++) {
		if (!ref_by_rule(&sk, order[i], o, 1)) {
			sk.off = pcb_grow(sk.off, sk.noff, sizeof *sk.off);
			sk.off[sk.noff++] = order[i];
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		fp_strokes(&sk, q);
		if (sk.has[q]) {
			int sd = ref_side(b, q);
			struct pcb_stroke pen = { 0, 0, 0,	   0,
						  0, q, sk.has[q], sd };

			text_strokes(&sk.out, &pen, b->part[q].ref, &sk.at[q]);
			sk.ref = pcb_grow(sk.ref, sk.nref, sizeof *sk.ref);
			sk.ref[sk.nref] =
				ref_text(b->part[q].ref, &sk.at[q], q, sd);
			sk.ref[sk.nref++].shrunk =
				sk.at[q].size < b->refsize - EPS && ruled[q];
		}
	}
	for (size_t i = 0; i < sk.ink.n; i++) {
		stroke(&sk.out, sk.ink.s[i]);
	}
	free(sk.ink.s);
	free((void *)box);
	free(side);
	free(at);
	free(o);
	free(order);
	free(has);
	free(ruled);
	out.s = sk.out.s;
	out.n = sk.out.n;
	out.t = sk.ref;
	out.nt = sk.nref;
	out.off = sk.off;
	out.noff = sk.noff;
	return out;
}

int pcb_ref_box(const struct pcb_strokes *ss, size_t q, double box[4])
{
	int any = 0;

	for (size_t i = 0; i < ss->n; i++) {
		const struct pcb_stroke *s = &ss->s[i];
		double h = s->w / 2;

		if (s->part != q || !s->ref) {
			continue;
		}
		if (!any) {
			box[0] = box[1] = FAR;
			box[2] = box[3] = -FAR;
		}
		any = 1;
		box[0] = fmin(box[0], fmin(s->x0, s->x1) - h);
		box[1] = fmin(box[1], fmin(s->y0, s->y1) - h);
		box[2] = fmax(box[2], fmax(s->x0, s->x1) + h);
		box[3] = fmax(box[3], fmax(s->y0, s->y1) + h);
	}
	return any;
}

static const char *const sides[] = { "above", "below", "left", "right" };

// The boxes of the designators among the strokes but part q's, to be
// freed (free_done).
static struct texts others_done(const struct pcb *b,
				const struct pcb_strokes *ss, size_t q)
{
	struct texts done = { NULL, NULL, NULL, 0 };

	done.box = pcb_alloc((b->npart + 1) * sizeof *done.box);
	done.side = pcb_alloc((b->npart + 1) * sizeof *done.side);
	done.owner = pcb_alloc((b->npart + 1) * sizeof *done.owner);
	for (size_t o = 0; o < b->npart; o++) {
		if (o != q && pcb_ref_box(ss, o, done.box[done.n])) {
			done.side[done.n] = ref_side(b, o);
			done.owner[done.n++] = o;
		}
	}
	return done;
}

static void free_done(struct texts *done)
{
	free((void *)done->box);
	free(done->side);
	free(done->owner);
}

enum {
	WAY_NAMES = 2, // The things in the way a full-size hint names,
	WAY_LEN = 160 // and room for them.
};

// What is in the way of a box of text: how many things, and the names
// of the first WAY_NAMES.
struct way {
	int n;
	char names[WAY_LEN];
};

static void way_add(struct way *w, const char *what, const char *of,
		    const char *pad)
{
	size_t k = strlen(w->names);

	if (w->n < WAY_NAMES) {
		(void)snprintf(w->names + k, sizeof w->names - k, "%s%s%s%s%s",
			       w->n ? " and " : "", what, of, *pad ? "." : "",
			       pad);
	}
	w->n++;
}

// The things in the way of box t of text of part q (text_need): the
// board edge, the designators and courtyards of its side, the openings
// and the unplated holes, the graphics, and the board's own text and
// silk lines among the strokes ss.
static struct way way_of(const struct pcb *b, const struct pcb_strokes *ss,
			 size_t q, const double t[4], const struct texts *done)
{
	int bottom = ref_side(b, q);
	struct way w = { 0, "" };

	if (off_board(b, t)) {
		way_add(&w, "the board edge", "", "");
	}
	for (size_t i = 0; i < done->n; i++) {
		if (done->side[i] == bottom && overlap(t, done->box[i])) {
			way_add(&w, "the designator of ",
				pcb_ref(&b->part[done->owner[i]]), "");
		}
	}
	for (size_t p = 0; p < b->npart; p++) {
		const struct pcb_part *o = &b->part[p];
		double r[4];

		if (!o->placed || !o->fp) {
			continue;
		}
		if (p != q && o->bottom == bottom &&
		    pcb_court_meets_box(o, t, 0)) {
			way_add(&w, "the courtyard of ", pcb_ref(o), "");
		}
		for (size_t k = 0; k < o->fp->npad; k++) {
			struct pcb_end at = { p, k };

			if (!pcb_opening(b, at, bottom, r)) {
				continue;
			}
			grow_box(r, b->silkgap);
			if (overlap(t, r)) {
				way_add(&w, "the mask opening of ", pcb_ref(o),
					o->fp->pad[k].name);
			}
		}
		for (size_t k = 0; k < o->fp->nnpth; k++) {
			npth_box(o, k, r);
			grow_box(r, b->silkgap);
			if (overlap(t, r)) {
				way_add(&w, "the unplated hole of ", pcb_ref(o),
					"");
			}
		}
	}
	{
		long g = graphics_in_way(b, q, bottom, t);

		if (g >= 0) {
			way_add(&w, "the silkscreen graphics of ",
				pcb_ref(&b->part[g]), "");
		}
		g = ink_in_way(b, ss->s, ss->n, bottom, t);
		if (g >= 0) {
			char line[24];

			(void)snprintf(line, sizeof line, "%d",
				       b->stmt[g].line);
			way_add(&w,
				!strcmp(b->stmt[g].w[0], "silk") ?
					"the silk line of line " :
					"the text of line ",
				line, "");
		}
	}
	return w;
}

// The place at full size (rule refsize) of the designator of part q by
// its frame c (ref_frame) on side sd, aligned a (ref_align), turned or
// not, as a box.
static void full_box(const struct pcb *b, const struct pcb_part *p,
		     const double c[4], int sd, int a, int rot, double t[4])
{
	struct place pl = { 0, 0, 0, 0, b->refsize, rot };
	double at[2];

	place_dims(&pl, p->ref);
	ref_at(sides[sd], a, c, (struct dims){ pl.w, pl.h }, at);
	pl.x = at[0];
	pl.y = at[1];
	place_box(&pl, t);
}

// Of the places of side sd at full size (3 alignments, 2 turns), the
// one least in the way: its way, alignment and turn.
static struct way side_best(const struct pcb *b, const struct pcb_strokes *ss,
			    size_t q, int sd, const struct texts *done, int *ba,
			    int *br)
{
	static const int am[] = { 1, 0, 2 };
	const struct pcb_part *p = &b->part[q];
	struct way best = { -1, "" };
	double c[4];

	ref_frame(p, c);
	for (int i = 0; i < SIDE_TRIES && best.n != 0; i++) {
		double t[4];
		struct way w;

		full_box(b, p, c, sd, am[i % 3], i / 3, t);
		w = way_of(b, ss, q, t, done);
		if (best.n < 0 || w.n < best.n) {
			best = w;
			*ba = am[i % 3];
			*br = i / 3;
		}
	}
	return best;
}

// The size and turn of the designator of part p as its ref statement
// gives them, into at; left as they are without one.
static void ref_stated(const struct pcb *b, const struct pcb_part *p,
		       struct place *at)
{
	const struct pcb_stmt *rs = ref_of(b, p->name);

	if (!rs) {
		return;
	}
	at->size = ref_size(b, rs);
	if (rs->n > 2 && !strcmp(rs->w[2], "at")) {
		const long r = rs->n > 6 && !strcmp(rs->w[5], "rot") ?
				       strtol(rs->w[6], NULL, DECIMAL) :
				       0;

		at->rot = (int)(((p->rot + r) / QUARTER) % 2);
	} else {
		at->rot = ref_turned(rs);
	}
}

void pcb_ref_hint(const struct pcb *b, const struct pcb_strokes *ss, size_t q,
		  char *buf, size_t len)
{
	static const char *const aligns[] = { " start", "", " end" };
	const struct pcb_part *p = &b->part[q];
	struct texts done = others_done(b, ss, q);
	struct place pl = { 0, 0, 0, 0, b->refsize, 0 };
	struct way w[4];
	int ba[4] = { 1, 1, 1, 1 };
	int br[4] = { 0, 0, 0, 0 };
	int first = 0;
	int second = -1;
	int k = 0;

	for (int sd = 0; sd < 4; sd++) {
		w[sd] = side_best(b, ss, q, sd, &done, &ba[sd], &br[sd]);
		if (w[sd].n < w[first].n) {
			first = sd;
		}
	}
	free_done(&done);
	if (w[first].n == 0) {
		int sd = ref_side(b, q);

		(void)snprintf(buf, len, "; try: ref %s %s%s%s%s", p->name,
			       sides[first], aligns[ba[first]],
			       br[first] ? " rot 90" : "",
			       sd == p->bottom ? "" :
			       sd	       ? " bottom" :
						 " top");
		return;
	}
	for (int sd = 0; sd < 4; sd++) {
		if (sd != first && (second < 0 || w[sd].n < w[second].n)) {
			second = sd;
		}
	}
	ref_stated(b, p, &pl);
	place_dims(&pl, p->ref);
	k = snprintf(buf, len,
		     "; %s needs %.2f x %.2f mm; %s it is taken by %s", p->ref,
		     pl.w, pl.h, sides[first], w[first].names);
	k = k < 0 || (size_t)k >= len ? (int)len - 1 : k;
	(void)snprintf(buf + k, len - (size_t)k, "; %s by %s", sides[second],
		       w[second].names);
}

// Appends t to s at *k.
static void append(char *s, size_t *k, const char *t)
{
	size_t m = strlen(t);

	memcpy(s + *k, t, m + 1);
	*k += m;
}

char *pcb_by(const struct pcb *b, size_t k, const struct pcb_stmt *st)
{
	char *w = pcb_words(st->w, st->n);
	char *s = NULL;
	size_t len = strlen(w) + BY_SPARE;
	size_t at = 0;
	const struct fp *f = b->part[k].fp;

	for (size_t p = 0; f && p < f->npad; p++) {
		int n = pcb_net_of(b, k, p);

		len += strlen(f->pad[p].name) +
		       strlen(n >= 0 ? b->net[n].name : "-") + 2;
	}
	s = pcb_alloc(len);
	append(s, &at, "nets");
	for (size_t p = 0; f && p < f->npad; p++) {
		int n = pcb_net_of(b, k, p);

		append(s, &at, " ");
		append(s, &at, f->pad[p].name);
		append(s, &at, " ");
		append(s, &at, n >= 0 ? b->net[n].name : "-");
	}
	append(s, &at, " by ");
	append(s, &at, w);
	free(w);
	return s;
}
