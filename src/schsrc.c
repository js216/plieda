// SPDX-License-Identifier: GPL-3.0-only
// schsrc.c -- Read a schematic source and the symbols of its library
// Copyright (c) 2026 Jakob Kastelic

// See sch(5) for the source and schsym(5) for the symbols.  Every error
// is fatal and names the file and the line.

#include "schsrc.h"
#include "stroke.h"
#include "util.h"
#include <ctype.h>
#include <dirent.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BIG 1e9 // Beyond any page, in grid units.
#define EMPTY_BOX 1e300 // The corners of a box of nothing yet.
enum {
	LINE = 4096,
	WORDS = 256,
	WHERE_SPARE = 64, // Room in where beyond a line, for the file.
	FIELDS = 8, // The most fields of a title block.
	DECIMAL = 10,
	INT_MOST = 100000, // The most size of a whole number of a source.
	NAME_LEN = 256, // Room for the name of a file of the library.
	PIN_WORDS = 5, // The words of pin NAME X Y DIR and box X0 Y0 X1 Y1.
	DRAW_KINDS = 6, // The kinds of drawing records.
	KIND_LEN = 64, // Room for the kind of a clear record.
	CLEARS = 4, // The kinds of clear records.
	TRACE_LEN = 256, // Room for the trace of a placement.
	RIGHT_ANGLE = 90, // A turn, in degrees.
	WIRE_WORDS = 5, // The words of wire PIN to PIN WAY.
	DEPTH_NONE = 1073741824, // Deeper than any port.
	PAGE_REFS = 100, // The designators of a prefix a page,
	WIDE_REFS = 1000, // and in a file with a page of more parts of one.
	REF_NUMBER_LEN = 16 // Room for the number of a designator.
};

void *sch_alloc(size_t n)
{
	void *p = calloc(1, n ? n : 1);

	if (!p) {
		sch_die("out of memory");
	}
	return p;
}

static void *grow(void *p, size_t n, size_t size)
{
	void *q = realloc(p, (n + 1) * size);

	if (!q) {
		sch_die("out of memory");
	}
	memset((char *)q + (n * size), 0, size);
	return q;
}

char *sch_strdup(const char *s)
{
	size_t n = strlen(s) + 1;
	char *d = sch_alloc(n);

	memcpy(d, s, n);
	return d;
}

void sch_warn(const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
}

// The faults faults_told, with their places.
static struct sch_said *faults_told;
static size_t nsaid;

void sch_fault(double x, double y, const char *fmt, ...)
{
	va_list ap;
	int n = 0;
	char *t = NULL;

	va_start(ap, fmt);
	n = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	t = sch_alloc((size_t)(n < 0 ? 0 : n) + 1);
	va_start(ap, fmt);
	(void)vsnprintf(t, (size_t)(n < 0 ? 0 : n) + 1, fmt, ap);
	va_end(ap);
	t[strcspn(t, "\n")] = 0;
	sch_warn("%s", t);
	faults_told = grow(faults_told, nsaid, sizeof *faults_told);
	faults_told[nsaid].text = t;
	faults_told[nsaid].x = x;
	faults_told[nsaid++].y = y;
}

size_t sch_faults(const struct sch_said **said)
{
	*said = faults_told;
	return nsaid;
}

void sch_faults_keep(size_t n)
{
	for (; nsaid > n; nsaid--) {
		free(faults_told[nsaid - 1].text);
	}
}

// Whether word n of the line, its words before it w, may be quoted: a
// name of a show statement, or, on a line that is no note, layout,
// title or field of the title block, the name or the value of a part's
// field (field NAME VALUE) or the name of its show or hide.
static int quotable(char **w, int n)
{
	if (n >= 1 && (!strcmp(w[0], "show") || !strcmp(w[0], "require"))) {
		return 1;
	}
	if (n < 2 || !strcmp(w[0], "note") || !strcmp(w[0], "layout") ||
	    !strcmp(w[0], "text") || !strcmp(w[0], "title") ||
	    !strcmp(w[0], "field")) {
		return 0;
	}
	return !strcmp(w[n - 1], "field") || !strcmp(w[n - 1], "show") ||
	       !strcmp(w[n - 1], "hide") ||
	       (n >= 3 && !strcmp(w[n - 2], "field"));
}

// Reads the quoted word at s, its quote doubled within, into its own
// room; returns the end of it, past the closing quote, or NULL if it has
// none or a blank does not follow it.
static char *quoted(char *s)
{
	char *to = s;

	for (s++;; s++) {
		if (!*s || *s == '\n') {
			return NULL;
		}
		if (*s == '"' && s[1] != '"') {
			break;
		}
		s += *s == '"';
		*to++ = *s;
	}
	s++;
	if (*s && *s != ' ' && *s != '\t' && *s != '\r' && *s != '\n') {
		return NULL;
	}
	*to = 0;
	return s;
}

// Splits the line into words at blanks; a # outside a word starts a
// comment; the name and value of a part's field may be quoted.  Returns
// the number of words, -1 if there are too many, -2 if a quote is not
// closed.
static int split(char *s, char **w)
{
	int n = 0;

	for (;;) {
		while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
			s++;
		}
		if (!*s || *s == '#') {
			return n;
		}
		if (n == WORDS) {
			return -1;
		}
		if (*s == '"' && quotable(w, n)) {
			w[n++] = s;
			s = quoted(s);
			if (!s) {
				return -2;
			}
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

// Joins the n words w with one blank between them.
static char *join(char **w, int n)
{
	size_t len = 1;
	char *s = NULL;

	for (int i = 0; i < n; i++) {
		len += strlen(w[i]) + 1;
	}
	s = sch_alloc(len);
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

static int integer(const char *s, int *v)
{
	char *end = NULL;
	long x = strtol(s, &end, DECIMAL);

	if (end == s || *end || x < -INT_MOST || x > INT_MOST) {
		return 0;
	}
	*v = (int)x;
	return 1;
}

char *sch_default_lib(const char *argv0)
{
	const char *slash = strrchr(argv0, '/');
	const char *tail = "/../lib/symbols";
	size_t n = slash ? (size_t)(slash - argv0) : 1;
	size_t m = strlen(tail) + 1;
	char *s = sch_alloc(n + m);

	memcpy(s, slash ? argv0 : ".", n);
	memcpy(s + n, tail, m);
	return s;
}

// Finds the file name of the library, or NULL.
static char *lib_file(char **lib, size_t nlib, const char *name)
{
	for (size_t i = 0; i < nlib; i++) {
		size_t room = strlen(lib[i]) + strlen(name) + 2;
		char *p = sch_alloc(room);
		FILE *f = NULL;

		(void)snprintf(p, room, "%s/%s", lib[i], name);
		f = fopen(p, "r");
		if (f) {
			(void)fclose(f);
			return p;
		}
		free(p);
	}
	return NULL;
}

char *sch_sheet_path(const struct sch *s)
{
	static const char sheets[] = "/../sheets";
	char name[NAME_LEN];
	char **dirs = (char **)sch_alloc((s->nlib + 1) * sizeof *dirs);
	char *p = NULL;
	int len = snprintf(name, sizeof name, "%s.sheet", s->sheet);

	if (len < 0 || (size_t)len >= sizeof name) {
		sch_die("%s: the name of the sheet is too long", s->sheet);
	}
	for (size_t i = 0; i < s->nlib; i++) {
		size_t room = strlen(s->lib[i]) + sizeof(sheets);

		dirs[i] = sch_alloc(room);
		(void)snprintf(dirs[i], room, "%s%s", s->lib[i], sheets);
	}
	p = lib_file(dirs, s->nlib, name);
	for (size_t i = 0; i < s->nlib; i++) {
		free(dirs[i]);
	}
	free((void *)dirs);
	return p;
}

static int side_of(const char *s)
{
	static const char *const sides[] = { "right", "above", "left",
					     "below" };

	for (int i = 0; i < 4; i++) {
		if (strcmp(s, sides[i]) == 0) {
			return i;
		}
	}
	return -1;
}

static int dir_of(const char *s)
{
	static const char *const dirs[] = { "r", "u", "l", "d" };

	for (int i = 0; i < 4; i++) {
		if (strcmp(s, dirs[i]) == 0) {
			return i;
		}
	}
	return -1;
}

// An align statement: the parts named, as said, and in what scope, and
// the line they keep to (ALIGN_H ... ALIGN_RIGHT).
enum { ALIGN_H, ALIGN_V, ALIGN_TOP, ALIGN_BOTTOM, ALIGN_LEFT, ALIGN_RIGHT };
struct align_st {
	char **name;
	long *part; // The parts named, once placing starts; -1 for none,
	long *pin; // and of a name that is a pin, the pin, else -1.
	int n, how, line;
	char *scope;
	int way; // With WAY of PART, the way (the part named last), or -1.
};

// A page being read: the library; the page; its pins and the first
// pin of each part; which parts are placed, which beside another, and
// which a fault keeps from being placed; the pin each part hangs from
// (or -1) and how far along that pin's lead it hangs; the place of each
// part; the aliases and the statements for later; the page and groups
// open (outputs.ch1), their depth, the line and where it is; the faults
// told so far; and the traces of -v, kept until the designators are
// known: the part and what placed it.  The parts are placed a block at
// a time (place_all): block is the unit being laid out, or -1 for all;
// laid tells the parts that have a place in their block, and seed, of
// the root of each unit, the part its block was started by, or -1.
struct reader {
	struct sch_lib *lib;
	struct sch *s;
	struct pinrec *pins;
	size_t npins;
	size_t *base;
	int *placed;
	int *besides;
	int *dead;
	long *anchor_of;
	int *along_of;
	struct place *places;
	size_t *unit; // The unit of each part (union-find), see units.
	long block;
	int *laid;
	long *seed;
	struct alias *aliases;
	size_t naliases;
	struct later *laters;
	size_t nlaters;
	char group_path[LINE];
	int depth;
	int line_no;
	char where[LINE + WHERE_SPARE];
	int faults;
	// The part hung across that last found no room in branches_fit, or
	// -1, and the part its lead runs into, or -1 if it found no place.
	long hang_part, hang_by;
	size_t *trace_part;
	size_t ntraces;
	char **trace_text;
	int *trace_at; // Whether the trace tells where the part stands.
	// The parts of each prefix of the page of the file being read
	// over, and whether some page holds more of one than two digits
	// number.
	char **count_prefix;
	int *count;
	size_t ncount;
	int wide;
	// The names of the fields a show statement draws on every part.
	char **show;
	size_t nshow;
	// The align statements, and of each part whether one names it.
	struct align_st *aligns;
	size_t naligns;
	char *in_align;
	// Whether the part tried keeps no room of its own round its body,
	// only the room of the parts placed: one on the line of an align
	// statement where it finds none with both.
	int tight;
	// The rows of parts hung straight out from pins side by side
	// (stagger): of each part its row, named by its first part, -1 if
	// none, -2 if not yet known; how much further out than the base of
	// its row it stands; and of the first part of a row, the base once
	// found, else -1.
	long *row_of;
	int *lift;
	int *row_base;
};

// Reads the shape NAME.sym: its records (schsym(5)), a line each, or
// more where a line ends in a backslash.
// A line of a file of the library: its path and its number.
struct lib_line {
	const char *path;
	size_t ln;
};

// A symbol being read: its shape, its file and line, the width of its
// lines so far, and the line of each pin and each drawing record.
struct sym_read {
	struct sch_shape *s;
	const char *path;
	size_t ln;
	double width;
	size_t *pin_ln;
	size_t *draw_ln;
	// The units said (unit NAME), their names, boxes and sides (the
	// shape's if they say none), and the unit of each pin and drawing
	// record, -1 for those common to all; the unit open, or -1.
	char **uname;
	double (*ubox)[4];
	int *uside, *ubox_said;
	size_t nu;
	long *pin_unit, *draw_unit, cur;
};

// The electrical type of a pin, the word s, as kept (NULL for passive);
// *ok is cleared if it is none.
static const char *pin_type(const char *s, int *ok)
{
	static const char *const types[] = { "in",   "out",   "bidir",	"tri",
					     "free", "pwrin", "pwrout", "oc",
					     "oe",   "nc" };

	if (!strcmp(s, "passive")) {
		return NULL;
	}
	for (size_t i = 0; i < sizeof types / sizeof *types; i++) {
		if (!strcmp(s, types[i])) {
			return types[i];
		}
	}
	*ok = 0;
	return NULL;
}

// The record pin NAME X Y DIR [TYPE] [number NUMBER] of a symbol, of n
// words w.
static void sym_pin(struct sym_read *sr, char **w, int n)
{
	struct sch_shape *s = sr->s;
	struct sch_pin p;
	int ok = 1;
	int t = n;

	if (n >= PIN_WORDS + 2 && !strcmp(w[n - 2], "number")) {
		t = n - 2;
	}
	p.name = sch_strdup(w[1]);
	p.dir = dir_of(w[4]);
	p.type = t == PIN_WORDS + 1 ? pin_type(w[PIN_WORDS], &ok) : NULL;
	p.num = t < n ? sch_strdup(w[n - 1]) : NULL;
	if (!integer(w[2], &p.x) || !integer(w[3], &p.y) || p.dir < 0 || !ok ||
	    t > PIN_WORDS + 1) {
		sch_die("%s:%zu: bad pin", sr->path, sr->ln);
	}
	// A number may be no other pin's name or number, nor a name another
	// pin's number.
	for (size_t i = 0; i < s->npin; i++) {
		const struct sch_pin *o = &s->pin[i];
		const char *clash = NULL;

		if (p.num && (!strcmp(p.num, o->name) ||
			      (o->num && !strcmp(p.num, o->num)))) {
			clash = p.num;
		} else if (o->num && !strcmp(p.name, o->num)) {
			clash = p.name;
		}
		if (clash) {
			sch_die("%s:%zu: pin %s: %s names or numbers pin %s",
				sr->path, sr->ln, p.name, clash, o->name);
		}
	}
	s->pin = grow(s->pin, s->npin, sizeof *s->pin);
	sr->pin_ln = grow(sr->pin_ln, s->npin, sizeof *sr->pin_ln);
	sr->pin_unit = grow(sr->pin_unit, s->npin, sizeof *sr->pin_unit);
	sr->pin_ln[s->npin] = sr->ln;
	sr->pin_unit[s->npin] = sr->cur;
	s->pin[s->npin++] = p;
}

// The record flip PIN PIN of a symbol: the two pins that trade places.
static void sym_flip(struct sym_read *sr, char **w)
{
	struct sch_shape *s = sr->s;

	for (int m = 0; m < 2; m++) {
		for (size_t i = 0; i < s->npin; i++) {
			if (!strcmp(s->pin[i].name, w[m + 1])) {
				s->flip[m] = (int)i;
			}
		}
		if (s->flip[m] < 0) {
			sch_die("%s:%zu: flip of no pin %s", sr->path, sr->ln,
				w[m + 1]);
		}
	}
}

// A drawing record of a symbol, its kind the word k of the n words w,
// drawn when when says (0 always, 1 flipped, 2 plain).
static void sym_draw(struct sym_read *sr, char **w, int n, const int kw[2])
{
	static const char *const kinds[] = { "line",  "loop",	"fill",
					     "blank", "circle", "disk" };
	struct sch_shape *s = sr->s;
	int k = kw[0];
	struct sch_draw d = { -1, kw[1], sr->width, NULL, 0 };

	for (int i = 0; i < DRAW_KINDS; i++) {
		d.kind = !strcmp(w[k], kinds[i]) ? i : d.kind;
	}
	d.n = (size_t)(n - k - 1);
	if (d.kind < 0 || (d.kind >= SCH_CIRCLE && d.n != 3) ||
	    (d.kind < SCH_CIRCLE && (d.n < 4 || d.n % 2))) {
		sch_die("%s:%zu: bad record %s", sr->path, sr->ln, w[k]);
	}
	d.xy = sch_alloc(d.n * sizeof *d.xy);
	for (size_t i = 0; i < d.n; i++) {
		d.xy[i] = strtod(w[k + 1 + (int)i], NULL);
	}
	s->draw = grow(s->draw, s->ndraw, sizeof *s->draw);
	sr->draw_ln = grow(sr->draw_ln, s->ndraw, sizeof *sr->draw_ln);
	sr->draw_unit = grow(sr->draw_unit, s->ndraw, sizeof *sr->draw_unit);
	sr->draw_ln[s->ndraw] = sr->ln;
	sr->draw_unit[s->ndraw] = sr->cur;
	s->draw[s->ndraw++] = d;
}

// The record unit NAME of a symbol: the records after it, to the next,
// draw that unit alone.
static void sym_unit(struct sym_read *sr, const char *name)
{
	for (size_t u = 0; u < sr->nu; u++) {
		if (!strcmp(sr->uname[u], name)) {
			sch_die("%s:%zu: unit %s again", sr->path, sr->ln,
				name);
		}
	}
	sr->uname = (char **)grow((void *)sr->uname, sr->nu, sizeof *sr->uname);
	sr->ubox = grow(sr->ubox, sr->nu, sizeof *sr->ubox);
	sr->uside = grow(sr->uside, sr->nu, sizeof *sr->uside);
	sr->ubox_said = grow(sr->ubox_said, sr->nu, sizeof *sr->ubox_said);
	sr->uname[sr->nu] = sch_strdup(name);
	sr->uside[sr->nu] = -1;
	sr->ubox_said[sr->nu] = 0;
	sr->cur = (long)sr->nu++;
}

// A record of a symbol of n words w.
static void sym_record(struct sym_read *sr, char **w, int n)
{
	struct sch_shape *s = sr->s;
	int kw[2] = { 0, 0 };

	if (!strcmp(w[0], "flip") && n > 3) {
		kw[0] = 1;
		kw[1] = 1;
	} else if (!strcmp(w[0], "plain") && n > 1) {
		kw[0] = 1;
		kw[1] = 2;
	}
	if (strcmp(w[0], "pin") == 0 && n >= PIN_WORDS) {
		sym_pin(sr, w, n);
	} else if (strcmp(w[0], "unit") == 0 && n == 2) {
		sym_unit(sr, w[1]);
	} else if (strcmp(w[0], "box") == 0 && n == PIN_WORDS) {
		double *b = sr->cur < 0 ? s->box : sr->ubox[sr->cur];

		for (int i = 0; i < 4; i++) {
			b[i] = strtod(w[i + 1], NULL);
		}
		if (sr->cur >= 0) {
			sr->ubox_said[sr->cur] = 1;
		}
	} else if (strcmp(w[0], "prefix") == 0 && n == 2) {
		free(s->prefix);
		s->prefix = sch_strdup(w[1]);
	} else if (strcmp(w[0], "side") == 0 && n == 2) {
		int *side = sr->cur < 0 ? &s->side : &sr->uside[sr->cur];

		*side = side_of(w[1]);
		if (*side < 0) {
			sch_die("%s:%zu: bad side", sr->path, sr->ln);
		}
	} else if (strcmp(w[0], "swap") == 0 && n >= 3) {
		s->swap = join(w + 1, n - 1);
	} else if (strcmp(w[0], "flip") == 0 && n == 3) {
		sym_flip(sr, w);
	} else if (strcmp(w[0], "flag") == 0 && n == 2) {
		s->flag = sch_strdup(w[1]);
	} else if (strcmp(w[0], "numbers") == 0 && n == 1) {
		s->numbers = 1;
	} else if (strcmp(w[0], "names") == 0 && n == 1) {
		s->names = 1;
	} else if (strcmp(w[0], "board") == 0 && n == 2 &&
		   strcmp(w[1], "no") == 0) {
		s->offboard = 1;
	} else if (strcmp(w[0], "drawing") == 0 && n == 1) {
		s->drawing = 1;
	} else if (strcmp(w[0], "width") == 0 && n == 2) {
		sr->width = strtod(w[1], NULL);
	} else {
		sym_draw(sr, w, n, kw);
	}
}

// Reads a line of a symbol into buf, of room n, from f, with the lines
// that a backslash at the end goes on to; *ln counts them.  Returns 0 at
// the end.
static int sym_line(char *buf, size_t n, FILE *f, size_t *ln)
{
	size_t len = 0;

	if (!fgets(buf, (int)n, f)) {
		return 0;
	}
	len = strlen(buf);
	(*ln)++;
	// A line that ends in a backslash goes on on the next.
	while (len >= 2 && buf[len - 2] == '\\' && buf[len - 1] == '\n' &&
	       len < n - 1 && fgets(buf + len - 2, (int)(n - len + 2), f)) {
		(*ln)++;
		len = strlen(buf);
	}
	return 1;
}

#define LEAD_EPS 0.01 // How near two ends of a drawing meet, in points.

// The pieces of a line or loop record d: a straight line each between
// its points, and for a loop the one back to the first; 0 for others.
static size_t pieces(const struct sch_draw *d)
{
	size_t n = d->n / 2;

	if (d->kind == SCH_LINE) {
		return n - 1;
	}
	return d->kind == SCH_LOOP ? n : 0;
}

// The ends of piece j of d, a and b.
static void piece(const struct sch_draw *d, size_t j, const double **a,
		  const double **b)
{
	*a = d->xy + (2 * j);
	*b = d->xy + (2 * ((j + 1) % (d->n / 2)));
}

// The way (SCH_R ... SCH_D) straight from a to b, or -1.
static int way_to(const double *a, const double *b)
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];

	if (fabs(dy) < LEAD_EPS && fabs(dx) >= LEAD_EPS) {
		return dx > 0 ? SCH_R : SCH_L;
	}
	if (fabs(dx) < LEAD_EPS && fabs(dy) >= LEAD_EPS) {
		return dy > 0 ? SCH_U : SCH_D;
	}
	return -1;
}

// Whether pin p of shape s has its lead: a piece from its end straight
// in, against the way it points.
static int has_lead(const struct sch_shape *s, const struct sch_pin *p)
{
	const double at[2] = { p->x * SCH_GRID, p->y * SCH_GRID };

	for (size_t i = 0; i < s->ndraw; i++) {
		for (size_t j = 0; j < pieces(&s->draw[i]); j++) {
			const double *e[2];

			piece(&s->draw[i], j, &e[0], &e[1]);
			for (int k = 0; k < 2; k++) {
				if (fabs(e[k][0] - at[0]) < LEAD_EPS &&
				    fabs(e[k][1] - at[1]) < LEAD_EPS &&
				    way_to(e[k], e[!k]) == (p->dir + 2) % 4) {
					return 1;
				}
			}
		}
	}
	return 0;
}

// The way out of box (points) from a on its side straight to b beyond
// it, within the side's span; or -1.
static int lead_way(const double box[4], const double *a, const double *b)
{
	int w = way_to(a, b);
	int ax = 0; // Along the lead: x (0) or y (1).
	double side = 0;

	if (w < 0) {
		return -1;
	}
	ax = w % 2;
	side = box[w == SCH_R || w == SCH_U ? ax + 2 : ax];
	if (fabs(a[ax] - side) >= LEAD_EPS || b[!ax] < box[!ax] - LEAD_EPS ||
	    b[!ax] > box[!ax + 2] + LEAD_EPS) {
		return -1;
	}
	return w;
}

// Whether a pin of shape s stands at x y (points), pointing way w.
static int pin_at(const struct sch_shape *s, const double *at, int w)
{
	for (size_t i = 0; i < s->npin; i++) {
		const struct sch_pin *p = &s->pin[i];

		if (p->dir == w && fabs(p->x * SCH_GRID - at[0]) < LEAD_EPS &&
		    fabs(p->y * SCH_GRID - at[1]) < LEAD_EPS) {
			return 1;
		}
	}
	return 0;
}

// Tells the faults of the leads of the symbol read (schsym(5)): a pin
// without its lead, where some pin has one, and a lead out of the box
// where no pin stands.  Returns them.
static int sym_leads(const struct sym_read *sr)
{
	const struct sch_shape *s = sr->s;
	double box[4];
	int any = 0;
	int faults = 0;

	for (size_t i = 0; i < s->npin; i++) {
		any |= has_lead(s, &s->pin[i]);
	}
	for (size_t i = 0; any && i < s->npin; i++) {
		if (!has_lead(s, &s->pin[i])) {
			sch_warn("%s:%zu: pin %s has no lead", sr->path,
				 sr->pin_ln[i], s->pin[i].name);
			faults++;
		}
	}
	for (int i = 0; i < 4; i++) {
		box[i] = s->box[i] * SCH_GRID;
	}
	if (box[0] >= box[2] || box[1] >= box[3]) {
		return faults;
	}
	for (size_t i = 0; i < s->ndraw; i++) {
		for (size_t j = 0; j < pieces(&s->draw[i]); j++) {
			const double *e[2];

			piece(&s->draw[i], j, &e[0], &e[1]);
			for (int k = 0; k < 2; k++) {
				int w = lead_way(box, e[k], e[!k]);

				if (w >= 0 && !pin_at(s, e[!k], w)) {
					sch_warn("%s:%zu: a lead where no pin "
						 "stands (%g %g)",
						 sr->path, sr->draw_ln[i],
						 e[!k][0] / SCH_GRID,
						 e[!k][1] / SCH_GRID);
					faults++;
				}
			}
		}
	}
	return faults;
}

// Makes the units of the shape sr read, which says units: each a shape
// of the pins and drawing records common to all and its own, its box
// and side its own if it says them, else the shape's; and checks the
// leads of each.
static void make_units(struct reader *rd, struct sym_read *sr)
{
	struct sch_shape *s = sr->s;

	s->unit = (struct sch_shape **)sch_alloc(sr->nu * sizeof *s->unit);
	s->nunit = sr->nu;
	for (size_t u = 0; u < sr->nu; u++) {
		struct sch_shape *t = sch_alloc(sizeof *t);
		struct sym_read ur = *sr;
		long un = (long)u;

		*t = *s;
		t->unit = NULL;
		t->nunit = 0;
		t->whole = s;
		t->unitname = sr->uname[u];
		t->pin = sch_alloc((s->npin + 1) * sizeof *t->pin);
		t->common = sch_alloc(s->npin + 1);
		t->draw = sch_alloc((s->ndraw + 1) * sizeof *t->draw);
		t->npin = t->ndraw = 0;
		t->flip[0] = t->flip[1] = -1;
		ur.s = t;
		ur.pin_ln = sch_alloc((s->npin + 1) * sizeof *ur.pin_ln);
		ur.draw_ln = sch_alloc((s->ndraw + 1) * sizeof *ur.draw_ln);
		for (size_t i = 0; i < s->npin; i++) {
			if (sr->pin_unit[i] < 0 || sr->pin_unit[i] == un) {
				for (int m = 0; m < 2; m++) {
					if (s->flip[m] == (int)i) {
						t->flip[m] = (int)t->npin;
					}
				}
				ur.pin_ln[t->npin] = sr->pin_ln[i];
				t->common[t->npin] = sr->pin_unit[i] < 0;
				t->pin[t->npin++] = s->pin[i];
			}
		}
		if (t->flip[0] < 0 || t->flip[1] < 0) {
			t->flip[0] = t->flip[1] = -1;
		}
		for (size_t i = 0; i < s->ndraw; i++) {
			if (sr->draw_unit[i] < 0 || sr->draw_unit[i] == un) {
				ur.draw_ln[t->ndraw] = sr->draw_ln[i];
				t->draw[t->ndraw++] = s->draw[i];
			}
		}
		if (sr->ubox_said[u]) {
			memcpy(t->box, sr->ubox[u], sizeof t->box);
		}
		if (sr->uside[u] >= 0) {
			t->side = sr->uside[u];
		}
		rd->faults += sym_leads(&ur);
		free(ur.pin_ln);
		free(ur.draw_ln);
		s->unit[u] = t;
	}
}

static struct sch_shape *shape(struct reader *rd, char **lib, size_t nlib,
			       const char *name, const char *where)
{
	char buf[LINE];
	char *w[WORDS];
	char *path = NULL;
	char *file = NULL;
	size_t room = strlen(name) + sizeof(".sym");
	struct sym_read sr = { NULL, NULL, 0,	 SCH_LW, NULL, NULL, NULL,
			       NULL, NULL, NULL, 0,	 NULL, NULL, -1 };
	FILE *f = NULL;

	for (size_t i = 0; i < rd->lib->nshape; i++) {
		if (strcmp(rd->lib->shape[i]->name, name) == 0) {
			return rd->lib->shape[i];
		}
	}
	file = sch_alloc(room);
	(void)snprintf(file, room, "%s.sym", name);
	path = lib_file(lib, nlib, file);
	if (!path) {
		sch_die("%s: no symbol %s in the library", where, name);
	}
	f = fopen(path, "r");
	if (!f) {
		sch_die("%s: cannot read", path);
	}
	sr.path = path;
	sr.s = sch_alloc(sizeof *sr.s);
	sr.s->name = sch_strdup(name);
	sr.s->prefix = sch_strdup("X");
	sr.s->side = 0;
	sr.s->flip[0] = sr.s->flip[1] = -1;
	while (sym_line(buf, sizeof buf, f, &sr.ln)) {
		int n = split(buf, w);

		if (n >= 1 && w[0][0] != '#') {
			sym_record(&sr, w, n);
		}
	}
	(void)fclose(f);
	if (sr.s->flag ? sr.s->npin != 1 : sr.s->drawing && sr.s->npin != 1) {
		sch_die("%s: a flag or a drawing has one pin", path);
	}
	if (sr.nu && (sr.s->flag || sr.s->drawing)) {
		sch_die("%s: a flag or a drawing has no units", path);
	}
	if (sr.nu) {
		make_units(rd, &sr);
	} else {
		rd->faults += sym_leads(&sr);
	}
	free(sr.pin_ln);
	free(sr.draw_ln);
	free(sr.pin_unit);
	free(sr.draw_unit);
	free(sr.ubox);
	free(sr.uside);
	free(sr.ubox_said);
	free((void *)sr.uname);
	free(path);
	free(file);
	rd->lib->shape = (struct sch_shape **)grow((void *)rd->lib->shape,
						   rd->lib->nshape,
						   sizeof *rd->lib->shape);
	rd->lib->shape[rd->lib->nshape++] = sr.s;
	return sr.s;
}

// Reads the device NAME: a pin table if the library has a file of that
// name, else the generic shape NAME.sym.
// A record of the pin table of device d at the line ln of path.
static void table_record(struct reader *rd, struct sch_device *d,
			 const struct lib_line *at, char **w, int n)
{
	char **lib = rd->s->lib;
	size_t nlib = rd->s->nlib;

	if (strcmp(w[0], "shape") == 0 && n == 2 && !d->shape) {
		d->shape = shape(rd, lib, nlib, w[1], at->path);
		d->pnum = (char **)sch_alloc(d->shape->npin * sizeof *d->pnum);
	} else if (strcmp(w[0], "prefix") == 0 && n == 2) {
		d->prefix = sch_strdup(w[1]);
	} else if (strcmp(w[0], "pin") == 0 && n == 3 && d->shape) {
		size_t i = 0;

		while (i < d->shape->npin &&
		       strcmp(d->shape->pin[i].name, w[1]) != 0) {
			i++;
		}
		if (i == d->shape->npin) {
			sch_die("%s:%zu: shape %s has no pin %s", at->path,
				at->ln, d->shape->name, w[1]);
		}
		d->pnum[i] = sch_strdup(w[2]);
	} else if (strcmp(w[0], "nc") == 0 && n >= 2) {
		d->nc = join(w + 1, n - 1);
	} else {
		sch_die("%s:%zu: bad record", at->path, at->ln);
	}
}

// Reads the pin table of device d at path.
static void read_table(struct reader *rd, struct sch_device *d,
		       const char *path)
{
	char buf[LINE];
	char *w[WORDS];
	struct lib_line at = { path, 0 };
	FILE *f = fopen(path, "r");

	if (!f) {
		sch_die("%s: cannot read", path);
	}
	while (fgets(buf, sizeof buf, f)) {
		int n = split(buf, w);

		at.ln++;
		if (n) {
			table_record(rd, d, &at, w, n);
		}
	}
	(void)fclose(f);
	if (!d->shape) {
		sch_die("%s: no shape record", path);
	}
	for (size_t i = 0; i < d->shape->npin; i++) {
		if (d->shape->pin[i].num) {
			free(d->pnum[i]);
			d->pnum[i] = d->shape->pin[i].num;
		}
		if (!d->pnum[i]) {
			sch_die("%s: no number for pin %s", path,
				d->shape->pin[i].name);
		}
	}
	if (!d->prefix) {
		d->prefix = d->shape->prefix;
	}
}

// Makes the device of each unit of the shape of device d, if it has
// units: each pin numbered as d numbers the pin of its name.
static void unit_devices(struct sch_device *d)
{
	const struct sch_shape *s = d->shape;

	if (!s->nunit) {
		return;
	}
	d->unit = (struct sch_device **)sch_alloc(s->nunit * sizeof *d->unit);
	for (size_t u = 0; u < s->nunit; u++) {
		struct sch_device *e = sch_alloc(sizeof *e);
		const struct sch_shape *t = s->unit[u];

		*e = *d;
		e->unit = NULL;
		e->whole = d;
		e->shape = s->unit[u];
		e->pnum = (char **)sch_alloc((t->npin + 1) * sizeof *e->pnum);
		for (size_t p = 0; p < t->npin; p++) {
			for (size_t i = 0; i < s->npin; i++) {
				if (!strcmp(s->pin[i].name, t->pin[p].name)) {
					e->pnum[p] = d->pnum[i];
				}
			}
		}
		d->unit[u] = e;
	}
}

static struct sch_device *device(struct reader *rd, char **lib, size_t nlib,
				 const char *name, const char *where)
{
	char *path = NULL;
	struct sch_device *d = NULL;

	for (size_t i = 0; i < rd->lib->ndev; i++) {
		if (strcmp(rd->lib->dev[i]->name, name) == 0) {
			return rd->lib->dev[i];
		}
	}
	d = sch_alloc(sizeof *d);
	d->name = sch_strdup(name);
	path = lib_file(lib, nlib, name);
	if (!path) {
		int numbered = 0;

		d->shape = shape(rd, lib, nlib, name, where);
		d->prefix = d->shape->prefix;
		d->pnum = (char **)sch_alloc(d->shape->npin * sizeof *d->pnum);
		for (size_t i = 0; i < d->shape->npin; i++) {
			d->pnum[i] = d->shape->pin[i].name;
			numbered |= d->shape->pin[i].num != NULL;
		}
		// A shape that numbers a pin numbers its pins as a table
		// does, the rest by their names.
		for (size_t i = 0; numbered && i < d->shape->npin; i++) {
			const struct sch_pin *p = &d->shape->pin[i];

			d->pnum[i] = p->num ? p->num : sch_strdup(p->name);
		}
	} else {
		read_table(rd, d, path);
		free(path);
	}
	unit_devices(d);
	rd->lib->dev = (struct sch_device **)grow(
		(void *)rd->lib->dev, rd->lib->ndev, sizeof *rd->lib->dev);
	rd->lib->dev[rd->lib->ndev++] = d;
	return d;
}

const char *sch_pnum(const struct sch_device *d, size_t p)
{
	return d->pnum[p];
}

struct sch_at sch_pin_at(const struct sch_part *q, size_t p)
{
	struct sch_at at = { 0, 0, 0 };
	const struct sch_shape *sh = q->dev->shape;
	const struct sch_pin *pin = NULL;
	int px = 0;
	int py = 0;
	int d = 0;

	if (q->flip && sh->flip[0] >= 0) {
		if ((int)p == sh->flip[0]) {
			p = (size_t)sh->flip[1];
		} else if ((int)p == sh->flip[1]) {
			p = (size_t)sh->flip[0];
		}
	}
	pin = &sh->pin[p];
	px = pin->x;
	py = pin->y;
	d = pin->dir;
	if (q->mirror) {
		px = -px;
		if (d == SCH_R) {
			d = SCH_L;
		} else if (d == SCH_L) {
			d = SCH_R;
		}
	}
	for (int i = 0; i < q->rot; i++) {
		int t = px;

		px = -py;
		py = t;
		d = (d + 1) % 4;
	}
	at.x = q->x + px;
	at.y = q->y + py;
	at.dir = d;
	return at;
}

void sch_box(const struct sch_part *q, double b[4])
{
	const double *s = q->dev->shape->box;
	const double x[4] = { s[0], s[2], s[2], s[0] };
	const double y[4] = { s[1], s[1], s[3], s[3] };

	b[0] = b[1] = BIG;
	b[2] = b[3] = -BIG;
	for (int i = 0; i < 4; i++) {
		double px = q->mirror ? -x[i] : x[i];
		double py = y[i];

		for (int k = 0; k < q->rot; k++) {
			double t = px;

			px = -py;
			py = t;
		}
		px += q->x;
		py += q->y;
		b[0] = px < b[0] ? px : b[0];
		b[1] = py < b[1] ? py : b[1];
		b[2] = px > b[2] ? px : b[2];
		b[3] = py > b[3] ? py : b[3];
	}
}

double sch_text_width(const char *s, double size)
{
	return stroke_width(s, size);
}

// The words of the value line of q: its value and DNP if it is not
// fitted, into word, room for two; returns their number, and sets
// *first to whether the first is its value.
static size_t value_words(const struct sch_part *q, const char **word,
			  int *first)
{
	size_t n = 0;

	*first = q->value && !q->novalue;
	if (*first) {
		word[n++] = q->value;
	}
	if (q->dnp) {
		word[n++] = "DNP";
	}
	return n;
}

size_t sch_value_lines(const struct sch_part *q, char **line)
{
	const char *word[2];
	int first = 0;
	size_t n = value_words(q, word, &first);
	size_t k = 0;

	if (n) {
		size_t a = strlen(word[0]);
		size_t b = n > 1 ? strlen(word[1]) : 0;
		char *v = sch_alloc(a + b + 2);

		memcpy(v, word[0], a);
		if (n > 1) {
			v[a] = ' ';
			memcpy(v + a + 1, word[1], b);
			a += b + 1;
		}
		v[a] = 0;
		line[k++] = v;
	}
	for (size_t i = 0, f = 0; i < q->nfield && !q->novalue; i++) {
		if (q->shown[i] && f++ < SCH_LINES - 2) {
			line[k++] = sch_strdup(q->field[(2 * i) + 1]);
		}
	}
	return k;
}

char *sch_designator(const struct sch_part *q)
{
	const char *u = q->dev->shape->unitname ? q->dev->shape->unitname : "";
	size_t n = strlen(q->dev->prefix) + strlen(u) + REF_NUMBER_LEN + 4;
	char *d = sch_alloc(n);

	if (q->ref) {
		(void)snprintf(d, n, "%s%s", q->ref, u);
	} else {
		(void)snprintf(d, n, "%s400%s", q->dev->prefix, u);
	}
	return d;
}

// A width and a height, points.
struct sch_dims {
	double w, h;
};

// The size in points of the label of a part: its designator over the
// lines of sch_value_lines.  The designator is taken as its prefix and
// three digits until it is known.
static struct sch_dims label_size(const struct sch_part *q)
{
	char *line[SCH_LINES - 1];
	size_t n = sch_value_lines(q, line);
	struct sch_dims d = { 0, 0 };

	{
		char *ref = sch_designator(q);

		d.w = sch_text_width(q->dev->prefix, SCH_TEXT) +
		      sch_text_width(ref + strlen(q->dev->prefix), SCH_TEXT);
		free(ref);
	}
	for (size_t i = 0; i < n; i++) {
		d.w = fmax(d.w, sch_text_width(line[i], SCH_TEXT));
		free(line[i]);
	}
	d.h = SCH_DESCENT + SCH_TEXT + ((double)n * SCH_LEAD);
	return d;
}

// The statements are read first and carried out after: names are
// looked up once all are known, and the parts are placed in the order
// their anchors allow, not the order they were written.
enum { ROOT, FROM, BESIDE, OF, BETWEEN, BOTTOM, CORNER }; // How placed.
enum { FLAT = 1, UPRIGHT }; // How a part of two pins is said to lie.

struct place {
	int kind, dir, line;
	int lie; // FLAT or UPRIGHT if its statement says so, else 0.
	int across; // Whether between is said across, of two lines.
	char *by; // The pin of the part said to join by, or NULL,
	size_t bypin; // and its index.
	int near; // Whether it hangs right at its pin, said near.
	char *ref[2], *scope;
	size_t pid[2], part; // The pins or the part it is placed against.
	int onpin; // Whether of names a pin of the part, PART.PIN,
	size_t opin; // and its index.
	char *group; // Or the group, as its path and a dot ("ch1.").
};

// A pin: the root of its net (union-find), how far along its lead its
// branches reach, whether its line goes on (series: a part placed from
// it continues it), and its flag.  The pins a
// statement joins (a placement, a wire, a flag to its pin) are a set
// of their own within the net (set, union-find), which flags of one
// name join to others; at the root of each, the group of its pins
// without a flag, or -1, and whether a pin with a flag has joined it.
struct pinrec {
	size_t part, pin, up, set;
	int rest, rflag;
	int led; // Whether its part was placed by it: joined to another's.
	int reach, series, used, line;
	struct sch_shape *flag;
	const char *global; // The global name the pin is on, if any.
	long flagpart; // The part that draws the flag, or -1.
	// The name a name statement gives the pin's net, if any, and the
	// line of the statement.
	const char *named;
	int named_line;
	// Of a ground on a pin across tied to another pin of its part
	// (tie_of), whether it finds no room past the turn of the tie.
	int tie_short;
	// Of a supply that stands as a T and would stand across a wire
	// said from the pin (name_tees), or is said plain, its device as a
	// T; else NULL.
	struct sch_device *tee_dev;
	int plain; // Whether its supply is said plain.
};

struct alias {
	char *name, *ref, *scope; // The full name, what it stands for.
	int depth, line;
	long pid; // The pin, once known, or -1.
};

// A statement to be carried out once the names are known: a wire, a
// flag.
struct later {
	int kind, side, line;
	char *ref[2], *scope, *name;
	long pid; // Of a class, its pin once known, or -1.
	int straight; // Of a wire, whether it is said straight.
	int plain; // Of a supply, whether it is said plain.
};

enum { WIRE, FLAG, NC, CLASS, ABOUT, BADGE, NAME, TEXT };

static const int way_dx[4] = { 1, 0, -1, 0 };
static const int way_dy[4] = { 0, 1, 0, -1 };
static const char *const way_name[4] = { "right", "up", "left", "down" };

// Tells a fault of the source and goes on, counted in n.
#define FLAG_PAD 0.6 // A flag's label beyond its text, in grid units,
#define FLAG_OUT 0.4 // and how far it stands out from the pin.
#define FLAG_TEXT_OFF 2.5 // The text of a flag beyond its end, in points,
#define PORT_TIP 1.7 // and the tip of a port before it,
#define GLOBAL_TIP 1.2 // and of a global.
#define LABEL_GAP_X 0.3 // From a body to its label beside it,
#define LABEL_GAP_Y 0.4 // and above or below it.
#define EXIT_ROOM 0.5 // Round the first step out of a pin, in grid units.
#define CLEAR_PAD SCH_CLEAR_PAD // How far apart bodies keep,
#define UNIT_ROOM 3.0 // and those of two units more, in grid units.
#define SCALE_MIN 0.1 // The least scale of a page, past it,
#define SCALE_MAX 10.0 // and the most.

#define fault(n, ...) (sch_fault(NAN, NAN, __VA_ARGS__), (n)++)

// Room: from a pin to what continues it (FIRST) or to its first branch
// (HANG), and the least from a branch to the next or to what continues
// past them (STEP); the labels widen it.  FAR is as far as a part is
// pushed to find room.
// How far across its pin a ground or chassis narrowed to its pin's band
// reaches, in grid units, either way.
#define NARROW 0.4
enum { FIRST = 2, HANG = 3, STEP = 2, BESIDE_OFF = 3, OF_GAP = 2, FAR = 80 };
enum { PAIR_GAP = 2 }; // Between parts in parallel, in grid units.
// The gap out from the line of two pins past which a thing is not one
// that stands between them, in grid units.
enum { BETWEEN_ROOM = 4 };
enum { ROOT_GAP = 6 }; // Right of all placed, a part against nothing.
enum { BOTTOM_GAP = 6 }; // From the drawing down to the row at the bottom.
enum { PORT_OFF = 3 }; // From its pin out to a port with no branches.
enum { FLAG_ROWS = 2 }; // The rows a flag takes past the end of a part.

// Whether buf is a record clear KIND D: its KIND into kind, D into *d.
static int clear_record(const char *buf, char kind[KIND_LEN], double *d)
{
	int n = 0;
	char *end = NULL;

	if (sscanf(buf, "clear %63s%n", kind, &n) != 1) {
		return 0;
	}
	*d = strtod(buf + n, &end);
	return end != buf + n;
}

// Reads the room the drawing keeps from the clear records of the sheet
// template: clear body, text, label and flag, each in points.
static void read_clearances(struct reader *rd, struct sch *s)
{
	static const char *const what[CLEARS] = { "body", "text", "label",
						  "flag" };
	double *v[CLEARS] = { &s->clear_body, &s->clear_text, &s->clear_label,
			      &s->clear_flag };
	char *path = sch_sheet_path(s);
	char *buf = NULL;
	size_t cap = 0;
	char kind[KIND_LEN];
	int have[CLEARS] = { 0, 0, 0, 0 };
	FILE *f = path ? fopen(path, "r") : NULL;

	if (!f) {
		fault(rd->faults, "%s: no sheet %s in the library", s->file,
		      s->sheet);
		free(path);
		return;
	}
	while (get_line(&buf, &cap, f) > 0) {
		double d = NAN;

		if (!clear_record(buf, kind, &d)) {
			continue;
		}
		for (int i = 0; i < CLEARS; i++) {
			if (!strcmp(kind, what[i]) && d >= 0) {
				*v[i] = d;
				have[i] = 1;
			}
		}
	}
	(void)fclose(f);
	free(buf);
	for (int i = 0; i < CLEARS; i++) {
		if (!have[i]) {
			fault(rd->faults, "%s: no clear %s", path, what[i]);
		}
	}
	free(path);
}

static void at_line(struct reader *rd, int line)
{
	(void)snprintf(rd->where, sizeof rd->where, "%s:%d", rd->s->file, line);
}

static size_t root(struct reader *rd, size_t i)
{
	while (rd->pins[i].up != i) {
		rd->pins[i].up = rd->pins[rd->pins[i].up].up;
		i = rd->pins[i].up;
	}
	return i;
}

// The set of pin i: the root of the pins the statements join it to.
static size_t set_of(struct reader *rd, size_t i)
{
	while (rd->pins[i].set != i) {
		rd->pins[i].set = rd->pins[rd->pins[i].set].set;
		i = rd->pins[i].set;
	}
	return i;
}

// Puts the pins a and b on one net, as flags of one name do.
static void join_nets(struct reader *rd, size_t a, size_t b)
{
	rd->pins[a].used = rd->pins[b].used = 1;
	rd->pins[root(rd, a)].up = root(rd, b);
}

// Joins the pins a and b, as the statement of the line does: one net
// and one set.
static void join_pins(struct reader *rd, size_t a, size_t b, int line)
{
	struct sch_join j = { { rd->pins[a].part, rd->pins[b].part },
			      { rd->pins[a].pin, rd->pins[b].pin },
			      line };

	join_nets(rd, a, b);
	rd->pins[set_of(rd, a)].set = set_of(rd, b);
	rd->s->join = grow(rd->s->join, rd->s->njoin, sizeof *rd->s->join);
	rd->s->join[rd->s->njoin++] = j;
}

// The full name of name in the group open now.
static char *in_path(const struct reader *rd, const char *name)
{
	size_t n = strlen(rd->group_path) + strlen(name) + 2;
	char *s = sch_alloc(n);

	(void)snprintf(s, n, "%s%s%s", rd->group_path,
		       *rd->group_path ? "." : "", name);
	return s;
}

static long part_named(const struct reader *rd, const char *full)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (strcmp(rd->s->part[i].name, full) == 0) {
			return (long)i;
		}
	}
	return -1;
}

// A name and the group it is named in.
struct scoped {
	const char *name;
	const char *scope;
};

enum { NOT_HERE = -3 }; // A name not in the group looked in.

// The pin of the full name: an alias, or PART.PIN; -2 if the part has no
// such pin (the fault told), or NOT_HERE.
static long pin_named(struct reader *rd, const char *full)
{
	char obj[2 * LINE];
	char *dot = NULL;
	long q = 0;

	for (size_t i = 0; i < rd->naliases; i++) {
		if (strcmp(rd->aliases[i].name, full) == 0) {
			return rd->aliases[i].pid;
		}
	}
	memcpy(obj, full, strlen(full) + 1);
	dot = strrchr(obj, '.');
	if (!dot) {
		return NOT_HERE;
	}
	*dot++ = 0;
	q = part_named(rd, obj);
	if (q < 0) {
		return NOT_HERE;
	}
	// The part's own pin, else, of a part of units, the pin of the
	// unit that has it.
	for (size_t m = 0; m <= rd->s->npart; m++) {
		size_t j = m ? m - 1 : (size_t)q;
		const struct sch_part *r = &rd->s->part[j];
		long f = rd->s->part[q].first_unit;

		if (m && (j == (size_t)q || f < 0 || r->first_unit != f)) {
			continue;
		}
		for (size_t p = 0; p < r->dev->shape->npin; p++) {
			if (!strcmp(r->dev->shape->pin[p].name, dot) ||
			    !strcmp(r->dev->pnum[p], dot)) {
				return (long)(rd->base[j] + p);
			}
		}
	}
	fault(rd->faults, "%s: %s has no pin %s", rd->where, obj, dot);
	return -2;
}

// Looks a name up in its group, then in each group round it, out to
// the page.  kind 0 finds a part, kind 1 a pin (PART.PIN or a port).
// Returns the part or the pin, -1 for a port not yet known, -2 (the
// fault told) or NOT_HERE.
static long seek(struct reader *rd, struct scoped sn, int kind)
{
	char prefix[LINE];

	(void)snprintf(prefix, sizeof prefix, "%s", sn.scope);
	for (;;) {
		char full[2 * LINE];
		char *dot = NULL;
		long q = 0;

		(void)snprintf(full, sizeof full, "%s%s%s", prefix,
			       *prefix ? "." : "", sn.name);
		q = kind == 0 ? part_named(rd, full) : pin_named(rd, full);
		if (kind == 0 ? q >= 0 : q != NOT_HERE) {
			return q;
		}
		if (!*prefix) {
			break;
		}
		dot = strrchr(prefix, '.');
		if (dot) {
			*dot = 0;
		} else {
			*prefix = 0;
		}
	}
	return NOT_HERE;
}

// As seek, but NOT_HERE is a fault: -2.
static long lookup(struct reader *rd, struct scoped sn, int kind)
{
	long q = seek(rd, sn, kind);

	if (q == NOT_HERE) {
		fault(rd->faults, "%s: no %s %s here", rd->where,
		      kind ? "pin" : "part", sn.name);
		return -2;
	}
	return q;
}

// The pin of a name, or -1 (the fault told).
static long pin_of(struct reader *rd, struct scoped sn)
{
	long p = lookup(rd, sn, 1);

	if (p == -1) {
		fault(rd->faults, "%s: port %s leads in a circle", rd->where,
		      sn.name);
	}
	return p < 0 ? -1 : p;
}

// The path a/b, allocated.
static char *join_path(const char *a, const char *b)
{
	size_t n = strlen(a) + strlen(b) + 2;
	char *s = sch_alloc(n);

	(void)snprintf(s, n, "%s/%s", a, b);
	return s;
}

// Finds the pin table of a part number: a file of its name in lower
// case in a directory of the library (the maker's).  Returns its name
// in the library, or NULL.
static char *find_table(struct reader *rd, const char *value)
{
	char low[NAME_LEN];
	size_t i = 0;

	for (i = 0; i < sizeof low - 1 && value[i]; i++) {
		low[i] = (char)tolower((unsigned char)value[i]);
		if (low[i] == '/') {
			return NULL;
		}
	}
	low[i] = 0;
	for (size_t k = 0; k < rd->s->nlib; k++) {
		DIR *d = opendir(rd->s->lib[k]);
		const struct dirent *e = NULL;

		if (!d) {
			continue;
		}
		while ((e = readdir(d)) != NULL) {
			char *name = NULL;
			char *full = NULL;
			FILE *f = NULL;

			if (e->d_name[0] == '.') {
				continue;
			}
			name = join_path(e->d_name, low);
			full = join_path(rd->s->lib[k], name);
			f = fopen(full, "r");
			free(full);
			if (f) {
				(void)fclose(f);
				closedir(d);
				return name;
			}
			free(name);
		}
		closedir(d);
	}
	return NULL;
}

static int dir_word(const char *s)
{
	static const char *const dirs[] = { "right", "up", "left", "down" };

	for (int i = 0; i < 4; i++) {
		if (strcmp(s, dirs[i]) == 0) {
			return i;
		}
	}
	return -1;
}

// Whether s is a plain word: letters, digits, - and _ alone.
static int plain_word(const char *s)
{
	size_t n = strspn(s, "abcdefghijklmnopqrstuvwxyz"
			     "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_");

	return n && !s[n];
}

static size_t add_part(struct reader *rd, const struct sch_part *q,
		       const struct place *pl)
{
	size_t k = rd->s->npart;
	size_t n = q->dev->shape->npin;

	rd->s->part = grow(rd->s->part, k, sizeof *rd->s->part);
	rd->s->part[rd->s->npart++] = *q;
	rd->s->part[k].tie = -1;
	rd->s->part[k].hung = -1;
	rd->s->part[k].aligned = -1;
	rd->s->part[k].align_to[0] = rd->s->part[k].align_to[1] = -1;
	rd->s->part[k].first_unit = -1;
	rd->base = grow(rd->base, k, sizeof *rd->base);
	rd->placed = grow(rd->placed, k, sizeof *rd->placed);
	rd->dead = grow(rd->dead, k, sizeof *rd->dead);
	rd->besides = grow(rd->besides, k, sizeof *rd->besides);
	rd->anchor_of = grow(rd->anchor_of, k, sizeof *rd->anchor_of);
	rd->along_of = grow(rd->along_of, k, sizeof *rd->along_of);
	rd->places = grow(rd->places, k, sizeof *rd->places);
	rd->base[k] = rd->npins;
	rd->anchor_of[k] = -1;
	rd->places[k] = *pl;
	for (size_t p = 0; p < n; p++) {
		struct pinrec r;

		memset(&r, 0, sizeof r);
		r.part = k;
		r.pin = p;
		r.up = r.set = rd->npins;
		r.rest = -1;
		r.line = q->line;
		r.flagpart = -1;
		rd->pins = grow(rd->pins, rd->npins, sizeof *rd->pins);
		rd->pins[rd->npins++] = r;
	}
	return k;
}

static int in_box(const double b[4], double x, double y)
{
	return x > b[0] && x < b[2] && y > b[1] && y < b[3];
}

static int overlap(const double a[4], const double b[4])
{
	return a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3];
}

// Whether shape sh is a supply that, on a pin across, underlines its
// name over its wire: one that draws nothing.  One that draws (a bar)
// stands at the end of a lead out of the pin, as a T, its name beyond.
static int under_supply(const struct sch_shape *sh)
{
	return sh->flag && !strcmp(sh->flag, "supply") && sh->ndraw == 0;
}

// Whether shape sh is a supply that stands as a T (it draws a bar).
static int tee(const struct sch_shape *sh)
{
	return sh->flag && !strcmp(sh->flag, "supply") && sh->ndraw > 0;
}

// The box the label of a placed part takes, in grid units, on its own
// side; empty for a part without one.  A flag's text counts as its
// label.
// The box of the label of flag q, its text, out from its pin, with the
// room text keeps of the page s above and below it (of a supply on a
// pin across, over the line that underlines it); 0 if it has none.
static int flag_label_box(const struct sch *s, const struct sch_part *q,
			  double b[4])
{
	const char *flag = q->dev->shape->flag;
	struct sch_at at;
	double w = NAN;
	double h =
		(SCH_FLAG_TEXT + SCH_FLAG_DESCENT + s->clear_text) / SCH_GRID;
	double ox = NAN;
	double oy = NAN;
	int out = 0;

	if (!q->text ||
	    (strcmp(flag, "supply") != 0 && strcmp(flag, "port") != 0 &&
	     strcmp(flag, "global") != 0 && strcmp(flag, "label") != 0)) {
		return 0;
	}
	at = sch_pin_at(q, 0);
	out = (at.dir + 2) % 4;
	if (under_supply(q->dev->shape) && (out == SCH_L || out == SCH_R)) {
		// Over the line that underlines it, from the end out.
		w = ((2 * SCH_NAME_PAD) +
		     sch_text_width(q->text, SCH_FLAG_TEXT)) /
		    SCH_GRID;
		b[0] = out == SCH_L ? at.x - w : at.x;
		b[1] = at.y - (s->clear_text / SCH_GRID);
		b[2] = b[0] + w;
		b[3] = at.y + h + (SCH_NAME_GAP / SCH_GRID);
		return 1;
	}
	w = (sch_text_width(q->text, SCH_FLAG_TEXT) / SCH_GRID) + FLAG_PAD;
	if (q->turn && (out == SCH_U || out == SCH_D)) {
		// Its text reads upward along the lead, the capitals across
		// it, the room of text on each side.
		b[0] = at.x - ((SCH_FLAG_TEXT + s->clear_text) / 2 / SCH_GRID);
		b[2] = b[0] + h;
		b[1] = out == SCH_U ? at.y + FLAG_OUT : at.y - FLAG_OUT - w;
		b[3] = b[1] + w;
		return 1;
	}
	ox = w / 2;
	if (out == SCH_L) {
		ox = w;
	} else if (out == SCH_R) {
		ox = 0;
	}
	oy = (h / 2) + (SCH_FLAG_DESCENT / 2 / SCH_GRID);
	if (out == SCH_D) {
		oy = h;
	} else if (out == SCH_U) {
		oy = 0;
	}
	b[0] = at.x + (way_dx[out] * FLAG_OUT) - ox;
	b[1] = at.y + (way_dy[out] * FLAG_OUT) - oy;
	b[2] = b[0] + w;
	b[3] = b[1] + h;
	return 1;
}

int sch_own_side(const struct sch_part *q)
{
	int side = q->dev->shape->side;

	if (q->dev->shape->npin == 2 && !q->dev->shape->flag) {
		struct sch_at a = sch_pin_at(q, 0);
		struct sch_at b = sch_pin_at(q, 1);

		return abs(a.x - b.x) >= abs(a.y - b.y) ? SCH_U : SCH_R;
	}
	if (q->mirror && (side == 0 || side == 2)) {
		side = 2 - side;
	}
	return (side + q->rot) % 4;
}

double sch_name_descent(const char *s)
{
	double *seg = NULL;
	size_t n = stroke_text(s, SCH_FLAG_TEXT, &seg);
	double d = 0;

	for (size_t i = 0; i < n; i++) {
		d = fmax(d, -fmin(seg[(4 * i) + 1], seg[(4 * i) + 3]));
	}
	free(seg);
	return d;
}

int sch_underlines(const struct sch_part *q, double l[4])
{
	struct sch_at at = sch_pin_at(q, 0);
	int out = (at.dir + 2) % 4;
	double run = NAN;

	if (!under_supply(q->dev->shape) || (out != SCH_L && out != SCH_R)) {
		return 0;
	}
	run = (2 * SCH_NAME_PAD) + sch_text_width(q->text, SCH_FLAG_TEXT);
	l[0] = l[2] = at.x * SCH_GRID;
	l[1] = l[3] = at.y * SCH_GRID;
	l[2] += way_dx[out] * run;
	return 1;
}

// How far beyond the end of a flag its text goes: past the tip of a
// port or a global, in points.
static double flag_off(const char *fl)
{
	if (!strcmp(fl, "port")) {
		return PORT_TIP + FLAG_TEXT_OFF;
	}
	if (!strcmp(fl, "global")) {
		return GLOBAL_TIP + FLAG_TEXT_OFF;
	}
	return FLAG_TEXT_OFF;
}

int sch_flag_text(const struct sch_part *q, double back, double descent,
		  double b[4], double at[2], int *align)
{
	struct sch_at pin_pos = sch_pin_at(q, 0);
	int out = (pin_pos.dir + 2) % 4;
	double px = NAN;
	double py = NAN;
	double off = NAN;
	double w = NAN;
	const char *fl = q->dev->shape->flag;

	if (!q->text ||
	    (strcmp(fl, "supply") != 0 && strcmp(fl, "port") != 0 &&
	     strcmp(fl, "global") != 0 && strcmp(fl, "label") != 0)) {
		return 0;
	}
	w = sch_text_width(q->text, SCH_FLAG_TEXT);
	if (sch_underlines(q, b)) {
		*align = out == SCH_L ? 2 : 0;
		at[0] = b[0] + (way_dx[out] * (SCH_NAME_PAD - back));
		at[1] = b[1] + SCH_NAME_GAP + descent;
		b[0] = out == SCH_L ? at[0] - w : at[0];
		b[1] += SCH_NAME_GAP;
		b[2] = b[0] + w;
		b[3] = at[1] + SCH_FLAG_TEXT;
		return 1;
	}
	off = flag_off(fl);
	px = (pin_pos.x * SCH_GRID) + (way_dx[out] * off);
	py = (pin_pos.y * SCH_GRID) + (way_dy[out] * off);
	if (q->turn && (out == SCH_U || out == SCH_D)) {
		// Read upward, the capitals centred on the lead.
		*align = 0;
		at[0] = px + (SCH_FLAG_TEXT / 2);
		at[1] = out == SCH_U ? py : py - w;
		b[0] = at[0] - SCH_FLAG_TEXT;
		b[1] = at[1];
		b[2] = at[0] + SCH_FLAG_DESCENT;
		b[3] = at[1] + w;
		return 1;
	}
	at[0] = px;
	if (out == SCH_U || out == SCH_D) {
		*align = 1;
		at[1] = out == SCH_U ? py : py - SCH_FLAG_TEXT;
		b[0] = px - (w / 2);
	} else {
		*align = out == SCH_L ? 2 : 0;
		at[1] = py - (SCH_FLAG_TEXT / 2);
		b[0] = out == SCH_L ? px - w : px;
	}
	b[1] = at[1] - SCH_FLAG_DESCENT;
	b[2] = b[0] + w;
	b[3] = at[1] + SCH_FLAG_TEXT;
	return 1;
}

void sch_label_spot(const struct sch *s, const struct sch_part *q, int side,
		    double w, double h, double out, double t, double xy[2])
{
	double bx[4];
	double gap = s->clear_label;

	sch_box(q, bx);
	for (int k = 0; k < 4; k++) {
		bx[k] *= SCH_GRID;
	}
	if (side == SCH_R || side == SCH_L) {
		xy[0] = side == SCH_R ? bx[2] + gap + out :
					bx[0] - gap - out - w;
		xy[1] = (q->y * SCH_GRID) - (h / 2) + t;
	} else {
		xy[0] = (q->x * SCH_GRID) - (w / 2) + t;
		xy[1] = side == SCH_U ? bx[3] + gap + SCH_LABEL_ABOVE + out :
					bx[1] - gap - out - h - 1;
	}
}

int sch_too_near(const double t[4], const double c[4])
{
	double h = fmin(t[3] - t[1], c[3] - c[1]);
	double gap = (fmin(t[3], c[3]) - fmax(t[1], c[1]) >= h / 2 ?
			      SCH_LEVEL_GAP :
			      1) *
		     SCH_TEXT;

	return overlap((double[4]){ t[0] - gap, t[1], t[2] + gap, t[3] }, c) ||
	       overlap((double[4]){ t[0], t[1] - SCH_TEXT, t[2],
				    t[3] + SCH_TEXT },
		       c);
}

static int label_box_at(const struct sch *s, const struct sch_part *q, int want,
			double b[4])
{
	double bx[4];
	double g = SCH_GRID;
	int side = want;

	if (q->dev->shape->flag) {
		return flag_label_box(s, q, b);
	}
	if (q->dev->shape->drawing) {
		return 0;
	}
	struct sch_dims d = label_size(q);
	double w = d.w / g;
	double h = d.h / g;

	sch_box(q, bx);
	if (side < 0) {
		side = sch_own_side(q);
	}
	if (side == 0 || side == 2) {
		b[0] = side == 0 ? bx[2] + LABEL_GAP_X :
				   bx[0] - LABEL_GAP_X - w;
		b[1] = q->y - (h / 2);
	} else {
		b[0] = q->x - (w / 2);
		b[1] = side == 1 ? bx[3] + LABEL_GAP_Y :
				   bx[1] - LABEL_GAP_Y - h;
	}
	b[2] = b[0] + w;
	b[3] = b[1] + h;
	return 1;
}

static int label_box(const struct sch *s, const struct sch_part *q, double b[4])
{
	return label_box_at(s, q, q->side, b);
}

// Whether parts a and b, both of the page, stand in one row hung from
// pins side by side (stagger), which keeps its parts clear of each
// other by its own measure.
static int same_row(const struct reader *rd, size_t a, size_t b)
{
	return rd->row_of && rd->row_of[a] >= 0 &&
	       rd->row_of[a] == rd->row_of[b];
}

// A label tried: on the side, among the parts placed but skip.
struct label_try {
	int side;
	long skip;
};

// Whether the label of q, as lt tries it, keeps clear of the parts
// placed (but skip) and their labels.
static int label_clear(struct reader *rd, const struct sch_part *q,
		       const struct label_try *lt)
{
	double la[4];
	long skip = lt->skip;

	if (!label_box_at(rd->s, q, lt->side, la)) {
		return 1;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];
		double b[4];
		double lb[4];

		if (!rd->placed[i] || (long)i == skip || o == q ||
		    same_row(rd, (size_t)(q - rd->s->part), i)) {
			continue;
		}
		sch_box(o, b);
		if (overlap(la, b) ||
		    (label_box(rd->s, o, lb) && overlap(la, lb))) {
			return 0;
		}
		for (size_t p = 0; p < o->dev->shape->npin; p++) {
			int x = 0;
			int y = 0;

			{
				struct sch_at pin_pos = sch_pin_at(o, p);
				x = pin_pos.x;
				y = pin_pos.y;
			}
			if (in_box(la, x, y)) {
				return 0;
			}
		}
	}
	return 1;
}

// The side the label of q takes: its own if it is clear, else the
// first clear of the other three, or -1 if none is.
static int label_side(struct reader *rd, const struct sch_part *q, long skip)
{
	int own = 0;

	if (q->side >= 0 || q->dev->shape->flag || q->dev->shape->drawing) {
		return q->side;
	}
	own = sch_own_side(q);
	for (int i = 0; i < 4; i++) {
		struct label_try lt = { (own + i - 1) % 4, skip };

		if (i == 0) {
			lt.side = own;
		} else if (i == 1) {
			lt.side = (own + 2) % 4;
		}
		if (label_clear(rd, q, &lt)) {
			return lt.side;
		}
	}
	return -2;
}

// The boxes that part q keeps clear of a part placed: its own a, the
// part's b, and the part's label lb if it has one.
struct clear_boxes {
	double a[4];
	double b[4];
	double lb[4];
	int has_lb;
};

// Whether the pins of part q keep clear of the pin at of a part placed:
// none on it, in its body or label, or on the point just out from it,
// nor it on theirs; and its own point out of the box of q.
static int pins_clear(const struct sch_part *q, struct sch_at at,
		      const struct clear_boxes *cb)
{
	int x = at.x;
	int y = at.y;
	int d = at.dir;

	if (in_box(cb->a, x, y)) {
		return 0;
	}
	for (size_t r = 0; r < q->dev->shape->npin; r++) {
		struct sch_at pin_pos = sch_pin_at(q, r);
		int x2 = pin_pos.x;
		int y2 = pin_pos.y;
		int d2 = pin_pos.dir;

		// A pin keeps the point out from it free, for its wire or
		// its flag.
		if ((x2 == x && y2 == y) || in_box(cb->b, x2, y2) ||
		    (cb->has_lb && in_box(cb->lb, x2, y2)) ||
		    (x2 + way_dx[d2] == x && y2 + way_dy[d2] == y) ||
		    (x + way_dx[d] == x2 && y + way_dy[d] == y2) ||
		    (x + way_dx[d] == x2 + way_dx[d2] &&
		     y + way_dy[d] == y2 + way_dy[d2]) ||
		    in_box(cb->b, x2 + way_dx[d2], y2 + way_dy[d2]) ||
		    in_box(cb->a, x + way_dx[d], y + way_dy[d])) {
			return 0;
		}
	}
	return 1;
}

// The box of part q, pad out, into b.
static void padded_box(const struct sch_part *q, double pad, double b[4])
{
	sch_box(q, b);
	b[0] -= pad;
	b[1] -= pad;
	b[2] += pad;
	b[3] += pad;
}

// The gap between the boxes a and b: 0 if they meet.
static double gap_of(const double a[4], const double b[4])
{
	double dx = fmax(fmax(b[0] - a[2], a[0] - b[2]), 0);
	double dy = fmax(fmax(b[1] - a[3], a[1] - b[3]), 0);

	return hypot(dx, dy);
}

// Whether the label of part a, centred on its side (or where the page
// drawn before put it, as the lib tells), stands nearer the body of part
// b than its own, so that it would read as b's: the label keeps its
// place, so b must stand off.  Flags and drawings read as no part's.
static int reads_as(const struct reader *rd, const struct sch_part *a,
		    const struct sch_part *b)
{
	double lb[4];
	double ba[4];
	double bb[4];
	const struct sch_lib *l = rd->lib;
	size_t k = 0;

	if (a->dev->shape->flag || a->dev->shape->drawing ||
	    b->dev->shape->flag || b->dev->shape->drawing) {
		return 0;
	}
	while (k < l->nread && strcmp(l->read_part[k], a->name) != 0) {
		k++;
	}
	if (k < l->nread) {
		for (int j = 0; j < 4; j++) {
			lb[j] = l->read_box[k][j] + (j % 2 ? a->y : a->x);
		}
	} else if (!label_box(rd->s, a, lb)) {
		return 0;
	}
	sch_box(a, ba);
	sch_box(b, bb);
	return gap_of(lb, bb) < gap_of(lb, ba);
}

#define TITLE_GAP 0.5 // Between a group's title and its parts, in units,
#define TITLE_LINE 1 // and the room it keeps past that for a line.

static int in_units(const struct reader *rd, size_t i);

// Whether part q of the page s is of the group of path g, or a group in
// it: a flag as the part it stands on.
static int of_group(const struct sch *s, const struct sch_part *q,
		    const char *g)
{
	size_t len = strlen(g);

	if (q->dev->shape->flag && q->hung >= 0) {
		q = &s->part[q->hung];
	}
	return !strncmp(q->name, g, len) && q->name[len] == '.';
}

// The box a text statement t of a group keeps for its title, in units:
// TITLE_GAP out from the box of the bodies and labels of the group's
// parts placed (in_units), and of the flags they stand on, and
// TITLE_LINE deeper, for a line between, on the side its badge statement says, else
// above, centred on it; returns 0 if none of its parts is placed yet,
// and a part of the group into *part.
static int title_box(const struct reader *rd, const struct sch_text *t,
		     double b[4], size_t *part)
{
	double e[4] = { 1e9, 1e9, -1e9, -1e9 };
	double w = sch_text_width(t->text, SCH_TEXT) / SCH_GRID;
	double h = (SCH_TEXT + SCH_DESCENT) / SCH_GRID;
	int way = SCH_U;
	int any = 0;

	for (size_t j = 0; j < rd->s->nbadge; j++) {
		if (!strcmp(rd->s->badge[j].group, t->group)) {
			way = rd->s->badge[j].way;
		}
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *q = &rd->s->part[i];
		double c[4];

		if (!in_units(rd, i) || !of_group(rd->s, q, t->group)) {
			continue;
		}
		sch_box(q, c);
		for (int pass = 0; pass < 2; pass++) {
			e[0] = fmin(e[0], c[0]);
			e[1] = fmin(e[1], c[1]);
			e[2] = fmax(e[2], c[2]);
			e[3] = fmax(e[3], c[3]);
			if (!label_box(rd->s, q, c)) {
				break;
			}
		}
		if (!q->dev->shape->flag) {
			*part = i;
			any = 1;
		}
	}
	if (!any) {
		return 0;
	}
	// Room for a line between the title and the parts, TITLE_LINE.
	if (way == SCH_U || way == SCH_D) {
		h += TITLE_LINE;
		b[0] = ((e[0] + e[2]) / 2) - (w / 2);
		b[1] = way == SCH_U ? e[3] + TITLE_GAP : e[1] - TITLE_GAP - h;
	} else {
		w += TITLE_LINE;
		b[0] = way == SCH_R ? e[2] + TITLE_GAP : e[0] - TITLE_GAP - w;
		b[1] = ((e[1] + e[3]) / 2) - (h / 2);
	}
	b[2] = b[0] + w;
	b[3] = b[1] + h;
	return 1;
}

// The part of the group of a title that part i, of no group of the
// title's, stands on the room of, as box a (in units); -1 if none.
static long on_title(const struct reader *rd, const struct sch_part *q,
		     const double a[4])
{
	for (size_t k = 0; k < rd->s->ntext; k++) {
		double tb[4];
		size_t part = 0;

		if (!of_group(rd->s, q, rd->s->text[k].group) &&
		    title_box(rd, &rd->s->text[k], tb, &part) &&
		    overlap(a, tb)) {
			return (long)part;
		}
	}
	return -1;
}

// Whether part q, where it stands, keeps clear of the parts placed, and
// of skip: no body or label on a body, a pin or a label, and no pin on a
// pin or on the point just out from one.  A body keeps CLEAR_PAD round
// it, a flag none, so the flags of two pins side by side stand so; and
// a supply that stands as a T keeps none from a flag, so the T's of two
// pins side by side stand so too.
// The part placed, but skip, that part q, where it stands, does not
// keep clear of (as clear has it), or -1 if none; -2 if q's own text
// finds no clear side.
static long in_way(struct reader *rd, const struct sch_part *q, long skip)
{
	struct clear_boxes cb;

	if (label_side(rd, q, skip) == -2) {
		return -2;
	}
	padded_box(q, q->dev->shape->flag || rd->tight ? 0 : CLEAR_PAD, cb.a);
	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];

		if (!rd->placed[i] || (long)i == skip ||
		    same_row(rd, (size_t)(q - rd->s->part), i)) {
			continue;
		}
		padded_box(o,
			   q->dev->shape->flag && tee(o->dev->shape) ?
				   0 :
				   CLEAR_PAD,
			   cb.b);
		cb.has_lb = label_box(rd->s, o, cb.lb);
		if (overlap(cb.a, cb.b) ||
		    (cb.has_lb && overlap(cb.a, cb.lb)) || reads_as(rd, o, q)) {
			return (long)i;
		}
		for (size_t p = 0; p < o->dev->shape->npin; p++) {
			if (!pins_clear(q, sch_pin_at(o, p), &cb)) {
				return (long)i;
			}
		}
	}
	return on_title(rd, q, cb.a);
}

static int clear(struct reader *rd, const struct sch_part *q, long skip)
{
	return in_way(rd, q, skip) == -1;
}

// Whether a wire leaves pin i, which has a flag, for another pin: it is
// the first pin with a flag of its set, which the pins without one are
// wired to (make_nets), and there is one.
static int leads(struct reader *rd, size_t i)
{
	int others = 0;

	if (rd->pins[i].flagpart < 0) {
		return 0;
	}
	for (size_t j = 0; j < rd->npins; j++) {
		if (set_of(rd, j) != set_of(rd, i)) {
			continue;
		}
		if (j < i && rd->pins[j].flagpart >= 0) {
			return 0;
		}
		others = others ||
			 (rd->pins[j].flagpart < 0 &&
			  !rd->s->part[rd->pins[j].part].dev->shape->flag);
	}
	return others;
}

// Whether a wire said in the source ends at pin p of part k, or the
// bar of a row will: a part stands beside part k, or it beside one, and
// a wire leaves the pin; so a flag on the pin leaves room for the
// junction.
static int wired_pin(struct reader *rd, size_t k, size_t p)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (!rd->dead[i] && !rd->dead[k] &&
		    ((rd->places[i].kind == BESIDE && rd->places[i].part == k) ||
		     (i == k && rd->places[k].kind == BESIDE)) &&
		    leads(rd, rd->base[k] + p)) {
			return 1;
		}
	}
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];

		if ((h->part[0] == k && h->pin[0] == p) ||
		    (h->part[1] == k && h->pin[1] == p)) {
			return 1;
		}
	}
	return 0;
}

// Whether the pin a unit over pin pid, of its part and pointing the
// same way, is on another net and has a wire said to a pin of a part
// placed above it: that wire leaves the pin and turns up a unit out
// from its end, in line with the lead of a ground under it there.
static int wired_over(struct reader *rd, size_t pid)
{
	size_t k = rd->pins[pid].part;
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(q, rd->pins[pid].pin);

	for (size_t i = 0; at.dir % 2 == 0 && i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];

		for (int e = 0; e < 2; e++) {
			size_t o = h->part[1 - e];
			struct sch_at a;
			struct sch_at b;

			if (h->part[e] != k || o == k || !rd->placed[o]) {
				continue;
			}
			a = sch_pin_at(q, h->pin[e]);
			b = sch_pin_at(&rd->s->part[o], h->pin[1 - e]);
			if (a.dir == at.dir && a.x == at.x && a.y == at.y + 1 &&
			    b.y > a.y &&
			    root(rd, rd->base[k] + h->pin[e]) !=
				    root(rd, pid)) {
				return 1;
			}
		}
	}
	return 0;
}

// The pin of its own part under pin pid, a pin across, pointing the
// same way, that a wire said ties pin pid to; or -1.
static long tie_of(const struct reader *rd, size_t pid)
{
	const struct pinrec *r = &rd->pins[pid];
	const struct sch_part *q = &rd->s->part[r->part];
	struct sch_at at = sch_pin_at(q, r->pin);

	if (at.dir != SCH_L && at.dir != SCH_R) {
		return -1;
	}
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];

		for (int e = 0; e < 2; e++) {
			if (h->line > 0 && h->part[e] == r->part &&
			    h->pin[e] == r->pin && h->part[1 - e] == r->part &&
			    h->pin[1 - e] != r->pin &&
			    sch_pin_at(q, h->pin[1 - e]).dir == at.dir &&
			    sch_pin_at(q, h->pin[1 - e]).y < at.y) {
				return (long)(rd->base[r->part] +
					      h->pin[1 - e]);
			}
		}
	}
	return -1;
}

// Where the ground (or chassis) flag of a pin stands: one unit under a
// pin that points down (two if a wire is said to it), one out and one
// down from a pin that points aside, or two out where the wire said to
// the pin a unit over it turns up there (wired_over), so that wire runs
// clear of the flag's lead, or where a wire said ties the pin to one
// of its part under it (tie_of), past the turn of that wire, unless it
// finds no room there (tie_short).
static void ground_spot(struct reader *rd, size_t pid, int *fx, int *fy)
{
	size_t k = rd->pins[pid].part;
	struct sch_at at = sch_pin_at(&rd->s->part[k], rd->pins[pid].pin);
	int out = wired_over(rd, pid) ? FIRST : 1;

	if (at.dir == SCH_U) {
		at_line(rd, rd->pins[pid].line);
		fault(rd->faults,
		      "%s: a %s on a pin that points up: it hangs down, so "
		      "put it on a pin that points down or aside, wired to "
		      "this one, or turn the part (placed the other way, or "
		      "by its other pin)",
		      rd->where, rd->pins[pid].flag->flag);
	}
	if (!rd->pins[pid].tie_short && tie_of(rd, pid) >= 0) {
		out = FIRST;
	}
	*fx = at.x + (at.dir == SCH_D ? 0 : way_dx[at.dir] * out);
	// Under a pin that points down, past the junction of a wire said.
	*fy = at.y - 1 -
	      (at.dir == SCH_D && wired_pin(rd, k, rd->pins[pid].pin));
}

// Whether the flag of pin i is a ground or a chassis that hangs under
// its pin.  One on a pin that points aside, with a pin in use of its
// part one unit under it that points the same way, does not: where it
// would hang is that pin's way out, so it stands at the end of its own
// line as a supply does, turned on its side to face the pin.
static int grounds(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	const struct sch_part *q = &rd->s->part[r->part];
	struct sch_at at = sch_pin_at(q, r->pin);

	if (r->flagpart < 0 || (strcmp(r->flag->flag, "ground") != 0 &&
				strcmp(r->flag->flag, "chassis") != 0)) {
		return 0;
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		if (at.dir != SCH_D && rd->pins[rd->base[r->part] + p].used &&
		    o.dir == at.dir && o.x == at.x && o.y == at.y - 1) {
			return 0;
		}
	}
	return 1;
}

// Whether a wire said joins pin p of part k, which stands at at, to a
// pin of another part that stands out past it, the way it points, or
// is not placed yet.
static int wired_beyond(struct reader *rd, size_t k, size_t p, struct sch_at at)
{
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];

		for (int e = 0; e < 2; e++) {
			size_t o = h->part[1 - e];
			struct sch_at b;

			if (h->part[e] != k || h->pin[e] != p || o == k) {
				continue;
			}
			if (!rd->placed[o]) {
				return 1; // It stands later, as likely out there.
			}
			b = sch_pin_at(&rd->s->part[o], h->pin[1 - e]);
			if (((b.x - at.x) * way_dx[at.dir]) +
				    ((b.y - at.y) * way_dy[at.dir]) >
			    0) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether a part is placed down from pin i, and none up.
static int hung_down(const struct reader *rd, size_t i)
{
	int down = 0;

	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];

		if (rd->dead[k] || pl->kind != FROM || pl->pid[0] != i) {
			continue;
		}
		if (pl->dir == SCH_U) {
			return 0;
		}
		down = down || pl->dir == SCH_D;
	}
	return down;
}

// The device of a supply that stands as a T (tee) drawing nothing, so
// that it stands as its name over its wire (under_supply): kept with
// the library's devices, made once.
static struct sch_device *bare_supply(struct reader *rd,
				      const struct sch_device *t)
{
	struct sch_shape *sh = NULL;
	struct sch_device *d = NULL;

	for (size_t i = 0; i < rd->lib->ndev; i++) {
		d = rd->lib->dev[i];
		if (d != t && d->shape->pin == t->shape->pin) {
			return d;
		}
	}
	sh = sch_alloc(sizeof *sh);
	*sh = *t->shape;
	sh->draw = NULL;
	sh->ndraw = 0;
	memset(sh->box, 0, sizeof sh->box);
	d = sch_alloc(sizeof *d);
	*d = *t;
	d->shape = sh;
	rd->lib->shape = (struct sch_shape **)grow((void *)rd->lib->shape,
						   rd->lib->nshape,
						   sizeof *rd->lib->shape);
	rd->lib->shape[rd->lib->nshape++] = sh;
	rd->lib->dev = (struct sch_device **)grow(
		(void *)rd->lib->dev, rd->lib->ndev, sizeof *rd->lib->dev);
	rd->lib->dev[rd->lib->ndev++] = d;
	return d;
}

// Marks each supply that stands as a T on a pin from which a wire is
// said to another part, where a pin of its part a unit to either side,
// pointing the same way, is in use: there it would stand in line
// (taken), across the wire's way.
static void name_tees(struct reader *rd)
{
	for (size_t i = 0; i < rd->npins; i++) {
		struct pinrec *r = &rd->pins[i];
		const struct sch_shape *sh = rd->s->part[r->part].dev->shape;
		const struct sch_pin *at = &sh->pin[r->pin];
		int wired = 0;
		int beside = 0;

		if (r->flagpart < 0 || !tee(r->flag) || sh->flag) {
			continue;
		}
		for (size_t h = 0; !wired && h < rd->s->nhint; h++) {
			const struct sch_hint *w = &rd->s->hint[h];

			for (int e = 0; e < 2; e++) {
				size_t o = w->part[1 - e];

				wired = wired ||
					(w->line > 0 && w->part[e] == r->part &&
					 w->pin[e] == r->pin && o != r->part &&
					 !rd->s->part[o].dev->shape->flag);
			}
		}
		for (size_t p = 0; wired && p < sh->npin; p++) {
			const struct sch_pin *o = &sh->pin[p];

			beside = beside ||
				 (rd->pins[rd->base[r->part] + p].used &&
				  o->dir == at->dir &&
				  abs(o->x - at->x) + abs(o->y - at->y) == 1);
		}
		if (beside) {
			r->tee_dev = rd->s->part[r->flagpart].dev;
		}
	}
}

// Of a supply name_tees marks, or said plain, on pin i: on a pin across, as it stands
// now, it stands as its name over the wire, as a supply that draws
// nothing does; else as the T it is.
static void settle_tee(struct reader *rd, size_t i)
{
	struct pinrec *r = &rd->pins[i];
	struct sch_part *f = NULL;
	int d = 0;

	if (!r->tee_dev) {
		return;
	}
	f = &rd->s->part[r->flagpart];
	d = sch_pin_at(&rd->s->part[r->part], r->pin).dir;
	f->dev = d == SCH_L || d == SCH_R ? bare_supply(rd, r->tee_dev) :
					    r->tee_dev;
	r->flag = f->dev->shape;
}

// Whether the way out of pin i is taken, so that its supply, global or
// port stands aside, on a stub off its wire: a part placed from it goes
// on in line, or its own part was placed by it, and a wire leaves it
// for another pin; or it has a supply that stands as a T and a wire
// said to a part out past it (wired_beyond), or, pointing across,
// parts hung down from it and none up (so the T stands up off its lead,
// as supplies do), and no pin of its part a
// unit to either side, pointing the same way, is in use (where one is,
// a stub would run into its wire: the T stands in line, in the column,
// its wire leaving between pin and T).
static int taken(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	const struct sch_part *q = &rd->s->part[r->part];
	struct sch_at at;

	settle_tee(rd, i);
	if ((r->series || r->led) && leads(rd, i)) {
		return 1;
	}
	if (r->flagpart < 0 || !tee(r->flag)) {
		return 0;
	}
	at = sch_pin_at(q, r->pin);
	if (!wired_beyond(rd, r->part, r->pin, at) &&
	    (at.dir % 2 || !hung_down(rd, i))) {
		return 0;
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		if (rd->pins[rd->base[r->part] + p].used && o.dir == at.dir &&
		    abs(o.x - at.x) + abs(o.y - at.y) == 1) {
			return 0;
		}
	}
	return 1;
}

// The pin of part k dx units along the edge from its pin at, pointing
// the same way, if it has a label of its own whose way out is free; else
// -1.
static long label_beside(struct reader *rd, size_t k, struct sch_at at, int dx)
{
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);
		size_t i = rd->base[k] + p;
		const struct pinrec *r = &rd->pins[i];

		if (o.dir != at.dir || o.x != at.x + dx || o.y != at.y) {
			continue;
		}
		if (r->flagpart < 0 || strcmp(r->flag->flag, "label") != 0 ||
		    !rd->s->part[r->flagpart].text || taken(rd, i)) {
			return -1;
		}
		return (long)i;
	}
	return -1;
}

// How much further out than its column the label of pin i stands, and
// whether its text reads upward (*turn).  The labels on a row of pins
// side by side, each a unit from the next, that point up or down, whose
// texts centred over their leads would stand nearer each other than
// SCH_LEVEL_GAP spaces (of their text) end to end, turn their texts to
// read upward along their leads, and every second lead, from the left,
// is longer by the longest of the texts and a space, so no two texts
// stand side by side.
static int label_lift(struct reader *rd, size_t i, int *turn)
{
	const struct pinrec *r = &rd->pins[i];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);
	double wmax = 0;
	double wl = -1;
	int left = 0;
	int crowd = 0;

	*turn = 0;
	if (at.dir % 2 == 0 || label_beside(rd, r->part, at, 0) != (long)i) {
		return 0;
	}
	while (label_beside(rd, r->part, at, -(left + 1)) >= 0) {
		left++;
	}
	for (int dx = -left;; dx++) {
		long p = label_beside(rd, r->part, at, dx);
		double w = 0;

		if (p < 0) {
			break;
		}
		w = sch_text_width(rd->s->part[rd->pins[p].flagpart].text,
				   SCH_FLAG_TEXT);
		crowd = crowd ||
			(wl >= 0 && SCH_GRID - ((w + wl) / 2) <
					    SCH_LEVEL_GAP * SCH_FLAG_TEXT);
		wmax = fmax(wmax, w);
		wl = w;
	}
	if (!crowd) {
		return 0;
	}
	*turn = 1;
	return left % 2 ? (int)ceil((wmax + SCH_FLAG_TEXT) / SCH_GRID) : 0;
}

// Stands the flag of pin i off units out from the pin, facing it, or
// further in a row of labels (label_lift); a supply name_tees made a
// name over its wire stands a unit out, short of the column.
static void put_flag(struct reader *rd, size_t i, int off)
{
	const struct pinrec *r = &rd->pins[i];
	struct sch_part *f = &rd->s->part[r->flagpart];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);

	if (r->tee_dev && !tee(r->flag)) {
		off = 1;
	}
	off += label_lift(rd, i, &f->turn);
	f->rot = ((at.dir + 2) % 4 - f->dev->shape->pin[0].dir + 4) % 4;
	f->x = at.x + (way_dx[at.dir] * off);
	f->y = at.y + (way_dy[at.dir] * off);
}

// How far out from their pins the flags of part k that point the way d
// stand, grounds aside: as far as the farthest needs, past the branches
// of its pin, and past the junction of a wire said to the pin, so they
// stand in one column.  Past the junctions of all the pins of the
// column with a supply that stands as a T and a wire said, a unit
// apart, so each wire has a way out between the pins and the T's.
// Two units past the names that name_tees made of supplies of the
// column, so the names stand by their pins, the wire said to such a
// pin leaves the name's end, and the other flags stand past it.
static int column(struct reader *rd, size_t k, int d)
{
	const struct sch_part *q = &rd->s->part[k];
	int col = 1;
	int tees = 0;

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		const struct pinrec *r = &rd->pins[rd->base[k] + p];
		int need = 1;

		if (r->flagpart < 0 || grounds(rd, rd->base[k] + p) ||
		    sch_pin_at(q, r->pin).dir != d ||
		    taken(rd, rd->base[k] + p)) {
			continue;
		}
		if (r->tee_dev && !tee(r->flag)) {
			// A unit past the first unit past its name.
			need = 3 +
			       (int)floor(
				       ((2 * SCH_NAME_PAD) +
					sch_text_width(
						rd->s->part[r->flagpart].text,
						SCH_FLAG_TEXT)) /
				       SCH_GRID);
		} else if (r->reach) {
			need = r->reach + STEP;
		} else if (strcmp(r->flag->flag, "port") == 0) {
			need = PORT_OFF;
		} else if (wired_pin(rd, k, p)) {
			need = FIRST;
			tees += tee(r->flag);
		}
		col = need > col ? need : col;
	}
	return tees > 1 && FIRST + tees - 1 > col ? FIRST + tees - 1 : col;
}

// Whether part k stands clear where it is, with the flags of its pins
// where they would go, their text too.
static int clear_unit(struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];

	if (!clear(rd, q, -1)) {
		return 0;
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		size_t i = rd->base[k] + p;
		const struct pinrec *r = &rd->pins[i];
		struct label_try lt = { -1, (long)k };
		struct sch_part *f = NULL;

		if (r->flagpart < 0) {
			continue;
		}
		f = &rd->s->part[r->flagpart];
		if (grounds(rd, i)) {
			rd->pins[i].tie_short = 0;
			ground_spot(rd, i, &f->x, &f->y);
			if (tie_of(rd, i) >= 0 && (!clear(rd, f, (long)k) ||
						   !label_clear(rd, f, &lt))) {
				rd->pins[i].tie_short = 1;
				ground_spot(rd, i, &f->x, &f->y);
				lt.side = -1;
			}
		} else if (taken(rd, i)) {
			continue; // It finds its place aside, once all stand.
		} else if (!f->placed) {
			put_flag(rd, i, column(rd, k, sch_pin_at(q, p).dir));
		}
		if (!clear(rd, f, (long)k) || !label_clear(rd, f, &lt)) {
			return 0;
		}
	}
	return 1;
}

// The lines of the label of part q, centred on side, or on its own
// side if side is -1, in points, into t; returns their number, 0 for a
// part without a label.
static int label_lines(const struct sch *s, const struct sch_part *q, int side,
		       double t[SCH_LINES][4])
{
	char *line[SCH_LINES];
	int n = 1;
	double wl[SCH_LINES];
	double w = 0;
	double h = 0;
	double xy[2];

	if (q->dev->shape->flag || q->dev->shape->drawing || !q->ref) {
		return 0;
	}
	if (side < 0) {
		side = q->side >= 0 ? q->side : sch_own_side(q);
	}
	line[0] = sch_designator(q);
	n += (int)sch_value_lines(q, line + 1);
	for (int l = 0; l < n; l++) {
		wl[l] = sch_text_width(line[l], SCH_TEXT);
		w = fmax(w, wl[l]);
	}
	h = SCH_DESCENT + SCH_TEXT + ((n - 1) * SCH_LEAD);
	sch_label_spot(s, q, side, w, h, 0, 0, xy);
	for (int l = 0; l < n; l++) {
		double y = xy[1] + h - SCH_TEXT - (l * SCH_LEAD);
		double x = xy[0];

		if (side == SCH_U || side == SCH_D) {
			x += (w - wl[l]) / 2;
		} else if (side == SCH_L) {
			x += w - wl[l];
		}
		t[l][0] = x;
		t[l][1] = y - SCH_DESCENT;
		t[l][2] = x + wl[l];
		t[l][3] = y + SCH_TEXT;
		free(line[l]);
	}
	return n;
}

// Whether a line of the label of part k, centred on side, stands too
// near (sch_too_near) the text of a flag or a line of the label of
// another part placed, but its own flags: a flag of a pin of a part
// placed that is not placed yet where it would stand at its pin.
static int crowds_on(struct reader *rd, size_t k, int side)
{
	double t[SCH_LINES][4];
	int n = label_lines(rd->s, &rd->s->part[k], side, t);

	for (size_t i = 0; n && i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];

		if (!rd->placed[i] || i == k || o->dev->shape->flag ||
		    same_row(rd, k, i)) {
			continue;
		}
		for (size_t p = 0; p < o->dev->shape->npin; p++) {
			size_t pi = rd->base[i] + p;
			long f = rd->pins[pi].flagpart;
			double c[4];
			double at[2];
			int align = 0;

			if (f < 0 || grounds(rd, pi)) {
				continue;
			}
			if (!rd->placed[f]) {
				if (taken(rd, pi)) {
					continue;
				}
				put_flag(rd, pi,
					 column(rd, i, sch_pin_at(o, p).dir));
			}
			if (!sch_flag_text(&rd->s->part[f], 0,
					   sch_name_descent(rd->s->part[f].text),
					   c, at, &align)) {
				continue;
			}
			for (int l = 0; l < n; l++) {
				if (sch_too_near(t[l], c)) {
					return 1;
				}
			}
		}
		{
			double c[SCH_LINES][4];
			int m = label_lines(rd->s, o, -1, c);

			for (int l = 0; l < n; l++) {
				for (int j = 0; j < m; j++) {
					if (sch_too_near(t[l], c[j])) {
						return 1;
					}
				}
			}
		}
	}
	return 0;
}

// The side the label of part k takes so it stands clear and keeps off
// other text (crowds_on): the side said or taken, else the first such
// in the order label_side tries them; -1 if there is none.
static int text_side(struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];
	int own = 0;

	if (q->dev->shape->flag || q->dev->shape->drawing) {
		return -1;
	}
	if (q->side >= 0) {
		return crowds_on(rd, k, q->side) ? -1 : q->side;
	}
	own = sch_own_side(q);
	for (int i = 0; i < 4; i++) {
		struct label_try lt = { i == 0 ? own :
					i == 1 ? (own + 2) % 4 :
						 (own + i - 1) % 4,
					-1 };

		if (label_clear(rd, q, &lt) && !crowds_on(rd, k, lt.side)) {
			return lt.side;
		}
	}
	return -1;
}

// Whether the label of part k finds no side where it keeps off other
// text (text_side).
static int text_crowds(struct reader *rd, size_t k)
{
	return text_side(rd, k) < 0;
}

// Marks part k placed, or not (on), and its ground flags with it.
static void mark(struct reader *rd, size_t k, int on)
{
	const struct sch_part *q = &rd->s->part[k];

	rd->placed[k] = on;
	rd->s->part[k].placed = on;
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		const struct pinrec *r = &rd->pins[rd->base[k] + p];
		struct sch_part *f = NULL;

		if (!grounds(rd, rd->base[k] + p)) {
			continue;
		}
		f = &rd->s->part[r->flagpart];
		ground_spot(rd, rd->base[k] + p, &f->x, &f->y);
		rd->placed[r->flagpart] = on;
		f->placed = on;
	}
}

// Keeps a trace of part k for -v: the text, after where the part
// stands in the end if at is set.
static void trace(struct reader *rd, size_t k, const char *text, int at)
{
	rd->trace_part =
		grow(rd->trace_part, rd->ntraces, sizeof *rd->trace_part);
	rd->trace_text = (char **)grow((void *)rd->trace_text, rd->ntraces,
				       sizeof *rd->trace_text);
	rd->trace_at = grow(rd->trace_at, rd->ntraces, sizeof *rd->trace_at);
	rd->trace_part[rd->ntraces] = k;
	rd->trace_at[rd->ntraces] = at;
	rd->trace_text[rd->ntraces++] = sch_strdup(text);
}

// Tells each placement, by the part's name and designator, and where
// the part stands now that its block has its place.
static void tell_traces(struct reader *rd)
{
	for (size_t i = 0; i < rd->ntraces; i++) {
		const struct sch_part *q = &rd->s->part[rd->trace_part[i]];

		(void)fprintf(stderr, "%s:%d: %s (%s) ", rd->s->file, q->line,
			      q->name, q->ref ? q->ref : "-");
		if (rd->trace_at[i]) {
			(void)fprintf(stderr, "at %d %d, turned %d: ", q->x,
				      q->y, q->rot * RIGHT_ANGLE);
		}
		(void)fprintf(stderr, "%s\n", rd->trace_text[i]);
		free(rd->trace_text[i]);
	}
	free((void *)rd->trace_text);
	free(rd->trace_part);
	free(rd->trace_at);
	rd->ntraces = 0;
}

static void commit(struct reader *rd, size_t k)
{
	int side = text_side(rd, k);
	static const char *const how[] = { "first clear place to the right",
					   "first clear place along the pin",
					   "beside its twin",
					   "next to its anchor",
					   "past what stands between the pins",
					   "in the row at the bottom",
					   "in a corner at the top" };

	if (side < 0) {
		side = label_side(rd, &rd->s->part[k], -1);
	}
	if (rd->lib->verbose) {
		trace(rd, k, how[rd->places[k].kind], 1);
	}
	rd->s->part[k].side = side >= 0 ? side : rd->s->part[k].side;
	mark(rd, k, 1);
}

// The way a pin faces to take a lead going dir.
static const char *facing_name(int dir)
{
	switch (dir) {
	case SCH_R:
		return "left";
	case SCH_L:
		return "right";
	case SCH_U:
		return "down";
	default:
		return "up";
	}
}

// The pin of part q that joins the pin its placement pl places it
// against, for the nets and for the drawing alike: the pin said with by
// PIN; else of a part of two pins its first, and of one of one pin
// that pin, but of a drawing; else the pin that faces the way back as
// the part stands, or -1 for none.
static size_t joining_pin(const struct sch_part *q, const struct place *pl,
			  int back)
{
	const struct sch_shape *sh = q->dev->shape;

	if (pl->by) {
		return pl->bypin;
	}
	if (sh->npin == 2 || (sh->npin == 1 && !sh->drawing && !sh->flag)) {
		return 0;
	}
	for (size_t p = 0; p < sh->npin; p++) {
		if (sch_pin_at(q, p).dir == back) {
			return p;
		}
	}
	return (size_t)-1;
}

// Turns part q so that its pin e points the way said.
static void turn_pin(struct sch_part *q, size_t e, int way)
{
	for (q->rot = 0; sch_pin_at(q, e).dir != way; q->rot++) {
	}
}

// Makes the one pin of part q point the way said: as the part stands if
// it does so, else mirrored if that does it, which keeps the side of
// its text, else turned.
static void face_pin(struct sch_part *q, int way)
{
	q->rot = 0;
	if (sch_pin_at(q, 0).dir == way) {
		return;
	}
	q->mirror = !q->mirror;
	if (sch_pin_at(q, 0).dir != way) {
		q->mirror = !q->mirror;
		turn_pin(q, 0, way);
	}
}

// How part q of two pins lies as it stands: FLAT with its pins in a
// row, UPRIGHT with one over the other.
static int lies(const struct sch_part *q)
{
	struct sch_at a = sch_pin_at(q, 0);
	struct sch_at b = sch_pin_at(q, 1);

	return abs(a.x - b.x) >= abs(a.y - b.y) ? FLAT : UPRIGHT;
}

// Whether part k lies as its statement says, flat or upright, if it
// says either; if not, a fault that says how it lies.
static int lie_ok(struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];
	int lie = rd->places[k].lie;

	if (!lie || lies(q) == lie) {
		return 1;
	}
	fault(rd->faults, "%s: %s placed so %s, not %s", rd->where, q->name,
	      lie == FLAT ? "stands upright" : "lies flat",
	      lie == FLAT ? "flat" : "upright");
	return 0;
}

// Whether pin i has a ground or a chassis flag, which hangs down.
static int grounded(const struct reader *rd, size_t i)
{
	const struct sch_shape *f = rd->pins[i].flag;

	return f && f->flag &&
	       (!strcmp(f->flag, "ground") || !strcmp(f->flag, "chassis"));
}

// Lays part k as its statement says, if it says flat or upright: as
// its shape stands if that is so, else turned with its first pin to
// the left, flat, or on top, upright.  A part of two pins standing
// with a ground on its upper pin, and none on its lower, is turned
// half round, so the ground hangs down.
static void lay(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	int lie = rd->places[k].lie;

	if (lie && lies(q) != lie) {
		turn_pin(q, 0, lie == FLAT ? SCH_L : SCH_U);
	}
	if (q->dev->shape->npin == 2) {
		size_t up = sch_pin_at(q, 0).dir == SCH_U ? 0 : 1;

		if (sch_pin_at(q, up).dir == SCH_U &&
		    sch_pin_at(q, 1 - up).dir == SCH_D &&
		    grounded(rd, rd->base[k] + up) &&
		    !grounded(rd, rd->base[k] + 1 - up)) {
			q->rot = (q->rot + 2) % 4;
		}
	}
}

// Mirrors part q top to bottom: mirrored left to right and given a half
// turn, so that it still reads across.
static void mirror_down(struct sch_part *q)
{
	q->mirror = !q->mirror;
	q->rot = (q->rot + 2) % 4;
}

// The pin of part q that faces back along dir, its joining pin: one
// said with by PIN, or the first of two, has the part turned to suit,
// the one pin of a part has it mirrored or turned, and a part of more
// pins none of which faces back is mirrored top to bottom if one then
// does.
static size_t entry_pin(struct reader *rd, struct sch_part *q, int dir,
			const struct place *pl)
{
	int back = (dir + 2) % 4;
	size_t e = joining_pin(q, pl, back);

	if (e == (size_t)-1 && q->dev->shape->npin > 2) {
		mirror_down(q);
		e = joining_pin(q, pl, back);
		if (e == (size_t)-1) {
			mirror_down(q);
		}
	}
	if (e == (size_t)-1) {
		fault(rd->faults, "%s: %s%s has no pin facing %s", rd->where,
		      q->name,
		      q->dev->shape->drawing ? ", a drawing and not turned," :
					       "",
		      facing_name(dir));
		return e;
	}
	if (q->dev->shape->npin == 1) {
		face_pin(q, back);
	} else if (sch_pin_at(q, e).dir != back) {
		turn_pin(q, e, back);
	}
	return e;
}

// The pins on the net of pin pid past the two a line joins, up to 3:
// room for their junctions.
static int extra_pins(struct reader *rd, size_t pid)
{
	int n = 0;

	for (size_t i = 0; i < rd->npins; i++) {
		n += rd->pins[i].used && !rd->pins[i].flag &&
		     !rd->s->part[rd->pins[i].part].dev->shape->flag &&
		     root(rd, i) == root(rd, pid);
	}
	if (n - 2 < 0) {
		return 0;
	}
	return n - 2 > 3 ? 3 : n - 2;
}

// Places part k, dir from pin pid: past the branches of the pin if dir
// is the pin's own way, else as the next branch on its lead.
static void grow_box(double b[4], const double c[4])
{
	b[0] = fmin(b[0], c[0]);
	b[1] = fmin(b[1], c[1]);
	b[2] = fmax(b[2], c[2]);
	b[3] = fmax(b[3], c[3]);
}

// The lead of a part placed: the point it comes from, whether the part
// hangs as a branch from it, and the way the lead runs out to the point.
struct lead {
	int x, y;
	int branch;
	int way;
};

// The room a part keeps from the loops: that of a body, and for a
// branch, as thick as the thickest of two pins too.
static double loop_margin(const struct reader *rd, int branch)
{
	double m = rd->s->clear_body / SCH_GRID;

	for (size_t i = 0; branch && i < rd->s->npart; i++) {
		const struct sch_shape *s = rd->s->part[i].dev->shape;

		if (s->npin == 2 && !s->flag) {
			m = fmax(m, (rd->s->clear_body / SCH_GRID) +
					    (fmin(s->box[2] - s->box[0],
						  s->box[3] - s->box[1]) /
					     2));
		}
	}
	return m;
}

// Whether a pin of part k is in the set st: joined to it by statements.
static int part_in_set(struct reader *rd, size_t k, size_t st)
{
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		if (set_of(rd, rd->base[k] + p) == st) {
			return 1;
		}
	}
	return 0;
}

// Whether a pin of part k is on net.
static int part_on_net(struct reader *rd, size_t k, size_t net)
{
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		if (root(rd, rd->base[k] + p) == net) {
			return 1;
		}
	}
	return 0;
}

// The box of the loop of hint h into b: round its two pins, one unit out
// from each, and round the parts placed that statements join to them,
// not flags alone, and their labels.
static void loop_box(struct reader *rd, const struct sch_hint *h, double b[4])
{
	size_t hs = set_of(rd, rd->base[h->part[0]] + h->pin[0]);

	b[0] = b[1] = EMPTY_BOX;
	b[2] = b[3] = -EMPTY_BOX;
	for (int e = 0; e < 2; e++) {
		struct sch_at pin_pos =
			sch_pin_at(&rd->s->part[h->part[e]], h->pin[e]);
		int x = pin_pos.x;
		int y = pin_pos.y;
		int d = pin_pos.dir;

		b[0] = fmin(b[0], fmin(x, x + way_dx[d]));
		b[1] = fmin(b[1], fmin(y, y + way_dy[d]));
		b[2] = fmax(b[2], fmax(x, x + way_dx[d]));
		b[3] = fmax(b[3], fmax(y, y + way_dy[d]));
	}
	// The loop takes in the parts joined to it, and their labels.
	for (size_t j = 0; j < rd->s->npart; j++) {
		const struct sch_part *o = &rd->s->part[j];
		double c[4];

		if (!rd->placed[j] || !part_in_set(rd, j, hs) ||
		    o->dev->shape->flag) {
			continue;
		}
		sch_box(o, c);
		grow_box(b, c);
		if (label_box(rd->s, o, c)) {
			grow_box(b, c);
		}
	}
}

static size_t group_len(const char *name);

// Whether hint h closes a loop: it joins two pins of parts of one group,
// a feedback wire; a wire from group to group closes none.
static int closes_loop(const struct reader *rd, const struct sch_hint *h)
{
	const char *a = rd->s->part[h->part[0]].name;
	const char *b = rd->s->part[h->part[1]].name;
	size_t n = group_len(a);

	return n == group_len(b) && !strncmp(a, b, n);
}

// Whether the lead ld, run on its way, meets the body of part o: then no
// longer lead takes what hangs from it past o.
static int faces_part(const struct sch_part *o, struct lead ld)
{
	double b[4];

	sch_box(o, b);
	if (ld.way % 2) {
		return ld.x >= b[0] && ld.x <= b[2] &&
		       (ld.way == SCH_U ? b[3] >= ld.y : b[1] <= ld.y);
	}
	return ld.y >= b[1] && ld.y <= b[3] &&
	       (ld.way == SCH_R ? b[2] >= ld.x : b[0] <= ld.x);
}

// Whether part k, standing with its lead ld, keeps out of the loops by
// the room of a body (a branch, by more): each wire said in the source
// between two parts of one group closes a loop through the parts it
// joins, and the box round its two pins, one unit out from each, and
// round the parts joined to its pins, not by flags alone, and their
// labels, is kept for that net.  A
// part joined to the net of the wire may stand in it; a wire of another
// net may cross it.  So may a part whose lead points at one of the two
// parts the wire joins: it stands between the two, where a longer lead
// would only run into that part, never out of the loop.
static int out_of_loops(struct reader *rd, size_t k, struct lead ld)
{
	const struct sch_part *q = &rd->s->part[k];
	double a[4];
	double m = loop_margin(rd, ld.branch);

	sch_box(q, a);
	a[0] = fmin(a[0], ld.x) - m;
	a[1] = fmin(a[1], ld.y) - m;
	a[2] = fmax(a[2], ld.x) + m;
	a[3] = fmax(a[3], ld.y) + m;
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];
		size_t net = root(rd, rd->base[h->part[0]] + h->pin[0]);
		double b[4];

		if (!rd->placed[h->part[0]] || !rd->placed[h->part[1]] ||
		    !closes_loop(rd, h) || part_on_net(rd, k, net) ||
		    faces_part(&rd->s->part[h->part[0]], ld) ||
		    faces_part(&rd->s->part[h->part[1]], ld)) {
			continue;
		}
		loop_box(rd, h, b);
		if (overlap(a, b)) {
			return 0;
		}
	}
	return 1;
}

static int up_int(double v);
static int down_int(double v);

// Whether pin q of the part of pin p points the way p does and stands
// past it the way dir.
static int ahead(const struct reader *rd, size_t p, size_t q, int dir)
{
	const struct sch_part *o = &rd->s->part[rd->pins[p].part];

	if (rd->pins[q].part != rd->pins[p].part) {
		return 0;
	}
	struct sch_at a = sch_pin_at(o, rd->pins[p].pin);
	struct sch_at b = sch_pin_at(o, rd->pins[q].pin);

	return b.dir == a.dir &&
	       (way_dx[dir] * (b.x - a.x)) + (way_dy[dir] * (b.y - a.y)) > 0;
}

// Whether some pin of the part of pin pid stands past it the way dir,
// pointing its way.
static int any_ahead(const struct reader *rd, size_t pid, int dir)
{
	for (size_t i = 0; i < rd->npins; i++) {
		if (ahead(rd, pid, i, dir)) {
			return 1;
		}
	}
	return 0;
}

// How far the box b reaches out past the point at, the way it points.
static double out_past(struct sch_at at, const double b[4])
{
	switch (at.dir) {
	case SCH_R:
		return b[2] - at.x;
	case SCH_U:
		return b[3] - at.y;
	case SCH_L:
		return at.x - b[0];
	default:
		return at.y - b[1];
	}
}

// Whether pin i goes on to another part's pin by a wire or a port, not
// by a flag alone.
static int goes_on(struct reader *rd, size_t i)
{
	if (rd->pins[i].flagpart >= 0) {
		return 0;
	}
	for (size_t j = 0; j < rd->npins; j++) {
		if (j != i && rd->pins[j].part != rd->pins[i].part &&
		    rd->pins[j].used && !rd->pins[j].flag &&
		    !rd->s->part[rd->pins[j].part].dev->shape->flag &&
		    root(rd, j) == root(rd, i)) {
			return 1;
		}
	}
	return 0;
}

// How far out along the lead of pin pid a part hung across it the way
// dir stands: past the branches of the pin, and past the branches and
// the text of the flags of the pins of its part that point its way and
// stand on that side, so the part's lead crosses none of theirs; and a
// free column nearer the part for each such pin that goes on, so their
// wires turn before it, nested in the pins' order.
static int beyond(struct reader *rd, size_t pid, int dir)
{
	size_t k = rd->pins[pid].part;
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(q, rd->pins[pid].pin);
	int col = column(rd, k, at.dir);
	int off = rd->pins[pid].reach ? rd->pins[pid].reach + STEP : HANG;
	int on = 0;
	struct sch_part *f = NULL;
	struct sch_part was;

	for (size_t i = rd->base[k]; i < rd->base[k] + q->dev->shape->npin;
	     i++) {
		double b[4];

		if (!ahead(rd, pid, i, dir)) {
			continue;
		}
		on += goes_on(rd, i);
		off = rd->pins[i].reach + STEP > off ?
			      rd->pins[i].reach + STEP :
			      off;
		if (rd->pins[i].flagpart < 0 || taken(rd, i)) {
			continue;
		}
		// Where the flag would stand, which it is put back from.
		f = &rd->s->part[rd->pins[i].flagpart];
		was = *f;
		if (grounds(rd, i) &&
		    sch_pin_at(q, rd->pins[i].pin).dir == SCH_U) {
			continue; // It is a fault of its own.
		}
		if (grounds(rd, i)) {
			ground_spot(rd, i, &f->x, &f->y);
		} else {
			put_flag(rd, i, col);
		}
		if (label_box(rd->s, f, b)) {
			double far = out_past(at, b) + 1;

			off = far > off ? up_int(far) : off;
		}
		*f = was;
	}
	return off + on;
}

// How far out the way dir from the lead of pin pid a part hung near the
// pin stands, its lead across the wires of the other pins: the least
// from FIRST on that leaves the rows of the pins in use of the pin's
// part that point its way free, from the part's own pin on through its
// length len and FLAG_ROWS more, for a flag at its far end.  Past the
// last such pin every row is free.
static int near_out(const struct reader *rd, size_t pid, int dir, int len)
{
	size_t k = rd->pins[pid].part;
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(q, rd->pins[pid].pin);
	int out = FIRST;

	for (int more = 1; more;) {
		more = 0;
		for (size_t i = rd->base[k];
		     i < rd->base[k] + q->dev->shape->npin; i++) {
			struct sch_at b = sch_pin_at(q, rd->pins[i].pin);
			int d = (way_dx[dir] * (b.x - at.x)) +
				(way_dy[dir] * (b.y - at.y));

			if (rd->pins[i].used && ahead(rd, pid, i, dir) &&
			    d >= out && d <= out + len + FLAG_ROWS) {
				out = d + 1;
				more = 1;
			}
		}
	}
	return out;
}

// How far part q, at the origin, reaches the way dir past its pin e.
static int reach_past(const struct sch_part *q, size_t e, int dir)
{
	struct sch_at at = sch_pin_at(q, e);
	double b[4];
	double far = 0;

	sch_box(q, b);
	far = dir == SCH_R ? b[2] - at.x :
	      dir == SCH_U ? b[3] - at.y :
	      dir == SCH_L ? at.x - b[0] :
			     at.y - b[1];
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		far = fmax(far, (way_dx[dir] * (o.x - at.x)) +
					(way_dy[dir] * (o.y - at.y)));
	}
	return up_int(far);
}

// The first place along the lead of pin pid, pointing pd, that a part
// placed from it the way dir tries; a part hung near its pin takes no
// room for the other pins of the pin's part.
static int from_start(struct reader *rd, size_t pid, int dir, int pd, int near)
{
	if (dir != pd && !near) {
		return beyond(rd, pid, dir);
	}
	if (dir != pd) {
		return rd->pins[pid].reach ? rd->pins[pid].reach + STEP : HANG;
	}
	if (rd->pins[pid].reach) {
		return rd->pins[pid].reach + STEP;
	}
	return FIRST + extra_pins(rd, pid);
}

static size_t unit_of(const struct reader *rd, size_t i);
static long part_in_scope(struct reader *rd, struct scoped sn);

// Where the line how of part q's body lies: its middle across, or an
// edge, in grid units.
static double align_at(const struct sch_part *q, int how)
{
	double b[4];

	sch_box(q, b);
	switch (how) {
	case ALIGN_H:
		return (b[1] + b[3]) / 2;
	case ALIGN_V:
		return (b[0] + b[2]) / 2;
	case ALIGN_TOP:
		return b[3];
	case ALIGN_BOTTOM:
		return b[1];
	case ALIGN_LEFT:
		return b[0];
	default:
		return b[2];
	}
}

// The axis a line how runs across: 1 for a level line (y), 0 for an
// upright one (x).
static int align_axis(int how)
{
	return how == ALIGN_H || how == ALIGN_TOP || how == ALIGN_BOTTOM;
}

// Looks up the parts each align statement names, once all are read.
static void resolve_aligns(struct reader *rd)
{
	rd->in_align = sch_alloc(rd->s->npart + 1);
	for (size_t i = 0; i < rd->naligns; i++) {
		struct align_st *a = &rd->aligns[i];

		at_line(rd, a->line);
		a->part = sch_alloc(((size_t)a->n + 1) * sizeof *a->part);
		a->pin = sch_alloc(((size_t)a->n + 1) * sizeof *a->pin);
		for (int j = 0; j < a->n; j++) {
			struct scoped sn = { a->name[j], a->scope };

			a->part[j] = part_in_scope(rd, sn);
			a->pin[j] = a->part[j] < 0 ? pin_of(rd, sn) : -1;
			if (a->part[j] >= 0) {
				rd->in_align[a->part[j]] = 1;
			}
		}
		for (int j = 0; a->way < 0 && j < a->n; j++) {
			if (a->part[j] >= 0) {
				break;
			}
			if (j == a->n - 1 && a->n > 1 && a->pin[0] >= 0) {
				fault(rd->faults,
				      "%s: align names pins alone, and a pin's "
				      "line puts only the parts named on it; "
				      "name the parts to stand on the line of "
				      "%s, or wire the net with a bus statement",
				      rd->where, a->name[0]);
			}
		}
	}
}

// Whether part k of the block being laid is named in align statement a
// with a part r of a block laid before, and the block holds another
// part k0 that stands already and another statement lines up on the
// same axis with a part r0 of r's block: if so, where k's line lies,
// r's as far from k0's as r0's is, into *t.
static int rel_line(const struct reader *rd, size_t k, const struct align_st *a,
		    size_t r, double *t)
{
	for (size_t m = 0; rd->laid[r] && m < rd->naligns; m++) {
		const struct align_st *b = &rd->aligns[m];

		for (int x = 0; x < b->n * b->n; x++) {
			long k0 = b->part[x / b->n];
			long r0 = b->part[x % b->n];

			if (b->way >= 0 || k0 < 0 || r0 < 0 || k0 == (long)k ||
			    !rd->placed[k0] ||
			    unit_of(rd, (size_t)k0) != unit_of(rd, k) ||
			    unit_of(rd, (size_t)r0) != unit_of(rd, r) ||
			    align_axis(b->how) != align_axis(a->how)) {
				continue;
			}
			*t = align_at(&rd->s->part[r], a->how) +
			     align_at(&rd->s->part[k0], b->how) -
			     align_at(&rd->s->part[r0], b->how);
			return 1;
		}
	}
	return 0;
}

// Whether align statement a names part k.
static int names(const struct align_st *a, size_t k)
{
	for (int j = 0; j < a->n; j++) {
		if (a->part[j] == (long)k) {
			return 1;
		}
	}
	return 0;
}

// The line part k must keep to as it is placed in the block being laid,
// if any: how, and where (*t), in the block's own units.  It is the
// line of a part an align statement names with it that stands in the
// block already; or, of one of a block laid before, as far from it as a
// part of this block that stands already is from the part of that block
// another align statement lines it up with, so both lines hold once the
// block is placed whole (rel_line).  The line's statement into *st.
static int lay_line(const struct reader *rd, size_t k, int *how, double *t,
		    size_t *st)
{
	for (size_t i = 0; rd->in_align[k] && i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int j = 0; a->way < 0 && names(a, k) && j < a->n; j++) {
			long r = a->part[j];
			int same = r >= 0 && rd->placed[r] &&
				   unit_of(rd, (size_t)r) == unit_of(rd, k);

			if (r < 0 || r == (long)k ||
			    (!same && !rel_line(rd, k, a, (size_t)r, t))) {
				continue;
			}
			if (same) {
				*t = align_at(&rd->s->part[r], a->how);
			}
			*how = a->how;
			*st = i;
			return 1;
		}
	}
	return 0;
}

// Whether part k stands clear, as clear_unit has it, or, if not, with
// no room of its own round its body: the room of the parts placed
// round theirs keeps them apart.
static int clear_tight(struct reader *rd, size_t k)
{
	int ok = clear_unit(rd, k);

	if (!ok) {
		rd->tight = 1;
		ok = clear_unit(rd, k);
		rd->tight = 0;
	}
	return ok;
}

// Whether part k, placed where an align statement puts it, stands clear,
// as clear_tight has it, so parts on one line may stand as near as the
// room of one body; if the text of a part placed is in its way, that
// part's text tries its other sides (one its source gives a side keeps
// it), and takes the first that leaves both clear.
static int clear_aligned(struct reader *rd, size_t k)
{
	for (int tries = 0; tries < 4; tries++) {
		long o = -1;
		struct sch_part *p = NULL;
		int was = 0;

		if (clear_tight(rd, k)) {
			return 1;
		}
		o = in_way(rd, &rd->s->part[k], -1);
		if (o < 0 || rd->s->part[o].said_side ||
		    rd->s->part[o].dev->shape->flag) {
			return 0;
		}
		p = &rd->s->part[o];
		was = p->side;
		rd->placed[k] = 1;
		// The other sides in the order label_side tries them.
		for (int i = 1; i < 4 && p->side == was; i++) {
			struct label_try lt = {
				(was + (i == 1 ? 2 : i - 1)) % 4, -1
			};

			if (label_clear(rd, p, &lt)) {
				p->side = lt.side;
			}
		}
		rd->placed[k] = 0;
		if (p->side == was) {
			return 0;
		}
	}
	return clear_tight(rd, k);
}

// Tells that part k cannot stand on the line the align statement a
// gives it: what is in its way there, or that its pin cannot lead to it
// there (lead).
static void tell_unaligned(struct reader *rd, size_t k,
			   const struct align_st *a, int lead)
{
	long o = lead ? -1 : in_way(rd, &rd->s->part[k], -1);

	at_line(rd, a->line);
	if (lead) {
		fault(rd->faults,
		      "%s: %s cannot stand on its line: the pin it is placed "
		      "from cannot lead to it there",
		      rd->where, rd->s->part[k].name);
	} else if (o >= 0) {
		fault(rd->faults,
		      "%s: %s cannot stand on its line: %s (line %d) is in "
		      "its way there",
		      rd->where, rd->s->part[k].name, rd->s->part[o].name,
		      rd->s->part[o].line);
	} else {
		fault(rd->faults,
		      "%s: %s cannot stand on its line: its text finds no "
		      "clear side there",
		      rd->where, rd->s->part[k].name);
	}
	at_line(rd, rd->places[k].line);
}

// Where a part placed from a pin is tried: the pin (x, y) and the way
// it points (pd), the way the part is placed (dir), its own joining pin
// at (ex, ey) as it stands at the origin, how far out from the lead a
// part hung across it stands (out), and the first place along the lead
// tried (start).
struct from_try {
	int x, y, pd, dir, ex, ey, out, start;
};

// Stands part q off units along the lead of ft.
static void from_spot(struct sch_part *q, const struct from_try *ft, int off)
{
	int across = ft->dir != ft->pd;

	q->x = ft->x + (way_dx[ft->pd] * off) - ft->ex +
	       (across ? way_dx[ft->dir] * ft->out : 0);
	q->y = ft->y + (way_dy[ft->pd] * off) - ft->ey +
	       (across ? way_dy[ft->dir] * ft->out : 0);
}

// Whether the lead of part k, hung near its pin across the pin's way as
// ft says, off units along it, would take the column of a part hung
// the other way from a pin of the same part a unit beside its pin,
// pointing as it does: the two leads would stand in one line.
static int near_column(const struct reader *rd, size_t k,
		       const struct from_try *ft, int off)
{
	const struct place *pl = &rd->places[k];
	size_t o = rd->pins[pl->pid[0]].part;
	int ax = ft->pd % 2 == 0; // The lead runs along x.
	int col = ax ? ft->x + (way_dx[ft->pd] * off) :
		       ft->y + (way_dy[ft->pd] * off);
	int line = ax ? ft->y : ft->x;

	if (!pl->near || ft->dir == ft->pd) {
		return 0;
	}
	for (size_t m = 0; m < rd->s->npart; m++) {
		const struct place *mp = &rd->places[m];
		const struct sch_part *h = &rd->s->part[m];
		struct sch_at b = { 0, 0, 0 };
		struct sch_at j = { 0, 0, 0 };

		if (m == k || !rd->placed[m] || rd->dead[m] ||
		    mp->kind != FROM || mp->dir != (ft->dir + 2) % 4 ||
		    rd->pins[mp->pid[0]].part != o) {
			continue;
		}
		b = sch_pin_at(&rd->s->part[o], rd->pins[mp->pid[0]].pin);
		if (b.dir != ft->pd || abs((ax ? b.y : b.x) - line) != 1) {
			continue;
		}
		j = sch_pin_at(h, joining_pin(h, mp, (mp->dir + 2) % 4));
		if ((ax ? j.x : j.y) == col) {
			return 1;
		}
	}
	return 0;
}

// The line part k, placed from a pin as ft says, keeps, if an align
// statement gives it one it can reach: the statement, its place along
// the lead into *fixed (or -1 where the line is across the lead, which
// sets ft->out instead); else -1, told if the pin cannot lead to it.
static long from_line(struct reader *rd, size_t k, struct from_try *ft,
		      int *fixed)
{
	int how = 0;
	double t = 0;
	size_t st = 0;
	int ax = 0;
	int s1 = 0;
	int d = 0;

	*fixed = -1;
	if (!lay_line(rd, k, &how, &t, &st)) {
		return -1;
	}
	ax = align_axis(how);
	s1 = ax ? way_dy[ft->pd] : way_dx[ft->pd];
	from_spot(&rd->s->part[k], ft, ft->start);
	d = (int)lround(t - align_at(&rd->s->part[k], how));
	if (s1) {
		*fixed = ft->start + (d * s1);
	} else if (ft->dir != ft->pd) {
		ft->out += d * (ax ? way_dy[ft->dir] : way_dx[ft->dir]);
	}
	if ((s1 && *fixed < 1) || (!s1 && ft->dir != ft->pd && ft->out < 1) ||
	    (!s1 && ft->dir == ft->pd && d)) {
		tell_unaligned(rd, k, &rd->aligns[st], 1);
		return -1;
	}
	return (long)st;
}

// The lead of a part placed off units along the lead of ft.
static struct lead from_lead(const struct from_try *ft, int off)
{
	struct lead ld = { ft->x + (way_dx[ft->pd] * off),
			   ft->y + (way_dy[ft->pd] * off), ft->dir != ft->pd,
			   ft->pd };

	return ld;
}

// Whether part k, placed from a pin as ft says, stands clear fixed units
// along the lead, where its line puts it; if so it is placed there, else
// that is told.  The line wins over the loops of wires: it may stand in
// one.
static int from_fixed(struct reader *rd, size_t k, const struct from_try *ft,
		      int fixed)
{
	const struct place *pl = &rd->places[k];
	struct pinrec *a = &rd->pins[pl->pid[0]];
	int how = 0;
	double t = 0;
	size_t st = 0;

	from_spot(&rd->s->part[k], ft, fixed);
	if (clear_aligned(rd, k)) {
		a->reach = fixed > a->reach ? fixed : a->reach;
		a->series = ft->dir == ft->pd;
		rd->anchor_of[k] = (long)pl->pid[0];
		rd->along_of[k] = a->reach;
		return 1;
	}
	// Told, it is placed as if no line were said.
	if (lay_line(rd, k, &how, &t, &st)) {
		tell_unaligned(rd, k, &rd->aligns[st], 0);
	}
	return 0;
}

// Sets up ft to place part k from its pin, as place_from_upto tries it,
// the part turned to suit; returns its joining pin, or -1.
static size_t from_setup(struct reader *rd, size_t k, struct from_try *ft)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	const struct pinrec *a = &rd->pins[pl->pid[0]];
	size_t entry = entry_pin(rd, q, pl->dir, pl);
	struct sch_at at;

	if (entry == (size_t)-1) {
		return entry;
	}
	at = sch_pin_at(&rd->s->part[a->part], a->pin);
	ft->x = at.x;
	ft->y = at.y;
	ft->pd = at.dir;
	ft->dir = pl->dir;
	q->x = q->y = 0;
	at = sch_pin_at(q, entry);
	ft->ex = at.x;
	ft->ey = at.y;
	ft->out = FIRST;
	ft->start = from_start(rd, pl->pid[0], ft->dir, ft->pd, pl->near);
	return entry;
}

// The part hung straight out from pin pid, which points dir, alone: of
// one or two pins, placed from it its own way, not near and on no line
// of an align statement, with nothing else placed against the pin, no
// flag on it and no wire said to it; else -1.
static long hung_straight(struct reader *rd, size_t pid, int dir)
{
	const struct pinrec *r = &rd->pins[pid];
	long got = -1;

	if (r->flagpart >= 0 || wired_pin(rd, r->part, r->pin)) {
		return -1;
	}
	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		int on = (pl->kind == FROM && pl->pid[0] == pid) ||
			 (pl->kind == BETWEEN &&
			  (pl->pid[0] == pid || pl->pid[1] == pid));

		if (rd->dead[k] || !on) {
			continue;
		}
		if (got >= 0 || pl->kind != FROM || pl->dir != dir ||
		    pl->near || rd->in_align[k] ||
		    rd->s->part[k].dev->shape->npin > 2) {
			return -1;
		}
		got = (long)k;
	}
	return got;
}

// The part hung straight (hung_straight) from the pin of part u that
// points the same way as its pin at, d units further along the edge.
static long hung_beside(struct reader *rd, size_t u, struct sch_at at, int d)
{
	const struct sch_part *q = &rd->s->part[u];
	int ax = at.dir % 2; // Pins up or down stand along x.

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		if (o.dir == at.dir && o.x == at.x + (ax ? d : 0) &&
		    o.y == at.y + (ax ? 0 : d)) {
			return hung_straight(rd, rd->base[u] + p, at.dir);
		}
	}
	return -1;
}

// What a room measured in points lets go, as the drawing has it.
#define ROW_SLACK 0.01

// The distance between the boxes a and b, 0 where they meet, with the
// slack of a room.
static double box_gap(const double a[4], const double b[4])
{
	return hypot(fmax(0, fmax(b[0] - a[2], a[0] - b[2])),
		     fmax(0, fmax(b[1] - a[3], a[1] - b[3]))) +
	       ROW_SLACK;
}

// What a part of a row takes, in points, where it stands: its body and
// any ground flag of its pins, as bodies; its lead from the pin it hangs
// from and the stubs of the flags of its other pins, as wires; the lines
// of its label and the texts of those flags, as texts.
enum { ROW_MARKS = 8 };
struct row_marks {
	double body[ROW_MARKS][4], wire[ROW_MARKS][4], text[ROW_MARKS][4];
	int nbody, nwire, ntext;
};

// Adds the line from (ax, ay) to (bx, by), in grid units, to the wires
// of rm.
static void row_wire(struct row_marks *rm, int ax, int ay, int bx, int by)
{
	double *w = rm->wire[rm->nwire++];

	w[0] = fmin(ax, bx) * SCH_GRID;
	w[1] = fmin(ay, by) * SCH_GRID;
	w[2] = fmax(ax, bx) * SCH_GRID;
	w[3] = fmax(ay, by) * SCH_GRID;
}

// Adds the box of part q, in points, to the bodies of rm.
static void row_body(struct row_marks *rm, const struct sch_part *q)
{
	double *b = rm->body[rm->nbody++];

	sch_box(q, b);
	for (int i = 0; i < 4; i++) {
		b[i] *= SCH_GRID;
	}
}

// What part k of a row takes where it stands (row_marks), its flags
// stood where they go.
static void row_marks(struct reader *rd, size_t k, struct row_marks *rm)
{
	const struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	const struct pinrec *a = &rd->pins[pl->pid[0]];
	size_t e = joining_pin(q, pl, (pl->dir + 2) % 4);
	struct sch_at from = sch_pin_at(&rd->s->part[a->part], a->pin);
	struct sch_at to = sch_pin_at(q, e);
	double t[SCH_LINES][4];
	int n = label_lines(rd->s, q, -1, t);

	rm->nbody = rm->nwire = rm->ntext = 0;
	row_body(rm, q);
	row_wire(rm, from.x, from.y, to.x, to.y);
	for (int l = 0; l < n; l++) {
		memcpy(rm->text[rm->ntext++], t[l], sizeof t[l]);
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		size_t i = rd->base[k] + p;
		struct sch_part *f = NULL;
		struct sch_at pa = sch_pin_at(q, p);
		struct sch_at fa;
		double at[2];
		int align = 0;

		if (p == e || rd->pins[i].flagpart < 0) {
			continue;
		}
		f = &rd->s->part[rd->pins[i].flagpart];
		if (grounds(rd, i)) {
			ground_spot(rd, i, &f->x, &f->y);
			row_body(rm, f);
			continue;
		}
		if (taken(rd, i)) {
			continue;
		}
		put_flag(rd, i, column(rd, k, pa.dir));
		fa = sch_pin_at(f, 0);
		row_wire(rm, pa.x, pa.y, fa.x, fa.y);
		if (sch_flag_text(f, 0, sch_name_descent(f->text),
				  rm->text[rm->ntext], at, &align)) {
			rm->ntext++;
		}
	}
}

// Whether parts a and b of a row, where they stand, keep their rooms
// (row_marks): bodies the room of bodies off bodies and wires, texts the
// room of text off bodies and wires, and off each other as sch_too_near
// has it.
static int row_apart(struct reader *rd, size_t a, size_t b)
{
	struct row_marks m[2];
	const double body = rd->s->clear_body;
	const double text = rd->s->clear_text;

	row_marks(rd, a, &m[0]);
	row_marks(rd, b, &m[1]);
	for (int o = 0; o < 2; o++) {
		const struct row_marks *x = &m[o];
		const struct row_marks *y = &m[!o];

		for (int i = 0; i < x->nbody; i++) {
			for (int j = 0; j < y->nbody; j++) {
				if (box_gap(x->body[i], y->body[j]) < body) {
					return 0;
				}
			}
			for (int j = 0; j < y->nwire; j++) {
				if (box_gap(x->body[i], y->wire[j]) < body) {
					return 0;
				}
			}
		}
		for (int i = 0; i < x->ntext; i++) {
			for (int j = 0; j < y->nbody; j++) {
				if (box_gap(x->text[i], y->body[j]) < text) {
					return 0;
				}
			}
			for (int j = 0; j < y->nwire; j++) {
				if (box_gap(x->text[i], y->wire[j]) < text) {
					return 0;
				}
			}
			for (int j = 0; j < y->ntext; j++) {
				if (sch_too_near(x->text[i], y->text[j])) {
					return 0;
				}
			}
		}
	}
	return 1;
}

// How the parts of a row stand out from the base of the row: all level,
// every second one further out, or each further out than the next one
// toward the side of their text.
enum { ROW_LEVEL, ROW_EVERY, ROW_STEPS };
enum { ROW_STEP_MOST = 8 }; // The most units between two levels.

// The lift of each of the n parts m of a row, in order along the edge
// (axis ax), as pattern pat with steps of st units stands them, the side
// of their text side; 0 if the pattern cannot do so.
static int row_lifts(int pat, int st, int n, int ax, int side, int *lift)
{
	int toward = ax ? SCH_R : SCH_U; // The way along the edge.

	for (int i = 0; i < n; i++) {
		if (pat == ROW_LEVEL) {
			lift[i] = 0;
		} else if (pat == ROW_EVERY) {
			lift[i] = (i % 2) * st;
		} else if (side == toward) {
			lift[i] = (n - 1 - i) * st;
		} else if (side == (toward + 2) % 4) {
			lift[i] = i * st;
		} else {
			return 0;
		}
	}
	return 1;
}

// Puts part k, and the flags of its pins, in row r (-1: in none).
static void row_join(struct reader *rd, size_t k, long r)
{
	const struct sch_part *q = &rd->s->part[k];

	rd->row_of[k] = r;
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->row_of[f] = r;
		}
	}
}

// Whether part i, not a flag, is in row r.
static int row_member(const struct reader *rd, size_t i, long r)
{
	return rd->row_of[i] == r && !rd->s->part[i].dev->shape->flag;
}

// Finds the row of part k, hung straight from a pin: the parts hung so
// from the pins of the same part side by side, each a unit from the
// next, that point the same way.  If they cannot all stand level, each
// clear of the rest (row_apart), they stand every second one further
// out, else each further out than the next toward the side of their
// text (the side said, else their own, kept), by as few units as keep
// them clear; with none, that is a fault and they are placed as if in
// no row.
static void find_row(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct pinrec *a = &rd->pins[pl->pid[0]];
	size_t u = a->part;
	struct sch_at at = sch_pin_at(&rd->s->part[u], a->pin);
	int lo = 0;
	int n = 0;
	int side = -1;
	int found = 0;
	int base = 0;
	size_t *m = NULL;
	int *lift = NULL;
	int *was = NULL;

	rd->row_of[k] = -1;
	if (hung_beside(rd, u, at, 0) != (long)k) {
		return;
	}
	while (hung_beside(rd, u, at, -(lo + 1)) >= 0) {
		lo++;
	}
	while (hung_beside(rd, u, at, n - lo) >= 0) {
		n++;
	}
	if (n < 2) {
		return;
	}
	m = sch_alloc((size_t)n * sizeof *m);
	lift = sch_alloc((size_t)n * sizeof *lift);
	was = sch_alloc((size_t)n * sizeof *was);
	for (int i = 0; i < n; i++) {
		m[i] = (size_t)hung_beside(rd, u, at, i - lo);
		was[i] = rd->s->part[m[i]].side;
	}
	for (int i = 0; i < n; i++) {
		struct from_try ft = { 0, 0, 0, 0, 0, 0, 0, 0 };
		struct sch_part *q = &rd->s->part[m[i]];
		int sd = 0;

		if (from_setup(rd, m[i], &ft) == (size_t)-1) {
			goto done;
		}
		base = ft.start > base ? ft.start : base;
		sd = q->side >= 0 ? q->side : sch_own_side(q);
		if (i && sd != side) {
			goto done;
		}
		side = sd;
	}
	for (int pat = ROW_LEVEL; pat <= ROW_STEPS && !found; pat++) {
		for (int st = 1; st <= ROW_STEP_MOST && !found; st++) {
			if (!row_lifts(pat, st, n, at.dir % 2, side, lift)) {
				break;
			}
			found = 1;
			for (int i = 0; i < n; i++) {
				struct from_try ft;

				(void)from_setup(rd, m[i], &ft);
				rd->s->part[m[i]].side = side;
				from_spot(&rd->s->part[m[i]], &ft,
					  base + lift[i]);
			}
			for (int i = 0; i < n && found; i++) {
				for (int j = i + 1; j < n && found; j++) {
					found = row_apart(rd, m[i], m[j]);
				}
			}
			if (found && pat == ROW_LEVEL) {
				goto done; // Level, they need no row.
			}
			if (pat == ROW_LEVEL) {
				break;
			}
		}
	}
	if (!found) {
		const struct sch_shape *sh = rd->s->part[u].dev->shape;
		size_t p0 = rd->pins[rd->places[m[0]].pid[0]].pin;
		size_t p1 = rd->pins[rd->places[m[n - 1]].pid[0]].pin;

		fault(rd->faults,
		      "%s: the parts hung from the pins of %s from %s to %s, "
		      "a unit apart, cannot stand clear of each other and "
		      "of the leads beside them, level, every second one "
		      "further out or in steps",
		      rd->where, rd->s->part[u].name, sh->pin[p0].name,
		      sh->pin[p1].name);
		goto done;
	}
	for (int i = 0; i < n; i++) {
		row_join(rd, m[i], (long)m[0]);
		rd->lift[m[i]] = lift[i];
	}
done:
	for (int i = 0; i < n; i++) {
		if (rd->row_of[m[i]] < 0) {
			rd->row_of[m[i]] = -1;
			rd->s->part[m[i]].side = was[i];
		}
	}
	free(m);
	free(lift);
	free(was);
}

// Where part k stands along its lead in its row (find_row): the base of
// the row plus its lift.  The first part of the row placed finds the
// base, the first place out where all its parts stand clear, or the
// first within FAR of it where their text keeps off other text too.
// -1 if it is in no row, the row finds no base, so it is in none, or
// the part does not stand clear there, so it leaves its row.
static int row_spot(struct reader *rd, size_t k, const struct from_try *ft)
{
	long r = 0;
	int off = 0;

	if (rd->row_of[k] == -2) {
		find_row(rd, k);
	}
	r = rd->row_of[k];
	if (r < 0) {
		return -1;
	}
	if (rd->row_base[r] < 0) {
		int first = -1;
		int best = -1;
		int base = 0;

		for (size_t i = 0; i < rd->s->npart; i++) {
			struct from_try fi;

			if (row_member(rd, i, r)) {
				(void)from_setup(rd, i, &fi);
				base = fi.start - rd->lift[i] > base ?
					       fi.start - rd->lift[i] :
					       base;
			}
		}
		for (int b = base; b <= base + FAR && best < 0; b++) {
			int ok = 1;
			int calm = 1;

			for (size_t i = 0; i < rd->s->npart && ok; i++) {
				struct from_try fi;
				int o = b + rd->lift[i];

				if (!row_member(rd, i, r)) {
					continue;
				}
				(void)from_setup(rd, i, &fi);
				from_spot(&rd->s->part[i], &fi, o);
				ok = out_of_loops(rd, i, from_lead(&fi, o)) &&
				     clear_unit(rd, i);
				calm = calm && ok && !text_crowds(rd, i);
			}
			first = ok && first < 0 ? b : first;
			best = ok && calm ? b : best;
		}
		if (first < 0) {
			for (size_t i = 0; i < rd->s->npart; i++) {
				rd->row_of[i] =
					rd->row_of[i] == r ? -1 : rd->row_of[i];
			}
			return -1;
		}
		rd->row_base[r] = best >= 0 ? best : first;
	}
	off = rd->row_base[r] + rd->lift[k];
	from_spot(&rd->s->part[k], ft, off);
	if (!clear_unit(rd, k)) {
		row_join(rd, k, -1); // It leaves the row.
		return -1;
	}
	return off;
}

// Tells that part k is said to hang way d from a pin pointing the other
// way, pd, and what turns the pin so: the part it hangs from by it, or
// its part's own turn.
static void lead_back(struct reader *rd, size_t k, int d, int pd)
{
	const struct sch_part *q = &rd->s->part[k];
	const struct pinrec *a = &rd->pins[rd->places[k].pid[0]];
	const struct sch_part *o = &rd->s->part[a->part];
	const struct place *opl = &rd->places[a->part];
	const char *pin = o->dev->shape->pin[a->pin].name;
	char why[LINE];

	if (a->led && opl->kind == FROM) {
		const struct pinrec *b = &rd->pins[opl->pid[0]];

		(void)snprintf(
			why, sizeof why, ", as %s hangs from %s.%s by it",
			o->name, rd->s->part[b->part].name,
			rd->s->part[b->part].dev->shape->pin[b->pin].name);
	} else if (a->led) {
		(void)snprintf(why, sizeof why, ", as %s is placed by it",
			       o->name);
	} else {
		(void)snprintf(why, sizeof why, ", as %s is turned", o->name);
	}
	fault(rd->faults,
	      "%s: %s %s from %s.%s: that pin points %s%s, and a part "
	      "hangs from a pin only the way it points or across",
	      rd->where, q->name, way_name[d], o->name, pin, way_name[pd], why);
}

static int place_from_upto(struct reader *rd, size_t k, int last);
static int held_by(const struct reader *rd, size_t a, size_t k, char *in);
static int move_held(struct reader *rd, const char *in, int dx, int dy);

// The stretch of lead part k, hung across the lead of its pin, stands
// on: between the pin and the pin that faces it on the same lead, of
// the part its part was placed from, or of a part placed from it in
// line.  Into *mover the part of the two placed from the other, which
// moves out to lengthen it, by (*dx, *dy) a step, and into *anchor the
// pin it was placed from; returns the stretch's length, or -1 if the
// lead is no such stretch.
static int stretch_of(const struct reader *rd, size_t k, size_t *mover,
		      size_t *anchor, int *dx, int *dy)
{
	const struct place *pl = &rd->places[k];
	size_t pid = pl->pid[0];
	const struct pinrec *r = &rd->pins[pid];
	size_t p = r->part;
	const struct place *pp = &rd->places[p];
	struct sch_at at = sch_pin_at(&rd->s->part[p], r->pin);
	struct sch_at f = { 0, 0, 0 };
	int got = 0;

	if (pl->dir % 2 == at.dir % 2) {
		return -1;
	}
	if (pp->kind == FROM && rd->placed[p] &&
	    joining_pin(&rd->s->part[p], pp, (pp->dir + 2) % 4) == r->pin) {
		const struct pinrec *ar = &rd->pins[pp->pid[0]];

		f = sch_pin_at(&rd->s->part[ar->part], ar->pin);
		got = f.dir == (at.dir + 2) % 4;
		*mover = p;
		*anchor = pp->pid[0];
		*dx = -way_dx[at.dir];
		*dy = -way_dy[at.dir];
	}
	for (size_t m = 0; !got && m < rd->s->npart; m++) {
		const struct place *mp = &rd->places[m];

		if (m == k || !rd->placed[m] || mp->kind != FROM ||
		    mp->pid[0] != pid || mp->dir != at.dir) {
			continue;
		}
		f = sch_pin_at(&rd->s->part[m], joining_pin(&rd->s->part[m], mp,
							    (mp->dir + 2) % 4));
		got = f.dir == (at.dir + 2) % 4;
		*mover = m;
		*anchor = pid;
		*dx = way_dx[at.dir];
		*dy = way_dy[at.dir];
	}
	if (!got || (at.dir % 2 ? f.x != at.x : f.y != at.y)) {
		return -1;
	}
	return abs(f.x - at.x) + abs(f.y - at.y);
}

// Places part k from its pin.  A part hung across a lead between two
// pins that face each other stands on that stretch alone (stretch_of);
// if it finds no place there, the part placed from the other moves
// out, with what is placed against it, a unit at a time, until it does.
static int place_from(struct reader *rd, size_t k)
{
	size_t mover = 0;
	size_t anchor = 0;
	int dx = 0;
	int dy = 0;
	int len = stretch_of(rd, k, &mover, &anchor, &dx, &dy);
	char *in = NULL;

	if (len < 0) {
		return place_from_upto(rd, k, -1);
	}
	if (place_from_upto(rd, k, len - 1)) {
		return 1;
	}
	in = sch_alloc(rd->s->npart + 1);
	if (held_by(rd, mover, k, in)) {
		for (int n = 1; n <= FAR; n++) {
			if (!move_held(rd, in, dx, dy)) {
				continue;
			}
			if (place_from_upto(rd, k, len + n - 1)) {
				rd->pins[anchor].reach += n;
				rd->along_of[mover] += n;
				free(in);
				return 1;
			}
		}
		// Moved out FAR units and found no place: back in.
		(void)move_held(rd, in, -dx * FAR, -dy * FAR);
	}
	free(in);
	fault(rd->faults,
	      "%s: no room for %s on the lead between %s and %s, and %s "
	      "cannot move out to make it",
	      rd->where, rd->s->part[k].name,
	      rd->s->part[rd->pins[rd->places[k].pid[0]].part].name,
	      rd->s->part[mover == rd->pins[rd->places[k].pid[0]].part ?
				  rd->pins[anchor].part :
				  mover]
		      .name,
	      rd->s->part[mover].name);
	return 0;
}

// Stands part k, hung left or right from a pin that points down with
// a ground and nothing else ahead (beyond goes no further than HANG),
// level with the pin's end, so its wire runs straight from that end and
// the ground hangs under it: at the first clear spot out from the pin,
// HANG units out at the most.  Whether it found one.
static int level_from(struct reader *rd, size_t k, struct from_try *ft)
{
	const struct place *pl = &rd->places[k];
	size_t pid = pl->pid[0];
	struct sch_part *q = &rd->s->part[k];

	if (pl->near || ft->dir == ft->pd || ft->pd != SCH_D ||
	    !grounds(rd, pid) || rd->pins[pid].reach ||
	    beyond(rd, pid, ft->dir) != HANG) {
		return 0;
	}
	for (ft->out = FIRST; ft->out <= FIRST + HANG; ft->out++) {
		from_spot(q, ft, 0);
		if (out_of_loops(rd, k, from_lead(ft, 0)) &&
		    !near_column(rd, k, ft, 0) && clear_unit(rd, k) &&
		    !text_crowds(rd, k)) {
			return 1;
		}
	}
	ft->out = FIRST;
	return 0;
}

// Places part k from its pin, as place_from, but no further along the
// lead than last, if last is 0 or more: if it finds no place there, it
// places nothing, with no fault.
static int place_from_upto(struct reader *rd, size_t k, int last)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct pinrec *a = &rd->pins[pl->pid[0]];
	struct from_try ft = { 0, 0, 0, pl->dir, 0, 0, FIRST, 0 };
	int past = 0;
	int first = 0; // The place along the lead it takes.
	int fixed = -1; // The place along the lead a line fixes, or -1.
	long st = -1;
	size_t entry = entry_pin(rd, q, pl->dir, pl);

	if (entry == (size_t)-1) {
		return 0;
	}
	{
		struct sch_at pin_pos =
			sch_pin_at(&rd->s->part[a->part], a->pin);
		ft.x = pin_pos.x;
		ft.y = pin_pos.y;
		ft.pd = pin_pos.dir;
	}
	// Past the leads of other pins, it keeps out of their loops so.
	past = ft.dir != ft.pd && any_ahead(rd, pl->pid[0], ft.dir);
	if (ft.dir == (ft.pd + 2) % 4) {
		lead_back(rd, k, ft.dir, ft.pd);
		return 0;
	}
	if (ft.dir == ft.pd && a->series) {
		fault(rd->faults, "%s: the line past %s goes on already",
		      rd->where, rd->s->part[a->part].name);
		return 0;
	}
	q->x = q->y = 0;
	{
		struct sch_at pin_pos = sch_pin_at(q, entry);
		ft.ex = pin_pos.x;
		ft.ey = pin_pos.y;
	}
	ft.start = from_start(rd, pl->pid[0], ft.dir, ft.pd, pl->near);
	if (pl->near && ft.dir != ft.pd) {
		ft.out = near_out(rd, pl->pid[0], ft.dir,
				  reach_past(q, entry, ft.dir));
	}
	st = from_line(rd, k, &ft, &fixed);
	if (st >= 0 && fixed >= 0) {
		if (from_fixed(rd, k, &ft, fixed)) {
			return 1;
		}
		st = -1;
	}
	if (st < 0) {
		ft.out = pl->near && ft.dir != ft.pd ?
				 near_out(rd, pl->pid[0], ft.dir,
					  reach_past(q, entry, ft.dir)) :
				 FIRST;
	}
	if (st < 0 && ft.dir == ft.pd && !pl->near && last < 0) {
		int off = row_spot(rd, k, &ft);

		if (off >= 0) {
			from_spot(q, &ft, off);
			a->reach = off;
			a->series = 1;
			rd->anchor_of[k] = (long)pl->pid[0];
			rd->along_of[k] = a->reach;
			return 1;
		}
	}
	if (st < 0 && last < 0 && level_from(rd, k, &ft)) {
		a->reach = 0;
		a->series = 0;
		rd->anchor_of[k] = (long)pl->pid[0];
		rd->along_of[k] = 0;
		return 1;
	}
	for (int off = ft.start;; off++) {
		if (last >= 0 && off > last) {
			return 0;
		}
		if (off > a->reach + FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		from_spot(q, &ft, off);
		if ((past || out_of_loops(rd, k, from_lead(&ft, off))) &&
		    !near_column(rd, k, &ft, off) &&
		    (st >= 0 ? clear_aligned(rd, k) : clear_unit(rd, k))) {
			first = off;
			break;
		}
	}
	// Its text, centred, keeps off other text where a spot further
	// out lets it.
	for (int off = first; st < 0 && !pl->near && off <= first + FAR &&
			      (last < 0 || off <= last);
	     off++) {
		from_spot(q, &ft, off);
		if ((past || out_of_loops(rd, k, from_lead(&ft, off))) &&
		    clear_unit(rd, k) && !text_crowds(rd, k)) {
			first = off;
			break;
		}
	}
	from_spot(q, &ft, first);
	a->reach = first;
	a->series = ft.dir == ft.pd;
	rd->anchor_of[k] = (long)pl->pid[0];
	rd->along_of[k] = a->reach;
	return 1;
}

// The first part placed whose body the straight line from a to b,
// along an axis of the grid, runs through, but the parts skip and the
// flag part flag; or -1.
static long line_meets(const struct reader *rd, const int a[2], const int b[2],
		       size_t skip, long flag)
{
	const double lo[2] = { fmin(a[0], b[0]), fmin(a[1], b[1]) };
	const double hi[2] = { fmax(a[0], b[0]), fmax(a[1], b[1]) };

	for (size_t i = 0; i < rd->s->npart; i++) {
		double c[4];
		int in[2];

		if (!rd->placed[i] || i == skip || (long)i == flag) {
			continue;
		}
		sch_box(&rd->s->part[i], c);
		for (int x = 0; x < 2; x++) {
			in[x] = lo[x] == hi[x] ?
					c[x] < lo[x] && c[x + 2] > lo[x] :
					c[x] < hi[x] && c[x + 2] > lo[x];
		}
		if (in[0] && in[1]) {
			return (long)i;
		}
	}
	return -1;
}

// Tells it, a fault that names both, if the lead of part k, placed from
// a pin, is not free: the straight line from the pin to the part's own,
// in line, or out along the pin's way and then across to it, runs
// through the body of a part placed.  The part stands as placed: its
// wire will go round the other, or find no way.
static void tell_lead(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct pinrec *r = &rd->pins[pl->pid[0]];
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);
	struct sch_at to = sch_pin_at(q, joining_pin(q, pl, (pl->dir + 2) % 4));
	const int a[2] = { at.x, at.y };
	const int b[2] = { to.x, to.y };
	const int c[2] = { at.dir % 2 ? at.x : to.x, at.dir % 2 ? to.y : at.y };
	long m = line_meets(rd, a, c, r->part, r->flagpart);

	m = m < 0 ? line_meets(rd, c, b, r->part, r->flagpart) : m;
	if (m >= 0) {
		fault(rd->faults,
		      "%s: the lead of %s from %s runs through %s (line %d), "
		      "which stands in its way; place one of them clear of "
		      "the other",
		      rd->where, q->name, rd->s->part[r->part].name,
		      rd->s->part[m].name, rd->s->part[m].line);
	}
}

// Places part k in parallel with another of its shape, turned as it is,
// each pin joined to the pin of the same name.
static int place_beside(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	size_t b = rd->places[k].part;
	const struct sch_part *o = &rd->s->part[b];
	int y0 = 0;
	int y1 = 0;
	int dir = rd->places[k].dir;
	int off = 0;

	int any = 0;

	{
		struct sch_at pin_pos = sch_pin_at(o, 0);
		y0 = pin_pos.y;
	}
	{
		struct sch_at pin_pos = sch_pin_at(o, o->dev->shape->npin - 1);
		y1 = pin_pos.y;
	}
	any = dir < 0;
	if (any) {
		dir = y0 == y1 ? SCH_D : SCH_R;
	}
	q->rot = o->rot;
	q->mirror = o->mirror;
	q->flip = o->flip;
	if (!lie_ok(rd, k)) {
		return 0;
	}
	// The first clear place out the way said, or either way across.
	for (off = BESIDE_OFF * (rd->besides[b] + 1);; off++) {
		int found = 0;

		if (off > FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		// Its own side up to three units on, then either.
		for (int t = 0;
		     t < 1 + (any &&
			      off > BESIDE_OFF * (rd->besides[b] + 1) + 3) &&
		     !found;
		     t++) {
			int w = t ? (dir + 2) % 4 : dir;

			q->x = o->x + way_dx[w] * off;
			q->y = o->y + way_dy[w] * off;
			if (clear_unit(rd, k)) {
				dir = w;
				found = 1;
			}
		}
		if (found) {
			rd->besides[b] = off / BESIDE_OFF;
			break;
		}
	}
	// A branch beside a branch takes room on the lead it hangs from.
	if (rd->anchor_of[b] >= 0) {
		struct pinrec *a = &rd->pins[rd->anchor_of[b]];
		int ad = 0;

		{
			struct sch_at pin_pos =
				sch_pin_at(&rd->s->part[a->part], a->pin);
			ad = pin_pos.dir;
		}
		if (dir == ad && rd->along_of[b] + off > a->reach) {
			a->reach = rd->along_of[b] + off;
		}
		rd->anchor_of[k] = rd->anchor_of[b];
		rd->along_of[k] = rd->along_of[b] + (dir == ad ? off : 0);
	}
	return 1;
}

// Places part k next to another without joining them: past its box the
// way said.

// The group of the name, from the scope out, as its path and a dot, if
// some part is in it.
static char *group_of(const struct reader *rd, const char *name,
		      const char *scope)
{
	size_t n = strlen(scope);
	size_t size = n + strlen(name) + 3;
	char *g = sch_alloc(size);

	for (;;) {
		(void)snprintf(g, size, "%.*s%s%s.", (int)n, scope,
			       n ? "." : "", name);
		for (size_t i = 0; i < rd->s->npart; i++) {
			if (!strncmp(rd->s->part[i].name, g, strlen(g))) {
				return g;
			}
		}
		if (!n) {
			free(g);
			return NULL;
		}
		while (n && scope[n - 1] != '.') {
			n--;
		}
		n = n ? n - 1 : 0;
	}
}

// Places part k next to a part, or next to a group: past the box of all
// the group has placed (its labels too), as the part of the same name in
// that group stands in it, so a group copied from another stands as a
// whole beside it.
// The box of all that the group of pl has placed (its labels too), into
// b, empty if none; returns the part of the group of the same name as
// part q in its group, or NULL.
static const struct sch_part *group_box(struct reader *rd,
					const struct place *pl,
					const struct sch_part *q, double b[4])
{
	// The name past as many groups as the group's path holds.
	const char *rest = q->name;
	size_t n = strlen(pl->group) + strlen(q->name) + 1;
	char *same = sch_alloc(n);
	const struct sch_part *o = NULL;
	double c[4];

	b[0] = b[1] = EMPTY_BOX;
	b[2] = b[3] = -EMPTY_BOX;
	for (const char *g = pl->group; *g && rest; g++) {
		if (*g == '.') {
			rest = strchr(rest, '.');
			rest = rest ? rest + 1 : NULL;
		}
	}
	(void)snprintf(same, n, "%s%s", pl->group, rest ? rest : q->name);
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (rd->placed[i] && !strncmp(rd->s->part[i].name, pl->group,
					      strlen(pl->group))) {
			sch_box(&rd->s->part[i], c);
			grow_box(b, c);
			if (label_box(rd->s, &rd->s->part[i], c)) {
				grow_box(b, c);
			}
			if (strcmp(rd->s->part[i].name, same) == 0) {
				o = &rd->s->part[i];
			}
		}
	}
	free(same);
	return o;
}

// Where a part placed next to the box b stands, off past it the way
// dir: for a group, by how far the group reaches beyond its part at o.
struct of_place {
	int dir;
	int group;
	int ox, oy;
};

// Sets where part q, placed of a part or a group of box b sharing no
// net it lines up by, stands across the way op->dir, op: the middle
// of its body on the middle of b.
static void centre_across(struct sch_part *q, struct of_place *op,
			  const double b[4])
{
	double c[4];

	q->x = q->y = 0;
	sch_box(q, c);
	if (op->dir == SCH_U || op->dir == SCH_D) {
		op->ox = (int)lround(((b[0] + b[2]) - (c[0] + c[2])) / 2);
	} else {
		op->oy = (int)lround(((b[1] + b[3]) - (c[1] + c[3])) / 2);
	}
}

static void place_past(struct sch_part *q, const struct of_place *op,
		       const double b[4], int off)
{
	int dx = 0;
	int dy = 0;

	q->x = op->ox;
	q->y = op->oy;
	switch (op->dir) {
	case SCH_R:
		dx = op->group ? op->ox - down_int(b[0]) : 0;
		q->x = up_int(b[2]) + off + dx;
		break;
	case SCH_L:
		dx = op->group ? up_int(b[2]) - op->ox : 0;
		q->x = down_int(b[0]) - off - dx;
		break;
	case SCH_U:
		dy = op->group ? op->oy - down_int(b[1]) : 0;
		q->y = up_int(b[3]) + off + dy;
		break;
	case SCH_D:
		dy = op->group ? up_int(b[3]) - op->oy : 0;
		q->y = down_int(b[1]) - off - dy;
		break;
	default:
		break;
	}
}

static int ready(struct reader *rd, size_t k);
static void place_flags(struct reader *rd);

// Whether part m, not placed yet, is placed from a pin of part k, across
// the pin's way, and is ready.
static int hung_across(struct reader *rd, size_t k, size_t m)
{
	const struct place *pl = &rd->places[m];
	const struct pinrec *a = &rd->pins[pl->pid[0]];

	return !rd->placed[m] && !rd->dead[m] && pl->kind == FROM &&
	       a->part == k && ready(rd, m) &&
	       pl->dir != sch_pin_at(&rd->s->part[k], a->pin).dir;
}

// The part whose body the lead out from part k to part m, hung across
// one of its pins, comes within a unit of, of those placed but theirs;
// -1 if none.
static long lead_clear(const struct reader *rd, size_t k, size_t m)
{
	const struct pinrec *a = &rd->pins[rd->places[m].pid[0]];
	struct sch_at at = sch_pin_at(&rd->s->part[k], a->pin);
	int d = at.dir;
	double ld[4];

	ld[0] = ld[2] = at.x + (way_dx[d] * a->reach);
	ld[1] = ld[3] = at.y + (way_dy[d] * a->reach);
	ld[d] = d % 2 ? at.y : at.x;
	ld[(d + 2) % 4] += d < 2 ? 1 : -1; // And a unit past.
	ld[1 - (d % 2)] -= 1; // A unit across it, for leads.
	ld[3 - (d % 2)] += 1;
	for (size_t i = 0; i < rd->s->npart; i++) {
		double b[4];

		sch_box(&rd->s->part[i], b);
		if (rd->placed[i] && i != k && i != m &&
		    !rd->s->part[i].dev->shape->flag && overlap(ld, b)) {
			return (long)i;
		}
	}
	return -1;
}

// Whether the parts hung across from the pins of part k, where it
// stands, find room with their leads straight out from the pins, a unit
// clear of every body: each is placed as it will be, in its order, and
// all are taken back after.  What fails is kept in rd->hang_part and
// rd->hang_by.
static int branches_fit(struct reader *rd, size_t k)
{
	size_t np = rd->s->part[k].dev->shape->npin;
	int *was = sch_alloc((np + 1) * sizeof *was);
	int ok = 1;
	int more = 1;

	for (size_t p = 0; p < np; p++) {
		was[p] = rd->pins[rd->base[k] + p].reach;
	}
	rd->placed[k] = 1;
	while (ok && more) {
		more = 0;
		for (size_t m = 0; ok && m < rd->s->npart; m++) {
			if (!hung_across(rd, k, m)) {
				continue;
			}
			long by = -1;

			ok = place_from(rd, m);
			mark(rd, m, 1);
			more = 1;
			by = ok ? lead_clear(rd, k, m) : -1;
			if (!ok || by >= 0) {
				rd->hang_part = (long)m;
				rd->hang_by = by;
				ok = 0;
			}
		}
	}
	for (size_t m = 0; m < rd->s->npart; m++) {
		if (rd->placed[m] && rd->places[m].kind == FROM &&
		    rd->pins[rd->places[m].pid[0]].part == k) {
			mark(rd, m, 0);
		}
	}
	for (size_t p = 0; p < np; p++) {
		rd->pins[rd->base[k] + p].reach = was[p];
	}
	rd->placed[k] = 0;
	free(was);
	return ok;
}

// Whether the flag of pin r, if it has one, is of a supply or a ground:
// its net is of class power without a word.
static int power_flag(const struct pinrec *r)
{
	return r->flag && r->flag->flag &&
	       (!strcmp(r->flag->flag, "supply") ||
		!strcmp(r->flag->flag, "ground"));
}

// Whether the net of pin i is of class power: a supply or ground flag
// is on it, or a class statement says so.
static int power_net(struct reader *rd, size_t i)
{
	size_t r = root(rd, i);

	for (size_t j = 0; j < rd->npins; j++) {
		if (power_flag(&rd->pins[j]) && root(rd, j) == r) {
			return 1;
		}
	}
	for (size_t j = 0; j < rd->nlaters; j++) {
		const struct later *l = &rd->laters[j];

		if (l->kind == CLASS && l->pid >= 0 &&
		    !strcmp(l->name, "power") &&
		    root(rd, (size_t)l->pid) == r) {
			return 1;
		}
	}
	return 0;
}

// The first pin of part k on a net of part o, and o's pin on it, into
// pr: on a net not of class power if they share one, so a signal and
// not a supply or the ground that the two happen to share; else on one
// of class power.  Of the pins of k only the pin only, unless it is -1.
// Returns whether there is one.
static int shared_pins(struct reader *rd, size_t k, size_t o, size_t only,
		       size_t oonly, size_t pr[2])
{
	size_t nk = rd->s->part[k].dev->shape->npin;
	size_t no = rd->s->part[o].dev->shape->npin;

	for (size_t n = 0; n < 2 * nk * no; n++) {
		size_t p = (n / no) % nk;
		size_t r = n % no;

		if ((only != (size_t)-1 && p != only) ||
		    (oonly != (size_t)-1 && r != oonly) ||
		    root(rd, rd->base[k] + p) != root(rd, rd->base[o] + r) ||
		    (n < nk * no && power_net(rd, rd->base[k] + p))) {
			continue;
		}
		pr[0] = p;
		pr[1] = r;
		return 1;
	}
	return 0;
}

// How far out the way w from the line l (grid units) the flag of pin
// pid reaches, its text too; 0 if it has none or none out there.
static double flag_reach(struct reader *rd, size_t pid, int w, double l)
{
	long f = rd->pins[pid].flagpart;
	double r = 0;
	double e[4];

	if (f < 0) {
		return 0;
	}
	for (int pass = 0; pass < 2; pass++) {
		if (pass == 0) {
			sch_box(&rd->s->part[f], e);
		} else if (!label_box(rd->s, &rd->s->part[f], e)) {
			break;
		}
		r = fmax(r, w == SCH_R ? e[2] - l :
			    w == SCH_L ? l - e[0] :
			    w == SCH_U ? e[3] - l :
					 l - e[1]);
	}
	return r;
}

// The name a supply flag on pin pid underlines, on a run of the wire
// out of the pin (a supply on a pin across), or NULL.
static const char *under_name(const struct reader *rd, size_t pid)
{
	long f = rd->pins[pid].flagpart;
	const struct pinrec *r = &rd->pins[pid];
	int d = sch_pin_at(&rd->s->part[r->part], r->pin).dir;

	if (f < 0 || !under_supply(rd->s->part[f].dev->shape) ||
	    (d != SCH_L && d != SCH_R)) {
		return NULL;
	}
	return rd->s->part[f].text;
}

// How far out its way the pin of part o that stands at b runs before
// it turns toward a part that stands the way dir of o: a unit
// past the flags of o's pins beside it on k's side; and, if the pin has
// a name, past the flag of the next pin over the side the name takes
// first (above a wire across, left of one up) and a space, by the name
// and its room at both ends; and, if a supply's name lies on its run,
// at the first unit past the end of the name's underline, where the
// run ends, or a unit past that if the pin of the part points back
// along the run (back), so its wire turns there, past the name.
static int turn_room(struct reader *rd, size_t o, size_t pin, struct sch_at b,
		     int dir, int back)
{
	const struct sch_part *p = &rd->s->part[o];
	const char *name = rd->pins[rd->base[o] + pin].named;
	const char *under = under_name(rd, rd->base[o] + pin);
	int ax = b.dir % 2 == 0; // The pin points across x.
	double l = ax ? b.x : b.y;
	double run = 1;
	double over = 0; // The flag of the next pin over the name.
	int near = INT_MAX; // How far off that pin stands.

	for (size_t i = 0; i < p->dev->shape->npin; i++) {
		struct sch_at c = sch_pin_at(p, i);
		int d = ax ? c.y - b.y : c.x - b.x;
		double r = 0;

		if (i == pin || c.dir != b.dir ||
		    (ax ? c.x != b.x : c.y != b.y)) {
			continue;
		}
		r = flag_reach(rd, rd->base[o] + i, b.dir, l);
		if (d * (way_dx[dir] + way_dy[dir]) > 0) {
			run = fmax(run, r + 1);
		}
		if ((ax ? d > 0 : d < 0) && abs(d) < near) {
			near = abs(d);
			over = r;
		}
	}
	if (name) {
		double lead = over > 0 ? (over * SCH_GRID) + SCH_FLAG_TEXT :
					 SCH_NAME_PAD;

		run = fmax(run, (lead + sch_text_width(name, SCH_FLAG_TEXT) +
				 SCH_NAME_PAD) /
					SCH_GRID);
	}
	if (under) {
		const struct sch_part *f =
			&rd->s->part[rd->pins[rd->base[o] + pin].flagpart];
		struct sch_at fa = sch_pin_at(f, 0);
		double ul[4];

		if (sch_underlines(f, ul)) {
			run = fmax(run,
				   floor(abs(fa.x - b.x) +
					 (fabs(ul[2] - ul[0]) / SCH_GRID)) +
					   1 + back);
		}
	}
	return (int)ceil(run);
}

// Whether the wire from o's pin pr[1] to the pin pr[0] of part k,
// placed of o, turns: o's pin points across the way k stands and k's
// faces back.
static int turns_to(struct reader *rd, size_t k, size_t o, const size_t pr[2])
{
	int dir = rd->places[k].dir;
	struct sch_at a = sch_pin_at(&rd->s->part[k], pr[0]);
	struct sch_at b = sch_pin_at(&rd->s->part[o], pr[1]);

	return b.dir % 2 != dir % 2 && a.dir == (dir + 2) % 4;
}

// Whether a wire is said between pin pr[0] of part k and pin pr[1] of
// part o.
static int wire_between(const struct reader *rd, size_t k, size_t o,
			const size_t pr[2])
{
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];

		for (int a = 0; a < 2; a++) {
			if (h->part[a] == k && h->pin[a] == pr[0] &&
			    h->part[1 - a] == o && h->pin[1 - a] == pr[1]) {
				return 1;
			}
		}
	}
	return 0;
}

// How far past the end of o's pin pin, at b and pointing across the way
// dir a part stands of o, the ends of o's other pins that point as it
// does, on that part's side of it, reach; in grid units, 0 if none
// reaches past it.
static int pass_room(struct reader *rd, size_t o, size_t pin, struct sch_at b,
		     int dir)
{
	const struct sch_part *p = &rd->s->part[o];
	int ax = b.dir % 2 == 0; // The pin points across x.
	int sg = b.dir < 2 ? 1 : -1; // Its way, along its axis.
	int far = 0;

	for (size_t i = 0; i < p->dev->shape->npin; i++) {
		struct sch_at c = sch_pin_at(p, i);
		int d = ax ? c.y - b.y : c.x - b.x;
		int l = ax ? c.x : c.y;

		if (i == pin || c.dir != b.dir ||
		    d * (way_dx[dir] + way_dy[dir]) <= 0) {
			continue;
		}
		if ((l - (ax ? b.x : b.y)) * sg > far) {
			far = (l - (ax ? b.x : b.y)) * sg;
		}
	}
	return far;
}

// Whether the wire from o's pin pr[1], which has a name, or a supply's
// name on its run and a wire said to k's pin, to the pin pr[0] of part
// k, placed of o, turns though k's pin does not face back: o's pin
// points across the way k stands.
static int name_turns(struct reader *rd, size_t k, size_t o, const size_t pr[2])
{
	struct sch_at b = sch_pin_at(&rd->s->part[o], pr[1]);
	size_t pid = rd->base[o] + pr[1];

	return b.dir % 2 != rd->places[k].dir % 2 &&
	       (rd->pins[pid].named ||
		(under_name(rd, pid) && wire_between(rd, k, o, pr))) &&
	       !turns_to(rd, k, o, pr);
}

// Moves where part k stands on part o, op, so that its pin pr[0] lines
// up with o's pin pr[1] across the way, and the wire between them runs
// straight; or, if it turns, stands out past the end of o's pin by its
// turn room, and the wire turns once; or, if o's pin points across the
// way and has a name, but k's does not face back, stands out by the
// turn room all the same, so the name lies on the run out of the pin.
// Placed of the pin itself, with both pins pointing across the way,
// k stands so the wire comes across a unit past the ends of the pins
// of o between them (pass_room), turning there once.
static void line_up(struct reader *rd, size_t k, size_t o, const size_t pr[2],
		    struct of_place *op)
{
	struct sch_part *q = &rd->s->part[k];
	int dir = rd->places[k].dir;

	q->x = q->y = 0;
	struct sch_at a = sch_pin_at(q, pr[0]);
	struct sch_at b = sch_pin_at(&rd->s->part[o], pr[1]);

	op->ox = b.x - a.x;
	op->oy = b.y - a.y;
	if (turns_to(rd, k, o, pr) || name_turns(rd, k, o, pr)) {
		int t = turn_room(rd, o, pr[1], b, dir,
				  a.dir == (b.dir + 2) % 4);

		op->ox += t * way_dx[b.dir];
		op->oy += t * way_dy[b.dir];
	} else if (rd->places[k].onpin && b.dir % 2 != dir % 2 &&
		   a.dir % 2 == b.dir % 2) {
		// The wire comes down a unit past the pin ends between;
		// a pin pointing back at it stands a unit short of it.
		int t = pass_room(rd, o, pr[1], b, dir) +
			(a.dir == b.dir ? 0 : 2);

		op->ox += t * way_dx[b.dir];
		op->oy += t * way_dy[b.dir];
	}
}

// Whether a part said to lie lie, placed the way dir of another, lies
// along that way: flat left or right of it, upright up or down.
static int lies_along(int lie, int dir)
{
	return lie && (lie == FLAT) == (dir == SCH_L || dir == SCH_R);
}

// The pins that line part k up with the part o it is placed of (or of
// a group, o -1), into pr: see turn_of.  Returns whether there are such.
static int of_pins(struct reader *rd, size_t k, long o, size_t pr[2])
{
	const struct place *pl = &rd->places[k];
	size_t e = pl->by ? pl->bypin : (size_t)-1;

	return o >= 0 &&
	       shared_pins(rd, k, (size_t)o,
			   lies_along(pl->lie, pl->dir) ? e : (size_t)-1,
			   pl->onpin ? pl->opin : (size_t)-1, pr);
}

// Turns part k, placed of the part o (or of a group, o -1), as its
// statement says, flat or upright, and gives the pins that line the
// two up, into pr; returns whether there are such.  A part that lies
// along the way has a pin face back at o: the pin said with by PIN,
// else its first on a net of o, and that pin is the one lined up; with
// neither, and across the way, it is laid with its first pin to the
// left or on top, and lined up as a part that says no word.  A pin
// said with by PIN of a part that does not lie along the way points
// up, the part placed left or right, or left, placed up or down.
static int turn_of(struct reader *rd, size_t k, long o, size_t pr[2])
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	size_t e = pl->by ? pl->bypin : (size_t)-1;
	int along = lies_along(pl->lie, pl->dir);
	int got = of_pins(rd, k, o, pr);

	if (pl->onpin && !got) {
		fault(rd->faults, "%s: %s shares no net with %s", rd->where,
		      pl->ref[0], q->name);
	}
	if (along && got) {
		e = pr[0];
	}
	if (along && e != (size_t)-1) {
		turn_pin(q, e, (pl->dir + 2) % 4);
	} else if (e != (size_t)-1) {
		turn_pin(q, e, pl->dir % 2 ? SCH_L : SCH_U);
	} else {
		lay(rd, k);
	}
	return got;
}

// Whether part k, placed the way dir of part o, keeps its body, its
// flags and their text off the first step out of each pin of o that
// points its way, and half a unit round it, where o's wire turns.
static int exits_clear(struct reader *rd, size_t k, size_t o, int dir)
{
	const struct sch_part *a = &rd->s->part[o];
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = 0; p < a->dev->shape->npin; p++) {
		struct sch_at at = sch_pin_at(a, p);
		double ex = at.x + way_dx[dir];
		double ey = at.y + way_dy[dir];
		double e[4] = { fmin(at.x, ex) - EXIT_ROOM,
				fmin(at.y, ey) - EXIT_ROOM,
				fmax(at.x, ex) + EXIT_ROOM,
				fmax(at.y, ey) + EXIT_ROOM };
		double b[4];

		if (at.dir != dir) {
			continue;
		}
		padded_box(q, CLEAR_PAD, b);
		if (overlap(e, b)) {
			return 0;
		}
		for (size_t r = 0; r < q->dev->shape->npin; r++) {
			long f = rd->pins[rd->base[k] + r].flagpart;

			if (f >= 0 && label_box(rd->s, &rd->s->part[f], b) &&
			    overlap(e, b)) {
				return 0;
			}
		}
	}
	return 1;
}

// The line part k, placed of a part with the box b as op says, keeps, if
// an align statement gives it one: the statement; across the way, op
// moves onto it, and along the way, *fixed tells how far past the box
// it stands (else -1).  -1 if there is none, or (told) it cannot be met.
static long of_line(struct reader *rd, size_t k, struct of_place *op,
		    const double b[4], int *fixed)
{
	const struct place *pl = &rd->places[k];
	int how = 0;
	int d = 0;
	double t = 0;
	size_t st = 0;

	*fixed = -1;
	if (!lay_line(rd, k, &how, &t, &st)) {
		return -1;
	}
	place_past(&rd->s->part[k], op, b, OF_GAP);
	d = (int)lround(t - align_at(&rd->s->part[k], how));
	if (align_axis(how) == pl->dir % 2) {
		*fixed = OF_GAP + (d * (pl->dir < 2 ? 1 : -1));
	} else if (align_axis(how)) {
		op->oy += d;
	} else {
		op->ox += d;
	}
	if (*fixed >= 0 && *fixed < 1) {
		tell_unaligned(rd, k, &rd->aligns[st], 0);
		*fixed = -1;
		return -1;
	}
	return (long)st;
}

// Whether the text of part k, on the side its statement says, keeps
// clear of the parts placed and their text, and stands nearer its own
// body than any other's (reads_as).
static int said_text_clear(struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];
	struct label_try lt = { q->side, -1 };

	if (q->dev->shape->flag) {
		return 1;
	}
	if (!label_clear(rd, q, &lt)) {
		return 0;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (i != k && rd->placed[i] &&
		    reads_as(rd, q, &rd->s->part[i])) {
			return 0;
		}
	}
	return 1;
}

// Whether part k, placed of a part or a group as its statement says,
// stands clear where it is (as clear_aligned if it keeps a line, st 0 or
// more, else as clear_unit), with room for its text on the side its
// statement says, its branches fit, and it keeps off the turns of the
// part's wires.
static int of_fits(struct reader *rd, size_t k, long st)
{
	const struct place *pl = &rd->places[k];
	const struct sch_part *q = &rd->s->part[k];

	return (st >= 0 ? clear_aligned(rd, k) : clear_unit(rd, k)) &&
	       (!q->said_side || said_text_clear(rd, k)) &&
	       branches_fit(rd, k) &&
	       (pl->group || exits_clear(rd, k, pl->part, pl->dir));
}

// Faults part q placed of another for want of room, naming the part
// hung across from its pin that last found none, if one did, and what
// its lead runs into.
static void no_room_of(struct reader *rd, const struct sch_part *q)
{
	const struct place *hp = NULL;
	const struct pinrec *a = NULL;

	if (rd->hang_part < 0) {
		fault(rd->faults, "%s: no room for %s", rd->where, q->name);
		return;
	}
	hp = &rd->places[rd->hang_part];
	a = &rd->pins[hp->pid[0]];
	if (rd->hang_by >= 0) {
		fault(rd->faults,
		      "%s: no room for %s: the lead of its pin %s out to "
		      "%s, hung %s from it, runs into %s",
		      rd->where, q->name, q->dev->shape->pin[a->pin].name,
		      rd->s->part[rd->hang_part].name, way_name[hp->dir],
		      rd->s->part[rd->hang_by].name);
	} else {
		fault(rd->faults,
		      "%s: no room for %s: %s, hung %s from its pin %s, "
		      "finds no place",
		      rd->where, q->name, rd->s->part[rd->hang_part].name,
		      way_name[hp->dir], q->dev->shape->pin[a->pin].name);
	}
}

enum { UNIT_GAP = 6 }; // How far past its first unit a unit looks.

// Marks in in part a and the parts placed against it, of it, beside it
// or from one of its pins, and so on from them, but part k and flags;
// returns 0 if one is placed between one of them and a part outside.
static int held_by(const struct reader *rd, size_t a, size_t k, char *in)
{
	int more = 1;

	in[a] = 1;
	while (more) {
		more = 0;
		for (size_t j = 0; j < rd->s->npart; j++) {
			const struct place *pl = &rd->places[j];
			long on[2] = { -1, -1 };

			if (in[j] || j == k || !rd->placed[j] ||
			    rd->s->part[j].dev->shape->flag) {
				continue;
			}
			if ((pl->kind == OF || pl->kind == BESIDE) &&
			    !pl->group) {
				on[0] = (long)pl->part;
				on[1] = on[0];
			} else if (pl->kind == FROM || pl->kind == BETWEEN) {
				on[0] = (long)rd->pins[pl->pid[0]].part;
				on[1] = pl->kind == BETWEEN ?
						(long)rd->pins[pl->pid[1]].part :
						on[0];
			}
			if (on[0] < 0 || (!in[on[0]] && !in[on[1]])) {
				continue;
			}
			if (!in[on[0]] || !in[on[1]]) {
				return 0;
			}
			in[j] = 1;
			more = 1;
		}
	}
	return 1;
}

// Moves the flags placed on the pins of part k, but grounds (mark), by
// dx, dy, and marks them placed, or not (on).
static void move_flags(struct reader *rd, size_t k, int dx, int dy, int on)
{
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		const struct pinrec *r = &rd->pins[rd->base[k] + p];
		struct sch_part *f = NULL;

		if (r->flagpart < 0 || grounds(rd, rd->base[k] + p) ||
		    (!on && !rd->placed[r->flagpart]) ||
		    (on && !rd->s->part[r->flagpart].placed)) {
			continue;
		}
		f = &rd->s->part[r->flagpart];
		f->x += dx;
		f->y += dy;
		rd->placed[r->flagpart] = on;
	}
}

// Moves the parts marked in in by dx, dy, their ground flags with them;
// returns whether all stand clear there of the parts that stay.
static int move_held(struct reader *rd, const char *in, int dx, int dy)
{
	int ok = 1;

	for (size_t j = 0; j < rd->s->npart; j++) {
		if (in[j]) {
			move_flags(rd, j, dx, dy, 0);
			rd->s->part[j].x += dx;
			rd->s->part[j].y += dy;
			mark(rd, j, 0);
		}
	}
	// Each stands clear of what stays; they keep clear of each other.
	for (size_t j = 0; ok && j < rd->s->npart; j++) {
		ok = !in[j] || clear_unit(rd, j);
	}
	for (size_t j = 0; j < rd->s->npart; j++) {
		if (in[j]) {
			mark(rd, j, 1);
			move_flags(rd, j, 0, 0, 1);
		}
	}
	return ok;
}

// Places unit k of a part, said of the part's first unit a, right past
// it if it stands clear there, or else moves a, with what is placed
// against it, on out the way a was placed, a unit at a time, till all
// stand clear, so the units keep together; returns whether it found
// them a place.  A unit lined up, or with a part placed between it and
// one that stays, is not moved.
static int fits_by_unit(struct reader *rd, size_t k, struct of_place *op,
			const double b0[4])
{
	const struct place *pl = &rd->places[k];
	struct sch_part *q = &rd->s->part[k];
	size_t a = pl->part;
	const struct sch_part *o = &rd->s->part[a];
	const struct place *apl = &rd->places[a];
	char *in = NULL;
	int dx = 0;
	int dy = 0;
	int n = 0;
	double b[4] = { b0[0], b0[1], b0[2], b0[3] };

	if (pl->group || q->first_unit != (long)a || a == k ||
	    (apl->kind != OF && apl->kind != FROM && apl->kind != BESIDE) ||
	    o->aligned >= 0) {
		return 0;
	}
	in = sch_alloc(rd->s->npart + 1);
	if (!held_by(rd, a, k, in)) {
		free(in);
		return 0;
	}
	dx = way_dx[apl->dir];
	dy = way_dy[apl->dir];
	for (n = 0; n <= FAR; n++) {
		if (n && !move_held(rd, in, dx, dy)) {
			continue;
		}
		sch_box(o, b);
		op->ox = o->x;
		op->oy = o->y;
		// Past it as near as it fits, its own flags and text between.
		for (int off = OF_GAP; off <= OF_GAP + UNIT_GAP; off++) {
			place_past(q, op, b, off);
			if (of_fits(rd, k, -1)) {
				free(in);
				return 1;
			}
		}
	}
	(void)move_held(rd, in, -dx * (n - 1), -dy * (n - 1));
	free(in);
	op->ox = o->x;
	op->oy = o->y;
	return 0;
}

static int place_of(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	double b[4];
	const struct sch_part *o = NULL;
	struct of_place op = { pl->dir, pl->group != NULL, 0, 0 };
	size_t pr[2] = { 0, 0 };
	int lined = turn_of(rd, k, pl->group ? -1 : (long)pl->part, pr);
	int fixed = -1; // How far past the part a line fixes, or -1.
	struct of_place op0;
	long st = -1;

	if (!lie_ok(rd, k)) {
		return 0;
	}
	rd->hang_part = -1;
	if (pl->group) {
		o = group_box(rd, pl, q, b);
		if (b[2] < b[0]) {
			fault(rd->faults, "%s: no part of %s is placed",
			      rd->where, pl->ref[0]);
			return 0;
		}
		op.group = o != NULL; // As seed_place has it.
	} else {
		o = &rd->s->part[pl->part];
		sch_box(o, b);
	}
	op.ox = o ? o->x : (int)((b[0] + b[2]) / 2);
	op.oy = o ? o->y : (int)((b[1] + b[3]) / 2);
	if (lined) {
		line_up(rd, k, pl->part, pr, &op);
	} else if (!pl->group) {
		centre_across(q, &op, b);
	}
	op0 = op;
	st = of_line(rd, k, &op, b, &fixed);
	if (st >= 0 && fixed >= 0) {
		place_past(q, &op, b, fixed);
		if (of_fits(rd, k, st)) {
			return 1;
		}
		// Told, it is placed as if no line were said.
		tell_unaligned(rd, k, &rd->aligns[st], 0);
		st = -1;
	}
	op = st >= 0 ? op : op0;
	if (st < 0 && fits_by_unit(rd, k, &op, b)) {
		return 1;
	}
	for (int off = OF_GAP;; off++) {
		if (off > FAR) {
			no_room_of(rd, q);
			return 0;
		}
		// Past the box, by how far the group reaches beyond its part.
		place_past(q, &op, b, off);
		if (of_fits(rd, k, st)) {
			return 1;
		}
	}
}

// The whole number at or over, and at or under, v.
static int up_int(double v)
{
	double c = ceil(v);

	return (int)c;
}

static int down_int(double v)
{
	double f = floor(v);

	return (int)f;
}

// Places a two-pin part k between two pins placed, lying along the line
// from one to the other and out the way said past all that stands
// between them; its joining pin faces the first, and joins it.
// The span of a part placed between two pins: the way out from the
// line, the way along it, and the reach of the pins along it; and the
// pins.
struct between {
	int dir;
	int along;
	double lo, hi;
	int x[2], y[2];
};

// The span of the part placed by pl between two pins.
static struct between between_span(const struct reader *rd,
				   const struct place *pl)
{
	struct between bt = { pl->dir, SCH_U, NAN, NAN, { 0, 0 }, { 0, 0 } };
	const int *x = bt.x;
	const int *y = bt.y;

	for (int i = 0; i < 2; i++) {
		struct sch_at pin_pos =
			sch_pin_at(&rd->s->part[rd->pins[pl->pid[i]].part],
				   rd->pins[pl->pid[i]].pin);

		bt.x[i] = pin_pos.x;
		bt.y[i] = pin_pos.y;
	}
	if (pl->dir == SCH_U || pl->dir == SCH_D) {
		bt.along = SCH_R;
		bt.lo = x[0] < x[1] ? x[0] : x[1];
		bt.hi = x[0] > x[1] ? x[0] : x[1];
	} else {
		bt.lo = y[0] < y[1] ? y[0] : y[1];
		bt.hi = y[0] > y[1] ? y[0] : y[1];
	}
	return bt;
}

// Moves *edge out the way dir to t, if t is further out.
static void further(int dir, double *edge, double t)
{
	if (dir == SCH_U || dir == SCH_R) {
		*edge = t > *edge ? t : *edge;
	} else {
		*edge = t < *edge ? t : *edge;
	}
}

// The side of the box e that faces the way dir.
static double box_side(int dir, const double e[4])
{
	switch (dir) {
	case SCH_U:
		return e[3];
	case SCH_D:
		return e[1];
	case SCH_R:
		return e[2];
	default:
		return e[0];
	}
}

// The farthest out of part o of the page pg, and its label, that lies
// across the span bt, past edge.
static double part_edge(const struct sch *pg, const struct sch_part *o,
			const struct between *bt, double edge)
{
	double b[4];
	double l[4];
	int has = 0;

	sch_box(o, b);
	has = label_box(pg, o, l);
	for (int pass = 0; pass < 1 + has; pass++) {
		const double *e = pass ? l : b;
		double s0 = bt->along == SCH_R ? e[0] : e[1];
		double s1 = bt->along == SCH_R ? e[2] : e[3];

		if (s1 >= bt->lo - 1 && s0 <= bt->hi + 1) {
			further(bt->dir, &edge, box_side(bt->dir, e));
		}
	}
	for (size_t p = 0; p < o->dev->shape->npin; p++) {
		struct sch_at pin_pos = sch_pin_at(o, p);
		double s = bt->along == SCH_R ? pin_pos.x : pin_pos.y;
		double t = bt->along == SCH_R ? pin_pos.y : pin_pos.x;

		if (s >= bt->lo - 1 && s <= bt->hi + 1) {
			further(bt->dir, &edge, t);
		}
	}
	return edge;
}

// The farthest out of what lies across the span bt, its labels too, as
// far as it stands in a row out from the line of the two pins: what
// stands out past a gap of BETWEEN_ROOM is another thing, which the part
// stays this side of, not one that stands between the pins.
static double span_edge(struct reader *rd, const struct between *bt)
{
	int out = bt->dir == SCH_U || bt->dir == SCH_R;
	int flat = bt->dir == SCH_R || bt->dir == SCH_L;
	struct between back = *bt;
	double edge = flat ? bt->x[0] : bt->y[0];

	back.dir = (bt->dir + 2) % 4;
	further(bt->dir, &edge, flat ? bt->x[1] : bt->y[1]);
	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < rd->s->npart; i++) {
			const struct sch_part *o = &rd->s->part[i];
			double far = edge;
			double near = out ? BIG : -BIG;

			if (!rd->placed[i]) {
				continue;
			}
			far = part_edge(rd->s, o, bt, edge);
			near = part_edge(rd->s, o, &back, near);
			if (far != edge &&
			    (out ? near <= edge + BETWEEN_ROOM :
				   near >= edge - BETWEEN_ROOM)) {
				edge = far;
				more = 1;
			}
		}
	}
	return edge;
}

static int place_between(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	int dir = pl->dir;
	int toward = 0;

	if (q->dev->shape->npin != 2) {
		fault(rd->faults, "%s: only a part of two pins goes between",
		      rd->where);
		return 0;
	}
	struct between bt = between_span(rd, pl);
	double edge = span_edge(rd, &bt);

	// The pin that joins the first pin faces the end the first is at.
	if (bt.along == SCH_R) {
		toward = bt.x[0] <= bt.x[1] ? SCH_L : SCH_R;
	} else {
		toward = bt.y[0] >= bt.y[1] ? SCH_U : SCH_D;
	}
	turn_pin(q, joining_pin(q, pl, -1), toward);
	if (!lie_ok(rd, k)) {
		return 0;
	}
	for (int off = 2;; off++) {
		int c = (int)((bt.lo + bt.hi) / 2);
		int e = 0;

		if (off > FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		e = dir == SCH_U || dir == SCH_R ? up_int(edge) + off :
						   down_int(edge) - off;
		q->x = bt.along == SCH_R ? c : e;
		q->y = bt.along == SCH_R ? e : c;
		if (clear_unit(rd, k)) {
			break;
		}
	}
	return 1;
}

// Places a two-pin part k across two lines, the leads of two pins
// placed that point along one axis: standing across them, its joining
// pin on the line of the first, its other on that of the second, on
// the stretch both leads run, at the first spot out along it that
// stands clear.  A part longer than the lines are apart is a fault; a
// shorter stands midway between them.
static int place_across(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct sch_at a = sch_pin_at(&rd->s->part[rd->pins[pl->pid[0]].part],
				     rd->pins[pl->pid[0]].pin);
	struct sch_at b = sch_pin_at(&rd->s->part[rd->pins[pl->pid[1]].part],
				     rd->pins[pl->pid[1]].pin);
	size_t e = joining_pin(q, pl, -1);
	int flat = a.dir % 2 == 0; // The lines run left and right.
	int la = flat ? a.y : a.x; // Where each line stands across,
	int lb = flat ? b.y : b.x;
	int sa = flat ? a.x : a.y; // and where its pin ends along.
	int sb = flat ? b.x : b.y;
	int dd = 0; // The way along the stretch is walked,
	int s0 = 0; // from here,
	int s1 = 0; // to here at most, if it ends.
	int ends = 0;
	struct sch_at pe;
	struct sch_at po;
	int span = 0;
	int off = 0;

	if (a.dir % 2 != b.dir % 2 || la == lb) {
		fault(rd->faults,
		      "%s: across takes two pins that point along two lines "
		      "side by side",
		      rd->where);
		return 0;
	}
	turn_pin(q, e,
		 flat ? (la > lb ? SCH_U : SCH_D) : (la > lb ? SCH_R : SCH_L));
	if (!lie_ok(rd, k)) {
		return 0;
	}
	q->x = q->y = 0;
	pe = sch_pin_at(q, e);
	po = sch_pin_at(q, 1 - e);
	span = abs(flat ? pe.y - po.y : pe.x - po.x);
	if (span > abs(la - lb)) {
		fault(rd->faults, "%s: %s is longer than the lines are apart",
		      rd->where, q->name);
		return 0;
	}
	// The stretch both leads run: on past both ends, or between two
	// that face each other.
	dd = a.dir < 2 ? 1 : -1;
	if (a.dir == b.dir) {
		s0 = dd > 0 ? (sa > sb ? sa : sb) : (sa < sb ? sa : sb);
	} else if ((sb - sa) * dd > 0) {
		s0 = sa;
		s1 = sb;
		ends = 1;
	} else {
		fault(rd->faults,
		      "%s: the lines of the pins %s goes across run apart",
		      rd->where, q->name);
		return 0;
	}
	for (off = FIRST;; off++) {
		int at = s0 + (dd * off);
		int mid = (la + lb - (flat ? pe.y + po.y : pe.x + po.x)) / 2;

		if (off > FAR || (ends && (s1 - at) * dd < FIRST)) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		// Pin e on the line of the first, or as near it as a part
		// midway between the lines stands.
		q->x = flat ? at - pe.x : mid;
		q->y = flat ? mid : at - pe.y;
		if (clear_unit(rd, k)) {
			q->across = 1;
			return 1;
		}
	}
}

// The right edge of what is placed, for a part placed against nothing.
static int right_edge(struct reader *rd)
{
	double x1 = -BIG;

	for (size_t i = 0; i < rd->s->npart; i++) {
		double b[4];

		if (rd->placed[i]) {
			sch_box(&rd->s->part[i], b);
			x1 = b[2] > x1 ? b[2] : x1;
		}
	}
	return up_int(x1);
}

// The unit of part i: the root of its tree.
static size_t unit_of(const struct reader *rd, size_t i)
{
	while (rd->unit[i] != i) {
		i = rd->unit[i];
	}
	return i;
}

// Joins the units of parts i and k.
static void join_units(struct reader *rd, size_t i, size_t k)
{
	rd->unit[unit_of(rd, i)] = unit_of(rd, k);
}

// The length of the group path of a part's name: up to its last dot.
static size_t group_len(const char *name)
{
	const char *dot = strrchr(name, '.');

	return dot ? (size_t)(dot - name) : 0;
}

// Whether the group of path g, n long, holds a part of its own.
static int holds_part(const struct reader *rd, const char *g, size_t n)
{
	for (size_t m = 0; m < rd->s->npart; m++) {
		const char *o = rd->s->part[m].name;

		if (!rd->dead[m] && !rd->s->part[m].dev->shape->flag &&
		    group_len(o) == n && !strncmp(o, g, n)) {
			return 1;
		}
	}
	return 0;
}

// The length of the path of the outermost group round the part named
// a that holds a part of its own (a group of groups alone is passed
// over, as if it were not there), or 0 for a part outside any group.
static size_t outer_group(const struct reader *rd, const char *a)
{
	size_t n = strcspn(a, ".");

	while (a[n] == '.') {
		n = n + 1 + strcspn(a + n + 1, ".");
		if (a[n] == '.' && holds_part(rd, a, n)) {
			return n;
		}
	}
	return 0;
}

// Whether the parts named a and b are in one group of the page: past
// the page's name and the groups that hold no part of their own, their
// paths start with the same group.
static int share_group(const struct reader *rd, const char *a, const char *b)
{
	size_t n = outer_group(rd, a);

	return n && n == outer_group(rd, b) && !strncmp(a, b, n);
}

// Whether the group of the part named outer is round that of the part
// named name: its path starts the other's.
static int group_round(const char *outer, const char *name)
{
	size_t n = group_len(outer);

	return n < group_len(name) && !strncmp(outer, name, n) &&
	       name[n] == '.';
}

// Joins part k to the unit of the part it is placed against, if it is
// placed from a pin, beside a part or between two pins, or of a part of
// a group round its own; any other of, and bottom, join nothing.
static void join_placed(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	if (pl->kind == OF && !pl->group &&
	    group_round(rd->s->part[pl->part].name, rd->s->part[k].name)) {
		join_units(rd, k, pl->part);
	}

	if (pl->kind == FROM || pl->kind == BETWEEN) {
		join_units(rd, k, rd->pins[pl->pid[0]].part);
	}
	if (pl->kind == BETWEEN) {
		join_units(rd, k, rd->pins[pl->pid[1]].part);
	}
	if (pl->kind == BESIDE) {
		join_units(rd, k, pl->part);
	}
}

// Whether a pin of part k is on a net not of class power that a pin of
// a part of unit u is on.
static int signal_in_unit(struct reader *rd, size_t k, size_t u)
{
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		size_t a = rd->base[k] + p;
		size_t r = root(rd, a);

		if (power_net(rd, a)) {
			continue;
		}
		for (size_t j = 0; j < rd->npins; j++) {
			size_t o = rd->pins[j].part;

			if (o != k && !rd->dead[o] &&
			    !rd->s->part[o].dev->shape->flag &&
			    unit_of(rd, o) == u && root(rd, j) == r) {
				return 1;
			}
		}
	}
	return 0;
}

// Joins each part placed of a part of another group, the two within
// one group of the page (share_group), to that part's unit if it shares
// a net not of class power with a part of that unit: groups nested in a
// group of parts that carry one another's signals are one block, as if
// their parts were its own.
// Returns whether it joined any.
static int join_signals(struct reader *rd)
{
	int any = 0;

	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		size_t u = 0;

		if (rd->dead[k] || pl->kind != OF || pl->group ||
		    rd->places[pl->part].kind == BOTTOM) {
			continue;
		}
		u = unit_of(rd, pl->part);
		if (u != unit_of(rd, k) &&
		    share_group(rd, rd->s->part[pl->part].name,
				rd->s->part[k].name) &&
		    signal_in_unit(rd, k, u)) {
			join_units(rd, k, pl->part);
			any = 1;
		}
	}
	return any;
}

// The part that part k hangs from: at the end of its places from a
// pin, beside a part or between pins (from the first), the first part
// placed otherwise or set apart; k itself if it is.
static size_t hung_from(const struct reader *rd, size_t k,
			const unsigned char *apart)
{
	for (size_t n = 0; n < rd->s->npart && !rd->dead[k]; n++) {
		const struct place *pl = &rd->places[k];

		if (apart[k]) {
			break;
		} else if (pl->kind == FROM || pl->kind == BETWEEN) {
			k = rd->pins[pl->pid[0]].part;
		} else if (pl->kind == BESIDE) {
			k = pl->part;
		} else {
			break;
		}
	}
	return k;
}

// Sorts the parts into units as units says, the parts that hang from a
// part apart set out of the unit of their group.
static void sort_units(struct reader *rd, const unsigned char *apart)
{
	size_t n = rd->s->npart;

	for (size_t i = 0; i < n; i++) {
		rd->unit[i] = i;
	}
	for (size_t k = 0; k < n; k++) {
		const char *name = rd->s->part[k].name;
		size_t len = apart[hung_from(rd, k, apart)] ? 0 :
							      group_len(name);

		if (rd->dead[k] || rd->s->part[k].dev->shape->flag) {
			continue;
		}
		join_placed(rd, k);
		for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
			long f = rd->pins[rd->base[k] + p].flagpart;

			if (f >= 0) {
				join_units(rd, (size_t)f, k);
			}
		}
		for (size_t m = 0; len && m < k; m++) {
			const char *other = rd->s->part[m].name;

			if (!rd->s->part[m].dev->shape->flag &&
			    !apart[hung_from(rd, m, apart)] &&
			    group_len(other) == len &&
			    !strncmp(name, other, len)) {
				join_units(rd, k, m);
				break;
			}
		}
	}
	while (join_signals(rd)) {
		// Each join may bring the signals for another.
	}
}

// Whether part k is placed from a pin of a part of another group, and
// a part of its own group comes before it in the source.
static int hung_out(const struct reader *rd, size_t k)
{
	const char *name = rd->s->part[k].name;
	size_t len = group_len(name);
	const char *other = NULL;

	if (rd->dead[k] || rd->s->part[k].dev->shape->flag ||
	    rd->places[k].kind != FROM) {
		return 0;
	}
	other = rd->s->part[rd->pins[rd->places[k].pid[0]].part].name;
	if (!len || (group_len(other) == len && !strncmp(name, other, len))) {
		return 0;
	}
	for (size_t m = 0; m < k; m++) {
		const char *o = rd->s->part[m].name;

		if (!rd->dead[m] && !rd->s->part[m].dev->shape->flag &&
		    rd->places[m].kind != BOTTOM && group_len(o) == len &&
		    !strncmp(name, o, len)) {
			return 1;
		}
	}
	return 0;
}

static int placed_out(const struct reader *rd, size_t k);

// Sorts the parts into units: the parts of one group, those placed
// against one another and the flags of their pins are one unit.  Of the
// parts of a unit placed of a part or a group of another, each after
// the first in the source is set apart: it and what hangs from it are
// a unit of their own.  So is a part placed from a pin of a part of
// another group, after the first part of its own: it and what hangs
// from it join the unit of that part alone.
static void units(struct reader *rd)
{
	size_t n = rd->s->npart;
	unsigned char *apart = sch_alloc(n + 1);
	unsigned char *out = sch_alloc(n + 1);

	rd->unit = sch_alloc((n + 1) * sizeof *rd->unit);
	for (size_t k = 0; k < n; k++) {
		apart[k] = (unsigned char)hung_out(rd, k);
	}
	for (int more = 1; more;) {
		more = 0;
		sort_units(rd, apart);
		memset(out, 0, n + 1);
		for (size_t k = 0; k < n; k++) {
			size_t u = unit_of(rd, k);

			if (rd->dead[k] || rd->s->part[k].dev->shape->flag ||
			    !placed_out(rd, k)) {
				continue;
			}
			if (out[u] && !apart[k]) {
				apart[k] = 1;
				more = 1;
			}
			out[u] = 1;
		}
	}
	free(apart);
	free(out);
}

// Whether part i stands in a unit of the drawing: placed, and not in
// the row at the bottom.
static int in_units(const struct reader *rd, size_t i)
{
	return rd->placed[i] && !rd->dead[i] && !rd->s->part[i].bottom;
}

// The unit part k, placed of a part or of a group, is placed of: its
// part's, or that of the first part of its group.
static size_t target_unit(const struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	if (!pl->group) {
		return unit_of(rd, pl->part);
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (!rd->dead[i] && rd->places[i].kind != BOTTOM &&
		    !rd->s->part[i].dev->shape->flag &&
		    !strncmp(rd->s->part[i].name, pl->group,
			     strlen(pl->group))) {
			return unit_of(rd, i);
		}
	}
	return unit_of(rd, k);
}

// Whether part k is placed of a part or a group of another unit: such
// a part starts the block of its unit, and the block is placed whole
// (place_block).
static int placed_out(const struct reader *rd, size_t k)
{
	return rd->places[k].kind == OF && target_unit(rd, k) != unit_of(rd, k);
}

// The order the placements wait in: branches and parallels first, then
// what continues a line, then parts placed next to others, parts placed
// between, and last parts placed against nothing.
static int rank(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	if (pl->kind == FROM) {
		int d = 0;
		const struct pinrec *a = &rd->pins[pl->pid[0]];

		{
			struct sch_at pin_pos =
				sch_pin_at(&rd->s->part[a->part], a->pin);
			d = pin_pos.dir;
		}
		return pl->dir == d ? 1 : 0;
	}
	switch (pl->kind) {
	case BESIDE:
		return 0;
	case OF:
		return 2;
	case BETWEEN:
		return pl->across ? 1 : 3;
	default:
		return 4;
	}
}

// Whether a part waits to be hung the way dir from a pin past pin pid,
// on its part.
static int waits_ahead(struct reader *rd, size_t pid, int dir)
{
	for (size_t m = 0; m < rd->s->npart; m++) {
		const struct place *pl = &rd->places[m];

		if (!rd->placed[m] && !rd->dead[m] && pl->kind == FROM &&
		    pl->dir == dir && ahead(rd, pid, pl->pid[0], dir)) {
			return 1;
		}
	}
	return 0;
}

static int ready(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	switch (pl->kind) {
	case FROM:
		// A branch waits for those hung its way from the pins past it.
		return !waits_ahead(rd, pl->pid[0], pl->dir) &&
		       rd->placed[rd->pins[pl->pid[0]].part];
	case OF:
		// One that starts its block waits on nothing; of a group of
		// its own block, on the parts the group has in the block.
		if (placed_out(rd, k)) {
			return 1;
		}
		for (size_t i = 0; pl->group && i < rd->s->npart; i++) {
			if (i != k && !rd->placed[i] && !rd->dead[i] &&
			    unit_of(rd, i) == unit_of(rd, k) &&
			    !strncmp(rd->s->part[i].name, pl->group,
				     strlen(pl->group))) {
				return 0;
			}
		}
		return pl->group || rd->placed[pl->part];
	case BESIDE:
		return rd->placed[pl->part];
	case BETWEEN:
		return rd->placed[rd->pins[pl->pid[0]].part] &&
		       rd->placed[rd->pins[pl->pid[1]].part];
	default:
		return 1;
	}
}

// The best ranked part of the block being laid out that is ready to
// place, of those placed between pins if between is set, else of the
// others; or -1.
static long best_ready(struct reader *rd, int between)
{
	long best = -1;

	for (size_t k = 0; k < rd->s->npart; k++) {
		if (rd->placed[k] || rd->dead[k] || rd->laid[k] ||
		    (rd->block >= 0 && unit_of(rd, k) != (size_t)rd->block) ||
		    rd->s->part[k].dev->shape->flag || !ready(rd, k) ||
		    rd->places[k].kind == BOTTOM ||
		    (rd->places[k].kind == BETWEEN && !rd->places[k].across) !=
			    between) {
			continue;
		}
		if (best < 0 || rank(rd, k) < rank(rd, (size_t)best)) {
			best = (long)k;
		}
	}
	return best;
}

// Places part k against nothing: at the first clear place right of all
// that is placed, flat or upright if it says so.  Returns 0 on a fault.
static int place_root(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	int any = 0;

	lay(rd, k);
	if (!lie_ok(rd, k)) {
		return 0;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		any = any || rd->placed[i];
	}
	q->x = any ? right_edge(rd) + ROOT_GAP : 0;
	q->y = 0;
	while (!clear_unit(rd, k)) {
		q->x++;
	}
	return 1;
}

// Places part k, placed of a part or a group of another unit, as the
// first part of its block: turned as place_of turns it, where the
// block's own places are counted from.  The block is moved to the part
// or the group once it is laid out (place_block).  A block has one
// such part: a second is a fault that names the first.
static int place_seed(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	long first = rd->seed[unit_of(rd, k)];
	size_t pr[2] = { 0, 0 };

	if (first >= 0) {
		fault(rd->faults,
		      "%s: the block of %s is placed already, by %s (line %d); "
		      "place %s of a part of its own block",
		      rd->where, q->name, rd->s->part[first].name,
		      rd->s->part[first].line, q->name);
		return 0;
	}
	(void)turn_of(rd, k, pl->group ? -1 : (long)pl->part, pr);
	q->x = q->y = 0;
	return lie_ok(rd, k);
}

// Places the parts that are ready, the best ranked first, but not
// those placed between pins unless between is set.  Returns whether it
// placed any.
static int place_ready(struct reader *rd, int between)
{
	int any = 0;

	for (;;) {
		long best = best_ready(rd, between);
		int ok = 1;

		if (best < 0) {
			return any;
		}
		// A part placed next to others, or across two lines, keeps
		// off their flags: those stand first, all their branches
		// being hung by now.
		if (rd->places[best].kind == OF ||
		    rd->places[best].kind == ROOT ||
		    (rd->places[best].kind == BETWEEN &&
		     rd->places[best].across)) {
			place_flags(rd);
		}
		at_line(rd, rd->places[best].line);
		switch (rd->places[best].kind) {
		case FROM:
			ok = place_from(rd, (size_t)best);
			if (ok) {
				tell_lead(rd, (size_t)best);
			}
			break;
		case BESIDE:
			ok = place_beside(rd, (size_t)best);
			break;
		case OF:
			ok = placed_out(rd, (size_t)best) ?
				     place_seed(rd, (size_t)best) :
				     place_of(rd, (size_t)best);
			break;
		case BETWEEN:
			ok = rd->places[best].across ?
				     place_across(rd, (size_t)best) :
				     place_between(rd, (size_t)best);
			break;
		default:
			ok = place_root(rd, (size_t)best);
			break;
		}
		if (ok) {
			size_t u = unit_of(rd, (size_t)best);

			commit(rd, (size_t)best);
			rd->seed[u] = rd->seed[u] < 0 ? best : rd->seed[u];
			any = 1;
		} else {
			rd->dead[best] =
				1; // Told, and left out of the drawing.
		}
	}
}

// Places the parts that are ready, those placed between pins once the
// rest and their flags stand; then, round after round, what hangs from
// a part placed between, till none is left ready.
static void place_rounds(struct reader *rd)
{
	do {
		place_ready(rd, 0);
		place_flags(rd);
	} while (place_ready(rd, 1));
}

// How far the wire out of pin i runs straight on its line to the pin
// of the next part: the part placed from it, or the pin its own part is
// placed from; 0 if neither.
static int wire_run(const struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	const struct place *pl = &rd->places[r->part];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);

	if (r->series) {
		return r->reach;
	}
	if (pl->kind != FROM) {
		return 0;
	}
	struct sch_at to = sch_pin_at(&rd->s->part[rd->pins[pl->pid[0]].part],
				      rd->pins[pl->pid[0]].pin);

	if ((way_dx[at.dir] * (to.y - at.y)) -
		    (way_dy[at.dir] * (to.x - at.x)) !=
	    0) {
		return 0;
	}
	return (way_dx[at.dir] * (to.x - at.x)) +
	       (way_dy[at.dir] * (to.y - at.y));
}

// Whether the text of flag f stands too near a line of the label of a
// part placed, centred on its side (sch_too_near).
static int flag_crowds(const struct reader *rd, const struct sch_part *f)
{
	double c[4];
	double at[2];
	int align = 0;

	if (!sch_flag_text(f, 0, sch_name_descent(f->text), c, at, &align)) {
		return 0;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		double t[SCH_LINES][4];
		int n = rd->placed[i] ?
				label_lines(rd->s, &rd->s->part[i], -1, t) :
				0;

		for (int l = 0; l < n; l++) {
			if (sch_too_near(t[l], c)) {
				return 1;
			}
		}
	}
	return 0;
}

// Stands the flag of pin i, whose way out is taken, aside: out along
// the wire of the pin a stub leaves it across, and the flag stands at
// its end, facing the wire.  The stub goes up from a wire that runs
// flat, right from one that stands, or the other way, and is as short
// as stands clear, a unit at the least.  It leaves the wire a unit out
// from the pin, or as much further, short of the wire's other end, as
// keeps its text off the labels of the parts.
static void stand_aside(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	struct sch_part *f = &rd->s->part[r->flagpart];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);
	int flat = at.dir == SCH_R || at.dir == SCH_L;
	const struct label_try lt = { -1, (long)r->part };
	int run = wire_run(rd, i);
	int first[3] = { 0, 0, -1 }; // The first clear spot: along, out, way.

	f->turn = 0;
	for (int along = 1; along < run || along == 1; along++) {
		for (int off = 1; off <= FAR; off++) {
			int found = 0;

			for (int t = 0; t < 2 && !found; t++) {
				int side = (flat ? SCH_U : SCH_R) + (2 * t);

				// Further along, only on the side found.
				if (first[2] >= 0 && side != first[2]) {
					continue;
				}

				f->rot = ((side + 2) % 4 -
					  f->dev->shape->pin[0].dir + 4) %
					 4;
				f->x = at.x + (way_dx[at.dir] * along) +
				       (way_dx[side] * off);
				f->y = at.y + (way_dy[at.dir] * along) +
				       (way_dy[side] * off);
				found = clear(rd, f, (long)r->part) &&
					label_clear(rd, f, &lt);
				if (found && !flag_crowds(rd, f)) {
					return;
				}
				if (found && first[2] < 0) {
					first[0] = along;
					first[1] = off;
					first[2] = side;
				}
			}
			if (found) {
				break;
			}
		}
	}
	if (first[2] >= 0) {
		f->rot = ((first[2] + 2) % 4 - f->dev->shape->pin[0].dir + 4) %
			 4;
		f->x = at.x + (way_dx[at.dir] * first[0]) +
		       (way_dx[first[2]] * first[1]);
		f->y = at.y + (way_dy[at.dir] * first[0]) +
		       (way_dy[first[2]] * first[1]);
	}
}

// Places the flag of pin i past the branches of its pin; aside, if its
// way out is taken.
// The device of flag device t drawn narrowed across its pin to keep
// within a unit, its pin's band: made once and kept with the library's
// devices; t itself if it draws other than lines or already keeps so.
static struct sch_device *narrow_flag(struct reader *rd, struct sch_device *t)
{
	const struct sch_shape *o = t->shape;
	struct sch_shape *sh = NULL;
	struct sch_device *d = NULL;
	double half = 0;
	double k = 0;

	for (size_t i = 0; i < o->ndraw; i++) {
		if (o->draw[i].kind == SCH_CIRCLE ||
		    o->draw[i].kind == SCH_DISK) {
			return t;
		}
		for (size_t j = 0; j < o->draw[i].n; j++) {
			half = fmax(half, fabs(o->draw[i].xy[2 * j]));
		}
	}
	if (half <= NARROW * SCH_GRID) {
		return t;
	}
	for (size_t i = 0; i < rd->lib->ndev; i++) {
		d = rd->lib->dev[i];
		if (d != t && d->shape->pin == o->pin) {
			return d;
		}
	}
	k = NARROW * SCH_GRID / half;
	sh = sch_alloc(sizeof *sh);
	*sh = *o;
	sh->draw = sch_alloc((o->ndraw + 1) * sizeof *sh->draw);
	for (size_t i = 0; i < o->ndraw; i++) {
		sh->draw[i] = o->draw[i];
		sh->draw[i].xy = sch_alloc((2 * o->draw[i].n + 1) *
					   sizeof *sh->draw[i].xy);
		for (size_t j = 0; j < o->draw[i].n; j++) {
			sh->draw[i].xy[2 * j] = o->draw[i].xy[2 * j] * k;
			sh->draw[i].xy[(2 * j) + 1] =
				o->draw[i].xy[(2 * j) + 1];
		}
	}
	sh->box[0] = fmax(sh->box[0], -NARROW);
	sh->box[2] = fmin(sh->box[2], NARROW);
	d = sch_alloc(sizeof *d);
	*d = *t;
	d->shape = sh;
	rd->lib->shape = (struct sch_shape **)grow((void *)rd->lib->shape,
						   rd->lib->nshape,
						   sizeof *rd->lib->shape);
	rd->lib->shape[rd->lib->nshape++] = sh;
	rd->lib->dev = (struct sch_device **)grow(
		(void *)rd->lib->dev, rd->lib->ndev, sizeof *rd->lib->dev);
	rd->lib->dev[rd->lib->ndev++] = d;
	return d;
}

// Whether the flag of pin i is a ground or a chassis that stands at
// the end of its own line in the column of its part's flags (grounds
// does not hang it), by a pin a unit to either side, pointing the same
// way, that has a flag too: it stands in the column as their T's do,
// narrowed to its pin's band (narrow_flag), not slid out along its line
// onto their text.
static int in_column(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	const struct sch_part *q = &rd->s->part[r->part];
	struct sch_at at = sch_pin_at(q, r->pin);
	int beside = 0;

	if (strcmp(r->flag->flag, "ground") != 0 &&
	    strcmp(r->flag->flag, "chassis") != 0) {
		return 0;
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		beside += o.dir == at.dir &&
			  abs(o.x - at.x) + abs(o.y - at.y) == 1 &&
			  rd->pins[rd->base[r->part] + p].flagpart >= 0;
	}
	return beside > 0;
}

static void place_flag(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	struct sch_part *f = &rd->s->part[r->flagpart];
	int d = sch_pin_at(&rd->s->part[r->part], r->pin).dir;

	if (taken(rd, i)) {
		stand_aside(rd, i);
	}
	if (in_column(rd, i)) {
		f->dev = narrow_flag(rd, f->dev);
		rd->pins[i].flag = f->dev->shape;
	}
	for (int off = column(rd, r->part, d); !taken(rd, i); off++) {
		put_flag(rd, i, off);
		if (clear(rd, f, (long)r->part) || off > r->reach + FAR ||
		    in_column(rd, i)) {
			break;
		}
	}
	rd->placed[r->flagpart] = 1;
	f->placed = 1;
}

// Places the supplies and the ports of the sheet on the parts placed so
// far: those aside once those in line stand, so they keep off their
// text.
static void place_flags(struct reader *rd)
{
	for (int aside = 0; aside < 2; aside++) {
		for (size_t i = 0; i < rd->npins; i++) {
			const struct pinrec *r = &rd->pins[i];

			if (r->flagpart >= 0 && !rd->placed[r->flagpart] &&
			    rd->placed[r->part] && taken(rd, i) == aside) {
				place_flag(rd, i);
			}
		}
	}
}

// Moves part k, and the flags of its pins, by (dx, dy).
static void move_unit(struct reader *rd, size_t k, int dx, int dy)
{
	rd->s->part[k].x += dx;
	rd->s->part[k].y += dy;
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->s->part[f].x += dx;
			rd->s->part[f].y += dy;
		}
	}
}

// Whether part k, placed and then moved, stands clear of the others,
// its flags too: as clear_unit, the part and its flags out of the
// placed while they are tried.
static int clear_moved(struct reader *rd, size_t k)
{
	int ok = 0;

	rd->placed[k] = 0;
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->placed[f] = 0;
		}
	}
	ok = clear_unit(rd, k);
	rd->placed[k] = 1;
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->placed[f] = 1;
		}
	}
	return ok;
}

// Lays each part and the parts beside it as an even row in parallel
// about the line the part was placed on: PAIR_GAP apart, the row's
// middle on the line, so no one of two stands on it; and joins their
// pins of a kind by wires, the bars, which the line meets in their
// middle.  If the row is not clear, it stays as it was placed.
// A row of parts in parallel: the parts, their number, and whether the
// row runs along x.
struct row {
	size_t *k;
	size_t n;
	int across;
};

// Sorts the row in the order its parts stand, from low to high across
// the line.
static void sort_row(const struct reader *rd, struct row *rw)
{
	size_t *row = rw->k;

	for (size_t i = 1; i < rw->n; i++) {
		for (size_t j = i; j > 0; j--) {
			const struct sch_part *p = &rd->s->part[row[j - 1]];
			const struct sch_part *q = &rd->s->part[row[j]];
			size_t t = row[j - 1];

			if ((rw->across ? q->x - p->x : q->y - p->y) >= 0) {
				break;
			}
			row[j - 1] = row[j];
			row[j] = t;
		}
	}
}

// Moves the parts of the row to stand PAIR_GAP apart about line, and
// back if they are not clear there; returns whether they are.
static int lay_row(struct reader *rd, const struct row *rw, int line)
{
	size_t n = rw->n;
	int *was = sch_alloc(2 * n * sizeof *was);
	int ok = 1;

	for (size_t i = 0; i < n; i++) {
		const struct sch_part *q = &rd->s->part[rw->k[i]];
		int to = line + ((2 * (int)i - (int)(n - 1)) * PAIR_GAP / 2);
		int d = to - (rw->across ? q->x : q->y);

		was[2 * i] = q->x;
		was[(2 * i) + 1] = q->y;
		move_unit(rd, rw->k[i], rw->across ? d : 0, rw->across ? 0 : d);
	}
	for (size_t i = 0; i < n && ok; i++) {
		ok = clear_moved(rd, rw->k[i]);
	}
	for (size_t i = 0; i < n && !ok; i++) {
		const struct sch_part *q = &rd->s->part[rw->k[i]];

		move_unit(rd, rw->k[i], was[2 * i] - q->x,
			  was[(2 * i) + 1] - q->y);
	}
	free(was);
	return ok;
}

// Joins the pins of a kind of the parts of the row, of the pins of part
// b, by the bars.
static void bar_hints(struct reader *rd, size_t b, const struct row *rw)
{
	for (size_t i = 0; i + 1 < rw->n; i++) {
		for (size_t p = 0; p < rd->s->part[b].dev->shape->npin; p++) {
			struct sch_hint h = { { rw->k[i], rw->k[i + 1] },
					      { p, p },
					      -1,
					      0,
					      0,
					      0 };

			rd->s->hint = grow(rd->s->hint, rd->s->nhint,
					   sizeof *rd->s->hint);
			rd->s->hint[rd->s->nhint++] = h;
		}
	}
}

static void center_besides(struct reader *rd)
{
	size_t *row = sch_alloc((rd->s->npart + 1) * sizeof *row);

	for (size_t b = 0; b < rd->s->npart; b++) {
		struct row rw = { row, 1, 0 };
		int line = 0;

		row[0] = b;
		for (size_t k = 0; rd->placed[b] && k < rd->s->npart; k++) {
			if (rd->placed[k] && rd->places[k].kind == BESIDE &&
			    rd->places[k].part == b) {
				row[rw.n++] = k;
			}
		}
		if (rw.n < 2) {
			continue;
		}
		// Across the line: along x if the twin stands beside it so.
		rw.across = rd->s->part[row[1]].x != rd->s->part[b].x;
		sort_row(rd, &rw);
		line = rw.across ? rd->s->part[b].x : rd->s->part[b].y;
		if (lay_row(rd, &rw, line)) {
			bar_hints(rd, b, &rw);
			if (rd->lib->verbose) {
				trace(rd, b,
				      "its parts in parallel about its line",
				      0);
			}
		}
	}
	free(row);
}

// The lower left corner of all that is placed, labels too, and of the
// origin, into c.
static void lower_left(struct reader *rd, double c[2])
{
	c[0] = 0;
	c[1] = 0;
	for (size_t i = 0; i < rd->s->npart; i++) {
		double b[4];

		if (!rd->placed[i]) {
			continue;
		}
		sch_box(&rd->s->part[i], b);
		c[0] = fmin(c[0], b[0]);
		c[1] = fmin(c[1], b[1]);
		if (label_box(rd->s, &rd->s->part[i], b)) {
			c[0] = fmin(c[0], b[0]);
			c[1] = fmin(c[1], b[1]);
		}
	}
}

// Whether part k is joined by its flags alone: each pin of it in use
// has a flag.
static int only_flags(const struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = rd->base[k]; p < rd->base[k] + q->dev->shape->npin;
	     p++) {
		if (rd->pins[p].used && rd->pins[p].flagpart < 0) {
			return 0;
		}
	}
	return 1;
}

// Whether part i is of the row at the bottom by its statement: placed
// there, or from, beside or between pins of a part that is.
static int row_part(const struct reader *rd, size_t i)
{
	for (size_t n = 0; n <= rd->s->npart; n++) {
		const struct place *pl = &rd->places[i];

		if (pl->kind == BOTTOM) {
			return 1;
		}
		if (pl->kind == FROM || pl->kind == BETWEEN) {
			i = rd->pins[pl->pid[0]].part;
		} else if (pl->kind == BESIDE) {
			i = pl->part;
		} else {
			return 0;
		}
	}
	return 0;
}

// Whether part k of the row at the bottom is joined to the drawing by
// its flags alone: no statement joins a pin of it to a pin of a part
// out of the row.  If not, it is told and left out.
static int flags_alone(struct reader *rd, size_t k)
{
	size_t np = rd->s->part[k].dev->shape->npin;

	for (size_t n = 0; n < np * rd->npins; n++) {
		size_t p = rd->base[k] + (n / rd->npins);
		size_t j = n % rd->npins;
		size_t o = rd->pins[j].part;

		if (set_of(rd, j) != set_of(rd, p) ||
		    rd->s->part[o].dev->shape->flag || row_part(rd, o)) {
			continue;
		}
		at_line(rd, rd->places[k].line);
		fault(rd->faults,
		      "%s: the row at the bottom is joined to the drawing by "
		      "its flags alone, and %s is wired to %s",
		      rd->where, rd->s->part[k].name, rd->s->part[o].name);
		rd->dead[k] = 1;
		return 0;
	}
	return 1;
}

// Ties each part joined by its flags alone and placed of a part to that
// part, for the drawing: no wire holds it to the part's block, and the
// spread of the blocks would leave it behind.
static void tie_flag_parts(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];

		if (rd->laid[k] && pl->kind == OF && !pl->group &&
		    !rd->s->part[k].dev->shape->flag && only_flags(rd, k)) {
			rd->s->part[k].tie = (long)pl->part;
		}
	}
}

// Numbers unit each part placed since was, and marks it placed in was.
static void number_row(struct reader *rd, int *was, int unit)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (rd->placed[i] && !was[i]) {
			rd->s->part[i].bottom = unit;
			was[i] = 1;
		}
	}
}

static int parts_apart(const struct reader *rd, size_t i, size_t k,
		       double room);
static int leads_apart(const struct reader *rd, size_t i, size_t k);

// Whether the parts placed of the unit of the row being laid (placed
// and not in was) stand clear of those of the row before it (in hid):
// bodies, labels and leads.
static int row_clear(const struct reader *rd, const int *was,
		     const unsigned char *hid)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (!rd->placed[i] || was[i]) {
			continue;
		}
		for (size_t k = 0; k < rd->s->npart; k++) {
			if (hid[k] && (!parts_apart(rd, i, k, 0) ||
				       !parts_apart(rd, k, i, 0) ||
				       !leads_apart(rd, i, k) ||
				       !leads_apart(rd, k, i))) {
				return 0;
			}
		}
	}
	return 1;
}

// Places the parts said to be at the bottom in one row, in the order of
// the source, from the left of all there is and BOTTOM_GAP under it; the
// drawer moves the row to the foot of the sheet.  The parts placed from,
// beside or between the pins of one are placed right after it, as they
// are in a block, and are of the row with their flags: laid with the
// row before out of the way, then moved right, all together, until
// clear of it.  The row is joined to the drawing by its
// flags alone.  Each part of the row is numbered by the part placed
// bottom it came with, from 1.
static void place_bottom(struct reader *rd)
{
	size_t n = rd->s->npart;
	int *was = sch_alloc((n + 1) * sizeof *was);
	double c[2];
	int unit = 0;

	unsigned char *hid = sch_alloc(n + 1);

	memcpy(was, rd->placed, n * sizeof *was);
	lower_left(rd, c);
	for (size_t k = 0; k < n; k++) {
		if (!rd->s->part[k].dev->shape->flag && !rd->dead[k] &&
		    row_part(rd, k)) {
			(void)flags_alone(rd, k);
		}
	}
	for (size_t k = 0; k < n; k++) {
		struct sch_part *q = &rd->s->part[k];

		if (rd->places[k].kind != BOTTOM || rd->dead[k]) {
			continue;
		}
		at_line(rd, rd->places[k].line);
		lay(rd, k);
		if (!lie_ok(rd, k)) {
			rd->dead[k] = 1;
			continue;
		}
		// The unit is laid with the row before it out of the way,
		// then moved right, what hangs from it too, until clear of it.
		for (size_t i = 0; i < n; i++) {
			hid[i] = rd->placed[i] && rd->s->part[i].bottom;
			if (hid[i]) {
				rd->placed[i] = 0;
				rd->s->part[i].placed = 0;
			}
		}
		q->x = down_int(c[0]);
		q->y = down_int(c[1]) - BOTTOM_GAP;
		while (!clear_unit(rd, k)) {
			q->x++;
		}
		commit(rd, k);
		place_rounds(rd);
		for (size_t i = 0; i < n; i++) {
			if (hid[i]) {
				rd->placed[i] = 1;
				rd->s->part[i].placed = 1;
			}
		}
		for (int dx = 0; dx < FAR && !row_clear(rd, was, hid); dx++) {
			for (size_t i = 0; i < n; i++) {
				if (rd->placed[i] && !was[i]) {
					rd->s->part[i].x++;
				}
			}
		}
		c[0] = q->x;
		number_row(rd, was, ++unit);
	}
	place_flags(rd);
	number_row(rd, was, unit ? unit : 1);
	free(was);
	free(hid);
}

// Whether the box a, room out, meets the box of part o or its label
// (the text of a flag).
static int meets_room(const struct reader *rd, const double a[4],
		      const struct sch_part *o, double room)
{
	const double r[4] = { a[0] - room, a[1] - room, a[2] + room,
			      a[3] + room };
	double b[4];
	double lb[4];

	padded_box(o, CLEAR_PAD, b);
	return overlap(r, b) || (label_box(rd->s, o, lb) && overlap(r, lb));
}

// Whether parts i and k keep the room: the box of i and its label (or
// its flag's text), room out, meet neither the box of k nor its label.
static int parts_apart(const struct reader *rd, size_t i, size_t k, double room)
{
	const struct sch_part *q = &rd->s->part[i];
	const struct sch_part *o = &rd->s->part[k];
	double a[4];

	padded_box(q, q->dev->shape->flag ? 0 : CLEAR_PAD, a);
	if (meets_room(rd, a, o, room)) {
		return 0;
	}
	return !label_box(rd->s, q, a) || !meets_room(rd, a, o, room);
}

// Whether the leads of part i keep clear of part k: no pin of the one
// on a pin of the other, in its body or its label, or on the point just
// out from a pin, as clear has it of a part being placed.
static int leads_apart(const struct reader *rd, size_t i, size_t k)
{
	const struct sch_part *q = &rd->s->part[i];
	const struct sch_part *o = &rd->s->part[k];
	struct clear_boxes cb;

	padded_box(q, q->dev->shape->flag || rd->tight ? 0 : CLEAR_PAD, cb.a);
	padded_box(o, CLEAR_PAD, cb.b);
	cb.has_lb = label_box(rd->s, o, cb.lb);
	for (size_t p = 0; p < o->dev->shape->npin; p++) {
		if (!pins_clear(q, sch_pin_at(o, p), &cb)) {
			return 0;
		}
	}
	return 1;
}

// Whether the block of unit u stands clear of the blocks placed before
// it, the parts of other units that stand: its bodies, labels and leads
// off theirs, and by the room of units from unit t, the one it was
// placed of, or -1.  If not, the part it meets comes back in *met.
static int block_clear(const struct reader *rd, size_t u, long t, size_t *met)
{
	size_t n = rd->s->npart;

	for (size_t i = 0; i < n; i++) {
		if (!in_units(rd, i) || unit_of(rd, i) != u) {
			continue;
		}
		for (size_t k = 0; k < n; k++) {
			size_t o = unit_of(rd, k);

			if (in_units(rd, k) && o != u &&
			    (!parts_apart(rd, i, k,
					  (long)o == t ? UNIT_ROOM : 0) ||
			     !leads_apart(rd, i, k))) {
				*met = k;
				return 0;
			}
		}
	}
	// The rooms of the titles: the block's parts off those of other
	// groups, and the parts that stand off those of its own.
	for (size_t i = 0; i < n; i++) {
		double b[4];
		long w = -1;

		if (!in_units(rd, i) || rd->s->part[i].dev->shape->flag) {
			continue;
		}
		sch_box(&rd->s->part[i], b);
		w = on_title(rd, &rd->s->part[i], b);
		if (w >= 0 &&
		    (unit_of(rd, i) == u) != (unit_of(rd, (size_t)w) == u)) {
			*met = unit_of(rd, i) == u ? (size_t)w : i;
			return 0;
		}
	}
	return 1;
}

// Moves the parts of unit u, their flags with them, by dx, dy.
static void shift_unit(struct reader *rd, size_t u, int dx, int dy)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (in_units(rd, i) && unit_of(rd, i) == u) {
			rd->s->part[i].x += dx;
			rd->s->part[i].y += dy;
		}
	}
}

// Shows the parts laid out of unit u, or hides them (on 0): a hidden
// part is as one not placed, in the way of nothing.
static void show_unit(struct reader *rd, size_t u, int on)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (rd->laid[i] && unit_of(rd, i) == u) {
			rd->placed[i] = on;
			rd->s->part[i].placed = on;
		}
	}
}

// Whether part k is placed of a group, or of a part of a group, that k
// is not in: its block keeps the room of units from that one.
static int placed_apart(const struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const char *name = rd->s->part[k].name;
	const char *other = NULL;
	size_t len = 0;

	if (pl->kind != OF || !in_units(rd, k)) {
		return 0;
	}
	if (pl->group) {
		return strncmp(name, pl->group, strlen(pl->group)) != 0;
	}
	other = rd->s->part[pl->part].name;
	len = group_len(other);
	return unit_of(rd, k) != unit_of(rd, pl->part) &&
	       (group_len(name) != len || strncmp(name, other, len) != 0);
}

// The box of the bodies of the parts of unit u, into b.
static void unit_box(const struct reader *rd, size_t u, double b[4])
{
	b[0] = b[1] = EMPTY_BOX;
	b[2] = b[3] = -EMPTY_BOX;
	for (size_t i = 0; i < rd->s->npart; i++) {
		double c[4];

		if (!in_units(rd, i) || rd->s->part[i].dev->shape->flag ||
		    unit_of(rd, i) != u) {
			continue;
		}
		sch_box(&rd->s->part[i], c);
		grow_box(b, c);
	}
}

// Ties the parts of the unit of part k, placed of a part, to that part
// for the drawing, which keeps them together; and, if k shares no net
// with the part, so that no pin of the one is lined up with a pin of
// the other, moves the unit so the box of its bodies stands centered
// on the part across the way.
static void center_on(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	int a = pl->dir % 2 ? 0 : 1; // The axis across: x for up or down.
	size_t pr[2] = { 0, 0 };
	double b[4];
	double o[4];

	unit_box(rd, unit_of(rd, k), b);
	sch_box(&rd->s->part[pl->part], o);
	if (b[2] < b[0]) {
		return;
	}
	if (!of_pins(rd, k, (long)pl->part, pr)) {
		int sh = (int)lround(((o[a] + o[a + 2]) - (b[a] + b[a + 2])) /
				     2);

		shift_unit(rd, unit_of(rd, k), a ? 0 : sh, a ? sh : 0);
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (in_units(rd, i) && unit_of(rd, i) == unit_of(rd, k)) {
			rd->s->part[i].tie = (long)pl->part;
		}
	}
}

// Where part k, which starts its block, stands by its statement next
// to the part or the group it is placed of, into at: as place_of has
// it, OF_GAP past the box.  Returns 0, with a fault, if the group has
// no part placed.
static int seed_place(struct reader *rd, size_t k, int at[2])
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	const struct sch_part *o = NULL;
	struct of_place op = { pl->dir, pl->group != NULL, 0, 0 };
	const int was[2] = { q->x, q->y };
	size_t pr[2] = { 0, 0 };
	double b[4];

	if (pl->group) {
		o = group_box(rd, pl, q, b);
		if (b[2] < b[0]) {
			fault(rd->faults, "%s: no part of %s is placed",
			      rd->where, pl->ref[0]);
			return 0;
		}
		// With no part of its name there, it stands past the box
		// as past a part's, not as a copy of the group would.
		op.group = o != NULL;
	} else {
		o = &rd->s->part[pl->part];
		sch_box(o, b);
	}
	op.ox = o ? o->x : (int)((b[0] + b[2]) / 2);
	op.oy = o ? o->y : (int)((b[1] + b[3]) / 2);
	if (!pl->group && of_pins(rd, k, (long)pl->part, pr)) {
		line_up(rd, k, pl->part, pr, &op);
	} else if (!pl->group) {
		centre_across(q, &op, b);
	}
	place_past(q, &op, b, OF_GAP);
	at[0] = q->x;
	at[1] = q->y;
	q->x = was[0];
	q->y = was[1];
	return 1;
}

// Whether part m, placed between two pins, slides d across the line
// of an align statement on axis ax out its own way, with what hangs
// from it, and stands clear there; if not, it stays.
static int between_out(struct reader *rd, long m, int ax, int d)
{
	const struct place *pl = &rd->places[m];
	int dx = ax ? 0 : d;
	int dy = ax ? d : 0;
	char *in = NULL;
	int ok = 0;

	if (pl->kind != BETWEEN || pl->across ||
	    (way_dx[pl->dir] * dx) + (way_dy[pl->dir] * dy) <= 0) {
		return 0;
	}
	in = sch_alloc(rd->s->npart + 1);
	if (held_by(rd, (size_t)m, (size_t)m, in)) {
		ok = move_held(rd, in, dx, dy);
		if (!ok) {
			(void)move_held(rd, in, -dx, -dy);
		}
	}
	free(in);
	return ok;
}

// Moves unit u so that part m stands on the line of part r as align
// statement a says, unless held already holds the block on that axis
// and the line does not hold, a fault: but a part placed between two
// pins slides out its way onto the line, if it stands clear there
// (between_out).  Marks m lined up with r.
static void pair_line(struct reader *rd, size_t u, const struct align_st *a,
		      long m, long r, int *held)
{
	int ax = align_axis(a->how);
	int d = (int)lround(align_at(&rd->s->part[r], a->how) -
			    align_at(&rd->s->part[m], a->how));

	if (d && held[ax] && between_out(rd, m, ax, d)) {
		d = 0;
	}
	if (d && held[ax]) {
		at_line(rd, a->line);
		fault(rd->faults,
		      "%s: %s cannot stand on the line of %s as well as on "
		      "the lines said before",
		      rd->where, rd->s->part[m].name, rd->s->part[r].name);
		return;
	}
	if (d) {
		shift_unit(rd, u, ax ? 0 : d, ax ? d : 0);
	}
	held[ax] = 1;
	rd->s->part[m].aligned = r;
	rd->s->part[m].align_to[ax] = r;
}

// Whether pin pid, as align statement a names it, points along the
// line, and part k has a pin on its net: if so, how far part k must
// move across the line for the first such pin to stand level with
// pid, into *d.
static int level_pin(struct reader *rd, const struct align_st *a, size_t pid,
		     size_t k, int *d)
{
	const struct pinrec *r = &rd->pins[pid];
	struct sch_at p = sch_pin_at(&rd->s->part[r->part], r->pin);
	const struct sch_part *q = &rd->s->part[k];
	int ax = align_axis(a->how);

	for (size_t e = 0; p.dir % 2 != ax && e < q->dev->shape->npin; e++) {
		if (root(rd, rd->base[k] + e) == root(rd, pid)) {
			struct sch_at o = sch_pin_at(q, e);

			*d = ax ? p.y - o.y : p.x - o.x;
			return 1;
		}
	}
	return 0;
}

// Moves unit u so that a part's pin stands level with a pin as align
// statement a says (level_pin), d across the line, unless held holds
// the block on that axis already and it is not there, a fault.
static void pin_level(struct reader *rd, size_t u, const struct align_st *a,
		      int d, int *held)
{
	int ax = align_axis(a->how);

	if (d && held[ax]) {
		at_line(rd, a->line);
		fault(rd->faults,
		      "%s: the block cannot stand level with the pin as "
		      "well as on the lines said before",
		      rd->where);
		return;
	}
	if (d) {
		shift_unit(rd, u, ax ? 0 : d, ax ? d : 0);
	}
	held[ax] = 1;
}

// Whether a part marked in in is lined up on axis ax by an align
// statement with a part that stands, marked in no in and of no unit u.
static int lined_out(const struct reader *rd, const char *in, size_t u, int ax)
{
	for (size_t i = 0; i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int x = 0;
		     a->way < 0 && align_axis(a->how) == ax && x < a->n * a->n;
		     x++) {
			long p = a->part[x / a->n];
			long o = a->part[x % a->n];

			if (p >= 0 && o >= 0 && in[p] && !in[o] &&
			    rd->placed[o] && unit_of(rd, (size_t)o) != u) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether part r, of a block that stands, placed of a part of its own
// block, slides d across the line of an align statement on axis ax out
// its own way, with what is placed of it or hangs from it, onto the
// line of a part of unit u, and stands clear there, none of them lined
// up on that axis with a part that stays (lined_out); if not, it stays.
static int of_out(struct reader *rd, size_t u, long r, int ax, int d)
{
	const struct place *pl = &rd->places[r];
	int dx = ax ? 0 : d;
	int dy = ax ? d : 0;
	char *in = NULL;
	int ok = 0;

	if (pl->kind != OF || pl->group ||
	    unit_of(rd, pl->part) != unit_of(rd, (size_t)r) ||
	    (way_dx[pl->dir] * dx) + (way_dy[pl->dir] * dy) <= 0) {
		return 0;
	}
	in = sch_alloc(rd->s->npart + 1);
	if (held_by(rd, (size_t)r, (size_t)r, in) &&
	    !lined_out(rd, in, u, ax)) {
		ok = move_held(rd, in, dx, dy);
		if (!ok) {
			(void)move_held(rd, in, -dx, -dy);
		}
	}
	free(in);
	return ok;
}

// Takes the parts of other blocks that align statements line up on
// axis ax with parts of unit u, which has moved off their lines, onto
// those lines (of_out); returns whether all the lines on that axis
// then hold.  If not, the parts that slid go back.
static int slide_lines(struct reader *rd, size_t u, int ax)
{
	long *moved = NULL;
	size_t n = 0;
	int ok = 1;

	for (size_t i = 0; ok && i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int x = 0; ok && a->way < 0 && x < a->n * a->n; x++) {
			long m = a->part[x / a->n];
			long r = a->part[x % a->n];
			long p = a->pin[x % a->n];
			size_t o = p >= 0 ? rd->pins[p].part : 0;
			int d = 0;

			if (m < 0 || unit_of(rd, (size_t)m) != u) {
				continue;
			}
			if (p >= 0 && unit_of(rd, o) != u && rd->placed[o] &&
			    level_pin(rd, a, (size_t)p, (size_t)m, &d) &&
			    align_axis(a->how) == ax && d) {
				ok = 0;
			}
			if (r < 0 || unit_of(rd, (size_t)r) == u ||
			    !rd->placed[r] || align_axis(a->how) != ax) {
				continue;
			}
			d = (int)lround(align_at(&rd->s->part[m], a->how) -
					align_at(&rd->s->part[r], a->how));
			if (d && !of_out(rd, u, r, ax, d)) {
				ok = 0;
			} else if (d) {
				moved = grow(moved, n, 2 * sizeof *moved);
				moved[2 * n] = r;
				moved[(2 * n) + 1] = d;
				n++;
			}
		}
	}
	while (!ok && n-- > 0) {
		char *in = sch_alloc(rd->s->npart + 1);
		int d = (int)moved[(2 * n) + 1];

		(void)held_by(rd, (size_t)moved[2 * n], (size_t)moved[2 * n],
			      in);
		(void)move_held(rd, in, ax ? 0 : -d, ax ? -d : 0);
		free(in);
	}
	free(moved);
	return ok;
}

// Moves unit u, laid out and about to be placed, so that each part of it
// an align statement names stands on the line of a part named with it
// that stands (pair_line), or has its pin on the net of a pin named
// with it, of a part that stands, level with that pin, or the pin of
// u level with the pin of the part (pin_level); held tells the axes the
// lines then hold the block on: held[0] across (x), held[1] up (y).
static void block_line(struct reader *rd, size_t u, int held[2])
{
	held[0] = held[1] = 0;
	for (size_t i = 0; i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int x = 0; a->way < 0 && x < a->n * a->n; x++) {
			long m = a->part[x / a->n];
			long r = a->part[x % a->n];
			long p = a->pin[x % a->n];
			size_t o = p >= 0 ? rd->pins[p].part : 0;
			int d = 0;

			if (m >= 0 && r >= 0 && unit_of(rd, (size_t)m) == u &&
			    unit_of(rd, (size_t)r) != u && rd->placed[r]) {
				pair_line(rd, u, a, m, r, held);
			}
			if (m < 0 || p < 0 ||
			    unit_of(rd, (size_t)m) == unit_of(rd, o) ||
			    !level_pin(rd, a, (size_t)p, (size_t)m, &d)) {
				continue;
			}
			if (unit_of(rd, (size_t)m) == u && rd->placed[o]) {
				pin_level(rd, u, a, d, held);
			} else if (unit_of(rd, o) == u && rd->placed[m]) {
				pin_level(rd, u, a, -d, held);
			}
		}
	}
}

// Whether the block of unit u, placed the way dir of the pin at b of a
// part, a wire from which turns to it, keeps out past the line of the
// pin, a unit beyond it, where it reaches past the pin's end: off the
// wires of the pins beside it, which run out that way.
static int past_pin(const struct reader *rd, size_t u, struct sch_at b, int dir)
{
	int ax = b.dir % 2 == 0; // The pin points across x.
	int sg = b.dir < 2 ? 1 : -1; // Its way, along its axis.
	int dg = dir < 2 ? 1 : -1;
	double l = ax ? b.x : b.y;
	double m = (ax ? b.y : b.x) + dg;

	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *q = &rd->s->part[i];
		double c[4];

		if (!in_units(rd, i) || unit_of(rd, i) != u) {
			continue;
		}
		for (int pass = 0; pass < 2; pass++) {
			double far = NAN;
			double back = NAN;

			if (pass == 0) {
				padded_box(q,
					   q->dev->shape->flag ? 0 : CLEAR_PAD,
					   c);
			} else if (!label_box(rd->s, q, c)) {
				break;
			}
			far = sg > 0 ? c[ax ? 2 : 3] : c[ax ? 0 : 1];
			back = dg > 0 ? c[ax ? 1 : 0] : c[ax ? 3 : 2];
			if ((far - l) * sg > 0 && (back - m) * dg < 0) {
				return 0;
			}
		}
	}
	return 1;
}

// The part flag part f stands on, or f itself if it is no flag.
static size_t flag_owner(const struct reader *rd, long f)
{
	for (size_t i = 0; i < rd->npins; i++) {
		if (rd->pins[i].flagpart == f &&
		    !rd->s->part[rd->pins[i].part].dev->shape->flag) {
			return rd->pins[i].part;
		}
	}
	return (size_t)f;
}

// Stands the block of unit u, placed in the corner of the room of the
// sheet at the top on side dir, above all that stands, ROOT_GAP over
// it, its side flush with that side of all; the drawing moves it into
// the corner.
static void corner_start(struct reader *rd, size_t u, int dir)
{
	double a[4] = { EMPTY_BOX, EMPTY_BOX, -EMPTY_BOX, -EMPTY_BOX };
	double b[4] = { EMPTY_BOX, EMPTY_BOX, -EMPTY_BOX, -EMPTY_BOX };

	for (size_t i = 0; i < rd->s->npart; i++) {
		double c[4];

		if (!in_units(rd, i)) {
			continue;
		}
		sch_box(&rd->s->part[i], c);
		grow_box(unit_of(rd, i) == u ? b : a, c);
		if (label_box(rd->s, &rd->s->part[i], c)) {
			grow_box(unit_of(rd, i) == u ? b : a, c);
		}
	}
	if (a[2] < a[0] || b[2] < b[0]) {
		return;
	}
	shift_unit(rd, u,
		   dir == SCH_R ? down_int(a[2] - b[2]) : up_int(a[0] - b[0]),
		   up_int(a[3] - b[1]) + ROOT_GAP);
}

// Marks the block part k started, if its statement places it in a
// corner of the room of the sheet, for the drawing to move there: it is
// joined to the drawing by its flags alone, or it is a fault, naming
// what is wired to it, and the block stays.  Top WAY said of another
// part of the block is a fault: the first part of a block places it.
static void to_corner(struct reader *rd, size_t k)
{
	size_t u = unit_of(rd, k);
	size_t n = rd->s->npart;
	int c = rd->places[k].dir == SCH_L ? SCH_CORNER_LEFT : SCH_CORNER_RIGHT;

	for (size_t i = 0; i < n; i++) {
		if (i != k && !rd->dead[i] && rd->places[i].kind == CORNER &&
		    unit_of(rd, i) == u) {
			at_line(rd, rd->places[i].line);
			fault(rd->faults,
			      "%s: %s cannot place its block: %s (line %d) "
			      "places it",
			      rd->where, rd->s->part[i].name,
			      rd->s->part[k].name, rd->s->part[k].line);
		}
	}
	if (rd->places[k].kind != CORNER) {
		return;
	}
	for (size_t m = 0; m < n * rd->npins; m++) {
		size_t i = m / rd->npins;
		size_t j = m % rd->npins;
		size_t o = rd->pins[j].part;
		const struct sch_part *q = &rd->s->part[i];

		if (!in_units(rd, i) || unit_of(rd, i) != u ||
		    q->dev->shape->flag) {
			continue;
		}
		for (size_t p = rd->base[i];
		     p < rd->base[i] + q->dev->shape->npin; p++) {
			if (set_of(rd, j) != set_of(rd, p) ||
			    rd->s->part[o].dev->shape->flag || rd->dead[o] ||
			    (in_units(rd, o) && unit_of(rd, o) == u)) {
				continue;
			}
			at_line(rd, rd->places[k].line);
			fault(rd->faults,
			      "%s: a block in a corner of the sheet is joined "
			      "to the drawing by its flags alone, and %s is "
			      "wired to %s",
			      rd->where, q->name, rd->s->part[o].name);
			return;
		}
	}
	for (size_t i = 0; i < n; i++) {
		if (in_units(rd, i) && unit_of(rd, i) == u) {
			rd->s->part[i].corner = c;
		}
	}
}

// Whether the block part k started stands clear of the block it is
// placed of, and of the parts of the group it is placed of (unit t, or
// -1), as block_clear has it: where it would stand were nothing else in
// its way.
static int own_clear(const struct reader *rd, size_t k, long t)
{
	const struct place *pl = &rd->places[k];
	size_t u = unit_of(rd, k);
	size_t n = rd->s->npart;
	long a = pl->group ? -1 : (long)unit_of(rd, pl->part);

	for (size_t i = 0; i < n; i++) {
		if (!in_units(rd, i) || unit_of(rd, i) != u) {
			continue;
		}
		for (size_t m = 0; m < n; m++) {
			long o = in_units(rd, m) ? (long)unit_of(rd, m) : -1;

			if (o >= 0 && (size_t)o != u && (o == t || o == a) &&
			    (!parts_apart(rd, i, m, o == t ? UNIT_ROOM : 0) ||
			     !leads_apart(rd, i, m))) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether unit w is placed, through the blocks it is placed of, of
// unit a: its block, or that of the block it is placed of, and so on,
// is placed of a part of a.  Such a block shares a's room.
static int placed_under(const struct reader *rd, size_t w, size_t a)
{
	for (size_t n = 0; n < rd->s->npart; n++) {
		long s = rd->seed[w];

		if (w == a) {
			return 1;
		}
		if (s < 0 || rd->places[s].kind != OF ||
		    !placed_out(rd, (size_t)s)) {
			return 0;
		}
		w = target_unit(rd, (size_t)s);
	}
	return 0;
}

// Tells that the block of part q cannot stand on its line, part met in
// its way there, unless met is -1.
static void tell_lost(struct reader *rd, const struct sch_part *q, long met)
{
	if (met >= 0) {
		fault(rd->faults,
		      "%s: the block of %s cannot stand on its line: "
		      "%s (line %d) is in its way there",
		      rd->where, q->name, rd->s->part[met].name,
		      rd->s->part[met].line);
	}
}

// Places the block that part k started, laid out already, against the
// blocks placed before it, whole: its first part where its statement
// says (next to the part or the group it is placed of, by the pins of
// a net it shares with the part lined up across the way; against
// nothing, ROOT_GAP right of all that stands), a block placed of a part
// of another group that shares no net with it centered on that part
// across the way; then the block moves on the way said, a unit at a
// time, to the first place where it is clear of all that stands, by
// the room of units from the block it was placed of.  Its steps to
// where it stands clear of that block alone, and past the blocks placed
// of that block (placed_under), are as said; past any other block they
// are told in a warning.  Nothing that stands is moved, but a part
// another block's align statement lines up with, which the block moves
// on past the line of, slides after it onto the line (slide_lines), or
// that is a fault.  A block that finds no such place within FAR is a
// fault that names the part in its way at the last place tried, and
// stays where it began.
static void place_block(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct sch_part *q = &rd->s->part[k];
	size_t u = unit_of(rd, k);
	int of = pl->kind == OF;
	int d = of ? pl->dir : pl->kind == CORNER ? SCH_U : SCH_R;
	int at[2] = { q->x, q->y };
	int any = 0;
	int steps = 0;
	int held[2] = { 0, 0 };
	long t = -1;
	size_t met = 0;
	size_t pr[2] = { 0, 0 };
	struct sch_at b = { 0, 0, 0 };
	int turn = 0;
	long third = -1;
	long lost = -1;
	int own = -1;

	at_line(rd, pl->line);
	for (size_t i = 0; i < rd->s->npart; i++) {
		any = any || rd->placed[i];
	}
	if (of && !seed_place(rd, k, at)) {
		rd->dead[k] = 1;
		return;
	}
	if (!of && any && pl->kind != CORNER) {
		at[0] = right_edge(rd) + ROOT_GAP;
	}
	show_unit(rd, u, 1);
	shift_unit(rd, u, at[0] - q->x, at[1] - q->y);
	if (pl->kind == CORNER && any) {
		corner_start(rd, u, pl->dir);
	}
	if (placed_apart(rd, k)) {
		t = (long)target_unit(rd, k);
		if (!pl->group) {
			center_on(rd, k);
		}
	}
	met = of && !pl->group ? pl->part : 0;
	turn = of && !pl->group && of_pins(rd, k, (long)pl->part, pr) &&
	       (turns_to(rd, k, pl->part, pr) ||
		name_turns(rd, k, pl->part, pr));
	if (turn) {
		b = sch_pin_at(&rd->s->part[pl->part], pr[1]);
	}
	block_line(rd, u, held);
	while (!block_clear(rd, u, t, &met) ||
	       (of && !pl->group && !exits_clear(rd, k, pl->part, d)) ||
	       (turn && !past_pin(rd, u, b, d))) {
		if (own < 0 && of && own_clear(rd, k, t) &&
		    (pl->group || exits_clear(rd, k, pl->part, d)) &&
		    (!turn || past_pin(rd, u, b, d))) {
			own = steps;
		}
		if (held[d % 2]) {
			// It moves on as if no line held it.
			lost = (long)met;
			held[0] = held[1] = 0;
		}
		if (of && steps == FAR) {
			tell_lost(rd, q, lost);
			lost = -1;
			fault(rd->faults,
			      "%s: no room for the block of %s within %d "
			      "units %s of where it is placed: %s (line %d) "
			      "is in its way at the last",
			      rd->where, q->name, FAR, way_name[d],
			      rd->s->part[met].name, rd->s->part[met].line);
			shift_unit(rd, u, -way_dx[d] * steps,
				   -way_dy[d] * steps);
			break;
		}
		if (of && !pl->group &&
		    !placed_under(rd, unit_of(rd, met),
				  unit_of(rd, pl->part)) &&
		    (t < 0 || unit_of(rd, met) != (size_t)t)) {
			third = (long)met;
		}
		shift_unit(rd, u, way_dx[d], way_dy[d]);
		steps++;
	}
	if (lost >= 0 && !slide_lines(rd, u, d % 2)) {
		tell_lost(rd, q, lost);
	}
	own = own < 0 ? steps : own;
	if (third >= 0 && steps < FAR && steps > own) {
		const struct sch_part *w = &rd->s->part[flag_owner(rd, third)];

		sch_warn("%s: warning: the block of %s stands %d units %s "
			 "of where it says, %d of them past the block of %s "
			 "(line %d), placed before it, which was in its way",
			 rd->where, q->name, steps, way_name[d], steps - own,
			 w->name, w->line);
	}
	if (rd->lib->verbose) {
		char text[TRACE_LEN];

		(void)snprintf(text, sizeof text,
			       "its block placed whole, %d units %s of "
			       "where it says to be clear",
			       steps, way_name[d]);
		trace(rd, k, text, 0);
	}
	to_corner(rd, k);
}

// Whether an align statement lines a part of unit u up with a part of
// another unit that stands, or with a pin of one: where the block
// stands across that line is fixed already.
static int lined_now(const struct reader *rd, size_t u)
{
	for (size_t i = 0; i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int x = 0; a->way < 0 && x < a->n * a->n; x++) {
			long m = a->part[x / a->n];
			long r = a->part[x % a->n];
			long p = a->pin[x % a->n];
			long o = p >= 0 ? (long)rd->pins[p].part : r;

			if (m >= 0 && o >= 0 && unit_of(rd, (size_t)m) == u &&
			    unit_of(rd, (size_t)o) != u && rd->placed[o]) {
				return 1;
			}
		}
	}
	return 0;
}

// The part that started the next block to place: the first in the
// source, placed of a part or a group, whose part stands, or all the
// parts of whose group stand, one an align statement lines up with what
// stands (lined_now) before any other, so its line is taken before a
// block placed after it could stand on it; if there is none, the first
// placed against nothing; or -1.  done tells the blocks placed, by
// unit.
static long next_block(const struct reader *rd, const int *done)
{
	long lone = -1;
	long first = -1;

	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		size_t u = unit_of(rd, k);
		int stands = 1;

		if (rd->seed[u] != (long)k || done[u] || rd->dead[k]) {
			continue;
		}
		if (pl->kind != OF) {
			lone = lone < 0 ? (long)k : lone;
			continue;
		}
		for (size_t i = 0; pl->group && i < rd->s->npart; i++) {
			if (i != k && !rd->placed[i] && !rd->dead[i] &&
			    !strncmp(rd->s->part[i].name, pl->group,
				     strlen(pl->group))) {
				stands = 0;
			}
		}
		if (!(pl->group ? stands : rd->placed[pl->part])) {
			continue;
		}
		if (lined_now(rd, u)) {
			return (long)k;
		}
		first = first < 0 ? (long)k : first;
	}
	return first >= 0 ? first : lone;
}

// Places the blocks against each other, each whole, one at a time.
static void place_blocks(struct reader *rd)
{
	int *done = sch_alloc((rd->s->npart + 1) * sizeof *done);

	for (;;) {
		long k = next_block(rd, done);

		if (k < 0) {
			break;
		}
		done[unit_of(rd, (size_t)k)] = 1;
		place_block(rd, (size_t)k);
	}
	free(done);
}

// Lays out each block alone: the parts of one unit are placed against
// one another, their flags and those between pins too, with nothing of
// any other unit in their way, and then hidden until the blocks are
// placed (place_blocks).
static void lay_blocks(struct reader *rd)
{
	for (size_t u = 0; u < rd->s->npart; u++) {
		if (unit_of(rd, u) != u) {
			continue;
		}
		rd->block = (long)u;
		place_rounds(rd);
		place_flags(rd);
		center_besides(rd);
		for (size_t i = 0; i < rd->s->npart; i++) {
			rd->laid[i] = rd->laid[i] || rd->placed[i];
		}
		show_unit(rd, u, 0);
	}
	rd->block = -1;
}

// Says the lead of each part hung near its pin, across the pin's way,
// as a wire from the pin to the part's: the drawing lays it first, and
// lets it cross the wires of the other pins.
static void near_leads(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		const struct pinrec *a = NULL;
		struct sch_hint h = { { 0, k }, { 0, 0 }, -1, 1, 0, 0 };

		if (!rd->placed[k] || pl->kind != FROM || !pl->near) {
			continue;
		}
		a = &rd->pins[pl->pid[0]];
		if (pl->dir == sch_pin_at(&rd->s->part[a->part], a->pin).dir) {
			continue;
		}
		h.part[0] = a->part;
		h.pin[0] = a->pin;
		h.pin[1] = joining_pin(&rd->s->part[k], pl, (pl->dir + 2) % 4);
		rd->s->hint =
			grow(rd->s->hint, rd->s->nhint, sizeof *rd->s->hint);
		rd->s->hint[rd->s->nhint++] = h;
	}
}

// Whether a part placed but k stands against part k (from or between
// its pins, of it or beside it), or hangs from the pin k hangs from.
static int not_alone(const struct reader *rd, size_t k)
{
	for (size_t j = 0; j < rd->s->npart; j++) {
		const struct place *pl = &rd->places[j];

		if (j == k || !rd->placed[j] ||
		    rd->s->part[j].dev->shape->flag) {
			continue;
		}
		if (((pl->kind == FROM || pl->kind == BETWEEN) &&
		     (rd->pins[pl->pid[0]].part == k ||
		      (pl->kind == FROM &&
		       pl->pid[0] == rd->places[k].pid[0]))) ||
		    (pl->kind == BETWEEN && rd->pins[pl->pid[1]].part == k) ||
		    ((pl->kind == OF || pl->kind == BESIDE) && pl->part == k)) {
			return 1;
		}
	}
	return 0;
}

// Whether part k, hung across the lead of the pin at, stands clear: its
// body and its flags clear of all else, and its lead, out along the
// pin's way and across to its own pin e, through no body.
static int hang_clear(struct reader *rd, size_t k, struct sch_at at, size_t e)
{
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at to = sch_pin_at(q, e);
	const int a[2] = { at.x, at.y };
	const int b[2] = { to.x, to.y };
	const int c[2] = { at.dir % 2 ? at.x : to.x, at.dir % 2 ? to.y : at.y };
	size_t from = rd->pins[rd->places[k].pid[0]].part;

	return clear_moved(rd, k) && line_meets(rd, a, c, from, (long)k) < 0 &&
	       line_meets(rd, c, b, from, (long)k) < 0;
}

// Whether part f is the flag of a pin of part k.
static int is_flag_of(const struct reader *rd, size_t k, size_t f)
{
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		if (rd->pins[rd->base[k] + p].flagpart == (long)f) {
			return 1;
		}
	}
	return 0;
}

// The box b of part k and the flags of its pins together.
static void hang_box(const struct reader *rd, size_t k, double b[4])
{
	sch_box(&rd->s->part[k], b);
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			double c[4];

			sch_box(&rd->s->part[f], c);
			grow_box(b, c);
		}
	}
}

// Where box b spans along the way d, signed so that it grows that way:
// its near end into s[0], its far end into s[1].
static void along(const double b[4], int d, double s[2])
{
	int a = d % 2;

	s[0] = d < 2 ? b[a] : -b[a + 2];
	s[1] = d < 2 ? b[a + 2] : -b[a];
}

// Of the parts placed but k, its flags, the part it hangs from and the
// flag at the end of its lead, and of their text, the nearest end along the way d past m, of those
// within the band across the way that box u spans; BIG if none is.
static double edge_past(struct reader *rd, size_t k, int d, const double u[4],
			double m)
{
	int c = 1 - (d % 2); // The axis across the way.
	double best = BIG;

	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];
		double b[2][4];
		int nb = 1;

		if (!rd->placed[i] || i == k ||
		    i == rd->pins[rd->places[k].pid[0]].part ||
		    (long)i == rd->pins[rd->places[k].pid[0]].flagpart ||
		    is_flag_of(rd, k, i)) {
			continue;
		}
		sch_box(o, b[0]);
		nb += label_box(rd->s, o, b[1]);
		for (int j = 0; j < nb; j++) {
			double s[2];

			along(b[j], d, s);
			if (b[j][c] < u[c + 2] && b[j][c + 2] > u[c] &&
			    s[1] > m) {
				best = fmin(best, fmax(s[0], m));
			}
		}
	}
	return best;
}

// Whether part k, hung from a pin and moved, stands clear with its text
// clear: on the side the source says, else on a side that is clear,
// which it then takes.
static int hang_fits(struct reader *rd, size_t k, struct sch_at at, size_t e)
{
	struct sch_part *q = &rd->s->part[k];
	int was = q->side;
	int side = 0;

	if (!hang_clear(rd, k, at, e)) {
		return 0;
	}
	if (q->said_side) {
		struct label_try lt = { q->side, (long)k };

		return label_clear(rd, q, &lt);
	}
	q->side = -1;
	side = label_side(rd, q, (long)k);
	q->side = side >= 0 ? side : was;
	return side >= 0;
}

// Slides part k, hung across the lead of a pin and alone there, along
// the lead into the middle of the free stretch it stands at the near
// end of: between the column before it, which the leads of the pin's
// neighbours take, and the nearest thing past it beside the lead, if
// there is one.  It slides no further than it stands clear with its
// text, and stays if it cannot slide.
static void centre_branch(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct sch_at at = sch_pin_at(&rd->s->part[rd->pins[pl->pid[0]].part],
				      rd->pins[pl->pid[0]].pin);
	int d = at.dir;
	size_t e = joining_pin(q, pl, (pl->dir + 2) % 4);
	struct sch_at to = sch_pin_at(q, e);
	int side = q->side;
	double u[4];
	double s[2];
	double near = 0;
	double far = 0;
	int t = 0;

	hang_box(rd, k, u);
	// The band across the lead runs from the lead itself.
	u[1 - (d % 2)] = fmin(u[1 - (d % 2)], d % 2 ? at.x : at.y);
	u[3 - (d % 2)] = fmax(u[3 - (d % 2)], d % 2 ? at.x : at.y);
	along(u, d, s);
	near = (way_dx[d] * to.x) + (way_dy[d] * to.y) - 1;
	far = edge_past(rd, k, d, u, s[1]);
	if (far >= BIG) {
		return;
	}
	t = (int)floor(((near + far) / 2) - ((s[0] + s[1]) / 2));
	for (; t > 0; t--) {
		move_unit(rd, k, way_dx[d] * t, way_dy[d] * t);
		if (hang_fits(rd, k, at, e)) {
			return;
		}
		move_unit(rd, k, -way_dx[d] * t, -way_dy[d] * t);
		q->side = side;
	}
}

// Slides part k, hung alone across the lead of a pin with the side of
// its text said, along the lead away from the pin to the first spot
// where it stands clear with its text on that side, the text clear of
// the column before the part's first spot, which the leads of the pin's
// neighbours take; it stays if there is no such spot.
static void slide_to_text(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct sch_at at = sch_pin_at(&rd->s->part[rd->pins[pl->pid[0]].part],
				      rd->pins[pl->pid[0]].pin);
	int d = at.dir;
	size_t e = joining_pin(q, pl, (pl->dir + 2) % 4);
	struct sch_at to = sch_pin_at(q, e);
	double near = (way_dx[d] * to.x) + (way_dy[d] * to.y) - 1;
	double room = rd->s->clear_label / SCH_GRID;
	double lb[4];
	double ls[2];
	int t = 0;

	if (!label_box(rd->s, q, lb)) {
		return;
	}
	for (; t <= FAR; t++) {
		(void)label_box(rd->s, q, lb);
		along(lb, d, ls);
		if (ls[0] >= near + room && hang_fits(rd, k, at, e)) {
			q->text_slid = 1;
			return;
		}
		move_unit(rd, k, way_dx[d], way_dy[d]);
	}
	move_unit(rd, k, -way_dx[d] * t, -way_dy[d] * t);
}

// Whether part k hangs across the lead of a pin, not near it, past the
// leads of the pin's neighbours that point its way, and alone: the
// only part hung from the pin, and none placed against it.
static int hangs_alone(const struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct pinrec *a = NULL;

	if (!rd->placed[k] || rd->dead[k] || pl->kind != FROM || pl->near ||
	    rd->s->part[k].dev->shape->flag || rd->in_align[k]) {
		return 0;
	}
	a = &rd->pins[pl->pid[0]];
	return pl->dir % 2 !=
		       sch_pin_at(&rd->s->part[a->part], a->pin).dir % 2 &&
	       any_ahead(rd, pl->pid[0], pl->dir) && !not_alone(rd, k);
}

// Slides each part that hangs alone across the lead of a pin, past the
// leads of the pin's neighbours, to the middle of the free stretch of
// the lead (centre_branch).  The blocks stand placed, so nothing else
// moves.
static void centre_branches(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		if (hangs_alone(rd, k) && rd->s->part[k].said_side) {
			slide_to_text(rd, k);
		} else if (hangs_alone(rd, k)) {
			centre_branch(rd, k);
		}
	}
}

// Whether the lead of part j, placed from a pin, out along the pin's way
// and across to j's own pin, passes the point (x, y).
static int lead_through(const struct reader *rd, size_t j, struct sch_at pt)
{
	int x = pt.x;
	int y = pt.y;
	const struct place *pl = &rd->places[j];
	const struct pinrec *r = &rd->pins[pl->pid[0]];
	const struct sch_part *q = &rd->s->part[j];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);
	struct sch_at to = sch_pin_at(q, joining_pin(q, pl, (pl->dir + 2) % 4));
	const int c[2] = { at.dir % 2 ? at.x : to.x, at.dir % 2 ? to.y : at.y };

	return (x >= fmin(at.x, c[0]) && x <= fmax(at.x, c[0]) &&
		y >= fmin(at.y, c[1]) && y <= fmax(at.y, c[1])) ||
	       (x >= fmin(c[0], to.x) && x <= fmax(c[0], to.x) &&
		y >= fmin(c[1], to.y) && y <= fmax(c[1], to.y));
}

// Whether something placed, but part skip and the part of the pin pid,
// stands at the point (x, y) or within the room of text of it: a body,
// a text, or the lead of a part placed from another pin.
// What a lead being run out from a pin keeps clear of: all placed but
// the part of the pin pid and part skip; and, as it turns, where it
// turns to (to: an x, or a y).
struct probe {
	size_t pid;
	long skip;
	int to;
};

static int point_taken(struct reader *rd, struct sch_at pt,
		       const struct probe *pb)
{
	int x = pt.x;
	int y = pt.y;
	long skip = pb->skip;
	size_t pid = pb->pid;
	double m = rd->s->clear_text / SCH_GRID;

	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];
		double b[4];

		if (!rd->placed[i] || (long)i == skip ||
		    i == rd->pins[pid].part) {
			continue;
		}
		padded_box(o, CLEAR_PAD, b);
		if (in_box(b, x, y)) {
			return 1;
		}
		if (label_box(rd->s, o, b)) {
			b[0] -= m;
			b[1] -= m;
			b[2] += m;
			b[3] += m;
			if (in_box(b, x, y)) {
				return 1;
			}
		}
		if (rd->places[i].kind == FROM && rd->places[i].pid[0] != pid &&
		    lead_through(rd, i, pt)) {
			return 1;
		}
	}
	return 0;
}

// How far the lead of the pin of pb runs out its way, clear of what pb
// keeps clear of, before something stands in its way (point_taken);
// FAR if nothing does.
static int lead_reach(struct reader *rd, const struct probe *pb)
{
	struct sch_at at = sch_pin_at(&rd->s->part[rd->pins[pb->pid].part],
				      rd->pins[pb->pid].pin);

	for (int n = 1; n <= FAR; n++) {
		struct sch_at pt = { at.x + (way_dx[at.dir] * n),
				     at.y + (way_dy[at.dir] * n), 0 };

		if (point_taken(rd, pt, pb)) {
			return n - 1;
		}
	}
	return FAR;
}

// How far out, n at the most, the lead of the pin of pb may run before
// it turns toward pb->to (across the way: an x, or a y): the farthest
// place from which the turn runs there clear of what pb keeps clear of
// (point_taken); 0 if none.
static int turn_reach(struct reader *rd, const struct probe *pb, int n)
{
	struct sch_at at = sch_pin_at(&rd->s->part[rd->pins[pb->pid].part],
				      rd->pins[pb->pid].pin);
	int along_x = at.dir % 2 == 0;
	int to = pb->to;

	for (; n >= 1; n--) {
		int x = at.x + (way_dx[at.dir] * n);
		int y = at.y + (way_dy[at.dir] * n);
		int from = along_x ? y : x;
		int lo = from < to ? from : to;
		int hi = from < to ? to : from;
		int is_clear = 1;

		for (int c = lo + 1; is_clear && c < hi; c++) {
			struct sch_at pt = { along_x ? x : c, along_x ? c : y,
					     0 };

			is_clear = !point_taken(rd, pt, pb);
		}
		if (is_clear) {
			return n;
		}
	}
	return 0;
}

// Marks the wire the source names from pin pid to a pin of part k as
// straight, or says one so; returns 0 if pid is on no net of k's.
static int straight_wire(struct reader *rd, size_t pid, size_t k)
{
	const struct pinrec *a = &rd->pins[pid];
	const struct sch_part *q = &rd->s->part[k];

	for (size_t h = 0; h < rd->s->nhint; h++) {
		struct sch_hint *hn = &rd->s->hint[h];

		for (int i = 0; !hn->near && i < 2; i++) {
			if (hn->part[i] == a->part && hn->pin[i] == a->pin &&
			    hn->part[1 - i] == k) {
				hn->straight = 1;
				return 1;
			}
		}
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		if (root(rd, rd->base[k] + p) == root(rd, pid)) {
			struct sch_hint h = {
				{ a->part, k }, { a->pin, p }, -1, 0, 1, 0
			};

			rd->s->hint = grow(rd->s->hint, rd->s->nhint,
					   sizeof *rd->s->hint);
			rd->s->hint[rd->s->nhint++] = h;
			return 1;
		}
	}
	return 0;
}

// Lines part k up with the turn of the lead of pin pid, as align
// statement a says: k, hung across a lead along which the line runs
// across, slides along it so its middle stands where pid's lead, run
// out its way as far as it is clear (lead_reach), turns; and the wire
// from pid to k is laid straight, so it turns there.  A pin pointing
// along the line had k's pin on its net set level with it as the blocks
// were placed (block_line): the wire is laid straight, or, if it is not
// level, that is a fault.  What cannot be done is a fault.
static void pin_line(struct reader *rd, const struct align_st *a, size_t pid,
		     size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct sch_at p =
		sch_pin_at(&rd->s->part[rd->pins[pid].part], rd->pins[pid].pin);
	int ax = align_axis(a->how);
	struct probe pb = { pid, (long)k, 0 };
	int n = lead_reach(rd, &pb);
	int d = 0;
	size_t e = 0;

	at_line(rd, a->line);
	if (p.dir % 2 != ax) {
		if (!level_pin(rd, a, pid, k, &d)) {
			fault(rd->faults, "%s: %s is on no net of the pin",
			      rd->where, q->name);
		} else if (d) {
			fault(rd->faults,
			      "%s: the pin of %s on the net of the pin does "
			      "not stand level with it",
			      rd->where, q->name);
		} else {
			(void)straight_wire(rd, pid, k);
		}
		return;
	}
	if (n < 1) {
		fault(rd->faults,
		      "%s: the pin's lead does not run %s, clear of what "
		      "stands, to turn onto a line for %s",
		      rd->where, ax ? "up or down" : "left or right", q->name);
		return;
	}
	if (pl->kind != FROM || not_alone(rd, k)) {
		fault(rd->faults,
		      "%s: %s does not hang alone from a pin, so it cannot "
		      "slide onto the turn of the lead",
		      rd->where, q->name);
		return;
	}
	struct sch_at at = sch_pin_at(&rd->s->part[rd->pins[pl->pid[0]].part],
				      rd->pins[pl->pid[0]].pin);

	e = joining_pin(q, pl, (pl->dir + 2) % 4);
	pb.to = ax ? at.x : at.y;
	n = turn_reach(rd, &pb, n);
	if (n < 1) {
		fault(rd->faults,
		      "%s: the pin's lead finds no clear place to turn "
		      "toward %s",
		      rd->where, q->name);
		return;
	}
	int line = ax ? p.y + (way_dy[p.dir] * n) : p.x + (way_dx[p.dir] * n);

	d = (int)lround(line - align_at(q, a->how));
	if (d && at.dir % 2 != ax) {
		fault(rd->faults,
		      "%s: %s hangs from a lead that does not run across "
		      "its line, so it cannot slide onto it",
		      rd->where, q->name);
		return;
	}
	move_unit(rd, k, ax ? 0 : d, ax ? d : 0);
	if (d && !hang_clear(rd, k, at, e)) {
		long o = in_way(rd, q, (long)k);

		move_unit(rd, k, ax ? 0 : -d, ax ? -d : 0);
		fault(rd->faults,
		      "%s: %s cannot stand where the lead of the pin turns%s%s",
		      rd->where, q->name, o >= 0 ? ": in the way, " : "",
		      o >= 0 ? rd->s->part[o].name : "");
		return;
	}
	if (!straight_wire(rd, pid, k)) {
		fault(rd->faults, "%s: %s is on no net of the pin", rd->where,
		      q->name);
	}
}

// Carries out the align statements that name a pin, once all stand:
// each part named with it lines up with the turn of its lead (pin_line).
static void pin_lines(struct reader *rd)
{
	for (size_t i = 0; i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int j = 0; a->way < 0 && j < a->n; j++) {
			for (int m = 0; a->pin[j] >= 0 && m < a->n; m++) {
				if (a->part[m] >= 0) {
					pin_line(rd, a, (size_t)a->pin[j],
						 (size_t)a->part[m]);
				}
			}
		}
	}
}

// Whether part j hangs alone from pin e of part k: the only part
// there, with nothing placed against it.
static int hung_on(const struct reader *rd, size_t k, size_t e, size_t j)
{
	const struct place *pl = &rd->places[j];

	if (j == k || !rd->placed[j] || rd->dead[j] || pl->kind != FROM ||
	    rd->s->part[j].dev->shape->flag || pl->pid[0] != rd->base[k] + e) {
		return 0;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct place *o = &rd->places[i];

		if (i != j && rd->placed[i] &&
		    !rd->s->part[i].dev->shape->flag &&
		    ((o->kind == FROM && (rd->pins[o->pid[0]].part == j ||
					  o->pid[0] == pl->pid[0])) ||
		     (o->kind == BETWEEN && (rd->pins[o->pid[0]].part == j ||
					     rd->pins[o->pid[1]].part == j)) ||
		     ((o->kind == OF || o->kind == BESIDE) && o->part == j))) {
			return 0;
		}
	}
	return 1;
}

// Where part k and the flags of its pins stand, to be put back.
struct kept {
	size_t k;
	int n;
	// The part's x and y, then each pin's flag's x, y and turn,
	int *xy;
	// and whether each flag stands placed (1) and among the parts
	// placed (2).
	int *placed;
};

// The parts an align statement WAY of PART moves as one: the parts it
// slides, and those hung alone from the pins they join their leads by,
// placed again from there.
struct edge_move {
	struct kept *kp;
	size_t n;
};

static void keep_unit(const struct reader *rd, size_t k, struct kept *kp)
{
	const struct sch_part *q = &rd->s->part[k];

	kp->k = k;
	kp->n = (int)q->dev->shape->npin;
	kp->xy = sch_alloc((size_t)(2 + (3 * kp->n)) * sizeof *kp->xy);
	kp->placed = sch_alloc((size_t)(kp->n + 1) * sizeof *kp->placed);
	kp->xy[0] = q->x;
	kp->xy[1] = q->y;
	for (int p = 0; p < kp->n; p++) {
		long f = rd->pins[rd->base[k] + (size_t)p].flagpart;

		if (f >= 0) {
			kp->xy[2 + (3 * p)] = rd->s->part[f].x;
			kp->xy[3 + (3 * p)] = rd->s->part[f].y;
			kp->xy[4 + (3 * p)] = rd->s->part[f].rot;
			kp->placed[p] = rd->s->part[f].placed |
					(rd->placed[f] << 1);
		}
	}
}

static void put_back(struct reader *rd, const struct kept *kp)
{
	struct sch_part *q = &rd->s->part[kp->k];

	q->x = kp->xy[0];
	q->y = kp->xy[1];
	for (int p = 0; p < kp->n; p++) {
		long f = rd->pins[rd->base[kp->k] + (size_t)p].flagpart;

		if (f >= 0) {
			rd->s->part[f].x = kp->xy[2 + (3 * p)];
			rd->s->part[f].y = kp->xy[3 + (3 * p)];
			rd->s->part[f].rot = kp->xy[4 + (3 * p)];
			rd->s->part[f].placed = kp->placed[p] & 1;
			rd->placed[f] = kp->placed[p] >> 1;
		}
	}
}

// Frees what the kept em holds.
static void free_kept(struct edge_move *em)
{
	for (size_t i = 0; i < em->n; i++) {
		free(em->kp[i].xy);
		free(em->kp[i].placed);
	}
	free(em->kp);
	em->kp = NULL;
	em->n = 0;
}

// Takes the flag of pin i, if it has one, out of the parts placed.
static void unplace_flag(struct reader *rd, size_t i)
{
	long f = rd->pins[i].flagpart;

	if (f >= 0) {
		rd->placed[f] = 0;
		rd->s->part[f].placed = 0;
	}
}

// Places part j again from its pin, as it hangs alone there, no further
// along the lead than last; its flags placed again with it.  Returns 0,
// placing nothing, if it finds no place.
static int hang_again(struct reader *rd, size_t j, int last)
{
	struct sch_part *q = &rd->s->part[j];
	struct pinrec *a = &rd->pins[rd->places[j].pid[0]];
	int reach = a->reach;
	int series = a->series;

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		unplace_flag(rd, rd->base[j] + p);
	}
	a->reach = 0;
	rd->placed[j] = 0;
	q->placed = 0;
	if (!place_from_upto(rd, j, last)) {
		a->reach = reach;
		a->series = series;
		rd->placed[j] = 1;
		q->placed = 1;
		return 0;
	}
	mark(rd, j, 1);
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		if (rd->pins[rd->base[j] + p].flagpart >= 0 &&
		    !grounds(rd, rd->base[j] + p)) {
			place_flag(rd, rd->base[j] + p);
		}
	}
	return 1;
}

// The nets that two or more pins of part k, of all its units, pointing
// back the way way, share: each needs a line of its own between them
// and what they face, to join them.
static int facing_nets(struct reader *rd, size_t k, int way)
{
	const struct sch_part *q = &rd->s->part[k];
	size_t *seen = sch_alloc((rd->npins + 1) * sizeof *seen);
	size_t nseen = 0;
	int n = 0;

	for (size_t j = 0; j < rd->s->npart; j++) {
		const struct sch_part *u = &rd->s->part[j];

		if (j != k &&
		    (q->first_unit < 0 || u->first_unit != q->first_unit ||
		     !rd->placed[j])) {
			continue;
		}
		for (size_t p = 0; p < u->dev->shape->npin; p++) {
			size_t set = set_of(rd, rd->base[j] + p);
			size_t c = 0;

			if (sch_pin_at(u, p).dir != (way + 2) % 4) {
				continue;
			}
			while (c < nseen && seen[c] != set) {
				c++;
			}
			if (c == nseen) {
				seen[nseen++] = set;
			} else if (seen[c] != (size_t)-1) {
				// The second pin of the net: one line more.
				seen[c] = (size_t)-1;
				n++;
			}
		}
	}
	free(seen);
	return n;
}

// Slides part k along the lead it hangs from, as align statement a,
// WAY of PART, says, until its body stands that way of PART's, its gap
// and more apart; then places again each part hung alone from the pin
// it joins its lead by, before the end of the lead; its other units
// move with it.  Keeps what it moves in em.  Returns 0 if any does not
// stand clear.
static int edge_line(struct reader *rd, const struct align_st *a, size_t k,
		     int more, struct edge_move *em)
{
	static const int far[4] = { ALIGN_RIGHT, ALIGN_TOP, ALIGN_LEFT,
				    ALIGN_BOTTOM };
	const struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	const struct sch_part *o = &rd->s->part[a->part[a->n - 1]];
	int ax = align_axis(a->how);
	int sg = a->way < 2 ? 1 : -1;
	struct sch_at at = sch_pin_at(&rd->s->part[rd->pins[pl->pid[0]].part],
				      rd->pins[pl->pid[0]].pin);
	size_t e = joining_pin(q, pl, (pl->dir + 2) % 4);
	struct sch_at to;
	int len = 0; // How far along the lead the part's pin stands.
	int d = (int)lround(
		align_at(o, far[a->way]) +
		(sg * (OF_GAP + facing_nets(rd, k, a->way) + more)) -
		align_at(q, a->how));
	int ok = 1;
	int again = 0;

	em->kp = grow(em->kp, em->n, sizeof *em->kp);
	keep_unit(rd, k, &em->kp[em->n++]);
	move_unit(rd, k, ax ? 0 : d, ax ? d : 0);
	ok = !d || hang_clear(rd, k, at, e);
	// The part's other units go with it, as one.
	for (size_t j = 0; d && q->first_unit >= 0 && j < rd->s->npart; j++) {
		if (j != k && rd->placed[j] &&
		    rd->s->part[j].first_unit == q->first_unit) {
			em->kp = grow(em->kp, em->n, sizeof *em->kp);
			keep_unit(rd, j, &em->kp[em->n++]);
			move_unit(rd, j, ax ? 0 : d, ax ? d : 0);
			ok = ok && clear_moved(rd, j);
		}
	}
	to = sch_pin_at(q, e);
	len = abs(to.x - at.x) + abs(to.y - at.y);
	for (size_t j = 0; ok && j < rd->s->npart; j++) {
		if (hung_on(rd, k, e, j)) {
			unplace_flag(rd, rd->base[k] + e);
			em->kp = grow(em->kp, em->n, sizeof *em->kp);
			keep_unit(rd, j, &em->kp[em->n++]);
			ok = hang_again(rd, j, len - 1);
			again = 1;
		}
	}
	if (ok && again && rd->pins[rd->base[k] + e].flagpart >= 0) {
		place_flag(rd, rd->base[k] + e);
	}
	return ok;
}

// Whether part k of align statement a, WAY of PART, hangs from a lead
// that runs WAY or back; if not, that is a fault.
static int edge_hangs(struct reader *rd, const struct align_st *a, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct pinrec *r = &rd->pins[pl->pid[0]];

	at_line(rd, a->line);
	if (pl->kind != FROM ||
	    sch_pin_at(&rd->s->part[r->part], r->pin).dir % 2 != a->way % 2) {
		fault(rd->faults,
		      "%s: %s does not hang from a lead that runs %s or "
		      "back, so it cannot slide along it",
		      rd->where, rd->s->part[k].name, way_name[a->way]);
		return 0;
	}
	return 1;
}

// Whether a part kept in em stands elsewhere than it stood.
static int edge_moved(const struct reader *rd, const struct edge_move *em)
{
	for (size_t i = 0; i < em->n; i++) {
		const struct sch_part *q = &rd->s->part[em->kp[i].k];

		if (q->x != em->kp[i].xy[0] || q->y != em->kp[i].xy[1]) {
			return 1;
		}
	}
	return 0;
}

// Carries out align statement a, WAY of PART, once all stand: its
// parts slide as one onto its line (edge_line), or further, the least
// that lets all stand clear.  If none does, that is a fault, and they
// stay.
static void edge_slide(struct reader *rd, const struct align_st *a)
{
	struct edge_move em = { NULL, 0 };
	const struct sch_part *o = &rd->s->part[a->part[a->n - 1]];
	long w = -1;
	long bad = -1;

	for (int j = 0; j < a->n - 1; j++) {
		if (a->part[j] < 0 || !edge_hangs(rd, a, (size_t)a->part[j])) {
			return;
		}
	}
	for (int more = 0; more <= FAR; more++) {
		int ok = 1;

		for (int j = 0; j < a->n - 1; j++) {
			if (!edge_line(rd, a, (size_t)a->part[j], more, &em) &&
			    ok) {
				ok = 0;
				bad = a->part[j];
				w = more ? w :
					   in_way(rd, &rd->s->part[bad], bad);
			}
		}
		for (size_t i = em.n; !ok && i > 0; i--) {
			put_back(rd, &em.kp[i - 1]);
		}
		if (ok && more && !edge_moved(rd, &em)) {
			// Where they stood already: the statement did nothing.
			at_line(rd, a->line);
			sch_warn(
				"%s: warning: %s stays where it stands, "
				"%d units further %s of %s than of puts it%s%s",
				rd->where, rd->s->part[bad].name, more,
				way_name[a->way], o->name,
				w >= 0 ? ": nearer, in the way, " : "",
				w >= 0 ? rd->s->part[w].name : "");
		}
		free_kept(&em);
		if (ok) {
			return;
		}
	}
	at_line(rd, a->line);
	fault(rd->faults, "%s: %s cannot stand %s of %s%s%s", rd->where,
	      rd->s->part[bad].name, way_name[a->way], o->name,
	      w >= 0 ? ": in the way, " : "",
	      w >= 0 ? rd->s->part[w].name : "");
}

// Carries out the align statements WAY of PART, once all stand
// (edge_slide).
static void edge_lines(struct reader *rd)
{
	for (size_t i = 0; i < rd->naligns; i++) {
		const struct align_st *a = &rd->aligns[i];

		for (int j = 0; a->way >= 0 && j < a->n; j++) {
			if (a->pin[j] >= 0) {
				at_line(rd, a->line);
				fault(rd->faults,
				      "%s: align WAY of PART names parts, not "
				      "%s",
				      rd->where, a->name[j]);
			}
		}
		if (a->way >= 0 && a->part[a->n - 1] >= 0) {
			edge_slide(rd, a);
		}
	}
}

// Faults the parts left unplaced, but for flags: each on its own line
// if nothing faulted since was (rd->faults then), else all at once,
// as what is left of what faulted.
static void waits(struct reader *rd, int was)
{
	int each = rd->faults == was;
	const char *first = NULL;
	size_t more = 0;

	for (size_t k = 0; k < rd->s->npart; k++) {
		if (rd->placed[k] || rd->dead[k] ||
		    rd->s->part[k].dev->shape->flag) {
			continue;
		}
		if (each) {
			at_line(rd, rd->places[k].line);
			fault(rd->faults,
			      "%s: %s waits on parts that are never placed",
			      rd->where, rd->s->part[k].name);
		} else if (!first) {
			at_line(rd, rd->places[k].line);
			first = rd->s->part[k].name;
		} else {
			more++;
		}
	}
	if (first && more) {
		fault(rd->faults,
		      "%s: %s and %zu more parts wait on the parts above "
		      "that are never placed",
		      rd->where, first, more);
	} else if (first) {
		fault(rd->faults,
		      "%s: %s waits on the parts above that are never placed",
		      rd->where, first);
	}
}

// Places all, in this order.  The parts are sorted into units, the
// blocks.  Each block is laid out alone: its parts against others, the
// flags at the ends of lines, then the parts between pins, which keep
// out past them, and the flags of those, and its rows in parallel are
// centered.  Then the blocks are placed against each other, each whole.
// Last comes the row at the bottom.
static void place_all(struct reader *rd)
{
	size_t n = rd->s->npart;
	int was = rd->faults;

	units(rd);
	rd->laid = sch_alloc((n + 1) * sizeof *rd->laid);
	rd->seed = sch_alloc((n + 1) * sizeof *rd->seed);
	rd->row_of = sch_alloc((n + 1) * sizeof *rd->row_of);
	rd->lift = sch_alloc((n + 1) * sizeof *rd->lift);
	rd->row_base = sch_alloc((n + 1) * sizeof *rd->row_base);
	for (size_t i = 0; i < n; i++) {
		rd->seed[i] = -1;
		rd->row_of[i] = -2;
		rd->row_base[i] = -1;
	}
	resolve_aligns(rd);
	lay_blocks(rd);
	tie_flag_parts(rd);
	place_blocks(rd);
	place_bottom(rd);
	centre_branches(rd);
	pin_lines(rd);
	edge_lines(rd);
	near_leads(rd);
	waits(rd, was);
}

// Reads a part statement: KIND NAME [VALUE] [field NAME VALUE]...
// [show NAME]... [hide NAME]... [dnp] [side WAY] [flip] [flat |
// upright] [WAY from PIN | beside PART [WAY] | WAY of PART | between PIN
// and PIN WAY | bottom] [near] [by PIN].
// Whether a value is as sch(5) has it for the kind: a resistor's, a
// capacitor's or an inductor's a number with its capital unit letter
// right after it (100R, 10.0K, 120P, 1.5U); any other kind's anything.
static int value_ok(const struct sch_shape *sh, const char *v)
{
	const char *letters = NULL;
	size_t n = strspn(v, "0123456789.");

	if (!strcmp(sh->name, "resistor")) {
		letters = "RKM";
	} else if (!strcmp(sh->name, "capacitor")) {
		letters = "PNU";
	} else if (!strcmp(sh->name, "inductor")) {
		letters = "NU";
	}

	return !letters ||
	       (n && strspn(v, "0123456789") && v[n] && strchr(letters, v[n]) &&
		!v[n + 1] && strchr(v, '.') == strrchr(v, '.'));
}

// The unit letters of a value of the kind of shape sh, and an example.
static const char *units_told(const struct sch_shape *sh)
{
	if (!strcmp(sh->name, "resistor")) {
		return "R, K or M: 100R";
	}
	if (!strcmp(sh->name, "capacitor")) {
		return "P, N or U: 120P";
	}
	return "N or U: 1.5U";
}

// Frees what a part statement read so far has made.
static void free_draft(struct sch_part *q, struct place *pl)
{
	free(q->name);
	free(q->value);
	for (size_t i = 0; i < 2 * q->nfield; i++) {
		free(q->field[i]);
	}
	free((void *)q->field);
	free(q->shown);
	free(pl->scope);
	free(pl->by);
	free(pl->ref[0]);
	free(pl->ref[1]);
}

// Whether word i of w[0] .. w[n-1] needs a word after it that it lacks.
static int lacks_word(char **w, int n, int i)
{
	return (i + 2 >= n && !strcmp(w[i], "field")) ||
	       (i + 1 >= n &&
		(dir_word(w[i]) >= 0 || !strcmp(w[i], "show") ||
		 !strcmp(w[i], "by") || !strcmp(w[i], "hide") ||
		 !strcmp(w[i], "side") || !strcmp(w[i], "beside") ||
		 !strcmp(w[i], "between") || !strcmp(w[i], "across") ||
		 !strcmp(w[i], "bom") || !strcmp(w[i], "top")));
}

// Reads the words of a placement of a part statement from w[*i] on,
// into pl: WAY from PIN, WAY of PART[.PIN], beside PART [WAY], between PIN
// and PIN WAY, across PIN and PIN, bottom or top WAY; *i is set to its last
// word.  Returns 1 if it is one, 0 if not, -1 on a fault.
static int read_placement(struct reader *rd, char **w, int n, int *i,
			  struct place *pl)
{
	int k = *i;
	int d = dir_word(w[k]);

	if (d >= 0 && k + 2 < n &&
	    (!strcmp(w[k + 1], "from") || !strcmp(w[k + 1], "of"))) {
		pl->kind = w[k + 1][0] == 'f' ? FROM : OF;
		pl->dir = d;
		free(pl->ref[0]);
		pl->ref[0] = sch_strdup(w[k + 2]);
		k += 2;
		if (pl->kind == OF && k + 1 < n &&
		    strspn(w[k + 1], "0123456789") == strlen(w[k + 1])) {
			fault(rd->faults, "%s: WAY of PART takes no number",
			      rd->where);
			return -1;
		}
	} else if (!strcmp(w[k], "bottom")) {
		pl->kind = BOTTOM;
	} else if (!strcmp(w[k], "top")) {
		pl->dir = dir_word(w[k + 1]);
		if (pl->dir != SCH_L && pl->dir != SCH_R) {
			fault(rd->faults, "%s: top left or top right",
			      rd->where);
			return -1;
		}
		pl->kind = CORNER;
		k++;
	} else if (!strcmp(w[k], "beside")) {
		pl->kind = BESIDE;
		free(pl->ref[0]);
		pl->ref[0] = sch_strdup(w[++k]);
		if (k + 1 < n && dir_word(w[k + 1]) >= 0) {
			pl->dir = dir_word(w[++k]);
		}
	} else if (!strcmp(w[k], "between")) {
		if (k + 4 >= n || strcmp(w[k + 2], "and") != 0 ||
		    dir_word(w[k + 4]) < 0) {
			fault(rd->faults, "%s: between PIN and PIN WAY",
			      rd->where);
			return -1;
		}
		pl->kind = BETWEEN;
		free(pl->ref[0]);
		free(pl->ref[1]);
		pl->ref[0] = sch_strdup(w[k + 1]);
		pl->ref[1] = sch_strdup(w[k + 3]);
		pl->dir = dir_word(w[k + 4]);
		k += 4;
	} else if (!strcmp(w[k], "across")) {
		if (k + 3 >= n || strcmp(w[k + 2], "and") != 0) {
			fault(rd->faults, "%s: across PIN and PIN", rd->where);
			return -1;
		}
		pl->kind = BETWEEN;
		pl->across = 1;
		free(pl->ref[0]);
		free(pl->ref[1]);
		pl->ref[0] = sch_strdup(w[k + 1]);
		pl->ref[1] = sch_strdup(w[k + 3]);
		k += 3;
	} else {
		return 0;
	}
	*i = k;
	return 1;
}

// The index of the field of the name of q, or -1.
static long field_index(const struct sch_part *q, const char *name)
{
	for (size_t i = 0; i < q->nfield; i++) {
		if (!strcmp(q->field[2 * i], name)) {
			return (long)i;
		}
	}
	return -1;
}

// Reads field NAME VALUE, the words w[i + 1] and w[i + 2], into q;
// returns 0 on a fault.
static int read_field_words(struct reader *rd, char **w, int i,
			    struct sch_part *q)
{
	if (!*w[i + 1]) {
		fault(rd->faults, "%s: a field needs a name", rd->where);
		return 0;
	}
	if (field_index(q, w[i + 1]) >= 0) {
		fault(rd->faults, "%s: field %s twice", rd->where, w[i + 1]);
		return 0;
	}
	q->field = (char **)grow((void *)q->field, q->nfield,
				 2 * sizeof *q->field);
	q->field[2 * q->nfield] = sch_strdup(w[i + 1]);
	q->field[(2 * q->nfield) + 1] = sch_strdup(w[i + 2]);
	q->nfield++;
	return 1;
}

// Tells which fields of q are drawn: those a show statement names,
// unless the part says otherwise, its show and hide words the names
// w[i] where say[i] is 1 or -1; returns 0 on a fault, a name of no field
// of q.
static int read_shown(struct reader *rd, char **w, int n,
		      const signed char *say, struct sch_part *q)
{
	q->shown = sch_alloc(q->nfield);
	for (size_t f = 0; f < q->nfield; f++) {
		for (size_t k = 0; k < rd->nshow; k++) {
			q->shown[f] = q->shown[f] ||
				      !strcmp(rd->show[k], q->field[2 * f]);
		}
	}
	for (int i = 0; i < n; i++) {
		long f = say[i] ? field_index(q, w[i]) : 0;

		if (f < 0) {
			fault(rd->faults, "%s: %s %s: no field %s", rd->where,
			      say[i] > 0 ? "show" : "hide", w[i], w[i]);
			return 0;
		}
		if (say[i]) {
			q->shown[f] = say[i] > 0;
		}
	}
	return 1;
}

// Takes the word w of a part statement if it is flip, dnp or near, into
// q or pl; returns whether it is.
static int part_flag(const char *w, struct sch_part *q, struct place *pl)
{
	if (!strcmp(w, "flip")) {
		q->flip = 1;
	} else if (!strcmp(w, "dnp")) {
		q->dnp = 1;
	} else if (!strcmp(w, "near")) {
		pl->near = 1;
	} else {
		return 0;
	}
	return 1;
}

// Takes the word w of a part statement if it is flat or upright, into
// pl; returns 1 if it is, 0 if not, -1 on a fault, both said.
static int read_lie(struct reader *rd, const char *w, struct place *pl)
{
	int lie = 0;

	if (!strcmp(w, "flat")) {
		lie = FLAT;
	} else if (!strcmp(w, "upright")) {
		lie = UPRIGHT;
	} else {
		return 0;
	}
	if (pl->lie && pl->lie != lie) {
		fault(rd->faults, "%s: flat or upright, not both", rd->where);
		return -1;
	}
	pl->lie = lie;
	return 1;
}

// Reads the words of a field (field NAME VALUE), of show or hide NAME or
// of bom no of a part statement from w[*i] on, into q, a show (1) or
// hide (-1) marked in say at its name; *i is set to its last word.  Returns 1 if
// it is one, 0 if not, -1 on a fault.
static int field_word(struct reader *rd, char **w, int *i, struct sch_part *q,
		      signed char *say)
{
	int k = *i;

	if (!strcmp(w[k], "field")) {
		if (!read_field_words(rd, w, k, q)) {
			return -1;
		}
		*i = k + 2;
		return 1;
	}
	if (!strcmp(w[k], "show") || !strcmp(w[k], "hide")) {
		say[k + 1] = w[k][0] == 's' ? 1 : -1;
		*i = k + 1;
		return 1;
	}
	if (!strcmp(w[k], "bom")) {
		if (strcmp(w[k + 1], "no") != 0) {
			fault(rd->faults, "%s: bom takes no", rd->where);
			return -1;
		}
		q->nobom = 1;
		*i = k + 1;
		return 1;
	}
	return 0;
}

// Reads the words of a part statement past its name, w[2] .. w[n-1],
// into q and pl, its value into *value; marks in say each name a show
// (1) or hide (-1) word names.  Returns 0 on a fault.
static int read_part_words(struct reader *rd, char **w, int n,
			   struct sch_part *q, struct place *pl,
			   const char **value, signed char *say)
{
	for (int i = 2; i < n; i++) {
		int got = 0;

		if (part_flag(w[i], q, pl)) {
			continue;
		}
		got = read_lie(rd, w[i], pl);
		if (got < 0) {
			return 0;
		}
		if (got) {
			continue;
		}
		if (lacks_word(w, n, i)) {
			fault(rd->faults, "%s: %s needs a word after it",
			      rd->where, w[i]);
			return 0;
		}
		got = read_placement(rd, w, n, &i, pl);
		got = got ? got : field_word(rd, w, &i, q, say);
		if (got < 0) {
			return 0;
		}
		if (got) {
			continue;
		}
		if (!strcmp(w[i], "by")) {
			free(pl->by);
			pl->by = sch_strdup(w[++i]);
		} else if (!strcmp(w[i], "side")) {
			int sd = side_of(w[++i]);

			q->said_side = 1;
			q->side = sd >= 0 ? sd : dir_word(w[i]);
			if (q->side < 0) {
				fault(rd->faults,
				      "%s: side is right, up, left or down "
				      "(or above or below)",
				      rd->where);
				return 0;
			}
		} else if (!*value && dir_word(w[i]) < 0) {
			*value = w[i];
		} else {
			fault(rd->faults, "%s: what is %s?", rd->where, w[i]);
			return 0;
		}
	}
	return 1;
}

// The device of part q, of shape sh and value value (or NULL): of its
// pin table, if it has one; returns NULL on a fault.
static struct sch_device *
part_device(struct reader *rd, const struct sch_shape *sh, const char *value)
{
	char *table = value ? find_table(rd, value) : NULL;
	struct sch_device *dev = NULL;

	if (table) {
		dev = device(rd, rd->s->lib, rd->s->nlib, table, rd->where);
		free(table);
		if (dev->shape != sh) {
			fault(rd->faults, "%s: %s is drawn as %s, not %s",
			      rd->where, value, dev->shape->name, sh->name);
			return NULL;
		}
		return dev;
	}
	dev = device(rd, rd->s->lib, rd->s->nlib, sh->name, rd->where);
	for (size_t p = 0; p < sh->npin; p++) {
		if (!isdigit((unsigned char)dev->pnum[p][0])) {
			fault(rd->faults,
			      "%s: a %s needs a part number with a pin "
			      "table",
			      rd->where, sh->name);
			return NULL;
		}
	}
	return dev;
}

// Looks up the pin a part statement says to join by, by PIN, a pin of
// the part q itself by its name or number, into pl; returns 0 on a
// fault.
static int by_pin(struct reader *rd, const struct sch_part *q, struct place *pl)
{
	const struct sch_shape *sh = q->dev->shape;

	if (pl->kind != FROM && pl->kind != BETWEEN && pl->kind != OF) {
		fault(rd->faults,
		      "%s: by PIN goes with from, between, across or of",
		      rd->where);
		return 0;
	}
	for (pl->bypin = 0; pl->bypin < sh->npin; pl->bypin++) {
		if (!strcmp(sh->pin[pl->bypin].name, pl->by) ||
		    !strcmp(q->dev->pnum[pl->bypin], pl->by)) {
			return 1;
		}
	}
	fault(rd->faults, "%s: %s has no pin %s", rd->where, q->name, pl->by);
	return 0;
}

// Adds a part of a shape in units, q of the device of its first unit,
// placed as pl says:
// its first unit, of q's name, placed so, and each other, named
// PART:UNIT, placed by its unit statement, or not at all.
static void add_units(struct reader *rd, struct sch_part *q,
		      const struct place *pl)
{
	const struct sch_device *dev = q->dev->whole;
	size_t k = add_part(rd, q, pl);

	rd->s->part[k].first_unit = (long)k;
	for (size_t u = 1; u < dev->shape->nunit; u++) {
		struct sch_part r = *q;
		struct place up;
		size_t n = strlen(q->name) +
			   strlen(dev->unit[u]->shape->unitname) + 2;
		size_t j = 0;

		memset(&up, 0, sizeof up);
		up.kind = ROOT;
		up.dir = -1;
		up.line = q->line;
		up.scope = sch_strdup(pl->scope);
		r.name = sch_alloc(n);
		(void)snprintf(r.name, n, "%s:%s", q->name,
			       dev->unit[u]->shape->unitname);
		r.dev = dev->unit[u];
		r.nc = NULL;
		r.flip = r.mirror = 0;
		r.side = -1;
		r.said_side = 0;
		j = add_part(rd, &r, &up);
		rd->s->part[j].first_unit = (long)k;
		rd->dead[j] = 1; // Until its unit statement places it.
	}
}

// A unit statement: unit PART NAME [words of a part statement but its
// value and fields], placing that unit of the part, not its first.
static void read_unit(struct reader *rd, char **w, int n)
{
	struct scoped sn = { n >= 3 ? w[1] : "", rd->group_path };
	long k0 = n >= 3 ? seek(rd, sn, 0) : NOT_HERE;
	const struct sch_part *f = k0 >= 0 ? &rd->s->part[k0] : NULL;
	const struct sch_device *whole = f && f->dev->whole ? f->dev->whole :
							      NULL;
	struct sch_part t;
	struct place pl;
	const char *value = NULL;
	signed char *say = NULL;
	char **v = NULL;
	long k = -1;
	int ok = 0;

	if (n < 3) {
		fault(rd->faults, "%s: unit PART NAME ...", rd->where);
		return;
	}
	if (!f || f->first_unit != k0 || !whole) {
		fault(rd->faults, "%s: %s is no part of units here", rd->where,
		      w[1]);
		return;
	}
	for (size_t u = 1; u < whole->shape->nunit; u++) {
		if (!strcmp(whole->shape->unit[u]->unitname, w[2])) {
			k = k0 + (long)u;
		}
	}
	if (k < 0) {
		fault(rd->faults, "%s: %s has no unit %s but its first",
		      rd->where, w[1], w[2]);
		return;
	}
	if (!rd->dead[k]) {
		fault(rd->faults, "%s: unit %s of %s again", rd->where, w[2],
		      w[1]);
		return;
	}
	memset(&t, 0, sizeof t);
	memset(&pl, 0, sizeof pl);
	t.side = -1;
	pl.kind = ROOT;
	pl.dir = -1;
	pl.line = rd->line_no;
	pl.scope = sch_strdup(rd->group_path);
	// The words after the unit's name, as those after a part's name.
	v = (char **)sch_alloc((size_t)n * sizeof *v);
	v[0] = w[0];
	v[1] = w[1];
	for (int i = 3; i < n; i++) {
		v[i - 1] = w[i];
	}
	say = sch_alloc((size_t)n);
	ok = read_part_words(rd, v, n - 1, &t, &pl, &value, say);
	free(say);
	free((void *)v);
	if (ok && (value || t.nfield || t.dnp || t.nobom)) {
		fault(rd->faults,
		      "%s: a unit's value, fields, dnp and bom are its "
		      "part's",
		      rd->where);
		ok = 0;
	}
	if (ok && pl.near && pl.kind != FROM) {
		fault(rd->faults, "%s: near goes with from", rd->where);
		ok = 0;
	}
	if (ok && pl.lie) {
		fault(rd->faults,
		      "%s: flat and upright go with a part of two pins",
		      rd->where);
		ok = 0;
	}
	if (ok && pl.by && !by_pin(rd, &rd->s->part[k], &pl)) {
		ok = 0;
	}
	if (!ok) {
		free_draft(&t, &pl);
		return;
	}
	{
		struct sch_part *q = &rd->s->part[k];

		q->line = rd->line_no;
		q->side = t.side;
		q->said_side = t.said_side;
		q->flip = t.flip;
		if (q->flip && q->dev->shape->flip[0] < 0) {
			q->mirror = 1;
			q->flip = 0;
		}
		free(rd->places[k].scope);
		rd->places[k] = pl;
		rd->dead[k] = 0;
		for (size_t p = 0; p < q->dev->shape->npin; p++) {
			rd->pins[rd->base[k] + p].line = rd->line_no;
		}
	}
	{
		struct place none;

		memset(&none, 0, sizeof none);
		free_draft(&t, &none);
	}
}

static void read_part(struct reader *rd, struct sch_shape *sh, char **w, int n)
{
	struct sch_part q;
	struct place pl;
	const char *value = NULL;
	signed char *say = NULL;
	int ok = 0;

	memset(&q, 0, sizeof q);
	memset(&pl, 0, sizeof pl);
	q.side = -1;
	q.line = rd->line_no;
	pl.kind = ROOT;
	pl.dir = -1;
	pl.line = rd->line_no;
	if (n < 2) {
		fault(rd->faults, "%s: %s NAME ...", rd->where, w[0]);
		return;
	}
	pl.scope = sch_strdup(rd->group_path);
	q.name = in_path(rd, w[1]);
	if (part_named(rd, q.name) >= 0) {
		fault(rd->faults, "%s: part %s again", rd->where, q.name);
		free_draft(&q, &pl);
		return;
	}
	say = sch_alloc((size_t)n);
	ok = read_part_words(rd, w, n, &q, &pl, &value, say) &&
	     read_shown(rd, w, n, say, &q);
	free(say);
	if (!ok) {
		free_draft(&q, &pl);
		return;
	}
	if (value && !value_ok(sh, value)) {
		fault(rd->faults,
		      "%s: a %s's value is a number and its unit letter, %s",
		      rd->where, sh->name, units_told(sh));
		free_draft(&q, &pl);
		return;
	}
	if (value) {
		q.value = sch_strdup(value);
	}
	q.dev = part_device(rd, sh, value);
	if (!q.dev) {
		free_draft(&q, &pl);
		return;
	}
	if (q.dev->unit) {
		q.dev = q.dev->unit[0]; // The statement places the first unit.
	}
	if (q.flip && q.dev->shape->flip[0] < 0) {
		q.mirror = 1; // A shape without a flip pair is mirrored.
		q.flip = 0;
	}
	if (pl.by && !by_pin(rd, &q, &pl)) {
		free_draft(&q, &pl);
		return;
	}
	if (pl.lie && sh->npin != 2) {
		fault(rd->faults,
		      "%s: flat and upright go with a part of two pins",
		      rd->where);
		free_draft(&q, &pl);
		return;
	}
	if (pl.near && pl.kind != FROM) {
		fault(rd->faults, "%s: near goes with from", rd->where);
		free_draft(&q, &pl);
		return;
	}
	if (q.dev->whole) {
		add_units(rd, &q, &pl);
		return;
	}
	add_part(rd, &q, &pl);
}

// Whether the library has a symbol of the name.
static int is_symbol(struct reader *rd, const char *name)
{
	size_t n = strlen(name) + sizeof ".sym";
	char *file = sch_alloc(n);
	char *path = NULL;
	int found = 0;

	(void)snprintf(file, n, "%s.sym", name);

	path = lib_file(rd->s->lib, rd->s->nlib, file);
	found = path != NULL;
	free(file);
	free(path);
	return found;
}

// A statement of the kind to be carried out later, of the line and the
// group open now.
static struct later new_later(const struct reader *rd, int kind)
{
	struct later l = { kind, -1,   rd->line_no, { NULL, NULL },
			   NULL, NULL, -1,	    0,
			   0 };

	l.scope = sch_strdup(rd->group_path);
	return l;
}

static void push_later(struct reader *rd, const struct later *l)
{
	rd->laters = grow(rd->laters, rd->nlaters, sizeof *rd->laters);
	rd->laters[rd->nlaters++] = *l;
}

// group NAME: opens a group in the one open now.
static void read_group(struct reader *rd, const char *name)
{
	size_t len = strlen(rd->group_path);

	if (strchr(name, '.')) {
		fault(rd->faults, "%s: a name has no dot", rd->where);
		return;
	}
	if (len + strlen(name) + 2 > sizeof rd->group_path) {
		fault(rd->faults, "%s: the groups nest too deep", rd->where);
		return;
	}
	if (len) {
		rd->group_path[len++] = '.';
	}
	memcpy(rd->group_path + len, name, strlen(name) + 1);
	rd->depth++;
}

// end: closes the group open now.
static void read_end(struct reader *rd)
{
	char *dot = strrchr(rd->group_path, '.');

	if (!rd->depth) {
		fault(rd->faults, "%s: end of no group", rd->where);
		return;
	}
	if (dot) {
		*dot = 0;
	} else {
		*rd->group_path = 0;
	}
	rd->depth--;
}

// note TEXT: for the people and the agents that read the source, and
// for the viewer, which shows it by its group; layout TEXT alike, a
// brief for whoever lays out the board.
static void read_note(struct reader *rd, char **w, int n)
{
	struct sch_note nt;

	nt.group = rd->depth ? sch_strdup(rd->group_path) : NULL;
	nt.text = join(w + 1, n - 1);
	nt.line = rd->line_no;
	nt.layout = !strcmp(w[0], "layout");
	rd->s->note = grow(rd->s->note, rd->s->nnote, sizeof *rd->s->note);
	rd->s->note[rd->s->nnote++] = nt;
}

// port NAME PIN.  A port of the sheet is named alike on every page, and
// may stand at several pins: each is drawn, and they are one net; a port
// of a group stands for one pin.
static void read_port(struct reader *rd, char **w)
{
	struct alias al;

	al.name = rd->depth ? in_path(rd, w[1]) : sch_strdup(w[1]);
	for (size_t i = 0; rd->depth && i < rd->naliases; i++) {
		if (!strcmp(rd->aliases[i].name, al.name)) {
			fault(rd->faults, "%s: port %s again", rd->where,
			      al.name);
			free(al.name);
			return;
		}
	}
	al.ref = sch_strdup(w[2]);
	al.scope = sch_strdup(rd->group_path);
	al.depth = rd->depth;
	al.line = rd->line_no;
	al.pid = -1;
	rd->aliases = grow(rd->aliases, rd->naliases, sizeof *rd->aliases);
	rd->aliases[rd->naliases++] = al;
}

// class NAME PIN...: the net of each pin is of the class.
static void read_class(struct reader *rd, char **w, int n)
{
	if (!plain_word(w[1])) {
		fault(rd->faults, "%s: a class is a plain word, not %s",
		      rd->where, w[1]);
		return;
	}
	for (int i = 2; i < n; i++) {
		struct later l = new_later(rd, CLASS);

		l.ref[0] = sch_strdup(w[i]);
		l.name = sch_strdup(w[1]);
		push_later(rd, &l);
	}
}

// wire PIN to PIN [WAY] [straight].
static void read_wire(struct reader *rd, char **w, int n)
{
	struct later l;
	int side = -1;
	int straight = 0;

	for (int i = WIRE_WORDS - 1; i < n; i++) {
		if (!strcmp(w[i], "straight") && !straight) {
			straight = 1;
		} else if (dir_word(w[i]) >= 0 && side < 0) {
			side = dir_word(w[i]);
		} else {
			fault(rd->faults,
			      "%s: a wire keeps to the left, right, up or "
			      "down, and may be straight",
			      rd->where);
			return;
		}
	}
	l = new_later(rd, WIRE);
	l.side = side;
	l.straight = straight;
	l.ref[0] = sch_strdup(w[1]);
	l.ref[1] = sch_strdup(w[3]);
	push_later(rd, &l);
}

// Whether w[0] .. w[n-1] is a flag statement: ground at PIN, chassis at
// PIN, supply NAME at PIN [plain], global NAME at PIN or label NAME at
// PIN.
static int is_flag(char **w, int n)
{
	if (!strcmp(w[0], "ground") || !strcmp(w[0], "chassis")) {
		return n == 3 && !strcmp(w[1], "at");
	}
	if (!strcmp(w[0], "supply") && n == 5) {
		return !strcmp(w[2], "at") && !strcmp(w[4], "plain");
	}
	if (!strcmp(w[0], "supply") || !strcmp(w[0], "global") ||
	    !strcmp(w[0], "label")) {
		return n == 4 && !strcmp(w[2], "at");
	}
	return 0;
}

static void read_flag(struct reader *rd, char **w, int n)
{
	struct later l = new_later(rd, FLAG);
	const char *name = w[1];

	if (n < 4) {
		name = !strcmp(w[0], "ground") ? "GND" : "CHASSIS";
	}
	l.ref[0] = sch_strdup(w[n < 4 ? n - 1 : 3]);
	l.plain = n == 5;
	l.ref[1] = sch_strdup(w[0]);
	l.name = sch_strdup(name);
	push_later(rd, &l);
}

// A part statement, of a symbol of the library not a flag.
static void read_symbol(struct reader *rd, char **w, int n)
{
	struct sch_shape *sh = NULL;

	if (is_symbol(rd, w[0])) {
		sh = shape(rd, rd->s->lib, rd->s->nlib, w[0], rd->where);
	}
	if (sh && !sh->flag) {
		read_part(rd, sh, w, n);
	} else {
		fault(rd->faults, "%s: what is %s?", rd->where, w[0]);
	}
}

// A badge statement: badge WAY [of PART...], the side of its box where
// the note badges of the group open stand, and the parts whose box
// that is, each looked up once all are read.  One to a group.
static void read_badge(struct reader *rd, char **w, int n)
{
	struct sch_badge bd = { NULL, n > 1 ? side_of(w[1]) : -1, rd->line_no,
				NULL, 0 };

	if (!rd->depth) {
		fault(rd->faults, "%s: badge is said in a group", rd->where);
		return;
	}
	if (bd.way < 0 || (n > 2 && (n == 3 || strcmp(w[2], "of") != 0))) {
		fault(rd->faults,
		      "%s: badge takes left, right, above or below, and "
		      "then of and parts",
		      rd->where);
		return;
	}
	for (size_t i = 0; i < rd->s->nbadge; i++) {
		if (!strcmp(rd->s->badge[i].group, rd->group_path)) {
			fault(rd->faults,
			      "%s: group %s has a badge statement already "
			      "(line %d)",
			      rd->where, rd->group_path, rd->s->badge[i].line);
			return;
		}
	}
	bd.group = sch_strdup(rd->group_path);
	rd->s->badge = grow(rd->s->badge, rd->s->nbadge, sizeof *rd->s->badge);
	rd->s->badge[rd->s->nbadge++] = bd;
	for (int i = 3; i < n; i++) {
		struct later l = new_later(rd, BADGE);

		l.ref[0] = sch_strdup(w[i]);
		push_later(rd, &l);
	}
}

// A bus statement: bus NET above|below [left|right], of the group open,
// whose pins of the net NET are wired by one straight line on that side
// of them, its supply flag at the end said.
static void read_bus(struct reader *rd, char **w, int n)
{
	struct sch_bus b = { NULL, NULL, -1, rd->line_no, -1 };

	if (!rd->depth) {
		fault(rd->faults, "%s: bus is said in a group", rd->where);
		return;
	}
	if (n == 4 && !strcmp(w[3], "left")) {
		b.end = SCH_L;
	} else if (n == 4 && !strcmp(w[3], "right")) {
		b.end = SCH_R;
	}
	if ((n == 3 || b.end >= 0) && !strcmp(w[2], "above")) {
		b.way = SCH_U;
	} else if ((n == 3 || b.end >= 0) && !strcmp(w[2], "below")) {
		b.way = SCH_D;
	} else {
		fault(rd->faults, "%s: bus NET above|below [left|right]",
		      rd->where);
		return;
	}
	b.group = sch_strdup(rd->group_path);
	b.net = sch_strdup(w[1]);
	rd->s->bus = grow(rd->s->bus, rd->s->nbus, sizeof *rd->s->bus);
	rd->s->bus[rd->s->nbus++] = b;
}

// A centre statement: centre horizontal|vertical, of the group open,
// whose block the drawing stands midway across or up the free room
// beside it; low, at the bottom (or left end) of that room; centre
// horizontal over GROUP, its middle over that group's.  One to a group
// on each axis.
static void read_centre(struct reader *rd, char **w, int n)
{
	struct sch_centre c = { NULL, NULL, -1, rd->line_no, 0 };
	int over = 0;

	if (!rd->depth) {
		fault(rd->faults, "%s: centre is said in a group", rd->where);
		return;
	}
	if (n >= 2 && !strcmp(w[1], "horizontal")) {
		c.axis = 0;
	} else if (n >= 2 && !strcmp(w[1], "vertical")) {
		c.axis = 1;
	}
	if (c.axis >= 0 && n == 3 && !strcmp(w[2], "low")) {
		c.low = 1;
	} else if (c.axis == 0 && n == 4 && !strcmp(w[2], "over")) {
		over = 1;
	} else if (c.axis < 0 || n != 2) {
		fault(rd->faults,
		      "%s: centre horizontal [low | over GROUP] or "
		      "vertical [low]",
		      rd->where);
		return;
	}
	for (size_t i = 0; i < rd->s->ncentre; i++) {
		if (!strcmp(rd->s->centre[i].group, rd->group_path) &&
		    rd->s->centre[i].axis == c.axis) {
			fault(rd->faults,
			      "%s: group %s has a centre statement %s already "
			      "(line %d)",
			      rd->where, rd->group_path,
			      c.axis ? "vertical" : "horizontal",
			      rd->s->centre[i].line);
			return;
		}
	}
	c.over = over ? sch_strdup(w[3]) : NULL;
	c.group = sch_strdup(rd->group_path);
	rd->s->centre =
		grow(rd->s->centre, rd->s->ncentre, sizeof *rd->s->centre);
	rd->s->centre[rd->s->ncentre++] = c;
}

// Looks up the group each centre over statement names, from the group
// it is said in outwards: a group with a part placed, neither the group
// itself nor one round it or in it.
static void resolve_centres(struct reader *rd)
{
	for (size_t i = 0; i < rd->s->ncentre; i++) {
		struct sch_centre *c = &rd->s->centre[i];
		char *g = NULL;
		size_t n = 0;

		if (!c->over) {
			continue;
		}
		at_line(rd, c->line);
		g = group_of(rd, c->over, c->group);
		n = g ? strlen(g) - 1 : 0;
		if (!g) {
			fault(rd->faults, "%s: no group %s has a part",
			      rd->where, c->over);
		} else if (!strncmp(c->group, g, n + 1) ||
			   (!strncmp(c->group, g, n) && !c->group[n]) ||
			   (!strncmp(g, c->group, strlen(c->group)) &&
			    g[strlen(c->group)] == '.')) {
			fault(rd->faults,
			      "%s: group %s cannot stand over %s, which is "
			      "itself, round it or in it",
			      rd->where, c->group, c->over);
			free(g);
			g = NULL;
		} else {
			g[n] = 0;
		}
		free(c->over);
		c->over = g;
		if (!g) {
			c->axis = -1;
		}
	}
}

// An about statement: about PART..., the parts outside the group open
// that its notes speak of, each looked up once all are read.
static void read_about(struct reader *rd, char **w, int n)
{
	if (!rd->depth) {
		fault(rd->faults, "%s: about is said in a group", rd->where);
		return;
	}
	for (int i = 1; i < n; i++) {
		struct later l = new_later(rd, ABOUT);

		l.ref[0] = sch_strdup(w[i]);
		push_later(rd, &l);
	}
}

// align PART PART... horizontal|vertical|top|bottom|left|right, or
// align PART... WAY of PART: the edge the parts before of keep, the
// one facing PART.
static void read_align(struct reader *rd, char **w, int n)
{
	static const char *const how[] = { "horizontal", "vertical", "top",
					   "bottom",	 "left",     "right" };
	static const int near[4] = { ALIGN_LEFT, ALIGN_BOTTOM, ALIGN_RIGHT,
				     ALIGN_TOP };
	struct align_st a = {
		NULL, NULL, NULL, n - 2, -1, rd->line_no, NULL, -1
	};
	int of = n >= 5 && !strcmp(w[n - 2], "of");

	for (int i = 0; of && i < 4; i++) {
		a.way = strcmp(w[n - 3], way_name[i]) == 0 ? i : a.way;
	}
	if (a.way >= 0) {
		a.n = n - 3;
		a.how = near[a.way];
	}
	for (int i = 0; a.way < 0 && n >= 4 && i < ALIGN_RIGHT + 1; i++) {
		a.how = strcmp(w[n - 1], how[i]) == 0 ? i : a.how;
	}
	if (a.how < 0) {
		fault(rd->faults,
		      "%s: align PART PART... horizontal, vertical, top, "
		      "bottom, left or right, or align PART... WAY of PART",
		      rd->where);
		return;
	}
	a.name = (char **)sch_alloc((size_t)a.n * sizeof *a.name);
	for (int i = 0; i < a.n; i++) {
		a.name[i] = sch_strdup(
			w[a.way >= 0 && i == a.n - 1 ? n - 1 : i + 1]);
	}
	a.scope = sch_strdup(rd->group_path);
	rd->aligns = grow(rd->aligns, rd->naligns, sizeof *rd->aligns);
	rd->aligns[rd->naligns++] = a;
}

static void read_text(struct reader *rd, char **w, int n);

static void read_statement(struct reader *rd, char **w, int n)
{
	if (!strcmp(w[0], "group") && n == 2) {
		read_group(rd, w[1]);
	} else if (!strcmp(w[0], "end") && n == 1) {
		read_end(rd);
	} else if (!strcmp(w[0], "note") || !strcmp(w[0], "layout")) {
		read_note(rd, w, n);
	} else if (!strcmp(w[0], "port") && n == 3) {
		read_port(rd, w);
	} else if (!strcmp(w[0], "nc") && n == 2) {
		// A pin left unconnected on purpose.
		struct later l = new_later(rd, NC);

		l.ref[0] = sch_strdup(w[1]);
		push_later(rd, &l);
	} else if (!strcmp(w[0], "class") && n >= 3) {
		read_class(rd, w, n);
	} else if (!strcmp(w[0], "about") && n >= 2) {
		read_about(rd, w, n);
	} else if (!strcmp(w[0], "badge")) {
		read_badge(rd, w, n);
	} else if (!strcmp(w[0], "centre")) {
		read_centre(rd, w, n);
	} else if (!strcmp(w[0], "bus")) {
		read_bus(rd, w, n);
	} else if (!strcmp(w[0], "text")) {
		read_text(rd, w, n);
	} else if (!strcmp(w[0], "unit")) {
		read_unit(rd, w, n);
	} else if (!strcmp(w[0], "align")) {
		read_align(rd, w, n);
	} else if (!strcmp(w[0], "wire") && n >= 4 && n <= WIRE_WORDS + 1 &&
		   !strcmp(w[2], "to")) {
		read_wire(rd, w, n);
	} else if (!strcmp(w[0], "name") && n == 4 && !strcmp(w[2], "at")) {
		// The name of the net of a pin, written on its wire.
		struct later l = new_later(rd, NAME);

		l.ref[0] = sch_strdup(w[3]);
		l.name = sch_strdup(w[1]);
		push_later(rd, &l);
	} else if (is_flag(w, n)) {
		read_flag(rd, w, n);
	} else {
		read_symbol(rd, w, n);
	}
}

// A flag: the name of its shape, and the global name it gives.
struct flag_of {
	const char *flag;
	const char *name;
	int plain; // A supply said plain.
};

// The shape and the device of a label, of no file: its text alone, at
// the end of its one pin.
static void label_symbol(struct reader *rd)
{
	struct sch_shape *sh = NULL;
	struct sch_device *d = NULL;

	for (size_t i = 0; i < rd->lib->ndev; i++) {
		if (!strcmp(rd->lib->dev[i]->name, "label")) {
			return;
		}
	}
	sh = sch_alloc(sizeof *sh);
	sh->name = sch_strdup("label");
	sh->prefix = sch_strdup("X");
	sh->flag = sch_strdup("label");
	sh->pin = sch_alloc(sizeof *sh->pin);
	sh->pin[0].name = sch_strdup("1");
	sh->pin[0].dir = SCH_R;
	sh->npin = 1;
	sh->flip[0] = sh->flip[1] = -1;
	d = sch_alloc(sizeof *d);
	d->name = sh->name;
	d->prefix = sh->prefix;
	d->shape = sh;
	d->pnum = (char **)sch_alloc(sizeof *d->pnum);
	d->pnum[0] = sh->pin[0].name;
	rd->lib->shape = (struct sch_shape **)grow((void *)rd->lib->shape,
						   rd->lib->nshape,
						   sizeof *rd->lib->shape);
	rd->lib->shape[rd->lib->nshape++] = sh;
	rd->lib->dev = (struct sch_device **)grow(
		(void *)rd->lib->dev, rd->lib->ndev, sizeof *rd->lib->dev);
	rd->lib->dev[rd->lib->ndev++] = d;
}

// Whether pin i has a flag that joins the nets of the name: a global
// name, or, of a label, a label of the name.
static int joins_by_name(const struct reader *rd, size_t i, const char *name,
			 int label)
{
	const struct pinrec *o = &rd->pins[i];

	if (o->flagpart < 0) {
		return 0;
	}
	if (label) {
		return !strcmp(o->flag->flag, "label") &&
		       !strcmp(rd->s->part[o->flagpart].text, name);
	}
	return o->global && !strcmp(o->global, name);
}

// Puts a flag on a pin: a part of the flag's shape, and a global name;
// a label joins the labels of its name on the page, and names no net.
static void flag_pin(struct reader *rd, size_t pid, struct flag_of fo)
{
	const char *flag = fo.flag;
	const char *name = fo.name;
	struct pinrec *r = &rd->pins[pid];
	struct sch_part f;
	struct place pl;
	size_t k = 0;
	int label = !strcmp(flag, "label");

	if (r->flag) {
		fault(rd->faults, "%s: the pin has a flag already", rd->where);
		return;
	}
	if (label) {
		label_symbol(rd);
	}
	memset(&f, 0, sizeof f);
	memset(&pl, 0, sizeof pl);
	r->flag = shape(rd, rd->s->lib, rd->s->nlib, flag, rd->where);
	f.dev = device(rd, rd->s->lib, rd->s->nlib, flag, rd->where);
	if (fo.plain && tee(r->flag)) {
		r->tee_dev = f.dev;
		r->plain = 1;
	}
	f.name = sch_strdup(name);
	f.text = f.name;
	f.side = -1;
	f.line = rd->line_no;
	pl.kind = ROOT;
	k = add_part(rd, &f, &pl);
	r = &rd->pins[pid];
	r->flagpart = (long)k;
	if (!rd->s->part[r->part].dev->shape->flag) {
		rd->s->part[k].hung = (long)r->part;
	}
	r->global = label ? NULL : f.name;
	r->used = 1;
	rd->pins[rd->base[k]].used = 1;
	join_pins(rd, rd->base[k], pid, rd->line_no);
	for (size_t i = 0; i < rd->npins; i++) {
		if (i != pid && joins_by_name(rd, i, name, label)) {
			join_nets(rd, pid, i);
			break;
		}
	}
}

// text at PIN TEXT: TEXT printed on the wire of PIN, as a name
// statement writes a name, naming nothing; text TEXT, in a group: TEXT
// printed by the group's parts, as its title.
static void read_text(struct reader *rd, char **w, int n)
{
	if (n >= 4 && !strcmp(w[1], "at")) {
		struct later l = new_later(rd, TEXT);

		l.ref[0] = sch_strdup(w[2]);
		l.name = join(w + 3, n - 3);
		push_later(rd, &l);
	} else if (n >= 2 && rd->depth && strcmp(w[1], "at") != 0) {
		struct sch_text t;

		for (size_t i = 0; i < rd->s->ntext; i++) {
			if (!strcmp(rd->s->text[i].group, rd->group_path)) {
				fault(rd->faults,
				      "%s: the group has a text already "
				      "(line %d)",
				      rd->where, rd->s->text[i].line);
				return;
			}
		}
		t.group = sch_strdup(rd->group_path);
		t.text = join(w + 1, n - 1);
		t.line = rd->line_no;
		rd->s->text =
			grow(rd->s->text, rd->s->ntext, sizeof *rd->s->text);
		rd->s->text[rd->s->ntext++] = t;
	} else {
		fault(rd->faults,
		      "%s: text at PIN TEXT, or text TEXT inside a group",
		      rd->where);
	}
}

// Keeps the text statement l for the drawing, on the wire of pin pid.
static void text_pin(struct reader *rd, size_t pid, const struct later *l)
{
	struct sch_netname nn;

	nn.text = sch_strdup(l->name);
	nn.part = rd->pins[pid].part;
	nn.pin = rd->pins[pid].pin;
	nn.line = l->line;
	nn.note = 1;
	rd->s->netname =
		grow(rd->s->netname, rd->s->nnetname, sizeof *rd->s->netname);
	rd->s->netname[rd->s->nnetname++] = nn;
}

// Gives pin pid the name of the name statement l, and keeps the
// statement for the drawing; one name to a pin.
static void name_pin(struct reader *rd, size_t pid, const struct later *l)
{
	struct pinrec *r = &rd->pins[pid];
	struct sch_netname nn;

	if (r->named) {
		fault(rd->faults, "%s: the pin has a name already (line %d)",
		      rd->where, r->named_line);
		return;
	}
	r->named = l->name;
	r->named_line = l->line;
	nn.text = sch_strdup(l->name);
	nn.part = r->part;
	nn.pin = r->pin;
	nn.line = l->line;
	nn.note = 0;
	rd->s->netname =
		grow(rd->s->netname, rd->s->nnetname, sizeof *rd->s->netname);
	rd->s->netname[rd->s->nnetname++] = nn;
}

// Joins the nets of the pins of one name on the page, by name
// statements or labels, as labels of one name are joined; tells each
// named pin that no statement wires to anything.
static void join_named(struct reader *rd)
{
	for (size_t i = 0; i < rd->npins; i++) {
		const char *name = rd->pins[i].named;
		int wired = 0;

		if (!name) {
			continue;
		}
		for (size_t j = 0; j < rd->npins; j++) {
			if (j == i) {
				continue;
			}
			wired = wired || (set_of(rd, j) == set_of(rd, i) &&
					  rd->pins[j].used &&
					  !rd->s->part[rd->pins[j].part]
						   .dev->shape->flag);
			if ((rd->pins[j].named &&
			     !strcmp(rd->pins[j].named, name)) ||
			    joins_by_name(rd, j, name, 1)) {
				join_nets(rd, i, j);
			}
		}
		if (!wired) {
			at_line(rd, rd->pins[i].named_line);
			fault(rd->faults, "%s: name %s at a pin no wire leaves",
			      rd->where, name);
		}
	}
}

// Looks up the ports, which may stand for one another: -2 marks one
// whose name is not found (told once).
static void resolve_ports(struct reader *rd)
{
	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < rd->naliases; i++) {
			long p = 0;

			if (rd->aliases[i].pid != -1) {
				continue;
			}
			at_line(rd, rd->aliases[i].line);
			p = lookup(rd,
				   (struct scoped){ rd->aliases[i].ref,
						    rd->aliases[i].scope },
				   1);
			if (p != -1) {
				rd->aliases[i].pid = p;
				if (p >= 0) {
					rd->pins[p].used = 1;
				}
				more = 1;
			}
		}
	}
	for (size_t i = 0; i < rd->naliases; i++) {
		if (rd->aliases[i].pid == -1) {
			at_line(rd, rd->aliases[i].line);
			fault(rd->faults, "%s: port %s leads in a circle",
			      rd->where, rd->aliases[i].name);
		}
	}
}

// The part said with of PART, or of PART.PIN, the pin noted in pl; -2
// if neither is (the fault told).
static long of_part(struct reader *rd, struct place *pl)
{
	struct scoped sn = { pl->ref[0], pl->scope };
	long a = seek(rd, sn, 0);
	long p = a == NOT_HERE ? seek(rd, sn, 1) : NOT_HERE;

	if (p >= 0) {
		pl->onpin = 1;
		pl->opin = rd->pins[p].pin;
		return (long)rd->pins[p].part;
	}
	return p == -2 ? -2 : a == NOT_HERE ? lookup(rd, sn, 0) : a;
}

// Looks up the anchor of part k, and makes the joins it makes; a part
// whose anchor is not found is left out.
static void resolve_anchor(struct reader *rd, size_t k)
{
	struct place *pl = &rd->places[k];
	long a = 0;
	long b = 0;

	at_line(rd, pl->line);
	if (pl->kind == FROM || pl->kind == BETWEEN) {
		a = pin_of(rd, (struct scoped){ pl->ref[0], pl->scope });
	}
	if (pl->kind == BETWEEN) {
		b = pin_of(rd, (struct scoped){ pl->ref[1], pl->scope });
	}
	if (pl->kind == OF) {
		pl->group = group_of(rd, pl->ref[0], pl->scope);
		if (pl->group) {
			return;
		}
	}
	if (pl->kind == BESIDE) {
		a = lookup(rd, (struct scoped){ pl->ref[0], pl->scope }, 0);
	}
	if (pl->kind == OF) {
		a = of_part(rd, pl);
	}
	if (a < 0 || b < 0) {
		rd->dead[k] = 1;
		return;
	}
	if (pl->kind == FROM) {
		size_t e = entry_pin(rd, &rd->s->part[k], pl->dir, pl);

		pl->pid[0] = (size_t)a;
		if (e == (size_t)-1 || !lie_ok(rd, k)) {
			rd->dead[k] = 1;
			return;
		}
		join_pins(rd, rd->base[k] + e, pl->pid[0], pl->line);
		rd->pins[rd->base[k] + e].led = 1;
	} else if (pl->kind == BESIDE || pl->kind == OF) {
		pl->part = (size_t)a;
		if (pl->kind == OF) {
			return;
		}
		if (rd->s->part[pl->part].dev->shape !=
		    rd->s->part[k].dev->shape) {
			fault(rd->faults,
			      "%s: a part beside another is of its shape",
			      rd->where);
			rd->dead[k] = 1;
			return;
		}
		for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
			join_pins(rd, rd->base[k] + p, rd->base[pl->part] + p,
				  pl->line);
			rd->pins[rd->base[k] + p].led = 1;
		}
	} else if (pl->kind == BETWEEN) {
		pl->pid[0] = (size_t)a;
		pl->pid[1] = (size_t)b;
		if (rd->s->part[k].dev->shape->npin != 2) {
			fault(rd->faults,
			      "%s: only a part of two pins goes between",
			      rd->where);
			rd->dead[k] = 1;
			return;
		}
		// Its joining pin joins the first, its other the second.
		size_t e = joining_pin(&rd->s->part[k], pl, -1);

		join_pins(rd, rd->base[k] + e, pl->pid[0], pl->line);
		join_pins(rd, rd->base[k] + 1 - e, pl->pid[1], pl->line);
		rd->pins[rd->base[k]].led = rd->pins[rd->base[k] + 1].led = 1;
	}
}

// Carries out the wire or flag i; one whose pins are not found is left
// out.
// The part named sn, as seen from its scope, or the part of the pin so
// named; -1 (told) if there is neither.
static long part_or_pin(struct reader *rd, struct scoped sn)
{
	long q = part_in_scope(rd, sn);
	long p = 0;

	if (q >= 0) {
		return q;
	}
	p = pin_of(rd, sn);
	return p < 0 ? -1 : (long)rd->pins[p].part;
}

// The part named sn, as seen from its scope, or -1.
static long part_in_scope(struct reader *rd, struct scoped sn)
{
	long q = seek(rd, sn, 0);

	return q >= 0 ? q : -1;
}

// Records the part of the about statement l, of the group it is said
// in.
static void resolve_about(struct reader *rd, const struct later *l)
{
	long q = part_or_pin(rd, (struct scoped){ l->ref[0], l->scope });
	struct sch_about ab = { NULL, NULL };

	if (q < 0) {
		return;
	}
	ab.group = sch_strdup(l->scope);
	ab.part = sch_strdup(rd->s->part[q].name);
	rd->s->about = grow(rd->s->about, rd->s->nabout, sizeof *rd->s->about);
	rd->s->about[rd->s->nabout++] = ab;
}

// Records the part of a badge statement, l, with the badge of the
// group it is said in: a part of the group or one its about statements
// name, else a fault.
static void resolve_badge(struct reader *rd, const struct later *l)
{
	long q = part_or_pin(rd, (struct scoped){ l->ref[0], l->scope });
	size_t n = strlen(l->scope);
	struct sch_badge *bd = NULL;
	const char *name = NULL;
	int ok = 0;

	at_line(rd, l->line);
	for (size_t i = 0; i < rd->s->nbadge; i++) {
		if (!strcmp(rd->s->badge[i].group, l->scope)) {
			bd = &rd->s->badge[i];
		}
	}
	if (q < 0 || !bd) {
		return;
	}
	name = rd->s->part[q].name;
	ok = !strncmp(name, l->scope, n) && name[n] == '.';
	for (size_t i = 0; i < rd->s->nabout; i++) {
		ok = ok || (!strcmp(rd->s->about[i].group, l->scope) &&
			    !strcmp(rd->s->about[i].part, name));
	}
	if (!ok) {
		fault(rd->faults,
		      "%s: %s is no part of group %s and none its about "
		      "statements name",
		      rd->where, name, l->scope);
		return;
	}
	bd->part = (char **)grow((void *)bd->part, bd->npart, sizeof *bd->part);
	bd->part[bd->npart++] = sch_strdup(name);
}

static void resolve_later(struct reader *rd, size_t i)
{
	const struct later *l = &rd->laters[i];
	long a = 0;
	long b = 0;

	at_line(rd, l->line);
	rd->line_no = l->line;
	if (l->kind == ABOUT) {
		resolve_about(rd, l);
		return;
	}
	if (l->kind == BADGE) {
		return; // After every about statement: resolve_all.
	}
	a = pin_of(rd, (struct scoped){ l->ref[0], l->scope });
	if (l->kind == WIRE) {
		b = pin_of(rd, (struct scoped){ l->ref[1], l->scope });
	}
	if (a < 0 || b < 0) {
		return;
	}
	if (l->kind == WIRE) {
		struct sch_hint h;

		join_pins(rd, (size_t)a, (size_t)b, l->line);
		h.part[0] = rd->pins[a].part;
		h.pin[0] = rd->pins[a].pin;
		h.part[1] = rd->pins[b].part;
		h.pin[1] = rd->pins[b].pin;
		h.side = l->side;
		h.near = 0;
		h.straight = l->straight;
		h.line = l->line;
		rd->s->hint =
			grow(rd->s->hint, rd->s->nhint, sizeof *rd->s->hint);
		rd->s->hint[rd->s->nhint++] = h;
	} else if (l->kind == CLASS) {
		rd->laters[i].pid = a;
	} else if (l->kind == NC) {
		struct sch_part *q = &rd->s->part[rd->pins[a].part];

		if (!q->nc) {
			q->nc = sch_alloc(q->dev->shape->npin + 1);
		}
		q->nc[rd->pins[a].pin] = 1;
	} else if (l->kind == NAME) {
		name_pin(rd, (size_t)a, l);
	} else if (l->kind == TEXT) {
		text_pin(rd, (size_t)a, l);
	} else {
		flag_pin(rd, (size_t)a,
			 (struct flag_of){ l->ref[1], l->name, l->plain });
	}
}

// Gives each copy of a pin common to all units of a part, on a unit
// placed after the first, what no statement says of it itself, as the
// first unit's copy has it: nc, a flag of its own, or the wires of its
// set; and warns of a unit no unit statement places.
static void unit_copies(struct reader *rd)
{
	for (size_t j = 0; j < rd->s->npart; j++) {
		struct sch_part *q = &rd->s->part[j];
		long f = q->first_unit;
		const struct sch_part *o = f >= 0 ? &rd->s->part[f] : NULL;

		if (f < 0 || f == (long)j) {
			continue;
		}
		at_line(rd, q->line);
		rd->line_no = q->line;
		if (rd->dead[j]) {
			if (q->dev->shape->npin) {
				sch_warn("%s:%d: warning: unit %s of %s is "
					 "not placed",
					 rd->s->file, o->line,
					 q->dev->shape->unitname, o->name);
			}
			continue;
		}
		for (size_t p = 0; p < q->dev->shape->npin; p++) {
			size_t c = rd->base[j] + p;
			size_t e = 0;
			size_t op = 0;

			if (!q->dev->shape->common[p] || rd->pins[c].used ||
			    (q->nc && q->nc[p])) {
				continue;
			}
			while (strcmp(o->dev->shape->pin[e].name,
				      q->dev->shape->pin[p].name)) {
				e++;
			}
			op = rd->base[f] + e;
			if (o->nc && o->nc[e]) {
				if (!q->nc) {
					q->nc = sch_alloc(q->dev->shape->npin +
							  1);
				}
				q->nc[p] = 1;
			} else if (rd->pins[op].flagpart >= 0) {
				const struct sch_part *fl =
					&rd->s->part[rd->pins[op].flagpart];

				flag_pin(rd, c,
					 (struct flag_of){
						 fl->dev->shape->name, fl->text,
						 rd->pins[op].plain });
				q = &rd->s->part[j];
				o = &rd->s->part[f];
			} else if (rd->pins[op].used) {
				join_nets(rd, c, op);
				rd->pins[set_of(rd, c)].set = set_of(rd, op);
			}
		}
	}
}

// The name the net of pin i has by a flag or a name statement, or NULL.
static const char *named_by(struct reader *rd, size_t i)
{
	size_t r = root(rd, i);

	for (size_t j = 0; j < rd->npins; j++) {
		if (root(rd, j) == r && rd->pins[j].global) {
			return rd->pins[j].global;
		}
	}
	for (size_t j = 0; j < rd->npins; j++) {
		if (root(rd, j) == r && rd->pins[j].named) {
			return rd->pins[j].named;
		}
	}
	return NULL;
}

// Puts each copy of a pin common to all units of a part, on a unit
// placed after the first, on the net of the first unit's copy, where
// both are on nets: one pin of the package, each copy wired as its
// statements say.  Copies on nets of two names are a fault.
static void unit_nets(struct reader *rd)
{
	for (size_t j = 0; j < rd->s->npart; j++) {
		const struct sch_part *q = &rd->s->part[j];
		long f = q->first_unit;

		if (f < 0 || f == (long)j || rd->dead[j]) {
			continue;
		}
		for (size_t p = 0; p < q->dev->shape->npin; p++) {
			const struct sch_part *o = &rd->s->part[f];
			const char *pin = q->dev->shape->pin[p].name;
			size_t c = rd->base[j] + p;
			size_t op = rd->base[f];
			const char *a = NULL;
			const char *b = NULL;

			if (!q->dev->shape->common[p] || !rd->pins[c].used) {
				continue;
			}
			while (strcmp(o->dev->shape->pin[op - rd->base[f]].name,
				      pin)) {
				op++;
			}
			if (!rd->pins[op].used || root(rd, c) == root(rd, op)) {
				continue;
			}
			a = named_by(rd, op);
			b = named_by(rd, c);
			if (a && b && strcmp(a, b) != 0) {
				at_line(rd, q->line);
				fault(rd->faults,
				      "%s: pin %s of %s is on nets %s and %s",
				      rd->where, pin, o->name, a, b);
				continue;
			}
			join_nets(rd, c, op);
		}
	}
}

// Looks up every name, now that all are known: the ports (which may
// stand for one another), the anchors of the parts, the wires and the
// flags.
static void resolve_all(struct reader *rd)
{
	resolve_ports(rd);
	for (size_t k = 0; k < rd->s->npart; k++) {
		resolve_anchor(rd, k);
	}
	for (size_t i = 0; i < rd->nlaters; i++) {
		resolve_later(rd, i);
	}
	for (size_t i = 0; i < rd->nlaters; i++) {
		if (rd->laters[i].kind == BADGE) {
			resolve_badge(rd, &rd->laters[i]);
		}
	}
	resolve_centres(rd);
	unit_copies(rd);
	// The ports of the sheet are drawn, as flags.
	for (size_t i = 0; i < rd->naliases; i++) {
		if (!rd->aliases[i].depth && rd->aliases[i].pid >= 0) {
			at_line(rd, rd->aliases[i].line);
			rd->line_no = rd->aliases[i].line;
			flag_pin(rd, (size_t)rd->aliases[i].pid,
				 (struct flag_of){ "port", rd->aliases[i].name,
						   0 });
		}
	}
	join_named(rd);
	unit_nets(rd);
}

// Leaves the value off each ferrite of the kind the page uses most; its
// designator stays.
// Whether part o is a ferrite of the value and fields of q.
static int same_ferrite(const struct sch_part *o, const struct sch_part *q)
{
	if (strcmp(o->dev->shape->name, "ferrite") != 0 ||
	    strcmp(o->value ? o->value : "", q->value ? q->value : "") != 0 ||
	    o->nfield != q->nfield || o->dnp != q->dnp) {
		return 0;
	}
	for (size_t i = 0; i < q->nfield; i++) {
		long f = field_index(o, q->field[2 * i]);

		if (f < 0 ||
		    strcmp(o->field[(2 * f) + 1], q->field[(2 * i) + 1]) != 0) {
			return 0;
		}
	}
	return 1;
}

// Warns of each ground that stands between its pin and the turn of the
// wire said to another pin of its part, finding no room past it.
static void tell_tie_short(const struct reader *rd)
{
	for (size_t i = 0; i < rd->npins; i++) {
		const struct pinrec *r = &rd->pins[i];
		const struct sch_part *q = &rd->s->part[r->part];
		long t = tie_of(rd, i);

		if (!r->tie_short || t < 0 || r->flagpart < 0 ||
		    !rd->placed[r->part]) {
			continue;
		}
		sch_warn("%s:%d: warning: the %s on %s.%s finds no room past "
			 "the turn of its wire to %s.%s, so it stands between",
			 rd->s->file, rd->s->part[r->flagpart].line,
			 r->flag->flag, q->name,
			 q->dev->shape->pin[r->pin].name, q->name,
			 q->dev->shape->pin[rd->pins[t].pin].name);
	}
}

static void common_ferrite(struct reader *rd)
{
	size_t best = 0;
	size_t most = 0;

	for (size_t i = 0; i < rd->s->npart; i++) {
		size_t n = 0;
		const struct sch_part *q = &rd->s->part[i];

		if (strcmp(q->dev->shape->name, "ferrite") != 0) {
			continue;
		}
		for (size_t j = 0; j < rd->s->npart; j++) {
			if (same_ferrite(&rd->s->part[j], q)) {
				n++;
			}
		}
		if (n > most) {
			most = n;
			best = i;
		}
	}
	for (size_t j = 0; most && j < rd->s->npart; j++) {
		const struct sch_part *q = &rd->s->part[best];
		struct sch_part *o = &rd->s->part[j];

		if (same_ferrite(o, q)) {
			o->novalue = 1;
		}
	}
}

// Gives net t, of the pins of root r, its class: of its class
// statements, or power if a supply or ground flag is on it.  A second
// class is a fault, told once.
static void net_class(struct reader *rd, struct sch_net *t, size_t r,
		      const char *power)
{
	const char *c = power;
	int told = 0;

	for (size_t i = 0; i < rd->nlaters; i++) {
		const struct later *l = &rd->laters[i];

		if (l->kind != CLASS || l->pid < 0 ||
		    root(rd, (size_t)l->pid) != r) {
			continue;
		}
		if (c && strcmp(c, l->name) != 0) {
			if (!told) {
				fault(rd->faults,
				      "%s:%d: net %s is of class %s and of "
				      "class %s",
				      rd->s->file, l->line, t->name, c,
				      l->name);
			}
			told = t->clash = 1;
			continue;
		}
		c = l->name;
		if (!t->class_line) {
			t->class_line = l->line;
		}
	}
	t->klass = c ? sch_strdup(c) : NULL;
}

// Makes the nets: the pins joined, each set that has two pins or a flag.
// A net takes its global name, or the name of its outermost port, or the
// name of its first pin.  Its pins are wired by the sets the statements
// join them in: where flags of one name join several sets, each is
// wired by itself, to its own flag.  In a set, each pin with a flag and
// the flag make a group of their own; the other pins make one group
// with the first of them, wherever it stands among them.
// A net being made: the net, its name so far, the depth of the port it
// is named after, its pins, and whether a flag is on it and one of
// supply or ground; the name a name statement gives it, if any, and the
// line of that statement.
struct net_draft {
	struct sch_net t;
	const char *name;
	int best;
	size_t n;
	int flagged, power;
	const char *local;
	int local_line;
};

// Adds an end to the net t.
static void add_end(struct sch_net *t, struct sch_end e)
{
	t->end = grow(t->end, t->nend, sizeof *t->end);
	t->end[t->nend++] = e;
}

// The name pin pj of the net nd gives: its global name, or the name of
// its outermost port.
static void name_by_pin(struct reader *rd, struct net_draft *nd, size_t j)
{
	const struct pinrec *pj = &rd->pins[j];

	if (pj->named) {
		if (nd->local && strcmp(nd->local, pj->named) != 0) {
			fault(rd->faults,
			      "%s:%d: names %s and %s are of one net",
			      rd->s->file, pj->named_line, nd->local,
			      pj->named);
		}
		nd->local = pj->named;
		nd->local_line = pj->named_line;
	}
	if (pj->global) {
		if (nd->t.global && strcmp(nd->name, pj->global) != 0) {
			fault(rd->faults, "%s: nets %s and %s are joined",
			      rd->s->file, nd->name, pj->global);
		}
		nd->name = pj->global;
		nd->t.global = 1;
	}
	for (size_t k = 0; !nd->t.global && k < rd->naliases; k++) {
		if (rd->aliases[k].pid == (long)j &&
		    rd->aliases[k].depth < nd->best) {
			nd->best = rd->aliases[k].depth;
			nd->name = rd->aliases[k].name;
		}
	}
}

// Whether a wire statement is said from or to pin j.
static int said_wired(const struct reader *rd, size_t j)
{
	const struct pinrec *pj = &rd->pins[j];

	for (size_t h = 0; h < rd->s->nhint; h++) {
		const struct sch_hint *w = &rd->s->hint[h];

		for (int e = 0; w->line > 0 && e < 2; e++) {
			if (w->part[e] == pj->part && w->pin[e] == pj->pin) {
				return 1;
			}
		}
	}
	return 0;
}

// Adds pin j to the net nd; *group is the next group free.  A pin with
// a flag stands apart with it, in a group of its own, where another pin
// of its set has a flag already, unless a wire is said to it: that wire
// is drawn, so it stays with the rest.
static void add_net_pin(struct reader *rd, struct net_draft *nd, size_t j,
			int *group)
{
	const struct pinrec *pj = &rd->pins[j];
	struct pinrec *set = &rd->pins[set_of(rd, j)];
	int g = 0;

	nd->n++;
	nd->flagged = nd->flagged || pj->flag != NULL;
	nd->power = nd->power || power_flag(pj);
	name_by_pin(rd, nd, j);
	if (rd->s->part[pj->part].dev->shape->flag) {
		return; // With the pin it flags, below.
	}
	if (pj->flag && set->rflag && !said_wired(rd, j)) {
		g = (*group)++;
	} else {
		// The first pin with a flag joins the other pins of its
		// set, those before it too.
		if (set->rest < 0) {
			set->rest = (*group)++;
		}
		g = set->rest;
		set->rflag = set->rflag || pj->flag;
	}
	add_end(&nd->t, (struct sch_end){ pj->part, pj->pin, pj->flag, g });
	if (pj->flagpart >= 0) {
		add_end(&nd->t,
			(struct sch_end){ (size_t)pj->flagpart, 0, NULL, g });
	}
}

// The name of a net of no global name or port: that of pin i.
static char *pin_net_name(const struct reader *rd, size_t i)
{
	const struct sch_part *q = &rd->s->part[rd->pins[i].part];
	const char *pin = q->dev->shape->pin[rd->pins[i].pin].name;
	size_t n = strlen(q->name) + strlen(pin) + 2;
	char *s = sch_alloc(n);

	(void)snprintf(s, n, "%s.%s", q->name, pin);
	return s;
}

static void make_nets(struct reader *rd)
{
	size_t *done = sch_alloc((rd->npins + 1) * sizeof *done);
	int group = 0;

	for (size_t i = 0; i < rd->npins; i++) {
		size_t r = root(rd, i);
		struct net_draft nd;

		if (!rd->pins[i].used || done[r]) {
			continue;
		}
		done[r] = 1;
		memset(&nd, 0, sizeof nd);
		nd.best = DEPTH_NONE;
		nd.t.line = rd->pins[i].line;
		for (size_t j = 0; j < rd->npins; j++) {
			if (rd->pins[j].used && root(rd, j) == r) {
				add_net_pin(rd, &nd, j, &group);
			}
		}
		if (nd.n < 2 && !nd.flagged) {
			free(nd.t.end);
			continue;
		}
		if (nd.local && nd.t.global) {
			fault(rd->faults,
			      "%s:%d: name %s is of net %s, named by a flag",
			      rd->s->file, nd.local_line, nd.local, nd.name);
		} else if (nd.local) {
			nd.name = nd.local;
		}
		nd.t.name = nd.name ? sch_strdup(nd.name) : pin_net_name(rd, i);
		net_class(rd, &nd.t, r, nd.power ? "power" : NULL);
		rd->s->net = grow(rd->s->net, rd->s->nnet, sizeof *rd->s->net);
		rd->s->net[rd->s->nnet++] = nd.t;
	}
	free(done);
}

// Tells a label of the page that no other of its name joins, and gives
// each label the name of its net, which the drawing draws it of; its
// text stays.
static void label_nets(struct reader *rd)
{
	struct sch *s = rd->s;

	for (size_t k = 0; k < s->npart; k++) {
		struct sch_part *q = &s->part[k];
		size_t n = 0;

		if (!q->dev->shape->flag ||
		    strcmp(q->dev->shape->flag, "label") != 0) {
			continue;
		}
		for (size_t j = 0; j < s->npart; j++) {
			n += s->part[j].dev == q->dev &&
			     !strcmp(s->part[j].text, q->text);
		}
		for (size_t j = 0; j < s->nnetname; j++) {
			n += !strcmp(s->netname[j].text, q->text);
		}
		if (n < 2) {
			sch_warn("%s:%d: warning: label %s is alone on page %d",
				 s->file, q->line, q->text, s->page);
		}
		for (size_t i = 0; i < s->nnet; i++) {
			for (size_t e = 0; e < s->net[i].nend; e++) {
				if (s->net[i].end[e].part == k) {
					q->name = sch_strdup(s->net[i].name);
				}
			}
		}
	}
}

// Warns of each part of two pins hung from a pin whose joining pin has
// a flag of a net (ground, chassis, supply, global) and whose other pin
// is on nothing, not nc: the flag was meant for the other pin, or the
// part hangs by the wrong one.
static void tell_misjoined(struct reader *rd)
{
	const struct sch *s = rd->s;

	for (size_t k = 0; k < s->npart; k++) {
		const struct sch_part *q = &s->part[k];
		const struct place *pl = &rd->places[k];
		const struct pinrec *e = NULL;
		const struct pinrec *o = NULL;
		const struct pinrec *at = NULL;
		const char *kind = NULL;

		if (pl->kind != FROM || rd->dead[k] ||
		    q->dev->shape->npin != 2) {
			continue;
		}
		// e the pin the part was placed by if the first is, else
		// the second; o the other.
		size_t first = rd->base[k];
		size_t by = rd->pins[first].led ? first : first + 1;

		e = &rd->pins[by];
		o = &rd->pins[by == first ? first + 1 : first];
		kind = e->flag ? e->flag->flag : NULL;
		if (!e->led || o->used || (q->nc && q->nc[o->pin]) || !kind ||
		    !strcmp(kind, "label") || !strcmp(kind, "port") ||
		    e->flagpart < 0) {
			continue;
		}
		at = &rd->pins[pl->pid[0]];
		sch_warn("%s:%d: warning: %s hangs from %s.%s by its pin %s, "
			 "which has the %s flag %s, and its pin %s is on "
			 "nothing: hang it by %s, or flag that pin",
			 s->file, q->line, q->name, s->part[at->part].name,
			 s->part[at->part].dev->shape->pin[at->pin].name,
			 q->dev->shape->pin[e->pin].name, kind,
			 s->part[e->flagpart].text,
			 q->dev->shape->pin[o->pin].name,
			 q->dev->shape->pin[o->pin].name);
	}
}

// Gives each part its designator: its prefix and the page number times
// 100 plus its count among the parts of that prefix; times 1000 on
// every page of a file with a page that holds over 99 parts of one
// prefix.
static void designate(struct reader *rd, struct sch *s)
{
	int refs = rd->wide ? WIDE_REFS : PAGE_REFS;

	for (size_t i = 0; i < s->npart; i++) {
		struct sch_part *q = &s->part[i];
		int k = 1;
		size_t n = 0;

		if (q->dev->shape->flag || q->dev->shape->drawing) {
			continue; // No part: no designator.
		}
		if (q->first_unit >= 0 && q->first_unit != (long)i) {
			q->ref = sch_strdup(s->part[q->first_unit].ref);
			continue; // A unit: its part's designator.
		}
		for (size_t j = 0; j < i; j++) {
			const struct sch_shape *o = s->part[j].dev->shape;
			long f = s->part[j].first_unit;

			k += !o->flag && !o->drawing &&
			     (f < 0 || f == (long)j) &&
			     !strcmp(s->part[j].dev->prefix, q->dev->prefix);
		}
		if (k > refs - 1) {
			fault(rd->faults, "%s: more than %d parts of prefix %s",
			      s->file, refs - 1, q->dev->prefix);
		}
		n = strlen(q->dev->prefix) + REF_NUMBER_LEN;
		q->ref = sch_alloc(n);
		(void)snprintf(q->ref, n, "%s%d", q->dev->prefix,
			       (s->page * refs) + k);
	}
}

// Frees what the reading of a page keeps only for itself.
static void forget(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		free(rd->places[k].ref[0]);
		free(rd->places[k].ref[1]);
		free(rd->places[k].by);
		free(rd->places[k].scope);
		free(rd->places[k].group);
	}
	for (size_t i = 0; i < rd->naliases; i++) {
		free(rd->aliases[i].name);
		free(rd->aliases[i].ref);
		free(rd->aliases[i].scope);
	}
	for (size_t i = 0; i < rd->nlaters; i++) {
		free(rd->laters[i].ref[0]);
		free(rd->laters[i].ref[1]);
		free(rd->laters[i].scope);
		free(rd->laters[i].name);
	}
	for (size_t i = 0; i < rd->ncount; i++) {
		free(rd->count_prefix[i]);
	}
	free((void *)rd->count_prefix);
	free(rd->count);
	rd->count_prefix = NULL;
	rd->count = NULL;
	rd->ncount = 0;
	free(rd->pins);
	free(rd->base);
	free(rd->placed);
	free(rd->besides);
	free(rd->dead);
	free(rd->anchor_of);
	free(rd->along_of);
	free(rd->places);
	free(rd->unit);
	free(rd->laid);
	free(rd->seed);
	free(rd->row_of);
	free(rd->lift);
	free(rd->row_base);
	rd->row_of = NULL;
	rd->lift = rd->row_base = NULL;
	free(rd->in_align);
	for (size_t i = 0; i < rd->naligns; i++) {
		for (int j = 0; j < rd->aligns[i].n; j++) {
			free(rd->aligns[i].name[j]);
		}
		free((void *)rd->aligns[i].name);
		free(rd->aligns[i].part);
		free(rd->aligns[i].pin);
		free(rd->aligns[i].scope);
	}
	free(rd->aligns);
	rd->aligns = NULL;
	rd->naligns = 0;
	rd->in_align = NULL;
	free(rd->aliases);
	free(rd->laters);
	rd->pins = NULL;
	rd->base = NULL;
	rd->placed = rd->besides = rd->dead = rd->along_of = NULL;
	rd->anchor_of = NULL;
	rd->places = NULL;
	rd->unit = NULL;
	rd->aliases = NULL;
	rd->laters = NULL;
	rd->npins = rd->naliases = rd->nlaters = 0;
}

// The value of a part statement w[0] .. w[n-1], its first word past
// the name that is no other word of the statement, or NULL.
static const char *value_word(char **w, int n)
{
	for (int i = 2; i < n; i++) {
		if (!strcmp(w[i], "show") || !strcmp(w[i], "hide") ||
		    !strcmp(w[i], "side") || !strcmp(w[i], "beside") ||
		    !strcmp(w[i], "by") || !strcmp(w[i], "bom")) {
			i++;
		} else if (!strcmp(w[i], "field")) {
			i += 2;
		} else if (!strcmp(w[i], "between")) {
			i += 4;
		} else if (!strcmp(w[i], "across")) {
			i += 3;
		} else if (dir_word(w[i]) >= 0) {
			i += 2;
		} else if (strcmp(w[i], "flip") != 0 &&
			   strcmp(w[i], "dnp") != 0 &&
			   strcmp(w[i], "near") != 0 &&
			   strcmp(w[i], "flat") != 0 &&
			   strcmp(w[i], "upright") != 0 &&
			   strcmp(w[i], "bottom") != 0) {
			return w[i];
		}
	}
	return NULL;
}

// Counts the statement w[0] .. w[n-1] of any page of the file, if it is
// a part statement, among the parts of its prefix on its page: a page
// with over 99 of one makes the designators of the whole file wide.
// Every page read counts the whole file alike, so all number alike.
static void count_part(struct reader *rd, char **w, int n)
{
	static const char *const said[] = {
		"group", "end",	   "note",   "port",  "nc",    "class",
		"about", "wire",   "field",  "title", "sheet", "scale",
		"badge", "layout", "centre", "bus",   "unit",  "text"
	};
	const struct sch_shape *sh = NULL;
	const char *value = NULL;
	const char *prefix = NULL;
	char *table = NULL;
	size_t i = 0;

	for (i = 0; i < sizeof said / sizeof *said; i++) {
		if (!strcmp(w[0], said[i])) {
			return;
		}
	}
	if (n < 2 || !is_symbol(rd, w[0])) {
		return;
	}
	sh = shape(rd, rd->s->lib, rd->s->nlib, w[0], rd->where);
	if (sh->flag || sh->drawing) {
		return;
	}
	value = value_word(w, n);
	table = value ? find_table(rd, value) : NULL;
	prefix = sh->prefix;
	if (table) {
		prefix = device(rd, rd->s->lib, rd->s->nlib, table, rd->where)
				 ->prefix;
		free(table);
	}
	for (i = 0; i < rd->ncount && strcmp(rd->count_prefix[i], prefix) != 0;
	     i++) {
	}
	if (i == rd->ncount) {
		rd->count_prefix = (char **)grow((void *)rd->count_prefix, i,
						 sizeof *rd->count_prefix);
		rd->count = grow(rd->count, i, sizeof *rd->count);
		rd->count_prefix[i] = sch_strdup(prefix);
		rd->count[i] = 0;
		rd->ncount++;
	}
	rd->wide = rd->wide || ++rd->count[i] > PAGE_REFS - 1;
}

// A page being read: its index k, whether a port statement is open, and
// the statements before the first page.
struct page_read {
	size_t k;
	int open;
	int before;
};

// Notes a page statement, page NAME, among the pages of the file,
// numbered by its place among them; the page read checks its words.
// The page read checks its words: the one that ps reads.
static void add_page(struct reader *rd, char **w, int n,
		     const struct page_read *ps)
{
	struct sch *s = rd->s;
	int read = s->npages == ps->k;
	struct sch_page pg;
	int num = 0;

	memset(&pg, 0, sizeof pg);
	pg.line = rd->line_no;
	pg.name = sch_strdup(n == 2 ? w[1] : "");
	pg.num = (int)s->npages + 1;
	if (n != 2 || integer(w[1], &num)) {
		if (read) {
			fault(rd->faults, "%s: page NAME, a name and no number",
			      rd->where);
		}
	} else if (strchr(w[1], '.') && read) {
		fault(rd->faults, "%s: a name has no dot", rd->where);
	} else if (pg.num > PAGE_REFS - 1 && read) {
		fault(rd->faults, "%s: more than 99 pages", rd->where);
	}
	s->pages = grow(s->pages, s->npages, sizeof *s->pages);
	s->pages[s->npages++] = pg;
}

// Notes a sheet port of the page pg, a port outside any group, by the
// words of a statement; open counts the groups open.
static void note_port(const struct reader *rd, struct sch_page *pg, char **w,
		      int n, int *open)
{
	if (!strcmp(w[0], "group") && n == 2) {
		(*open)++;
	} else if (!strcmp(w[0], "end") && n == 1 && *open) {
		(*open)--;
	} else if (!strcmp(w[0], "port") && n == 3 && !*open) {
		for (size_t i = 0; i < pg->nport; i++) {
			if (!strcmp(pg->port[i], w[1])) {
				return;
			}
		}
		pg->port = (char **)grow((void *)pg->port, pg->nport,
					 sizeof *pg->port);
		pg->port_line =
			grow(pg->port_line, pg->nport, sizeof *pg->port_line);
		pg->port[pg->nport] = sch_strdup(w[1]);
		pg->port_line[pg->nport++] = rd->line_no;
	}
}

// Notes the name a statement of the page pg gives a net, by its words:
// of a name statement, or of a flag.
static void note_names(const struct reader *rd, struct sch_page *pg, char **w,
		       int n)
{
	const char *f = NULL;

	if (!strcmp(w[0], "name") && n == 4 && !strcmp(w[2], "at")) {
		pg->named = (char **)grow((void *)pg->named, pg->nnamed,
					  sizeof *pg->named);
		pg->named_line = grow(pg->named_line, pg->nnamed,
				      sizeof *pg->named_line);
		pg->named[pg->nnamed] = sch_strdup(w[1]);
		pg->named_line[pg->nnamed++] = rd->line_no;
		return;
	}
	if (!is_flag(w, n) || !strcmp(w[0], "label")) {
		return;
	}
	f = n >= 4 ? w[1] : !strcmp(w[0], "ground") ? "GND" : "CHASSIS";
	pg->flagname = (char **)grow((void *)pg->flagname, pg->nflagname,
				     sizeof *pg->flagname);
	pg->flagname[pg->nflagname++] = sch_strdup(f);
}

// Whether name is among the n names of the list l.
static int listed(char *const *l, size_t n, const char *name)
{
	for (size_t i = 0; i < n; i++) {
		if (!strcmp(l[i], name)) {
			return 1;
		}
	}
	return 0;
}

// Tells the faults of the names that name statements give: one said on
// two pages, one a flag or a port of the sheet gives too, and one that
// begins as the name of a page, as the names of the wired nets do.
static void check_named(struct reader *rd, const struct sch *s)
{
	for (size_t j = 0; j < s->npages; j++) {
		const struct sch_page *b = &s->pages[j];

		for (size_t k = 0; k < b->nnamed; k++) {
			const char *nm = b->named[k];
			int line = b->named_line[k];

			for (size_t i = 0; i < s->npages; i++) {
				const struct sch_page *a = &s->pages[i];
				size_t pn = strlen(a->name);

				if (i < j && listed(a->named, a->nnamed, nm)) {
					fault(rd->faults,
					      "%s:%d: name %s is said on page "
					      "%d too",
					      s->file, line, nm, a->num);
				}
				if (listed(a->flagname, a->nflagname, nm) ||
				    listed(a->port, a->nport, nm)) {
					fault(rd->faults,
					      "%s:%d: name %s is the name of a "
					      "flag or a port on page %d",
					      s->file, line, nm, a->num);
				}
				if (*a->name && !strncmp(nm, a->name, pn) &&
				    nm[pn] == '.') {
					fault(rd->faults,
					      "%s:%d: name %s begins as the "
					      "name of page %d",
					      s->file, line, nm, a->num);
				}
			}
		}
	}
}

// Tells the faults of the pages of the file: a name of a page twice, and, as a warning, a sheet port on one page alone.
// The first page of s that gives a Rev, or NULL.
static const struct sch_page *rev_page(const struct sch *s)
{
	for (size_t j = 0; j < s->npages; j++) {
		if (s->pages[j].rev) {
			return &s->pages[j];
		}
	}
	return NULL;
}

// The Rev of the pages must agree; a page with none, when another has
// one, is a fault.
static void check_rev(struct reader *rd, const struct sch *s)
{
	const struct sch_page *first = rev_page(s);

	for (size_t j = 0; first && j < s->npages; j++) {
		const struct sch_page *b = &s->pages[j];

		if (!b->rev) {
			fault(rd->faults,
			      "%s:%d: page %s has no Rev; line %d "
			      "has Rev %s",
			      s->file, b->line, b->name, first->rev_line,
			      first->rev);
		} else if (strcmp(b->rev, first->rev) != 0) {
			fault(rd->faults, "%s:%d: Rev %s; line %d has Rev %s",
			      s->file, b->rev_line, b->rev, first->rev_line,
			      first->rev);
		}
	}
}

static void check_pages(struct reader *rd, struct sch *s)
{
	check_named(rd, s);
	check_rev(rd, s);
	if (!s->npages) {
		fault(rd->faults, "%s: no page statement", s->file);
	}
	for (size_t j = 0; j < s->npages; j++) {
		const struct sch_page *b = &s->pages[j];

		for (size_t i = 0; i < j; i++) {
			const struct sch_page *a = &s->pages[i];

			if (*b->name && !strcmp(a->name, b->name)) {
				fault(rd->faults, "%s:%d: page %s again",
				      s->file, b->line, b->name);
			}
		}
	}
	for (size_t j = 0; s->npages > 1 && j < s->npages; j++) {
		const struct sch_page *b = &s->pages[j];

		for (size_t p = 0; p < b->nport; p++) {
			int other = 0;

			for (size_t i = 0; i < s->npages; i++) {
				for (size_t q = 0;
				     i != j && q < s->pages[i].nport; q++) {
					other = other ||
						!strcmp(s->pages[i].port[q],
							b->port[p]);
				}
			}
			if (!other) {
				sch_warn(
					"%s:%d: warning: port %s is on page %d "
					"alone",
					s->file, b->port_line[p], b->port[p],
					b->num);
			}
		}
	}
}

// field NAME TEXT or title TEXT: a field of the title block.
static void read_field(struct reader *rd, char **w, int n)
{
	struct sch *s = rd->s;
	int t = w[0][0] == 't';

	if (s->nfield == FIELDS) {
		fault(rd->faults, "%s: too many fields", rd->where);
		return;
	}
	s->field[s->nfield][0] = sch_strdup(t ? "Title" : w[1]);
	s->field[s->nfield][1] = join(w + (t ? 1 : 2), n - (t ? 1 : 2));
	s->field_line[s->nfield] = rd->line_no;
	s->nfield++;
}

// show NAME...: the fields drawn on every part that has them, of a
// statement before the first page.
static void read_show(struct reader *rd, char **w, int n,
		      const struct page_read *ps)
{
	if (rd->s->npages || n < 2) {
		if (!ps->k) {
			fault(rd->faults,
			      "%s: show NAME... before the first page",
			      rd->where);
		}
		return;
	}
	for (int i = 1; i < n; i++) {
		rd->show = (char **)grow((void *)rd->show, rd->nshow,
					 sizeof *rd->show);
		rd->show[rd->nshow++] = sch_strdup(w[i]);
	}
}

// The statement require NAME... before the first page: the fields every
// part of the bill of materials must have.
static void read_require(struct reader *rd, char **w, int n,
			 const struct page_read *ps)
{
	struct sch *s = rd->s;

	if (s->npages || n < 2) {
		if (!ps->k) {
			fault(rd->faults,
			      "%s: require NAME... before the first page",
			      rd->where);
		}
		return;
	}
	for (int i = 1; i < n; i++) {
		s->require = (char **)grow((void *)s->require, s->nrequire,
					   sizeof *s->require);
		s->require[s->nrequire++] = sch_strdup(w[i]);
	}
}

// Notes the revision of page pg, if w of n words is its field Rev.
static void note_rev(const struct reader *rd, struct sch_page *pg, char **w,
		     int n)
{
	if (n >= 3 && !strcmp(w[0], "field") && !strcmp(w[1], "Rev") &&
	    !pg->rev) {
		pg->rev = join(w + 2, n - 2);
		pg->rev_line = rd->line_no;
	}
}

// Takes the statement w of n words on its page, of ps: a page, a field
// or title, a sheet, a scale, or one read_statement reads.
static void page_record(struct reader *rd, char **w, int n,
			struct page_read *ps)
{
	struct sch *s = rd->s;
	size_t k = ps->k;

	if (!strcmp(w[0], "page")) {
		add_page(rd, w, n, ps);
		ps->open = 0;
		for (size_t i = 0; i < rd->ncount; i++) {
			rd->count[i] = 0; // Each page counts its own.
		}
		if (s->npages == k + 1) {
			s->page = s->pages[k].num;
			free(s->name);
			s->name = sch_strdup(s->pages[k].name);
			(void)snprintf(rd->group_path, sizeof rd->group_path,
				       "%s", s->name);
		}
		return;
	}
	if (!strcmp(w[0], "show")) {
		read_show(rd, w, n, ps);
		return;
	}
	if (!strcmp(w[0], "require")) {
		read_require(rd, w, n, ps);
		return;
	}
	if (!s->npages) {
		if (!k && !ps->before++) {
			fault(rd->faults,
			      "%s: a statement before the first page",
			      rd->where);
		}
		return;
	}
	note_port(rd, &s->pages[s->npages - 1], w, n, &ps->open);
	note_names(rd, &s->pages[s->npages - 1], w, n);
	note_rev(rd, &s->pages[s->npages - 1], w, n);
	count_part(rd, w, n);
	if (s->npages != k + 1) {
		return;
	}
	if ((!strcmp(w[0], "field") && n >= 3) ||
	    (!strcmp(w[0], "title") && n >= 2)) {
		read_field(rd, w, n);
	} else if (!strcmp(w[0], "sheet") && n == 2) {
		s->sheet = sch_strdup(w[1]);
	} else if (!strcmp(w[0], "scale") && n == 2) {
		s->scale = strtod(w[1], NULL);
		if (!(s->scale > SCALE_MIN && s->scale < SCALE_MAX)) {
			fault(rd->faults, "%s: bad scale", rd->where);
			s->scale = 1;
		}
	} else {
		read_statement(rd, w, n);
	}
}

// Reads the lines of the source f for its page ps->k.
static void read_lines(struct reader *rd, FILE *f, struct page_read *ps)
{
	const struct sch *s = rd->s;
	char buf[LINE];
	char *w[WORDS];

	while (fgets(buf, sizeof buf, f)) {
		int n = 0;
		int here = 0;

		rd->line_no++;
		at_line(rd, rd->line_no);
		if (!strchr(buf, '\n') && !feof(f)) {
			int c = 0;

			if (s->npages == ps->k + 1 || (!s->npages && !ps->k)) {
				fault(rd->faults, "%s: line too long",
				      rd->where);
			}
			while ((c = getc(f)) != EOF && c != '\n') {
			}
			if (c == EOF) {
				break;
			}
			continue;
		}
		n = split(buf, w);
		here = s->npages == ps->k + 1;
		if (n < 0) {
			if (here) {
				fault(rd->faults, "%s: %s", rd->where,
				      n == -1 ? "too many words" :
						"a quote not closed");
			}
			continue;
		}
		if (n > 0) {
			page_record(rd, w, n, ps);
		}
	}
}

// Makes the lists of the parts, of room for one each.
static void start_parts(struct reader *rd)
{
	rd->s->part = sch_alloc(sizeof *rd->s->part);
	rd->base = sch_alloc(sizeof *rd->base);
	rd->placed = sch_alloc(sizeof *rd->placed);
	rd->dead = sch_alloc(sizeof *rd->dead);
	rd->besides = sch_alloc(sizeof *rd->besides);
	rd->anchor_of = sch_alloc(sizeof *rd->anchor_of);
	rd->along_of = sch_alloc(sizeof *rd->along_of);
	rd->places = sch_alloc(sizeof *rd->places);
}

int sch_read(struct sch *s, const char *file, size_t k, struct sch_lib *lib)
{
	static const char own[] = "/symbols";
	struct reader *rd = sch_alloc(sizeof *rd);
	struct page_read ps = { k, 0, 0 };
	char **libs = NULL;
	const char *slash = strrchr(file, '/');
	size_t dn = slash ? (size_t)(slash - file) : 1;
	FILE *f = fopen(file, "r");
	int faults = 0;

	memset(s, 0, sizeof *s);
	rd->lib = lib;
	rd->s = s;
	start_parts(rd);
	s->file = file;
	s->page = 1;
	s->name = sch_strdup("");
	// The project's own symbols come first: those next to the source.
	libs = (char **)sch_alloc((lib->ndir + 1) * sizeof *libs);
	libs[0] = sch_alloc(dn + sizeof(own));
	memcpy(libs[0], slash ? file : ".", dn);
	memcpy(libs[0] + dn, own, sizeof(own));
	memcpy((void *)(libs + 1), (const void *)lib->dir,
	       lib->ndir * sizeof *lib->dir);
	s->lib = libs;
	s->nlib = lib->ndir + 1;
	s->scale = 1;
	s->sheet = sch_strdup("sch_a");
	if (!f) {
		sch_die("%s: cannot read", file);
	}
	read_lines(rd, f, &ps);
	(void)fclose(f);
	read_clearances(rd, s);
	if (rd->depth) {
		fault(rd->faults, "%s: group %s has no end", file,
		      rd->group_path);
	}
	s->rev = rev_page(s) ? rev_page(s)->rev : NULL;
	if (!k) {
		check_pages(rd, s);
	}
	resolve_all(rd);
	common_ferrite(rd);
	name_tees(rd);
	designate(rd, s);
	place_all(rd);
	tell_tie_short(rd);
	make_nets(rd);
	label_nets(rd);
	tell_misjoined(rd);
	tell_traces(rd);
	forget(rd);
	faults = rd->faults;
	for (size_t i = 0; i < rd->nshow; i++) {
		free(rd->show[i]);
	}
	free((void *)rd->show);
	free(rd);
	return faults;
}
