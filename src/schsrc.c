// SPDX-License-Identifier: GPL-3.0-only
// schsrc.c -- The schematic source, its symbols and its nets
// Copyright (c) 2026 Jakob Kastelic

// Reads a schematic source (sch(5)) and the symbols and pin tables it
// names (schsym(5)), then joins its pins into nets: a pin's end, a
// label, a flag or a wire's point on a point or a wire of the same page
// joins it, and labels and flags of one name join on any page.

#include "schsrc.h"
#include "util.h"
#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NEAR 1e-6 // Grid units within which two points are one.
#define KEY_SCALE 1e4 // Points are keyed in these parts of a unit.
#define ON_WIRE 5e-3 // Grid units within which a point lies on a wire.
#define QUARTER 90 // Degrees.
#define FULL_TURN 360
#define PATH_LEN 4096

// A line of a file: its text, its words and where each starts in it,
// and its number.
struct line {
	char *buf, *wbuf, **w, **at;
	size_t n, cap, room;
	int no;
};

// A point where things meet: its page and key, its place, its node
// (for the joins) and its kind; touched if anything else meets it.
enum { PT_PIN, PT_WIRE_END, PT_VERTEX, PT_MARK };
struct point {
	size_t page, node;
	long kx, ky;
	double x, y;
	int kind, touched;
};

// Grows the array v of n items of size for one more: room for 8, then
// doubled each time n reaches a power of two.
static void *more(void *v, size_t n, size_t size)
{
	enum { FIRST = 8 };

	if (n == 0) {
		return xrealloc(v, FIRST * size);
	}
	if (n >= FIRST && (n & (n - 1)) == 0) {
		return xrealloc(v, 2 * n * size);
	}
	return v;
}

static void vfault(struct sch *s, const char *file, int line, size_t page,
		   double x, double y, const char *fmt, va_list ap)
{
	char text[WHERE_LEN];
	struct sch_fault *f = NULL;

	(void)vsnprintf(text, sizeof text, fmt, ap);
	warn("%s:%d: %s", file, line, text);
	s->fault = more(s->fault, s->nfault, sizeof *s->fault);
	f = &s->fault[s->nfault++];
	f->page = page;
	f->x = x;
	f->y = y;
	f->text = xstrdup(text);
}

void sch_fault(struct sch *s, int line, size_t page, double x, double y,
	       const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vfault(s, s->file, line, page, x, y, fmt, ap);
	va_end(ap);
}

// A fault of a file of the library, of no page.
static void lib_fault(struct sch *s, const char *file, int line,
		      const char *fmt, ...)
	__attribute__((format(printf, 4, 5)));
static void lib_fault(struct sch *s, const char *file, int line,
		      const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vfault(s, file, line, SIZE_MAX, 0, 0, fmt, ap);
	va_end(ap);
}

// Splits l->buf into words, blank-separated; a word in double quotes
// may hold blanks, a quote in it doubled.  Returns 0 on an open quote.
static int split(struct line *l)
{
	size_t len = strlen(l->buf) + 1;
	char *p = l->buf;
	char *o = NULL;

	if (len > l->room) {
		l->room = len;
		l->wbuf = xrealloc(l->wbuf, len);
	}
	o = l->wbuf;
	l->n = 0;
	for (;;) {
		while (*p == ' ' || *p == '\t') {
			p++;
		}
		if (!*p) {
			return 1;
		}
		if (l->n == l->cap) {
			l->cap = l->cap ? 2 * l->cap : 16;
			l->w = xrealloc((void *)l->w, l->cap * sizeof *l->w);
			l->at = xrealloc((void *)l->at, l->cap * sizeof *l->at);
		}
		l->at[l->n] = p;
		l->w[l->n++] = o;
		if (*p == '"') {
			for (p++; *p != '"' || p[1] == '"'; p++) {
				if (!*p) {
					return 0;
				}
				p += *p == '"';
				*o++ = *p;
			}
			p++;
		} else {
			while (*p && *p != ' ' && *p != '\t') {
				*o++ = *p++;
			}
		}
		*o++ = 0;
	}
}

// Reads the next line of f that is not blank nor a comment, a line
// ending in a backslash going on on the next, into l and splits it;
// *no counts the lines.  Returns 0 at the end of f, -1 on an open quote.
static int next_line(FILE *f, struct line *l, int *no)
{
	char *part = NULL;
	size_t cap = 0;
	size_t len = 0;

	for (;;) {
		long k = get_line(&part, &cap, f);
		size_t m = 0;
		const char *t = part;

		if (k < 0) {
			free(part);
			if (len) {
				break;
			}
			return 0;
		}
		++*no;
		m = (size_t)k;
		while (m && (part[m - 1] == '\n' || part[m - 1] == '\r')) {
			m--;
		}
		part[m] = 0;
		t += strspn(t, " \t");
		if (!len && (!*t || *t == '#')) {
			continue;
		}
		if (!len) {
			l->no = *no;
		}
		l->buf = xrealloc(l->buf, len + m + 2);
		memcpy(l->buf + len, part, m + 1);
		len += m;
		if (m && part[m - 1] == '\\') {
			l->buf[len - 1] = ' ';
			continue;
		}
		free(part);
		break;
	}
	return split(l) ? 1 : -1;
}

static void free_line(struct line *l)
{
	free(l->buf);
	free(l->wbuf);
	free((void *)l->w);
	free((void *)l->at);
}

// The text from word k of l to the end of the line, its trailing blanks
// cut off; a new string.
static char *rest(const struct line *l, size_t k)
{
	const char *t = l->at[k];
	size_t n = strlen(t);

	while (n && (t[n - 1] == ' ' || t[n - 1] == '\t')) {
		n--;
	}
	{
		char *r = xmalloc(n + 1);

		memcpy(r, t, n);
		r[n] = 0;
		return r;
	}
}

// Reads a number, all of word w, into *v; returns 0 if it is none.
static int number(const char *w, double *v)
{
	char *end = NULL;

	*v = strtod(w, &end);
	return end != w && !*end && isfinite(*v);
}

// Reads n numbers from words k on of l into v; returns 0 if some word
// is no number or missing.
static int numbers(const struct line *l, size_t k, double *v, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (k + i >= l->n || !number(l->w[k + i], &v[i])) {
			return 0;
		}
	}
	return 1;
}

static int way_word(const char *w)
{
	static const char *const ways[] = { "r", "u", "l", "d" };
	static const char *const sides[] = { "right", "above", "left",
					     "below" };
	static const char *const dirs[] = { "right", "up", "left", "down" };

	for (int k = 0; k < 4; k++) {
		if (!strcmp(w, ways[k]) || !strcmp(w, sides[k]) ||
		    !strcmp(w, dirs[k])) {
			return k;
		}
	}
	return -1;
}

char *sch_lib_file(const struct sch *s, const char *dir, const char *name)
{
	for (size_t i = 0; i < s->nroot; i++) {
		char p[PATH_LEN];
		FILE *f = NULL;

		xsnprintf(p, "%s/%s/%s", s->root[i], dir, name);
		f = fopen(p, "r");
		if (f) {
			(void)fclose(f);
			return xstrdup(p);
		}
	}
	return NULL;
}

// Whether w is the name of an electrical type of a pin.
static int pin_type(const char *w)
{
	static const char *const types[] = { "in",    "out",	 "bidir",
					     "tri",   "passive", "free",
					     "pwrin", "pwrout",	 "oc",
					     "oe",    "nc" };

	for (size_t k = 0; k < sizeof types / sizeof *types; k++) {
		if (!strcmp(w, types[k])) {
			return 1;
		}
	}
	return 0;
}

// The status of the word w: 0 tested, 1 untested, -1 neither.
static int status_word(const char *w)
{
	return !strcmp(w, "tested") ? 0 : !strcmp(w, "untested") ? 1 : -1;
}

// Whether the file path is of the project, beside the source, and not
// of a library.
static int of_project(const struct sch *s, const char *path)
{
	size_t n = s->nroot ? strlen(s->root[0]) : 0;

	return n && !strncmp(path, s->root[0], n) && path[n] == '/';
}

// The status said by a file of a symbol or a pin table, st (-1 for
// none): what is untested, of the kind what; a library's file without
// a status record is a fault, a project's is untested.
static int status_of(struct sch *s, const char *path, int st, int what);

// Reads a pin record of a symbol file into y, of unit u.
static int sym_pin(struct sch_sym *y, const struct line *l, long u)
{
	struct sch_pin p = { NULL, NULL, NULL, 0, 0, 0, u };
	size_t k = 5;

	if (l->n < 5 || !numbers(l, 2, &p.x, 2) ||
	    (p.way = way_word(l->w[4])) < 0 || strlen(l->w[4]) != 1) {
		return 0;
	}
	if (k < l->n && pin_type(l->w[k])) {
		if (strcmp(l->w[k], "passive") != 0) {
			p.type = xstrdup(l->w[k]);
		}
		k++;
	}
	if (k + 1 < l->n && !strcmp(l->w[k], "number")) {
		p.num = xstrdup(l->w[k + 1]);
		k += 2;
	}
	if (k != l->n) {
		free(p.type);
		free(p.num);
		return 0;
	}
	for (size_t i = 0; i < y->npin; i++) {
		if (!strcmp(y->pin[i].name, l->w[1])) {
			free(p.type);
			free(p.num);
			return 0;
		}
	}
	p.name = xstrdup(l->w[1]);
	y->pin = more(y->pin, y->npin, sizeof *y->pin);
	y->pin[y->npin++] = p;
	return 1;
}

// Reads a drawing record of a symbol file into y, of unit u, its lines
// of width w.
static int sym_draw(struct sch_sym *y, const struct line *l, long u, double w)
{
	static const char *const kinds[] = { "line",  "loop",	"fill",
					     "blank", "circle", "disk" };
	struct sch_draw d = { -1, u, w, NULL, l->n - 1 };

	for (int k = 0; k < 6; k++) {
		if (!strcmp(l->w[0], kinds[k])) {
			d.kind = k;
		}
	}
	if (d.kind < 0 || d.n < 3 ||
	    (d.kind >= SCH_CIRCLE ? d.n != 3 : d.n % 2 != 0 || d.n < 4)) {
		return 0;
	}
	d.xy = xmalloc(d.n * sizeof *d.xy);
	if (!numbers(l, 1, d.xy, d.n)) {
		free(d.xy);
		return 0;
	}
	y->draw = more(y->draw, y->ndraw, sizeof *y->draw);
	y->draw[y->ndraw++] = d;
	return 1;
}

// Joins words k on of l with blanks into a new string.
static char *join_words(const struct line *l, size_t k)
{
	size_t n = 1;
	char *s = NULL;

	for (size_t i = k; i < l->n; i++) {
		n += strlen(l->w[i]) + 1;
	}
	s = xcalloc(n, 1);
	for (size_t i = k; i < l->n; i++) {
		if (i > k) {
			strcat(s, " ");
		}
		strcat(s, l->w[i]);
	}
	return s;
}

// Reads a record of a symbol file into y; *u is its current unit, *w
// its width of lines, box and side the symbol's own.  Returns 0 if it
// is no record.
static int sym_record(struct sch_sym *y, const struct line *l, long *u,
		      double *w, struct sch_unit *whole)
{
	const char *k = l->w[0];
	struct sch_unit *un = *u < 0 ? whole : &y->unit[*u];

	if (!strcmp(k, "pin")) {
		return sym_pin(y, l, *u);
	} else if (!strcmp(k, "box")) {
		return l->n == 5 && numbers(l, 1, un->box, 4);
	} else if (!strcmp(k, "side")) {
		un->side = l->n == 2 ? way_word(l->w[1]) : -1;
		return un->side >= 0;
	} else if (!strcmp(k, "unit") && l->n == 2) {
		for (size_t i = 0; i < y->nunit; i++) {
			if (!strcmp(y->unit[i].name, l->w[1])) {
				return 0;
			}
		}
		y->unit = more(y->unit, y->nunit, sizeof *y->unit);
		y->unit[y->nunit] = *whole;
		y->unit[y->nunit].name = xstrdup(l->w[1]);
		*u = (long)y->nunit++;
		return 1;
	} else if (!strcmp(k, "width")) {
		return l->n == 2 && number(l->w[1], w);
	} else if (!strcmp(k, "numbers") || !strcmp(k, "names")) {
		*(k[1] == 'u' ? &y->numbers : &y->names) = 1;
		return l->n == 1;
	} else if (!strcmp(k, "board")) {
		y->offboard = 1;
		return l->n == 2 && !strcmp(l->w[1], "no");
	} else if (l->n == 2 && (!strcmp(k, "prefix") || !strcmp(k, "flag"))) {
		char **f = k[0] == 'p' ? &y->prefix : &y->flag;

		free(*f);
		*f = xstrdup(l->w[1]);
		return k[0] == 'p' || !strcmp(*f, "ground") ||
		       !strcmp(*f, "chassis") || !strcmp(*f, "supply") ||
		       !strcmp(*f, "port") || !strcmp(*f, "global");
	} else if (!strcmp(k, "nc") && l->n > 1 && !y->nc) {
		y->nc = join_words(l, 1);
		return 1;
	} else if (!strcmp(k, "swap") && l->n > 2) {
		free(y->swap);
		y->swap = join_words(l, 1);
		return 1;
	} else if (!strcmp(k, "status") && l->n == 2 && y->untested < 0) {
		y->untested = status_word(l->w[1]);
		return y->untested >= 0;
	} else if (!strcmp(k, "table") && l->n == 2 && !y->mpn) {
		y->mpn = xstrdup(l->w[1]);
		return 1;
	}
	return sym_draw(y, l, *u, *w);
}

// Reads the symbol file path of the symbol name; NULL on a fault.
static struct sch_sym *read_sym(struct sch *s, const char *path,
				const char *name)
{
	FILE *f = fopen(path, "r");
	struct sch_sym *y = xcalloc(1, sizeof *y);
	struct sch_unit whole = { NULL, { 0, 0, 0, 0 }, SCH_R };
	struct line l = { NULL, NULL, NULL, NULL, 0, 0, 0, 0 };
	long u = -1;
	double w = 0.5;
	int no = 0;
	int r = 0;

	y->name = xstrdup(name);
	y->untested = -1;
	if (!f) {
		lib_fault(s, path, 0, "cannot read it");
		y->untested = SCH_UNTESTED_SYM;
		return y;
	}
	while ((r = next_line(f, &l, &no)) != 0) {
		if (r < 0 || !sym_record(y, &l, &u, &w, &whole)) {
			lib_fault(s, path, l.no, "what is this record?");
		}
	}
	(void)fclose(f);
	free_line(&l);
	y->untested = status_of(s, path, y->untested, SCH_UNTESTED_SYM);
	if (!y->nunit) {
		y->unit = xmalloc(sizeof *y->unit);
		y->unit[0] = whole;
		y->nunit = 1;
	}
	for (size_t p = 0; p < y->npin; p++) {
		y->numbers |= y->pin[p].num != NULL;
		if (!y->pin[p].num) {
			y->pin[p].num = y->pin[p].name;
		}
	}
	return y;
}

// Lower-cases s into buf of n bytes; returns 0 if it does not fit or
// holds a slash.
static int lower(const char *s, char *buf, size_t n)
{
	size_t i = 0;

	for (; s[i]; i++) {
		if (i + 1 >= n || s[i] == '/') {
			return 0;
		}
		buf[i] = (char)tolower((unsigned char)s[i]);
	}
	buf[i] = 0;
	return 1;
}

// Finds the pin table of part number value, symbols/MAKER/value in
// lower case in a library; its name, MAKER/value, a new string; or
// NULL.  *path is set to its file.
static char *find_table(const struct sch *s, const char *value, char **path)
{
	char low[PATH_LEN / 4];

	if (!lower(value, low, sizeof low)) {
		return NULL;
	}
	for (size_t i = 0; i < s->nroot; i++) {
		char dir[PATH_LEN];
		DIR *d = NULL;
		const struct dirent *e = NULL;

		xsnprintf(dir, "%s/symbols", s->root[i]);
		d = opendir(dir);
		while (d && (e = readdir(d)) != NULL) {
			char p[PATH_LEN];
			char name[PATH_LEN];
			FILE *f = NULL;

			if (e->d_name[0] == '.' ||
			    strlen(dir) + strlen(e->d_name) + strlen(low) + 3 >
				    sizeof p) {
				continue;
			}
			xsnprintf(p, "%s/%s/%s", dir, e->d_name, low);
			f = fopen(p, "r");
			if (f) {
				(void)fclose(f);
				xsnprintf(name, "%s/%s", e->d_name, low);
				(void)closedir(d);
				*path = xstrdup(p);
				return xstrdup(name);
			}
		}
		if (d) {
			(void)closedir(d);
		}
	}
	return NULL;
}

// The symbol of name in the library, read once; NULL if there is none.
static struct sch_sym *symbol(struct sch *s, const char *name)
{
	char file[PATH_LEN];
	char *path = NULL;
	struct sch_sym *y = NULL;

	for (size_t i = 0; i < s->nsym; i++) {
		if (!strcmp(s->sym[i]->name, name)) {
			return s->sym[i];
		}
	}
	if (strchr(name, '/') ||
	    snprintf(file, sizeof file, "%s.sym", name) >= (int)sizeof file) {
		return NULL;
	}
	path = sch_lib_file(s, "symbols", file);
	if (!path) {
		return NULL;
	}
	y = read_sym(s, path, name);
	free(path);
	s->sym = more((void *)s->sym, s->nsym, sizeof *s->sym);
	s->sym[s->nsym++] = y;
	return y;
}

static int status_of(struct sch *s, const char *path, int st, int what)
{
	if (st < 0 && !of_project(s, path)) {
		lib_fault(s, path, 0, "no status record (schsym(5))");
	}
	return st == 0 ? 0 : what;
}

// A pin table (schsym(5)): its name, MAKER/part, and file; its pins,
// the package pins on no pin (blank-separated, or NULL), its status
// (-1 until read); of a project's table, the symbol it is drawn as
// and the letters of its designators (NULL for none).
struct sch_table {
	char *name, *path, *nc, *prefix;
	const struct sch_sym *shape;
	struct sch_tpin *pin;
	size_t npin;
	int untested;
};

// Reads a pin record of the pin table t: pin NAME NUMBER [TYPE].
static int table_pin(struct sch_table *t, const struct line *l)
{
	struct sch_tpin p = { NULL, NULL, NULL };

	if (l->n < 3 || l->n > 4 || (l->n == 4 && !pin_type(l->w[3]))) {
		return 0;
	}
	for (size_t i = 0; i < t->npin; i++) {
		if (!strcmp(t->pin[i].name, l->w[1]) ||
		    !strcmp(t->pin[i].num, l->w[2])) {
			return 0;
		}
	}
	p.name = xstrdup(l->w[1]);
	p.num = xstrdup(l->w[2]);
	if (l->n == 4 && strcmp(l->w[3], "passive") != 0) {
		p.type = xstrdup(l->w[3]);
	}
	t->pin = more(t->pin, t->npin, sizeof *t->pin);
	t->pin[t->npin++] = p;
	return 1;
}

// Reads a record of the pin table t; returns 0 if it is none.  Only a
// project's table may name its shape and prefix.
static int table_record(struct sch *s, struct sch_table *t,
			const struct line *l)
{
	const char *k = l->w[0];

	if (!strcmp(k, "pin")) {
		return table_pin(t, l);
	} else if (!strcmp(k, "nc") && l->n > 1 && !t->nc) {
		t->nc = join_words(l, 1);
		return 1;
	} else if (!strcmp(k, "status") && l->n == 2 && t->untested < 0) {
		t->untested = status_word(l->w[1]);
		return t->untested >= 0;
	} else if (!of_project(s, t->path)) {
		return 0;
	} else if (!strcmp(k, "shape") && l->n == 2 && !t->shape) {
		t->shape = symbol(s, l->w[1]);
		return t->shape && !t->shape->flag;
	} else if (!strcmp(k, "prefix") && l->n == 2 && !t->prefix) {
		t->prefix = xstrdup(l->w[1]);
		return 1;
	}
	return 0;
}

// The pin table of part number value, read once; NULL if there is
// none.
static struct sch_table *table(struct sch *s, const char *value)
{
	char *path = NULL;
	char *name = find_table(s, value, &path);
	struct sch_table *t = NULL;
	struct line l = { NULL, NULL, NULL, NULL, 0, 0, 0, 0 };
	FILE *f = NULL;
	int no = 0;
	int r = 0;

	if (!name) {
		return NULL;
	}
	for (size_t i = 0; i < s->ntable; i++) {
		if (!strcmp(s->table[i]->name, name)) {
			free(name);
			free(path);
			return s->table[i];
		}
	}
	t = xcalloc(1, sizeof *t);
	t->name = name;
	t->path = path;
	t->untested = -1;
	f = fopen(path, "r");
	while (f && (r = next_line(f, &l, &no)) != 0) {
		if (r >= 0 && !of_project(s, path) &&
		    (!strcmp(l.w[0], "shape") || !strcmp(l.w[0], "prefix"))) {
			lib_fault(s, path, l.no,
				  "a pin table of a library has no %s record",
				  l.w[0]);
		} else if (r < 0 || !table_record(s, t, &l)) {
			lib_fault(s, path, l.no, "what is this record?");
		}
	}
	if (f) {
		(void)fclose(f);
	}
	free_line(&l);
	t->untested = status_of(s, path, t->untested, SCH_UNTESTED_TABLE);
	s->table = more((void *)s->table, s->ntable, sizeof *s->table);
	s->table[s->ntable++] = t;
	return t;
}

// The symbol y drawing the part of pin table t, made once: y's pins
// numbered and typed by the table's of their names, but those of a
// number of their own.  A pin typed by both alike takes the table's;
// typed otherwise, it is a fault of line no.
static const struct sch_sym *with_table(struct sch *s, int no,
					const struct sch_sym *y,
					const struct sch_table *t)
{
	struct sch_sym *c = NULL;

	for (size_t i = 0; i < s->nsym; i++) {
		if (s->sym[i]->shape == y &&
		    !strcmp(s->sym[i]->name, t->name)) {
			return s->sym[i];
		}
	}
	c = xmalloc(sizeof *c);
	*c = *y;
	c->shape = y;
	c->name = xstrdup(t->name);
	c->prefix = t->prefix ? xstrdup(t->prefix) : y->prefix;
	c->nc = t->nc ? xstrdup(t->nc) : y->nc ? xstrdup(y->nc) : NULL;
	c->tpin = t->pin;
	c->ntpin = t->npin;
	c->untested = y->untested | t->untested;
	c->numbers = 1;
	c->pin = xmalloc((y->npin ? y->npin : 1) * sizeof *c->pin);
	if (y->npin) {
		memcpy(c->pin, y->pin, y->npin * sizeof *c->pin);
	}
	for (size_t p = 0; p < c->npin; p++) {
		struct sch_pin *q = &c->pin[p];

		for (size_t i = 0; i < t->npin; i++) {
			const struct sch_tpin *tp = &t->pin[i];

			if (strcmp(q->name, tp->name) != 0) {
				continue;
			}
			if (q->num == q->name) {
				q->num = xstrdup(tp->num);
			}
			if (q->type && tp->type && strcmp(q->type, tp->type)) {
				sch_fault(s, no, SIZE_MAX, 0, 0,
					  "pin %s is %s in symbol %s and %s in "
					  "pin table %s",
					  q->name, q->type, y->name, tp->type,
					  t->name);
			}
			if (tp->type) {
				q->type = tp->type;
			}
		}
	}
	s->sym = more((void *)s->sym, s->nsym, sizeof *s->sym);
	s->sym[s->nsym++] = c;
	return c;
}

// A class statement: the class, the net and the line.
struct klass {
	char *klass, *net;
	int line;
};

// The reader's state: the line, the sheet and fields said before the
// first page, the class statements, and the volt statements (a klass
// each NET, its voltage in klass).
struct reader {
	struct sch *s;
	struct line l;
	char *sheet;
	struct sch_field *field;
	size_t nfield;
	struct klass *cls, *volt;
	size_t ncls, nvolt;
};

// Faults the statement of rd's line.
#define bad(rd, ...) sch_fault((rd)->s, (rd)->l.no, SIZE_MAX, 0, 0, __VA_ARGS__)

// The current page, or a fault and SIZE_MAX if there is none yet.
static size_t cur_page(struct reader *rd)
{
	if (!rd->s->npage) {
		bad(rd, "%s before the first page", rd->l.w[0]);
		return SIZE_MAX;
	}
	return rd->s->npage - 1;
}

// Reads the words k on of the line, rot R, into *rot; returns the
// number of words read (0 or 2), or -1 on a fault.
static int rot_words(struct reader *rd, size_t k, int *rot)
{
	double r = 0;

	*rot = 0;
	if (k >= rd->l.n) {
		return 0;
	}
	if (k + 2 != rd->l.n || strcmp(rd->l.w[k], "rot") != 0 ||
	    !number(rd->l.w[k + 1], &r) || fmod(r, QUARTER) != 0 || r < 0 ||
	    r >= FULL_TURN) {
		bad(rd, "the end should be rot 0, 90, 180 or 270");
		return -1;
	}
	*rot = (int)r;
	return 2;
}

// Adds a mark of kind at words k, k + 1 of the line (its point), of
// name, sym and text; returns it, or NULL on a fault.
static struct sch_mark *add_mark(struct reader *rd, int kind, size_t k,
				 const char *name, const struct sch_sym *y)
{
	struct sch *s = rd->s;
	size_t pg = cur_page(rd);
	struct sch_mark m = { kind, rd->l.no, 0, pg, SIZE_MAX,
			      NULL, NULL,     y, 0,  0 };

	if (pg == SIZE_MAX) {
		return NULL;
	}
	if (!numbers(&rd->l, k, &m.x, 2)) {
		bad(rd, "%s needs X Y", rd->l.w[0]);
		return NULL;
	}
	m.name = name ? xstrdup(name) : NULL;
	s->mark = more(s->mark, s->nmark, sizeof *s->mark);
	s->mark[s->nmark] = m;
	return &s->mark[s->nmark++];
}

static void st_wire(struct reader *rd)
{
	struct sch *s = rd->s;
	size_t pg = cur_page(rd);
	struct sch_wire w = { pg,  (rd->l.n - 1) / 2, SIZE_MAX, rd->l.no, NULL,
			      NULL };

	if (pg == SIZE_MAX) {
		return;
	}
	if (rd->l.n < 5 || rd->l.n % 2 == 0) {
		bad(rd, "a wire needs two points or more, X Y X Y ...");
		return;
	}
	w.xy = xmalloc(2 * w.n * sizeof *w.xy);
	if (!numbers(&rd->l, 1, w.xy, 2 * w.n)) {
		bad(rd, "a wire's point is no number");
		free(w.xy);
		return;
	}
	w.text = rest(&rd->l, 0);
	s->wire = more(s->wire, s->nwire, sizeof *s->wire);
	s->wire[s->nwire++] = w;
}

static void st_label(struct reader *rd)
{
	int rot = 0;
	struct sch_mark *m = NULL;
	const struct sch_sym *y = NULL;
	size_t k = rd->l.w[0][0] == 'f'; // flag SYMBOL NAME X Y

	if (rd->l.n < 4 + k) {
		bad(rd, "%s needs %sNAME X Y", rd->l.w[0], k ? "SYMBOL " : "");
		return;
	}
	if (k) {
		y = symbol(rd->s, rd->l.w[1]);
		if (!y || !y->flag || y->npin != 1) {
			bad(rd, "%s is no flag symbol", rd->l.w[1]);
			return;
		}
	}
	if (rot_words(rd, 4 + k, &rot) < 0) {
		return;
	}
	m = add_mark(rd, k ? SCH_FLAG : SCH_LABEL, 2 + k, rd->l.w[1 + k], y);
	if (m) {
		m->rot = rot;
		m->text = rest(&rd->l, 0);
	}
}

// text X Y TEXT, note GROUP X Y TEXT, layout GROUP X Y TEXT, nc X Y.
static void st_text(struct reader *rd)
{
	const char *k = rd->l.w[0];
	int kind = !strcmp(k, "text") ? SCH_TEXT :
		   !strcmp(k, "nc")   ? SCH_NC :
		   !strcmp(k, "note") ? SCH_NOTE :
					SCH_LAYOUT;
	size_t at = kind == SCH_TEXT || kind == SCH_NC ? 1 : 2;
	size_t need = kind == SCH_NC ? 3 : at + 3;
	const char *group = at == 2 && strcmp(rd->l.w[1], "-") ? rd->l.w[1] :
								 NULL;
	struct sch_mark *m = NULL;

	if (kind == SCH_NC ? rd->l.n != need : rd->l.n < need) {
		bad(rd, "%s needs %sX Y%s", k, at == 2 ? "GROUP " : "",
		    kind == SCH_NC ? "" : " TEXT");
		return;
	}
	m = add_mark(rd, kind, at, group, NULL);
	if (m) {
		m->text = kind == SCH_NC ? NULL : rest(&rd->l, at + 2);
	}
}

// The words of the line from 1 on, appended to the list *v of *n.
static void add_words(const struct reader *rd, char ***v, size_t *n)
{
	for (size_t k = 1; k < rd->l.n; k++) {
		*v = more((void *)*v, *n, sizeof **v);
		(*v)[(*n)++] = xstrdup(rd->l.w[k]);
	}
}

static void add_field(struct sch_field **f, size_t *n, struct reader *rd)
{
	for (size_t i = 0; i < *n; i++) {
		if (!strcmp((*f)[i].key, rd->l.w[1])) {
			bad(rd, "field %s is set already, on line %d",
			    rd->l.w[1], (*f)[i].line);
			return;
		}
	}
	*f = more(*f, *n, sizeof **f);
	(*f)[*n].key = xstrdup(rd->l.w[1]);
	(*f)[*n].text = rest(&rd->l, 2);
	(*f)[(*n)++].line = rd->l.no;
}

// The width W of class CLASS width W [NET...]; returns the index of
// its first NET, or 0 and a fault.
static size_t class_width(struct reader *rd)
{
	struct sch *s = rd->s;
	const char *c = rd->l.w[1];
	double w = 0;

	if (rd->l.n < 4 || !number(rd->l.w[3], &w) || !(w > 0)) {
		bad(rd, "class CLASS [width W] NET..., W above 0");
		return 0;
	}
	for (size_t k = 0; k < s->nwidth; k++) {
		if (!strcmp(s->width[k].klass, c)) {
			bad(rd, "class %s: width said at line %d", c,
			    s->width[k].line);
			return 0;
		}
	}
	s->width = more(s->width, s->nwidth, sizeof *s->width);
	s->width[s->nwidth].klass = xstrdup(c);
	s->width[s->nwidth].width = w;
	s->width[s->nwidth++].line = rd->l.no;
	return 4;
}

// rule NAME VALUE: a rule of sch(5), VALUE above 0 and at most its
// greatest (0 for none), said once.
static void st_rule(struct reader *rd)
{
	static const struct {
		const char *name;
		double most;
	} rules[] = { { "capderate", 1 }, { "rpower", 0 } };
	struct sch *s = rd->s;
	double v = 0;
	int known = 0;

	for (size_t k = 0; rd->l.n == 3 && k < sizeof rules / sizeof *rules;
	     k++) {
		known = known || (!strcmp(rd->l.w[1], rules[k].name) &&
				  number(rd->l.w[2], &v) && v > 0 &&
				  (!rules[k].most || v <= rules[k].most));
	}
	if (!known) {
		bad(rd, "rule capderate F, F above 0 and at most 1, or rule "
			"rpower W, W above 0");
		return;
	}
	for (size_t k = 0; k < s->nrule; k++) {
		if (!strcmp(s->rule[k].name, rd->l.w[1])) {
			bad(rd, "rule %s said at line %d", rd->l.w[1],
			    s->rule[k].line);
			return;
		}
	}
	s->rule = more(s->rule, s->nrule, sizeof *s->rule);
	s->rule[s->nrule].name = xstrdup(rd->l.w[1]);
	s->rule[s->nrule].value = xstrdup(rd->l.w[2]);
	s->rule[s->nrule++].line = rd->l.no;
}

// page TITLE, sheet TEMPLATE, field KEY TEXT, show NAME...,
// require NAME..., class CLASS [width W] NET..., volt V NET...
static void st_page(struct reader *rd)
{
	struct sch *s = rd->s;
	const char *k = rd->l.w[0];
	struct sch_page *pg = s->npage ? &s->page[s->npage - 1] : NULL;
	double v = 0;

	if (rd->l.n < 2 || (!strcmp(k, "sheet") && rd->l.n != 2) ||
	    ((!strcmp(k, "field") || !strcmp(k, "class")) && rd->l.n < 3)) {
		bad(rd, "%s needs more words, or fewer", k);
	} else if (!strcmp(k, "volt")) {
		size_t i = 2;

		if (rd->l.n < 3 || !number(rd->l.w[1], &v)) {
			bad(rd, "volt V NET...");
			i = rd->l.n;
		}
		for (; i < rd->l.n; i++) {
			rd->volt = more(rd->volt, rd->nvolt, sizeof *rd->volt);
			rd->volt[rd->nvolt].klass = xstrdup(rd->l.w[1]);
			rd->volt[rd->nvolt].net = xstrdup(rd->l.w[i]);
			rd->volt[rd->nvolt++].line = rd->l.no;
		}
	} else if (!strcmp(k, "page")) {
		s->page = more(s->page, s->npage, sizeof *s->page);
		pg = &s->page[s->npage++];
		memset(pg, 0, sizeof *pg);
		pg->title = rest(&rd->l, 1);
		pg->line = rd->l.no;
	} else if (!strcmp(k, "sheet")) {
		char **t = pg ? &pg->sheet : &rd->sheet;

		free(*t);
		*t = xstrdup(rd->l.w[1]);
	} else if (!strcmp(k, "field")) {
		if (pg) {
			add_field(&pg->field, &pg->nfield, rd);
		} else {
			add_field(&rd->field, &rd->nfield, rd);
		}
	} else if (!strcmp(k, "show")) {
		add_words(rd, &s->show, &s->nshow);
	} else if (!strcmp(k, "require")) {
		add_words(rd, &s->require, &s->nrequire);
	} else {
		size_t i = strcmp(rd->l.w[2], "width") ? 2 : class_width(rd);

		for (; i && i < rd->l.n; i++) {
			rd->cls = more(rd->cls, rd->ncls, sizeof *rd->cls);
			rd->cls[rd->ncls].klass = xstrdup(rd->l.w[1]);
			rd->cls[rd->ncls].net = xstrdup(rd->l.w[i]);
			rd->cls[rd->ncls++].line = rd->l.no;
		}
	}
}

// The options of a part statement, read from its words past X Y.
struct part_opts {
	const char *value, *footprint, *unit;
	int rot, mirror, dnp, nobom, side, has_ref, has_val, ref_just, val_just,
		own, hotvias;
	double ref[2], val[2];
};

// The alignment of a text the word w says: 0 left, 1 middle, 2 right;
// -1 for none.
static int just_word(const char *w)
{
	static const char *const just[] = { "left", "middle", "right" };

	for (int k = 0; w && k < 3; k++) {
		if (!strcmp(w, just[k])) {
			return k;
		}
	}
	return -1;
}

// Whether a field named k is of what an mpn says now: mpn, jlc,
// jlcpcb, alt_mpn, datasheet or errata, in any case.
static int old_field(const char *k)
{
	static const char *const old[] = { "mpn",     "jlc",	   "jlcpcb",
					   "alt_mpn", "datasheet", "errata" };

	for (size_t i = 0; i < sizeof old / sizeof *old; i++) {
		size_t c = 0;

		while (k[c] && tolower((unsigned char)k[c]) == old[i][c]) {
			c++;
		}
		if (!k[c] && !old[i][c]) {
			return 1;
		}
	}
	return 0;
}

// Takes the option w a of a part statement, an mpn or a subfield of the
// last, into q; returns 0 on a fault.
static int mpn_option(struct reader *rd, struct sch_part *q, const char *w,
		      const char *a)
{
	int k = mpn_word(w);
	struct mpn *m = q->nmpn ? &q->mpn[q->nmpn - 1] : NULL;

	if (k == MPN_NAME) {
		if (!a[0]) {
			bad(rd, "an mpn of no name");
			return 0;
		}
		for (size_t i = 0; i < q->nmpn; i++) {
			if (!strcmp(q->mpn[i].v[MPN_NAME], a) ||
			    !strcmp(q->mpn[i].v[MPN_NAME], "none") ||
			    !strcmp(a, "none")) {
				bad(rd, "mpn %s with mpn %s", a,
				    q->mpn[i].v[MPN_NAME]);
				return 0;
			}
		}
		q->mpn = more(q->mpn, q->nmpn, sizeof *q->mpn);
		memset(&q->mpn[q->nmpn], 0, sizeof *q->mpn);
		q->mpn[q->nmpn++].v[MPN_NAME] = xstrdup(a);
		return 1;
	}
	if (!m || !strcmp(m->v[MPN_NAME], "none")) {
		bad(rd, "%s %s of no mpn", w, a);
		return 0;
	}
	if (m->v[k]) {
		bad(rd, "%s said twice of mpn %s", w, m->v[MPN_NAME]);
		return 0;
	}
	if (!a[0] ||
	    (k == MPN_STATUS && strcmp(a, "tested") && strcmp(a, "untested")) ||
	    (k == MPN_DATASHEET && strchr(a, ',')) ||
	    (k == MPN_ERRATA &&
	     (a[0] == ',' || strstr(a, ",,") || a[strlen(a) - 1] == ','))) {
		bad(rd, "what is %s %s?", w, a);
		return 0;
	}
	m->v[k] = xstrdup(a);
	return 1;
}

// Reads the options of a part statement into o, its fields into q;
// returns 0 on a fault.
static int part_options(struct reader *rd, struct part_opts *o,
			struct sch_part *q)
{
	const struct line *l = &rd->l;

	for (size_t k = 6; k < l->n; k++) {
		const char *w = l->w[k];
		const char *a = k + 1 < l->n ? l->w[k + 1] : NULL;
		double r = 0;

		if (!strcmp(w, "mirror") || !strcmp(w, "dnp") ||
		    !strcmp(w, "nobom")) {
			*(w[0] == 'm' ? &o->mirror :
			  w[0] == 'd' ? &o->dnp :
					&o->nobom) = 1;
			o->own += w[0] != 'm';
			continue;
		}
		if (!a) {
			bad(rd, "%s needs a word after it", w);
			return 0;
		}
		k++;
		if (!strcmp(w, "rot") && number(a, &r) &&
		    fmod(r, QUARTER) == 0 && r >= 0 && r < FULL_TURN) {
			o->rot = (int)r;
		} else if (!strcmp(w, "value")) {
			o->value = a;
			o->own++;
		} else if (!strcmp(w, "footprint")) {
			o->footprint = a;
			o->own++;
		} else if (!strcmp(w, "hotvias") && hot_vias(a, &o->hotvias)) {
			o->own++;
		} else if (!strcmp(w, "unit")) {
			o->unit = a;
		} else if (!strcmp(w, "side") && (o->side = way_word(a)) >= 0 &&
			   strlen(a) > 1) {
			continue;
		} else if ((!strcmp(w, "ref") || !strcmp(w, "val")) &&
			   numbers(l, k, w[0] == 'r' ? o->ref : o->val, 2)) {
			int j = just_word(k + 2 < l->n ? l->w[k + 2] : NULL);

			*(w[0] == 'r' ? &o->has_ref : &o->has_val) = 1;
			*(w[0] == 'r' ? &o->ref_just : &o->val_just) =
				j < 0 ? 0 : j;
			k += j < 0 ? 1 : 2;
		} else if (!strcmp(w, "show")) {
			q->show = more((void *)q->show, q->nshow,
				       sizeof *q->show);
			q->show[q->nshow++] = xstrdup(a);
			o->own++;
		} else if (mpn_word(w) >= 0) {
			if (!mpn_option(rd, q, w, a)) {
				return 0;
			}
			o->own++;
		} else if (!strcmp(w, "field") && k + 1 < l->n &&
			   old_field(a)) {
			bad(rd, "field %s: an mpn says it now, sch(5)", a);
			return 0;
		} else if (!strcmp(w, "field") && k + 1 < l->n) {
			q->field = xrealloc((void *)q->field,
					    (2 * q->nfield + 2) *
						    sizeof *q->field);
			q->field[2 * q->nfield] = xstrdup(a);
			q->field[2 * q->nfield++ + 1] = xstrdup(l->w[++k]);
			o->own++;
		} else {
			bad(rd, "what is %s %s?", w, a);
			return 0;
		}
	}
	for (size_t i = 0; i < q->nshow; i++) {
		size_t f = 0;

		while (f < q->nfield && strcmp(q->field[2 * f], q->show[i])) {
			f++;
		}
		if (f == q->nfield) {
			bad(rd, "show %s of no field %s", q->show[i],
			    q->show[i]);
			return 0;
		}
	}
	return 1;
}

// The symbol of a part of symbol name and value: with its pin table,
// the symbol's table record's or else the value's, if there is one (a
// value's table naming no shape is not of a symbol that numbers every
// pin); NULL on a fault.
static const struct sch_sym *part_sym(struct reader *rd, const char *name,
				      const char *value)
{
	const struct sch_sym *y = symbol(rd->s, name);
	const struct sch_table *tv = value ? table(rd->s, value) : NULL;
	const struct sch_table *ty = NULL;

	if (!y || y->flag) {
		bad(rd, "%s is no symbol of a part", name);
		return NULL;
	}
	ty = y->mpn ? table(rd->s, y->mpn) : NULL;
	if (y->mpn && !ty) {
		bad(rd, "symbol %s: no pin table of %s", name, y->mpn);
		return NULL;
	}
	if (ty && tv && ty != tv) {
		bad(rd, "%s is drawn by symbol %s, of %s", value, name, y->mpn);
		return NULL;
	}
	if (!ty && tv && !tv->shape) {
		// A symbol that numbers every pin itself draws its package
		// already: the value's table is not of it.
		size_t own = 0;

		while (own < y->npin && y->pin[own].num != y->pin[own].name) {
			own++;
		}
		if (own == y->npin) {
			tv = NULL;
		}
	}
	if (!ty) {
		ty = tv;
	}
	if (ty && ty->shape && ty->shape != y) {
		bad(rd, "%s is drawn as %s, not %s", value, ty->shape->name,
		    name);
		return NULL;
	}
	if (ty) {
		return with_table(rd->s, rd->l.no, y, ty);
	}
	for (size_t p = 0; p < y->npin; p++) {
		if (y->pin[p].num != y->pin[p].name) {
			continue; // Its own number, a pad's name.
		}
		if (!isdigit((unsigned char)y->pin[p].num[0])) {
			bad(rd, "a %s needs a part number with a pin table",
			    name);
			return NULL;
		}
	}
	return y;
}

// The unit of y named name (NULL: the first), or SIZE_MAX.
static size_t unit_named(const struct sch_sym *y, const char *name)
{
	for (size_t u = 0; u < y->nunit; u++) {
		if (!name ||
		    (y->unit[u].name && !strcmp(y->unit[u].name, name))) {
			return u;
		}
	}
	return SIZE_MAX;
}

// The part of designator ref, or SIZE_MAX.
static size_t part_of_ref(const struct sch *s, const char *ref)
{
	for (size_t j = 0; j < s->npart; j++) {
		if (!strcmp(s->part[j].ref, ref)) {
			return j;
		}
	}
	return SIZE_MAX;
}

static void free_list(char **v, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(v[i]);
	}
	free((void *)v);
}

// Frees the fields of q and the names of those it shows.
static void free_fields(struct sch_part *q)
{
	free_list(q->field, 2 * q->nfield);
	q->field = NULL;
	q->nfield = 0;
	free_list(q->show, q->nshow);
	q->show = NULL;
	q->nshow = 0;
	mpn_free(q->mpn, q->nmpn);
	q->mpn = NULL;
	q->nmpn = 0;
}

// A new part of the statement: its designator, name, value and fields;
// SIZE_MAX on a fault.
static size_t new_part(struct reader *rd, const struct part_opts *o,
		       struct sch_part *q)
{
	struct sch *s = rd->s;
	const char *ref = rd->l.w[2];
	const char *name = rd->l.w[3];
	const struct sch_sym *y = part_sym(rd, rd->l.w[1], o->value);

	if (!y) {
		return SIZE_MAX;
	}
	for (size_t j = 0; j < s->npart; j++) {
		if (!strcmp(s->part[j].name, name)) {
			bad(rd, "a part is named %s already, on line %d", name,
			    s->part[j].line);
			return SIZE_MAX;
		}
	}
	if (y->prefix && (strncmp(ref, y->prefix, strlen(y->prefix)) != 0 ||
			  !isdigit((unsigned char)ref[strlen(y->prefix)]))) {
		bad(rd, "%s is no designator of a %s, %s and a number", ref,
		    y->name, y->prefix);
		return SIZE_MAX;
	}
	q->ref = xstrdup(ref);
	q->name = xstrdup(name);
	q->value = o->value ? xstrdup(o->value) : NULL;
	q->footprint = o->footprint ? xstrdup(o->footprint) : NULL;
	q->sym = y;
	q->dnp = o->dnp;
	q->nobom = o->nobom;
	q->hotvias = o->hotvias;
	q->line = rd->l.no;
	q->net = xmalloc((y->npin ? y->npin : 1) * sizeof *q->net);
	q->nc = xcalloc(y->npin ? y->npin : 1, sizeof *q->nc);
	for (size_t p = 0; p < y->npin; p++) {
		q->net[p] = SIZE_MAX;
	}
	s->part = more(s->part, s->npart, sizeof *s->part);
	s->part[s->npart] = *q;
	return s->npart++;
}

// part SYMBOL REF NAME X Y [OPTION]...
static void st_part(struct reader *rd)
{
	struct sch *s = rd->s;
	struct part_opts o = { NULL, NULL, NULL, 0, 0, 0, 0,	    -1,
			       0,    0,	   0,	 0, 0, 0, { 0, 0 }, { 0, 0 } };
	struct sch_part q;
	struct sch_place pl;
	size_t j = SIZE_MAX;

	memset(&q, 0, sizeof q);
	memset(&pl, 0, sizeof pl);
	pl.page = cur_page(rd);
	if (pl.page == SIZE_MAX) {
		return;
	}
	if (rd->l.n < 6 || !numbers(&rd->l, 4, &pl.x, 2)) {
		bad(rd, "part needs SYMBOL REF NAME X Y");
		return;
	}
	if (!part_options(rd, &o, &q)) {
		free_fields(&q);
		return;
	}
	j = part_of_ref(s, rd->l.w[2]);
	if (j == SIZE_MAX) {
		j = new_part(rd, &o, &q);
	} else if (!o.unit || o.own || strcmp(s->part[j].name, rd->l.w[3]) ||
		   strcmp(s->part[j].sym->shape ? s->part[j].sym->shape->name :
						  s->part[j].sym->name,
			  rd->l.w[1])) {
		bad(rd,
		    "%s is placed already, on line %d: another unit of it "
		    "needs its symbol, its name and unit, and nothing else",
		    rd->l.w[2], s->part[j].line);
		j = SIZE_MAX;
	}
	if (j == SIZE_MAX) {
		free_fields(&q);
		return;
	}
	pl.part = j;
	pl.unit = unit_named(s->part[j].sym, o.unit);
	if (pl.unit == SIZE_MAX) {
		bad(rd, "%s has no unit %s", rd->l.w[1], o.unit);
		return;
	}
	for (size_t i = 0; i < s->nplace; i++) {
		if (s->place[i].part == j && s->place[i].unit == pl.unit) {
			bad(rd, "this unit of %s is placed already, on line %d",
			    rd->l.w[2], s->place[i].line);
			return;
		}
	}
	pl.line = rd->l.no;
	pl.rot = o.rot;
	pl.mirror = o.mirror;
	pl.side = o.side;
	pl.has_ref = o.has_ref;
	pl.has_val = o.has_val;
	pl.ref_just = o.ref_just;
	pl.val_just = o.val_just;
	memcpy(pl.ref, o.ref, sizeof pl.ref);
	memcpy(pl.val, o.val, sizeof pl.val);
	s->place = more(s->place, s->nplace, sizeof *s->place);
	s->place[s->nplace++] = pl;
}

static void statement(struct reader *rd)
{
	static const struct {
		const char *word;
		void (*f)(struct reader *);
	} st[] = { { "part", st_part },	   { "wire", st_wire },
		   { "label", st_label },  { "flag", st_label },
		   { "text", st_text },	   { "note", st_text },
		   { "layout", st_text },  { "nc", st_text },
		   { "page", st_page },	   { "sheet", st_page },
		   { "field", st_page },   { "show", st_page },
		   { "require", st_page }, { "class", st_page },
		   { "volt", st_page },	   { "rule", st_rule } };

	for (size_t k = 0; k < sizeof st / sizeof *st; k++) {
		if (!strcmp(rd->l.w[0], st[k].word)) {
			st[k].f(rd);
			return;
		}
	}
	bad(rd, "what is %s?", rd->l.w[0]);
}

void sch_turn(const struct sch_place *pl, double x, double y, double *ox,
	      double *oy)
{
	double u = pl->mirror ? -x : x;

	switch (pl->rot) {
	case QUARTER:
		*ox = -y;
		*oy = u;
		break;
	case 2 * QUARTER:
		*ox = -u;
		*oy = -y;
		break;
	case 3 * QUARTER:
		*ox = y;
		*oy = -u;
		break;
	default:
		*ox = u;
		*oy = y;
	}
}

int sch_turn_way(const struct sch_place *pl, int way)
{
	static const int dx[] = { 1, 0, -1, 0 };
	static const int dy[] = { 0, 1, 0, -1 };
	double x = 0;
	double y = 0;

	sch_turn(pl, dx[way], dy[way], &x, &y);
	return x > 0.5 ? SCH_R : x < -0.5 ? SCH_L : y > 0.5 ? SCH_U : SCH_D;
}

int sch_on_unit(const struct sch *s, const struct sch_place *pl, size_t p)
{
	long u = s->part[pl->part].sym->pin[p].unit;

	return u < 0 || (size_t)u == pl->unit;
}

void sch_pin_at(const struct sch *s, const struct sch_place *pl, size_t p,
		double *x, double *y)
{
	const struct sch_pin *pin = &s->part[pl->part].sym->pin[p];

	sch_turn(pl, pin->x, pin->y, x, y);
	*x += pl->x;
	*y += pl->y;
}

void sch_unit_ref(const struct sch *s, const struct sch_place *pl, char *buf,
		  size_t n)
{
	const struct sch_part *q = &s->part[pl->part];
	const char *u = q->sym->unit[pl->unit].name;

	(void)snprintf(buf, n, "%s%s", q->ref, q->sym->nunit > 1 && u ? u : "");
}

// The root of node k of the joins.
static size_t root_of(size_t *up, size_t k)
{
	while (up[k] != k) {
		up[k] = up[up[k]];
		k = up[k];
	}
	return k;
}

static void join(size_t *up, size_t a, size_t b)
{
	a = root_of(up, a);
	b = root_of(up, b);
	if (a != b) {
		up[a < b ? b : a] = a < b ? a : b;
	}
}

static int by_point(const void *lhs, const void *rhs)
{
	const struct point *a = lhs;
	const struct point *b = rhs;

	if (a->page != b->page) {
		return a->page < b->page ? -1 : 1;
	}
	if (a->kx != b->kx) {
		return a->kx < b->kx ? -1 : 1;
	}
	return (a->ky > b->ky) - (a->ky < b->ky);
}

// The nodes of the joins: the pins of the parts, then the wires, then
// the marks; *pin0 is set to the first node of each part's pins.
struct nodes {
	size_t *up, *pin0, wire0, mark0, n;
	struct point *pt;
	size_t npt;
};

static void add_point(struct nodes *nd, size_t page, double x, double y,
		      int kind, size_t node)
{
	struct point *p = NULL;

	nd->pt = more(nd->pt, nd->npt, sizeof *nd->pt);
	p = &nd->pt[nd->npt++];
	memset(p, 0, sizeof *p);
	p->page = page;
	p->x = x;
	p->y = y;
	p->kx = lround(x * KEY_SCALE);
	p->ky = lround(y * KEY_SCALE);
	p->kind = kind;
	p->node = node;
}

// The points of the pins' ends, the wires' points and the marks.
static void gather(const struct sch *s, struct nodes *nd)
{
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];
		const struct sch_sym *y = s->part[pl->part].sym;

		for (size_t p = 0; p < y->npin; p++) {
			double x = 0;
			double v = 0;

			if (!sch_on_unit(s, pl, p)) {
				continue;
			}
			sch_pin_at(s, pl, p, &x, &v);
			add_point(nd, pl->page, x, v, PT_PIN,
				  nd->pin0[pl->part] + p);
		}
	}
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t k = 0; k < wi->n; k++) {
			add_point(nd, wi->page, wi->xy[2 * k],
				  wi->xy[(2 * k) + 1],
				  k == 0 || k + 1 == wi->n ? PT_WIRE_END :
							     PT_VERTEX,
				  nd->wire0 + w);
		}
	}
	for (size_t m = 0; m < s->nmark; m++) {
		const struct sch_mark *mk = &s->mark[m];

		if (mk->kind <= SCH_NC) {
			add_point(nd, mk->page, mk->x, mk->y, PT_MARK,
				  nd->mark0 + m);
		}
	}
}

// Whether node k is of an nc mark.
static int is_nc(const struct sch *s, const struct nodes *nd, size_t k)
{
	return k >= nd->mark0 && s->mark[k - nd->mark0].kind == SCH_NC;
}

// Joins the points of the group pt[a] .. pt[b - 1], at one place: all
// but nc marks, which mark the pins there nc.
static void join_group(struct sch *s, struct nodes *nd, size_t a, size_t b)
{
	size_t pins = 0;

	for (size_t i = a; i < b; i++) {
		pins += nd->pt[i].kind == PT_PIN;
	}
	for (size_t i = a; i < b; i++) {
		struct point *p = &nd->pt[i];

		if (is_nc(s, nd, p->node)) {
			p->touched = 1;
			if (pins != 1) {
				sch_fault(s, s->mark[p->node - nd->mark0].line,
					  p->page, p->x, p->y,
					  "an nc mark at %g %g needs one pin's "
					  "end there",
					  p->x, p->y);
			}
			for (size_t j = a; j < b; j++) {
				if (nd->pt[j].kind == PT_PIN) {
					size_t k = nd->pt[j].node;
					size_t q = 0;

					while (q + 1 < s->npart &&
					       nd->pin0[q + 1] <= k) {
						q++;
					}
					s->part[q].nc[k - nd->pin0[q]] =
						s->mark[p->node - nd->mark0]
							.line;
				}
			}
			continue;
		}
		for (size_t j = a; j < b; j++) {
			if (nd->pt[j].node != p->node &&
			    !is_nc(s, nd, nd->pt[j].node)) {
				p->touched = 1;
				join(nd->up, p->node, nd->pt[j].node);
			}
		}
	}
}

// Whether p lies on the piece of wire from a to b, between its ends.
static int on_piece(const double *a, const double *b, const struct point *p)
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double len2 = (dx * dx) + (dy * dy);
	double t = 0;
	double cross = 0;

	if (len2 < NEAR) {
		return 0;
	}
	t = (((p->x - a[0]) * dx) + ((p->y - a[1]) * dy)) / len2;
	cross = ((p->x - a[0]) * dy) - ((p->y - a[1]) * dx);
	return t > 0 && t < 1 && fabs(cross) / sqrt(len2) < ON_WIRE;
}

// Joins each point that lies on a piece of a wire, between its points,
// to the wire.
static void join_pieces(const struct sch *s, struct nodes *nd)
{
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t i = 0; i < nd->npt; i++) {
			struct point *p = &nd->pt[i];

			if (p->page != wi->page || p->node == nd->wire0 + w ||
			    is_nc(s, nd, p->node)) {
				continue;
			}
			for (size_t k = 0; k + 1 < wi->n; k++) {
				if (on_piece(&wi->xy[2 * k],
					     &wi->xy[(2 * k) + 2], p)) {
					p->touched = 1;
					join(nd->up, p->node, nd->wire0 + w);
					break;
				}
			}
		}
	}
}

// Faults the ends of wires and the labels and flags that meet nothing.
static void loose_ends(struct sch *s, const struct nodes *nd)
{
	for (size_t i = 0; i < nd->npt; i++) {
		const struct point *p = &nd->pt[i];

		if (p->touched ||
		    (p->kind != PT_WIRE_END && p->kind != PT_MARK)) {
			continue;
		}
		if (p->kind == PT_WIRE_END) {
			sch_fault(s, s->wire[p->node - nd->wire0].line, p->page,
				  p->x, p->y,
				  "the wire's end at %g %g meets nothing", p->x,
				  p->y);
		} else {
			const struct sch_mark *m =
				&s->mark[p->node - nd->mark0];

			sch_fault(s, m->line, p->page, p->x, p->y,
				  "%s %s at %g %g meets no pin nor wire",
				  m->kind == SCH_FLAG ? "flag" : "label",
				  m->name, p->x, p->y);
		}
	}
}

// Joins the labels and flags of one name, on any page.
static void join_names(const struct sch *s, struct nodes *nd)
{
	for (size_t m = 0; m < s->nmark; m++) {
		for (size_t k = 0; k < m; k++) {
			if (s->mark[m].name && s->mark[k].name &&
			    s->mark[m].kind <= SCH_FLAG &&
			    s->mark[k].kind <= SCH_FLAG &&
			    !strcmp(s->mark[m].name, s->mark[k].name)) {
				join(nd->up, nd->mark0 + m, nd->mark0 + k);
				break;
			}
		}
	}
}

// The name of the net of root r: the first label's or flag's, a fault
// for each other; else the least of its pins', PART.PIN; else none.
// *global is set if a flag names it, *power if a flag of power does.
static char *net_name(struct sch *s, const struct nodes *nd, size_t r,
		      int *global, int *power)
{
	const struct sch_mark *first = NULL;
	char best[WHERE_LEN] = "";

	for (size_t m = 0; m < s->nmark; m++) {
		const struct sch_mark *mk = &s->mark[m];

		if (mk->kind > SCH_FLAG ||
		    root_of(nd->up, nd->mark0 + m) != r) {
			continue;
		}
		if (mk->kind == SCH_FLAG) {
			*global = 1;
			*power |= strcmp(mk->sym->flag, "port") != 0 &&
				  strcmp(mk->sym->flag, "global") != 0;
		}
		if (!first) {
			first = mk;
		} else if (strcmp(first->name, mk->name) != 0) {
			sch_fault(s, mk->line, mk->page, mk->x, mk->y,
				  "%s names the net %s of line %d too",
				  mk->name, first->name, first->line);
		}
	}
	if (first) {
		return xstrdup(first->name);
	}
	for (size_t j = 0; j < s->npart; j++) {
		const struct sch_part *q = &s->part[j];

		for (size_t p = 0; p < q->sym->npin; p++) {
			char n[WHERE_LEN];

			if (root_of(nd->up, nd->pin0[j] + p) != r) {
				continue;
			}
			xsnprintf(n, "%s.%s", q->name, q->sym->pin[p].name);
			if (!best[0] || strcmp(n, best) < 0) {
				memcpy(best, n, sizeof best);
			}
		}
	}
	return best[0] ? xstrdup(best) : NULL;
}

// The net of node k, made if it is not yet: one of every set of joined
// nodes with a wire, label or flag, or two pins; or SIZE_MAX.
static size_t net_of(struct sch *s, const struct nodes *nd, size_t *net,
		     size_t k)
{
	size_t r = root_of(nd->up, k);
	size_t pins = 0;
	int other = 0;
	struct sch_net *t = NULL;
	char *name = NULL;
	int global = 0;
	int power = 0;

	if (net[r] != SIZE_MAX) {
		return net[r];
	}
	for (size_t i = 0; i < nd->n; i++) {
		if (root_of(nd->up, i) == r) {
			pins += i < nd->wire0;
			other |= i >= nd->wire0 && !is_nc(s, nd, i);
		}
	}
	if (!other && pins < 2) {
		return SIZE_MAX;
	}
	name = net_name(s, nd, r, &global, &power);
	if (!name) {
		char n[WHERE_LEN];

		xsnprintf(n, "N%zu", s->nnet + 1);
		name = xstrdup(n);
	}
	s->net = more(s->net, s->nnet, sizeof *s->net);
	t = &s->net[s->nnet];
	memset(t, 0, sizeof *t);
	t->name = name;
	t->global = global;
	t->klass = power ? xstrdup("power") : NULL;
	net[r] = s->nnet;
	return s->nnet++;
}

// The net of the pin named w, PART.PIN, or NULL with a fault.
static struct sch_net *pin_net(struct sch *s, const char *w, int line)
{
	const char *dot = strrchr(w, '.');
	size_t len = dot ? (size_t)(dot - w) : 0;

	for (size_t j = 0; dot && j < s->npart; j++) {
		const struct sch_part *q = &s->part[j];

		if (strlen(q->name) != len || strncmp(q->name, w, len) != 0) {
			continue;
		}
		for (size_t p = 0; p < q->sym->npin; p++) {
			if (strcmp(q->sym->pin[p].name, dot + 1) != 0) {
				continue;
			}
			if (q->net[p] == SIZE_MAX) {
				sch_fault(s, line, SIZE_MAX, 0, 0,
					  "pin %s is on no net", w);
				return NULL;
			}
			return &s->net[q->net[p]];
		}
	}
	sch_fault(s, line, SIZE_MAX, 0, 0, "no net nor pin is named %s", w);
	return NULL;
}

// Gives the nets their classes by the class statements, each net named
// by its name or a pin on it; a net of power may go to power.NAME.
static void classes(struct sch *s, const struct klass *c, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		struct sch_net *t = NULL;

		for (size_t k = 0; k < s->nnet; k++) {
			if (!strcmp(s->net[k].name, c[i].net)) {
				t = &s->net[k];
			}
		}
		if (!t) {
			t = pin_net(s, c[i].net, c[i].line);
		}
		if (!t) {
			continue;
		} else if (t->klass && !strcmp(t->klass, "power") &&
			   !strncmp(c[i].klass, "power.", strlen("power."))) {
			free(t->klass);
			t->klass = xstrdup(c[i].klass);
		} else if (t->klass && strcmp(t->klass, c[i].klass) != 0) {
			sch_fault(s, c[i].line, SIZE_MAX, 0, 0,
				  "net %s is of class %s and of class %s",
				  t->name, t->klass, c[i].klass);
		} else if (!t->klass) {
			t->klass = xstrdup(c[i].klass);
		}
	}
	for (size_t k = 0; k < s->nwidth; k++) {
		const char *w = s->width[k].klass;
		int any = 0;

		for (size_t t = 0; !any && t < s->nnet; t++) {
			any = s->net[t].klass && !strcmp(s->net[t].klass, w);
		}
		if (!any) {
			sch_fault(s, s->width[k].line, SIZE_MAX, 0, 0,
				  "class %s: no net is of it",
				  s->width[k].klass);
		}
	}
}

// Gives the nets their voltages by the volt statements v, each net
// named by its name or a pin on it; two voltages on a net are a fault.
static void volts(struct sch *s, const struct klass *v, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		struct sch_net *t = NULL;

		for (size_t k = 0; k < s->nnet; k++) {
			if (!strcmp(s->net[k].name, v[i].net)) {
				t = &s->net[k];
			}
		}
		if (!t) {
			t = pin_net(s, v[i].net, v[i].line);
		}
		if (!t) {
			continue;
		} else if (t->volt &&
			   strtod(t->volt, NULL) != strtod(v[i].klass, NULL)) {
			sch_fault(s, v[i].line, SIZE_MAX, 0, 0,
				  "net %s is at %s V and at %s V", t->name,
				  t->volt, v[i].klass);
		} else if (!t->volt) {
			t->volt = xstrdup(v[i].klass);
		}
	}
}

// Joins the pins into nets, and gives each pin, wire, label and flag
// its net.
static void connect(struct sch *s)
{
	struct nodes nd;
	size_t *net = NULL;

	memset(&nd, 0, sizeof nd);
	nd.pin0 = xmalloc((s->npart + 1) * sizeof *nd.pin0);
	for (size_t j = 0; j < s->npart; j++) {
		nd.pin0[j] = nd.n;
		nd.n += s->part[j].sym->npin;
	}
	nd.wire0 = nd.n;
	nd.mark0 = nd.wire0 + s->nwire;
	nd.n = nd.mark0 + s->nmark;
	nd.up = xmalloc((nd.n + 1) * sizeof *nd.up);
	net = xmalloc((nd.n + 1) * sizeof *net);
	for (size_t k = 0; k < nd.n; k++) {
		nd.up[k] = k;
		net[k] = SIZE_MAX;
	}
	gather(s, &nd);
	if (nd.npt) {
		qsort(nd.pt, nd.npt, sizeof *nd.pt, by_point);
	}
	for (size_t a = 0, b = 0; a < nd.npt; a = b) {
		for (b = a + 1; b < nd.npt && !by_point(&nd.pt[a], &nd.pt[b]);
		     b++) {
		}
		join_group(s, &nd, a, b);
	}
	join_pieces(s, &nd);
	loose_ends(s, &nd);
	join_names(s, &nd);
	for (size_t j = 0; j < s->npart; j++) {
		struct sch_part *q = &s->part[j];

		for (size_t p = 0; p < q->sym->npin; p++) {
			struct sch_net *t = NULL;

			q->net[p] = net_of(s, &nd, net, nd.pin0[j] + p);
			if (q->net[p] == SIZE_MAX) {
				continue;
			}
			t = &s->net[q->net[p]];
			if (q->nc[p]) {
				sch_fault(s, q->nc[p], SIZE_MAX, 0, 0,
					  "%s.%s is marked nc but is on net %s",
					  q->ref, q->sym->pin[p].num, t->name);
			}
			t->end = more(t->end, t->nend, sizeof *t->end);
			t->end[t->nend].part = j;
			t->end[t->nend++].pin = p;
		}
	}
	for (size_t w = 0; w < s->nwire; w++) {
		s->wire[w].net = net_of(s, &nd, net, nd.wire0 + w);
	}
	for (size_t m = 0; m < s->nmark; m++) {
		if (s->mark[m].kind <= SCH_FLAG) {
			s->mark[m].net = net_of(s, &nd, net, nd.mark0 + m);
		}
	}
	free(net);
	free(nd.up);
	free(nd.pin0);
	free(nd.pt);
}

// The directory of path, a new string ("." for none).
static char *dir_of(const char *path)
{
	const char *slash = strrchr(path, '/');
	size_t n = slash ? (size_t)(slash - path) : 0;
	char *d = xmalloc(n + 2);

	if (!slash) {
		d[0] = '.';
		d[1] = 0;
		return d;
	}
	memcpy(d, path, n ? n : 1);
	d[n ? n : 1] = 0;
	return d;
}

// Gives each page the sheet and fields said before the first.
static void page_defaults(struct sch *s, const struct reader *rd)
{
	for (size_t k = 0; k < s->npage; k++) {
		struct sch_page *pg = &s->page[k];

		if (!pg->sheet) {
			pg->sheet = xstrdup(rd->sheet ? rd->sheet : "sch_a");
		}
		for (size_t i = 0; i < rd->nfield; i++) {
			size_t j = 0;

			while (j < pg->nfield &&
			       strcmp(pg->field[j].key, rd->field[i].key)) {
				j++;
			}
			if (j == pg->nfield) {
				pg->field = more(pg->field, pg->nfield,
						 sizeof *pg->field);
				pg->field[pg->nfield] = rd->field[i];
				pg->field[pg->nfield].key =
					xstrdup(rd->field[i].key);
				pg->field[pg->nfield++].text =
					xstrdup(rd->field[i].text);
			}
		}
	}
}

int sch_read(struct sch *s, const char *file)
{
	struct reader rd;
	FILE *f = fopen(file, "r");
	int no = 0;
	int r = 0;

	memset(&rd, 0, sizeof rd);
	rd.s = s;
	s->file = file;
	s->root = xrealloc((void *)s->root, (s->nroot + 1) * sizeof *s->root);
	memmove((void *)(s->root + 1), (void *)s->root,
		s->nroot * sizeof *s->root);
	s->root[0] = dir_of(file);
	s->nroot++;
	if (!f) {
		sch_fault(s, 0, SIZE_MAX, 0, 0, "cannot read it");
		return (int)s->nfault;
	}
	while ((r = next_line(f, &rd.l, &no)) != 0) {
		if (r < 0) {
			bad(&rd, "a quote is not closed");
		} else {
			statement(&rd);
		}
	}
	(void)fclose(f);
	if (!s->npage) {
		sch_fault(s, 0, SIZE_MAX, 0, 0, "no page");
	}
	page_defaults(s, &rd);
	connect(s);
	classes(s, rd.cls, rd.ncls);
	volts(s, rd.volt, rd.nvolt);
	for (size_t i = 0; i < rd.ncls; i++) {
		free(rd.cls[i].klass);
		free(rd.cls[i].net);
	}
	for (size_t i = 0; i < rd.nvolt; i++) {
		free(rd.volt[i].klass);
		free(rd.volt[i].net);
	}
	free(rd.volt);
	for (size_t i = 0; i < rd.nfield; i++) {
		free(rd.field[i].key);
		free(rd.field[i].text);
	}
	free(rd.cls);
	free(rd.field);
	free(rd.sheet);
	free_line(&rd.l);
	return (int)s->nfault;
}

int sch_options(struct sch *s, int argc, char **argv, const char *flags,
		const char **opt, const char *usage)
{
	int i = 1;
	char lib[PATH_LEN];
	char *dir = dir_of(argv[0]);

	memset(s, 0, sizeof *s);
	for (; i < argc && argv[i][0] == '-' && argv[i][1]; i++) {
		const char *f = strchr(flags, argv[i][1]);
		size_t k = 0;

		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			s->root = xrealloc((void *)s->root,
					   (s->nroot + 1) * sizeof *s->root);
			s->root[s->nroot++] = xstrdup(argv[++i]);
			continue;
		}
		if (!f || argv[i][2] || *f == ':' ||
		    (f[1] == ':' && i + 1 >= argc)) {
			die("%s", usage);
		}
		for (const char *c = flags; c < f; c++) {
			k += *c != ':';
		}
		opt[k] = f[1] == ':' ? argv[++i] : "";
	}
	if (i != argc - 1) {
		die("%s", usage);
	}
	xsnprintf(lib, "%s/../lib", dir);
	free(dir);
	s->root = xrealloc((void *)s->root, (s->nroot + 1) * sizeof *s->root);
	s->root[s->nroot++] = xstrdup(lib);
	return i;
}

// A group: its name and the dots in it.
struct group {
	char *name;
	size_t depth;
};

char **sch_groups(const struct sch *s, size_t *count)
{
	struct group *g = NULL;
	char **names = NULL;
	size_t n = 0;

	for (size_t j = 0; j < s->npart; j++) {
		const char *name = s->part[j].name;
		const char *dot = strchr(name, '.');
		size_t depth = 0;

		if (s->part[j].sym->offboard) {
			continue;
		}
		while (dot && (dot = strchr(dot + 1, '.')) != NULL) {
			size_t len = (size_t)(dot - name);
			size_t k = 0;

			depth++;
			while (k < n && (strlen(g[k].name) != len ||
					 strncmp(g[k].name, name, len))) {
				k++;
			}
			if (k == n) {
				g = xrealloc(g, (n + 1) * sizeof *g);
				g[n].name = xmalloc(len + 1);
				memcpy(g[n].name, name, len);
				g[n].name[len] = 0;
				g[n++].depth = depth;
			}
		}
	}
	// The deepest first, those of one depth kept in order.
	for (size_t k = 1; k < n; k++) {
		for (size_t m = k; m > 0 && g[m - 1].depth < g[m].depth; m--) {
			struct group t = g[m];

			g[m] = g[m - 1];
			g[m - 1] = t;
		}
	}
	names = xmalloc((n + 1) * sizeof *names);
	for (size_t k = 0; k < n; k++) {
		names[k] = g[k].name;
	}
	free(g);
	*count = n;
	return names;
}

// The Rev field of page pg, or NULL.
static const char *page_rev(const struct sch_page *pg)
{
	const char *r = NULL;

	for (size_t i = 0; i < pg->nfield; i++) {
		if (!strcmp(pg->field[i].key, "Rev")) {
			r = pg->field[i].text;
		}
	}
	return r;
}

const char *sch_rev(struct sch *s)
{
	const char *rev = NULL;
	size_t k = 0;

	while (k < s->npage && !page_rev(&s->page[k])) {
		k++;
	}
	if (k == s->npage) {
		return NULL;
	}
	for (k = 0; k < s->npage; k++) {
		const struct sch_page *pg = &s->page[k];
		const char *r = page_rev(pg);

		if (!r) {
			sch_fault(s, pg->line, k, 0, 0,
				  "page %zu has no field Rev", k + 1);
			return NULL;
		}
		if (rev && strcmp(r, rev) != 0) {
			sch_fault(s, pg->line, k, 0, 0,
				  "page %zu is of Rev %s, not %s", k + 1, r,
				  rev);
			return NULL;
		}
		rev = r;
	}
	return rev;
}

void sch_untested(const struct sch_sym *y, char *buf, size_t n)
{
	const char *sym = y->shape ? y->shape->name : y->name;
	int both = y->untested == (SCH_UNTESTED_SYM | SCH_UNTESTED_TABLE);

	(void)snprintf(buf, n, "%s%s%s%s",
		       y->untested & SCH_UNTESTED_SYM ? "symbol:" : "",
		       y->untested & SCH_UNTESTED_SYM ? sym : "",
		       both				? ",table:" :
		       y->untested & SCH_UNTESTED_TABLE ? "table:" :
							  "",
		       y->untested & SCH_UNTESTED_TABLE ? y->name : "");
}

static void free_sym(struct sch_sym *y)
{
	const struct sch_sym *sh = y->shape;

	for (size_t p = 0; p < y->npin; p++) {
		struct sch_pin *q = &y->pin[p];

		if (sh ? q->num != sh->pin[p].num : q->num != q->name) {
			free(q->num);
		}
		if (!sh) {
			free(q->name);
			free(q->type);
		}
	}
	free(y->pin);
	free(y->name);
	free(y->nc);
	if (sh) {
		if (y->prefix != sh->prefix) {
			free(y->prefix);
		}
		free(y);
		return;
	}
	for (size_t d = 0; d < y->ndraw; d++) {
		free(y->draw[d].xy);
	}
	for (size_t u = 0; u < y->nunit; u++) {
		free(y->unit[u].name);
	}
	free(y->draw);
	free(y->unit);
	free(y->prefix);
	free(y->flag);
	free(y->swap);
	free(y->mpn);
	free(y);
}

void sch_free(struct sch *s)
{
	for (size_t k = 0; k < s->npage; k++) {
		for (size_t i = 0; i < s->page[k].nfield; i++) {
			free(s->page[k].field[i].key);
			free(s->page[k].field[i].text);
		}
		free(s->page[k].field);
		free(s->page[k].title);
		free(s->page[k].sheet);
	}
	for (size_t j = 0; j < s->npart; j++) {
		struct sch_part *q = &s->part[j];

		free_fields(q);
		free(q->ref);
		free(q->name);
		free(q->value);
		free(q->footprint);
		free(q->net);
		free(q->nc);
	}
	for (size_t w = 0; w < s->nwire; w++) {
		free(s->wire[w].xy);
		free(s->wire[w].text);
	}
	for (size_t m = 0; m < s->nmark; m++) {
		free(s->mark[m].name);
		free(s->mark[m].text);
	}
	for (size_t t = 0; t < s->nnet; t++) {
		free(s->net[t].name);
		free(s->net[t].klass);
		free(s->net[t].volt);
		free(s->net[t].end);
	}
	for (size_t i = 0; i < s->nfault; i++) {
		free(s->fault[i].text);
	}
	// Tables first: they share their shapes' records.
	for (int tables = 1; tables >= 0; tables--) {
		for (size_t i = 0; i < s->nsym; i++) {
			if (!s->sym[i]->shape == !tables) {
				free_sym(s->sym[i]);
			}
		}
	}
	for (size_t i = 0; i < s->ntable; i++) {
		struct sch_table *t = s->table[i];

		for (size_t p = 0; p < t->npin; p++) {
			free(t->pin[p].name);
			free(t->pin[p].num);
			free(t->pin[p].type);
		}
		free(t->pin);
		free(t->name);
		free(t->path);
		free(t->nc);
		free(t->prefix);
		free(t);
	}
	free((void *)s->table);
	free_list(s->root, s->nroot);
	free_list(s->show, s->nshow);
	free_list(s->require, s->nrequire);
	for (size_t k = 0; k < s->nwidth; k++) {
		free(s->width[k].klass);
	}
	free(s->width);
	for (size_t k = 0; k < s->nrule; k++) {
		free(s->rule[k].name);
		free(s->rule[k].value);
	}
	free(s->rule);
	free(s->page);
	free(s->part);
	free(s->place);
	free(s->wire);
	free(s->mark);
	free(s->net);
	free(s->fault);
	free((void *)s->sym);
}
