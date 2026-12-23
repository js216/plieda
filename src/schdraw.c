// SPDX-License-Identifier: GPL-3.0-only
// schdraw.c -- Draw the pages of a schematic
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: schdraw [-v] [-L LIB]... sheet.sch > sheet.vec
//
// Writes each page of the source (sch(5)) as vec(5), everything where
// the source puts it: the sheet's frame and title block, the wires of
// each net with a dot where three ways or more meet, the parts with
// their designators, values, fields and pin numbers, the flags, labels,
// nc marks, texts and notes; and a fault record for each fault.

#include "schsrc.h"
#include "stroke.h"
#include "util.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USAGE "usage: schdraw [-v] [-L LIB]... sheet.sch > sheet.vec"

#define G SCH_GRID
#define PI 3.14159265358979323846
#define LW 0.5 // The weight of wires.
#define DOT 1.64 // The radius of a junction's dot.
#define TEXT 4.5 // The size of the text of parts and texts,
#define LEAD 7.6 // and from one of its lines to the next.
#define FLAG_TEXT 4.0 // The size of the text of flags and labels,
#define FLAG_DESCENT (FLAG_TEXT / 3) // its descent,
#define FLAG_GAP 3.0 // and a flag's text off its body or point.
#define NAME_TEXT 3.5 // The size of pin names, in the body,
#define NAME_IN 2.16 // in from its edge.
#define LABEL_LINES 16 // The most lines of a part's text.
#define NC_HALF 2.0 // Half the size of an nc mark's cross.
#define CIRCLE_STEPS 48 // Pieces of a circle.
#define NEAR 1e-6
#define LINT_BODY 3.6 // Room between bodies, in points,
#define LINT_TEXT 1.5 // and round a text,
#define LINT_EDGE 0.01 // and how far a wire runs in a body to cross it.
#define LINT_PEN 0.075 // Half the pen of the stroke font, of its size.
#define LINT_STEPS 16 // Pieces of a circle, measured.
#define LINE_LEN 4096

// A sheet template: its paper and records.
struct sheet {
	char *name;
	int untested; // Its status record: 1 untested, 0 tested, -1 none.
	double paper[2];
	char **rec;
	size_t nrec;
};

// A junction's dot: its page, place and net.
struct dot {
	size_t page, net;
	double x, y;
};

static int same(double ax, double ay, double bx, double by)
{
	return fabs(ax - bx) < NEAR && fabs(ay - by) < NEAR;
}

// Reads the sheet template name: its paper, and its line, poly and
// text records; its room is for vecps(1).  Dies if it cannot.
static void read_sheet(const struct sch *s, const char *name, struct sheet *sh)
{
	char file[LINE_LEN];
	char *path = NULL;
	FILE *f = NULL;
	char *buf = NULL;
	size_t cap = 0;
	int no = 0;

	memset(sh, 0, sizeof *sh);
	sh->name = xstrdup(name);
	sh->untested = -1;
	xsnprintf(file, "%s.sheet", name);
	path = sch_lib_file(s, "sheets", file);
	f = path ? fopen(path, "r") : NULL;
	if (!f) {
		die("%s: no sheet %s", s->file, name);
	}
	while (get_line(&buf, &cap, f) >= 0) {
		const char *r = buf + strspn(buf, " \t");
		const char *k = r;
		const char *pa = r;

		no++;
		buf[strcspn(buf, "\r\n")] = 0;
		k += !strncmp(r, "one ", 4)  ? 4 :
		     !strncmp(r, "many ", 5) ? 5 :
					       0;
		if (!strcmp(r, "status tested") ||
		    !strcmp(r, "status untested")) {
			if (sh->untested >= 0) {
				die("%s:%d: a second status record", path, no);
			}
			sh->untested = r[7] == 'u';
			continue;
		}
		if (!*r || *r == '#' || !strncmp(r, "room ", 5) ||
		    scan(&pa, "paper %lf %lf", &sh->paper[0], &sh->paper[1]) ==
			    2) {
			continue;
		}
		if (strncmp(k, "line ", 5) && strncmp(k, "poly ", 5) &&
		    strncmp(k, "text ", 5) && strncmp(k, "logo ", 5)) {
			die("%s:%d: a sheet holds no %.*s record: room, paper, "
			    "line, poly, text and logo",
			    path, no, (int)strcspn(k, " \t"), k);
		}
		sh->rec = xrealloc((void *)sh->rec,
				   (sh->nrec + 1) * sizeof *sh->rec);
		sh->rec[sh->nrec++] = xstrdup(r);
	}
	free(buf);
	(void)fclose(f);
	if (!(sh->paper[0] > 0 && sh->paper[1] > 0)) {
		die("%s: no paper", path);
	}
	// A project's sheet without a status is untested; a library's must
	// say it.
	if (sh->untested < 0 &&
	    (strncmp(path, s->root[0], strlen(s->root[0])) ||
	     path[strlen(s->root[0])] != '/')) {
		die("%s: no status record (schsym(5))", path);
	}
	sh->untested = sh->untested != 0;
	free(path);
}

static void free_sheet(struct sheet *sh)
{
	free(sh->name);
	for (size_t i = 0; i < sh->nrec; i++) {
		free(sh->rec[i]);
	}
	free((void *)sh->rec);
}

// The text of field key of page k, *line set to its statement's line
// (0 for none); NULL for none.
static const char *field(const struct sch *s, size_t k, const char *key,
			 int *line)
{
	static char num[2][32];
	const struct sch_page *pg = &s->page[k];

	*line = 0;
	for (size_t i = 0; i < pg->nfield; i++) {
		if (!strcmp(pg->field[i].key, key)) {
			*line = pg->field[i].line;
			return pg->field[i].text;
		}
	}
	if (!strcmp(key, "Title")) {
		*line = pg->line;
		return pg->title;
	} else if (!strcmp(key, "File")) {
		const char *slash = strrchr(s->file, '/');

		return slash ? slash + 1 : s->file;
	} else if (!strcmp(key, "Page") || !strcmp(key, "Pages")) {
		char *b = num[key[4] == 's'];

		(void)snprintf(b, sizeof num[0], "%zu",
			       key[4] == 's' ? s->npage : k + 1);
		return b;
	}
	return NULL;
}

// Tells a warning: on stderr, and as a warning record at x y.
static void lint_say(double x, double y, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));

// Warns of each character of the text v that the font draws as ?, of
// the thing named what, of line, at x y in points.
static void glyph_warn(const struct sch *s, int line, const char *what,
		       const char *v, double x, double y)
{
	char lack[LINE_LEN];
	size_t at = 0;

	while (stroke_missing(v, &at, lack, sizeof lack)) {
		lint_say(x, y, "%s:%d: warning: %s has %s; drawn as ?", s->file,
			 line, what, lack);
	}
}

// Writes a line or poly record r of a sheet or its logo; each ring of
// a poly after a hole as clear.
static void write_shape(const char *r)
{
	if (!strncmp(r, "poly ", 5) && strstr(r, " hole ")) {
		const char *h = strstr(r, " hole ");

		printf("%.*s\n", (int)(h - r), r);
		while (h) {
			const char *n = strstr(h + 1, " hole ");
			int len = n ? (int)(n - h) - 6 : (int)strlen(h) - 6;

			printf("clear\npoly %.*s\ndark\n", len, h + 6);
			h = n;
		}
	} else if (!strncmp(r, "line ", 5)) {
		printf("line %.2f %s\n", LW, r + 5);
	} else {
		printf("%s\n", r);
	}
}

// Writes the logo of page k, its field Logo, into the slot of the logo
// record r of the sheet; nothing if the field is empty.  Dies if no
// library has it.
static void write_logo(const struct sch *s, size_t k, const char *r)
{
	int line = 0;
	const char *v = field(s, k, "Logo", &line);
	const char *p = r;
	double slot[4];
	char file[LINE_LEN];
	char *path = NULL;
	char **rec = NULL;
	size_t n = 0;

	if (!v || !*v) {
		return;
	}
	if (scan(&p, "logo %lf %lf %lf %lf", &slot[0], &slot[1], &slot[2],
		 &slot[3]) != 4 ||
	    !(slot[2] > slot[0]) || !(slot[3] > slot[1])) {
		die("%s: sheet %s: a logo record is logo X0 Y0 X1 Y1", s->file,
		    s->page[k].sheet);
	}
	xsnprintf(file, "%s.logo", v);
	path = sch_lib_file(s, "sheets", file);
	if (!path) {
		die("%s:%d: no logo %s", s->file, line, v);
	}
	rec = logo_place(path, slot, &n);
	if (line) {
		printf("source %s:%d\n", s->file, line);
	}
	for (size_t i = 0; i < n; i++) {
		write_shape(rec[i]);
		free(rec[i]);
	}
	if (line) {
		printf("source\n");
	}
	free((void *)rec);
	free(path);
}

// The record r of a sheet without its one or many, NULL if it is not
// drawn in a schematic of npage pages.
static const char *sheet_rec(const char *r, size_t npage)
{
	if (!strncmp(r, "one ", 4)) {
		return npage == 1 ? r + 4 : NULL;
	}
	if (!strncmp(r, "many ", 5)) {
		return npage == 1 ? NULL : r + 5;
	}
	return r;
}

// Writes the sheet's records for page k: a text of a field filled in,
// or left out if the field is empty, and the logo; one or many as there
// are pages.
static void write_sheet(const struct sch *s, size_t k, const struct sheet *sh)
{
	for (size_t i = 0; i < sh->nrec; i++) {
		const char *r = sheet_rec(sh->rec[i], s->npage);
		const char *d = NULL;

		if (!r) {
			continue;
		}
		d = strstr(r, " $");
		if (!strncmp(r, "text ", 5) && d) {
			int line = 0;
			const char *v = field(s, k, d + 2, &line);

			if (v && *v) {
				double x = 0;
				double y = 0;

				if (line &&
				    sscanf(r, "text %*s %*s %*s %lf %lf", &x,
					   &y) == 2) {
					char what[LINE_LEN];

					(void)snprintf(what, sizeof what,
						       "the field %s (%s)",
						       d + 2, v);
					glyph_warn(s, line, what, v, x, y);
				}
				if (line) {
					printf("source %s:%d\n", s->file, line);
				}
				printf("%.*s %s\n", (int)(d - r), r, v);
				if (line) {
					printf("source\n");
				}
			}
		} else if (!strncmp(r, "logo ", 5)) {
			write_logo(s, k, r);
		} else {
			write_shape(r);
		}
	}
}

// Writes a point in points of x y in grid units.
static void put_pt(double x, double y)
{
	printf(" %.3f %.3f", x * G, y * G);
}

// The degree of x y of page k: a pin's end counts 1, a wire's end 1, a
// wire running through 2.
static int degree(const struct sch *s, size_t k, double x, double y)
{
	int d = 0;

	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];

		for (size_t p = 0;
		     pl->page == k && p < s->part[pl->part].sym->npin; p++) {
			double px = 0;
			double py = 0;

			if (sch_on_unit(s, pl, p)) {
				sch_pin_at(s, pl, p, &px, &py);
				d += same(px, py, x, y);
			}
		}
	}
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t j = 0; wi->page == k && j < wi->n; j++) {
			const double *a = &wi->xy[2 * j];

			if (same(a[0], a[1], x, y)) {
				d += j == 0 || j + 1 == wi->n ? 1 : 2;
			} else if (j + 1 < wi->n) {
				const double *b = a + 2;
				double dx = b[0] - a[0];
				double dy = b[1] - a[1];
				double l2 = (dx * dx) + (dy * dy);
				double t = l2 > 0 ? (((x - a[0]) * dx) +
						     ((y - a[1]) * dy)) /
							    l2 :
						    0;
				double c =
					((x - a[0]) * dy) - ((y - a[1]) * dx);

				d += t > 0 && t < 1 &&
						     fabs(c) < 1e-3 * sqrt(l2) ?
					     2 :
					     0;
			}
		}
	}
	return d;
}

// Adds a dot at x y of page k, of net t, if three ways meet there and
// it has none yet.
static void try_dot(const struct sch *s, struct dot **dot, size_t *n, size_t k,
		    double x, double y, size_t t)
{
	for (size_t d = 0; d < *n; d++) {
		if ((*dot)[d].page == k &&
		    same((*dot)[d].x, (*dot)[d].y, x, y)) {
			return;
		}
	}
	if (t == SIZE_MAX || degree(s, k, x, y) < 3) {
		return;
	}
	*dot = xrealloc(*dot, (*n + 1) * sizeof **dot);
	(*dot)[*n].page = k;
	(*dot)[*n].net = t;
	(*dot)[*n].x = x;
	(*dot)[(*n)++].y = y;
}

// The dots of the junctions: at the points of the wires and the pins'
// ends where three ways meet.
static struct dot *find_dots(const struct sch *s, size_t *ndot)
{
	struct dot *dot = NULL;
	size_t n = 0;

	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t j = 0; j < wi->n; j++) {
			try_dot(s, &dot, &n, wi->page, wi->xy[2 * j],
				wi->xy[(2 * j) + 1], wi->net);
		}
	}
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];
		const struct sch_part *q = &s->part[pl->part];

		for (size_t p = 0; p < q->sym->npin; p++) {
			double x = 0;
			double y = 0;

			if (sch_on_unit(s, pl, p)) {
				sch_pin_at(s, pl, p, &x, &y);
				try_dot(s, &dot, &n, pl->page, x, y, q->net[p]);
			}
		}
	}
	*ndot = n;
	return dot;
}

// Writes what is at x y of page k, an end of a wire: a pin, REF.NUM; a
// flag or label, KIND:NET; else -.
static void put_end(const struct sch *s, size_t k, double x, double y)
{
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];
		const struct sch_part *q = &s->part[pl->part];

		for (size_t p = 0; pl->page == k && p < q->sym->npin; p++) {
			double px = 0;
			double py = 0;

			sch_pin_at(s, pl, p, &px, &py);
			if (sch_on_unit(s, pl, p) && same(px, py, x, y)) {
				printf(" %s.%s", q->ref, q->sym->pin[p].num);
				return;
			}
		}
	}
	for (size_t m = 0; m < s->nmark; m++) {
		const struct sch_mark *mk = &s->mark[m];

		if (mk->page == k && mk->kind <= SCH_FLAG &&
		    same(mk->x, mk->y, x, y)) {
			const char *kind = mk->kind == SCH_LABEL ? "label" :
					   !strcmp(mk->sym->flag, "port") ?
								   "port" :
								   "global";

			printf(" %s:%s", kind, mk->name);
			return;
		}
	}
	printf(" -");
}

static void open_net(const struct sch *s, size_t t)
{
	printf("net %s%s%s\n", s->net[t].name, s->net[t].klass ? " class " : "",
	       s->net[t].klass ? s->net[t].klass : "");
}

// Writes the brackets of the nets of page k: their wires and dots.
static void write_nets(const struct sch *s, size_t k, const struct dot *dot,
		       size_t ndot)
{
	for (size_t t = 0; t < s->nnet; t++) {
		int open = 0;

		for (size_t w = 0; w < s->nwire; w++) {
			const struct sch_wire *wi = &s->wire[w];

			if (wi->page != k || wi->net != t) {
				continue;
			}
			if (!open++) {
				open_net(s, t);
			}
			printf("line %.3f", LW);
			for (size_t j = 0; j < wi->n; j++) {
				put_pt(wi->xy[2 * j], wi->xy[(2 * j) + 1]);
			}
			printf("\nwire %s:%d", s->file, wi->line);
			put_end(s, k, wi->xy[0], wi->xy[1]);
			put_end(s, k, wi->xy[2 * wi->n - 2],
				wi->xy[2 * wi->n - 1]);
			printf(" %s\npath", wi->text);
			for (size_t j = 0; j < wi->n; j++) {
				put_pt(wi->xy[2 * j], wi->xy[(2 * j) + 1]);
			}
			printf("\n");
		}
		for (size_t d = 0; d < ndot; d++) {
			if (dot[d].page == k && dot[d].net == t) {
				if (!open++) {
					open_net(s, t);
				}
				printf("disk %.3f %.3f %.3f\n", dot[d].x * G,
				       dot[d].y * G, DOT);
			}
		}
		if (open) {
			printf("net\n");
		}
	}
}

// Writes the drawing of a symbol's unit as pl stands, in points.
static void write_drawing(const struct sch_sym *y, const struct sch_place *pl)
{
	for (size_t i = 0; i < y->ndraw; i++) {
		const struct sch_draw *d = &y->draw[i];
		double x = 0;
		double v = 0;

		if (d->unit >= 0 && (size_t)d->unit != pl->unit) {
			continue;
		}
		if (d->kind >= SCH_CIRCLE) {
			sch_turn(pl, d->xy[0], d->xy[1], &x, &v);
			x += pl->x * G;
			v += pl->y * G;
			if (d->kind == SCH_DISK) {
				printf("disk %.3f %.3f %.3f\n", x, v, d->xy[2]);
				continue;
			}
			printf("line %.3f", d->w);
			for (int k = 0; k <= CIRCLE_STEPS; k++) {
				double a = 2 * PI * k / CIRCLE_STEPS;

				printf(" %.3f %.3f", x + (d->xy[2] * cos(a)),
				       v + (d->xy[2] * sin(a)));
			}
			printf("\n");
			continue;
		}
		if (d->kind == SCH_BLANK) {
			printf("clear\n");
		}
		if (d->kind == SCH_LINE || d->kind == SCH_LOOP) {
			printf("line %.3f", d->w);
		} else {
			printf("poly");
		}
		for (size_t k = 0; k <= d->n / 2; k++) {
			size_t j = k % (d->n / 2);

			if (k == d->n / 2 && d->kind != SCH_LOOP) {
				break;
			}
			sch_turn(pl, d->xy[2 * j], d->xy[(2 * j) + 1], &x, &v);
			printf(" %.3f %.3f", x + (pl->x * G), v + (pl->y * G));
		}
		printf("\n%s", d->kind == SCH_BLANK ? "dark\n" : "");
	}
}

// The box of the body of the unit of pl, of symbol y, in points: x0 y0 x1 y1.
static void body_box(const struct sch_sym *y, const struct sch_place *pl,
		     double b[4])
{
	const double *u = y->unit[pl->unit].box;
	double x0 = 0;
	double y0 = 0;
	double x1 = 0;
	double y1 = 0;

	sch_turn(pl, u[0], u[1], &x0, &y0);
	sch_turn(pl, u[2], u[3], &x1, &y1);
	b[0] = (pl->x + fmin(x0, x1)) * G;
	b[1] = (pl->y + fmin(y0, y1)) * G;
	b[2] = (pl->x + fmax(x0, x1)) * G;
	b[3] = (pl->y + fmax(y0, y1)) * G;
}

// How far the lead of a pin pointing way, its end at x v, runs from
// the body box b to its end, in points; 0 for one that stands in the
// body.
static double lead_len(int way, double x, double v, const double b[4])
{
	double l = way == SCH_L ? b[0] - x :
		   way == SCH_R ? x - b[2] :
		   way == SCH_U ? v - b[3] :
				  b[1] - v;

	return fmax(l, 0);
}

// A text to draw: what it says, its size, its baseline's place in
// points, turned angle degrees (0 or 90), aligned just (0 left, 1
// middle, 2 right).
struct text {
	const char *s;
	double size, x, y;
	int angle, just;
};

static void put_text(const struct text *t)
{
	printf("text %.3f %d %d %.3f %.3f %s\n", t->size, t->angle, t->just,
	       t->x, t->y, t->s);
}

// The number of a pin pointing way, its end at x v, its lead l long,
// into t: above a lead across, centred on it, right of one up or down,
// the middle of its height on it; SCH_NUM_ALONG in from the end, or less,
// to keep SCH_NUM_CLEAR from the body.  Of a pin with an nc mark on it or
// in the way (nc set), in from the end far enough that its strokes
// keep SCH_NUM_CLEAR from the column of the mark too, or, on a lead too
// short for both, midway between the mark and the body.
static void number_text(int way, double x, double v, double l, int nc,
			const char *num, struct text *t)
{
	int across = way == SCH_L || way == SCH_R;
	double half =
		(across ? stroke_width(num, SCH_NUM_TEXT) : SCH_NUM_TEXT) / 2;
	double far = l - SCH_NUM_CLEAR - half;
	double d = l > 0 ? fmin(SCH_NUM_ALONG, far) : SCH_NUM_ALONG;

	if (nc) {
		double near = NC_HALF + SCH_NUM_CLEAR + half +
			      (LINT_PEN * SCH_NUM_TEXT);

		d = l <= 0 || near <= far ? fmax(d, near) : (NC_HALF + l) / 2;
	}
	t->s = num;
	t->size = SCH_NUM_TEXT;
	t->angle = 0;
	t->just = across;
	t->x = across ? x + (way == SCH_L ? d : -d) : x + SCH_NUM_RIGHT;
	t->y = across ? v + SCH_NUM_OFF : v + (way == SCH_U ? -d : d) - half;
}

// Whether page k has an nc mark at x y, in grid units.
static int nc_at(const struct sch *s, size_t k, double x, double y)
{
	for (size_t i = 0; i < s->nmark; i++) {
		const struct sch_mark *m = &s->mark[i];

		if (m->kind == SCH_NC && m->page == k &&
		    same(m->x, m->y, x, y)) {
			return 1;
		}
	}
	return 0;
}

// The name of a pin pointing way, its end at x v, into t: inside the
// body box b, NAME_IN in from the edge its lead meets, the middle of
// its height on the line of the lead: of a lead across flat, of one
// up or down turned to read upward.
static void name_text(int way, double x, double v, const double b[4],
		      const char *name, struct text *t)
{
	int across = way == SCH_L || way == SCH_R;

	t->s = name;
	t->size = NAME_TEXT;
	t->angle = across ? 0 : 90;
	t->just = way == SCH_L || way == SCH_D ? 0 : 2;
	t->x = way == SCH_L ? b[0] + NAME_IN :
	       way == SCH_R ? b[2] - NAME_IN :
			      x + (NAME_TEXT / 2);
	t->y = across	    ? v - (NAME_TEXT / 2) :
	       way == SCH_U ? b[3] - NAME_IN :
			      b[1] + NAME_IN;
}

static void text_box(const struct text *t, double b[4]);
static int nc_near(const struct sch *s, size_t k, const struct text *t);

// The number of pin p of pl, its body box b, into t, if the symbol
// draws the pins' numbers, and its name into n, if it draws names; 0
// for a pin not on the unit of pl.
static int pin_texts(const struct sch *s, const struct sch_place *pl, size_t p,
		     const double b[4], struct text *t, struct text *n)
{
	const struct sch_sym *y = s->part[pl->part].sym;
	int way = sch_turn_way(pl, y->pin[p].way);
	int nc = 0;
	double x = 0;
	double v = 0;

	if (!sch_on_unit(s, pl, p)) {
		return 0;
	}
	sch_pin_at(s, pl, p, &x, &v);
	nc = nc_at(s, pl->page, x, v);
	x *= G;
	v *= G;
	number_text(way, x, v, lead_len(way, x, v, b), nc, y->pin[p].num, t);
	if (!nc && nc_near(s, pl->page, t)) {
		number_text(way, x, v, lead_len(way, x, v, b), 1, y->pin[p].num,
			    t);
	}
	name_text(way, x, v, b, y->pin[p].name, n);
	return 1;
}

// Writes the pins of pl: their records, and their numbers by the
// leads and names in the body if the symbol draws them.
static void write_pins(const struct sch *s, const struct sch_place *pl,
		       const double b[4])
{
	const struct sch_part *q = &s->part[pl->part];
	const struct sch_sym *y = q->sym;

	for (size_t p = 0; p < y->npin; p++) {
		struct text t;
		struct text n;
		double x = 0;
		double v = 0;

		if (!pin_texts(s, pl, p, b, &t, &n)) {
			continue;
		}
		sch_pin_at(s, pl, p, &x, &v);
		printf("pin %s.%s %.3f %.3f\n", q->ref, y->pin[p].num, x * G,
		       v * G);
		if (y->numbers) {
			put_text(&t);
		}
		if (y->names) {
			put_text(&n);
		}
	}
}

// Whether the source shows the field name of q on the drawing: for
// every part, or for q.
static int shown(const struct sch *s, const struct sch_part *q,
		 const char *name)
{
	for (size_t i = 0; i < s->nshow; i++) {
		if (!strcmp(s->show[i], name)) {
			return 1;
		}
	}
	for (size_t i = 0; i < q->nshow; i++) {
		if (!strcmp(q->show[i], name)) {
			return 1;
		}
	}
	return 0;
}

// A line of the text of a part: what it says, its baseline's place and
// its alignment (0 left, 1 middle, 2 right), in points.
struct label_line {
	char text[LINE_LEN];
	double x, y;
	int just;
};

// The height of a block of n lines of text, from the top of the first
// line's capitals to the bottom of the last's descent.
static double block_height(size_t n)
{
	return TEXT + ((double)(n - 1) * LEAD) + SCH_DESCENT;
}

// Sets the places of the n lines of l as a block whose first baseline
// is at x y, aligned just.
static void set_block(struct label_line *l, size_t n, double x, double y,
		      int just)
{
	for (size_t i = 0; i < n; i++) {
		l[i].x = x;
		l[i].y = y - ((double)i * LEAD);
		l[i].just = just;
	}
}

// Whether the text of pl has a value line, after its designator.
static int label_value(const struct sch *s, const struct sch_place *pl)
{
	const struct sch_part *q = &s->part[pl->part];

	return q->value || q->dnp;
}

// The side of the text of pl when it says none: the side its symbol
// says, turned with it; with none said, right of a part whose pins run
// up and down (more of them point so than left or right), above one
// whose pins run left and right, the other side if it is mirrored, and
// the other side again if a pin points out of the side so found and
// none out of its opposite; right, turned with it, of a part whose
// pins run neither way.
static int text_side(const struct sch *s, const struct sch_place *pl)
{
	const struct sch_sym *y = s->part[pl->part].sym;
	int n[4] = { 0, 0, 0, 0 };
	int side = y->unit[pl->unit].side;

	if (side >= 0) {
		return sch_turn_way(pl, side);
	}
	for (size_t p = 0; p < y->npin; p++) {
		if (sch_on_unit(s, pl, p)) {
			n[sch_turn_way(pl, y->pin[p].way)]++;
		}
	}
	if (n[SCH_U] + n[SCH_D] == n[SCH_R] + n[SCH_L]) {
		return sch_turn_way(pl, SCH_R);
	}
	side = n[SCH_U] + n[SCH_D] > n[SCH_R] + n[SCH_L] ? SCH_R : SCH_U;
	if (pl->mirror) {
		side = (side + 2) % 4;
	}
	if (n[side] && !n[(side + 2) % 4]) {
		side = (side + 2) % 4;
	}
	return side;
}

// The lines of the text of pl into l, at most LABEL_LINES, their number
// returned: its designator, and its value and the fields shown, a line
// each.  The designator stands on its side of the body box b, or at its
// ref; the value and fields under it, aligned as it is, or at its val.
// Each block at a place given stands with the middle of its height there.
static size_t label_lines(const struct sch *s, const struct sch_place *pl,
			  const double b[4], struct label_line *l)
{
	const struct sch_part *q = &s->part[pl->part];
	size_t n = 0;
	size_t nd = 0;
	int side = pl->side >= 0 ? pl->side : text_side(s, pl);
	double h = 0;
	double x = 0;
	double y = 0;
	int just = side == SCH_R ? 0 : side == SCH_L ? 2 : 1;

	sch_unit_ref(s, pl, l[n++].text, sizeof l[0].text);
	if (label_value(s, pl)) {
		xsnprintf(l[n++].text, "%s%s%s", q->value ? q->value : "",
			  q->value && q->dnp ? " " : "", q->dnp ? "DNP" : "");
	}
	for (size_t i = 0; i < q->nfield && n < LABEL_LINES; i++) {
		if (shown(s, q, q->field[2 * i])) {
			xsnprintf(l[n++].text, "%s", q->field[(2 * i) + 1]);
		}
	}
	nd = pl->has_val ? 1 : n;
	h = block_height(nd);
	x = side == SCH_R ? b[2] + SCH_GAP :
	    side == SCH_L ? b[0] - SCH_GAP :
			    (b[0] + b[2]) / 2;
	y = side == SCH_U ? b[3] + SCH_GAP + h - TEXT :
	    side == SCH_D ? b[1] - SCH_GAP - TEXT :
			    ((b[1] + b[3]) / 2) + (h / 2) - TEXT;
	if (pl->has_ref) {
		x = pl->ref[0] * G;
		y = (pl->ref[1] * G) + (h / 2) - TEXT;
		just = pl->ref_just;
	}
	set_block(l, nd, x, y, just);
	if (nd < n) {
		set_block(l + nd, n - nd, pl->val[0] * G,
			  (pl->val[1] * G) + (block_height(n - nd) / 2) - TEXT,
			  pl->val_just);
	}
	return n;
}

// Writes the label record of the block of the m lines of pl from l:
// where a ref or a val option (val set) would place it.
static void write_block(const struct sch *s, const struct sch_place *pl,
			const struct label_line *l, size_t m, int val)
{
	static const char *const justs[] = { "left", "middle", "right" };
	double y = l->y - (block_height(m) / 2) + TEXT;

	printf("label %s %.10g %.10g %s %s:%d\n", val ? "val" : "ref", l->x / G,
	       y / G, justs[l->just], s->file, pl->line);
}

// Writes the text of pl, its body box b, each block after its label
// record.
static void write_label(const struct sch *s, const struct sch_place *pl,
			const double b[4])
{
	struct label_line l[LABEL_LINES];
	size_t n = label_lines(s, pl, b, l);
	size_t nd = pl->has_val ? 1 : n;

	for (size_t i = 0; i < n; i++) {
		struct text t = {
			l[i].text, TEXT, l[i].x, l[i].y, 0, l[i].just
		};

		if (!i || i == nd) {
			write_block(s, pl, l + i, i ? n - nd : nd, i > 0);
		}
		put_text(&t);
	}
}

// Whether pl is the first place of its part, of the units of one.
static int first_place(const struct sch *s, const struct sch_place *pl)
{
	for (const struct sch_place *o = s->place; o < pl; o++) {
		if (o->part == pl->part) {
			return 0;
		}
	}
	return 1;
}

// Writes the field records of part q: what it is, for the viewers.
static void write_fields(const struct sch *s, const struct sch_place *pl)
{
	const struct sch_part *q = &s->part[pl->part];

	if (q->value) {
		printf("field %s value %s\n", q->name, q->value);
	}
	printf("field %s symbol %s\n", q->name, q->sym->name);
	printf("field %s page %zu\n", q->name, pl->page + 1);
	for (size_t i = 0; i < q->nfield; i++) {
		printf("field %s %s %s\n", q->name, q->field[2 * i],
		       q->field[(2 * i) + 1]);
	}
	if (q->nmpn) {
		const struct mpn *c = &q->mpn[mpn_chosen(q->mpn, q->nmpn)];

		printf("field %s mpn", q->name);
		for (size_t i = 0; i < q->nmpn; i++) {
			printf("%s %s", i ? "," : "", q->mpn[i].v[MPN_NAME]);
		}
		printf("\n");
		if (c->v[MPN_SUPPLIER]) {
			printf("field %s supplier %s\n", q->name,
			       c->v[MPN_SUPPLIER]);
		}
	}
	if (q->dnp) {
		printf("field %s dnp yes\n", q->name);
	}
	if (q->nobom) {
		printf("field %s bom no\n", q->name);
	}
	if (q->sym->offboard) {
		printf("field %s board no\n", q->name);
	}
	if (q->sym->untested) {
		char what[LINE_LEN];

		sch_untested(q->sym, what, sizeof what);
		printf("field %s untested ", q->name);
		for (const char *c = what; *c; c++) {
			(void)fputs(*c == ':' ? " " :
				    *c == ',' ? ", " :
						"",
				    stdout);
			if (*c != ':' && *c != ',') {
				(void)putchar(*c);
			}
		}
		(void)putchar('\n');
	}
}

// Writes the place record of pl: where its statement has it, and the
// side of its text there and turned a quarter more each, for a viewer
// that shows it moved; its text follows.
static void write_place(const struct sch *s, const struct sch_place *pl)
{
	const struct sch_part *q = &s->part[pl->part];
	const struct sch_sym *y = q->sym;
	const char *u = y->nunit > 1 ? y->unit[pl->unit].name : NULL;
	struct sch_place t = *pl;
	char sides[] = "-\0\0\0"; // Placed by the source.

	for (int k = 0; !pl->has_ref && !pl->has_val && k < 4; k++) {
		sides[k] = "ruld"[pl->side >= 0 ? pl->side : text_side(s, &t)];
		t.rot = (t.rot + 90) % 360;
	}
	printf("place %s %.10g %.10g %d %d %s%s%s\n", q->ref, pl->x, pl->y,
	       pl->rot, pl->mirror, sides, u ? " " : "", u ? u : "");
}

// Writes the part bracket of pl, the field records with the part's
// first place alone.
static void write_part(const struct sch *s, const struct sch_place *pl)
{
	const struct sch_part *q = &s->part[pl->part];
	const struct sch_sym *y = q->sym;
	char ref[LINE_LEN];
	double b[4];

	sch_unit_ref(s, pl, ref, sizeof ref);
	body_box(y, pl, b);
	printf("part %s %s\n", q->name, ref);
	printf("name %s %.3f %.3f %.3f %.3f\n", q->name, b[0] - SCH_NAME_PAD,
	       b[1] - SCH_NAME_PAD, b[2] + SCH_NAME_PAD, b[3] + SCH_NAME_PAD);
	if (first_place(s, pl)) {
		write_fields(s, pl);
	}
	write_drawing(y, pl);
	if (q->dnp) {
		printf("gray\nline %.3f %.3f %.3f %.3f %.3f\n", LW, b[0], b[1],
		       b[2], b[3]);
		printf("line %.3f %.3f %.3f %.3f %.3f\nink\n", LW, b[0], b[3],
		       b[2], b[1]);
	}
	write_pins(s, pl, b);
	write_place(s, pl);
	write_label(s, pl, b);
	printf("part\n");
}

// The place of the flag m as a part, its pin's end at the flag's
// point, into pl.
static void flag_place(const struct sch_mark *m, struct sch_place *pl)
{
	double px = 0;
	double py = 0;

	memset(pl, 0, sizeof *pl);
	pl->rot = m->rot;
	sch_turn(pl, m->sym->pin[0].x, m->sym->pin[0].y, &px, &py);
	pl->x = m->x - px;
	pl->y = m->y - py;
}

// The box of the strokes of the text t, its pen with them, into b.
static void text_box(const struct text *t, double b[4])
{
	double w = stroke_width(t->s, t->size);
	double a0 = -(double)t->just * w / 2;
	double lo = stroke_descent(t->s, t->size);
	double pen = LINT_PEN * t->size;

	if (t->angle == 90) {
		b[0] = t->x - t->size - pen;
		b[1] = t->y + a0 - pen;
		b[2] = t->x + lo + pen;
		b[3] = t->y + a0 + w + pen;
	} else {
		b[0] = t->x + a0 - pen;
		b[1] = t->y - lo - pen;
		b[2] = t->x + a0 + w + pen;
		b[3] = t->y + t->size + pen;
	}
}

// The part of the segment s inside the box b, from t0 to t1 along it,
// into t; 0 if none.
static int clip_seg(const double b[4], const double *s, double t[2])
{
	const double d[2] = { s[2] - s[0], s[3] - s[1] };

	t[0] = 0;
	t[1] = 1;
	for (int a = 0; a < 2; a++) {
		double lo = (b[a] - s[a]);
		double hi = (b[a + 2] - s[a]);

		if (fabs(d[a]) < NEAR) {
			if (lo > 0 || hi < 0) {
				return 0;
			}
			continue;
		}
		lo /= d[a];
		hi /= d[a];
		t[0] = fmax(t[0], fmin(lo, hi));
		t[1] = fmin(t[1], fmax(lo, hi));
	}
	return t[0] <= t[1];
}

// Whether a wire of the net of the mark m, on its page, runs into the
// box of the text t.
static int net_through(const struct sch *s, const struct sch_mark *m,
		       const struct text *t)
{
	double b[4];

	text_box(t, b);
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t j = 0;
		     wi->page == m->page && wi->net == m->net && j + 1 < wi->n;
		     j++) {
			const double *p = &wi->xy[2 * j];
			const double sg[4] = { p[0] * G, p[1] * G, p[2] * G,
					       p[3] * G };
			double c[2];

			if (clip_seg(b, sg, c)) {
				return 1;
			}
		}
	}
	return 0;
}

// The room between the strokes of a label named name and its wire: as
// much as there is between them and a wire a unit of the grid over.
static double label_gap(const char *name)
{
	return (G - FLAG_TEXT - (2 * LINT_PEN * FLAG_TEXT) -
		stroke_descent(name, FLAG_TEXT)) /
	       2;
}

// The text of the label or flag m into t: a label's from its point the
// way it is turned, its lowest stroke label_gap above (left of) its
// wire, a flag's out past its body the way its pin's wire
// comes in, FLAG_GAP off it, the gap under one above below its descent;
// of a global or port turned to point up or down, along its wire,
// reading upward, or where a wire of its net would run through it,
// beside its wire FLAG_GAP off it, from level with its body, right of
// one pointing up and left of one pointing down;
// 0 for a ground or chassis of the net GND, which draws none.
static int flag_text(const struct sch *s, const struct sch_mark *m,
		     struct text *t)
{
	t->s = m->name;
	t->size = FLAG_TEXT;
	if (m->kind == SCH_LABEL) {
		int up = m->rot == 90 || m->rot == 270;
		double off = label_gap(m->name) + (LINT_PEN * FLAG_TEXT) +
			     stroke_descent(m->name, FLAG_TEXT);

		t->angle = up ? 90 : 0;
		t->just = m->rot == 180 || m->rot == 270 ? 2 : 0;
		t->x = (m->x * G) + (up ? -off : m->rot == 180 ? -1 : 1);
		t->y = (m->y * G) + (up ? (m->rot == 270 ? -1 : 1) : off);
	} else {
		struct sch_place pl;
		double b[4];
		int out = 0;

		if (!strcmp(m->name, "GND") &&
		    (!strcmp(m->sym->flag, "ground") ||
		     !strcmp(m->sym->flag, "chassis"))) {
			return 0;
		}
		flag_place(m, &pl);
		body_box(m->sym, &pl, b);
		out = (sch_turn_way(&pl, m->sym->pin[0].way) + 2) % 4;
		if (m->rot != 0 && (out == SCH_U || out == SCH_D) &&
		    (!strcmp(m->sym->flag, "global") ||
		     !strcmp(m->sym->flag, "port"))) {
			t->angle = 90;
			t->just = out == SCH_U ? 0 : 2;
			t->x = (m->x * G) + (FLAG_TEXT / 2);
			t->y = out == SCH_U ? b[3] + FLAG_GAP : b[1] - FLAG_GAP;
			if (net_through(s, m, t)) {
				double lo = stroke_descends(m->name) ?
						    FLAG_DESCENT :
						    0;

				t->x = out == SCH_U ?
					       (m->x * G) + FLAG_GAP +
						       FLAG_TEXT :
					       (m->x * G) - FLAG_GAP - lo;
				t->y = out == SCH_U ? b[1] : b[3];
			}
			return 1;
		}
		t->angle = 0;
		t->just = out == SCH_R ? 0 : out == SCH_L ? 2 : 1;
		t->x = out == SCH_R ? b[2] + FLAG_GAP :
		       out == SCH_L ? b[0] - FLAG_GAP :
				      m->x * G;
		t->y = out == SCH_U ? b[3] + FLAG_GAP +
					      (stroke_descends(m->name) ?
						       FLAG_DESCENT :
						       0) :
		       out == SCH_D ? b[1] - FLAG_GAP - FLAG_TEXT :
				      (m->y * G) - (FLAG_TEXT / 2);
	}
	return 1;
}

// Writes a flag or a label in the bracket of its net.
static void write_flag(const struct sch *s, const struct sch_mark *m)
{
	const char *kind = m->kind == SCH_LABEL		 ? "label" :
			   !strcmp(m->sym->flag, "port") ? "port" :
							   "global";
	struct text t;

	if (m->net == SIZE_MAX) {
		return;
	}
	open_net(s, m->net);
	if (m->kind == SCH_FLAG) {
		struct sch_place pl;

		flag_place(m, &pl);
		write_drawing(m->sym, &pl);
	}
	if (flag_text(s, m, &t)) {
		put_text(&t);
	}
	printf("flag %s %.3f %.3f %s\nnet\n", m->name, m->x * G, m->y * G,
	       kind);
}

// Writes the marks of page k: flags, labels, nc marks, texts, notes.
static void write_marks(const struct sch *s, size_t k)
{
	for (size_t i = 0; i < s->nmark; i++) {
		const struct sch_mark *m = &s->mark[i];
		double x = m->x * G;
		double y = m->y * G;

		if (m->page != k) {
			continue;
		}
		switch (m->kind) {
		case SCH_LABEL:
		case SCH_FLAG:
			write_flag(s, m);
			break;
		case SCH_NC:
			printf("line %.3f %.3f %.3f %.3f %.3f\n", LW,
			       x - NC_HALF, y - NC_HALF, x + NC_HALF,
			       y + NC_HALF);
			printf("line %.3f %.3f %.3f %.3f %.3f\n", LW,
			       x - NC_HALF, y + NC_HALF, x + NC_HALF,
			       y - NC_HALF);
			break;
		case SCH_TEXT:
			printf("source %s:%d\nwords %.10g %.10g 0 %s\n"
			       "text %.3f 0 0 %.3f %.3f %s\nsource\n",
			       s->file, m->line, m->x, m->y, m->text, TEXT, x,
			       y, m->text);
			break;
		default:
			printf("%s %.3f %.3f %s %s\n",
			       m->kind == SCH_NOTE ? "note" : "layout", x, y,
			       m->name ? m->name : "-", m->text);
		}
	}
}

// Whether x y, in grid units, is off the paper of sh.
static int off_page(const struct sheet *sh, double x, double y)
{
	return x < 0 || y < 0 || x > sh->paper[0] / G || y > sh->paper[1] / G;
}

// Faults what of page k stands off the paper of its sheet sh.
static void off_paper(struct sch *s, size_t k, const struct sheet *sh)
{
	double w = sh->paper[0] / G;
	double h = sh->paper[1] / G;

	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];

		if (pl->page == k && off_page(sh, pl->x, pl->y)) {
			sch_fault(s, pl->line, k, pl->x, pl->y,
				  "%s stands off the paper, %g by %g",
				  s->part[pl->part].ref, w, h);
		}
	}
	for (size_t i = 0; i < s->nwire; i++) {
		const struct sch_wire *wi = &s->wire[i];

		for (size_t j = 0; wi->page == k && j < wi->n; j++) {
			double x = wi->xy[2 * j];
			double y = wi->xy[(2 * j) + 1];

			if (off_page(sh, x, y)) {
				sch_fault(s, wi->line, k, x, y,
					  "the wire's point %g %g is off the "
					  "paper, %g by %g",
					  x, y, w, h);
				break;
			}
		}
	}
	for (size_t i = 0; i < s->nmark; i++) {
		const struct sch_mark *m = &s->mark[i];

		if (m->page == k && off_page(sh, m->x, m->y)) {
			sch_fault(s, m->line, k, m->x, m->y,
				  "%g %g is off the paper, %g by %g", m->x,
				  m->y, w, h);
		}
	}
}

// Writes the fault records of page k, and of no page on the first.
static void write_faults(const struct sch *s, size_t k)
{
	for (size_t i = 0; i < s->nfault; i++) {
		const struct sch_fault *f = &s->fault[i];

		if (f->page == k) {
			printf("fault %.3f %.3f %s\n", f->x * G, f->y * G,
			       f->text);
		} else if (f->page == SIZE_MAX && k == 0) {
			printf("fault - - %s\n", f->text);
		}
	}
}

// The look of the drawing, told as warnings on stderr and as warning
// records, each by the line of the first of two things that clash and
// naming both: two bodies nearer than LINT_BODY, a text nearer than
// LINT_TEXT to the strokes of a body, a pin's number or name or a
// flag's text touching those of its own (own_crosses), a text near a
// text of another thing or a wire (a label nearer than label_gap to a wire), two texts side by
// side on one line nearer than a space, a wire through a body, and a
// note's box nearer than LINT_TEXT to any of these; a flag not joined
// the way its pin points (lint_flags); a thing past the frame or in the
// title block (lint_area); and a text with a character the font draws
// as ? (glyph_warn), by its line, once a character.

// A thing drawn that may clash: what it is, its box in points (of the
// strokes of a text, its pen with them), its statement, its owner (a
// place, or a mark), and for a text its words and size; for a body its
// strokes, x0 y0 x1 y1 each.
enum {
	LINT_REF,
	LINT_VALUE,
	LINT_FIELD,
	LINT_NUM,
	LINT_NAME,
	LINT_FLAG,
	LINT_LABEL,
	LINT_TEXT_ST,
	LINT_BODY_PART,
	LINT_BODY_FLAG,
	LINT_BODY_NC,
	LINT_NOTE
};
struct lint {
	int kind, line, angle;
	double b[4], sb[4], size;
	size_t place, mark, pin;
	char *s;
	double *seg;
	size_t nseg;
};

// The things of a page.
struct lints {
	struct lint *t;
	size_t n, cap;
};

// Adds the segment x0 y0 x1 y1 to the strokes of l.
static void add_seg(struct lint *l, double x0, double y0, double x1, double y1)
{
	l->seg = xrealloc(l->seg, (l->nseg + 1) * 4 * sizeof *l->seg);
	l->seg[(4 * l->nseg)] = x0;
	l->seg[(4 * l->nseg) + 1] = y0;
	l->seg[(4 * l->nseg) + 2] = x1;
	l->seg[(4 * l->nseg++) + 3] = y1;
}

// The strokes of the text t into l, in points.
static void text_strokes(const struct text *t, struct lint *l)
{
	double *seg = NULL;
	size_t n = stroke_text(t->s, t->size, &seg);
	double a0 = -(double)t->just * stroke_width(t->s, t->size) / 2;

	for (size_t i = 0; i < n; i++) {
		const double *g = &seg[4 * i];

		if (t->angle == 90) {
			add_seg(l, t->x - g[1], t->y + a0 + g[0], t->x - g[3],
				t->y + a0 + g[2]);
		} else {
			add_seg(l, t->x + a0 + g[0], t->y + g[1],
				t->x + a0 + g[2], t->y + g[3]);
		}
	}
	free(seg);
}

// Adds the text t of kind to ts, of the place pl (SIZE_MAX for none)
// or the mark m, its pin p.
static void add_text(struct lints *ts, int kind, const struct text *t, int line,
		     size_t pl, size_t m, size_t p)
{
	struct lint l;

	memset(&l, 0, sizeof l);
	l.kind = kind;
	l.line = line;
	l.angle = t->angle;
	l.size = t->size;
	l.place = pl;
	l.mark = m;
	l.pin = p;
	l.s = xstrdup(t->s);
	text_box(t, l.b);
	text_strokes(t, &l);
	PUSH(ts->t, ts->n, ts->cap, l);
}

// The strokes of the drawing of the unit of pl, of symbol y, into l,
// in points: its lines, the edges of its loops and polygons, its
// circles and disks as polygons.
static void body_strokes(const struct sch_sym *y, const struct sch_place *pl,
			 struct lint *l)
{
	for (size_t i = 0; i < y->ndraw; i++) {
		const struct sch_draw *d = &y->draw[i];
		double px = 0;
		double py = 0;

		if (d->unit >= 0 && (size_t)d->unit != pl->unit) {
			continue;
		}
		if (d->kind >= SCH_CIRCLE) {
			double cx = 0;
			double cy = 0;

			sch_turn(pl, d->xy[0], d->xy[1], &cx, &cy);
			cx += pl->x * G;
			cy += pl->y * G;
			for (int k = 0; k < LINT_STEPS; k++) {
				double a = 2 * PI * k / LINT_STEPS;
				double e = 2 * PI * (k + 1) / LINT_STEPS;

				add_seg(l, cx + (d->xy[2] * cos(a)),
					cy + (d->xy[2] * sin(a)),
					cx + (d->xy[2] * cos(e)),
					cy + (d->xy[2] * sin(e)));
			}
			continue;
		}
		for (size_t k = 0; k <= d->n / 2; k++) {
			size_t j = k % (d->n / 2);
			double x = 0;
			double v = 0;

			if (k == d->n / 2 && d->kind == SCH_LINE) {
				break;
			}
			sch_turn(pl, d->xy[2 * j], d->xy[(2 * j) + 1], &x, &v);
			x += pl->x * G;
			v += pl->y * G;
			if (k > 0) {
				add_seg(l, px, py, x, v);
			}
			px = x;
			py = v;
		}
	}
}

// Grows the box b to hold the box c.
static void grow_box(double b[4], const double c[4])
{
	for (int a = 0; a < 2; a++) {
		b[a] = fmin(b[a], c[a]);
		b[a + 2] = fmax(b[a + 2], c[a + 2]);
	}
}

// Adds the body of pl, of place index i, or of the flag of mark index
// m (pl its place as a part), to ts.
static void add_body(struct lints *ts, const struct sch_sym *y,
		     const struct sch_place *pl, int line, size_t i, size_t m)
{
	struct lint l;

	memset(&l, 0, sizeof l);
	l.kind = i == SIZE_MAX ? LINT_BODY_FLAG : LINT_BODY_PART;
	l.line = line;
	l.place = i;
	l.mark = m;
	body_box(y, pl, l.b);
	body_strokes(y, pl, &l);
	memcpy(l.sb, l.b, sizeof l.sb);
	for (size_t k = 0; k < 4 * l.nseg; k++) {
		int a = k % 2;

		l.sb[a] = fmin(l.sb[a], l.seg[k]);
		l.sb[a + 2] = fmax(l.sb[a + 2], l.seg[k]);
	}
	PUSH(ts->t, ts->n, ts->cap, l);
}

// Adds the cross of the nc mark m, of mark index i, to ts.
static void add_nc(struct lints *ts, const struct sch_mark *m, size_t i)
{
	struct lint l;
	double x = m->x * G;
	double y = m->y * G;

	memset(&l, 0, sizeof l);
	l.kind = LINT_BODY_NC;
	l.line = m->line;
	l.place = SIZE_MAX;
	l.mark = i;
	l.b[0] = x - NC_HALF;
	l.b[1] = y - NC_HALF;
	l.b[2] = x + NC_HALF;
	l.b[3] = y + NC_HALF;
	memcpy(l.sb, l.b, sizeof l.sb);
	add_seg(&l, l.b[0], l.b[1], l.b[2], l.b[3]);
	add_seg(&l, l.b[0], l.b[3], l.b[2], l.b[1]);
	PUSH(ts->t, ts->n, ts->cap, l);
}

// Adds the box the viewers draw for the note or layout note m, of mark
// index i, to ts (vec(5)), its edges its strokes.
static void add_note(struct lints *ts, const struct sch_mark *m, size_t i)
{
	struct lint l;
	double h = SCH_NOTE_BOX / 2;

	memset(&l, 0, sizeof l);
	l.kind = LINT_NOTE;
	l.line = m->line;
	l.place = SIZE_MAX;
	l.mark = i;
	l.b[0] = (m->x * G) - h;
	l.b[1] = (m->y * G) - h;
	l.b[2] = (m->x * G) + h;
	l.b[3] = (m->y * G) + h;
	memcpy(l.sb, l.b, sizeof l.sb);
	add_seg(&l, l.b[0], l.b[1], l.b[2], l.b[1]);
	add_seg(&l, l.b[2], l.b[1], l.b[2], l.b[3]);
	add_seg(&l, l.b[2], l.b[3], l.b[0], l.b[3]);
	add_seg(&l, l.b[0], l.b[3], l.b[0], l.b[1]);
	PUSH(ts->t, ts->n, ts->cap, l);
}

// The things of page k into ts: of each part its body, its text and
// its pins' numbers and names as drawn; of each flag its body and text,
// of each label and text statement its text; of each note its box.
static void lint_things(const struct sch *s, size_t k, struct lints *ts)
{
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];
		const struct sch_sym *y = s->part[pl->part].sym;
		struct label_line l[LABEL_LINES];
		size_t n = 0;
		double b[4];

		if (pl->page != k) {
			continue;
		}
		body_box(y, pl, b);
		add_body(ts, y, pl, pl->line, i, SIZE_MAX);
		n = label_lines(s, pl, b, l);
		for (size_t j = 0; j < n; j++) {
			struct text t = { l[j].text, TEXT, l[j].x,
					  l[j].y,    0,	   l[j].just };

			add_text(ts,
				 j == 0			      ? LINT_REF :
				 j == 1 && label_value(s, pl) ? LINT_VALUE :
								LINT_FIELD,
				 &t, pl->line, i, SIZE_MAX, 0);
		}
		for (size_t p = 0; p < y->npin; p++) {
			struct text t;
			struct text nm;

			if (!pin_texts(s, pl, p, b, &t, &nm)) {
				continue;
			}
			if (y->numbers) {
				add_text(ts, LINT_NUM, &t, pl->line, i,
					 SIZE_MAX, p);
			}
			if (y->names) {
				add_text(ts, LINT_NAME, &nm, pl->line, i,
					 SIZE_MAX, p);
			}
		}
	}
	for (size_t i = 0; i < s->nmark; i++) {
		const struct sch_mark *m = &s->mark[i];
		struct text t;

		if (m->page != k) {
			continue;
		}
		if (m->kind == SCH_FLAG) {
			struct sch_place pl;

			flag_place(m, &pl);
			add_body(ts, m->sym, &pl, m->line, SIZE_MAX, i);
		} else if (m->kind == SCH_NC) {
			add_nc(ts, m, i);
		} else if (m->kind >= SCH_NOTE) {
			add_note(ts, m, i);
		}
		if ((m->kind == SCH_FLAG || m->kind == SCH_LABEL) &&
		    flag_text(s, m, &t)) {
			add_text(ts,
				 m->kind == SCH_FLAG ? LINT_FLAG : LINT_LABEL,
				 &t, m->line, SIZE_MAX, i, 0);
		} else if (m->kind == SCH_TEXT) {
			struct text x = { m->text,  TEXT, m->x * G,
					  m->y * G, 0,	  0 };

			add_text(ts, LINT_TEXT_ST, &x, m->line, SIZE_MAX, i, 0);
		}
	}
}

// Names the thing l for a warning, into buf of size n.
static void lint_name(const struct sch *s, const struct lint *l, char *buf,
		      size_t n)
{
	char ref[LINE_LEN] = "";
	const struct sch_mark *m = l->mark == SIZE_MAX ? NULL :
							 &s->mark[l->mark];
	const struct sch_sym *y = NULL;

	if (l->place != SIZE_MAX) {
		sch_unit_ref(s, &s->place[l->place], ref, sizeof ref);
		y = s->part[s->place[l->place].part].sym;
	}
	switch (l->kind) {
	case LINT_REF:
		(void)snprintf(buf, n, "the designator of %s", ref);
		break;
	case LINT_VALUE:
	case LINT_FIELD:
		(void)snprintf(buf, n, "the %s of %s (%s)",
			       l->kind == LINT_VALUE ? "value" : "field", ref,
			       l->s);
		break;
	case LINT_NUM:
	case LINT_NAME:
		(void)snprintf(buf, n, "the %s of pin %s.%s%s%s%s",
			       l->kind == LINT_NUM ? "number" : "name", ref,
			       y->pin[l->pin].num,
			       l->kind == LINT_NAME ? " (" : "",
			       l->kind == LINT_NAME ? l->s : "",
			       l->kind == LINT_NAME ? ")" : "");
		break;
	case LINT_FLAG:
		(void)snprintf(buf, n, "the name of the %s %s", m->sym->flag,
			       m->name);
		break;
	case LINT_LABEL:
		(void)snprintf(buf, n, "the label %s", m->name);
		break;
	case LINT_TEXT_ST:
		(void)snprintf(buf, n, "the text %s", m->text);
		break;
	case LINT_BODY_PART:
		(void)snprintf(buf, n, "the body of %s", ref);
		break;
	case LINT_BODY_NC:
		(void)snprintf(buf, n, "the nc mark at %g %g", m->x, m->y);
		break;
	case LINT_NOTE:
		(void)snprintf(buf, n, "the %s%s%s at %g %g",
			       m->kind == SCH_NOTE ? "note" : "layout note",
			       m->name ? " " : "", m->name ? m->name : "", m->x,
			       m->y);
		break;
	default:
		(void)snprintf(buf, n, "the %s %s", m->sym->flag, m->name);
	}
}

// Tells a warning: on stderr, and as a warning record at x y.
static void lint_say(double x, double y, const char *fmt, ...)
{
	char msg[2 * LINE_LEN];
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(msg, sizeof msg, fmt, ap);
	va_end(ap);
	(void)fprintf(stderr, "%s\n", msg);
	printf("warning %.3f %.3f %s\n", x, y, msg);
}

// How the things d apart clash, into how: overlaps, or is so near.
static void lint_how(double d, char *how, size_t n)
{
	if (d <= 0) {
		(void)snprintf(how, n, "overlaps");
	} else {
		(void)snprintf(how, n, "is %.1f pt from", d);
	}
}

// Warns that the things a and b are d apart, by the line of a, at the
// middle of where their boxes meet or come nearest.
static void lint_warn(const struct sch *s, const struct lint *a,
		      const struct lint *b, double d)
{
	char na[LINE_LEN];
	char nb[LINE_LEN];
	char how[LINE_LEN];

	lint_name(s, a, na, sizeof na);
	lint_name(s, b, nb, sizeof nb);
	lint_how(d, how, sizeof how);
	lint_say((fmax(a->b[0], b->b[0]) + fmin(a->b[2], b->b[2])) / 2,
		 (fmax(a->b[1], b->b[1]) + fmin(a->b[3], b->b[3])) / 2,
		 "%s:%d: warning: %s %s %s (line %d)", s->file, a->line, na,
		 how, nb, b->line);
}

// How far apart the boxes a and b are along x and y, into g: 0 along
// an axis they overlap on.
static void box_gaps(const double a[4], const double b[4], double g[2])
{
	g[0] = fmax(0, fmax(b[0] - a[2], a[0] - b[2]));
	g[1] = fmax(0, fmax(b[1] - a[3], a[1] - b[3]));
}

// How far apart the boxes a and b are, 0 if they meet.
static double box_apart(const double a[4], const double b[4])
{
	double g[2];

	box_gaps(a, b, g);
	return hypot(g[0], g[1]);
}

// Whether an nc mark of page k comes nearer than SCH_NUM_CLEAR to the box
// of the text t.
static int nc_near(const struct sch *s, size_t k, const struct text *t)
{
	double b[4];

	text_box(t, b);
	for (size_t i = 0; i < s->nmark; i++) {
		const struct sch_mark *m = &s->mark[i];
		const double c[4] = { (m->x * G) - NC_HALF,
				      (m->y * G) - NC_HALF,
				      (m->x * G) + NC_HALF,
				      (m->y * G) + NC_HALF };

		if (m->kind == SCH_NC && m->page == k &&
		    box_apart(b, c) < SCH_NUM_CLEAR) {
			return 1;
		}
	}
	return 0;
}

// How far the point x y is from the segment s.
static double point_seg(double x, double y, const double *s)
{
	double dx = s[2] - s[0];
	double dy = s[3] - s[1];
	double l2 = (dx * dx) + (dy * dy);
	double t = l2 > 0 ? (((x - s[0]) * dx) + ((y - s[1]) * dy)) / l2 : 0;

	t = fmax(0, fmin(1, t));
	return hypot(x - (s[0] + (t * dx)), y - (s[1] + (t * dy)));
}

// How far apart the segments a and b are, 0 if they meet.
static double seg_seg(const double *a, const double *b)
{
	const double d1[2] = { a[2] - a[0], a[3] - a[1] };
	const double d2[2] = { b[2] - b[0], b[3] - b[1] };
	double den = (d1[0] * d2[1]) - (d1[1] * d2[0]);

	if (fabs(den) > NEAR) {
		const double e[2] = { b[0] - a[0], b[1] - a[1] };
		double t = ((e[0] * d2[1]) - (e[1] * d2[0])) / den;
		double u = ((e[0] * d1[1]) - (e[1] * d1[0])) / den;

		if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {
			return 0;
		}
	}
	return fmin(fmin(point_seg(a[0], a[1], b), point_seg(a[2], a[3], b)),
		    fmin(point_seg(b[0], b[1], a), point_seg(b[2], b[3], a)));
}

// How far apart the strokes of a and b are, less the half pen of each
// that is a text (a body's size is 0).
static double strokes_apart(const struct lint *a, const struct lint *b)
{
	double d = HUGE_VAL;

	for (size_t i = 0; i < a->nseg; i++) {
		for (size_t j = 0; j < b->nseg; j++) {
			d = fmin(d, seg_seg(&a->seg[4 * i], &b->seg[4 * j]));
		}
	}
	return d - (LINT_PEN * (a->size + b->size));
}

// Whether the text t is of the part or flag of the body bd and keeps no
// room from it: a pin's number or name from its own body, a flag's text
// from its flag, a pin's number from the flag on its pin.
static int own_text(const struct sch *s, const struct lint *bd,
		    const struct lint *t)
{
	if (bd->kind == LINT_BODY_PART) {
		return t->place == bd->place && t->kind >= LINT_NUM;
	}
	if (bd->kind == LINT_BODY_NC) {
		return 0;
	}
	if (t->kind == LINT_NUM) {
		const struct sch_mark *m = &s->mark[bd->mark];
		double x = 0;
		double y = 0;

		sch_pin_at(s, &s->place[t->place], t->pin, &x, &y);
		return same(x, y, m->x, m->y);
	}
	return t->mark == bd->mark;
}

// Whether the text t, of the part or flag of the body bd by own_text,
// crosses or touches the strokes bd draws, how near into *d: a pin's
// number or name, or a flag's text, of the symbol drawing them (not a
// pin's number on a flag).
static int own_crosses(const struct lint *bd, const struct lint *t, double *d)
{
	if ((bd->kind == LINT_BODY_PART) != (t->kind != LINT_FLAG) ||
	    box_apart(bd->sb, t->b) > 0) {
		return 0;
	}
	*d = strokes_apart(bd, t);
	return *d <= 0;
}

// How near the text t comes to the body bd: to its strokes, and a
// part's text to another part's box as well.
static double text_body(const struct lint *bd, const struct lint *t)
{
	double d = 0;

	if (box_apart(bd->sb, t->b) > LINT_TEXT) {
		return HUGE_VAL;
	}
	d = strokes_apart(bd, t);
	if (bd->kind == LINT_BODY_PART && t->kind <= LINT_FIELD &&
	    t->place != bd->place) {
		d = fmin(d, box_apart(bd->b, t->b));
	}
	return d;
}

// Whether the texts a and b crowd each other, how near into *d: nearer
// than LINT_TEXT, or with side set, side by side on one line, turned
// alike, nearer than a space of the larger.
static int texts_crowd(const struct lint *a, const struct lint *b, int side,
		       double *d)
{
	int r = a->angle == 90;
	double g[2];

	box_gaps(a->b, b->b, g);
	*d = hypot(g[0], g[1]);
	if (side && a->angle == b->angle && g[!r] <= 0 && g[r] > 0) {
		return g[r] <
		       fmax(a->size, b->size) * STROKE_ADVANCE / STROKE_HEIGHT;
	}
	if (*d <= 0 || *d >= LINT_TEXT) {
		return *d <= 0;
	}
	*d = strokes_apart(a, b);
	return *d < LINT_TEXT;
}

// Whether the texts a and b are of one owner: a place, or a mark.  The
// texts of one part may stand side by side (a pin's number and name),
// and two lines of its text keep no room from each other, but must not
// overlap.
static int one_owner(const struct lint *a, const struct lint *b)
{
	return a->place != SIZE_MAX ? a->place == b->place : a->mark == b->mark;
}

// The name of the net of the wire wi, for a warning.
static const char *wire_net(const struct sch *s, const struct sch_wire *wi)
{
	return wi->net == SIZE_MAX ? "no net" : s->net[wi->net].name;
}

// Warns of the wires of page k that run through the box of a part's
// body, at the middle of the piece in it.
static void lint_wires(const struct sch *s, size_t k, const struct lints *ts)
{
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t i = 0; wi->page == k && i < ts->n; i++) {
			const struct lint *bd = &ts->t[i];
			const double b[4] = { bd->b[0] + LINT_EDGE,
					      bd->b[1] + LINT_EDGE,
					      bd->b[2] - LINT_EDGE,
					      bd->b[3] - LINT_EDGE };
			char nb[LINE_LEN];

			for (size_t j = 0;
			     bd->kind == LINT_BODY_PART && j + 1 < wi->n; j++) {
				const double *p = &wi->xy[2 * j];
				const double sg[4] = { p[0] * G, p[1] * G,
						       p[2] * G, p[3] * G };
				double t[2];
				double m = 0;

				if (!clip_seg(b, sg, t) || t[1] <= t[0]) {
					continue;
				}
				m = (t[0] + t[1]) / 2;
				lint_name(s, bd, nb, sizeof nb);
				lint_say(sg[0] + (m * (sg[2] - sg[0])),
					 sg[1] + (m * (sg[3] - sg[1])),
					 "%s:%d: warning: a wire of %s runs "
					 "through %s (line %d)",
					 s->file, wi->line, wire_net(s, wi), nb,
					 bd->line);
				break;
			}
		}
	}
}

// Whether the piece sg of a wire keeps no room from the text t: it
// touches the end of the pin t numbers.  (A flag's name keeps room
// from its own wire like a label's, so one drawn over a wire that
// runs on past the flag is warned of.)
static int wire_own(const struct sch *s, const struct lint *t, const double *sg)
{
	double x = 0;
	double y = 0;

	if (t->kind != LINT_NUM) {
		return 0;
	}
	sch_pin_at(s, &s->place[t->place], t->pin, &x, &y);
	return point_seg(x * G, y * G, sg) < NEAR;
}

// How near the wire wi comes to the text t: 0 where it crosses its box,
// else at the strokes; a wire of the net a flag names, only where it
// touches the strokes (it runs under its name).
static double wire_text(const struct sch *s, const struct sch_wire *wi,
			const struct lint *t)
{
	int own = t->kind == LINT_FLAG && s->mark[t->mark].net == wi->net;
	double d = HUGE_VAL;

	for (size_t j = 0; j + 1 < wi->n; j++) {
		const double sg[4] = { wi->xy[2 * j] * G,
				       wi->xy[(2 * j) + 1] * G,
				       wi->xy[(2 * j) + 2] * G,
				       wi->xy[(2 * j) + 3] * G };
		const double sb[4] = { fmin(sg[0], sg[2]), fmin(sg[1], sg[3]),
				       fmax(sg[0], sg[2]), fmax(sg[1], sg[3]) };
		double c[2];
		double e = HUGE_VAL;

		if (box_apart(t->b, sb) >= LINT_TEXT || wire_own(s, t, sg)) {
			continue;
		}
		if (!own && clip_seg(t->b, sg, c)) {
			return 0;
		}
		for (size_t i = 0; i < t->nseg; i++) {
			e = fmin(e, seg_seg(sg, &t->seg[4 * i]));
		}
		e -= LINT_PEN * t->size;
		d = fmin(d, own && e > 0 ? HUGE_VAL : e);
	}
	return d;
}

// Warns of the texts of page k that a wire crosses or runs nearer
// than LINT_TEXT to (a label, label_gap), at the middle of the text.
static void lint_text_wires(const struct sch *s, size_t k,
			    const struct lints *ts)
{
	for (size_t i = 0; i < ts->n; i++) {
		const struct lint *t = &ts->t[i];

		for (size_t w = 0; t->kind < LINT_BODY_PART && w < s->nwire;
		     w++) {
			const struct sch_wire *wi = &s->wire[w];
			double d = wi->page == k ? wire_text(s, wi, t) :
						   HUGE_VAL;
			char nt[LINE_LEN];
			char how[LINE_LEN];

			if (d >= (t->kind == LINT_LABEL ? label_gap(t->s) :
							  LINT_TEXT) -
					 NEAR) {
				continue;
			}
			lint_name(s, t, nt, sizeof nt);
			lint_how(d, how, sizeof how);
			lint_say((t->b[0] + t->b[2]) / 2,
				 (t->b[1] + t->b[3]) / 2,
				 "%s:%d: warning: %s %s a wire of %s (line %d)",
				 s->file, t->line, nt, how, wire_net(s, wi),
				 wi->line);
		}
	}
}

// How near the thing l comes to the box of the note nt: 0 where a
// stroke of it runs into the box, else at its strokes, less the half
// pen of a text, and a part's body at its box too.
static double note_apart(const struct lint *nt, const struct lint *l)
{
	double d = 0;
	double t[2];

	if (box_apart(nt->b, l->kind < LINT_BODY_PART ? l->b : l->sb) >=
	    LINT_TEXT) {
		return HUGE_VAL;
	}
	for (size_t i = 0; i < l->nseg; i++) {
		if (clip_seg(nt->b, &l->seg[4 * i], t)) {
			return 0;
		}
	}
	d = strokes_apart(nt, l);
	if (l->kind == LINT_BODY_PART) {
		d = fmin(d, box_apart(nt->b, l->b));
	}
	return d;
}

// Warns of the notes of page k that a wire runs into the box of or
// nearer than LINT_TEXT to, at the middle of the note.
static void lint_note_wires(const struct sch *s, size_t k,
			    const struct lints *ts)
{
	for (size_t i = 0; i < ts->n; i++) {
		const struct lint *nt = &ts->t[i];

		for (size_t w = 0; nt->kind == LINT_NOTE && w < s->nwire; w++) {
			const struct sch_wire *wi = &s->wire[w];
			double d = HUGE_VAL;
			char nn[LINE_LEN];
			char how[LINE_LEN];

			for (size_t j = 0; wi->page == k && j + 1 < wi->n;
			     j++) {
				const double sg[4] = { wi->xy[2 * j] * G,
						       wi->xy[(2 * j) + 1] * G,
						       wi->xy[(2 * j) + 2] * G,
						       wi->xy[(2 * j) + 3] *
							       G };
				double t[2];

				if (clip_seg(nt->b, sg, t)) {
					d = 0;
					break;
				}
				for (size_t e = 0; e < nt->nseg; e++) {
					d = fmin(d,
						 seg_seg(sg, &nt->seg[4 * e]));
				}
			}
			if (d >= LINT_TEXT - NEAR) {
				continue;
			}
			lint_name(s, nt, nn, sizeof nn);
			lint_how(d, how, sizeof how);
			lint_say((nt->b[0] + nt->b[2]) / 2,
				 (nt->b[1] + nt->b[3]) / 2,
				 "%s:%d: warning: %s %s a wire of %s (line %d)",
				 s->file, nt->line, nn, how, wire_net(s, wi),
				 wi->line);
		}
	}
}

// How far the point x y, in points, is from the strokes of l.
static double point_strokes(double x, double y, const struct lint *l)
{
	double d = HUGE_VAL;

	for (size_t i = 0; i < l->nseg; i++) {
		d = fmin(d, point_seg(x, y, &l->seg[4 * i]));
	}
	return d;
}

// What runs into a flag the way its pin points, as much as shows of it
// between the flag's strokes and where it comes from: a wire, of its
// statement, which must show LINT_BODY (the lead of a pin), or a pin's
// lead, of its part's place, which must show at all (the symbol has
// its lead as it is); how much in d, how much more than it must in
// over, HUGE_VAL for nothing.
struct stub {
	double d, over;
	int line;
	size_t place, pin;
};

// Keeps in st the wire's piece from the flag bd at x y, in grid units,
// to the end e of the piece sg of a wire, of line, if it runs the way
// dir, and it shows more than it must by more than what st has.
static void stub_wire(const struct lint *bd, double x, double y, const int *dir,
		      const double *e, int line, struct stub *st)
{
	double vx = e[0] - x;
	double vy = e[1] - y;
	double n = hypot(vx, vy);
	double d = 0;

	if (n < NEAR || ((vx * dir[0]) + (vy * dir[1])) < n - NEAR) {
		return;
	}
	d = fmin(n * G, point_strokes(e[0] * G, e[1] * G, bd));
	if (st->over == HUGE_VAL || d - LINT_BODY > st->over) {
		st->d = d;
		st->over = d - LINT_BODY;
		st->line = line;
		st->place = SIZE_MAX;
	}
}

// Keeps in st the lead of pin p of the part of place index i, its end
// at the flag bd, if it points against the flag's pin, way, and shows
// more than it must by more than what st has.
static void stub_lead(const struct sch *s, const struct lint *bd, int way,
		      size_t i, size_t p, struct stub *st)
{
	const struct sch_place *pl = &s->place[i];
	const struct sch_sym *y = s->part[pl->part].sym;
	double b[4];
	double d = 0;

	if (sch_turn_way(pl, y->pin[p].way) != (way + 2) % 4) {
		return;
	}
	body_box(y, pl, b);
	d = box_apart(bd->sb, b);
	if (st->over == HUGE_VAL || d - NEAR > st->over) {
		st->d = d;
		st->over = d - NEAR;
		st->line = pl->line;
		st->place = i;
		st->pin = p;
	}
}

// What runs into the flag bd of page k the way its pin points, into
// st; whether anything joins it at all.
static int flag_stub(const struct sch *s, size_t k, const struct lint *bd,
		     struct stub *st)
{
	static const int dx[] = { 1, 0, -1, 0 };
	static const int dy[] = { 0, 1, 0, -1 };
	const struct sch_mark *m = &s->mark[bd->mark];
	struct sch_place fp;
	int way = 0;
	int dir[2];
	int joined = 0;

	flag_place(m, &fp);
	way = sch_turn_way(&fp, m->sym->pin[0].way);
	dir[0] = dx[way];
	dir[1] = dy[way];
	st->over = HUGE_VAL;
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t j = 0; wi->page == k && j + 1 < wi->n; j++) {
			const double *sg = &wi->xy[2 * j];

			if (point_seg(m->x, m->y, sg) < NEAR) {
				joined = 1;
				stub_wire(bd, m->x, m->y, dir, sg, wi->line,
					  st);
				stub_wire(bd, m->x, m->y, dir, sg + 2, wi->line,
					  st);
			}
		}
	}
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];
		const struct sch_sym *y = s->part[pl->part].sym;

		for (size_t p = 0; pl->page == k && p < y->npin; p++) {
			double x = 0;
			double v = 0;

			if (!sch_on_unit(s, pl, p)) {
				continue;
			}
			sch_pin_at(s, pl, p, &x, &v);
			if (same(x, v, m->x, m->y)) {
				joined = 1;
				stub_lead(s, bd, way, i, p, st);
			}
		}
	}
	return joined;
}

// Warns of the flags of page k that nothing joining them runs into
// the way their pins point, showing as much as a stub must, at the
// flag's point.
static void lint_flags(const struct sch *s, size_t k, const struct lints *ts)
{
	for (size_t i = 0; i < ts->n; i++) {
		const struct lint *bd = &ts->t[i];
		const struct sch_mark *m = NULL;
		struct stub st;
		char nf[LINE_LEN];

		if (bd->kind != LINT_BODY_FLAG || !flag_stub(s, k, bd, &st) ||
		    (st.over != HUGE_VAL && st.over >= -NEAR)) {
			continue;
		}
		m = &s->mark[bd->mark];
		lint_name(s, bd, nf, sizeof nf);
		if (st.over == HUGE_VAL) {
			lint_say(m->x * G, m->y * G,
				 "%s:%d: warning: %s is joined from the "
				 "side, no wire or lead running into it "
				 "the way its pin points",
				 s->file, m->line, nf);
		} else if (st.place == SIZE_MAX) {
			lint_say(m->x * G, m->y * G,
				 "%s:%d: warning: %s shows %.1f pt of the "
				 "wire into it, less than %.1f (line %d)",
				 s->file, m->line, nf, st.d, LINT_BODY,
				 st.line);
		} else {
			char ref[LINE_LEN];
			const struct sch_place *pl = &s->place[st.place];

			sch_unit_ref(s, pl, ref, sizeof ref);
			lint_say(m->x * G, m->y * G,
				 "%s:%d: warning: %s hides the lead of "
				 "%s.%s, reaching its body (line %d)",
				 s->file, m->line, nf, ref,
				 s->part[pl->part].sym->pin[st.pin].num,
				 st.line);
		}
	}
}

// The part of a page its drawing has, its area: of the pieces the level
// and upright lines of its sheet cut the paper into, the largest.  The
// piece a point is in is found by cells: at holds where the lines stand
// along x and y, sorted, and cell i j, between at[0][i], at[0][i + 1]
// and at[1][j], at[1][j + 1], is in the area if in[(j * n[0]) + i].
// box is the box round it, the inside of the frame; what of the box is
// not in the area is the title block.
struct area {
	double *at[2];
	size_t n[2];
	int *in;
	double box[4];
};

// A level or upright piece of a line of a sheet.
struct rule {
	double s[4];
};

static int by_value(const void *a, const void *b)
{
	double x = *(const double *)a;
	double y = *(const double *)b;

	return (x > y) - (x < y);
}

// The level and upright pieces of the lines of sh, for a schematic of
// npage pages, their number into *n.
static struct rule *sheet_rules(const struct sheet *sh, size_t npage, size_t *n)
{
	struct rule *rule = NULL;
	size_t cap = 0;

	*n = 0;
	for (size_t i = 0; i < sh->nrec; i++) {
		const char *r = sheet_rec(sh->rec[i], npage);
		struct rule u;
		int have = 0;

		if (!r || strncmp(r, "line ", 5) != 0) {
			continue;
		}
		r += 5;
		while (scan(&r, "%lf %lf", &u.s[2], &u.s[3]) == 2) {
			if (have && (fabs(u.s[0] - u.s[2]) < NEAR ||
				     fabs(u.s[1] - u.s[3]) < NEAR)) {
				PUSH(rule, *n, cap, u);
			}
			u.s[0] = u.s[2];
			u.s[1] = u.s[3];
			have = 1;
		}
	}
	return rule;
}

// Whether a piece of a line runs over the point x y.
static int on_rule(const struct rule *rule, size_t n, double x, double y)
{
	for (size_t i = 0; i < n; i++) {
		if (point_seg(x, y, rule[i].s) < NEAR) {
			return 1;
		}
	}
	return 0;
}

// Marks in got with mark the cells of ar joined to cell c with no piece
// of a line between, and returns how large they are together.
static double fill_piece(const struct area *ar, const struct rule *rule,
			 size_t nrule, size_t c, int mark, int *got)
{
	size_t *todo = xcalloc(ar->n[0] * ar->n[1], sizeof *todo);
	size_t n = 0;
	double size = 0;

	todo[n++] = c;
	got[c] = mark;
	while (n > 0) {
		size_t i = todo[--n] % ar->n[0];
		size_t j = todo[n] / ar->n[0];
		const double *x = &ar->at[0][i];
		const double *y = &ar->at[1][j];
		double mx = (x[0] + x[1]) / 2;
		double my = (y[0] + y[1]) / 2;
		// The cells right, left, above and below, and the middle of
		// the edge to each.
		const struct {
			int is;
			size_t c;
			double x, y;
		} next[] = {
			{ i + 1 < ar->n[0], (j * ar->n[0]) + i + 1, x[1], my },
			{ i > 0, (j * ar->n[0]) + i - 1, x[0], my },
			{ j + 1 < ar->n[1], ((j + 1) * ar->n[0]) + i, mx,
			  y[1] },
			{ j > 0, ((j - 1) * ar->n[0]) + i, mx, y[0] },
		};

		size += (x[1] - x[0]) * (y[1] - y[0]);
		for (size_t k = 0; k < 4; k++) {
			if (next[k].is && !got[next[k].c] &&
			    !on_rule(rule, nrule, next[k].x, next[k].y)) {
				got[next[k].c] = mark;
				todo[n++] = next[k].c;
			}
		}
	}
	free(todo);
	return size;
}

// The area of the sheet sh, for a schematic of npage pages, into ar.
static void find_area(const struct sheet *sh, size_t npage, struct area *ar)
{
	size_t nrule = 0;
	struct rule *rule = sheet_rules(sh, npage, &nrule);
	double most = 0;
	int best = 0;
	int mark = 0;

	for (size_t a = 0; a < 2; a++) {
		double *at = xcalloc((2 * nrule) + 2, sizeof *at);
		size_t n = 0;

		at[n++] = 0;
		at[n++] = sh->paper[a];
		for (size_t i = 0; i < 2 * nrule; i++) {
			double v = rule[i / 2].s[(2 * (i % 2)) + a];

			if (v > 0 && v < sh->paper[a]) {
				at[n++] = v;
			}
		}
		qsort(at, n, sizeof *at, by_value);
		ar->n[a] = 0;
		for (size_t i = 1; i < n; i++) {
			if (at[i] - at[ar->n[a]] > NEAR) {
				at[++ar->n[a]] = at[i];
			}
		}
		ar->at[a] = at;
	}
	ar->in = xcalloc(ar->n[0] * ar->n[1], sizeof *ar->in);
	for (size_t c = 0; c < ar->n[0] * ar->n[1]; c++) {
		double size = 0;

		if (ar->in[c]) {
			continue;
		}
		size = fill_piece(ar, rule, nrule, c, ++mark, ar->in);
		if (size > most) {
			most = size;
			best = mark;
		}
	}
	ar->box[0] = ar->box[1] = HUGE_VAL;
	ar->box[2] = ar->box[3] = -HUGE_VAL;
	for (size_t c = 0; c < ar->n[0] * ar->n[1]; c++) {
		const double *x = &ar->at[0][c % ar->n[0]];
		const double *y = &ar->at[1][c / ar->n[0]];

		ar->in[c] = ar->in[c] == best;
		if (ar->in[c]) {
			const double b[4] = { x[0], y[0], x[1], y[1] };

			grow_box(ar->box, b);
		}
	}
	free(rule);
}

// Whether the point x y is in the area ar or on its edge.
static int in_area(const struct area *ar, double x, double y)
{
	for (size_t j = 0; j < ar->n[1]; j++) {
		if (y < ar->at[1][j] - NEAR || y > ar->at[1][j + 1] + NEAR) {
			continue;
		}
		for (size_t i = 0; i < ar->n[0]; i++) {
			if (ar->in[(j * ar->n[0]) + i] &&
			    x > ar->at[0][i] - NEAR &&
			    x < ar->at[0][i + 1] + NEAR) {
				return 1;
			}
		}
	}
	return 0;
}

// What a thing drawn takes: the box of all of it and of what is out of
// the area, the latter's x0 above its x1 for nothing.
struct reach {
	double all[4], out[4];
};

static const struct reach NO_REACH = {
	{ HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL },
	{ HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL }
};

// Adds the segment s to r: cut where the lines of ar stand, the pieces
// that run out of the area.
static void reach_seg(const struct area *ar, const double *s, struct reach *r)
{
	const double d[2] = { s[2] - s[0], s[3] - s[1] };
	const double b[4] = { fmin(s[0], s[2]), fmin(s[1], s[3]),
			      fmax(s[0], s[2]), fmax(s[1], s[3]) };
	double *t = xcalloc(ar->n[0] + ar->n[1] + 4, sizeof *t);
	size_t n = 0;

	grow_box(r->all, b);
	t[n++] = 0;
	t[n++] = 1;
	for (size_t a = 0; a < 2; a++) {
		for (size_t i = 0; i <= ar->n[a]; i++) {
			double v = ar->at[a][i];

			if (v > b[a] + NEAR && v < b[a + 2] - NEAR) {
				t[n++] = (v - s[a]) / d[a];
			}
		}
	}
	qsort(t, n, sizeof *t, by_value);
	for (size_t i = 0; i + 1 < n; i++) {
		double m = (t[i] + t[i + 1]) / 2;

		if (!in_area(ar, s[0] + (m * d[0]), s[1] + (m * d[1]))) {
			const double p[4] = { s[0] + (t[i] * d[0]),
					      s[1] + (t[i] * d[1]),
					      s[0] + (t[i + 1] * d[0]),
					      s[1] + (t[i + 1] * d[1]) };
			const double o[4] = { fmin(p[0], p[2]),
					      fmin(p[1], p[3]),
					      fmax(p[0], p[2]),
					      fmax(p[1], p[3]) };

			grow_box(r->out, o);
		}
	}
	free(t);
}

// Adds the edges of the box b to r.
static void reach_box(const struct area *ar, const double b[4], struct reach *r)
{
	const double e[4][4] = { { b[0], b[1], b[2], b[1] },
				 { b[2], b[1], b[2], b[3] },
				 { b[2], b[3], b[0], b[3] },
				 { b[0], b[3], b[0], b[1] } };

	for (size_t i = 0; i < 4; i++) {
		reach_seg(ar, e[i], r);
	}
}

// How much of a thing is out of the area, as the width and height of
// the box of it; below 0 for nothing.
static double reach_out(const struct reach *r)
{
	return r->out[0] > r->out[2] ?
		       -1 :
		       (r->out[2] - r->out[0]) + (r->out[3] - r->out[1]);
}

// Warns that the thing name, of line, is out of the area of page k, if
// r says so: past the frame, or in the title block, at the middle of
// what is out, on the paper.
static void warn_out(const struct sch *s, size_t k, const struct sheet *sh,
		     const struct area *ar, int line, const char *name,
		     const struct reach *r)
{
	double x = fmax(0, fmin(sh->paper[0], (r->out[0] + r->out[2]) / 2));
	double y = fmax(0, fmin(sh->paper[1], (r->out[1] + r->out[3]) / 2));
	double far = NEAR;
	int side = -1;

	if (reach_out(r) < 0) {
		return;
	}
	for (int a = 0; a < 4; a++) {
		double d = a < 2 ? ar->box[a] - r->all[a] :
				   r->all[a] - ar->box[a];

		if (d > far) {
			far = d;
			side = a;
		}
	}
	if (box_apart(r->all, ar->box) > 0) {
		lint_say(x, y,
			 "%s:%d: warning: %s lies outside the frame of page "
			 "%zu (%s), at %.2f %.2f",
			 s->file, line, name, k + 1, sh->name,
			 (r->out[0] + r->out[2]) / 2 / G,
			 (r->out[1] + r->out[3]) / 2 / G);
	} else if (side >= 0) {
		lint_say(x, y,
			 "%s:%d: warning: %s crosses the frame of page %zu "
			 "(%s) at %c %.2f, reaching %.2f",
			 s->file, line, name, k + 1, sh->name,
			 side % 2 ? 'y' : 'x', ar->box[side] / G,
			 r->all[side] / G);
	} else {
		lint_say(x, y,
			 "%s:%d: warning: %s runs into the title block of "
			 "page %zu (%s), at %.2f %.2f",
			 s->file, line, name, k + 1, sh->name, x / G, y / G);
	}
}

// Whether the statement of l is faulted as off the paper already.
static int faulted_off(const struct sch *s, const struct sheet *sh,
		       const struct lint *l)
{
	return l->place != SIZE_MAX ?
		       off_page(sh, s->place[l->place].x,
				s->place[l->place].y) :
		       off_page(sh, s->mark[l->mark].x, s->mark[l->mark].y);
}

// Whether b goes with a, the thing before it, as one thing to place: a
// body's pin numbers and names and a flag's name with the body, and the
// lines of a block of a part's text (label_lines).
static int one_block(const struct sch *s, const struct lint *a,
		     const struct lint *b)
{
	if (a->place != b->place || a->mark != b->mark) {
		return 0;
	}
	if (a->kind == LINT_BODY_PART || a->kind == LINT_BODY_FLAG) {
		return b->kind >= LINT_NUM && b->kind <= LINT_FLAG;
	}
	return a->kind <= LINT_FIELD && b->kind <= LINT_FIELD &&
	       !(a->kind == LINT_REF && s->place[a->place].has_val);
}

// Warns of the things of page k out of its area, the parts' bodies and
// the flags with their leads: of one_block things once, by the body or
// the line of text most of which is out.
static void lint_area_things(const struct sch *s, size_t k,
			     const struct sheet *sh, const struct area *ar,
			     const struct lints *ts)
{
	const struct lint *body = NULL; // The last body, if it is out.
	const struct lint *text = NULL; // The line of the block so far
	struct reach tr = NO_REACH; // that is most out.

	for (size_t i = 0; i <= ts->n; i++) {
		const struct lint *l = i < ts->n ? &ts->t[i] : NULL;
		struct reach r = NO_REACH;
		char name[LINE_LEN];

		if (text && (!l || !one_block(s, &ts->t[i - 1], l))) {
			lint_name(s, text, name, sizeof name);
			warn_out(s, k, sh, ar, text->line, name, &tr);
			text = NULL;
			tr = NO_REACH;
		}
		if (!l || faulted_off(s, sh, l) ||
		    (body && one_block(s, body, l))) {
			continue;
		}
		reach_box(ar, l->b, &r);
		for (size_t j = 0; l->kind >= LINT_BODY_PART && j < l->nseg;
		     j++) {
			reach_seg(ar, &l->seg[4 * j], &r);
		}
		if (l->kind <= LINT_FIELD) {
			if (reach_out(&r) > reach_out(&tr)) {
				text = l;
				tr = r;
			}
			continue;
		}
		if (l->kind == LINT_BODY_PART || l->kind == LINT_BODY_FLAG) {
			body = reach_out(&r) < 0 ? NULL : l;
		}
		lint_name(s, l, name, sizeof name);
		warn_out(s, k, sh, ar, l->line, name, &r);
	}
}

// The line of the first wire of page k that runs over x y, or else of
// the first part with a pin's end there.
static int line_at(const struct sch *s, size_t k, double x, double y)
{
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];

		for (size_t j = 0; wi->page == k && j + 1 < wi->n; j++) {
			if (point_seg(x, y, &wi->xy[2 * j]) < NEAR) {
				return wi->line;
			}
		}
	}
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];

		for (size_t p = 0;
		     pl->page == k && p < s->part[pl->part].sym->npin; p++) {
			double px = 0;
			double py = 0;

			if (sch_on_unit(s, pl, p)) {
				sch_pin_at(s, pl, p, &px, &py);
				if (same(px, py, x, y)) {
					return pl->line;
				}
			}
		}
	}
	return s->page[k].line;
}

// Warns of what of page k is drawn out of the area of its sheet sh: its
// things, its wires, and the dots whose middle is in it (one out is on
// a wire or a lead that is); not again of what is off the paper, a
// fault.
static void lint_area(const struct sch *s, size_t k, const struct sheet *sh,
		      const struct dot *dot, size_t ndot,
		      const struct lints *ts)
{
	struct area ar;
	char name[LINE_LEN];

	find_area(sh, s->npage, &ar);
	lint_area_things(s, k, sh, &ar, ts);
	for (size_t w = 0; w < s->nwire; w++) {
		const struct sch_wire *wi = &s->wire[w];
		struct reach r = NO_REACH;
		int off = wi->page != k;

		for (size_t j = 0; !off && j < wi->n; j++) {
			off = off_page(sh, wi->xy[2 * j], wi->xy[(2 * j) + 1]);
		}
		for (size_t j = 0; !off && j + 1 < wi->n; j++) {
			const double sg[4] = { wi->xy[2 * j] * G,
					       wi->xy[(2 * j) + 1] * G,
					       wi->xy[(2 * j) + 2] * G,
					       wi->xy[(2 * j) + 3] * G };

			reach_seg(&ar, sg, &r);
		}
		(void)snprintf(name, sizeof name, "a wire of %s",
			       wire_net(s, wi));
		warn_out(s, k, sh, &ar, wi->line, name, &r);
	}
	for (size_t i = 0; i < ndot; i++) {
		double x = dot[i].x * G;
		double y = dot[i].y * G;
		const double b[4] = { x - DOT, y - DOT, x + DOT, y + DOT };
		struct reach r = NO_REACH;

		if (dot[i].page != k || !in_area(&ar, x, y)) {
			continue;
		}
		reach_box(&ar, b, &r);
		(void)snprintf(name, sizeof name, "the junction at %g %g",
			       dot[i].x, dot[i].y);
		warn_out(s, k, sh, &ar, line_at(s, k, dot[i].x, dot[i].y), name,
			 &r);
	}
	free(ar.at[0]);
	free(ar.at[1]);
	free(ar.in);
}

// Warns of the texts of page k drawn with ?, of what clashes there, and
// of what is out of the area of its sheet sh.
static void lint_page(const struct sch *s, size_t k, const struct sheet *sh,
		      const struct dot *dot, size_t ndot)
{
	struct lints ts = { NULL, 0, 0 };

	lint_things(s, k, &ts);
	for (size_t i = 0; i < ts.n; i++) {
		const struct lint *l = &ts.t[i];

		if (l->kind < LINT_BODY_PART) {
			char name[LINE_LEN];

			lint_name(s, l, name, sizeof name);
			glyph_warn(s, l->line, name, l->s,
				   (l->b[0] + l->b[2]) / 2,
				   (l->b[1] + l->b[3]) / 2);
		}
	}
	for (size_t i = 0; i < ts.n; i++) {
		for (size_t j = i + 1; j < ts.n; j++) {
			const struct lint *a = &ts.t[i];
			const struct lint *b = &ts.t[j];
			int ba = a->kind >= LINT_BODY_PART;
			int bb = b->kind >= LINT_BODY_PART;
			double d = 0;

			if (a->kind == LINT_NOTE || b->kind == LINT_NOTE) {
				const struct lint *nt =
					a->kind == LINT_NOTE ? a : b;
				const struct lint *l = nt == a ? b : a;

				if ((d = note_apart(nt, l)) <
				    LINT_TEXT - NEAR) {
					lint_warn(s, nt, l, d);
				}
			} else if (ba && bb) {
				d = box_apart(a->b, b->b);
				if (a->kind == LINT_BODY_PART &&
				    b->kind == LINT_BODY_PART &&
				    d < LINT_BODY) {
					lint_warn(s, a, b, d);
				}
			} else if (ba || bb) {
				const struct lint *bd = ba ? a : b;
				const struct lint *t = ba ? b : a;

				double room = bd->kind == LINT_BODY_NC &&
							      t->kind ==
								      LINT_NUM ?
						      SCH_NUM_CLEAR :
						      LINT_TEXT;

				if (own_text(s, bd, t)) {
					if (own_crosses(bd, t, &d)) {
						lint_warn(s, t, bd, d);
					}
				} else if ((d = text_body(bd, t)) <
					   room - NEAR) {
					lint_warn(s, t, bd, d);
				}
			} else if (texts_crowd(a, b, !one_owner(a, b), &d) &&
				   (!one_owner(a, b) || d <= 0 ||
				    a->kind > LINT_FIELD ||
				    b->kind > LINT_FIELD)) {
				lint_warn(s, a, b, d);
			}
		}
	}
	lint_wires(s, k, &ts);
	lint_text_wires(s, k, &ts);
	lint_note_wires(s, k, &ts);
	lint_flags(s, k, &ts);
	lint_area(s, k, sh, dot, ndot, &ts);
	for (size_t i = 0; i < ts.n; i++) {
		free(ts.t[i].s);
		free(ts.t[i].seg);
	}
	free(ts.t);
}

// Tells each pin's end on stderr: FILE:LINE: REF.NUMBER NAME X Y.
static void tell_pins(const struct sch *s)
{
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];
		const struct sch_part *q = &s->part[pl->part];

		for (size_t p = 0; p < q->sym->npin; p++) {
			double x = 0;
			double y = 0;

			if (sch_on_unit(s, pl, p)) {
				sch_pin_at(s, pl, p, &x, &y);
				warn("%s:%d: %s.%s %s %g %g", s->file, pl->line,
				     q->ref, q->sym->pin[p].num,
				     q->sym->pin[p].name, x, y);
			}
		}
	}
}

int main(int argc, char **argv)
{
	struct sch s;
	const char *opt[1] = { NULL };
	int i = sch_options(&s, argc, argv, "v", opt, USAGE);
	struct sheet *sh = NULL;
	struct dot *dot = NULL;
	size_t ndot = 0;
	int faults = 0;

	(void)sch_read(&s, argv[i]);
	sh = xcalloc(s.npage + 1, sizeof *sh);
	if (opt[0]) {
		tell_pins(&s);
	}
	for (size_t k = 0; k < s.npage; k++) {
		read_sheet(&s, s.page[k].sheet, &sh[k]);
		off_paper(&s, k, &sh[k]);
	}
	dot = find_dots(&s, &ndot);
	printf("# vec of %s, by schdraw\n", argv[i]);
	for (size_t k = 0; k < s.npage; k++) {
		printf("page %g %g %zu %s\n", sh[k].paper[0], sh[k].paper[1],
		       k + 1, s.page[k].title);
		if (sh[k].untested) {
			printf("untested sheet %s\n", sh[k].name);
		}
		write_sheet(&s, k, &sh[k]);
		write_nets(&s, k, dot, ndot);
		for (size_t j = 0; j < s.nplace; j++) {
			if (s.place[j].page == k) {
				write_part(&s, &s.place[j]);
			}
		}
		write_marks(&s, k);
		write_faults(&s, k);
		lint_page(&s, k, &sh[k], dot, ndot);
		free_sheet(&sh[k]);
	}
	faults = s.nfault > 0;
	free(sh);
	free(dot);
	sch_free(&s);
	return faults || fflush(stdout) != 0;
}
