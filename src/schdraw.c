// SPDX-License-Identifier: GPL-3.0-only
// schdraw.c -- Draw the pages of a schematic
// Copyright (c) 2026 Jakob Kastelic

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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USAGE "usage: schdraw [-v] [-L LIB]... sheet.sch > sheet.vec"

#define G SCH_GRID
#define PI 3.14159265358979323846
#define LW 0.5 // The weight of wires.
#define DOT 1.64 // The radius of a junction's dot.
#define TEXT 4.5 // The size of the text of parts and texts,
#define LEAD 7.6 // from one of its lines to the next,
#define DESCENT 1.8 // under the last line's baseline,
#define GAP 2.5 // and off the body.
#define FLAG_TEXT 4.0 // The size of the text of flags and labels.
#define NUM_TEXT 3.25 // The size of pin numbers,
#define NUM_ALONG 3.24 // the middle of one in from the end of its lead,
#define NUM_CLEAR 1.0 // or less, to keep so far from the body,
#define NUM_OFF 1.2 // and its baseline above a lead across,
#define NUM_RIGHT 1.5 // or its left end right of one up or down.
#define NAME_TEXT 3.5 // The size of pin names, in the body,
#define NAME_IN 2.16 // in from its edge.
#define LABEL_LINES 16 // The most lines of a part's text.
#define NC_HALF 2.0 // Half the size of an nc mark's cross.
#define CIRCLE_STEPS 48 // Pieces of a circle.
#define NEAR 1e-6
#define LINE_LEN 4096

// A sheet template: its paper and records.
struct sheet {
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
		if (!*r || *r == '#' || !strncmp(r, "room ", 5) ||
		    scan(&pa, "paper %lf %lf", &sh->paper[0], &sh->paper[1]) ==
			    2) {
			continue;
		}
		if (strncmp(k, "line ", 5) && strncmp(k, "poly ", 5) &&
		    strncmp(k, "text ", 5)) {
			die("%s:%d: a sheet holds no %.*s record: room, paper, "
			    "line, poly and text",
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
	free(path);
}

static void free_sheet(struct sheet *sh)
{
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

// Writes the sheet's records for page k: a text of a field filled in,
// or left out if the field is empty; one or many as there are pages.
static void write_sheet(const struct sch *s, size_t k, const struct sheet *sh)
{
	for (size_t i = 0; i < sh->nrec; i++) {
		const char *r = sh->rec[i];
		const char *d = NULL;

		if (!strncmp(r, "one ", 4) || !strncmp(r, "many ", 5)) {
			if ((r[0] == 'o') != (s->npage == 1)) {
				continue;
			}
			r += r[0] == 'o' ? 4 : 5;
		}
		d = strstr(r, " $");
		if (!strncmp(r, "text ", 5) && d) {
			int line = 0;
			const char *v = field(s, k, d + 2, &line);

			if (v && *v) {
				if (line) {
					printf("source %s:%d\n", s->file, line);
				}
				printf("%.*s %s\n", (int)(d - r), r, v);
				if (line) {
					printf("source\n");
				}
			}
		} else if (!strncmp(r, "poly ", 5) && strstr(r, " hole ")) {
			const char *h = strstr(r, " hole ");

			printf("%.*s\n", (int)(h - r), r);
			while (h) {
				const char *n = strstr(h + 1, " hole ");
				int len = n ? (int)(n - h) - 6 :
					      (int)strlen(h) - 6;

				printf("clear\npoly %.*s\ndark\n", len, h + 6);
				h = n;
			}
		} else if (!strncmp(r, "line ", 5)) {
			printf("line %.2f %s\n", LW, r + 5);
		} else {
			printf("%s\n", r);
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

// Writes the number of a pin pointing way, its end at x v, its lead l
// long: above a lead across, centred on it, right of one up or down,
// the middle of its height on it; NUM_ALONG in from the end, or less,
// to keep NUM_CLEAR from the body.
static void put_number(int way, double x, double v, double l, const char *num)
{
	int across = way == SCH_L || way == SCH_R;
	double half = (across ? stroke_width(num, NUM_TEXT) : NUM_TEXT) / 2;
	double d = l > 0 ? fmin(NUM_ALONG, l - NUM_CLEAR - half) : NUM_ALONG;

	if (across) {
		printf("text %.3f 0 1 %.3f %.3f %s\n", NUM_TEXT,
		       x + (way == SCH_L ? d : -d), v + NUM_OFF, num);
	} else {
		printf("text %.3f 0 0 %.3f %.3f %s\n", NUM_TEXT, x + NUM_RIGHT,
		       v + (way == SCH_U ? -d : d) - half, num);
	}
}

// Writes the name of a pin pointing way, its end at x v, inside the
// body box b, NAME_IN in from the edge its lead meets, the middle of
// its height on the line of the lead: of a lead across flat, of one
// up or down turned to read upward.
static void put_name(int way, double x, double v, const double b[4],
		     const char *name)
{
	if (way == SCH_L || way == SCH_R) {
		printf("text %.3f 0 %d %.3f %.3f %s\n", NAME_TEXT,
		       way == SCH_L ? 0 : 2,
		       way == SCH_L ? b[0] + NAME_IN : b[2] - NAME_IN,
		       v - (NAME_TEXT / 2), name);
	} else {
		printf("text %.3f 90 %d %.3f %.3f %s\n", NAME_TEXT,
		       way == SCH_U ? 2 : 0, x + (NAME_TEXT / 2),
		       way == SCH_U ? b[3] - NAME_IN : b[1] + NAME_IN, name);
	}
}

// Writes the pins of pl: their records, and their numbers by the
// leads and names in the body if the symbol draws them.
static void write_pins(const struct sch *s, const struct sch_place *pl,
		       const double b[4])
{
	const struct sch_part *q = &s->part[pl->part];
	const struct sch_sym *y = q->sym;

	for (size_t p = 0; p < y->npin; p++) {
		double x = 0;
		double v = 0;
		int way = sch_turn_way(pl, y->pin[p].way);

		if (!sch_on_unit(s, pl, p)) {
			continue;
		}
		sch_pin_at(s, pl, p, &x, &v);
		x *= G;
		v *= G;
		printf("pin %s.%s %.3f %.3f\n", q->ref, y->pin[p].num, x, v);
		if (y->numbers) {
			put_number(way, x, v, lead_len(way, x, v, b),
				   y->pin[p].num);
		}
		if (y->names) {
			put_name(way, x, v, b, y->pin[p].name);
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
	return TEXT + ((double)(n - 1) * LEAD) + DESCENT;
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
	int side = pl->side >= 0 ?
			   pl->side :
			   sch_turn_way(pl, q->sym->unit[pl->unit].side);
	double h = 0;
	double x = 0;
	double y = 0;
	int just = side == SCH_R ? 0 : side == SCH_L ? 2 : 1;

	sch_unit_ref(s, pl, l[n++].text, sizeof l[0].text);
	if (q->value || q->dnp) {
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
	x = side == SCH_R ? b[2] + GAP :
	    side == SCH_L ? b[0] - GAP :
			    (b[0] + b[2]) / 2;
	y = side == SCH_U ? b[3] + GAP + h - TEXT :
	    side == SCH_D ? b[1] - GAP - TEXT :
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

// Writes the text of pl, its body box b.
static void write_label(const struct sch *s, const struct sch_place *pl,
			const double b[4])
{
	struct label_line l[LABEL_LINES];
	size_t n = label_lines(s, pl, b, l);

	for (size_t i = 0; i < n; i++) {
		printf("text %.3f 0 %d %.3f %.3f %s\n", TEXT, l[i].just, l[i].x,
		       l[i].y, l[i].text);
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
	if (q->dnp) {
		printf("field %s dnp yes\n", q->name);
	}
	if (q->nobom) {
		printf("field %s bom no\n", q->name);
	}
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
	printf("name %s %.3f %.3f %.3f %.3f\n", q->name, b[0] - 2, b[1] - 2,
	       b[2] + 2, b[3] + 2);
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
	write_label(s, pl, b);
	printf("part\n");
}

// Writes a flag or a label in the bracket of its net.
static void write_flag(const struct sch *s, const struct sch_mark *m)
{
	const char *kind = m->kind == SCH_LABEL		 ? "label" :
			   !strcmp(m->sym->flag, "port") ? "port" :
							   "global";

	if (m->net == SIZE_MAX) {
		return;
	}
	open_net(s, m->net);
	if (m->kind == SCH_LABEL) {
		int up = m->rot == 90 || m->rot == 270;

		printf("text %.3f %d %d %.3f %.3f %s\n", FLAG_TEXT, up ? 90 : 0,
		       m->rot == 180 || m->rot == 270 ? 2 : 0,
		       (m->x * G) + (up		   ? -1 :
				     m->rot == 180 ? -1 :
						     1),
		       (m->y * G) + (m->rot == 270 ? -1 : 1), m->name);
	} else {
		const struct sch_sym *y = m->sym;
		struct sch_place pl;
		double px = 0;
		double py = 0;
		double b[4];
		int out = 0;

		memset(&pl, 0, sizeof pl);
		pl.rot = m->rot;
		sch_turn(&pl, y->pin[0].x, y->pin[0].y, &px, &py);
		pl.x = m->x - px;
		pl.y = m->y - py;
		write_drawing(y, &pl);
		body_box(y, &pl, b);
		out = (sch_turn_way(&pl, y->pin[0].way) + 2) % 4;
		if (strcmp(y->flag, "ground") != 0 &&
		    strcmp(y->flag, "chassis") != 0) {
			printf("text %.3f 0 %d %.3f %.3f %s\n", FLAG_TEXT,
			       out == SCH_R ? 0 :
			       out == SCH_L ? 2 :
					      1,
			       out == SCH_R ? b[2] + 1.5 :
			       out == SCH_L ? b[0] - 1.5 :
					      m->x * G,
			       out == SCH_U ? b[3] + 2 :
			       out == SCH_D ? b[1] - 2 - FLAG_TEXT :
					      (m->y * G) - (FLAG_TEXT / 2),
			       m->name);
		}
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
			printf("source %s:%d\ntext %.3f 0 0 %.3f %.3f %s\n"
			       "source\n",
			       s->file, m->line, TEXT, x, y, m->text);
			break;
		default:
			printf("%s %.3f %.3f %s %s\n",
			       m->kind == SCH_NOTE ? "note" : "layout", x, y,
			       m->name ? m->name : "-", m->text);
		}
	}
}

// Faults what of page k stands off its paper, w by h points.
static void off_paper(struct sch *s, size_t k, double w, double h)
{
	w /= G;
	h /= G;
	for (size_t i = 0; i < s->nplace; i++) {
		const struct sch_place *pl = &s->place[i];

		if (pl->page == k &&
		    (pl->x < 0 || pl->y < 0 || pl->x > w || pl->y > h)) {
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

			if (x < 0 || y < 0 || x > w || y > h) {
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

		if (m->page == k &&
		    (m->x < 0 || m->y < 0 || m->x > w || m->y > h)) {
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
		off_paper(&s, k, sh[k].paper[0], sh[k].paper[1]);
	}
	dot = find_dots(&s, &ndot);
	printf("# vec of %s, by schdraw\n", argv[i]);
	for (size_t k = 0; k < s.npage; k++) {
		printf("page %g %g %zu %s\n", sh[k].paper[0], sh[k].paper[1],
		       k + 1, s.page[k].title);
		write_sheet(&s, k, &sh[k]);
		write_nets(&s, k, dot, ndot);
		for (size_t j = 0; j < s.nplace; j++) {
			if (s.place[j].page == k) {
				write_part(&s, &s.place[j]);
			}
		}
		write_marks(&s, k);
		write_faults(&s, k);
		free_sheet(&sh[k]);
	}
	faults = s.nfault > 0;
	free(sh);
	free(dot);
	sch_free(&s);
	return faults || fflush(stdout) != 0;
}
