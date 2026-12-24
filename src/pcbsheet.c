// SPDX-License-Identifier: GPL-3.0-only
// pcbsheet.c -- The sheet of a board's drawing: its template, fitted
// Copyright (c) 2026 Stanford Research Systems, Inc.

#include "pcbsheet.h"
#include "stroke.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define HALF_TURN 180.0 // In degrees, a half turn,
#define QUARTER 90.0 // a quarter,
#define THREE_QUARTERS 270.0 // three,
#define FULL_TURN 360.0 // and a full turn.
#define LETTER_W 792.0 // A letter page, landscape, in points,
#define LETTER_H 612.0
#define PAGE_EDGE 36.0 // and the margins of both its sides.
#define REDUCE_STEP 10.0 // A reduction is rounded up to a tenth.
#define LEAST_GROW 0.1 // The least scale a drawing's blocks are fitted at,
#define GROW_EPS 1e-9 // and how far under it a scale may be by rounding.
#define BAR_MM 10.0 // The scale bar, in mm, and its width, in points.
#define BAR_LW 0.5
#define NONE_YET 1e300 // Beyond any box.
#define NET_LOW 0.25 // The heights of a net's name in the board's: low,
#define NET_HIGH 0.75 // the other of a side with a low one,
#define NET_MID 0.5 // and the other alone.
enum {
	TEXT_FIELDS = 5, // The numbers of a text record.
	NAME_LEN = 512, // Room for the value of a field,
	NUM_LEN = 32, // a number written,
	POINT_LEN = 64, // and a point.
	BLOCKS_FIRST = 16, // Room for blocks at first.
	FIT_TRIES = 4, // The most fits of a window grown by its scale.
	NETS = 4 // The fields of the nets beside the board.
};

// The fields of the nets beside the board: left, left low, right,
// right low.
static const char *const net_field[NETS] = { "$NetLeft", "$NetLeftLow",
					     "$NetRight", "$NetRightLow" };

static void add_nets(char ***rec, size_t *n, size_t *cap,
		     const struct pcb_sheet *s, const struct pcb_fit *f,
		     const struct pcb_fields *fl, const size_t at[NETS]);

// Whether s starts with pre.
static int starts(const char *s, const char *pre)
{
	return !strncmp(s, pre, strlen(pre));
}

// Copies the first n bytes of src into dst of size, cut to fit.
static void copy_prefix(char *dst, size_t size, const char *src, size_t n)
{
	n = n < size - 1 ? n : size - 1;
	memcpy(dst, src, n);
	dst[n] = 0;
}

void pcb_sheet_letter(struct pcb_sheet *s)
{
	memset(s, 0, sizeof *s);
	s->paper[0] = LETTER_W;
	s->paper[1] = LETTER_H;
	s->room[0] = s->room[1] = PAGE_EDGE;
	s->room[2] = LETTER_W - PAGE_EDGE;
	s->room[3] = LETTER_H - PAGE_EDGE;
}

const char *pcb_sheet_read(const char *path, struct pcb_sheet *s)
{
	FILE *f = fopen(path, "r");
	char *buf = NULL;
	size_t cap = 0;
	size_t rcap = 0;

	memset(s, 0, sizeof *s);
	if (!f) {
		return "cannot read";
	}
	while (get_line(&buf, &cap, f) > 0) {
		const char *r = buf;

		buf[strcspn(buf, "\n")] = 0;
		if (scan(&r, "paper %lf %lf", &s->paper[0], &s->paper[1]) ==
		    2) {
			continue;
		}
		r = buf;
		if (scan(&r, "room %lf %lf %lf %lf", &s->room[0], &s->room[1],
			 &s->room[2], &s->room[3]) == 4) {
			continue;
		}
		if (starts(buf, "line ") || starts(buf, "poly ") ||
		    starts(buf, "text ") || starts(buf, "logo ")) {
			PUSH(s->rec, s->nrec, rcap, xstrdup(buf));
		}
		if (starts(buf, "text ")) {
			size_t n = strlen(buf);

			s->own_scale |=
				n >= strlen(" $Scale") &&
				!strcmp(buf + n - strlen(" $Scale"), " $Scale");
		}
	}
	(void)fclose(f);
	free(buf);
	if (!(s->paper[0] > 0) || !(s->room[2] > s->room[0])) {
		return "no paper or room";
	}
	return NULL;
}

void pcb_sheet_free(struct pcb_sheet *s)
{
	for (size_t i = 0; i < s->nrec; i++) {
		free(s->rec[i]);
	}
	free((void *)s->rec);
	s->rec = NULL;
	s->nrec = 0;
}

// Grows e by the box of the strokes of the text t of a text record
// (size, angle, align, x, y), its pen counted.
static void text_extent(const double v[TEXT_FIELDS], int align, const char *t,
			double e[4])
{
	double h = fabs(v[0]);
	double w = stroke_width(t, h);
	double pen = STROKE_PEN * h / 2;
	double x0 = (align == 1 ? -w / 2 : align == 2 ? -w : 0) - pen;
	const double c[4] = { x0, -stroke_descent(t, h) - pen,
			      x0 + w + (2 * pen), h + pen };
	double a = v[1] * PI / HALF_TURN;

	for (int k = 0; k < 4; k++) {
		double x = c[(k & 1) * 2] * (v[0] < 0 ? -1 : 1);
		double y = c[(k & 2) ? 3 : 1];
		double px = v[3] + (x * cos(a)) - (y * sin(a));
		double py = v[4] + (x * sin(a)) + (y * cos(a));

		e[0] = fmin(e[0], px);
		e[1] = fmin(e[1], py);
		e[2] = fmax(e[2], px);
		e[3] = fmax(e[3], py);
	}
}

// Grows e by the extent of the record at buf (a line, its newline
// kept or not): of a drawing record, each line by its half width and
// each disk by its radius; with texts, of a text's strokes too.
static void record_extent(char *buf, double e[4], int texts)
{
	char *s = buf + strlen("line ");
	char *end = NULL;
	const char *r = buf;
	double v[3];
	double h = 0;
	int k = 0;
	double tv[TEXT_FIELDS];
	int align = 0;
	int at = 0;

	if (texts &&
	    scan(&r, "text %lf %lf %d %lf %lf %n", &tv[0], &tv[1], &align,
		 &tv[3], &tv[4], &at) == TEXT_FIELDS &&
	    at > 0) {
		buf[strcspn(buf, "\r\n")] = 0;
		text_extent(tv, align, buf + at, e);
		return;
	}
	r = buf;
	if (scan(&r, "disk %lf %lf %lf", &v[0], &v[1], &v[2]) == 3) {
		e[0] = fmin(e[0], v[0] - v[2]);
		e[1] = fmin(e[1], v[1] - v[2]);
		e[2] = fmax(e[2], v[0] + v[2]);
		e[3] = fmax(e[3], v[1] + v[2]);
		return;
	}
	if (!starts(buf, "line ") && !starts(buf, "poly ")) {
		return;
	}
	if (buf[0] == 'l') {
		h = strtod(s, &end) / 2;
		s = end;
	}
	for (;; k++) {
		double x = strtod(s, &end);

		if (end == s) {
			break;
		}
		e[k % 2] = fmin(e[k % 2], x - h);
		e[(k % 2) + 2] = fmax(e[(k % 2) + 2], x + h);
		s = end;
	}
}

// Whether buf is a paper record: 0 not, 1 one that opens a block for
// paper (its capital height into *h), 2 one that opens what is drawn
// at the sheet's size about a point of the board (*h, and the point
// into at), 3 one that opens lines of widths at the sheet's size (*h),
// -1 one that closes any.
static int paper_record(const char *buf, double *h, double at[2])
{
	const char *r = buf;
	int n = 0;
	int w = -1;

	if (!starts(buf, "paper") ||
	    (buf[5] && buf[5] != ' ' && buf[5] != '\n' && buf[5] != '\r')) {
		return 0;
	}
	if (scan(&r, "paper %lf widths%n", h, &w) == 1 && w > 0) {
		return 3;
	}
	r = buf;
	n = scan(&r, "paper %lf %lf %lf", h, &at[0], &at[1]);
	return n == 3 ? 2 : n == 1 ? 1 : -1;
}

void pcb_extent_at(FILE *f, double e[4], int texts, double grow)
{
	char *buf = NULL;
	size_t cap = 0;
	int in = 0;
	double h = 0;
	double at[2] = { 0, 0 };

	while (get_line(&buf, &cap, f) > 0) {
		int p = paper_record(buf, &h, at);

		if (p == 2) {
			const double pt[4] = { at[0], at[1], at[0], at[1] };

			for (int k = 0; k < 4; k++) {
				e[k] = k < 2 ? fmin(e[k], pt[k]) :
					       fmax(e[k], pt[k]);
			}
		}
		if (p) {
			in = p;
		} else if (!in || (in == 3 && !(grow > 0 && h > 0))) {
			record_extent(buf, e, texts);
		} else if (in == 3) {
			// A line of its width scaled by k, its half width d
			// less.
			double b[4] = { NONE_YET, NONE_YET, -NONE_YET,
					-NONE_YET };
			double d = 0;

			if (starts(buf, "line ")) {
				double k = PCB_DIM_PT / h / (PCB_MM_PT * grow);

				d = strtod(buf + strlen("line "), NULL) *
				    (1 - k) / 2;
			}
			record_extent(buf, b, texts);
			for (int c = 0; b[2] >= b[0] && c < 4; c++) {
				double v = b[c] + (c < 2 ? d : -d);

				e[c] = c < 2 ? fmin(e[c], v) : fmax(e[c], v);
			}
		} else if (in == 2 && grow > 0 && h > 0) {
			double b[4] = { NONE_YET, NONE_YET, -NONE_YET,
					-NONE_YET };
			double k = PCB_DIM_PT / h / (PCB_MM_PT * grow);

			record_extent(buf, b, texts);
			for (int c = 0; b[2] >= b[0] && c < 4; c++) {
				double v = at[c & 1] + (k * (b[c] - at[c & 1]));

				e[c] = c < 2 ? fmin(e[c], v) : fmax(e[c], v);
			}
		}
		in = in < 0 ? 0 : in;
	}
	free(buf);
}

void pcb_extent(FILE *f, double e[4], int texts)
{
	pcb_extent_at(f, e, texts, 0);
}

void pcb_blocks_read(FILE *f, struct pcb_blocks *b)
{
	char *buf = NULL;
	size_t cap = 0;
	size_t bcap = 0;
	int in = 0;

	memset(b, 0, sizeof *b);
	while (get_line(&buf, &cap, f) > 0) {
		double h = 0;
		double at[2];
		int p = paper_record(buf, &h, at);

		if (p == 1) {
			double none[4] = { NONE_YET, NONE_YET, -NONE_YET,
					   -NONE_YET };

			if (!b->n) {
				b->h = h;
			}
			if (b->n == bcap) {
				bcap = bcap ? 2 * bcap : BLOCKS_FIRST;
				b->box = xrealloc((void *)b->box,
						  bcap * sizeof *b->box);
			}
			memcpy(b->box[b->n++], none, sizeof none);
		}
		if (p) {
			in = p == 1;
		} else if (in) {
			record_extent(buf, b->box[b->n - 1], 1);
		}
	}
	free(buf);
}

void pcb_blocks_free(struct pcb_blocks *b)
{
	free((void *)b->box);
	memset(b, 0, sizeof *b);
}

// The enlargement at which w by h mm fits the room: the largest whole
// one, else the reduction that fits, rounded up to a tenth.
static double fit(double w, double h, const double room[4])
{
	double need = fmax(w * PCB_MM_PT / (room[2] - room[0]),
			   h * PCB_MM_PT / (room[3] - room[1]));

	return need > 1 ? REDUCE_STEP / ceil(need * REDUCE_STEP) :
			  floor(1 / need);
}

// The ratio of f's scale, into f->ratio.
static void write_ratio(struct pcb_fit *f)
{
	(void)snprintf(f->ratio, sizeof f->ratio, f->grow < 1 ? "1:%g" : "%g:1",
		       f->grow < 1 ? 1 / f->grow : f->grow);
}

void pcb_sheet_fit(const struct pcb_sheet *s, const double win[4], int turn,
		   struct pcb_fit *f)
{
	double w = win[2] - win[0];
	double h = win[3] - win[1];
	double grow = NAN;

	memcpy(f->win, win, sizeof f->win);
	memcpy(f->board, win, sizeof f->board);
	memcpy(f->drawn, s->room, sizeof f->drawn);
	f->drawn[3] -= s->own_scale ? 0 : PCB_CAPTION_H;
	grow = fit(w, h, f->drawn);
	f->grow = fit(h, w, f->drawn);
	f->turned = turn > 0 || (!turn && f->grow > grow);
	if (!f->turned) {
		f->grow = grow;
	}
	write_ratio(f);
}

// The value of the field name: the last of the page's own that gives
// it, into v; else the last of -f; else dflt.
static const char *field_value(const struct pcb_fields *fl, const char *name,
			       const char *dflt, char *v, size_t size)
{
	size_t n = strlen(name);
	const char *found = NULL;
	size_t len = 0;

	for (const char *f = fl->own; f; f = strchr(f, ':')) {
		f += *f == ':';
		if (!strncmp(f, name, n) && f[n] == '=') {
			found = f + n + 1;
			len = strcspn(found, ":");
		}
	}
	if (found) {
		copy_prefix(v, size, found, len);
		return v;
	}
	for (size_t i = fl->nfield; i-- > 0;) {
		if (!strncmp(fl->field[i], name, n) && fl->field[i][n] == '=') {
			return fl->field[i] + n + 1;
		}
	}
	return dflt;
}

// The next word hole in s, standing alone, or NULL.
static const char *next_hole(const char *s)
{
	for (const char *h = strstr(s, "hole"); h; h = strstr(h + 1, "hole")) {
		if ((h == s || h[-1] == ' ' || h[-1] == '\t') &&
		    (!h[4] || h[4] == ' ' || h[4] == '\t')) {
			return h;
		}
	}
	return NULL;
}

// Adds a line or poly record r of the template or its logo to rec: a
// line of width PCB_SHEET_LW; a poly's rings after a hole clear, then
// dark again.
static void add_shape(char ***rec, size_t *n, size_t *cap, const char *r)
{
	char *t = NULL;
	int ring = 0;

	if (starts(r, "line ")) {
		size_t len = strlen(r) + NUM_LEN;

		t = xmalloc(len);
		(void)snprintf(t, len, "line %.2f %s", PCB_SHEET_LW,
			       r + strlen("line "));
		PUSH(*rec, *n, *cap, t);
		return;
	}
	if (!starts(r, "poly ")) {
		return;
	}
	r += strlen("poly");
	for (;; ring++) {
		const char *h = next_hole(r);
		size_t len = h ? (size_t)(h - r) : strlen(r);

		if (ring == 1) {
			PUSH(*rec, *n, *cap, xstrdup("clear"));
		}
		t = xmalloc(len + strlen("poly") + 1);
		(void)snprintf(t, len + strlen("poly") + 1, "poly%.*s",
			       (int)len, r);
		PUSH(*rec, *n, *cap, t);
		if (!h) {
			break;
		}
		r = h + strlen("hole");
	}
	if (ring) {
		PUSH(*rec, *n, *cap, xstrdup("dark"));
	}
}

// Adds the logo the field Logo names, from sheets/ of the first library
// that has it, into the slot of the logo record r; nothing if the field
// is empty.  Returns 0, what is wrong in why, if r or the logo is.
static int add_logo(char ***rec, size_t *n, size_t *cap,
		    const struct pcb_fields *fl, const char *r,
		    char why[PCB_WHY_LEN])
{
	char own[NAME_LEN];
	const char *v = field_value(fl, "Logo", "", own, sizeof own);
	double slot[4];
	char **lr = NULL;
	size_t nl = 0;
	size_t i = 0;

	if (!*v) {
		return 1;
	}
	if (scan(&r, "logo %lf %lf %lf %lf", &slot[0], &slot[1], &slot[2],
		 &slot[3]) != 4 ||
	    !(slot[2] > slot[0]) || !(slot[3] > slot[1])) {
		(void)snprintf(why, PCB_WHY_LEN,
			       "a logo record is logo X0 Y0 X1 Y1");
		return 0;
	}
	for (; i < fl->nlib; i++) {
		char path[PCB_WHY_LEN];
		FILE *f = NULL;
		int k = snprintf(path, sizeof path, "%s/sheets/%s.logo",
				 fl->lib[i], v);

		if (k < 0 || (size_t)k >= sizeof path) {
			(void)snprintf(why, PCB_WHY_LEN,
				       "%s: logo name too long", v);
			return 0;
		}
		f = fopen(path, "r");
		if (f) {
			(void)fclose(f);
			lr = logo_place(path, slot, &nl);
			break;
		}
	}
	if (i == fl->nlib) {
		(void)snprintf(why, PCB_WHY_LEN,
			       "%s: no such logo in the libraries", v);
		return 0;
	}
	for (i = 0; i < nl; i++) {
		add_shape(rec, n, cap, lr[i]);
		free(lr[i]);
	}
	free((void *)lr);
	return 1;
}

// Adds the 10 mm scale bar of a text $Bar (v: its size, angle, align,
// x, y), its ticks size high, at enlargement grow: a line.
static void add_bar(char ***rec, size_t *n, size_t *cap,
		    const double v[TEXT_FIELDS], int align, double grow)
{
	double bar = BAR_MM * PCB_MM_PT * grow;
	double x0 = -bar * align / 2;
	const double p[4][2] = {
		{ x0, v[0] }, { x0, 0 }, { x0 + bar, 0 }, { x0 + bar, v[0] }
	};
	double a = v[1] * PI / HALF_TURN;
	char t[(4 * POINT_LEN) + NUM_LEN];
	size_t at = 0;

	at += (size_t)snprintf(t, sizeof t, "line %.2f", BAR_LW);
	for (int k = 0; k < 4 && at < sizeof t; k++) {
		double x = v[3] + (p[k][0] * cos(a)) - (p[k][1] * sin(a));
		double y = v[4] + (p[k][0] * sin(a)) + (p[k][1] * cos(a));

		at += (size_t)snprintf(t + at, sizeof t - at, " %.4f %.4f", x,
				       y);
	}
	PUSH(*rec, *n, *cap, xstrdup(t));
}

char **pcb_sheet_fill(const struct pcb_sheet *s, const struct pcb_fit *f,
		      const struct pcb_fields *fl, size_t *n,
		      char why[PCB_WHY_LEN])
{
	char **rec = NULL;
	size_t cap = 0;
	size_t net[NETS]; // The record of each field of a net, s->nrec none.

	*n = 0;
	for (int k = 0; k < NETS; k++) {
		net[k] = s->nrec;
	}
	for (size_t i = 0; i < s->nrec; i++) {
		const char *r = s->rec[i];
		double v[TEXT_FIELDS];
		int align = 0;
		int at = 0;

		if (starts(r, "line ") || starts(r, "poly ")) {
			add_shape(&rec, n, &cap, r);
		} else if (starts(r, "logo ")) {
			if (!add_logo(&rec, n, &cap, fl, r, why)) {
				for (size_t k = 0; k < *n; k++) {
					free(rec[k]);
				}
				free((void *)rec);
				*n = 0;
				return NULL;
			}
		} else if (scan(&r, "text %lf %lf %d %lf %lf %n", &v[0], &v[1],
				&align, &v[3], &v[4], &at) == TEXT_FIELDS &&
			   at > 0) {
			const char *t = s->rec[i] + at;
			const char *dflt = "";
			char own[NAME_LEN];
			size_t len = 0;
			char *out = NULL;

			if (!strcmp(t, "$Bar")) {
				add_bar(&rec, n, &cap, v, align, f->grow);
				continue;
			}
			for (int k = 0; k < NETS; k++) {
				if (!strcmp(t, net_field[k])) {
					net[k] = i;
					t = "";
				}
			}
			if (!strcmp(t, "$Page")) {
				dflt = fl->page;
			} else if (!strcmp(t, "$Pages")) {
				dflt = fl->pages;
			} else if (!strcmp(t, "$Scale")) {
				dflt = f->ratio;
			} else if (!strcmp(t, "$Turn")) {
				dflt = f->turned ? "90" : "0";
			} else if (!strcmp(t, "$File")) {
				dflt = fl->file;
			}
			if (*t == '$') {
				t = field_value(fl, t + 1, dflt ? dflt : "",
						own, sizeof own);
			}
			if (!*t) {
				continue;
			}
			len = (size_t)at + strlen(t) + 1;
			out = xmalloc(len);
			(void)snprintf(out, len, "%.*s%s", at, s->rec[i], t);
			PUSH(rec, *n, cap, out);
		}
	}
	add_nets(&rec, n, &cap, s, f, fl, net);
	return rec;
}

// Grows e to hold the box b.
static void box_add(double e[4], const double b[4])
{
	e[0] = fmin(e[0], b[0]);
	e[1] = fmin(e[1], b[1]);
	e[2] = fmax(e[2], b[2]);
	e[3] = fmax(e[3], b[3]);
}

// The point p of a board (mm) on the paper (points), as f lays it.
static void fit_point(const struct pcb_fit *f, const double p[2], double q[2])
{
	double g = PCB_MM_PT * f->grow;
	double dx = p[0] - ((f->win[0] + f->win[2]) / 2);
	double dy = p[1] - ((f->win[1] + f->win[3]) / 2);

	q[0] = ((f->drawn[0] + f->drawn[2]) / 2) + (g * (f->turned ? -dy : dx));
	q[1] = ((f->drawn[1] + f->drawn[3]) / 2) + (g * (f->turned ? dx : dy));
}

// What blocks may not come near: boxes, grown by PCB_BLOCK_GAP.
struct keep_off {
	double (*box)[4];
	size_t n, cap;
};

static void keep_off(struct keep_off *ko, const double b[4])
{
	if (!(b[2] >= b[0]) || !(b[3] >= b[1])) {
		return;
	}
	if (ko->n == ko->cap) {
		ko->cap = ko->cap ? 2 * ko->cap : BLOCKS_FIRST;
		ko->box = xrealloc((void *)ko->box, ko->cap * sizeof *ko->box);
	}
	ko->box[ko->n][0] = b[0] - PCB_BLOCK_GAP;
	ko->box[ko->n][1] = b[1] - PCB_BLOCK_GAP;
	ko->box[ko->n][2] = b[2] + PCB_BLOCK_GAP;
	ko->box[ko->n][3] = b[3] + PCB_BLOCK_GAP;
	ko->n++;
}

// The boxes of the records of the sheet but a frame, and of the
// caption, into ko.
static void sheet_keep_offs(const struct pcb_sheet *s, char *const *rec,
			    size_t n, struct keep_off *ko)
{
	const double *rm = s->room;

	for (size_t i = 0; i < n; i++) {
		char *r = xstrdup(rec[i]);
		double b[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };

		record_extent(r, b, 1);
		free(r);
		if (!(b[0] <= rm[0] && b[1] <= rm[1] && b[2] >= rm[2] &&
		      b[3] >= rm[3])) {
			keep_off(ko, b);
		}
	}
	if (!s->own_scale) {
		const double c[4] = { rm[0], rm[3] - PCB_CAPTION_H, rm[2],
				      rm[3] };

		keep_off(ko, c);
	}
}

// The box (points) of window w (mm) as f lays it on the paper.
static void fit_box(const struct pcb_fit *f, const double w[4], double e[4])
{
	e[0] = e[1] = NONE_YET;
	e[2] = e[3] = -NONE_YET;
	for (int c = 0; w[2] >= w[0] && c < 4; c++) {
		const double p[2] = { w[(c & 1) ? 2 : 0], w[(c & 2) ? 3 : 1] };
		double q[2];

		fit_point(f, p, q);
		e[0] = fmin(e[0], q[0]);
		e[1] = fmin(e[1], q[1]);
		e[2] = fmax(e[2], q[0]);
		e[3] = fmax(e[3], q[1]);
	}
}

// The boxes of the records of the sheet but a frame, of the caption,
// and of the board, into ko.
static void keep_offs(const struct pcb_sheet *s, const struct pcb_fit *f,
		      char *const *rec, size_t n, const double board[4],
		      struct keep_off *ko)
{
	double e[4];

	sheet_keep_offs(s, rec, n, ko);
	fit_box(f, board, e);
	keep_off(ko, e);
}

// Whether box b lies in the room of s, clear of ko and of box bd.
static int net_free(const struct pcb_sheet *s, const struct keep_off *ko,
		    const double bd[4], const double b[4])
{
	const double *rm = s->room;

	if (b[0] < rm[0] || b[1] < rm[1] || b[2] > rm[2] || b[3] > rm[3] ||
	    (b[0] < bd[2] && b[2] > bd[0] && b[1] < bd[3] && b[3] > bd[1])) {
		return 0;
	}
	for (size_t i = 0; i < ko->n; i++) {
		const double *o = ko->box[i];

		if (b[0] < o[2] && b[2] > o[0] && b[1] < o[3] && b[3] > o[1]) {
			return 0;
		}
	}
	return 1;
}

// Adds the name of net k of the fields fl in the style of record r
// (v: its size and angle) beside the board drawn at box bd, at height
// part of it; if the room has no space there, above the board's corner
// of its side (below it if low), flush with the board's edge; then
// the nearest spot up or down in the room clear of ko and the board
// (else the first), it then kept off too.
static void add_net(char ***rec, size_t *n, size_t *cap,
		    const struct pcb_sheet *s, const double bd[4], double part,
		    int k, const char *name, const double v[TEXT_FIELDS],
		    struct keep_off *ko)
{
	int right = k >= 2;
	int align = right ? 0 : 2;
	double h = fabs(v[0]);
	double t[TEXT_FIELDS];
	double b[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	double shift = 0;
	double y = 0;
	size_t len = 0;
	char *out = NULL;

	memcpy(t, v, sizeof t);
	t[3] = right ? bd[2] + PCB_NET_GAP : bd[0] - PCB_NET_GAP;
	t[4] = bd[1] + (part * (bd[3] - bd[1])) - (h / 2);
	text_extent(t, align, name, b);
	if (b[0] < s->room[0] || b[2] > s->room[2]) {
		align = 2 - align;
		t[3] = right ? bd[2] : bd[0];
		t[4] = (k & 1) ? bd[1] - PCB_NET_GAP - h : bd[3] + PCB_NET_GAP;
		b[0] = b[1] = NONE_YET;
		b[2] = b[3] = -NONE_YET;
		text_extent(t, align, name, b);
	}
	shift = fmax(s->room[0] - b[0], 0) + fmin(s->room[2] - b[2], 0);
	t[3] += shift;
	b[0] += shift;
	b[2] += shift;
	for (double d = 0; d <= s->room[3] - s->room[1]; d += 1) {
		double up[4] = { b[0], b[1] + d, b[2], b[3] + d };
		double down[4] = { b[0], b[1] - d, b[2], b[3] - d };

		if (net_free(s, ko, bd, up)) {
			y = d;
			break;
		}
		if (net_free(s, ko, bd, down)) {
			y = -d;
			break;
		}
	}
	t[4] += y;
	b[1] += y;
	b[3] += y;
	keep_off(ko, b);
	len = (4 * NUM_LEN) + strlen(name) + 1;
	out = xmalloc(len);
	(void)snprintf(out, len, "text %g %g %d %.4f %.4f %s", t[0], t[1],
		       align, t[3], t[4], name);
	PUSH(*rec, *n, *cap, out);
}

static void add_nets(char ***rec, size_t *n, size_t *cap,
		     const struct pcb_sheet *s, const struct pcb_fit *f,
		     const struct pcb_fields *fl, const size_t at[NETS])
{
	struct keep_off ko = { NULL, 0, 0 };
	const char *name[NETS];
	char own[NETS][NAME_LEN];
	double v[NETS][TEXT_FIELDS];
	double bd[4];

	for (int k = 0; k < NETS; k++) {
		const char *r = at[k] < s->nrec ? s->rec[at[k]] : "";
		int align = 0;

		name[k] = "";
		if (scan(&r, "text %lf %lf %d %lf %lf", &v[k][0], &v[k][1],
			 &align, &v[k][3], &v[k][4]) == TEXT_FIELDS) {
			name[k] = field_value(fl, net_field[k] + 1, "", own[k],
					      sizeof own[k]);
		}
	}
	sheet_keep_offs(s, *rec, *n, &ko);
	fit_box(f, f->board, bd);
	for (int k = 0; k < NETS; k++) {
		// The low one low; the other above it, else in the middle.
		double part = (k & 1)		? NET_LOW :
			      *name[k ^ 1] != 0 ? NET_HIGH :
						  NET_MID;

		if (*name[k]) {
			add_net(rec, n, cap, s, bd, part, k, name[k], v[k],
				&ko);
		}
	}
	free((void *)ko.box);
}

// The box of blocks i up to j of b, in mm.
static void column_box(const struct pcb_blocks *b, size_t i, size_t j,
		       double e[4])
{
	e[0] = e[1] = NONE_YET;
	e[2] = e[3] = -NONE_YET;
	for (size_t k = i; k < j; k++) {
		box_add(e, b->box[k]);
	}
}

// The columns of b of heights at most most (mm; a block higher alone),
// the first block of each into first; their number.
static size_t columns(const struct pcb_blocks *b, double most, size_t *first)
{
	size_t nc = 0;

	for (size_t i = 0; i < b->n;) {
		size_t j = i + 1;
		double e[4];

		for (; j < b->n; j++) {
			column_box(b, i, j + 1, e);
			if (e[3] - e[1] > most) {
				break;
			}
		}
		first[nc++] = i;
		i = j;
	}
	return nc;
}

// Whether the box x0 y1 - w h lies in area and clear of ko.
static int free_at(const struct keep_off *ko, const double area[4], double x,
		   double y, double w, double h)
{
	if (x < area[0] || x + w > area[2] || y > area[3] || y - h < area[1]) {
		return 0;
	}
	for (size_t i = 0; i < ko->n; i++) {
		const double *o = ko->box[i];

		if (x < o[2] && x + w > o[0] && y - h < o[3] && y > o[1]) {
			return 0;
		}
	}
	return 1;
}

// The topmost, then leftmost, spot of area clear of ko for a box w by
// h: its top left corner into xy; 0 if none.
static int spot(const struct keep_off *ko, const double area[4], double w,
		double h, double xy[2])
{
	int found = 0;

	for (size_t i = 0; i <= ko->n; i++) {
		double y = i < ko->n ? ko->box[i][1] : area[3];

		for (size_t k = 0; k <= ko->n; k++) {
			double x = k < ko->n ? ko->box[k][2] : area[0];

			if ((!found || y > xy[1] ||
			     (y == xy[1] && x < xy[0])) &&
			    free_at(ko, area, x, y, w, h)) {
				xy[0] = x;
				xy[1] = y;
				found = 1;
			}
		}
	}
	return found;
}

// Which side of the board's drawing e (points) a box x0 y1 - w h lies
// beside, its rows sharing the drawing's: -1 left, 1 right, 0 neither.
static int beside(const double e[4], double x, double y, double w, double h)
{
	if (!(y - h < e[3] && y > e[1])) {
		return 0;
	}
	return x + w <= e[0] ? -1 : x >= e[2] ? 1 : 0;
}

// The free span of area across the box x0 y1 - w h, along x (axis 0)
// or y (1): from the nearest edge of ko or area before it to the
// nearest after it, of the boxes of ko that share its rows (columns).
static void free_span(const struct keep_off *ko, const double area[4], int axis,
		      double x, double y, double w, double h, double span[2])
{
	const double lo = axis ? y - h : x;
	const double hi = axis ? y : x + w;

	span[0] = area[axis];
	span[1] = area[axis + 2];
	for (size_t i = 0; i < ko->n; i++) {
		const double *o = ko->box[i];
		int across = axis ? x < o[2] && x + w > o[0] :
				    y - h < o[3] && y > o[1];

		if (across && o[axis + 2] <= lo) {
			span[0] = fmax(span[0], o[axis + 2]);
		} else if (across && o[axis] >= hi) {
			span[1] = fmin(span[1], o[axis]);
		}
	}
}

// Moves the box x0 y1 - w h at xy, free of ko in area, if it lies beside
// the drawing board (mm) of a board fitted f on s: across the gap from
// the room's edge to the drawing, centred, its top level with the
// board's (f->board), if it is free there.
static void lay_beside(const struct pcb_sheet *s, const struct pcb_fit *f,
		       const struct keep_off *ko, const double area[4],
		       const double board[4], double w, double h, double xy[2])
{
	double e[4];
	double o[4];
	double x = 0;
	int side = 0;

	fit_box(f, board, e);
	fit_box(f, f->board, o);
	side = beside(e, xy[0], xy[1], w, h);
	if (!side) {
		return;
	}
	x = side < 0 ? (s->room[0] + e[0] - w) / 2 :
		       (e[2] + s->room[2] - w) / 2;
	if (free_at(ko, area, x, o[3], w, h)) {
		xy[0] = x;
		xy[1] = o[3];
	} else if (free_at(ko, area, x, xy[1], w, h)) {
		xy[0] = x;
	}
}

// Moves the box x0 y1 - w h at xy, free of ko in area, if it is free
// there: if it lies beside the drawing board (mm) of a board fitted f
// on s, across the gap from the room's edge to the drawing, centred,
// its top level with the board's (f->board); else centred in the free
// span of its columns up and down, then in that of its rows so moved
// across.
static void lay_free(const struct pcb_sheet *s, const struct pcb_fit *f,
		     const struct keep_off *ko, const double area[4],
		     const double board[4], double w, double h, double xy[2])
{
	double e[4];
	double v[2];
	double u[2];
	double y = 0;

	fit_box(f, board, e);
	if (beside(e, xy[0], xy[1], w, h)) {
		lay_beside(s, f, ko, area, board, w, h, xy);
		return;
	}
	free_span(ko, area, 1, xy[0], xy[1], w, h, v);
	y = (v[0] + v[1] + h) / 2;
	free_span(ko, area, 0, xy[0], y, w, h, u);
	if (free_at(ko, area, (u[0] + u[1] - w) / 2, y, w, h)) {
		xy[0] = (u[0] + u[1] - w) / 2;
		xy[1] = y;
	}
}

int pcb_sheet_place(const struct pcb_sheet *s, const struct pcb_fit *f,
		    char *const *rec, size_t n, const double board[4],
		    const struct pcb_blocks *b, double (*at)[2])
{
	struct keep_off ko = { NULL, 0, 0 };
	double m =
		fmin(fmin(s->room[0], s->room[1]),
		     fmin(s->paper[0] - s->room[2], s->paper[1] - s->room[3]));
	const double area[4] = { m, m, s->paper[0] - m, s->paper[1] - m };
	double k = b->h > 0 ? PCB_BLOCK_PT / b->h : 1;
	size_t *first = NULL;
	size_t last = 0; // The columns of the layout tried last.
	int placed = 0;

	if (!b->n) {
		return 1;
	}
	keep_offs(s, f, rec, n, board, &ko);
	first = xmalloc((b->n + 1) * sizeof *first);
	for (size_t want = 1; !placed && want <= b->n; want++) {
		double most = NONE_YET;
		double w = 0;
		double h = 0;
		double xy[2];
		size_t nc = 0;

		// The least height of a column that takes want columns.
		for (size_t i = 0; i < b->n; i++) {
			for (size_t j = i + 1; j <= b->n; j++) {
				double e[4];

				column_box(b, i, j, e);
				if (e[3] - e[1] < most &&
				    columns(b, e[3] - e[1], first) <= want) {
					most = e[3] - e[1];
				}
			}
		}
		nc = columns(b, most, first);
		if (nc == last) {
			continue;
		}
		last = nc;
		first[nc] = b->n;
		for (size_t c = 0; c < nc; c++) {
			double e[4];

			column_box(b, first[c], first[c + 1], e);
			w += (k * (e[2] - e[0])) + (c ? PCB_BLOCK_GAP : 0);
			h = fmax(h, k * (e[3] - e[1]));
		}
		if (!spot(&ko, area, w, h, xy)) {
			continue;
		}
		lay_free(s, f, &ko, area, board, w, h, xy);
		for (size_t c = 0; c < nc; c++) {
			double e[4];

			column_box(b, first[c], first[c + 1], e);
			for (size_t i = first[c]; i < first[c + 1]; i++) {
				at[i][0] = xy[0] - (k * e[0]);
				at[i][1] = xy[1] - (k * e[3]);
			}
			xy[0] += (k * (e[2] - e[0])) + PCB_BLOCK_GAP;
		}
		placed = 1;
	}
	free(first);
	free((void *)ko.box);
	return placed;
}

void pcb_upright(double v[5], int align, const char *t, const struct pcb_fit *f)
{
	double a =
		fmod(v[1] + (f->turned ? QUARTER : 0) + FULL_TURN, FULL_TURN);

	if (a > QUARTER && a <= THREE_QUARTERS) {
		double h = fabs(v[0]);
		double cx = stroke_width(t, h) * (1 - align) / 2;
		double cy = h / 2;
		double r = v[1] * PI / HALF_TURN;

		v[3] += 2 * ((cx * cos(r)) - (cy * sin(r)));
		v[4] += 2 * ((cx * sin(r)) + (cy * cos(r)));
		v[1] = fmod(v[1] + HALF_TURN, FULL_TURN);
	}
}

// Narrows the room f draws the board in when the drawing's blocks for
// paper lie beside it on s (its fields none filled): by the blocks and
// a gap, so that the gaps from the room's edge to the blocks, from them
// to the window and from it to the room's other edge are even, if not
// under PCB_BLOCK_GAP.  Whether the blocks find a spot (1 if there
// are none, or the template's records cannot be filled).
static int spread(const struct pcb_sheet *s, struct pcb_fit *f, FILE *drawing)
{
	const struct pcb_fields none = { .page = "", .pages = "", .file = "" };
	char why[PCB_WHY_LEN] = "";
	struct pcb_blocks b;
	double board[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	double nb[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	double(*at)[2] = NULL;
	char **rec = NULL;
	size_t n = 0;
	int placed = 1;

	rewind(drawing);
	pcb_blocks_read(drawing, &b);
	rewind(drawing);
	pcb_extent_at(drawing, board, 1, f->grow);
	rec = pcb_sheet_fill(s, f, &none, &n, why);
	at = xmalloc((b.n ? b.n : 1) * sizeof *at);
	placed = !b.n || !rec || pcb_sheet_place(s, f, rec, n, board, &b, at);
	if (b.n && rec && placed) {
		double k = b.h > 0 ? PCB_BLOCK_PT / b.h : 1;
		double e[4];
		double nw = 0;
		double g = 0;
		int side = 0;

		for (size_t i = 0; i < b.n; i++) {
			const double c[4] = { (k * b.box[i][0]) + at[i][0],
					      (k * b.box[i][1]) + at[i][1],
					      (k * b.box[i][2]) + at[i][0],
					      (k * b.box[i][3]) + at[i][1] };

			box_add(nb, c);
		}
		fit_box(f, f->win, e);
		nw = nb[2] - nb[0];
		side = beside(e, nb[0], nb[3], nw, nb[3] - nb[1]);
		g = (s->room[2] - s->room[0] - nw - (e[2] - e[0])) / 3;
		if (side && g >= PCB_BLOCK_GAP) {
			f->drawn[side < 0 ? 0 : 2] += side * -(g + nw);
		}
	}
	for (size_t i = 0; i < n; i++) {
		free(rec[i]);
	}
	free((void *)rec);
	free((void *)at);
	pcb_blocks_free(&b);
	return placed;
}

// pcb_sheet_fit, at scale cap at most (0: any).
static void fit_under(const struct pcb_sheet *s, const double win[4], int turn,
		      double cap, struct pcb_fit *f)
{
	pcb_sheet_fit(s, win, turn, f);
	if (cap > 0 && f->grow > cap) {
		f->grow = cap;
		write_ratio(f);
	}
}

// pcb_sheet_fit_drawing at one scale, cap at most (0: any); whether the
// drawing's blocks find a spot.
static int fit_once(const struct pcb_sheet *s, const double win[4],
		    FILE *drawing, int turn, double cap, struct pcb_fit *f)
{
	double w[4];

	memcpy(w, win, sizeof w);
	if (drawing) {
		rewind(drawing);
		pcb_extent_at(drawing, w, 1, 0);
	}
	fit_under(s, w, turn, cap, f);
	for (int i = 0; drawing && i < FIT_TRIES; i++) {
		struct pcb_fit g;

		memcpy(w, win, sizeof w);
		rewind(drawing);
		pcb_extent_at(drawing, w, 1, f->grow);
		fit_under(s, w, turn, cap, &g);
		if (g.grow == f->grow && g.turned == f->turned) {
			*f = g;
			break;
		}
		*f = g;
	}
	memcpy(f->board, win, sizeof f->board);
	return drawing ? spread(s, f, drawing) : 1;
}

// The next scale under grow: the next whole enlargement under it, from
// 1:1 the next tenth of reduction.
static double smaller(double grow)
{
	return grow > 1 ? grow - 1 :
			  REDUCE_STEP / (round(REDUCE_STEP / grow) + 1);
}

int pcb_sheet_fit_drawing(const struct pcb_sheet *s, const double win[4],
			  FILE *drawing, int turn, struct pcb_fit *f)
{
	struct pcb_fit best;
	int found = 0;

	if (fit_once(s, win, drawing, turn, 0, f)) {
		return 1;
	}
	best = *f;
	// The blocks find no spot: each turn allowed stepped down until
	// they do, unturned first, so that a turn wins only a larger scale.
	for (int t = -1; t <= 1; t += 2) {
		struct pcb_fit g;
		int placed = 0;

		if (turn && t != turn) {
			continue;
		}
		placed = fit_once(s, win, drawing, t, 0, &g);
		while (!placed &&
		       smaller(g.grow) >= LEAST_GROW * (1 - GROW_EPS)) {
			placed = fit_once(s, win, drawing, t, smaller(g.grow),
					  &g);
		}
		if (placed && (!found || g.grow > best.grow)) {
			best = g;
			found = 1;
		}
	}
	if (found) {
		*f = best;
	}
	return found;
}
