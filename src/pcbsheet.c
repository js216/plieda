// SPDX-License-Identifier: GPL-3.0-only
// pcbsheet.c -- The sheet of a board's drawing: its template, fitted
// Copyright (c) 2026 Jakob Kastelic

#include "pcbsheet.h"
#include "stroke.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define HALF_TURN 180.0 // In degrees.
#define LETTER_W 792.0 // A letter page, landscape, in points,
#define LETTER_H 612.0
#define PAGE_EDGE 36.0 // and the margins of both its sides.
#define REDUCE_STEP 10.0 // A reduction is rounded up to a tenth.
#define BAR_MM 10.0 // The scale bar, in mm, and its width, in points.
#define BAR_LW 0.5
enum {
	TEXT_FIELDS = 5, // The numbers of a text record.
	NAME_LEN = 512, // Room for the value of a field,
	NUM_LEN = 32, // a number written,
	POINT_LEN = 64 // and a point.
};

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

void pcb_extent(FILE *f, double e[4], int texts)
{
	char *buf = NULL;
	size_t cap = 0;

	while (get_line(&buf, &cap, f) > 0) {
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
		    scan(&r, "text %lf %lf %d %lf %lf %n", &tv[0], &tv[1],
			 &align, &tv[3], &tv[4], &at) == TEXT_FIELDS &&
		    at > 0) {
			buf[strcspn(buf, "\r\n")] = 0;
			text_extent(tv, align, buf + at, e);
			continue;
		}
		r = buf;
		if (scan(&r, "disk %lf %lf %lf", &v[0], &v[1], &v[2]) == 3) {
			e[0] = fmin(e[0], v[0] - v[2]);
			e[1] = fmin(e[1], v[1] - v[2]);
			e[2] = fmax(e[2], v[0] + v[2]);
			e[3] = fmax(e[3], v[1] + v[2]);
			continue;
		}
		if (!starts(buf, "line ") && !starts(buf, "poly ")) {
			continue;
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
	free(buf);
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

void pcb_sheet_fit(const struct pcb_sheet *s, const double win[4], int turn,
		   struct pcb_fit *f)
{
	double w = win[2] - win[0];
	double h = win[3] - win[1];
	double grow = NAN;

	memcpy(f->win, win, sizeof f->win);
	memcpy(f->drawn, s->room, sizeof f->drawn);
	f->drawn[3] -= s->own_scale ? 0 : PCB_CAPTION_H;
	grow = fit(w, h, f->drawn);
	f->grow = fit(h, w, f->drawn);
	f->turned = turn > 0 || (!turn && f->grow > grow);
	if (!f->turned) {
		f->grow = grow;
	}
	(void)snprintf(f->ratio, sizeof f->ratio, f->grow < 1 ? "1:%g" : "%g:1",
		       f->grow < 1 ? 1 / f->grow : f->grow);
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

	*n = 0;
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
	return rec;
}
