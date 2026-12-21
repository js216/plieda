// SPDX-License-Identifier: GPL-3.0-only
// pcbfab.c -- The text of a board's fabrication drawing
// Copyright (c) 2026 Stanford Research Systems, Inc.

// See pcbplot.h: the names of the files of a board, and the lines of
// its fabrication notes and drill table.

#include "pcbplot.h"
#include "pcbsrc.h"
#include "util.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SAME 1e-9 // Sizes closer than this are one, in mm.
// The first note: the unit of the sizes of the notes and the table.
#define UNITS_NOTE "All dimensions are in millimeters (mm)."
#define UNIT_LETTERS 3 // A unit after a number has no more letters.
enum {
	NAME_LEN = 300 // Room for the name of a file.
};

// The lines under way.
struct lines {
	char **s;
	size_t n, cap;
};

// Appends the text of fmt to *s, after sep if *s has a text.
static void add(char **s, const char *sep, const char *fmt, ...)
{
	size_t len = *s ? strlen(*s) : 0;
	va_list ap;
	int n = 0;

	if (len && sep) {
		*s = xrealloc(*s, len + strlen(sep) + 1);
		memcpy(*s + len, sep, strlen(sep) + 1);
		len += strlen(sep);
	}
	va_start(ap, fmt);
	n = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	if (n < 0) {
		pcb_die("fabrication drawing: a bad text");
	}
	*s = xrealloc(*s, len + (size_t)n + 1);
	va_start(ap, fmt);
	(void)vsnprintf(*s + len, (size_t)n + 1, fmt, ap);
	va_end(ap);
}

void plot_file_name(const char *name, const char *ours, const char *kind,
		    const char *ext, char *file, size_t len)
{
	int n = !name ? snprintf(file, len, "%s.%s", ours, ext) :
		*name ? snprintf(file, len, "%s-%s.%s", name, kind, ext) :
			snprintf(file, len, "%s.%s", kind, ext);

	if (n < 0 || (size_t)n >= len) {
		pcb_die("%s: the name of a file is too long", ours);
	}
}

const char *plot_mm_text(double v, char *buf, size_t len)
{
	size_t n = 0;

	(void)snprintf(buf, len, "%.2f", v);
	n = strlen(buf);
	while (n && buf[n - 1] == '0') {
		buf[--n] = 0;
	}
	if (n && buf[n - 1] == '.') {
		buf[--n] = 0;
	}
	return buf;
}

// The number of copper layers of b, into *s: the names of the files
// give their order.
static void note_layers(const struct pcb *b, char **s)
{
	add(s, NULL, "%zu", b->nlayer);
}

// None, into *s, if b has no vias: the drill table gives their sizes.
static void note_vias(const struct pcb *b, char **s)
{
	if (!b->nvia) {
		add(s, NULL, "none");
	}
}

// Of b's plated holes, if it has any, into *s: their sizes are as
// finished, after plating.
static void note_holes(const struct pcb *b, char **s)
{
	int plated = b->nvia > 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			plated |= p->fp->pad[k].hole != 0;
		}
	}
	if (plated) {
		add(s, NULL, "PTH diam after plating");
	}
}

// Appends the text of fmt to ls as a line of its own.
static void put(struct lines *ls, const char *fmt, ...)
{
	char *s = NULL;
	va_list ap;
	int n = 0;

	va_start(ap, fmt);
	n = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	if (n < 0) {
		pcb_die("fabrication drawing: a bad text");
	}
	s = pcb_alloc((size_t)n + 1);
	va_start(ap, fmt);
	(void)vsnprintf(s, (size_t)n + 1, fmt, ap);
	va_end(ap);
	PUSH(ls->s, ls->n, ls->cap, s);
}

// Whether c is of a word: a letter, or a byte of a character past
// ASCII.
static int word_char(unsigned char c)
{
	return isalpha(c) || c >= 0x80;
}

// The letters of the word at s, a character past ASCII one letter;
// its bytes into *len.
static size_t letters(const char *s, size_t *len)
{
	size_t n = 0;
	size_t k = 0;

	for (; word_char((unsigned char)s[k]); k++) {
		n += ((unsigned char)s[k] & 0xC0) != 0x80;
	}
	*len = k;
	return n;
}

// Whether the word at s + i, of the text s, is a unit: of at most
// UNIT_LETTERS letters, and right after a number, at once or after a
// blank (100kHz, 35 um), or alone in parentheses ((mm)).
static int unit(const char *s, size_t i)
{
	size_t len = 0;

	if (!word_char((unsigned char)s[i]) ||
	    (i && word_char((unsigned char)s[i - 1])) ||
	    letters(s + i, &len) > UNIT_LETTERS) {
		return 0;
	}
	return (i && isdigit((unsigned char)s[i - 1])) ||
	       (i > 1 && s[i - 1] == ' ' && isdigit((unsigned char)s[i - 2])) ||
	       (i && s[i - 1] == '(' && s[i + len] == ')');
}

// Puts s in capitals, but each unit keeps its case.
static void capitals(char *s)
{
	int keep = 0;

	for (size_t i = 0; s[i]; i++) {
		unsigned char c = (unsigned char)s[i];

		if (!word_char(c)) {
			continue;
		}
		if (!i || !word_char((unsigned char)s[i - 1])) {
			keep = unit(s, i);
		}
		if (!keep) {
			s[i] = (char)toupper(c);
		}
	}
}

// The lines of note number num of key (NULL for none), its text t,
// into ls, in capitals but its units: the number right-aligned in wide
// columns, a period, the key and a colon and its text, wrapped at
// column cols between words, a number and its unit after a blank kept
// together, each line it goes on starting under the key.
static void note_line(struct lines *ls, int wide, size_t cols, size_t num,
		      const char *key, const char *t)
{
	char *s = NULL;
	char *all = xstrdup(t);
	const char *at = all;
	int indent = wide + 2;

	capitals(all);
	add(&s, NULL, "%*zu.", wide, num);
	if (key) {
		add(&s, NULL, " %s:", key);
		capitals(s);
	}
	while (*at) {
		size_t n = strcspn(at, " ");

		if (at[n] == ' ' && unit(all, (size_t)(at - all) + n + 1)) {
			n += 1 + strcspn(at + n + 1, " ");
		}
		if (strlen(s) + 1 + n > cols) {
			PUSH(ls->s, ls->n, ls->cap, s);
			s = NULL;
			add(&s, NULL, "%*s", indent, "");
		} else {
			add(&s, NULL, " ");
		}
		add(&s, NULL, "%.*s", (int)n, at);
		at += n;
		at += strspn(at, " ");
	}
	PUSH(ls->s, ls->n, ls->cap, s);
	free(all);
}

// A hole under way: its center, size, whether plated, whether a via.
struct hole {
	double x, y, d;
	int plated, via;
};

// The row of size d, plated or not, a via's or not, among the n rows
// r; n for none.
static size_t row_of(const struct plot_drill *r, size_t n, double d, int plated,
		     int via)
{
	size_t k = 0;

	while (k < n && (r[k].plated != plated || r[k].via != via ||
			 fabs(r[k].d - d) > SAME)) {
		k++;
	}
	return k;
}

static int by_size(const void *lhs, const void *rhs)
{
	const struct plot_drill *a = lhs;
	const struct plot_drill *b = rhs;

	if (fabs(a->d - b->d) > SAME) {
		return a->d < b->d ? -1 : 1;
	}
	if (a->via != b->via) {
		return b->via - a->via;
	}
	return b->plated - a->plated;
}

struct plot_drill *plot_drills(const struct pcb *b, size_t *nrow,
			       struct plot_hole **hole, size_t *nhole)
{
	struct hole *h = NULL;
	struct plot_drill *r = NULL;
	size_t n = 0;

	*nrow = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		h = pcb_grow(h, n, sizeof *h);
		h[n++] = (struct hole){ b->via[i].x, b->via[i].y,
					b->via[i].drill, 1, 1 };
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;

			pcb_spot(b, p, k, &s);
			if (s.layer < 0) {
				h = pcb_grow(h, n, sizeof *h);
				h[n++] = (struct hole){ s.x, s.y, s.drill, 1,
							pcb_pad_via(p, k) };
			}
		}
		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_disk c;

			pcb_npth_at(p, k, &c);
			h = pcb_grow(h, n, sizeof *h);
			h[n++] = (struct hole){ c.x, c.y, 2 * c.r, 0, 0 };
		}
	}
	for (size_t i = 0; i < n; i++) {
		size_t k = row_of(r, *nrow, h[i].d, h[i].plated, h[i].via);

		if (k == *nrow) {
			r = pcb_grow(r, *nrow, sizeof *r);
			r[k].d = h[i].d;
			r[k].plated = h[i].plated;
			r[k].via = h[i].via;
			(*nrow)++;
		}
		r[k].count++;
	}
	if (*nrow) { // No holes: r is NULL, which qsort may not take.
		qsort(r, *nrow, sizeof *r, by_size);
	}
	*hole = pcb_alloc((n ? n : 1) * sizeof **hole);
	for (size_t i = 0; i < n; i++) {
		(*hole)[i] = (struct plot_hole){
			h[i].x, h[i].y,
			row_of(r, *nrow, h[i].d, h[i].plated, h[i].via)
		};
	}
	*nhole = n;
	free(h);
	return r;
}

// A drill size in mm, to 0.001 mm, at least two decimals, into buf.
static const char *drill_text(double v, char *buf, size_t len)
{
	size_t n = 0;

	(void)snprintf(buf, len, "%.3f", v);
	n = strlen(buf);
	if (n && buf[n - 1] == '0') {
		buf[n - 1] = 0;
	}
	return buf;
}

// The plating of row r of the drill table.
static const char *plate_text(const struct plot_drill *r)
{
	return r->via ? "VIA" : r->plated ? "PTH" : "NPTH";
}

// The wider of w and n.
static int col_width(int w, size_t n)
{
	return w > (int)n ? w : (int)n;
}

// The drill table of b, the holes of its drill files, into ls: each
// column as wide as its widest entry, two blanks between.
static void drill_table(const struct pcb *b, struct lines *ls)
{
	struct plot_hole *h = NULL;
	size_t nh = 0;
	size_t n = 0;
	struct plot_drill *r = plot_drills(b, &n, &h, &nh);
	int wd = (int)strlen("Diam");
	int wp = (int)strlen("Type");
	int wc = (int)strlen("#");

	for (size_t k = 0; k < n; k++) {
		char d[NAME_LEN];
		char c[NAME_LEN];

		wd = col_width(wd, strlen(drill_text(r[k].d, d, sizeof d)));
		wp = col_width(wp, strlen(plate_text(&r[k])));
		(void)snprintf(c, sizeof c, "%zu", r[k].count);
		wc = col_width(wc, strlen(c));
	}
	put(ls, "%s", "");
	put(ls, "%-*s%-*s  %-*s  %*s", PLOT_SYM_COLS, "Sym", wd, "Diam", wp,
	    "Type", wc, "#");
	for (size_t k = 0; k < n; k++) {
		char d[NAME_LEN];

		put(ls, "%*s%-*s  %-*s  %*zu", PLOT_SYM_COLS, "", wd,
		    drill_text(r[k].d, d, sizeof d), wp, plate_text(&r[k]), wc,
		    r[k].count);
	}
	if (!n) {
		put(ls, "%s", "no holes");
	}
	free(h);
	free(r);
}

char **plot_fab_lines(const struct pcb *b, size_t cols, size_t *n, size_t *row,
		      size_t **note, size_t *nnote)
{
	struct lines ls = { NULL, 0, 0 };
	char *s[FAB_KEYS] = { NULL };
	size_t notes = 1; // UNITS_NOTE.
	size_t num = 0;
	int wide = 1;

	for (size_t k = 0; k < FAB_KEYS; k++) {
		if (k == FAB_LAYERS) {
			note_layers(b, &s[k]);
		} else if (k == FAB_VIAS) {
			note_vias(b, &s[k]);
		} else if (k == FAB_HOLES) {
			note_holes(b, &s[k]);
		}
		if (b->fab[k]) {
			add(&s[k], "; ", "%s", b->fab[k]);
		}
		notes += s[k] != NULL;
	}
	for (size_t m = notes; m >= 10; m /= 10) {
		wide++;
	}
	*note = pcb_alloc(notes * sizeof **note);
	*nnote = 0;
	(*note)[(*nnote)++] = ls.n;
	note_line(&ls, wide, cols, ++num, NULL, UNITS_NOTE);
	for (size_t k = 0; k < FAB_KEYS; k++) {
		if (s[k]) {
			(*note)[(*nnote)++] = ls.n;
			note_line(&ls, wide, cols, ++num,
				  k == FAB_IMPEDANCE ? "Impedance control" :
						       pcb_fab_key[k],
				  s[k]);
		}
		free(s[k]);
	}
	*row = ls.n + 2;
	drill_table(b, &ls);
	for (size_t i = *row - 1; i < ls.n; i++) {
		capitals(ls.s[i]);
	}
	*n = ls.n;
	return ls.s;
}

void plot_free_lines(char **s, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(s[i]);
	}
	free((void *)s);
}
