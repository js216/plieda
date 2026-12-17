// SPDX-License-Identifier: GPL-3.0-only
// pcbfab.c -- The text of a board's fabrication drawing
// Copyright (c) 2026 Jakob Kastelic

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
	NAME_LEN = 300, // Room for the name of a file.
	NOTE_WIDTH = 72, // The last column of a note.
	DRILL_COLS = 12 // The width of the drill table's column of sizes.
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

// A length in mm, to 0.01 mm, without trailing zeros, into buf.
static const char *mm_text(double v, char *buf, size_t len)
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

// The via sizes of b, into *s.
static void note_vias(const struct pcb *b, char **s)
{
	char d[NAME_LEN];
	char p[NAME_LEN];

	for (size_t i = 0; i < b->nvia; i++) {
		size_t k = 0;

		while (k < i &&
		       (fabs(b->via[k].drill - b->via[i].drill) > SAME ||
			fabs(b->via[k].dia - b->via[i].dia) > SAME)) {
			k++;
		}
		if (k == i) {
			add(s, " and ", "%s drill, %s pad",
			    mm_text(b->via[i].drill, d, sizeof d),
			    mm_text(b->via[i].dia, p, sizeof p));
		}
	}
	if (!*s) {
		add(s, NULL, "none");
	}
}

// The plating of the holes of b, into *s.
static void note_holes(const struct pcb *b, char **s)
{
	int plated = b->nvia > 0;
	int unplated = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			plated |= p->fp->pad[k].hole != 0;
		}
		unplated |= p->placed && p->fp && p->fp->nnpth;
	}
	add(s, NULL, "%s",
	    plated && unplated ? "plated and unplated" :
	    plated	       ? "all plated" :
	    unplated	       ? "all unplated" :
				 "none");
}

// The outline of b, into *s.
static void note_outline(const struct pcb *b, char **s)
{
	const double *c = b->board;
	char w[NAME_LEN];
	char h[NAME_LEN];

	add(s, NULL, "%s x %s, routed", mm_text(c[2] - c[0], w, sizeof w),
	    mm_text(c[3] - c[1], h, sizeof h));
	if (b->ncut) {
		add(s, NULL, ", with %zu cutout%s", b->ncut,
		    b->ncut > 1 ? "s" : "");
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

// The lines of note number num of key (NULL for none), its text t,
// into ls: the number right-aligned in wide columns, a period, the key
// and a colon and its text, wrapped, each line it goes on starting
// under the key.
static void note_line(struct lines *ls, int wide, size_t num, const char *key,
		      const char *t)
{
	char *s = NULL;
	int indent = wide + 2;

	add(&s, NULL, "%*zu.", wide, num);
	if (key) {
		add(&s, NULL, " %s:", key);
	}
	while (*t) {
		size_t n = strcspn(t, " ");

		if (strlen(s) + 1 + n > NOTE_WIDTH) {
			PUSH(ls->s, ls->n, ls->cap, s);
			s = NULL;
			add(&s, NULL, "%*s", indent, "");
		} else {
			add(&s, NULL, " ");
		}
		add(&s, NULL, "%.*s", (int)n, t);
		t += n;
		t += strspn(t, " ");
	}
	PUSH(ls->s, ls->n, ls->cap, s);
}

// A hole under way: its center, size, whether plated, whether of a via.
struct hole {
	double x, y, d;
	int plated, via;
};

// The row of size d, plated or not, among the n rows r; n for none.
static size_t row_of(const struct plot_drill *r, size_t n, double d, int plated)
{
	size_t k = 0;

	while (k < n && (r[k].plated != plated || fabs(r[k].d - d) > SAME)) {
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

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			struct pcb_spot s;

			pcb_spot(b, p, k, &s);
			if (s.layer < 0) {
				h = pcb_grow(h, n, sizeof *h);
				h[n++] = (struct hole){ s.x, s.y, s.drill, 1,
							0 };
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
		size_t k = row_of(r, *nrow, h[i].d, h[i].plated);

		if (k == *nrow) {
			r = pcb_grow(r, *nrow, sizeof *r);
			r[k].d = h[i].d;
			r[k].plated = h[i].plated;
			(*nrow)++;
		}
		if (h[i].via) {
			r[k].vias++;
		} else {
			r[k].parts++;
		}
	}
	qsort(r, *nrow, sizeof *r, by_size);
	*hole = pcb_alloc((n ? n : 1) * sizeof **hole);
	for (size_t i = 0; i < n; i++) {
		(*hole)[i] = (struct plot_hole){
			h[i].x, h[i].y, row_of(r, *nrow, h[i].d, h[i].plated)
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

// The drill table of b, the holes of its drill files, into ls.
static void drill_table(const struct pcb *b, struct lines *ls)
{
	static const char *const of[] = { "", "parts", "vias", "vias, parts" };
	struct plot_hole *h = NULL;
	size_t nh = 0;
	size_t n = 0;
	struct plot_drill *r = plot_drills(b, &n, &h, &nh);

	put(ls, "%s", "");
	put(ls, "%-*s%-*s%-8s%6s  %s", PLOT_SYM_COLS, "Sym", DRILL_COLS,
	    "Drill", "Plating", "Count", "Holes of");
	for (size_t k = 0; k < n; k++) {
		char d[NAME_LEN];

		put(ls, "%*s%-*s%-8s%6zu  %s", PLOT_SYM_COLS, "", DRILL_COLS,
		    drill_text(r[k].d, d, sizeof d),
		    r[k].plated ? "PTH" : "NPTH", r[k].vias + r[k].parts,
		    of[(r[k].vias ? 2 : 0) + (r[k].parts ? 1 : 0)]);
	}
	if (!n) {
		put(ls, "%s", "no holes");
	}
	free(h);
	free(r);
}

// Whether c is of a word: a letter, or a byte of a character past
// ASCII.
static int word_char(unsigned char c)
{
	return isalpha(c) || c >= 0x80;
}

// The letters of the word at s, a character past ASCII one letter.
static size_t letters(const char *s)
{
	size_t n = 0;

	for (; word_char((unsigned char)*s); s++) {
		n += ((unsigned char)*s & 0xC0) != 0x80;
	}
	return n;
}

// Puts s in capitals, but each word of at most UNIT_LETTERS letters
// that follows a number, after a blank or at once (35 um, 100kHz): a
// unit keeps its case.
static void capitals(char *s)
{
	int keep = 0;

	for (size_t i = 0; s[i]; i++) {
		unsigned char c = (unsigned char)s[i];

		if (!word_char(c)) {
			continue;
		}
		if (!i || !word_char((unsigned char)s[i - 1])) {
			keep = ((i && isdigit((unsigned char)s[i - 1])) ||
				(i > 1 && s[i - 1] == ' ' &&
				 isdigit((unsigned char)s[i - 2]))) &&
			       letters(s + i) <= UNIT_LETTERS;
		}
		if (!keep) {
			s[i] = (char)toupper(c);
		}
	}
}

char **plot_fab_lines(const struct pcb *b, size_t *n, size_t *row)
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
		} else if (k == FAB_OUTLINE) {
			note_outline(b, &s[k]);
		}
		for (char *c = s[k]; c && *c; c++) {
			*c = (char)toupper((unsigned char)*c);
		}
		if (b->fab[k]) {
			add(&s[k], "; ", "%s", b->fab[k]);
		}
		notes += s[k] != NULL;
	}
	for (size_t m = notes; m >= 10; m /= 10) {
		wide++;
	}
	note_line(&ls, wide, ++num, NULL, UNITS_NOTE);
	for (size_t k = 0; k < FAB_KEYS; k++) {
		if (s[k]) {
			note_line(&ls, wide, ++num,
				  k == FAB_IMPEDANCE ? "Impedance control" :
						       pcb_fab_key[k],
				  s[k]);
		}
		free(s[k]);
	}
	*row = ls.n + 2;
	drill_table(b, &ls);
	for (size_t i = 0; i < ls.n; i++) {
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
