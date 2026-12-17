// SPDX-License-Identifier: GPL-3.0-only
// pcbfab.c -- The text of a board's fabrication drawing
// Copyright (c) 2026 Jakob Kastelic

// See pcbplot.h: the names of the files of a board, and the lines of
// its fabrication notes and drill table.

#include "pcbplot.h"
#include "pcbsrc.h"
#include "util.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SAME 1e-9 // Sizes closer than this are one, in mm.
enum {
	NAME_LEN = 300, // Room for the name of a file.
	NOTE_WIDTH = 72 // The last column of a note.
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

// The name of copper layer l of b as the files of name name it, into s.
static void layer_label(const struct pcb *b, const char *name, size_t l,
			char *s, size_t len)
{
	if (!name) {
		(void)snprintf(s, len, "%s", pcb_layer_name(b, (int)l));
	} else if (l == 0) {
		(void)snprintf(s, len, "F_Cu");
	} else if (l + 1 == b->nlayer) {
		(void)snprintf(s, len, "B_Cu");
	} else {
		(void)snprintf(s, len, "In%zu_Cu", l);
	}
}

// The copper layers of b, into *s.
static void note_layers(const struct pcb *b, const char *name, char **s)
{
	char label[NAME_LEN];

	add(s, NULL, "%zu copper layers (", b->nlayer);
	for (size_t l = 0; l < b->nlayer; l++) {
		layer_label(b, name, l, label, sizeof label);
		add(s, NULL, "%s%s", l ? ", " : "", label);
	}
	add(s, NULL, ")%s", b->nlayer > 2 ? "" : ", no inner layers");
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
			add(s, " and ", "%s mm drill, %s mm pad",
			    mm_text(b->via[i].drill, d, sizeof d),
			    mm_text(b->via[i].dia, p, sizeof p));
		}
	}
	if (!*s) {
		add(s, NULL, "none");
	}
}

// Whether b has an unplated hole.
static int has_npth(const struct pcb *b)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (p->placed && p->fp && p->fp->nnpth) {
			return 1;
		}
	}
	return 0;
}

// The drill files of b, plated and unplated, into *s.
static void note_holes(const struct pcb *b, const char *name, char **s)
{
	char pth[NAME_LEN];
	char npth[NAME_LEN];

	plot_file_name(name, "drill", "PTH", "drl", pth, sizeof pth);
	plot_file_name(name, "npth", "NPTH", "drl", npth, sizeof npth);
	if (has_npth(b)) {
		add(s, NULL, "plated holes in %s; unplated holes in %s", pth,
		    npth);
	} else {
		add(s, NULL, "all holes plated, in %s", pth);
	}
}

// The outline of b, into *s.
static void note_outline(const struct pcb *b, const char *name, char **s)
{
	const double *c = b->board;
	char file[NAME_LEN];
	char w[NAME_LEN];
	char h[NAME_LEN];

	plot_file_name(name, "edge", "Edge_Cuts", "gbr", file, sizeof file);
	add(s, NULL, "%s, %s x %s mm, routed", file,
	    mm_text(c[2] - c[0], w, sizeof w),
	    mm_text(c[3] - c[1], h, sizeof h));
	if (b->ncut) {
		add(s, NULL, ", with %zu cutout%s", b->ncut,
		    b->ncut > 1 ? "s" : "");
	}
}

// The sides of the parts of b to be assembled, surface-mount and
// through-hole, into *s.
static void note_assembly(const struct pcb *b, char **s)
{
	static const char *const side[] = { "", "the top", "the bottom",
					    "both sides" };
	int on[2] = { 0, 0 }; // Of each kind the sides, top 1, bottom 2.

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		int th = 0;

		if (!p->placed || !p->fp || p->dnp || p->nobom ||
		    p->fp->nobom) {
			continue;
		}
		for (size_t k = 0; k < p->fp->npad; k++) {
			th |= p->fp->pad[k].hole;
		}
		on[th != 0] |= p->bottom ? 2 : 1;
	}
	if (on[0]) {
		add(s, "; ", "surface-mount parts on %s", side[on[0]]);
	}
	if (on[1]) {
		add(s, "; ", "through-hole parts on %s", side[on[1]]);
	}
	if (!*s) {
		add(s, NULL, "no parts");
	}
}

// The title record of the netlist of b of the key, NULL for none.
static const char *title_of(const struct pcb *b, const char *key)
{
	for (size_t i = 0; i < b->ntitle; i++) {
		if (!strcmp(b->title[2 * i], key)) {
			return b->title[(2 * i) + 1];
		}
	}
	return NULL;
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

// The lines of key, its text t wrapped, into ls.
static void note_line(struct lines *ls, const char *key, const char *t)
{
	char *s = NULL;
	int first = 1;

	add(&s, NULL, "%-*s", PLOT_NOTE_KEY, key);
	while (*t) {
		size_t n = strcspn(t, " ");

		if (!first && strlen(s) + 1 + n > NOTE_WIDTH) {
			PUSH(ls->s, ls->n, ls->cap, s);
			s = NULL;
			add(&s, NULL, "%*s", PLOT_NOTE_KEY, "");
		} else if (!first) {
			add(&s, NULL, " ");
		}
		add(&s, NULL, "%.*s", (int)n, t);
		first = 0;
		t += n;
		t += strspn(t, " ");
	}
	PUSH(ls->s, ls->n, ls->cap, s);
}

// A row of the drill table: a finished size, whether plated, and the
// holes, of vias and of parts.
struct hole_row {
	double d;
	int plated;
	size_t vias, parts;
};

// Counts a hole of size d, plated or not, of a via or not, into *r.
static void count(struct hole_row **r, size_t *n, double d, int plated, int via)
{
	size_t k = 0;

	while (k < *n &&
	       ((*r)[k].plated != plated || fabs((*r)[k].d - d) > SAME)) {
		k++;
	}
	if (k == *n) {
		*r = pcb_grow(*r, *n, sizeof **r);
		(*r)[k].d = d;
		(*r)[k].plated = plated;
		(*n)++;
	}
	if (via) {
		(*r)[k].vias++;
	} else {
		(*r)[k].parts++;
	}
}

static int by_size(const void *lhs, const void *rhs)
{
	const struct hole_row *a = lhs;
	const struct hole_row *b = rhs;

	if (fabs(a->d - b->d) > SAME) {
		return a->d < b->d ? -1 : 1;
	}
	return b->plated - a->plated;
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
	struct hole_row *r = NULL;
	size_t n = 0;

	for (size_t i = 0; i < b->nvia; i++) {
		count(&r, &n, b->via[i].drill, 1, 1);
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			struct pcb_spot s;

			pcb_spot(b, p, k, &s);
			if (s.layer < 0) {
				count(&r, &n, s.drill, 1, 0);
			}
		}
		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_disk c;

			pcb_npth_at(p, k, &c);
			count(&r, &n, 2 * c.r, 0, 0);
		}
	}
	qsort(r, n, sizeof *r, by_size);
	put(ls, "%s", "");
	put(ls, "%-*s%-8s%6s  %s", PLOT_NOTE_KEY, "Drill (mm)", "Plating",
	    "Count", "Holes of");
	for (size_t k = 0; k < n; k++) {
		char d[NAME_LEN];

		put(ls, "%-*s%-8s%6zu  %s", PLOT_NOTE_KEY,
		    drill_text(r[k].d, d, sizeof d),
		    r[k].plated ? "PTH" : "NPTH", r[k].vias + r[k].parts,
		    of[(r[k].vias ? 2 : 0) + (r[k].parts ? 1 : 0)]);
	}
	if (!n) {
		put(ls, "%s", "no holes");
	}
	free(r);
}

char **plot_fab_lines(const struct pcb *b, const char *name, size_t *n)
{
	const char *title = title_of(b, "Board");
	struct lines ls = { NULL, 0, 0 };

	title = title ? title : title_of(b, "Title");
	put(&ls, "%s%s%s%s -- fabrication notes", title ? title : "",
	    title && b->rev ? ", " : "", b->rev ? "Rev " : "",
	    b->rev ? b->rev : "");
	put(&ls, "%s", "");
	for (size_t k = 0; k < FAB_KEYS; k++) {
		char *s = NULL;

		if (k == FAB_LAYERS) {
			note_layers(b, name, &s);
		} else if (k == FAB_VIAS) {
			note_vias(b, &s);
		} else if (k == FAB_HOLES) {
			note_holes(b, name, &s);
		} else if (k == FAB_OUTLINE) {
			note_outline(b, name, &s);
		} else if (k == FAB_ASSEMBLY) {
			note_assembly(b, &s);
		}
		if (b->fab[k]) {
			add(&s, "; ", "%s", b->fab[k]);
		}
		if (s) {
			note_line(&ls, pcb_fab_key[k], s);
		}
		free(s);
	}
	drill_table(b, &ls);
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
