// SPDX-License-Identifier: GPL-3.0-only
// pcbgerber.c -- Write the Gerber and drill files of a board
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbgerber [-L LIB]... [-n NAME] -o DIR board.pcb
//
// Reads the source (pcb(5)), its netlist and footprints, and writes
// into DIR one RS-274X file for each copper layer, named
// after the layer (top.gbr, in1.gbr, ..., bottom.gbr), the outline
// (edge.gbr), the solder mask and paste of each side (topmask.gbr,
// toppaste.gbr, bottommask.gbr, bottompaste.gbr), the courtyards and
// silkscreen of each side (topcourt, bottomcourt, topsilk, bottomsilk)
// and the Excellon drill file of the vias and plated holes (drill.drl),
// and of the unplated holes (npth.drl, if the board has any), in mm with
// six decimals, all seen from the top; what each layer draws is pcbplot's.  Each pad
// carries the name of its part (TO.C, the name from the schematic) and
// each object its net (TO.N), so a viewer can name what is under the
// mouse.  With -n NAME the files are named as KiCad names them for a
// board NAME (NAME-F_Cu.gbr, NAME-In1_Cu.gbr, NAME-Edge_Cuts.gbr,
// NAME-PTH.drl, NAME-NPTH.drl, ...), as fabricators' importers expect;
// an empty NAME leaves it and its dash off (F_Cu.gbr, PTH.drl).
// It also writes the fabrication notes, fab_notes.txt: a title line
// of the board and its revision, then a line of each key of pcb(5)'s
// fab statement that has a text, the key, then the text wrapped, the
// facts the board knows first, the fab statement's text after them.

#include "pcbplot.h"
#include "pcbsrc.h"
#include "util.h"
#include "version.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// A drill file's maker, as a Gerber's X2 attribute in a comment.
#define DRILL_STAMP \
	"; #@! TF.GenerationSoftware,PliEDA,pcbgerber," PLIEDA_VERSION

#define UNITS 1e6 // The units of a coordinate in a mm: format 4.6.
#define SAME 1e-9 // Sizes closer than this are one, in mm.
#define OUTLINE_W 0.05 // The width a line of width 0 is drawn, in mm.
enum {
	D_FIRST = 10, // The number of the first aperture.
	TOOLS_MAX = 64, // The most drill sizes.
	NAME_LEN = 300, // Room for the name of a file.
	NOTE_KEY = 15, // The column of the text of a note,
	NOTE_WIDTH = 72 // and its last.
};

// An aperture: its shape (0 a circle, 1 a rectangle) and size.
struct ap {
	int shape;
	double w, h;
};

// The Gerbers under way: of the board b, into the directory dir; the
// apertures of the file out, and whether object attributes are set.
struct gerber_out {
	const struct pcb *b;
	const char *dir;
	const char *name; // Of -n: KiCad's names, or NULL.
	struct ap *aps;
	size_t naps;
	FILE *out;
	int attrs;
};

// The drill sizes of a board.
struct tools {
	double size[TOOLS_MAX];
	size_t n;
};

static FILE *open_out(const struct gerber_out *g, const char *name)
{
	size_t room = strlen(g->dir) + strlen(name) + 2;
	char *p = pcb_alloc(room);
	FILE *f = NULL;

	(void)snprintf(p, room, "%s/%s", g->dir, name);
	f = fopen(p, "w");
	if (!f) {
		pcb_die("%s: cannot write", p);
	}
	free(p);
	return f;
}

// Closes the file f of g, or dies if it was not all written.
static void close_out(const struct gerber_out *g, FILE *f)
{
	int failed = ferror(f);

	if (fclose(f) || failed) {
		pcb_die("%s: cannot write", g->dir);
	}
}

// KiCad's layer name of the plot file f, as F_Cu or In2_Cu, into s.
static void kicad_layer(struct plot_file f, char *s, size_t len)
{
	static const char *const ours[][2] = {
		{ "edge", "Edge_Cuts" },	  { "topmask", "F_Mask" },
		{ "bottommask", "B_Mask" },	  { "toppaste", "F_Paste" },
		{ "bottompaste", "B_Paste" },	  { "topsilk", "F_Silkscreen" },
		{ "bottomsilk", "B_Silkscreen" }, { "topcourt", "F_Courtyard" },
		{ "bottomcourt", "B_Courtyard" },
	};
	int l = 0;
	char pos[4] = "";

	if (sscanf(f.function, "Copper,L%d,%3s", &l, pos) == 2) {
		if (!strcmp(pos, "Top")) {
			(void)snprintf(s, len, "F_Cu");
		} else if (!strcmp(pos, "Bot")) {
			(void)snprintf(s, len, "B_Cu");
		} else {
			(void)snprintf(s, len, "In%d_Cu", l - 1);
		}
		return;
	}
	for (size_t i = 0; i < sizeof ours / sizeof ours[0]; i++) {
		if (!strcmp(f.name, ours[i][0])) {
			(void)snprintf(s, len, "%s", ours[i][1]);
			return;
		}
	}
	(void)snprintf(s, len, "%s", f.name);
}

// The name of the file of g: ours, of the extension ext, or with -n
// KiCad's, NAME-KIND.ext.
static void file_name(const struct gerber_out *g, const char *ours,
		      const char *kind, const char *ext, char *file, size_t len)
{
	int n = !g->name ? snprintf(file, len, "%s.%s", ours, ext) :
		*g->name ? snprintf(file, len, "%s-%s.%s", g->name, kind, ext) :
			   snprintf(file, len, "%s.%s", kind, ext);

	if (n < 0 || (size_t)n >= len) {
		pcb_die("%s: the name of a file is too long", ours);
	}
}

static void g_begin(void *ctx, struct plot_file f)
{
	struct gerber_out *g = ctx;
	char file[NAME_LEN];
	char kind[NAME_LEN];

	kicad_layer(f, kind, sizeof kind);
	file_name(g, f.name, kind, "gbr", file, sizeof file);
	g->out = open_out(g, file);
	free(g->aps);
	g->aps = NULL;
	g->naps = 0;
	(void)fprintf(g->out,
		      "%%TF.GenerationSoftware,PliEDA,pcbgerber,"
		      "%s*%%\n",
		      PLIEDA_VERSION);
	(void)fprintf(g->out, "%%TF.FileFunction,%s*%%\n", f.function);
	(void)fprintf(g->out, "%%FSLAX46Y46*%%\n%%MOMM*%%\n%%LPD*%%\nG01*\n");
	g->attrs = 0;
}

static void g_end(void *ctx)
{
	struct gerber_out *g = ctx;

	(void)fprintf(g->out, "M02*\n");
	close_out(g, g->out);
}

static long mm(double v)
{
	return lround(v * UNITS);
}

// Selects the aperture a, defining it the first time.
static void aperture(struct gerber_out *g, struct ap a)
{
	size_t i = 0;

	for (i = 0; g->aps && i < g->naps; i++) {
		if (g->aps[i].shape == a.shape &&
		    fabs(g->aps[i].w - a.w) < SAME &&
		    fabs(g->aps[i].h - a.h) < SAME) {
			break;
		}
	}
	if (i == g->naps) {
		g->aps = pcb_grow(g->aps, g->naps, sizeof *g->aps);
		g->aps[g->naps++] = a;
		if (a.shape) {
			(void)fprintf(g->out, "%%ADD%zuR,%.6fX%.6f*%%\n",
				      i + D_FIRST, a.w, a.h);
		} else {
			(void)fprintf(g->out, "%%ADD%zuC,%.6f*%%\n",
				      i + D_FIRST, a.w);
		}
	}
	(void)fprintf(g->out, "D%zu*\n", i + D_FIRST);
}

static void polarity(void *ctx, int dark)
{
	struct gerber_out *g = ctx;

	(void)fprintf(g->out, "%%LP%c*%%\n", dark ? 'D' : 'C');
}

static void g_attr(struct gerber_out *g, const char *key, const char *value)
{
	if (value) {
		(void)fprintf(g->out, "%%TO.%s,%s*%%\n", key, value);
		g->attrs = 1;
	} else if (g->attrs) {
		(void)fprintf(g->out, "%%TD*%%\n");
		g->attrs = 0;
	}
}

static void g_part(void *ctx, const char *name)
{
	g_attr(ctx, "C", name);
}

static void g_net(void *ctx, const char *name)
{
	g_attr(ctx, "N", name);
}

static void g_flash(void *ctx, struct plot_flash f)
{
	struct gerber_out *g = ctx;
	struct ap a = { f.rect, f.w, f.rect ? f.h : 0 };

	aperture(g, a);
	(void)fprintf(g->out, "X%ldY%ldD03*\n", mm(f.x), mm(f.y));
}

// A line of width 0, an outline, is drawn OUTLINE_W wide.
static void g_line(void *ctx, double w, const double *xy, size_t n)
{
	struct gerber_out *g = ctx;
	struct ap a = { 0, w > 0 ? w : OUTLINE_W, 0 };

	aperture(g, a);
	(void)fprintf(g->out, "X%ldY%ldD02*\n", mm(xy[0]), mm(xy[1]));
	for (size_t j = 1; j < n; j++) {
		(void)fprintf(g->out, "X%ldY%ldD01*\n", mm(xy[2 * j]),
			      mm(xy[(2 * j) + 1]));
	}
}

static void g_region(void *ctx, const double *xy, size_t n)
{
	struct gerber_out *g = ctx;

	(void)fprintf(g->out, "G36*\nX%ldY%ldD02*\n", mm(xy[0]), mm(xy[1]));
	for (size_t j = 1; j < n; j++) {
		(void)fprintf(g->out, "X%ldY%ldD01*\n", mm(xy[2 * j]),
			      mm(xy[(2 * j) + 1]));
	}
	(void)fprintf(g->out, "G37*\n");
}

// Adds drill size d to t, if new and there is room.
static void add_size(struct tools *t, double d)
{
	size_t k = 0;

	while (k < t->n && fabs(t->size[k] - d) > SAME) {
		k++;
	}
	if (k == t->n && t->n < TOOLS_MAX) {
		t->size[t->n++] = d;
	}
}

// The drill sizes of b: of the vias, then of the plated holes of each
// placed part.
static void drill_sizes(const struct pcb *b, struct tools *t)
{
	t->n = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		add_size(t, b->via[i].drill);
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		size_t nd = 0;

		for (size_t k = 0;
		     p->placed && k < p->fp->npad && nd < TOOLS_MAX; k++) {
			if (p->fp->pad[k].hole) {
				add_size(t, p->fp->pad[k].drill);
				nd++;
			}
		}
	}
}

// The holes of b of drill size d, into f.
static void drill_holes(FILE *f, const struct pcb *b, double d)
{
	for (size_t i = 0; i < b->nvia; i++) {
		if (fabs(b->via[i].drill - d) < SAME) {
			(void)fprintf(f, "X%.3fY%.3f\n", b->via[i].x,
				      b->via[i].y);
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			struct pcb_spot s;

			pcb_spot(b, &b->part[q], k, &s);
			if (s.layer < 0 && fabs(s.drill - d) < SAME) {
				(void)fprintf(f, "X%.3fY%.3f\n", s.x, s.y);
			}
		}
	}
}

// The Excellon file: a tool for each size, then its holes.
static void drill(const struct gerber_out *g)
{
	char file[NAME_LEN];
	FILE *f = NULL;
	struct tools t;

	file_name(g, "drill", "PTH", "drl", file, sizeof file);
	f = open_out(g, file);

	drill_sizes(g->b, &t);
	(void)fprintf(f, "M48\n%s\nMETRIC,TZ\n", DRILL_STAMP);
	for (size_t k = 0; k < t.n; k++) {
		(void)fprintf(f, "T%zuC%.3f\n", k + 1, t.size[k]);
	}
	(void)fprintf(f, "%%\nG90\nG05\n");
	for (size_t k = 0; k < t.n; k++) {
		(void)fprintf(f, "T%zu\n", k + 1);
		drill_holes(f, g->b, t.size[k]);
	}
	(void)fprintf(f, "T0\nM30\n");
	close_out(g, f);
}

// The unplated holes of b, as placed, into t, and of drill size d into
// f (NULL: sizes only).
static void npth_holes(FILE *f, const struct pcb *b, struct tools *t, double d)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_disk c;

			pcb_npth_at(p, k, &c);
			if (!f) {
				add_size(t, 2 * c.r);
			} else if (fabs((2 * c.r) - d) < SAME) {
				(void)fprintf(f, "X%.3fY%.3f\n", c.x, c.y);
			}
		}
	}
}

// The Excellon file of the unplated holes, if the board has any: a tool
// for each size, then its holes.
static void npth_drill(const struct gerber_out *g)
{
	char file[NAME_LEN];
	FILE *f = NULL;
	struct tools t;

	t.n = 0;
	npth_holes(NULL, g->b, &t, 0);
	if (!t.n) {
		return;
	}
	file_name(g, "npth", "NPTH", "drl", file, sizeof file);
	f = open_out(g, file);
	(void)fprintf(f, "M48\n%s\nMETRIC,TZ\n", DRILL_STAMP);
	for (size_t k = 0; k < t.n; k++) {
		(void)fprintf(f, "T%zuC%.3f\n", k + 1, t.size[k]);
	}
	(void)fprintf(f, "%%\nG90\nG05\n");
	for (size_t k = 0; k < t.n; k++) {
		(void)fprintf(f, "T%zu\n", k + 1);
		npth_holes(f, g->b, &t, t.size[k]);
	}
	(void)fprintf(f, "T0\nM30\n");
	close_out(g, f);
}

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
		pcb_die("fab_notes.txt: a bad text");
	}
	*s = xrealloc(*s, len + (size_t)n + 1);
	va_start(ap, fmt);
	(void)vsnprintf(*s + len, (size_t)n + 1, fmt, ap);
	va_end(ap);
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

// The name of copper layer l as the files name it, into s.
static void layer_label(const struct gerber_out *g, size_t l, char *s,
			size_t len)
{
	if (!g->name) {
		(void)snprintf(s, len, "%s", pcb_layer_name(g->b, (int)l));
	} else if (l == 0) {
		(void)snprintf(s, len, "F_Cu");
	} else if (l + 1 == g->b->nlayer) {
		(void)snprintf(s, len, "B_Cu");
	} else {
		(void)snprintf(s, len, "In%zu_Cu", l);
	}
}

// The copper layers of g's board, into *s.
static void note_layers(const struct gerber_out *g, char **s)
{
	char name[NAME_LEN];

	add(s, NULL, "%zu copper layers (", g->b->nlayer);
	for (size_t l = 0; l < g->b->nlayer; l++) {
		layer_label(g, l, name, sizeof name);
		add(s, NULL, "%s%s", l ? ", " : "", name);
	}
	add(s, NULL, ")%s", g->b->nlayer > 2 ? "" : ", no inner layers");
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

// The drill files of g's board, plated and unplated, into *s.
static void note_holes(const struct gerber_out *g, char **s)
{
	char pth[NAME_LEN];
	char npth[NAME_LEN];
	struct tools t;

	t.n = 0;
	npth_holes(NULL, g->b, &t, 0);
	file_name(g, "drill", "PTH", "drl", pth, sizeof pth);
	file_name(g, "npth", "NPTH", "drl", npth, sizeof npth);
	if (t.n) {
		add(s, NULL, "plated holes in %s; unplated holes in %s", pth,
		    npth);
	} else {
		add(s, NULL, "all holes plated, in %s", pth);
	}
}

// The outline of g's board, into *s.
static void note_outline(const struct gerber_out *g, char **s)
{
	const double *c = g->b->board;
	char file[NAME_LEN];
	char w[NAME_LEN];
	char h[NAME_LEN];

	file_name(g, "edge", "Edge_Cuts", "gbr", file, sizeof file);
	add(s, NULL, "%s, %s x %s mm, routed", file,
	    mm_text(c[2] - c[0], w, sizeof w),
	    mm_text(c[3] - c[1], h, sizeof h));
	if (g->b->ncut) {
		add(s, NULL, ", with %zu cutout%s", g->b->ncut,
		    g->b->ncut > 1 ? "s" : "");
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

// Writes the line of key, its text t wrapped, into f.
static void note_line(FILE *f, const char *key, const char *t)
{
	int col = fprintf(f, "%-*s", NOTE_KEY, key);
	int first = 1;

	while (*t) {
		size_t n = strcspn(t, " ");

		if (!first && col + 1 + (int)n > NOTE_WIDTH) {
			col = fprintf(f, "\n%*s", NOTE_KEY, "") - 1;
		} else if (!first) {
			col += fprintf(f, " ");
		}
		col += fprintf(f, "%.*s", (int)n, t);
		first = 0;
		t += n;
		t += strspn(t, " ");
	}
	(void)fprintf(f, "\n");
}

// The fabrication notes, fab_notes.txt.
static void notes(const struct gerber_out *g)
{
	const struct pcb *b = g->b;
	const char *title = title_of(b, "Board");
	FILE *f = open_out(g, "fab_notes.txt");

	title = title ? title : title_of(b, "Title");
	(void)fprintf(f, "%s%s%s%s -- fabrication notes\n\n",
		      title ? title : "", title && b->rev ? ", " : "",
		      b->rev ? "Rev " : "", b->rev ? b->rev : "");
	for (size_t k = 0; k < FAB_KEYS; k++) {
		char *s = NULL;

		if (k == FAB_LAYERS) {
			note_layers(g, &s);
		} else if (k == FAB_VIAS) {
			note_vias(b, &s);
		} else if (k == FAB_HOLES) {
			note_holes(g, &s);
		} else if (k == FAB_OUTLINE) {
			note_outline(g, &s);
		} else if (k == FAB_ASSEMBLY) {
			note_assembly(b, &s);
		}
		if (b->fab[k]) {
			add(&s, "; ", "%s", b->fab[k]);
		}
		if (s) {
			note_line(f, pcb_fab_key[k], s);
		}
		free(s);
	}
	close_out(g, f);
}

static const struct pcb_plot gerber = { g_begin,  g_end,   g_part, g_net,
					polarity, g_flash, g_line, g_region,
					NULL,	  NULL,	   NULL };

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pcbgerber [-L LIB]... [-n NAME] -o DIR board.pcb";
	struct pcb b;
	struct gerber_out g = { &b, NULL, NULL, NULL, 0, NULL, 0 };
	int i = 1;

	memset(&b, 0, sizeof b);
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&b, argv[++i]);
		} else if (!strcmp(argv[i], "-o") && i + 1 < argc) {
			g.dir = argv[++i];
		} else if (!strcmp(argv[i], "-n") && i + 1 < argc) {
			g.name = argv[++i];
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1 || !g.dir) {
		pcb_die("%s", usage);
	}
	pcb_read(&b, argv[i]);
	pcb_plot(&b, &gerber, &g);
	drill(&g);
	npth_drill(&g);
	notes(&g);
	free(g.aps);
	i = b.failed;
	pcb_free(&b);
	return i;
}
