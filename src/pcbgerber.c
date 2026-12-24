// SPDX-License-Identifier: GPL-3.0-only
// pcbgerber.c -- Write the Gerber and drill files of a board
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: pcbgerber [-L LIB]... [-n NAME] -o DIR board.pcb
//
// Reads the source (pcb(5)), its netlist and footprints, and writes
// into DIR one RS-274X file for each copper layer, named
// after the layer (top.gbr, in1.gbr, ..., bottom.gbr), the outline
// (edge.gbr), the solder mask and paste of each side (topmask.gbr,
// toppaste.gbr, bottommask.gbr, bottompaste.gbr), the silkscreen of
// each side (topsilk, bottomsilk)
// and the Excellon drill file of the vias and plated holes (drill.drl),
// and of the unplated holes (npth.drl, if the board has any), in mm with
// six decimals, all seen from the top; what each layer draws is pcbplot's.  Each pad
// carries the name of its part (TO.C, the name from the schematic) and
// each object its net (TO.N), so a viewer can name what is under the
// mouse.  With -n NAME the files are named as KiCad names them for a
// board NAME (NAME-F_Cu.gbr, NAME-In1_Cu.gbr, NAME-Edge_Cuts.gbr,
// NAME-PTH.drl, NAME-NPTH.drl, ...), as fabricators' importers expect;
// an empty NAME leaves it and its dash off (F_Cu.gbr, PTH.drl).
// It also writes the fabrication drawing (fab.gbr, or NAME-Fab.gbr;
// pcb_plot_fab): the outline, a symbol at each hole, and beside it
// the fabrication notes and the drill table.

#include "pcbplot.h"
#include "pcbsrc.h"
#include "version.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// A drill file's maker, as a Gerber's X2 attribute in a comment.
#define DRILL_STAMP \
	"; #@! TF.GenerationSoftware,PliEDA,pcbgerber," PLIEDA_VERSION

#define UNITS 1e6 // The units of a coordinate in a mm: format 4.6.
#define SAME 1e-9 // Sizes closer than this are one, in mm.
#define OUTLINE_W 0.05 // The width a line of width 0 is drawn, in mm.
#define ROOT_HALF 0.70710678118654752440 // The cosine of 45 degrees.
enum {
	D_FIRST = 10, // The number of the first aperture.
	TOOLS_MAX = 64, // The most drill sizes.
	NAME_LEN = 300 // Room for the name of a file.
};

// An aperture: its shape (0 a circle, 1 a rectangle), size and the
// radius of its corners (0, square), and whether it is turned 45
// degrees counterclockwise (plot_flash).
struct ap {
	int shape;
	double w, h, r;
	int diag;
};

// KiCad's macro of a rectangle with round corners: $1 their radius, $2
// to $9 the x and y of their centers, about the box.
static const char round_rect[] =
	"%AMRoundRect*\n"
	"0 Rectangle with rounded corners*\n"
	"0 $1 Rounding radius*\n"
	"0 $2 $3 $4 $5 $6 $7 $8 $9 X,Y pos of 4 corners*\n"
	"0 Add a 4 corners polygon primitive as pad body*\n"
	"4,1,4,$2,$3,$4,$5,$6,$7,$8,$9,$2,$3,0*\n"
	"0 Add four circle primitives for the rounded corners*\n"
	"1,1,$1+$1,$2,$3*\n"
	"1,1,$1+$1,$4,$5*\n"
	"1,1,$1+$1,$6,$7*\n"
	"1,1,$1+$1,$8,$9*\n"
	"0 Add four rect primitives between the rounded corners*\n"
	"20,1,$1+$1,$2,$3,$4,$5,0*\n"
	"20,1,$1+$1,$4,$5,$6,$7,0*\n"
	"20,1,$1+$1,$6,$7,$8,$9,0*\n"
	"20,1,$1+$1,$8,$9,$2,$3,0*%\n";

// A macro of a rectangle turned, by its corners: $1 to $8 their x and
// y, about the box.
static const char turned_rect[] =
	"%AMTurnedRect*\n"
	"0 Rectangle by its corners*\n"
	"0 $1 $2 $3 $4 $5 $6 $7 $8 X,Y pos of 4 corners*\n"
	"4,1,4,$1,$2,$3,$4,$5,$6,$7,$8,$1,$2,0*%\n";

// The Gerbers under way: of the board b, into the directory dir; the
// apertures of the file out, whether it has the macro round_rect, and
// whether object attributes are set.
struct gerber_out {
	const struct pcb *b;
	const char *dir;
	const char *name; // Of -n: KiCad's names, or NULL.
	struct ap *aps;
	size_t naps;
	FILE *out;
	int rounds, turns, attrs;
};

// The drill sizes of a board.
// The tools of a drill file: each a size, and whether of vias.
struct tools {
	double size[TOOLS_MAX];
	int via[TOOLS_MAX];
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
		{ "bottomsilk", "B_Silkscreen" }, { "fab", "Fab" },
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
	plot_file_name(g->name, ours, kind, ext, file, len);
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
	g->rounds = 0;
	g->turns = 0;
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
		if (g->aps[i].shape == a.shape && g->aps[i].diag == a.diag &&
		    fabs(g->aps[i].w - a.w) < SAME &&
		    fabs(g->aps[i].h - a.h) < SAME &&
		    fabs(g->aps[i].r - a.r) < SAME) {
			break;
		}
	}
	if (i == g->naps) {
		double x = (a.w / 2) - a.r;
		double y = (a.h / 2) - a.r;

		g->aps = pcb_grow(g->aps, g->naps, sizeof *g->aps);
		g->aps[g->naps++] = a;
		if (a.shape && !a.diag && a.r > 0 && !g->rounds) {
			(void)fputs(round_rect, g->out);
			g->rounds = 1;
		}
		if (a.shape && a.diag) {
			// The corners, x y turned 45 degrees: (x - y, x + y)
			// by the cosine of 45.
			const double k[8] = { -x, -y, x, -y, x, y, -x, y };
			double c[8];

			for (int j = 0; j < 4; j++) {
				c[2 * j] =
					ROOT_HALF * (k[2 * j] - k[(2 * j) + 1]);
				c[(2 * j) + 1] =
					ROOT_HALF * (k[2 * j] + k[(2 * j) + 1]);
			}
			if (a.r > 0 && !g->rounds) {
				(void)fputs(round_rect, g->out);
				g->rounds = 1;
			}
			if (!(a.r > 0) && !g->turns) {
				(void)fputs(turned_rect, g->out);
				g->turns = 1;
			}
			if (a.r > 0) {
				(void)fprintf(g->out,
					      "%%ADD%zuRoundRect,%.6fX%.6fX%.6f"
					      "X%.6fX%.6fX%.6fX%.6fX%.6fX%.6f*"
					      "%%\n",
					      i + D_FIRST, a.r, c[0], c[1],
					      c[2], c[3], c[4], c[5], c[6],
					      c[7]);
			} else {
				(void)fprintf(
					g->out,
					"%%ADD%zuTurnedRect,%.6fX%.6fX%.6f"
					"X%.6fX%.6fX%.6fX%.6fX%.6f*%%\n",
					i + D_FIRST, c[0], c[1], c[2], c[3],
					c[4], c[5], c[6], c[7]);
			}
		} else if (a.shape && a.r > 0) {
			(void)fprintf(g->out,
				      "%%ADD%zuRoundRect,%.6fX%.6fX%.6fX%.6f"
				      "X%.6fX%.6fX%.6fX%.6fX%.6f*%%\n",
				      i + D_FIRST, a.r, -x, -y, x, -y, x, y, -x,
				      y);
		} else if (a.shape) {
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
	struct ap a = { f.rect, f.w, f.rect ? f.h : 0, f.rect ? f.r : 0,
			f.rect && f.diag };

	aperture(g, a);
	(void)fprintf(g->out, "X%ldY%ldD03*\n", mm(f.x), mm(f.y));
}

// A line of width 0, an outline, is drawn OUTLINE_W wide.
static void g_line(void *ctx, double w, const double *xy, size_t n)
{
	struct gerber_out *g = ctx;
	struct ap a = { 0, w > 0 ? w : OUTLINE_W, 0, 0, 0 };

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

// Adds drill size d, of vias or not, to t, if new and there is room.
static void add_size(struct tools *t, double d, int via)
{
	size_t k = 0;

	while (k < t->n && (t->via[k] != via || fabs(t->size[k] - d) > SAME)) {
		k++;
	}
	if (k == t->n && t->n < TOOLS_MAX) {
		t->size[t->n] = d;
		t->via[t->n++] = via;
	}
}

// The drill sizes of b: of the vias, then of the plated holes of each
// placed part, a footprint's vias (pcb_pad_via) of vias.
static void drill_sizes(const struct pcb *b, struct tools *t)
{
	t->n = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		add_size(t, b->via[i].drill, 1);
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			if (p->fp->pad[k].hole) {
				add_size(t, p->fp->pad[k].drill,
					 pcb_pad_via(p, k));
			}
		}
	}
}

// The holes of b of drill size d, of vias or not, into f.
static void drill_holes(FILE *f, const struct pcb *b, double d, int via)
{
	for (size_t i = 0; via && i < b->nvia; i++) {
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
			if (s.layer < 0 && fabs(s.drill - d) < SAME &&
			    pcb_pad_via(&b->part[q], k) == via) {
				(void)fprintf(f, "X%.3fY%.3f\n", s.x, s.y);
			}
		}
	}
}

// The Excellon file of the plated holes: a tool for each size of vias
// and each of parts' holes, its function an X2 attribute before it,
// then its holes.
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
		(void)fprintf(f,
			      "; #@! TA.AperFunction,Plated,PTH,%s\n"
			      "T%zuC%.3f\n",
			      t.via[k] ? "ViaDrill" : "ComponentDrill", k + 1,
			      t.size[k]);
	}
	(void)fprintf(f, "%%\nG90\nG05\n");
	for (size_t k = 0; k < t.n; k++) {
		(void)fprintf(f, "T%zu\n", k + 1);
		drill_holes(f, g->b, t.size[k], t.via[k]);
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
				add_size(t, 2 * c.r, 0);
			} else if (fabs((2 * c.r) - d) < SAME) {
				(void)fprintf(f, "X%.3fY%.3f\n", c.x, c.y);
			}
		}
	}
}

// The Excellon file of the unplated holes, if the board has any: a tool
// for each size, its function an X2 attribute before it, then its
// holes.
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
		(void)fprintf(f,
			      "; #@! TA.AperFunction,NonPlated,NPTH,"
			      "ComponentDrill\nT%zuC%.3f\n",
			      k + 1, t.size[k]);
	}
	(void)fprintf(f, "%%\nG90\nG05\n");
	for (size_t k = 0; k < t.n; k++) {
		(void)fprintf(f, "T%zu\n", k + 1);
		npth_holes(f, g->b, &t, t.size[k]);
	}
	(void)fprintf(f, "T0\nM30\n");
	close_out(g, f);
}

static const struct pcb_plot gerber = { g_begin,  g_end,   g_part, g_net,
					polarity, g_flash, g_line, g_region,
					NULL,	  NULL,	   NULL,   NULL,
					NULL };

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pcbgerber [-L LIB]... [-n NAME] -o DIR board.pcb";
	struct pcb b;
	struct gerber_out g = { &b, NULL, NULL, NULL, 0, NULL, 0, 0, 0 };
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
	pcb_plot_fab(&b, &gerber, &g);
	free(g.aps);
	i = b.failed;
	pcb_free(&b);
	return i;
}
