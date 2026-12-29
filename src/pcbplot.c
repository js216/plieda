// SPDX-License-Identifier: GPL-3.0-only
// pcbplot.c -- What each layer of a board draws, for pcbgerber and pcbvec
// Copyright (c) 2026 Stanford Research Systems, Inc.

// See pcbplot.h.

#include "pcbplot.h"
#include "pcbcopper.h"
#include "pcbsheet.h"
#include "pcbsrc.h"
#include "stroke.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define FAB_H 2.5 // The capital height of the fabrication drawing, mm,
#define FAB_PITCH 1.6 // its lines' pitch and its gap right of the board,
#define FAB_GAP 4.0 // by the capital height.
#define FAB_SYM 1.0 // The least size of a hole's symbol, mm,
#define FAB_SYM_W 0.1 // and its strokes' width, on paper.
// The capital height of what is drawn at a sheet's size in mm of the
// paper, its capitals PCB_DIM_PT high there.
#define FAB_PAPER_H (PCB_DIM_PT / PCB_MM_PT)
#define FAB_DIM 3.0 // A dimension line's distance from the board, the
#define FAB_DIM_GAP 0.5 // gap of its extension lines from the board,
// their overshoot past it and its value's gap above it, by the capital
// height; its arrowheads as long as the capital height,
#define FAB_ARROW_W (1.0 / 3) // as wide as this of their length.
// A dimension line's most distance, of the board's depth across it.
#define FAB_DIM_DEPTH (1.0 / 3)
#define WEB_SLACK 1e-6 // What rule maskweb lets go of rounding, in mm.
#define EDGE_SLACK 1e-6 // Ink this little past the outline is on it, mm.
enum {
	RECT_PTS = 5, // The points of the outline of a rectangle, closed.
	END_PTS = 32, // The corners of the polygon round a round end.
	HULL_PTS = 4 * END_PTS, // Room for the corners of two openings.
	FN_LEN = 300, // Room for the function of a copper layer.
	PIN_LEN = 1200 // Room for a pin, REF.PIN.
};

// The strokes of the symbols of the drill table, each a bit of a
// symbol's mask.
enum {
	SYM_X = 1,
	SYM_PLUS = 2,
	SYM_CIRCLE = 4,
	SYM_SQUARE = 8,
	SYM_DIAMOND = 16,
	SYM_TRIANGLE = 32,
	SYM_ALL = 63, // The masks there are, all but 0.
	SYM_RING_PTS = 33 // The points of a circle, closed.
};

// A plot under way: of the board b, by the primitives p with ctx.
struct plotter {
	const struct pcb *b;
	const struct pcb_plot *p;
	void *ctx;
	struct pcb_area *pour; // The pours as filled, pcb_pours.
};

// A layer of the pads of one side: its file, whether each pad grows
// on each side by its mask (fp_pad) or not at all, whether it takes
// only pads of its side and only those that take paste, and whether
// its side is the bottom.
struct pad_layer {
	struct plot_file f;
	int grow;
	int smd_only;
	int bottom;
};

static const struct pad_layer top_mask = { { "topmask", "Soldermask,Top" },
					   1,
					   0,
					   0 };
static const struct pad_layer top_paste = { { "toppaste", "Paste,Top" },
					    0,
					    1,
					    0 };
static const struct pad_layer bottom_mask = { { "bottommask",
						"Soldermask,Bot" },
					      1,
					      0,
					      1 };
static const struct pad_layer bottom_paste = { { "bottompaste", "Paste,Bot" },
					       0,
					       1,
					       1 };

// Flashes pad s, grown by g on each side; an oval (pcb_spot_oval) is
// a round line between the centers of its ends.
static void pad(const struct plotter *pl, const struct pcb_spot *s, double g)
{
	double c = pcb_spot_corner(s);
	struct plot_flash f = { s->shape != PAD_CIRCLE,
				s->x,
				s->y,
				s->w + (2 * g),
				s->h + (2 * g),
				c > 0 ? fmax(c + g, 0) : 0,
				s->diag };
	double xy[4];
	double r = 0;

	if (s->shape == PAD_OVAL) {
		(void)pcb_spot_oval(s, xy, &r);
		pl->p->line(pl->ctx, 2 * (r + g), xy, 2);
		return;
	}
	pl->p->flash(pl->ctx, f);
}

// Flashes a circle of diameter d at the via v.
static void via_disk(const struct plotter *pl, const struct pcb_via *v,
		     double d)
{
	struct plot_flash f = { 0, v->x, v->y, d, 0, 0, 0 };

	pl->p->flash(pl->ctx, f);
}

static void track(const struct plotter *pl, const struct pcb_track *t, double w)
{
	pl->p->line(pl->ctx, w, t->xy, t->n);
}

enum {
	ARC = 16, // The chords of a quarter of a round corner,
	// and the points of the outline of a rectangle so rounded, closed.
	ROUND_PTS = (4 * (ARC + 1)) + 1
};

// The outline of the rectangle c with its corners rounded to radius r,
// the arcs as short chords (within 0.005 mm for 1 mm), as ROUND_PTS
// points, closed, into xy.
static void round_rect_xy(const double c[4], double r, double xy[2 * ROUND_PTS])
{
	const double cx[4] = { c[2] - r, c[2] - r, c[0] + r, c[0] + r };
	const double cy[4] = { c[1] + r, c[3] - r, c[3] - r, c[1] + r };
	size_t n = 0;

	for (int k = 0; k < 4; k++) {
		for (int i = 0; i <= ARC; i++) {
			double a = (k - 1 + ((double)i / ARC)) * PI / 2;

			xy[n++] = cx[k] + (r * cos(a));
			xy[n++] = cy[k] + (r * sin(a));
		}
	}
	xy[n++] = xy[0];
	xy[n] = xy[1];
}

static void round_rect(const struct plotter *pl, double w, const double c[4],
		       double r)
{
	double xy[2 * ROUND_PTS];

	round_rect_xy(c, r, xy);
	pl->p->line(pl->ctx, w, xy, ROUND_PTS);
}

// The outline of the box c, x0 y0 x1 y1, as a closed polygon into xy.
static void box_outline(const double c[4], double xy[2 * RECT_PTS])
{
	const double pts[2 * RECT_PTS] = { c[0], c[1], c[2], c[1], c[2],
					   c[3], c[0], c[3], c[0], c[1] };

	memcpy(xy, pts, sizeof(pts));
}

static void rect(const struct plotter *pl, double w, const double c[4])
{
	double xy[2 * RECT_PTS];

	box_outline(c, xy);
	pl->p->line(pl->ctx, w, xy, RECT_PTS);
}

// The outline of the circle c, x y r, as CIRCLE_CHORDS chords (off it
// by 0.0011 mm at a radius of 8.25 mm).
static void circle(const struct plotter *pl, double w, const double c[3])
{
	enum { CIRCLE_CHORDS = 192 };
	double xy[2 * (CIRCLE_CHORDS + 1)];

	for (int i = 0; i <= CIRCLE_CHORDS; i++) {
		double a = 2 * PI * (i % CIRCLE_CHORDS) / CIRCLE_CHORDS;

		xy[2 * i] = c[0] + (c[2] * cos(a));
		xy[(2 * i) + 1] = c[1] + (c[2] * sin(a));
	}
	pl->p->line(pl->ctx, w, xy, CIRCLE_CHORDS + 1);
}

// The position of copper layer l in the terms of Gerber X2.
static const char *copper_pos(const struct pcb *b, int l)
{
	if (l == 0) {
		return "Top";
	}
	return l == (int)b->nlayer - 1 ? "Bot" : "Inr";
}

// A piece of copper of a pour of a layer: its net's name, the set of the
// net's pieces it is of, its first ring (its outline) and how many
// outlines of other pieces it lies inside.
struct pour_piece {
	const char *net;
	const struct pg_set *set;
	size_t ring;
	size_t depth;
};

static int by_depth(const void *a, const void *c)
{
	const struct pour_piece *x = a;
	const struct pour_piece *y = c;

	if (x->depth != y->depth) {
		return (x->depth > y->depth) - (x->depth < y->depth);
	}
	if (x->set != y->set) {
		return (x->set > y->set) - (x->set < y->set);
	}
	return (x->ring > y->ring) - (x->ring < y->ring);
}

// Draws ring g, closed, as a region.
static void ring(const struct plotter *pl, const struct pg_ring *g)
{
	double *xy = pg_ring_xy(g);

	pl->p->region(pl->ctx, xy, g->n + 1);
	free(xy);
}

// Draws the npc pieces pc, those that lie in the holes of others after
// them: each its outline dark and its holes clear, under its net; for
// dark 0 its outline clear and its holes dark.  Leaves the polarity
// dark, or clear for dark 0.
static void pieces(const struct plotter *pl, struct pour_piece *pc, size_t npc,
		   int dark)
{
	for (size_t i = 0; i < npc; i++) {
		const struct pg_pt *at = &pc[i].set->r[pc[i].ring].p[0];

		for (size_t j = 0; j < npc; j++) {
			pc[i].depth += j != i &&
				       pg_in_ring(&pc[j].set->r[pc[j].ring],
						  (double)at->x * PG_UNIT,
						  (double)at->y * PG_UNIT);
		}
	}
	if (npc) {
		qsort(pc, npc, sizeof *pc, by_depth);
	}
	for (size_t i = 0; i < npc; i++) {
		const struct pg_set *s = pc[i].set;
		size_t h = pc[i].ring + 1;

		pl->p->net(pl->ctx, pc[i].net);
		ring(pl, &s->r[pc[i].ring]);
		if (h < s->n && s->r[h].hole) {
			pl->p->dark(pl->ctx, !dark);
			for (; h < s->n && s->r[h].hole; h++) {
				ring(pl, &s->r[h]);
			}
		}
		pl->p->net(pl->ctx, NULL);
		pl->p->dark(pl->ctx, dark);
	}
}

// The pours and planes on layer l but the whole planes, as filled
// (pcb_pours): of each net the pieces kept of all of them, one copper,
// each piece its outline dark and its holes clear, under its net; the
// pieces that lie in the holes of others after them, so no hole clears
// copper of another piece.
static void pours(const struct plotter *pl, int l)
{
	const struct pcb *b = pl->b;
	struct pg_set *net = pcb_alloc((b->npour + 1) * sizeof *net);
	const char **name = pcb_alloc((b->npour + 1) * sizeof *name);
	struct pour_piece *pc = NULL;
	size_t nnet = 0;
	size_t npc = 0;

	for (size_t i = 0; i < b->npour; i++) {
		const struct pcb_pour *r = &b->pour[i];
		struct pg_set all = { NULL, 0, 0 };
		struct pg_set none = { NULL, 0, 0 };
		int seen = r->layer != l || !pl->pour[i].cut.n ||
			   r->plane == PCB_WHOLE;

		// Each net once, at its first pour of the layer.
		for (size_t j = 0; !seen && j < i; j++) {
			seen = b->pour[j].layer == l && pl->pour[j].cut.n &&
			       b->pour[j].plane != PCB_WHOLE &&
			       b->pour[j].net == r->net;
		}
		if (seen) {
			continue;
		}
		for (size_t j = i; j < b->npour; j++) {
			const struct pcb_area *a = &pl->pour[j];

			for (size_t k = 0;
			     b->pour[j].layer == l &&
			     b->pour[j].plane != PCB_WHOLE &&
			     b->pour[j].net == r->net && k < a->cut.n;
			     k++) {
				struct pg_set one = { &a->cut.r[k], 1, 0 };

				if (a->kept[a->cut.r[k].piece]) {
					pg_add(&all, &one);
				}
			}
		}
		name[nnet] = b->net[r->net].name;
		net[nnet++] = pg_op(&all, &none, PG_UNION);
		pg_free(&all);
	}
	for (size_t k = 0; k < nnet; k++) {
		pc = pcb_grow(pc, npc + net[k].npiece, sizeof *pc);
		for (size_t i = 0; i < net[k].n; i++) {
			if (!net[k].r[i].hole) {
				pc[npc++] = (struct pour_piece){ name[k],
								 &net[k], i,
								 0 };
			}
		}
	}
	pieces(pl, pc, npc, 1);
	for (size_t k = 0; k < nnet; k++) {
		pg_free(&net[k]);
	}
	free(net);
	free((void *)name);
	free(pc);
}

// Whether the box c, grown by g, comes into the box t of a whole plane.
static int in_plane(const double t[4], const double c[4], double g)
{
	return c[0] - g < t[2] && c[2] + g > t[0] && c[1] - g < t[3] &&
	       c[3] + g > t[1];
}

// Clears the clean set s, of net: each piece under its net, its
// outline clear and its holes dark again (pieces), so that no hole
// clears what a ring round it keeps.  Leaves the polarity clear, under
// net.
static void clear_pieces(const struct plotter *pl, const struct pg_set *s,
			 const char *net)
{
	struct pour_piece *pc = pcb_alloc((s->npiece + 1) * sizeof *pc);
	size_t npc = 0;

	for (size_t i = 0; i < s->n; i++) {
		if (!s->r[i].hole) {
			pc[npc++] = (struct pour_piece){ net, s, i, 0 };
		}
	}
	pieces(pl, pc, npc, 0);
	free(pc);
	pl->p->net(pl->ctx, net);
}

// Clears the clean set s of a plane of net, drawing under it: of no
// hole each ring as a region, else as clear_pieces.
static void clear_set(const struct plotter *pl, const struct pg_set *s,
		      const char *net)
{
	for (size_t i = 0; i < s->n; i++) {
		if (s->r[i].hole) {
			clear_pieces(pl, s, net);
			return;
		}
	}
	for (size_t i = 0; i < s->n; i++) {
		ring(pl, &s->r[i]);
	}
}

// Clears the plane r of box t round the pads of other nets on its
// layer, by the clearance, rule padgap at least, and round a plated
// hole by its rule (pcb_pad_hole_rule), and the thermal relief of each
// pad it joins by spokes.
static void plane_pads(const struct plotter *pl, const struct pcb_pour *r,
		       const double t[4])
{
	const struct pcb *b = pl->b;

	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			struct pcb_spot s;
			int n = pcb_net_of(b, q, k);
			double g = fmax(pcb_pour_gap(b, r, n), b->padgap);
			double c[4];

			pcb_spot(b, &b->part[q], k, &s);
			pcb_spot_box(&s, c);
			if (pcb_spoked(b, r, q, k) &&
			    in_plane(t, c, b->thermalgap)) {
				struct pg_set rl = pcb_relief(
					b, &pl->pour[r - b->pour], q, k);

				clear_set(pl, &rl, b->net[r->net].name);
				pg_free(&rl);
				continue;
			}
			if ((s.layer == r->layer || s.layer < 0) &&
			    n != r->net && in_plane(t, c, g)) {
				pad(pl, &s, g);
				double hg =
					pcb_pad_hole_rule(b, &b->part[q], k);

				if (s.layer < 0 &&
				    (s.drill / 2) + hg >
					    (fmin(s.w, s.h) / 2) + g) {
					struct plot_flash f = {
						0, s.x, s.y, s.drill + (2 * hg),
						0, 0,	0
					};

					pl->p->flash(pl->ctx, f);
				}
			}
		}
	}
}

// Clears the plane r of box t round the unplated holes by rule
// viaholegap, the vias of other nets by the clearance (their drills by
// rule viaholegap) and the tracks of its layer of other nets by the clearance.
static void plane_holes(const struct plotter *pl, const struct pcb_pour *r,
			const double t[4])
{
	const struct pcb *b = pl->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
			struct pcb_disk d;
			double c[4];

			pcb_npth_at(p, k, &d);
			c[0] = c[2] = d.x;
			c[1] = c[3] = d.y;
			if (in_plane(t, c, d.r + b->viaholegap)) {
				struct plot_flash f = {
					0, d.x, d.y, 2 * (d.r + b->viaholegap),
					0, 0,	0
				};

				pl->p->flash(pl->ctx, f);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double c[4] = { v->x, v->y, v->x, v->y };
		double vd = fmax(v->dia + (2 * pcb_pour_gap(b, r, v->net)),
				 v->drill + (2 * b->viaholegap));

		if (v->net != r->net && in_plane(t, c, vd / 2)) {
			via_disk(pl, v, vd);
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *k = &b->track_[i];
		double g = pcb_pour_gap(b, r, k->net) + (k->w / 2);
		int in = 0;

		for (size_t j = 1; !in && k->layer == r->layer &&
				   k->net != r->net && j < k->n;
		     j++) {
			const double *e = &k->xy[(2 * j) - 2];
			const double c[4] = { fmin(e[0], e[2]),
					      fmin(e[1], e[3]),
					      fmax(e[0], e[2]),
					      fmax(e[1], e[3]) };

			in = in_plane(t, c, g);
		}
		if (in) {
			track(pl, k, k->w + (2 * pcb_pour_gap(b, r, k->net)));
		}
	}
}

// The copper a whole plane draws, taken as a set as it is drawn (cap_
// primitives): set, what is drawn so far; of the polarity dark, what is
// drawn since it last changed: the regions and square boxes in shapes,
// and of each radius rad[i] in grow[i] what is to be grown by it, the
// cores of the disks, round boxes and strokes.
struct capture {
	struct pg_set set, shapes;
	struct pg_set *grow;
	double *rad;
	size_t ngrow;
	int dark;
};

// The least half width of a core, in mm: a core of none has no area.
#define CORE (2 * PG_UNIT)
// How much farther than PG_CHORD from its fill a whole plane must be
// drawn to be cleared there, in mm, for rounding (plane_far).
#define FAR_SLACK 1e-3

static void cap_name(void *ctx, const char *name)
{
	(void)ctx;
	(void)name;
}

// Takes what is drawn since the polarity last changed into the set.
static void cap_flush(struct capture *c)
{
	struct pg_set all = c->shapes;
	struct pg_set none = { NULL, 0, 0 };
	struct pg_set u;
	struct pg_set s;

	for (size_t i = 0; i < c->ngrow; i++) {
		struct pg_set g = pg_grow(&c->grow[i], c->rad[i]);

		pg_add(&all, &g);
		pg_free(&g);
		pg_free(&c->grow[i]);
	}
	c->ngrow = 0;
	c->shapes = none;
	if (!all.n) {
		pg_free(&all);
		return;
	}
	u = pg_op(&all, &none, PG_UNION);
	s = pg_op(&c->set, &u, c->dark ? PG_UNION : PG_DIFF);
	pg_free(&all);
	pg_free(&u);
	pg_free(&c->set);
	c->set = s;
}

static void cap_dark(void *ctx, int dark)
{
	struct capture *c = ctx;

	if (dark != c->dark) {
		cap_flush(c);
		c->dark = dark;
	}
}

// Takes the polygon of the n points xy, grown by r, into c.
static void cap_grown(struct capture *c, const double *xy, size_t n, double r)
{
	size_t i = 0;

	if (!(r > 0)) {
		pg_poly(&c->shapes, xy, n);
		return;
	}
	while (i < c->ngrow && c->rad[i] != r) {
		i++;
	}
	if (i == c->ngrow) {
		c->grow = pcb_grow(c->grow, c->ngrow, sizeof *c->grow);
		c->rad = pcb_grow(c->rad, c->ngrow, sizeof *c->rad);
		c->rad[c->ngrow++] = r;
	}
	pg_poly(&c->grow[i], xy, n);
}

static void cap_flash(void *ctx, struct plot_flash f)
{
	struct capture *c = ctx;
	double r = f.rect ? fmin(f.r, fmin(f.w, f.h) / 2) : f.w / 2;
	double hw = f.rect ? fmax((f.w / 2) - r, CORE) : CORE;
	double hh = f.rect ? fmax((f.h / 2) - r, CORE) : CORE;
	const double box[4] = { f.x - hw, f.y - hh, f.x + hw, f.y + hh };
	double k[8];

	pcb_box_corners(box, f.rect && f.diag, k);
	cap_grown(c, k, 4, r);
}

// A stroke: each segment a stadium, the core about it CORE wide.
static void cap_line(void *ctx, double w, const double *xy, size_t n)
{
	struct capture *c = ctx;

	for (size_t i = 0; i < n; i++) {
		const double *e = &xy[2 * (i ? i - 1 : 0)];
		double dx = xy[2 * i] - e[0];
		double dy = xy[(2 * i) + 1] - e[1];
		double len = hypot(dx, dy);
		double ux = len > 0 ? dx / len * CORE : CORE;
		double uy = len > 0 ? dy / len * CORE : 0;
		const double k[8] = {
			e[0] - ux + uy,	     e[1] - uy - ux,
			xy[2 * i] + ux + uy, xy[(2 * i) + 1] + uy - ux,
			xy[2 * i] + ux - uy, xy[(2 * i) + 1] + uy + ux,
			e[0] - ux - uy,	     e[1] - uy + ux
		};

		if (i || n == 1) {
			cap_grown(c, k, 4, w / 2);
		}
	}
}

static void cap_region(void *ctx, const double *xy, size_t n)
{
	struct capture *c = ctx;

	pg_poly(&c->shapes, xy, n);
}

static const struct pcb_plot capture_plot = {
	NULL,	    NULL, cap_name, cap_name, cap_dark, cap_flash, cap_line,
	cap_region, NULL, NULL,	    NULL,     NULL,	NULL
};

static void plane_dark(const struct plotter *pl, const struct pcb_pour *r,
		       const double t[4]);
// What of the whole plane r of box t, as its cuts draw it (plane_dark,
// plane_pads, plane_holes, true arcs where the fill has chords outside
// them), lies farther than PG_CHORD from its copper as filled and from
// what opening it took off (pcb_area off): copper the fill has none
// of, as where two cuts round arcs nearly meet and their chords
// overlap, so that no opening by fillwidth takes it off.
static struct pg_set plane_far(const struct plotter *pl,
			       const struct pcb_pour *r, const double t[4])
{
	const struct pcb_area *a = &pl->pour[r - pl->b->pour];
	struct capture c = { { NULL, 0, 0 }, { NULL, 0, 0 }, NULL, NULL, 0, 1 };
	struct plotter cp = *pl;
	struct pg_set near;
	struct pg_set off;
	struct pg_set far;
	struct pg_set wide;

	cp.p = &capture_plot;
	cp.ctx = &c;
	plane_dark(&cp, r, t);
	plane_pads(&cp, r, t);
	plane_holes(&cp, r, t);
	cap_flush(&c);
	free(c.grow);
	free(c.rad);
	near = pg_grow(&a->cut, PG_CHORD + FAR_SLACK);
	off = pg_grow(&a->off, PG_CHORD + FAR_SLACK);
	pg_add(&near, &off);
	far = pg_op(&c.set, &near, PG_DIFF);
	pg_free(&near);
	pg_free(&off);
	pg_free(&c.set);
	if (!far.n) {
		return far;
	}
	// Grown, so that none is left between it and PG_CHORD from the
	// fill, nor between it and the arcs of the cuts as a writer draws
	// them in chords inside them; it stays FAR_SLACK off the fill.
	wide = pg_grow(&far, PG_CHORD);
	pg_free(&far);
	return wide;
}

// Clears the whole plane r where opening it by rule
// fillwidth took its copper off and where it drops pieces (pcb_pours),
// and as far as a chord stands off its arc round that, so that none is
// left between the arcs drawn and the chords it was cut by, and where
// it is drawn far from its fill (far, plane_far), but not what it
// keeps.
static void plane_off(const struct plotter *pl, const struct pcb_pour *r,
		      const struct pg_set *far)
{
	const struct pcb_area *a = &pl->pour[r - pl->b->pour];
	struct pg_set keep = { NULL, 0, 0 };
	struct pg_set grown;
	struct pg_set clear;

	if (!a->off.n && !far->n) {
		return;
	}
	for (size_t i = 0; i < a->cut.n; i++) {
		struct pg_set one = { &a->cut.r[i], 1, 0 };

		if (a->kept[a->cut.r[i].piece]) {
			pg_add(&keep, &one);
		}
	}
	// Where it is cleared far from its fill, as far as that is
	// measured from what the opening took off.
	grown = pg_grow(&a->off, PG_CHORD + (far->n ? 2 * FAR_SLACK : 0));
	if (far->n) {
		struct pg_set none = { NULL, 0, 0 };
		struct pg_set both = { NULL, 0, 0 };

		pg_add(&both, &grown);
		pg_add(&both, far);
		pg_free(&grown);
		grown = pg_op(&both, &none, PG_UNION);
		pg_free(&both);
	}
	clear = pg_op(&grown, &keep, PG_DIFF);
	pg_free(&keep);
	clear_pieces(pl, &clear, pl->b->net[r->net].name);
	pg_free(&clear);
	pg_free(&grown);
}

// The whole plane r of box t, of its net: t dark, then cleared round
// the cutouts by the rule edge and by the rule areas forbidding pours
// on its layer, within the plane (a cutout off the edge clears nothing
// past it), each piece of that its outline clear and its holes dark
// again, so that what a ring of them closes round stays.
static void plane_dark(const struct plotter *pl, const struct pcb_pour *r,
		       const double t[4])
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	const double in = b->edge;
	struct pg_set less = { NULL, 0, 0 };
	struct pg_set plane = { NULL, 0, 0 };
	struct pg_set clear;
	struct pcb_rulearea *a = NULL;
	size_t na = 0;
	double xy[2 * RECT_PTS];

	p->net(pl->ctx, b->net[r->net].name);
	box_outline(t, xy);
	p->region(pl->ctx, xy, RECT_PTS);
	p->dark(pl->ctx, 0);
	for (size_t k = 0; k < b->ncut; k++) {
		const double *u = b->cut[k];
		double cr = b->cutr[k];
		const double box[4] = { u[0] + cr, u[1] + cr, u[2] - cr,
					u[3] - cr };

		pg_box(&less, box, cr + in);
	}
	a = pcb_ruleareas(b, &na);
	for (size_t i = 0; i < na; i++) {
		if ((a[i].forbid & PCB_KEEP_POURS) &&
		    (a[i].layer < 0 || a[i].layer == r->layer)) {
			pg_poly(&less, a[i].xy, a[i].n);
		}
	}
	pcb_free_ruleareas(a, na);
	pg_box(&plane, t, 0);
	clear = pg_op(&less, &plane, PG_COMMON);
	clear_set(pl, &clear, b->net[r->net].name);
	pg_free(&clear);
	pg_free(&plane);
	pg_free(&less);
}

// The whole plane r, of its net: the board rule edge in, dark and
// cleared round the cutouts and rule areas (plane_dark); then where it
// drops pieces, opening it took copper off or it would be drawn far
// from its fill (plane_off, plane_far), and round what is not of its
// net (pcb_pours).
static void whole_plane(const struct plotter *pl, const struct pcb_pour *r)
{
	const struct pcb *b = pl->b;
	const double in = b->edge;
	const double t[4] = { b->board[0] + in, b->board[1] + in,
			      b->board[2] - in, b->board[3] - in };
	struct pg_set far;

	if (!(t[2] > t[0] && t[3] > t[1])) {
		return;
	}
	far = plane_far(pl, r, t);
	plane_dark(pl, r, t);
	plane_off(pl, r, &far);
	pg_free(&far);
	plane_pads(pl, r, t);
	plane_holes(pl, r, t);
	pl->p->net(pl->ctx, NULL);
	pl->p->dark(pl->ctx, 1);
}

// Names pad k of part p at s, for a writer that names pins.
static void pad_pin(const struct plotter *pl, const struct pcb_part *p,
		    size_t k, const struct pcb_spot *s)
{
	char pin[PIN_LEN];
	int len = snprintf(pin, sizeof pin, "%s.%s", pcb_ref(p),
			   p->fp->pad[k].name);
	struct plot_pin at = { pin, s->x, s->y };

	if (len < 0 || (size_t)len >= sizeof pin) {
		pcb_die("%s: the name of a pin is too long", pcb_ref(p));
	}
	pl->p->pin(pl->ctx, at);
}

// The pads of layer l, each with its part and net.
static void layer_pads(const struct plotter *pl, int l)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_spot s;
			int n = pcb_net_of(b, q, k);

			pcb_spot(b, pt, k, &s);
			if (s.layer != l && s.layer >= 0) {
				continue;
			}
			p->part(pl->ctx, pt->name);
			p->net(pl->ctx, n >= 0 ? b->net[n].name : NULL);
			pad(pl, &s, 0);
			if (p->pin) {
				pad_pin(pl, pt, k, &s);
			}
			p->net(pl->ctx, NULL);
			p->part(pl->ctx, NULL);
		}
	}
}

// The copper of layer l: its whole planes, its pours and other planes,
// then the pads, tracks and vias.
static void copper(const struct plotter *pl, int l)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	char fn[FN_LEN];

	(void)snprintf(fn, sizeof fn, "Copper,L%d,%s", l + 1, copper_pos(b, l));
	p->begin(pl->ctx, (struct plot_file){ pcb_layer_name(b, l), fn });
	for (size_t i = 0; i < b->npour; i++) {
		if (b->pour[i].layer == l && b->pour[i].plane == PCB_WHOLE) {
			whole_plane(pl, &b->pour[i]);
		}
	}
	pours(pl, l);
	layer_pads(pl, l);
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->layer == l) {
			p->net(pl->ctx, b->net[t->net].name);
			track(pl, t, t->w);
			p->net(pl->ctx, NULL);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		p->net(pl->ctx, b->net[v->net].name);
		via_disk(pl, v, v->dia);
		p->net(pl->ctx, NULL);
	}
	p->end(pl->ctx);
}

// The corners of opening o into xy from n, its box or, round, the
// polygon of END_PTS corners round each end, or of a box with round
// corners a quarter of it round each corner; the new count.
static size_t opening_pts(const struct pcb_item *o, double *xy, size_t n)
{
	if (o->rect && o->diag) {
		// As square, then turned about its middle.
		const double k[4] = { o->ax, o->ay, o->bx, o->by };
		struct pcb_item u = *o;
		size_t m = 0;

		u.diag = 0;
		m = opening_pts(&u, xy, n);
		for (size_t i = n; i < m; i++) {
			struct pcb_pt p =
				pcb_returned(k, xy[2 * i], xy[(2 * i) + 1]);

			xy[2 * i] = p.x;
			xy[(2 * i) + 1] = p.y;
		}
		return m;
	}
	if (o->rect && o->r > 0) {
		double r = o->r / cos(PI / END_PTS);

		for (int e = 0; e < 4; e++) {
			for (int i = 0; i <= END_PTS / 4; i++) {
				double a = 2 * PI *
					   (i + ((2 + e) * END_PTS / 4)) /
					   END_PTS;

				xy[2 * n] =
					(e % 3 ? o->bx : o->ax) + (r * cos(a));
				xy[(2 * n) + 1] =
					(e < 2 ? o->ay : o->by) + (r * sin(a));
				n++;
			}
		}
		return n;
	}
	if (o->rect) {
		const double c[8] = { o->ax, o->ay, o->bx, o->ay,
				      o->bx, o->by, o->ax, o->by };

		memcpy(xy + (2 * n), c, sizeof c);
		return n + 4;
	}
	for (int e = 0; e < 2; e++) {
		double r = o->r / cos(PI / END_PTS);

		for (int i = 0; i < END_PTS; i++) {
			double a = 2 * PI * i / END_PTS;

			xy[2 * n] = (e ? o->bx : o->ax) + (r * cos(a));
			xy[(2 * n) + 1] = (e ? o->by : o->ay) + (r * sin(a));
			n++;
		}
	}
	return n;
}

static int by_xy(const void *a, const void *c)
{
	const double *p = a;
	const double *q = c;

	if (p[0] != q[0]) {
		return p[0] < q[0] ? -1 : 1;
	}
	return (p[1] > q[1]) - (p[1] < q[1]);
}

static double turn(const double *o, const double *a, const double *c)
{
	return ((a[0] - o[0]) * (c[1] - o[1])) -
	       ((a[1] - o[1]) * (c[0] - o[0]));
}

// The mask over the webs of part q (its footprint's maskbridge) on the
// side bottom: of each two of its openings of two pins nearer than
// rule maskweb, the convex hull of both, a region.
static void bridges(const struct plotter *pl, size_t q, int bottom)
{
	const struct pcb *b = pl->b;
	const struct pcb_part *pt = &b->part[q];
	double box[4];

	for (size_t k = 0; k < pt->fp->npad; k++) {
		struct pcb_end e = { q, k };
		struct pcb_item x = pcb_pad_item(b, q, k);
		struct pcb_item ox;

		if (!pcb_opening(b, e, bottom, box)) {
			continue;
		}
		ox = pcb_opening_item(b, &x);
		pcb_item_box(&ox);
		for (size_t j = k + 1; j < pt->fp->npad; j++) {
			struct pcb_end f = { q, j };
			struct pcb_item y = pcb_pad_item(b, q, j);
			struct pcb_item oy;
			double pts[2 * HULL_PTS];
			double h[2 * (HULL_PTS + 1)];
			double at[2];
			size_t n = 0;
			size_t m = 0;

			if (!strcmp(pt->fp->pad[k].name, pt->fp->pad[j].name) ||
			    !pcb_opening(b, f, bottom, box)) {
				continue;
			}
			oy = pcb_opening_item(b, &y);
			pcb_item_box(&oy);
			if (pcb_gap(&ox, &oy, at) >= b->maskweb - WEB_SLACK) {
				continue;
			}
			n = opening_pts(&oy, pts, opening_pts(&ox, pts, 0));
			qsort(pts, n, 2 * sizeof(double), by_xy);
			// Andrew's monotone chain: the lower hull, then the
			// upper, counterclockwise.
			for (size_t i = 0; i < n; i++) {
				while (m >= 2 && turn(h + (2 * (m - 2)),
						      h + (2 * (m - 1)),
						      pts + (2 * i)) <= 0) {
					m--;
				}
				memcpy(h + (2 * m++), pts + (2 * i),
				       2 * sizeof(double));
			}
			for (size_t i = n - 1, lo = m + 1; i-- > 0;) {
				while (m >= lo && turn(h + (2 * (m - 2)),
						       h + (2 * (m - 1)),
						       pts + (2 * i)) <= 0) {
					m--;
				}
				memcpy(h + (2 * m++), pts + (2 * i),
				       2 * sizeof(double));
			}
			pl->p->region(pl->ctx, h, m);
		}
	}
}

// The solder mask or paste of one side, of layer t: the pads of its
// side, where they stand on the board seen from the top (a part on the
// bottom is mirrored by its place, pcb_spot), and for the mask the
// holes, an unplated hole's opening as wide as its drill, and the webs
// a footprint's maskbridge lets go (bridges).
static void side_pads(const struct plotter *pl, const struct pad_layer *t)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;

	p->begin(pl->ctx, t->f);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_spot s;

			pcb_spot(b, pt, k, &s);
			if (((s.layer >= 0 && (s.layer != 0) == t->bottom) ||
			     (s.layer < 0 && !t->smd_only)) &&
			    !(t->smd_only && pt->fp->pad[k].nopaste) &&
			    !(t->grow && pt->fp->pad[k].tent)) {
				p->part(pl->ctx, pt->name);
				pad(pl, &s, t->grow ? pt->fp->pad[k].mask : 0);
				p->part(pl->ctx, NULL);
			}
		}
		if (t->grow && pt->placed && pt->fp && pt->fp->maskbridge) {
			p->part(pl->ctx, pt->name);
			bridges(pl, q, t->bottom);
			p->part(pl->ctx, NULL);
		}
		for (size_t k = 0;
		     !t->smd_only && pt->placed && pt->fp && k < pt->fp->nnpth;
		     k++) {
			struct pcb_disk d;

			pcb_npth_at(pt, k, &d);
			p->part(pl->ctx, pt->name);
			p->flash(pl->ctx,
				 (struct plot_flash){ 0, d.x, d.y, 2 * d.r, 0,
						      0, 0 });
			p->part(pl->ctx, NULL);
		}
	}
	p->end(pl->ctx);
}

// The outlines of the courtyards of one side, a drawing only: no maker
// needs them, but a viewer shows what keeps the parts apart.
static void courtyards(const struct plotter *pl, int bottom)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	struct plot_file f = { bottom ? "bottomcourt" : "topcourt",
			       bottom ? "Other,Courtyard,Bot" :
					"Other,Courtyard,Top" };

	p->begin(pl->ctx, f);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		if (pt->placed && pt->bottom == bottom) {
			p->part(pl->ctx, pt->name);
			for (size_t i = 0; i < pcb_ncourt(pt); i++) {
				struct fp_court c = pcb_court_piece(pt, i);

				if (c.round) {
					circle(pl, 0, c.v);
				} else if (c.diag) {
					double xy[2 * RECT_PTS];

					pcb_box_corners(c.v, 1, xy);
					xy[8] = xy[0];
					xy[9] = xy[1];
					p->line(pl->ctx, 0, xy, RECT_PTS);
				} else {
					rect(pl, 0, c.v);
				}
			}
			p->part(pl->ctx, NULL);
		}
	}
	p->end(pl->ctx);
}

// The designator of part q as a text, where its first stroke stands,
// once (said), for a writer of texts.
static void ref_text(const struct plotter *pl, const struct pcb_strokes *ss,
		     size_t q, char *said)
{
	double box[4];

	if (said[q] || !pcb_ref_box(ss, q, box)) {
		return;
	}
	said[q] = 1;
	for (size_t i = 0; i < ss->nt; i++) {
		if (ss->t[i].part == q) {
			pl->p->text(pl->ctx, &ss->t[i], box);
		}
	}
}

// The filled polygons of the silkscreen of the parts of one side, each
// piece a region of its outline with its holes joined in
// (pcb_fill_outline), so no hole clears what else is drawn.
static void silk_fills(const struct plotter *pl, int bottom)
{
	const struct pcb *b = pl->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t i = 0; pt->placed && pt->fp &&
				   pt->bottom == bottom && i < pt->fp->nfill;
		     i++) {
			struct pg_set s = pcb_fill_set(pt, i);

			pl->p->part(pl->ctx, pt->name);
			for (size_t r = 0; r < s.n; r++) {
				size_t n = 0;
				double *xy = NULL;

				if (s.r[r].hole) {
					continue;
				}
				xy = pcb_fill_outline(&s, r, &n);
				pl->p->region(pl->ctx, xy, n);
				free(xy);
			}
			pl->p->part(pl->ctx, NULL);
			pg_free(&s);
		}
	}
}

// The text statement on the line, NULL if it has none.
static const struct pcb_label *label_of(const struct pcb *b, int line)
{
	for (size_t i = 0; i < b->nlabel; i++) {
		if (b->label[i].line == line) {
			return &b->label[i];
		}
	}
	return NULL;
}

// Grows box c to hold the box (x0, y0, x1, y1) grown by r.
static void grow_box(double c[4], double x0, double y0, double x1, double y1,
		     double r)
{
	c[0] = fmin(c[0], fmin(x0, x1) - r);
	c[1] = fmin(c[1], fmin(y0, y1) - r);
	c[2] = fmax(c[2], fmax(x0, x1) + r);
	c[3] = fmax(c[3], fmax(y0, y1) + r);
}

// Whether the silkscreen of a part overedge on one side, its lines but
// its designator and its fills, of the strokes ss, is off the board;
// the board's box, grown to hold it all, into c.
static int overedge_off(const struct pcb *b, const struct pcb_strokes *ss,
			int bottom, double c[4])
{
	int off = 0;

	memcpy(c, b->board, 4 * sizeof *c);
	for (size_t i = 0; i < ss->n; i++) {
		const struct pcb_stroke *s = &ss->s[i];
		const double e[4] = { s->x0, s->y0, s->x1, s->y1 };

		if (s->bottom != bottom || s->ref || s->part >= b->npart ||
		    !b->part[s->part].overedge) {
			continue;
		}
		grow_box(c, e[0], e[1], e[2], e[3], s->w / 2);
		off = off ||
		      pcb_edge_dist(b, 0, e, s->w / 2, NULL) < -EDGE_SLACK;
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t i = 0; pt->placed && pt->overedge &&
				   pt->bottom == bottom && i < pt->fp->nfill;
		     i++) {
			struct pg_set f = pcb_fill_set(pt, i);

			for (size_t r = 0; r < f.n; r++) {
				double *xy = pg_ring_xy(&f.r[r]);

				for (size_t k = 0; k < f.r[r].n; k++) {
					const double *v = &xy[2 * k];
					const double e[4] = { v[0], v[1], v[0],
							      v[1] };

					grow_box(c, v[0], v[1], v[0], v[1], 0);
					off = off ||
					      pcb_edge_dist(b, 0, e, 0, NULL) <
						      -EDGE_SLACK;
				}
				free(xy);
			}
			pg_free(&f);
		}
	}
	return off;
}

// Clears the silkscreen of one side off the board, past its outline
// and in its cutouts, where the silkscreen of a part overedge reaches
// off it (overedge_off): ink there cannot print.
static void clip_overedge(const struct plotter *pl,
			  const struct pcb_strokes *ss, int bottom)
{
	const struct pcb *b = pl->b;
	const double *o = b->board;
	double c[4];
	struct pg_set cut = { NULL, 0, 0 };

	if (!overedge_off(b, ss, bottom, c)) {
		return;
	}
	c[0] -= 1;
	c[1] -= 1;
	c[2] += 1;
	c[3] += 1;
	const double side[4][4] = { { c[0], c[1], o[0], c[3] },
				    { o[2], c[1], c[2], c[3] },
				    { o[0], c[1], o[2], o[1] },
				    { o[0], o[3], o[2], c[3] } };

	for (int k = 0; k < 4; k++) {
		double xy[2 * RECT_PTS];

		box_outline(side[k], xy);
		pl->p->region(pl->ctx, xy, RECT_PTS);
	}
	for (size_t k = 0; k < b->ncut; k++) {
		const double *u = b->cut[k];
		double cr = b->cutr[k];
		const double in[4] = { u[0] + cr, u[1] + cr, u[2] - cr,
				       u[3] - cr };
		if (cr > 0) {
			pg_box(&cut, in, cr);
		} else {
			double xy[2 * RECT_PTS];

			box_outline(u, xy);
			pl->p->region(pl->ctx, xy, RECT_PTS);
		}
	}
	for (size_t i = 0; i < cut.n; i++) {
		ring(pl, &cut.r[i]);
	}
	pg_free(&cut);
}

// The silkscreen of one side, its lines and its fills, cut rule
// silkgap clear of where the mask opens (round about a round pad) and
// of the unplated holes, and that of a part overedge at the outline
// (clip_overedge).
static void silk(const struct plotter *pl, int bottom)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	struct pcb_strokes ss = pcb_silk(b);
	const struct pcb_stroke *s = ss.s;
	size_t n = ss.n;
	struct plot_file f = { bottom ? "bottomsilk" : "topsilk",
			       bottom ? "Legend,Bot" : "Legend,Top" };
	char *said = pcb_alloc(b->npart + 1); // The designators written.

	p->begin(pl->ctx, f);
	for (size_t i = 0; i < n; i++) {
		// The strokes of a text or silk statement, together, in its
		// bracket.
		int own = s[i].part == b->npart;

		if (s[i].bottom != bottom) {
			continue;
		}
		if (p->source && own &&
		    (i == 0 || s[i - 1].part != s[i].part ||
		     s[i - 1].line != s[i].line)) {
			p->source(pl->ctx, b->file, s[i].line,
				  label_of(b, s[i].line));
		}
		p->part(pl->ctx,
			s[i].part < b->npart ? b->part[s[i].part].name : NULL);
		if (p->text && s[i].ref == 1) {
			ref_text(pl, &ss, s[i].part, said);
		} else {
			const double xy[4] = { s[i].x0, s[i].y0, s[i].x1,
					       s[i].y1 };

			p->line(pl->ctx, s[i].w, xy, 2);
		}
		p->part(pl->ctx, NULL);
		if (p->source && own &&
		    (i + 1 == n || s[i + 1].part != s[i].part ||
		     s[i + 1].line != s[i].line)) {
			p->source(pl->ctx, NULL, 0, NULL);
		}
	}
	silk_fills(pl, bottom);
	p->dark(pl->ctx, 0);
	clip_overedge(pl, &ss, bottom);
	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			double o[4];
			struct pcb_spot sp;
			struct pcb_end at = { q, k };

			if (pcb_opening(b, at, bottom, o)) {
				double g = 2 * b->silkgap;
				struct plot_flash fl = { 1,
							 (o[0] + o[2]) / 2,
							 (o[1] + o[3]) / 2,
							 o[2] - o[0] + g,
							 o[3] - o[1] + g,
							 0,
							 0 };

				pcb_spot(b, &b->part[q], k, &sp);
				if (sp.diag) {
					// Its own size: o is the box round it.
					double m = b->part[q].fp->pad[k].mask;

					fl.w = sp.w + (2 * m) + g;
					fl.h = sp.h + (2 * m) + g;
					fl.diag = 1;
				}
				fl.rect = sp.shape != PAD_CIRCLE;
				if (pcb_spot_corner(&sp) > 0) {
					fl.r = fmax(pcb_spot_corner(&sp) +
							    ((fl.w - sp.w) / 2),
						    0);
				}
				if (sp.shape == PAD_OVAL) {
					sp.x = fl.x;
					sp.y = fl.y;
					sp.w = fl.w;
					sp.h = fl.h;
					pad(pl, &sp, 0);
				} else {
					p->flash(pl->ctx, fl);
				}
			}
		}
		for (size_t k = 0;
		     b->part[q].placed && k < b->part[q].fp->nnpth; k++) {
			struct pcb_disk d;

			pcb_npth_at(&b->part[q], k, &d);
			p->flash(pl->ctx, (struct plot_flash){
						  0, d.x, d.y,
						  (2 * d.r) + (2 * b->silkgap),
						  0, 0, 0 });
		}
	}
	p->dark(pl->ctx, 1);
	free(said);
	pcb_free_silk(&ss);
	p->end(pl->ctx);
}

// Whether the boxes a and b, x0 y0 x1 y1, meet or touch.
static int boxes_touch(const double a[4], const double b[4])
{
	return a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3];
}

// Whether cutout i of b is a hole of its own: wholly inside the board,
// off its edge, and meeting no other cutout.
static int cut_alone(const struct pcb *b, size_t i)
{
	const double *c = b->cut[i];

	if (c[0] <= b->board[0] || c[1] <= b->board[1] || c[2] >= b->board[2] ||
	    c[3] >= b->board[3]) {
		return 0;
	}
	for (size_t j = 0; j < b->ncut; j++) {
		if (j != i && boxes_touch(c, b->cut[j])) {
			return 0;
		}
	}
	return 1;
}

// The profile of the board: the rectangle less the cutouts, each of its
// edges closed.  A cutout alone inside is drawn as it is; the rest are
// taken off the rectangle, merged, so no line is drawn where a cutout
// runs off the board or into another.
static void outline(const struct plotter *pl)
{
	const struct pcb *b = pl->b;
	struct pg_set board = { NULL, 0, 0 };
	struct pg_set cuts = { NULL, 0, 0 };
	struct pg_set left;

	for (size_t i = 0; i < b->ncut; i++) {
		if (!cut_alone(b, i)) {
			double xy[2 * ROUND_PTS];

			round_rect_xy(b->cut[i], b->cutr[i], xy);
			pg_poly(&cuts, xy, ROUND_PTS - 1);
		}
	}
	if (!cuts.n) {
		rect(pl, 0, b->board);
	} else {
		double xy[2 * RECT_PTS];

		box_outline(b->board, xy);
		pg_poly(&board, xy, RECT_PTS - 1);
		left = pg_op(&board, &cuts, PG_DIFF);
		for (size_t k = 0; k < left.n; k++) {
			double *r = pg_ring_xy(&left.r[k]);

			pl->p->line(pl->ctx, 0, r, left.r[k].n + 1);
			free(r);
		}
		pg_free(&left);
		pg_free(&board);
		pg_free(&cuts);
	}
	for (size_t i = 0; i < b->ncut; i++) {
		if (cut_alone(b, i)) {
			round_rect(pl, 0, b->cut[i], b->cutr[i]);
		}
	}
}

// Draws the text t, its left end of baseline at (x, y), of capital
// height FAB_H, reading along the unit vector (ux, uy): as a text, or
// its strokes.
static void fab_text(const struct plotter *pl, const char *t, double x,
		     double y, double ux, double uy)
{
	double *seg = NULL;
	size_t n = stroke_text(t, FAB_H, &seg);
	double box[4] = { x, y, x, y };

	for (size_t i = 0; i < n; i++) {
		double xy[4];

		for (size_t k = 0; k < 2; k++) {
			double sx = seg[(4 * i) + (2 * k)];
			double sy = seg[(4 * i) + (2 * k) + 1];

			xy[2 * k] = x + (sx * ux) - (sy * uy);
			xy[(2 * k) + 1] = y + (sx * uy) + (sy * ux);
		}
		for (int k = 0; k < 4; k++) {
			box[k & 1] = fmin(box[k & 1], xy[k]);
			box[(k & 1) + 2] = fmax(box[(k & 1) + 2], xy[k]);
		}
		if (!pl->p->text) {
			pl->p->line(pl->ctx, STROKE_PEN * FAB_H, xy, 2);
		}
	}
	if (pl->p->text) {
		struct pcb_text tx = { .part = pl->b->npart,
				       .text = t,
				       .size = FAB_H,
				       .x = x,
				       .y = y,
				       .angle = atan2(uy, ux) * 180 / PI,
				       .line = -1 };

		pl->p->text(pl->ctx, &tx, box);
	}
	free(seg);
}

// What follows is drawn at a sheet's size about the point at of the
// board, if the writer marks it; at NULL: no more.
static void sized(const struct plotter *pl, const double *at)
{
	if (pl->p->paper) {
		pl->p->paper(pl->ctx, at ? FAB_H : 0, at);
	}
}

// Draws a line of a dimension from (xy[0], xy[1]) to (xy[2], xy[3]),
// FAB_SYM_W wide on the paper of a sheet at any scale (with the board
// where the writer marks nothing).
static void dim_line(const struct plotter *pl, const double *xy)
{
	if (pl->p->widths) {
		pl->p->widths(pl->ctx, FAB_PAPER_H);
		pl->p->line(pl->ctx, FAB_SYM_W, xy, 2);
		pl->p->widths(pl->ctx, 0);
	} else {
		pl->p->line(pl->ctx, FAB_SYM_W, xy, 2);
	}
}

// Draws the dimension of the side of the board from (x0, y0) to (x1,
// y1), a level or upright line, the board depth deep across it: its
// extension lines out along the unit vector (nx, ny), its dimension
// line FAB_DIM out, or FAB_DIM_DEPTH of depth if that is less (the
// gaps of its extension lines shrunk alike), with an arrowhead at each
// end, and its length over it, centred, reading along the side, up to
// the side's left as one reads; its lines, arrowheads, value and the
// value's gap above it of a sheet's size at any scale.
static void fab_dim(const struct plotter *pl, double x0, double y0, double x1,
		    double y1, double nx, double ny, double depth)
{
	double len = hypot(x1 - x0, y1 - y0);
	double ux = (x1 - x0) / len;
	double uy = (y1 - y0) / len;
	double shrink = fmin(1, FAB_DIM_DEPTH * depth / (FAB_DIM * FAB_H));
	double d = shrink * FAB_DIM * FAB_H;
	double g = shrink * FAB_DIM_GAP * FAB_H;
	double gt = FAB_DIM_GAP * FAB_H; // The value's gap, sized with it.
	double a = FAB_H;
	double w = FAB_ARROW_W * FAB_H / 2;
	double ax = x0 + (d * nx);
	double ay = y0 + (d * ny);
	double ex = x1 + (d * nx);
	double ey = y1 + (d * ny);
	const double dim[4] = { ax, ay, ex, ey };
	const double mid[2] = { (ax + ex) / 2, (ay + ey) / 2 };
	char v[FN_LEN];
	double half = stroke_width(plot_mm_text(len, v, sizeof v), FAB_H) / 2;

	for (int k = 0; k < 2; k++) {
		double px = k ? x1 : x0;
		double py = k ? y1 : y0;
		const double xy[4] = { px + (g * nx), py + (g * ny),
				       px + ((d + g) * nx),
				       py + ((d + g) * ny) };
		double s = k ? -1 : 1; // Into the line from its end.
		double tx = k ? ex : ax;
		double ty = k ? ey : ay;
		double head[8] = { tx,
				   ty,
				   tx + (s * a * ux) + (w * nx),
				   ty + (s * a * uy) + (w * ny),
				   tx + (s * a * ux) - (w * nx),
				   ty + (s * a * uy) - (w * ny),
				   tx,
				   ty };

		dim_line(pl, xy);
		sized(pl, head);
		pl->p->region(pl->ctx, head, 4);
		sized(pl, NULL);
	}
	dim_line(pl, dim);
	sized(pl, mid);
	fab_text(pl, v, mid[0] - (half * ux) - (gt * uy),
		 mid[1] - (half * uy) + (gt * ux), ux, uy);
	sized(pl, NULL);
}

// The mask of the symbol of row k of the drill table: first each
// stroke alone (x, +, diamond, square, circle, triangle), then the
// masks of two strokes, of three, ..., each by its value; past them
// all over again, with *rings small circles inside.
static unsigned sym_mask(size_t k, size_t *rings)
{
	static const unsigned one[] = { SYM_X,	    SYM_PLUS,	SYM_DIAMOND,
					SYM_SQUARE, SYM_CIRCLE, SYM_TRIANGLE };
	size_t i = k % SYM_ALL;

	*rings = k / SYM_ALL;
	if (i < sizeof one / sizeof *one) {
		return one[i];
	}
	i -= sizeof one / sizeof *one;
	for (int bits = 2;; bits++) {
		for (unsigned m = 1; m <= SYM_ALL; m++) {
			int c = 0;

			for (unsigned t = m; t; t >>= 1) {
				c += (int)(t & 1);
			}
			if (c == bits && i-- == 0) {
				return m;
			}
		}
	}
}

// A circle of radius r round (x, y), of strokes of width w.
static void sym_ring(const struct plotter *pl, double x, double y, double r,
		     double w)
{
	double xy[2 * SYM_RING_PTS];

	for (int i = 0; i < SYM_RING_PTS; i++) {
		double a = 2 * PI * i / (SYM_RING_PTS - 1);

		xy[2 * i] = x + (r * cos(a));
		xy[(2 * i) + 1] = y + (r * sin(a));
	}
	pl->p->line(pl->ctx, w, xy, SYM_RING_PTS);
}

// Draws the symbol of row k of the drill table, size s, round (x, y),
// of strokes of width w.
static void fab_symbol(const struct plotter *pl, size_t k, double x, double y,
		       double s, double w)
{
	size_t rings = 0;
	unsigned m = sym_mask(k, &rings);
	double r = s / 2;
	double d = r * 0.7; // The arms of x, and the square, so x fits.

	if (m & SYM_X) {
		double a[4] = { x - d, y - d, x + d, y + d };
		double c[4] = { x - d, y + d, x + d, y - d };

		pl->p->line(pl->ctx, w, a, 2);
		pl->p->line(pl->ctx, w, c, 2);
	}
	if (m & SYM_PLUS) {
		double a[4] = { x - r, y, x + r, y };
		double c[4] = { x, y - r, x, y + r };

		pl->p->line(pl->ctx, w, a, 2);
		pl->p->line(pl->ctx, w, c, 2);
	}
	if (m & SYM_CIRCLE) {
		sym_ring(pl, x, y, r, w);
	}
	if (m & SYM_SQUARE) {
		double a[10] = { x - d, y - d, x + d, y - d, x + d,
				 y + d, x - d, y + d, x - d, y - d };

		pl->p->line(pl->ctx, w, a, 5);
	}
	if (m & SYM_DIAMOND) {
		double a[10] = { x + r, y, x,	  y + r, x - r,
				 y,	x, y - r, x + r, y };

		pl->p->line(pl->ctx, w, a, 5);
	}
	if (m & SYM_TRIANGLE) {
		double t = r * 0.866;
		double a[8] = { x,     y + r,	    x - t, y - (r / 2),
				x + t, y - (r / 2), x,	   y + r };

		pl->p->line(pl->ctx, w, a, 4);
	}
	for (size_t i = 1; i <= rings; i++) {
		sym_ring(pl, x, y, r * 0.3 * (double)i / (double)rings, w);
	}
}

void pcb_plot_fab(const struct pcb *b, const struct pcb_plot *p, void *ctx)
{
	struct plotter pl = { b, p, ctx, NULL };
	size_t n = 0;
	size_t row = 0;
	size_t *note = NULL;
	size_t nnote = 0;
	size_t next = 0; // The next note to begin.
	int open = 0; // A block for paper is open.
	char **line =
		plot_fab_lines(b, p->paper ? PLOT_PAPER_COLS : PLOT_NOTE_COLS,
			       &n, &row, &note, &nnote);
	struct plot_hole *h = NULL;
	size_t nh = 0;
	size_t nrow = 0;
	struct plot_drill *r = plot_drills(b, &nrow, &h, &nh);
	double adv = FAB_H * STROKE_ADVANCE / STROKE_HEIGHT;
	double x0 = b->board[2] + (FAB_GAP * FAB_H);

	p->begin(ctx, (struct plot_file){ "fab", "FabricationDrawing" });
	outline(&pl);
	fab_dim(&pl, b->board[0], b->board[1], b->board[2], b->board[1], 0, -1,
		b->board[3] - b->board[1]);
	fab_dim(&pl, b->board[0], b->board[1], b->board[0], b->board[3], -1, 0,
		b->board[2] - b->board[0]);
	for (size_t i = 0; i < nh; i++) {
		// Of a sheet's size, as at 1:1, about its hole.
		const double at[2] = { h[i].x, h[i].y };

		if (p->paper) {
			p->paper(ctx, FAB_PAPER_H, at);
		}
		fab_symbol(&pl, h[i].row, h[i].x, h[i].y,
			   fmax(FAB_SYM, r[h[i].row].d), FAB_SYM_W);
		if (p->paper) {
			p->paper(ctx, 0, NULL);
		}
	}
	for (size_t i = 0; i < n; i++) {
		double y =
			b->board[3] - FAB_H - ((double)i * FAB_PITCH * FAB_H);
		char *s = line[i];
		size_t at = 0;
		int begins = i + 1 == row || (next < nnote && note[next] == i);

		next += next < nnote && note[next] == i;
		if (p->paper && open && (begins || i + 2 == row)) {
			p->paper(ctx, 0, NULL);
			open = 0;
		}
		if (p->paper && begins) {
			p->paper(ctx, FAB_H, NULL);
			open = 1;
		}
		if (i >= row && i - row < nrow) {
			fab_symbol(&pl, i - row,
				   x0 + (adv * (PLOT_SYM_COLS - 2) / 2),
				   y + (FAB_H / 2), FAB_H, STROKE_PEN * FAB_H);
		}
		while (s[at]) {
			size_t len = 0;

			at += strspn(s + at, " ");
			while (s[at + len] &&
			       (s[at + len] != ' ' ||
				(s[at + len + 1] && s[at + len + 1] != ' '))) {
				len++;
			}
			if (len) {
				char c = s[at + len];

				s[at + len] = 0;
				fab_text(&pl, s + at,
					 x0 + ((double)stroke_count(s, at) *
					       adv),
					 y, 1, 0);
				s[at + len] = c;
			}
			at += len;
		}
	}
	if (open) {
		p->paper(ctx, 0, NULL);
	}
	plot_free_lines(line, n);
	free(note);
	free(h);
	free(r);
	p->end(ctx);
}

void pcb_plot(const struct pcb *b, const struct pcb_plot *p, void *ctx)
{
	struct plotter pl = { b, p, ctx, pcb_pours(b) };

	for (size_t l = 0; l < b->nlayer; l++) {
		copper(&pl, (int)l);
	}
	pcb_free_pours(b, pl.pour);
	side_pads(&pl, &top_mask);
	side_pads(&pl, &top_paste);
	side_pads(&pl, &bottom_mask);
	side_pads(&pl, &bottom_paste);
	p->begin(ctx, (struct plot_file){ "edge", "Profile,NP" });
	outline(&pl);
	p->end(ctx);
	silk(&pl, 0);
	silk(&pl, 1);
}

void pcb_plot_courtyards(const struct pcb *b, const struct pcb_plot *p,
			 void *ctx)
{
	struct plotter pl = { b, p, ctx, NULL };

	courtyards(&pl, 0);
	courtyards(&pl, 1);
}
