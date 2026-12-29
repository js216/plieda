// SPDX-License-Identifier: GPL-3.0-only
// pcbshape.c -- What a board's statements draw: pours, silkscreen, holes
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The shapes the programs of a board share, made from the source as
// pcbsrc reads it: the copper of each pour as filled, the strokes and
// filled polygons of the silkscreen, the drills and the rule areas of
// the footprints and the keepout statements.  See
// pcbsrc.h and pcb(5).

#include "pcbsrc.h"
#include "stroke.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { BOX_PTS = 4, QUARTER = 90 };
#define EPS 1e-9 // Lengths closer than this are one, in mm.
#define FAR 1e300 // Beyond any box, for a box of nothing yet.
#define HALF_PI 1.57079632679489661923 // A quarter turn, in radians.
#define NEAR 100 // Units round a shape that rings_near keeps.

// ---- Rule areas and drills

static void pad_grown(struct pg_set *s, const struct pcb_spot *sp, double g);

// Adds to a, of *n areas, the area of the n corners xy of keepout
// statement e, one for each of its layers.
static struct pcb_rulearea *board_area(const struct pcb *b,
				       struct pcb_rulearea *a, size_t *n,
				       const struct pcb_keep *e,
				       const double *xy, size_t m)
{
	for (int l = e->layers ? 0 : -1; l < (int)b->nlayer; l++) {
		struct pcb_rulearea r;

		if (l >= 0 && !(e->layers & (1UL << l))) {
			continue;
		}
		memset(&r, 0, sizeof r);
		r.forbid = e->forbid;
		r.layer = l;
		r.line = e->line;
		r.n = m;
		r.xy = pcb_alloc(2 * m * sizeof *r.xy);
		memcpy(r.xy, xy, 2 * m * sizeof *r.xy);
		r.box[0] = r.box[1] = FAR;
		r.box[2] = r.box[3] = -FAR;
		for (size_t j = 0; j < m; j++) {
			r.box[0] = fmin(r.box[0], xy[2 * j]);
			r.box[1] = fmin(r.box[1], xy[(2 * j) + 1]);
			r.box[2] = fmax(r.box[2], xy[2 * j]);
			r.box[3] = fmax(r.box[3], xy[(2 * j) + 1]);
		}
		a = pcb_grow(a, *n, sizeof *a);
		a[(*n)++] = r;
		if (l < 0) {
			break;
		}
	}
	return a;
}

// Takes into s, one ring each, the pads, tracks and vias of net t of
// any layer grown by g.
static void net_copper(const struct pcb *b, int t, double g, struct pg_set *s)
{
	for (size_t j = 0; j < b->net[t].nend; j++) {
		const struct pcb_end *e = &b->net[t].end[j];
		struct pcb_spot sp;

		if (!b->part[e->part].placed) {
			continue;
		}
		pcb_spot(b, &b->part[e->part], e->pad, &sp);
		if (g > 0 || sp.shape != PAD_RECT || sp.diag) {
			pad_grown(s, &sp, g);
		} else {
			const double xy[8] = {
				sp.x - (sp.w / 2), sp.y - (sp.h / 2),
				sp.x + (sp.w / 2), sp.y - (sp.h / 2),
				sp.x + (sp.w / 2), sp.y + (sp.h / 2),
				sp.x - (sp.w / 2), sp.y + (sp.h / 2)
			};

			pg_poly(s, xy, BOX_PTS);
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *k = &b->track_[i];

		for (size_t j = 1; k->net == t && j < k->n; j++) {
			pg_stadium(s, &k->xy[(2 * j) - 2], (k->w / 2) + g);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		if (b->via[i].net == t) {
			pg_disk(s, b->via[i].x, b->via[i].y,
				(b->via[i].dia / 2) + g);
		}
	}
}

struct pcb_rulearea *pcb_ruleareas(const struct pcb *b, size_t *n)
{
	struct pcb_rulearea *a = NULL;

	*n = 0;
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		int own = p->bottom ? (int)b->nlayer - 1 : 0;

		for (size_t k = 0; p->placed && k < p->fp->nkeep; k++) {
			const struct fp_keep *fk = &p->fp->keep[k];
			struct pcb_rulearea r;

			memset(&r, 0, sizeof r);
			r.forbid = fk->forbid;
			r.layer = fk->side == 0 ? -1 :
				  fk->side == 1 ? own :
						  (int)b->nlayer - 1 - own;
			r.part = q;
			r.fp = p->fp;
			r.line = fk->line;
			r.n = fk->n;
			r.xy = pcb_alloc(2 * fk->n * sizeof *r.xy);
			r.box[0] = r.box[1] = FAR;
			r.box[2] = r.box[3] = -FAR;
			for (size_t j = 0; j < fk->n; j++) {
				struct pcb_pt at = pcb_part_pt(
					p, fk->xy[2 * j], fk->xy[(2 * j) + 1]);

				r.xy[2 * j] = at.x;
				r.xy[(2 * j) + 1] = at.y;
				r.box[0] = fmin(r.box[0], at.x);
				r.box[1] = fmin(r.box[1], at.y);
				r.box[2] = fmax(r.box[2], at.x);
				r.box[3] = fmax(r.box[3], at.y);
			}
			a = pcb_grow(a, *n, sizeof *a);
			a[(*n)++] = r;
		}
	}
	for (size_t i = 0; i < b->nkeep; i++) {
		const struct pcb_keep *e = &b->keep[i];
		struct pg_set s = { NULL, 0, 0 };

		if (e->net < 0) {
			a = board_area(b, a, n, e, e->xy, e->n);
			continue;
		}
		net_copper(b, e->net, e->margin, &s);
		for (size_t k = 0; k < s.n; k++) {
			double *xy = pg_ring_xy(&s.r[k]);

			a = board_area(b, a, n, e, xy, s.r[k].n);
			free(xy);
		}
		pg_free(&s);
	}
	return a;
}

void pcb_free_ruleareas(struct pcb_rulearea *a, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(a[i].xy);
	}
	free(a);
}

// Whether drill a is one in the n drills of d already: at its point.
static int drill_known(const struct pcb_drill *d, size_t n,
		       const struct pcb_drill *a)
{
	for (size_t i = 0; i < n; i++) {
		if (hypot(d[i].x - a->x, d[i].y - a->y) < EPS) {
			return 1;
		}
	}
	return 0;
}

struct pcb_drill *pcb_drills(const struct pcb *b, size_t *n)
{
	size_t m = b->nvia + 1;
	struct pcb_drill *d = NULL;

	for (size_t q = 0; q < b->npart; q++) {
		m += b->part[q].placed ?
			     b->part[q].fp->npad + b->part[q].fp->nnpth :
			     0;
	}
	d = pcb_alloc(m * sizeof *d);
	*n = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_drill a = { b->via[i].x,
					     b->via[i].y,
					     b->via[i].drill,
					     (long)i,
					     0,
					     0,
					     0 };

		if (!drill_known(d, *n, &a)) {
			d[(*n)++] = a;
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			struct pcb_spot s;
			struct pcb_drill a = { 0, 0, 0, -1, q, k, 0 };

			pcb_spot(b, p, k, &s);
			a.x = s.x;
			a.y = s.y;
			a.d = s.drill;
			if (s.drill > 0 && !drill_known(d, *n, &a)) {
				d[(*n)++] = a;
			}
		}
		for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
			struct pcb_drill a = { 0, 0, 0, -1, q, k, 1 };
			struct pcb_disk c;

			pcb_npth_at(p, k, &c);
			a.x = c.x;
			a.y = c.y;
			a.d = 2 * c.r;
			if (!drill_known(d, *n, &a)) {
				d[(*n)++] = a;
			}
		}
	}
	return d;
}

// ---- Pours

// Whether box c, grown by g, meets box d.
static int boxes_meet(const double c[4], double g, const double d[4])
{
	return c[0] - g <= d[2] && c[2] + g >= d[0] && c[1] - g <= d[3] &&
	       c[3] + g >= d[1];
}

double pcb_pour_gap(const struct pcb *b, const struct pcb_pour *r, int n)
{
	double g = fmax(b->net[r->net].clearance, fmax(b->pourgap, r->gap));

	return n >= 0 ? fmax(g, b->net[n].clearance) : g;
}

double pcb_zone_gap(const struct pcb *b, const struct pcb_pour *r,
		    const struct pcb_pour *o)
{
	return fmax(fmax(b->zonegap, b->pourgap), fmax(r->gap, o->gap));
}

// Takes into s pad sp grown by g (shrunk, g negative): a disk, a
// stadium or a box, of an rrect its corners round.
static void pad_grown(struct pg_set *s, const struct pcb_spot *sp, double g)
{
	double c = pcb_spot_corner(sp);
	double in = c - fmin(c + g, 0);
	const double t[4] = { sp->x - (sp->w / 2) + in,
			      sp->y - (sp->h / 2) + in,
			      sp->x + (sp->w / 2) - in,
			      sp->y + (sp->h / 2) - in };
	double xy[4];
	double ro = 0;

	if (sp->shape == PAD_CIRCLE) {
		pg_disk(s, sp->x, sp->y, (sp->w / 2) + g);
	} else if (pcb_spot_oval(sp, xy, &ro)) {
		pg_stadium(s, xy, ro + g);
	} else if (sp->diag) {
		pg_box_diag(s, t, fmax(c + g, 0));
	} else {
		pg_box(s, t, fmax(c + g, 0));
	}
}

// Takes into s the pads and holes of part q near box c that pour r
// keeps clear of: the pads of other nets on its layer by the clearance,
// rule padgap at least (a plated hole's drill by pcb_pad_hole_rule,
// where that reaches past), the unplated holes by rule viaholegap, and of a pour on an outer layer
// the keep-out of each screw hole of another net or unplated.
static void part_cuts(const struct pcb *b, const struct pcb_pour *r, size_t q,
		      const double c[4], struct pg_set *s)
{
	const struct pcb_part *p = &b->part[q];
	int outer = !r->plane &&
		    (r->layer == 0 || r->layer + 1 == (int)b->nlayer);

	for (size_t k = 0; k < p->fp->npad; k++) {
		struct pcb_spot sp;
		struct pcb_disk d;
		int n = pcb_net_of(b, q, k);
		double g = fmax(pcb_pour_gap(b, r, n), b->padgap);
		double t[4];

		pcb_spot(b, p, k, &sp);
		if (outer && n != r->net && pcb_keepout(b, p, k, &d)) {
			const double at[4] = { d.x, d.y, d.x, d.y };

			if (boxes_meet(at, d.r, c)) {
				pg_disk(s, d.x, d.y, d.r);
			}
		}
		pcb_spot_box(&sp, t);
		if ((sp.layer >= 0 && sp.layer != r->layer) || n == r->net ||
		    !boxes_meet(t, g + fmax(b->holegap, b->viaholegap), c)) {
			continue;
		}
		pad_grown(s, &sp, g);
		if (sp.layer < 0 &&
		    (sp.drill / 2) + pcb_pad_hole_rule(b, p, k) >
			    (fmin(sp.w, sp.h) / 2) + g) {
			pg_disk(s, sp.x, sp.y,
				(sp.drill / 2) + pcb_pad_hole_rule(b, p, k));
		}
	}
	for (size_t k = 0; k < p->fp->nnpth; k++) {
		struct pcb_disk d;
		struct pcb_disk e;
		double at[4];

		pcb_npth_at(p, k, &d);
		d.r += b->viaholegap;
		if (outer && pcb_npth_keepout(p, k, &e)) {
			d.r = fmax(d.r, e.r);
		}
		at[0] = at[2] = d.x;
		at[1] = at[3] = d.y;
		if (boxes_meet(at, d.r, c)) {
			pg_disk(s, d.x, d.y, d.r);
		}
	}
}

// Takes into s what pour r keeps clear of near box c: the pads and
// holes (part_cuts), and the tracks of its layer and the vias of other
// nets by the clearance (a via's drill by rule viaholegap).
static void pour_cuts(const struct pcb *b, const struct pcb_pour *r,
		      const double c[4], struct pg_set *s)
{
	for (size_t q = 0; q < b->npart; q++) {
		if (b->part[q].placed) {
			part_cuts(b, r, q, c, s);
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		double w = (t->w / 2) + pcb_pour_gap(b, r, t->net);

		for (size_t j = 1;
		     t->net != r->net && t->layer == r->layer && j < t->n;
		     j++) {
			const double *e = &t->xy[(2 * j) - 2];
			const double d[4] = { fmin(e[0], e[2]),
					      fmin(e[1], e[3]),
					      fmax(e[0], e[2]),
					      fmax(e[1], e[3]) };

			if (boxes_meet(d, w, c)) {
				pg_stadium(s, e, w);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double d[4] = { v->x, v->y, v->x, v->y };
		double vr = fmax((v->dia / 2) + pcb_pour_gap(b, r, v->net),
				 (v->drill / 2) + b->viaholegap);

		if (v->net != r->net && boxes_meet(d, vr, c)) {
			pg_disk(s, v->x, v->y, vr);
		}
	}
}

double pcb_spoke_width(const struct pcb *b, size_t q, size_t k)
{
	const struct pcb_part *p = &b->part[q];
	struct pcb_spot s;
	double w = 0;

	pcb_spot(b, p, k, &s);
	w = fmin(p->spokewidth > 0 ? p->spokewidth : b->spokewidth,
		 fmin(s.w, s.h));
	return b->fillwidth > 0 && w < b->fillwidth ? 0 : w;
}

int pcb_spokes_needed(const struct pcb *b, size_t q)
{
	return b->part[q].spokes > 0 ? b->part[q].spokes : b->spokes;
}

int pcb_has_spoke(const struct pcb_area *a, size_t q, size_t k, int i)
{
	return !a || !a->mask || !a->mask[q] || (a->mask[q][k] >> i) & 1;
}

// Spoke i of the thermal relief of pad s, w wide, along x and y, or of
// a round or diag pad at 45 degrees (along a diag pad's sides): its
// polygon into xy, the middle of its gap into in and a point past the
// gap into out.
static void spoke(const struct pcb *b, const struct pcb_spot *s, int i,
		  double w, double xy[2 * BOX_PTS], double in[2], double out[2])
{
	int round = s->shape == PAD_CIRCLE;
	double g = b->thermalgap;
	double a = (i * HALF_PI) + (round || s->diag ? HALF_PI / 2 : 0);
	double al = s->diag && !round ? i * HALF_PI : a; // Along the pad.
	double dx = cos(a);
	double dy = sin(a);
	double e = round ? s->w / 2 :
			   fmin(fabs(cos(al)) > EPS ? s->w / 2 / fabs(cos(al)) :
						      FAR,
				fabs(sin(al)) > EPS ? s->h / 2 / fabs(sin(al)) :
						      FAR);
	double len = e + g + w;

	xy[0] = s->x - (dy * w / 2);
	xy[1] = s->y + (dx * w / 2);
	xy[2] = s->x + (dy * w / 2);
	xy[3] = s->y - (dx * w / 2);
	xy[4] = s->x + (dx * len) + (dy * w / 2);
	xy[5] = s->y + (dy * len) - (dx * w / 2);
	xy[6] = s->x + (dx * len) - (dy * w / 2);
	xy[7] = s->y + (dy * len) + (dx * w / 2);
	in[0] = s->x + (dx * (e + (g / 2)));
	in[1] = s->y + (dy * (e + (g / 2)));
	out[0] = s->x + (dx * (e + g + (w / 2)));
	out[1] = s->y + (dy * (e + g + (w / 2)));
}

// Takes the thermal relief of pad k of q in a pour, of the spokes a
// gives it: its gap round the pad into gap, its spokes into spokes.
static void relief(const struct pcb *b, const struct pcb_area *a, size_t q,
		   size_t k, struct pg_set *gap, struct pg_set *spokes)
{
	struct pcb_spot s;
	double w = 0;

	pcb_spot(b, &b->part[q], k, &s);
	pad_grown(gap, &s, b->thermalgap);
	w = pcb_spoke_width(b, q, k);
	for (int i = 0; w > 0 && i < PCB_SPOKES; i++) {
		if (pcb_has_spoke(a, q, k, i)) {
			double xy[2 * BOX_PTS];
			double in[2];
			double out[2];

			spoke(b, &s, i, w, xy, in, out);
			pg_poly(spokes, xy, BOX_PTS);
		}
	}
}

struct pg_set pcb_relief(const struct pcb *b, const struct pcb_area *a,
			 size_t q, size_t k)
{
	struct pg_set gap = { NULL, 0, 0 };
	struct pg_set spokes = { NULL, 0, 0 };
	struct pg_set s;

	relief(b, a, q, k, &gap, &spokes);
	s = pg_op(&gap, &spokes, PG_DIFF);
	pg_free(&gap);
	pg_free(&spokes);
	return s;
}

int pcb_spoked(const struct pcb *b, const struct pcb_pour *r, size_t q,
	       size_t k)
{
	struct pcb_spot s;

	if (r->solid || b->part[q].solid || !b->part[q].placed ||
	    pcb_net_of(b, q, k) != r->net) {
		return 0;
	}
	pcb_spot(b, &b->part[q], k, &s);
	return s.layer < 0 || s.layer == r->layer;
}

// Takes into s the thermal reliefs of pour r near box c, of the spokes
// a gives them: of each pad it joins by spokes, its gap less the spokes
// of them all.
static void pour_reliefs(const struct pcb *b, const struct pcb_pour *r,
			 const struct pcb_area *a, const double c[4],
			 struct pg_set *s)
{
	struct pg_set gap = { NULL, 0, 0 };
	struct pg_set spokes = { NULL, 0, 0 };

	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			struct pcb_spot sp;
			double t[4];

			if (!pcb_spoked(b, r, q, k)) {
				continue;
			}
			pcb_spot(b, &b->part[q], k, &sp);
			pcb_spot_box(&sp, t);
			if (boxes_meet(t, b->thermalgap, c)) {
				relief(b, a, q, k, &gap, &spokes);
			}
		}
	}
	if (gap.n) {
		struct pg_set less = pg_op(&gap, &spokes, PG_DIFF);

		pg_add(s, &less);
		pg_free(&less);
	}
	pg_free(&gap);
	pg_free(&spokes);
}

// The box of the rings of s, in mm, into c.
static void set_box(const struct pg_set *s, double c[4])
{
	c[0] = c[1] = FAR;
	c[2] = c[3] = -FAR;
	for (size_t i = 0; i < s->n; i++) {
		c[0] = fmin(c[0], (double)s->r[i].box[0] * PG_UNIT);
		c[1] = fmin(c[1], (double)s->r[i].box[1] * PG_UNIT);
		c[2] = fmax(c[2], (double)s->r[i].box[2] * PG_UNIT);
		c[3] = fmax(c[3], (double)s->r[i].box[3] * PG_UNIT);
	}
}

// Takes into s the pieces kept of a grown by g, as far as they reach
// box c: each ring of them that comes within g of c, and a stadium
// along each of its edges that does.
static void kept_grown(const struct pcb_area *a, double g, const double c[4],
		       struct pg_set *s)
{
	for (size_t i = 0; i < a->cut.n; i++) {
		const struct pg_ring *r = &a->cut.r[i];
		struct pg_set one = { &a->cut.r[i], 1, 0 };
		double rb[4];

		set_box(&one, rb);
		if (!a->kept[r->piece] || !boxes_meet(rb, g, c)) {
			continue;
		}
		pg_add(s, &one);
		for (size_t j = 0; j < r->n; j++) {
			const struct pg_pt *u = &r->p[j];
			const struct pg_pt *v = &r->p[(j + 1) % r->n];
			const double xy[4] = { (double)u->x * PG_UNIT,
					       (double)u->y * PG_UNIT,
					       (double)v->x * PG_UNIT,
					       (double)v->y * PG_UNIT };
			const double e[4] = { fmin(xy[0], xy[2]),
					      fmin(xy[1], xy[3]),
					      fmax(xy[0], xy[2]),
					      fmax(xy[1], xy[3]) };

			if (boxes_meet(e, g, c)) {
				pg_stadium(s, xy, g);
			}
		}
	}
}

// The rings from..to of s whose boxes meet that of the rings of o grown
// by NEAR units, as a set sharing their points (free its rings alone):
// all of s that winds round a point of o, for an operation of o with s
// whose result lies within o, which needs none of the rest.
static struct pg_set rings_near(const struct pg_set *s, size_t from, size_t to,
				const struct pg_set *o)
{
	struct pg_set near = { NULL, 0, 0 };
	int64_t c[4] = { INT64_MAX, INT64_MAX, INT64_MIN, INT64_MIN };

	for (size_t i = 0; i < o->n; i++) {
		const int64_t *k = o->r[i].box;

		c[0] = k[0] < c[0] ? k[0] : c[0];
		c[1] = k[1] < c[1] ? k[1] : c[1];
		c[2] = k[2] > c[2] ? k[2] : c[2];
		c[3] = k[3] > c[3] ? k[3] : c[3];
	}
	near.r = pcb_alloc((to - from + 1) * sizeof *near.r);
	for (size_t i = from; i < to; i++) {
		const int64_t *k = s->r[i].box;

		if (k[0] <= c[2] + NEAR && k[2] >= c[0] - NEAR &&
		    k[1] <= c[3] + NEAR && k[3] >= c[1] - NEAR) {
			near.r[near.n++] = s->r[i];
		}
	}
	return near;
}

void pcb_pad_pieces(const struct pcb *b, const struct pg_set *cut, int layer,
		    struct pcb_end e, char *on)
{
	struct pcb_spot s;
	struct pg_set core = { NULL, 0, 0 };
	double d = 0;
	double c[4];

	if (!b->part[e.part].placed) {
		return;
	}
	pcb_spot(b, &b->part[e.part], e.pad, &s);
	if (s.layer >= 0 && s.layer != layer) {
		return;
	}
	// The pad a little inside its edge, so a piece that only grazes it
	// does not count.
	d = fmin(b->clearance, fmin(s.w, s.h) / 4);
	pcb_spot_box(&s, c);
	c[0] += d;
	c[1] += d;
	c[2] -= d;
	c[3] -= d;
	pad_grown(&core, &s, -d);
	for (size_t i = 0; i < cut->n; i++) {
		struct pg_set piece = { &cut->r[i], 1, 1 };
		const int64_t *o = cut->r[i].box;

		while (i + piece.n < cut->n && cut->r[i + piece.n].hole) {
			piece.n++;
		}
		if (!on[cut->r[i].piece] && (double)o[0] * PG_UNIT < c[2] &&
		    (double)o[2] * PG_UNIT > c[0] &&
		    (double)o[1] * PG_UNIT < c[3] &&
		    (double)o[3] * PG_UNIT > c[1]) {
			struct pg_set near =
				rings_near(cut, i, i + piece.n, &core);
			struct pg_set both = pg_op(&core, &near, PG_COMMON);

			on[cut->r[i].piece] = both.n > 0;
			pg_free(&both);
			free(near.r);
		}
		i += piece.n - 1;
	}
	pg_free(&core);
}

// The distance from point p to the segment a-b.
static double pt_seg(const double p[2], const double a[2], const double b[2])
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	double t = l > 0 ? (((p[0] - a[0]) * dx) + ((p[1] - a[1]) * dy)) / l :
			   0;

	t = fmax(0, fmin(1, t));
	return hypot(p[0] - (a[0] + (t * dx)), p[1] - (a[1] + (t * dy)));
}

// Twice the signed area of a, b, p: above 0 with p left of a-b.
static double turn(const double a[2], const double b[2], const double p[2])
{
	return ((b[0] - a[0]) * (p[1] - a[1])) -
	       ((b[1] - a[1]) * (p[0] - a[0]));
}

// The distance between the segments a-b and c-d, 0 where they cross.
static double seg_seg(const double a[2], const double b[2], const double c[2],
		      const double d[2])
{
	if (turn(a, b, c) * turn(a, b, d) < 0 &&
	    turn(c, d, a) * turn(c, d, b) < 0) {
		return 0;
	}
	return fmin(fmin(pt_seg(a, c, d), pt_seg(b, c, d)),
		    fmin(pt_seg(c, a, b), pt_seg(d, a, b)));
}

// Whether the copper of the segment s (x0 y0 x1 y1) grown by r overlaps
// soundly the piece of the clean set cut of rings i to e, its outline
// and its holes: where their overlap holds a disk half as wide as the
// narrower of the copper, 2 r, and the fill, which rule fillwidth makes
// at least as wide.  So where the middle line of s meets the piece:
// there the fill holds a disk of rule fillwidth, which with the copper
// holds the smaller disk.  Else where the core of the copper, taken in
// by the smaller disk's radius, has a point in the piece that far from
// its edges; edges and rings no nearer s than r change nothing.
static int round_sound(const struct pcb *b, const struct pg_set *cut, size_t i,
		       size_t e, const double s[4], double r)
{
	const double a[2] = { s[0], s[1] };
	const double z[2] = { s[2], s[3] };
	double w = 2 * r;
	double q = (b->fillwidth > 0 ? fmin(w, b->fillwidth) : w) / 4;
	struct pg_set near = { NULL, 0, 0 };
	struct pg_set band = { NULL, 0, 0 };
	int outline = 0; // Whether the outline is near.
	int in = 1; // Whether a lies in the piece.
	int out = 0; // Whether a far ring puts all the copper off it.
	int sound = 0;

	near.r = pcb_alloc((e - i + 1) * sizeof *near.r);
	for (size_t g = i; !sound && g < e; g++) {
		const struct pg_ring *o = &cut->r[g];
		const double rb[4] = { (double)o->box[0] * PG_UNIT,
				       (double)o->box[1] * PG_UNIT,
				       (double)o->box[2] * PG_UNIT,
				       (double)o->box[3] * PG_UNIT };
		const double sb[4] = { fmin(a[0], z[0]), fmin(a[1], z[1]),
				       fmax(a[0], z[0]), fmax(a[1], z[1]) };
		int close = 0;
		int holds = 0;

		for (size_t j = 0; boxes_meet(rb, r, sb) && j < o->n; j++) {
			const struct pg_pt *u = &o->p[j];
			const struct pg_pt *v = &o->p[(j + 1) % o->n];
			const double xy[4] = { (double)u->x * PG_UNIT,
					       (double)u->y * PG_UNIT,
					       (double)v->x * PG_UNIT,
					       (double)v->y * PG_UNIT };
			double d = seg_seg(a, z, xy, &xy[2]);

			// The middle line on an edge: the piece lies on one
			// side of each, so the line meets it.
			sound = d <= EPS;
			if (sound) {
				break;
			}
			if (d < r) {
				close = 1;
				pg_stadium(&band, xy, q);
			}
		}
		holds = pg_in_ring(o, a[0], a[1]);
		in = in && holds == (g == i);
		if (close) {
			near.r[near.n++] = *o;
			outline = outline || g == i;
		} else if (holds != (g == i)) {
			out = 1;
		}
	}
	if (!sound && !in && !out && near.n) {
		struct pg_set core = { NULL, 0, 0 };
		struct pg_set on;
		struct pg_set rest;

		pg_stadium(&core, s, r - q);
		on = pg_op(&core, &near, outline ? PG_COMMON : PG_DIFF);
		rest = pg_op(&on, &band, PG_DIFF);
		sound = rest.n > 0;
		pg_free(&rest);
		pg_free(&on);
		pg_free(&core);
	}
	pg_free(&band);
	free(near.r);
	return sound || in;
}

void pcb_round_pieces(const struct pcb *b, const struct pg_set *cut,
		      const double s[4], double r, const char *kept, char *on)
{
	const double c[4] = { fmin(s[0], s[2]) - r, fmin(s[1], s[3]) - r,
			      fmax(s[0], s[2]) + r, fmax(s[1], s[3]) + r };
	size_t e = 0;

	for (size_t i = 0; i < cut->n; i = e) {
		const int64_t *o = cut->r[i].box;
		const double rb[4] = { (double)o[0] * PG_UNIT,
				       (double)o[1] * PG_UNIT,
				       (double)o[2] * PG_UNIT,
				       (double)o[3] * PG_UNIT };
		size_t p = cut->r[i].piece;

		for (e = i + 1; e < cut->n && cut->r[e].hole; e++) {
		}
		if (!on[p] && (!kept || kept[p]) && boxes_meet(rb, 0, c)) {
			on[p] = (char)round_sound(b, cut, i, e, s, r);
		}
	}
}

// Takes into less the rule areas forbidding pours on the layer of r.
static void pour_kept_out(const struct pcb *b, const struct pcb_pour *r,
			  struct pg_set *less)
{
	size_t n = 0;
	struct pcb_rulearea *a = pcb_ruleareas(b, &n);

	for (size_t i = 0; i < n; i++) {
		if ((a[i].forbid & PCB_KEEP_POURS) &&
		    (a[i].layer < 0 || a[i].layer == r->layer)) {
			pg_poly(less, a[i].xy, a[i].n);
		}
	}
	pcb_free_ruleareas(a, n);
}

// Marks kept each piece of a that a pad, a via, or a segment of a
// track of the net of r on its layer joins (pcb_pad_pieces,
// pcb_round_pieces).
static void keep_joined(const struct pcb *b, const struct pcb_pour *r,
			struct pcb_area *a)
{
	const struct pcb_net *t = &b->net[r->net];

	for (size_t j = 0; j < t->nend; j++) {
		pcb_pad_pieces(b, &a->cut, r->layer, t->end[j], a->kept);
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double s[4] = { v->x, v->y, v->x, v->y };

		if (v->net == r->net) {
			pcb_round_pieces(b, &a->cut, s, v->dia / 2, NULL,
					 a->kept);
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *k = &b->track_[i];

		for (size_t j = k->n > 1 ? 1 : 0;
		     k->net == r->net && k->layer == r->layer && j < k->n;
		     j++) {
			const double *u = &k->xy[2 * (j ? j - 1 : 0)];
			const double s[4] = { u[0], u[1], k->xy[2 * j],
					      k->xy[(2 * j) + 1] };

			pcb_round_pieces(b, &a->cut, s, k->w / 2, NULL,
					 a->kept);
		}
	}
}

// Adds to off, of the copper a of a whole plane, the pieces of it not
// kept.
static void off_dropped(struct pcb_area *a)
{
	struct pg_set none = { NULL, 0, 0 };
	struct pg_set all = { NULL, 0, 0 };

	for (size_t i = 0; i < a->cut.n; i++) {
		struct pg_set one = { &a->cut.r[i], 1, 0 };

		if (!a->kept[a->cut.r[i].piece]) {
			pg_add(&all, &one);
		}
	}
	if (all.n) {
		pg_add(&all, &a->off);
		pg_free(&a->off);
		a->off = pg_op(&all, &none, PG_UNION);
	}
	pg_free(&all);
}

// The spokes of pad k of q in a pour (of copper a) that join it: bit
// i of the result spoke i, joined where the middle of its gap and its
// end beyond lie in one kept piece of a.
static int spokes_joined(const struct pcb *b, const struct pcb_area *a,
			 size_t q, size_t k)
{
	struct pcb_spot s;
	double w = pcb_spoke_width(b, q, k);
	int held = 0;

	pcb_spot(b, &b->part[q], k, &s);
	for (int i = 0; w > 0 && i < PCB_SPOKES; i++) {
		double xy[2 * BOX_PTS];
		double in[2];
		double out[2];
		long p = 0;

		if (!pcb_has_spoke(a, q, k, i)) {
			continue;
		}
		spoke(b, &s, i, w, xy, in, out);
		p = pg_piece_at(&a->cut, in[0], in[1]);
		if (p >= 0 && p == pg_piece_at(&a->cut, out[0], out[1]) &&
		    a->kept[p]) {
			held |= 1 << i;
		}
	}
	return held;
}

// Puts back into cut, the copper of pour r near box c opened by rule
// fillwidth, each spoke (of those a gives) the opening took though no
// narrower than the rule: one whole in before, the copper before it was
// opened, whose end lies in cut.
static void spokes_kept(const struct pcb *b, const struct pcb_pour *r,
			const struct pcb_area *a, const double c[4],
			const struct pg_set *before, struct pg_set *cut)
{
	struct pg_set back = { NULL, 0, 0 };

	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			struct pcb_spot sp;
			double t[4];
			double w = 0;

			if (!pcb_spoked(b, r, q, k)) {
				continue;
			}
			pcb_spot(b, &b->part[q], k, &sp);
			pcb_spot_box(&sp, t);
			w = pcb_spoke_width(b, q, k);
			for (int i = 0;
			     w > 0 && boxes_meet(t, b->thermalgap, c) &&
			     i < PCB_SPOKES;
			     i++) {
				struct pg_set one = { NULL, 0, 0 };
				struct pg_set near;
				struct pg_set off;
				double xy[2 * BOX_PTS];
				double in[2];
				double out[2];
				long p = 0;

				spoke(b, &sp, i, w, xy, in, out);
				p = pg_piece_at(cut, out[0], out[1]);
				if (!pcb_has_spoke(a, q, k, i) || p < 0 ||
				    p == pg_piece_at(cut, in[0], in[1])) {
					continue;
				}
				pg_poly(&one, xy, BOX_PTS);
				near = rings_near(before, 0, before->n, &one);
				off = pg_op(&one, &near, PG_DIFF);
				if (!off.n) {
					pg_add(&back, &one);
				}
				pg_free(&off);
				pg_free(&one);
				free(near.r);
			}
		}
	}
	if (back.n) {
		struct pg_set more = pg_op(cut, &back, PG_UNION);

		pg_free(cut);
		*cut = more;
	}
	pg_free(&back);
}

// The copper of pour r as filled, done[i] that of each pour before it,
// of the spokes m gives its pads (NULL all).
static struct pcb_area pour(const struct pcb *b, const struct pcb_pour *r,
			    const struct pcb_area *done,
			    const struct pcb_area *m)
{
	struct pcb_area a = { { NULL, 0, 0 }, NULL, NULL, { NULL, 0, 0 } };
	struct pg_set shape = { NULL, 0, 0 };
	struct pg_set edge = { NULL, 0, 0 };
	struct pg_set less = { NULL, 0, 0 };
	struct pg_set on;
	double e = b->edge;
	const double in[4] = { b->board[0] + e, b->board[1] + e,
			       b->board[2] - e, b->board[3] - e };
	double c[4];

	pg_poly(&shape, r->xy, r->n);
	pg_box(&edge, in, 0);
	on = pg_op(&shape, &edge, PG_COMMON);
	set_box(&on, c);
	for (size_t k = 0; k < b->ncut; k++) {
		const double *u = b->cut[k];
		double cr = b->cutr[k];
		const double box[4] = { u[0] + cr, u[1] + cr, u[2] - cr,
					u[3] - cr };

		pg_box(&less, box, cr + e);
	}
	pour_cuts(b, r, c, &less);
	pour_reliefs(b, r, m, c, &less);
	for (const struct pcb_pour *o = b->pour; !r->plane && o < r; o++) {
		const struct pcb_area *d = &done[o - b->pour];

		double g = pcb_zone_gap(b, r, o);

		if (o->layer == r->layer && o->net != r->net && d->cut.n &&
		    boxes_meet(o->box, 2 * g, c)) {
			kept_grown(d, g, c, &less);
		}
	}
	pour_kept_out(b, r, &less);
	a.cut = pg_op(&on, &less, PG_DIFF);
	// No copper narrower than rule fillwidth: what a disk of that width
	// inside it covers; of a whole plane, what that took off kept in
	// off, with the pieces dropped.
	if (b->fillwidth > 0) {
		struct pg_set wide = pg_open(&a.cut, b->fillwidth / 2);

		pg_straighten(&wide, 1);
		spokes_kept(b, r, m, c, &a.cut, &wide);
		if (r->plane == PCB_WHOLE) {
			a.off = pg_op(&a.cut, &wide, PG_DIFF);
		}
		pg_free(&a.cut);
		a.cut = wide;
	}
	a.kept = pcb_alloc(a.cut.npiece + 1);
	keep_joined(b, r, &a);
	if (r->plane == PCB_WHOLE) {
		off_dropped(&a);
	}
	pg_free(&shape);
	pg_free(&edge);
	pg_free(&on);
	pg_free(&less);
	return a;
}

// The area of piece p of the clean set s, its outline's, in units
// squared.
static double piece_area(const struct pg_set *s, long p)
{
	double sum = 0;

	for (size_t i = 0; i < s->n; i++) {
		const struct pg_ring *g = &s->r[i];

		for (size_t j = 0; !g->hole && (long)g->piece == p && j < g->n;
		     j++) {
			const struct pg_pt *u = &g->p[j];
			const struct pg_pt *v = &g->p[(j + 1) % g->n];

			sum += ((double)u->x * (double)v->y) -
			       ((double)v->x * (double)u->y);
		}
	}
	return fabs(sum) / 2;
}

// Of the spokes held of pad k of q in a pour (bit i spoke i), the n to
// keep, by the pieces of the copper a less the pad's thermal relief
// that they join: one into each piece before a second into any, the
// larger piece first, then in the order +x, -x, +y, -y.
static unsigned char spokes_chosen(const struct pcb *b,
				   const struct pcb_area *a, size_t q, size_t k,
				   int held, int n)
{
	static const int order[PCB_SPOKES] = { 0, 2, 1, 3 };
	unsigned char got = 0;
	long piece[PCB_SPOKES] = { -1, -1, -1, -1 };
	double area[PCB_SPOKES] = { 0, 0, 0, 0 };
	double w = pcb_spoke_width(b, q, k);
	struct pg_set gap = { NULL, 0, 0 };
	struct pg_set less;
	struct pcb_spot s;

	pcb_spot(b, &b->part[q], k, &s);
	pad_grown(&gap, &s, b->thermalgap);
	less = pg_op(&a->cut, &gap, PG_DIFF);
	for (int i = 0; i < PCB_SPOKES; i++) {
		if ((held >> i) & 1) {
			double xy[2 * BOX_PTS];
			double in[2];
			double out[2];

			spoke(b, &s, i, w, xy, in, out);
			piece[i] = pg_piece_at(&less, out[0], out[1]);
			area[i] = piece_area(&less, piece[i]);
		}
	}
	pg_free(&gap);
	pg_free(&less);
	for (int c = 0; c < n; c++) {
		int best = -1;
		int best_new = 0;
		double best_area = 0;

		for (int o = 0; o < PCB_SPOKES; o++) {
			int i = order[o];
			int fresh = 1;
			double ar = 0;

			if (!((held >> i) & 1) || ((got >> i) & 1)) {
				continue;
			}
			for (int j = 0; j < PCB_SPOKES; j++) {
				fresh &= !((got >> j) & 1) ||
					 piece[j] != piece[i];
			}
			ar = area[i];
			if (best < 0 || fresh > best_new ||
			    (fresh == best_new && ar > best_area)) {
				best = i;
				best_new = fresh;
				best_area = ar;
			}
		}
		if (best < 0) {
			break;
		}
		got |= (unsigned char)(1 << best);
	}
	return got;
}

// The spokes of the pads of pour r, of copper a with all their spokes,
// whose parts have fewer (pcb(5), part spokes): of each, as many of
// those joining it as its part's spokes (spokes_chosen); NULL if no
// part has fewer.
static unsigned char **spoke_masks(const struct pcb *b,
				   const struct pcb_pour *r,
				   const struct pcb_area *a)
{
	unsigned char **m = NULL;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->spokes > 0 &&
				   p->spokes < PCB_SPOKES && k < p->fp->npad;
		     k++) {
			int held = 0;

			if (!pcb_spoked(b, r, q, k)) {
				continue;
			}
			if (!m) {
				m = pcb_alloc(b->npart * sizeof *m);
			}
			if (!m[q]) {
				m[q] = pcb_alloc(p->fp->npad);
				memset(m[q], (1 << PCB_SPOKES) - 1,
				       p->fp->npad);
			}
			held = spokes_joined(b, a, q, k);
			m[q][k] = spokes_chosen(b, a, q, k, held, p->spokes);
		}
	}
	return m;
}

// Frees the copper of a pour.
static void free_area(const struct pcb *b, struct pcb_area *a)
{
	pg_free(&a->cut);
	pg_free(&a->off);
	free(a->kept);
	for (size_t q = 0; a->mask && q < b->npart; q++) {
		free(a->mask[q]);
	}
	free(a->mask);
}

struct pcb_area *pcb_pours(const struct pcb *b)
{
	struct pcb_area *a = pcb_alloc((b->npour + 1) * sizeof *a);

	for (size_t i = 0; i < b->npour; i++) {
		struct pcb_area m = {
			{ NULL, 0, 0 }, NULL, NULL, { NULL, 0, 0 }
		};

		a[i] = pour(b, &b->pour[i], a, NULL);
		m.mask = spoke_masks(b, &b->pour[i], &a[i]);
		if (m.mask) {
			free_area(b, &a[i]);
			a[i] = pour(b, &b->pour[i], a, &m);
			a[i].mask = m.mask;
		}
	}
	return a;
}

// How far a change of copper reaches into the pours: further than any
// clearance a pour keeps from it, by the rules, and more.
static double change_reach(const struct pcb *b)
{
	double g = fmax(b->clearance, b->padgap);
	double z = fmax(b->zonegap, b->pourgap); // Of two pours, at most.

	for (size_t n = 0; n < b->nnet; n++) {
		g = fmax(g, b->net[n].clearance);
	}
	for (size_t i = 0; i < b->npour; i++) {
		z = fmax(z, b->pour[i].gap);
	}
	g = fmax(g, fmax(z, fmax(b->viaholegap, b->holegap)));
	g = fmax(g, fmax(2 * z, b->thermalgap + b->spokewidth));
	return g + b->fillwidth + 1;
}

struct pcb_area *pcb_pours_again(const struct pcb *b, struct pcb_area *old,
				 const double (*box)[4], size_t nbox)
{
	struct pcb_area *a = pcb_alloc((b->npour + 1) * sizeof *a);
	char *anew = pcb_alloc(b->npour + 1);
	double d = change_reach(b);

	for (size_t i = 0; i < b->npour; i++) {
		const struct pcb_pour *r = &b->pour[i];
		struct pcb_area m = {
			{ NULL, 0, 0 }, NULL, NULL, { NULL, 0, 0 }
		};
		int again = 0;

		for (size_t k = 0; k < nbox && !again; k++) {
			again = boxes_meet(box[k], d, r->box);
		}
		for (size_t o = 0; o < i && !again; o++) {
			again = anew[o] && b->pour[o].layer == r->layer &&
				boxes_meet(b->pour[o].box, d, r->box);
		}
		anew[i] = (char)again;
		if (!again) {
			a[i] = old[i];
			continue;
		}
		free_area(b, &old[i]);
		a[i] = pour(b, r, a, NULL);
		m.mask = spoke_masks(b, r, &a[i]);
		if (m.mask) {
			free_area(b, &a[i]);
			a[i] = pour(b, r, a, &m);
			a[i].mask = m.mask;
		}
	}
	free(anew);
	free(old);
	return a;
}

void pcb_free_pours(const struct pcb *b, struct pcb_area *a)
{
	for (size_t i = 0; a && i < b->npour; i++) {
		free_area(b, &a[i]);
	}
	free(a);
}

int pcb_spokes_joined(const struct pcb *b, const struct pcb_area *a, size_t q,
		      size_t k)
{
	int held = spokes_joined(b, a, q, k);
	int n = 0;

	for (int i = 0; i < PCB_SPOKES; i++) {
		n += (held >> i) & 1;
	}
	return n;
}

// ---- The silkscreen

struct pg_set pcb_fill_set(const struct pcb_part *q, size_t i)
{
	const struct fp_fill *fl = &q->fp->fill[i];
	struct pg_set outline = { NULL, 0, 0 };
	struct pg_set holes = { NULL, 0, 0 };
	struct pg_set s;

	for (size_t r = 0; r < fl->nring; r++) {
		size_t n = fl->at[r + 1] - fl->at[r];
		double *xy = pcb_alloc(2 * n * sizeof *xy);

		for (size_t k = 0; k < n; k++) {
			const double *v = &fl->xy[2 * (fl->at[r] + k)];
			struct pcb_pt p = pcb_part_pt(q, v[0], v[1]);

			xy[2 * k] = p.x;
			xy[(2 * k) + 1] = p.y;
		}
		pg_poly(r ? &holes : &outline, xy, n);
		free(xy);
	}
	s = pg_op(&outline, &holes, PG_DIFF);
	pg_free(&outline);
	pg_free(&holes);
	return s;
}

// Puts the point p of a ring, in units, as point m of xy.
static void fill_pt(double *xy, size_t m, struct pg_pt p)
{
	xy[2 * m] = (double)p.x;
	xy[(2 * m) + 1] = (double)p.y;
}

double *pcb_fill_outline(const struct pg_set *s, size_t r, size_t *n)
{
	const struct pg_ring *o = &s->r[r];
	size_t nh = 0;
	size_t room = o->n + 1;
	size_t m = 0;
	size_t *h = NULL;
	double *xy = NULL;

	while (r + 1 + nh < s->n && s->r[r + 1 + nh].hole) {
		room += s->r[r + 1 + nh].n + 3;
		nh++;
	}
	xy = pcb_alloc(2 * room * sizeof *xy);
	h = pcb_alloc((nh + 1) * sizeof *h);
	for (size_t k = 0; k < o->n; k++) {
		fill_pt(xy, m++, o->p[k]);
	}
	// The holes from the left, by their leftmost corners.
	for (size_t k = 0; k < nh; k++) {
		size_t j = k;

		while (j > 0 &&
		       s->r[h[j - 1]].box[0] > s->r[r + 1 + k].box[0]) {
			h[j] = h[j - 1];
			j--;
		}
		h[j] = r + 1 + k;
	}
	for (size_t k = 0; k < nh; k++) {
		const struct pg_ring *g = &s->r[h[k]];
		size_t lm = 0;
		size_t best = m;
		double mx = 0;
		double my = 0;
		double bx = 0;

		for (size_t j = 1; j < g->n; j++) {
			lm = g->p[j].x < g->p[lm].x ? j : lm;
		}
		mx = (double)g->p[lm].x;
		my = (double)g->p[lm].y;
		// The first edge to the left of the corner, along x.
		for (size_t e = 0; e < m; e++) {
			const double *a = &xy[2 * e];
			const double *c = &xy[2 * ((e + 1) % m)];
			double x = 0;

			if ((a[1] > my) == (c[1] > my)) {
				continue;
			}
			x = a[0] +
			    ((c[0] - a[0]) * (my - a[1]) / (c[1] - a[1]));
			if (x <= mx && (best == m || x > bx)) {
				best = e;
				bx = x;
			}
		}
		if (best == m) {
			continue;
		}
		// After corner best: the point on its edge, the hole from
		// its leftmost corner round to it again, the point again.
		memmove(&xy[2 * (best + 1 + g->n + 3)], &xy[2 * (best + 1)],
			2 * (m - best - 1) * sizeof *xy);
		xy[2 * (best + 1)] = bx;
		xy[(2 * (best + 1)) + 1] = my;
		for (size_t j = 0; j <= g->n; j++) {
			fill_pt(xy, best + 2 + j, g->p[(lm + j) % g->n]);
		}
		xy[2 * (best + g->n + 3)] = bx;
		xy[(2 * (best + g->n + 3)) + 1] = my;
		m += g->n + 3;
	}
	xy[2 * m] = xy[0];
	xy[(2 * m) + 1] = xy[1];
	m++;
	for (size_t k = 0; k < 2 * m; k++) {
		xy[k] *= PG_UNIT;
	}
	free(h);
	*n = m;
	return xy;
}

// A text where it stands: its middle, capital height, turn and side.
struct place {
	double x, y, h;
	int rot, bottom;
};

// The point (lx, ly) of a text's strokes, from the left end of its
// baseline, where the text of width w stands at place at: mirrored on
// the bottom, then turned about its middle.
static struct pcb_pt text_pt(const struct place *at, double w, double lx,
			     double ly)
{
	static const double cs[4][2] = {
		{ 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 }
	};
	const double *r = cs[((at->rot / QUARTER) % 4 + 4) % 4];
	double dx = lx - (w / 2);
	double dy = ly - (at->h / 2);

	if (at->bottom) {
		dx = -dx;
	}
	return (struct pcb_pt){ at->x + (dx * r[0]) - (dy * r[1]),
				at->y + (dx * r[1]) + (dy * r[0]) };
}

static void add_stroke(struct pcb_strokes *ss, struct pcb_stroke st)
{
	ss->s = pcb_grow(ss->s, ss->n, sizeof *ss->s);
	ss->s[ss->n++] = st;
}

// The strokes of the text at place at, of the pen's part, kind and
// line; the text as a record into t, if not NULL.
static void text_strokes(struct pcb_strokes *ss, const char *text,
			 const struct place *at, struct pcb_stroke pen,
			 struct pcb_text *t)
{
	double *sg = NULL;
	double w = stroke_width(text, at->h);
	size_t ns = stroke_text(text, at->h, &sg);

	pen.w = STROKE_PEN * at->h;
	pen.bottom = at->bottom;
	for (size_t k = 0; k < ns; k++) {
		struct pcb_pt a = text_pt(at, w, sg[4 * k], sg[(4 * k) + 1]);
		struct pcb_pt e =
			text_pt(at, w, sg[(4 * k) + 2], sg[(4 * k) + 3]);

		pen.x0 = a.x;
		pen.y0 = a.y;
		pen.x1 = e.x;
		pen.y1 = e.y;
		add_stroke(ss, pen);
	}
	free(sg);
	if (t) {
		struct pcb_pt o = text_pt(at, w, 0, 0);

		t->bottom = t->mirror = at->bottom;
		t->size = at->h;
		t->x = o.x;
		t->y = o.y;
		// A turn past a half as a turn back: 270 as -90.
		t->angle = at->rot > 2 * QUARTER ? at->rot - (4 * QUARTER) :
						   at->rot;
	}
}

// The place of the designator of part q: as its ref statement says,
// else level and centered above its courtyard's box, rule silkgap off.
static struct place ref_place(const struct pcb *b, const struct pcb_part *q)
{
	struct place at = { q->refx, q->refy, b->refsize, q->refrot,
			    q->bottom };
	double c[4];

	if (q->refside) {
		at.bottom = q->refside == 2;
	}
	if (q->refmode == 1) {
		at.h = q->refsize > 0 ? q->refsize : b->refsize;
		return at;
	}
	pcb_court(q, c);
	at.x = (c[0] + c[2]) / 2;
	at.y = c[3] + b->silkgap + ((1 + STROKE_PEN) * at.h / 2);
	return at;
}

// The strokes of the footprint silk of part q.
static void fp_strokes(struct pcb_strokes *ss, const struct pcb_part *q,
		       size_t k)
{
	for (size_t i = 0; i < q->fp->nsilk; i++) {
		const struct fp_line *ln = &q->fp->silk[i];

		for (size_t j = 0; j + 1 < ln->n; j++) {
			const double *xy = ln->xy + (2 * j);
			struct pcb_pt a = pcb_part_pt(q, xy[0], xy[1]);
			struct pcb_pt e = pcb_part_pt(q, xy[2], xy[3]);
			struct pcb_stroke st = { ln->w, a.x,	   a.y,
						 e.x,	e.y,	   k,
						 0,	q->bottom, q->line };

			add_stroke(ss, st);
		}
	}
}

void pcb_part_silk(const struct pcb *b, size_t q, struct pcb_strokes *ss)
{
	const struct pcb_part *p = &b->part[q];
	struct place at;
	struct pcb_stroke pen = { 0, 0, 0, 0, 0, q, 1, 0, p->line };

	if (!p->placed) {
		return;
	}
	fp_strokes(ss, p, q);
	if (p->refmode == 2) {
		return;
	}
	at = ref_place(b, p);
	pen.line = p->refline ? p->refline : p->line;
	ss->t = pcb_grow(ss->t, ss->nt, sizeof *ss->t);
	ss->t[ss->nt].part = q;
	ss->t[ss->nt].text = pcb_ref(p);
	ss->t[ss->nt].mx = at.x;
	ss->t[ss->nt].my = at.y;
	ss->t[ss->nt].rot = at.rot;
	ss->t[ss->nt].line = p->refline;
	text_strokes(ss, pcb_ref(p), &at, pen, &ss->t[ss->nt++]);
}

struct pcb_strokes pcb_silk(const struct pcb *b)
{
	struct pcb_strokes ss = { NULL, 0, NULL, 0 };

	for (size_t q = 0; q < b->npart; q++) {
		pcb_part_silk(b, q, &ss);
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		const struct pcb_label *l = &b->label[i];
		struct place at = { l->x, l->y, l->size, l->rot, l->bottom };
		struct pcb_stroke pen = {
			0, 0, 0, 0, 0, b->npart, 2, 0, l->line
		};

		text_strokes(&ss, l->text, &at, pen, NULL);
	}
	for (size_t i = 0; i < b->nsilk; i++) {
		const struct pcb_silkline *l = &b->silk[i];

		for (size_t j = 0; j + 1 < l->n; j++) {
			const double *xy = l->xy + (2 * j);
			struct pcb_stroke st = { l->w,	xy[0],	   xy[1],
						 xy[2], xy[3],	   b->npart,
						 0,	l->bottom, l->line };

			add_stroke(&ss, st);
		}
	}
	return ss;
}

void pcb_free_silk(struct pcb_strokes *ss)
{
	free(ss->s);
	free(ss->t);
	memset(ss, 0, sizeof *ss);
}

int pcb_ref_box(const struct pcb_strokes *ss, size_t q, double box[4])
{
	int any = 0;

	box[0] = box[1] = FAR;
	box[2] = box[3] = -FAR;
	for (size_t i = 0; i < ss->n; i++) {
		const struct pcb_stroke *s = &ss->s[i];
		double h = s->w / 2;

		if (s->part != q || s->ref != 1) {
			continue;
		}
		any = 1;
		box[0] = fmin(box[0], fmin(s->x0, s->x1) - h);
		box[1] = fmin(box[1], fmin(s->y0, s->y1) - h);
		box[2] = fmax(box[2], fmax(s->x0, s->x1) + h);
		box[3] = fmax(box[3], fmax(s->y0, s->y1) + h);
	}
	return any;
}
