// SPDX-License-Identifier: GPL-3.0-only
// pcbcheck.c -- Check a board: its copper against its netlist and rules
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbcheck [-l] [-L LIB]... board.pcb
//
// Reads the source (pcb(5)), its netlist and footprints, and checks the
// whole board from what it draws, as pcbgerber draws it.  Pads, track
// segments and vias join where they touch on a layer (a via or a plated
// hole on every layer), but a track or via joins a pad only where their
// overlap holds a disk half as wide as the narrower of the two
// (joins_pad); a pour or plane, as filled, joins what its pieces touch.
// Each fault is a line FILE:LINE: WORDS at X Y on stdout, the line of
// the statement that made the thing at fault (a part's pads, its
// silkscreen and courtyard, a track, a via, a pour, a ref, text or silk
// statement), once.  The faults:
//   copper of two nets touching (a short, or a track or via on the
//   wrong net; a net tie's pin on no net or on another tied pin's), or
//   nearer than their clearance (the larger of the two
//   nets' class clearance and rule clearance), or than rule holegap
//   from the wall of a plated hole of the other net; copper of any net
//   within rule holegap of an unplated hole; copper within rule edge of
//   the outline or a cutout (but pads of a part overedge);
//   a net in pieces: pads of a net no copper joins to the rest of it
//   (pads of one pin are one only where the footprint's joined record
//   says so), told with a graze that would join it; a track or via joining none of its net's pads; a track
//   end touching no other copper;
//   a track narrower than its net's class width, else rule trackmin;
//   a via or plated hole drilled under rule drill, its ring under rule
//   viaring or ring, an unplated hole under rule unplated, two drills'
//   walls nearer than rule drillgap; a via within rule viagap of a
//   soldered pad of its net; mask openings, or an opening and a via,
//   nearer than rule maskweb;
//   a pad a pour joins by thermal spokes joined by fewer than rule
//   spokes (a starved thermal);
//   two courtyards of one side overlapping; a courtyard, a via, or a
//   track of an outer layer of another net, in the keep-out of a screw
//   hole; a courtyard past the edge (but of a part overedge); a track
//   or via in a footprint's keepout area that forbids it;
//   silkscreen narrower than rule silkwidth, text lower than rule
//   silktext, ink within rule silkgap of a mask opening or an unplated
//   hole, a designator or a text overlapping other ink, ink off the
//   board; a silk fill (pcbfp(5)) off the board, within rule silkgap
//   of a mask opening or an unplated hole, under a designator or a
//   text, or narrower than rule silkwidth.
// A warning, not a fault, tells a designator or a text statement with
// a character the stroke font draws as ? (glyphs).
// With -l it prints each net's track length and vias.  The exit status
// is 1 on a fault of the board or of the source.

#include "pcbsrc.h"
#include "stroke.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TOUCH 1e-6 // Copper this near touches, in mm.
#define SLACK 1e-6 // What a rule lets go of rounding, in mm.
#define INK 0.005 // Inked strokes this far into each other overlap.
#define STEP 0.05 // The step along a track that finds the pours it is on.
enum { MSG_LEN = 2048, NAME_LEN = 600 };
enum { PAD, SEG, VIA }; // The kinds of pieces of copper.

// A piece of copper: a segment from a to b (a point, for a round pad or
// a via) grown by r, or with rect the box a-b; its box; on a layer (-1
// every layer); its net; the drill of a plated hole at its middle; the
// line of its statement; and what it is: a pad (part and pad), a
// segment of a track (track, and its end point seg), or a via.
struct item {
	int kind, net, layer, rect, line;
	double ax, ay, bx, by, r, drill;
	double box[4];
	size_t part, pad, track, seg, via;
};

// The check under way: the board, its pieces of copper and the first
// of each part's pads among them, the nodes of what touches (the items,
// then the pieces of each pour from pbase), the pairs of items, a pad
// and a track or via of its net, that only graze (joins_pad), the
// pours as filled, and the faults told.
struct check {
	struct pcb b;
	struct item *it;
	size_t nit;
	size_t *padbase;
	size_t *up;
	size_t (*graze)[2];
	size_t ngraze;
	size_t *pbase, nnode;
	struct pcb_area *pours;
	char **told;
	size_t ntold;
	int faults;
	double reach;
};

// Prints a fault of line at (x, y): of words said of that line before,
// only the first place.
static void fault(struct check *ck, int line, double x, double y,
		  const char *fmt, ...)
{
	char msg[MSG_LEN];
	char all[MSG_LEN + NAME_LEN];
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(msg, sizeof msg, fmt, ap);
	va_end(ap);
	(void)snprintf(all, sizeof all, "%s:%d: %s", ck->b.file, line, msg);
	ck->faults = 1;
	for (size_t i = 0; i < ck->ntold; i++) {
		if (!strcmp(ck->told[i], all)) {
			return;
		}
	}
	ck->told = (char **)pcb_grow((void *)ck->told, ck->ntold,
				     sizeof *ck->told);
	ck->told[ck->ntold++] = pcb_strdup(all);
	printf("%s at %.3f %.3f\n", all, x, y);
}

static const char *net_name(const struct check *ck, int n)
{
	return n >= 0 ? ck->b.net[n].name : "no net";
}

// What item i is, for a message, into buf: pad PART.PIN (REF), a track
// of NET, a via of NET.
static const char *item_name(const struct check *ck, size_t i, char *buf)
{
	const struct item *t = &ck->it[i];

	if (t->kind == PAD) {
		const struct pcb_part *p = &ck->b.part[t->part];

		(void)snprintf(buf, NAME_LEN, "pad %s.%s (%s) of %s", p->name,
			       p->fp->pad[t->pad].name, pcb_ref(p),
			       net_name(ck, t->net));
	} else {
		(void)snprintf(buf, NAME_LEN, "%s of %s",
			       t->kind == SEG ? "a track" : "a via",
			       net_name(ck, t->net));
	}
	return buf;
}

// ---- Distances

// The distance from p to the segment a-b, its point nearest into at.
static double seg_dist(const double p[2], const double a[2], const double b[2],
		       double at[2])
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	double t = l > 0 ? (((p[0] - a[0]) * dx) + ((p[1] - a[1]) * dy)) / l :
			   0;

	t = fmin(fmax(t, 0), 1);
	at[0] = a[0] + (t * dx);
	at[1] = a[1] + (t * dy);
	return hypot(p[0] - at[0], p[1] - at[1]);
}

// Whether segments a-b and c-d cross.
static int seg_cross(const double a[2], const double b[2], const double c[2],
		     const double d[2])
{
	double d1 = ((b[0] - a[0]) * (c[1] - a[1])) -
		    ((b[1] - a[1]) * (c[0] - a[0]));
	double d2 = ((b[0] - a[0]) * (d[1] - a[1])) -
		    ((b[1] - a[1]) * (d[0] - a[0]));
	double d3 = ((d[0] - c[0]) * (a[1] - c[1])) -
		    ((d[1] - c[1]) * (a[0] - c[0]));
	double d4 = ((d[0] - c[0]) * (b[1] - c[1])) -
		    ((d[1] - c[1]) * (b[0] - c[0]));

	return d1 * d2 < 0 && d3 * d4 < 0;
}

// The distance between segments a-b and c-d, a point between their
// nearest points into at.
static double seg_seg(const double a[2], const double b[2], const double c[2],
		      const double d[2], double at[2])
{
	const double *p[4] = { a, b, c, d };
	double best = HUGE_VAL;

	if (seg_cross(a, b, c, d)) {
		double q[2];

		(void)seg_dist(a, c, d, q);
		at[0] = q[0];
		at[1] = q[1];
		return 0;
	}
	for (int i = 0; i < 4; i++) {
		double q[2];
		double e = i < 2 ? seg_dist(p[i], c, d, q) :
				   seg_dist(p[i], a, b, q);

		if (e < best) {
			best = e;
			at[0] = (p[i][0] + q[0]) / 2;
			at[1] = (p[i][1] + q[1]) / 2;
		}
	}
	return best;
}

// The distance from the segment a-b to the box c (x0 y0 x1 y1), 0 if
// they meet; a point between into at.
static double seg_box(const double a[2], const double b[2], const double c[4],
		      double at[2])
{
	const double k[8] = { c[0], c[1], c[2], c[1], c[2], c[3], c[0], c[3] };
	double best = HUGE_VAL;

	for (int i = 0; i < 2; i++) {
		const double *p = i ? b : a;

		if (p[0] >= c[0] && p[0] <= c[2] && p[1] >= c[1] &&
		    p[1] <= c[3]) {
			at[0] = p[0];
			at[1] = p[1];
			return 0;
		}
	}
	for (int i = 0; i < 4; i++) {
		double q[2];
		double e = seg_seg(a, b, &k[2 * i], &k[(2 * ((i + 1) % 4))], q);

		if (e < best) {
			best = e;
			at[0] = q[0];
			at[1] = q[1];
		}
	}
	return best;
}

// The gap between items a and c, 0 where they touch; a point between
// into at.
static double gap(const struct item *a, const struct item *c, double at[2])
{
	const double a0[2] = { a->ax, a->ay };
	const double a1[2] = { a->bx, a->by };
	const double c0[2] = { c->ax, c->ay };
	const double c1[2] = { c->bx, c->by };

	if (a->rect && c->rect) {
		const double *p = a->box;
		const double *q = c->box;
		double dx = fmax(0, fmax(q[0] - p[2], p[0] - q[2]));
		double dy = fmax(0, fmax(q[1] - p[3], p[1] - q[3]));

		at[0] = (fmax(p[0], q[0]) + fmin(p[2], q[2])) / 2;
		at[1] = (fmax(p[1], q[1]) + fmin(p[3], q[3])) / 2;
		return hypot(dx, dy);
	}
	if (a->rect || c->rect) {
		const struct item *r = a->rect ? a : c;
		const struct item *s = a->rect ? c : a;
		const double s0[2] = { s->ax, s->ay };
		const double s1[2] = { s->bx, s->by };

		return fmax(seg_box(s0, s1, r->box, at) - s->r, 0);
	}
	return fmax(seg_seg(a0, a1, c0, c1, at) - a->r - c->r, 0);
}

// The gap from the plated hole of either item to the copper of the
// other, the less; HUGE_VAL if neither has one.
static double hole_gap(const struct item *a, const struct item *c)
{
	double g = HUGE_VAL;
	double at[2];

	for (int k = 0; k < 2; k++) {
		const struct item *h = k ? c : a;
		struct item d = *h;

		if (!(h->drill > 0)) {
			continue;
		}
		d.rect = 0;
		d.ax = d.bx = (h->ax + h->bx) / 2;
		d.ay = d.by = (h->ay + h->by) / 2;
		d.r = h->drill / 2;
		g = fmin(g, gap(&d, k ? a : c, at));
	}
	return g;
}

// The gap from the disk (x, y, r) to item c.
static double disk_gap(const struct item *c, double x, double y, double r)
{
	struct item d;
	double at[2];

	memset(&d, 0, sizeof d);
	d.ax = d.bx = x;
	d.ay = d.by = y;
	d.r = r;
	return gap(&d, c, at);
}

// Whether items a and c share a layer.
static int same_layer(const struct item *a, const struct item *c)
{
	return a->layer < 0 || c->layer < 0 || a->layer == c->layer;
}

// ---- The pieces of copper and what joins

static void add(struct check *ck, struct item t)
{
	if (t.rect) {
		t.box[0] = t.ax;
		t.box[1] = t.ay;
		t.box[2] = t.bx;
		t.box[3] = t.by;
	} else {
		t.box[0] = fmin(t.ax, t.bx) - t.r;
		t.box[1] = fmin(t.ay, t.by) - t.r;
		t.box[2] = fmax(t.ax, t.bx) + t.r;
		t.box[3] = fmax(t.ay, t.by) + t.r;
	}
	ck->it = pcb_grow(ck->it, ck->nit, sizeof *ck->it);
	ck->it[ck->nit++] = t;
}

// The item of pad k of part q.
static struct item pad_item(const struct check *ck, size_t q, size_t k)
{
	const struct pcb_part *p = &ck->b.part[q];
	struct item t;
	struct pcb_spot s;
	double xy[4];

	memset(&t, 0, sizeof t);
	pcb_spot(&ck->b, p, k, &s);
	t.kind = PAD;
	t.net = pcb_net_of(&ck->b, q, k);
	t.layer = s.layer;
	t.line = p->line;
	t.part = q;
	t.pad = k;
	t.drill = s.layer < 0 ? s.drill : 0;
	if (pcb_spot_oval(&s, xy, &t.r)) {
		t.ax = xy[0];
		t.ay = xy[1];
		t.bx = xy[2];
		t.by = xy[3];
	} else {
		t.rect = 1;
		t.ax = s.x - (s.w / 2);
		t.ay = s.y - (s.h / 2);
		t.bx = s.x + (s.w / 2);
		t.by = s.y + (s.h / 2);
	}
	return t;
}

// The pieces of copper: each pad, track segment and via.
static void gather(struct check *ck)
{
	const struct pcb *b = &ck->b;

	ck->padbase = pcb_alloc((b->npart + 1) * sizeof *ck->padbase);
	for (size_t q = 0; q < b->npart; q++) {
		ck->padbase[q] = ck->nit;
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			add(ck, pad_item(ck, q, k));
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; j < t->n; j++) {
			struct item s;

			memset(&s, 0, sizeof s);
			s.kind = SEG;
			s.net = t->net;
			s.layer = t->layer;
			s.line = t->line;
			s.ax = t->xy[(2 * j) - 2];
			s.ay = t->xy[(2 * j) - 1];
			s.bx = t->xy[2 * j];
			s.by = t->xy[(2 * j) + 1];
			s.r = t->w / 2;
			s.track = i;
			s.seg = j;
			add(ck, s);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		struct item s;

		memset(&s, 0, sizeof s);
		s.kind = VIA;
		s.net = v->net;
		s.layer = -1;
		s.line = v->line;
		s.ax = s.bx = v->x;
		s.ay = s.by = v->y;
		s.r = v->dia / 2;
		s.drill = v->drill;
		s.via = i;
		add(ck, s);
	}
}

static size_t find(const struct check *ck, size_t i)
{
	while (ck->up[i] != i) {
		ck->up[i] = ck->up[ck->up[i]];
		i = ck->up[i];
	}
	return i;
}

static void join(const struct check *ck, size_t a, size_t c)
{
	a = find(ck, a);
	c = find(ck, c);
	if (a != c) {
		ck->up[a] = c;
	}
}

// Whether pads a and c are of one tie record of one part: its own
// copper joins them, of two nets.
static int tied(const struct check *ck, const struct item *a,
		const struct item *c)
{
	const struct fp *f = ck->b.part[a->part].fp;

	return a->kind == PAD && c->kind == PAD && a->part == c->part &&
	       f->pad[a->pad].tie && f->pad[a->pad].tie == f->pad[c->pad].tie;
}

// Whether copper c, a segment of a track or a via, joins pad a: they
// overlap, and soundly, not by a graze or a nick of a corner: their
// overlap holds a disk half as wide as the narrower of the two (the
// pad's narrow side, the track's width, the via's diameter).
static int joins_pad(struct item a, struct item c)
{
	double side = a.rect ? fmin(a.bx - a.ax, a.by - a.ay) : 2 * a.r;
	double in = fmin(side, 2 * c.r) / 4;
	double at[2];

	if (a.rect) {
		a.box[0] += in;
		a.box[1] += in;
		a.box[2] -= in;
		a.box[3] -= in;
	} else {
		a.r -= in;
	}
	c.r -= in;
	return gap(&a, &c, at) <= TOUCH;
}

// Checks items a and c of one net against each other: they join where
// they touch, but a pad and a track or via that only graze it
// (joins_pad), kept for net_pieces; a via keeps rule viagap from a
// soldered pad.
static void same_net(struct check *ck, size_t a, size_t c, double g,
		     const double at[2])
{
	const struct item *x = &ck->it[a];
	const struct item *y = &ck->it[c];
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	if (g <= TOUCH && (x->kind == PAD) != (y->kind == PAD) &&
	    !(x->kind == PAD ? joins_pad(*x, *y) : joins_pad(*y, *x))) {
		ck->graze = pcb_grow((void *)ck->graze, ck->ngraze,
				     sizeof *ck->graze);
		ck->graze[ck->ngraze][0] = x->kind == PAD ? a : c;
		ck->graze[ck->ngraze++][1] = x->kind == PAD ? c : a;
	} else if (g <= TOUCH) {
		join(ck, a, c);
	}
	if (x->kind == PAD) {
		const struct item *t = x;

		x = y;
		y = t;
	}
	if (x->kind == VIA && y->kind == PAD &&
	    pcb_soldered(&ck->b.part[y->part], y->pad) &&
	    g < ck->b.viagap - SLACK) {
		fault(ck, x->line, at[0], at[1],
		      "%s is %.3f mm from the soldered %s (line %d), under "
		      "rule viagap %.3f",
		      item_name(ck, (size_t)(x - ck->it), n1), g,
		      item_name(ck, (size_t)(y - ck->it), n2), y->line,
		      ck->b.viagap);
	}
}

// Checks items a and c of a pair near each other on one layer.
static void pair(struct check *ck, size_t a, size_t c)
{
	const struct item *x = &ck->it[a];
	const struct item *y = &ck->it[c];
	double at[2];
	double g = 0;
	double d = 0;
	double h = 0;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	if (!same_layer(x, y) ||
	    (x->kind == SEG && y->kind == SEG && x->track == y->track)) {
		if (x->kind == SEG && y->kind == SEG && x->track == y->track) {
			join(ck, a, c);
		}
		return;
	}
	g = gap(x, y, at);
	if (x->kind == PAD && y->kind == PAD && x->part == y->part) {
		// The footprint's own: pads of one pin join where they touch.
		if (g <= TOUCH && x->net == y->net && x->net >= 0) {
			join(ck, a, c);
		}
		return;
	}
	if (x->net == y->net && x->net >= 0) {
		same_net(ck, a, c, g, at);
		return;
	}
	if (tied(ck, x, y)) {
		return;
	}
	(void)item_name(ck, a, n1);
	(void)item_name(ck, c, n2);
	if (g <= TOUCH) {
		fault(ck, y->line, at[0], at[1], "%s touches %s (line %d)", n2,
		      n1, x->line);
		return;
	}
	d = fmax(x->net >= 0 ? ck->b.net[x->net].clearance : ck->b.clearance,
		 y->net >= 0 ? ck->b.net[y->net].clearance : ck->b.clearance);
	if (g < d - SLACK) {
		fault(ck, y->line, at[0], at[1],
		      "%s is %.3f mm from %s (line %d), under the clearance "
		      "%.3f",
		      n2, g, n1, x->line, d);
	}
	h = hole_gap(x, y);
	if (h < ck->b.holegap - SLACK) {
		fault(ck, y->line, at[0], at[1],
		      "%s is %.3f mm from %s (line %d) hole to copper, under "
		      "rule holegap %.3f",
		      n2, h, n1, x->line, ck->b.holegap);
	}
}

// The items, for the sort by their boxes' left sides.
static const struct item *sorting;

static int by_left(const void *lhs, const void *rhs)
{
	const struct item *a = &sorting[*(const size_t *)lhs];
	const struct item *c = &sorting[*(const size_t *)rhs];

	return (a->box[0] > c->box[0]) - (a->box[0] < c->box[0]);
}

// Checks every pair of items near enough to matter: sorted by their
// boxes' left sides, each against those after it that start before its
// box, grown by the farthest rule, ends.
static void pairs(struct check *ck)
{
	size_t *o = pcb_alloc((ck->nit + 1) * sizeof *o);

	for (size_t i = 0; i < ck->nit; i++) {
		o[i] = i;
	}
	sorting = ck->it;
	qsort(o, ck->nit, sizeof *o, by_left);
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *x = &ck->it[o[i]];

		for (size_t j = i + 1; j < ck->nit; j++) {
			const struct item *y = &ck->it[o[j]];

			if (y->box[0] > x->box[2] + ck->reach) {
				break;
			}
			if (y->box[1] <= x->box[3] + ck->reach &&
			    x->box[1] <= y->box[3] + ck->reach) {
				pair(ck, o[i] < o[j] ? o[i] : o[j],
				     o[i] < o[j] ? o[j] : o[i]);
			}
		}
	}
	free(o);
}

// Joins the pads of each pin a footprint's joined record names.
static void joined_pins(const struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			for (size_t m = k + 1;
			     p->fp->pad[k].joined && m < p->fp->npad; m++) {
				if (!strcmp(p->fp->pad[k].name,
					    p->fp->pad[m].name)) {
					join(ck, ck->padbase[q] + k,
					     ck->padbase[q] + m);
				}
			}
		}
	}
}

// Whether (x, y) lies inside the polygon xy of n corners.
static int in_poly(const double *xy, size_t n, double x, double y)
{
	int in = 0;

	for (size_t i = 0, j = n - 1; i < n; j = i++) {
		const double *a = &xy[2 * i];
		const double *c = &xy[2 * j];

		if ((a[1] > y) != (c[1] > y) &&
		    x < ((c[0] - a[0]) * (y - a[1]) / (c[1] - a[1])) + a[0]) {
			in = !in;
		}
	}
	return in;
}

// What r is: a pour or a plane.
static const char *kind_word(const struct pcb_pour *r)
{
	return r->plane ? "plane" : "pour";
}

// The end of the piece of the clean set s whose outline is ring i: the
// ring after its last hole.
static size_t piece_end(const struct pg_set *s, size_t i)
{
	size_t e = i + 1;

	while (e < s->n && s->r[e].hole) {
		e++;
	}
	return e;
}

// Joins each kept piece of pour i to each kept piece of pour j that it
// overlaps.
static void join_overlaps(struct check *ck, size_t i, size_t j)
{
	const struct pg_set *u = &ck->pours[i].cut;
	const struct pg_set *v = &ck->pours[j].cut;

	for (size_t a = 0; a < u->n; a = piece_end(u, a)) {
		struct pg_set pa = { &u->r[a], piece_end(u, a) - a, 1 };
		const int64_t *ba = u->r[a].box;

		if (!ck->pours[i].kept[u->r[a].piece]) {
			continue;
		}
		for (size_t c = 0; c < v->n; c = piece_end(v, c)) {
			struct pg_set pc = { &v->r[c], piece_end(v, c) - c, 1 };
			const int64_t *bc = v->r[c].box;
			struct pg_set both;

			if (!ck->pours[j].kept[v->r[c].piece] ||
			    ba[0] >= bc[2] || bc[0] >= ba[2] ||
			    ba[1] >= bc[3] || bc[1] >= ba[3]) {
				continue;
			}
			both = pg_op(&pa, &pc, PG_COMMON);
			if (both.n) {
				join(ck, ck->pbase[i] + u->r[a].piece,
				     ck->pbase[j] + v->r[c].piece);
			}
			pg_free(&both);
		}
	}
}

// Joins the pieces of pour i to what of its net they touch: its pads
// (pcb_pad_pieces), vias, and the tracks of its layer; tells each pad
// joined by fewer spokes than the rule.
static void join_pour(struct check *ck, size_t i)
{
	const struct pcb *b = &ck->b;
	const struct pcb_pour *r = &b->pour[i];
	const struct pcb_area *a = &ck->pours[i];
	const struct pcb_net *t = &b->net[r->net];
	char *on = pcb_alloc(a->cut.npiece + 1);

	for (size_t j = 0; j < t->nend; j++) {
		const struct pcb_end *e = &t->end[j];
		struct pcb_spot s;

		if (!b->part[e->part].placed) {
			continue;
		}
		memset(on, 0, a->cut.npiece + 1);
		pcb_pad_pieces(b, &a->cut, r->layer, *e, on);
		for (size_t p = 0; p < a->cut.npiece; p++) {
			if (on[p] && a->kept[p]) {
				join(ck, ck->padbase[e->part] + e->pad,
				     ck->pbase[i] + p);
			}
		}
		pcb_spot(b, &b->part[e->part], e->pad, &s);
		if (pcb_spoked(b, r, e->part, e->pad) &&
		    in_poly(r->xy, r->n, s.x, s.y)) {
			int n = pcb_spokes_joined(b, r, a, e->part, e->pad);
			char nm[NAME_LEN];

			if (n < b->spokes) {
				fault(ck, r->line, s.x, s.y,
				      "%s joins the %s by %d spoke%s, under "
				      "rule spokes %d: a starved thermal",
				      item_name(ck,
						ck->padbase[e->part] + e->pad,
						nm),
				      kind_word(r), n, n == 1 ? "" : "s",
				      b->spokes);
			}
		}
	}
	free(on);
	for (size_t k = 0; k < ck->nit; k++) {
		const struct item *x = &ck->it[k];
		double len = hypot(x->bx - x->ax, x->by - x->ay);
		size_t steps = x->kind == SEG ? (size_t)(len / STEP) + 1 : 0;

		if (x->net != r->net || x->kind == PAD ||
		    (x->kind == SEG && x->layer != r->layer)) {
			continue;
		}
		for (size_t s = 0; s <= steps; s++) {
			double f = steps ? (double)s / (double)steps : 0;
			long p = pg_piece_at(&a->cut,
					     x->ax + (f * (x->bx - x->ax)),
					     x->ay + (f * (x->by - x->ay)));

			if (p >= 0 && a->kept[p]) {
				join(ck, k, ck->pbase[i] + (size_t)p);
			}
		}
	}
}

// Fills the pours, joins them, and tells a pour that keeps no copper.
static void pours(struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t n = ck->nit;

	ck->pours = pcb_pours(b);
	ck->pbase = pcb_alloc((b->npour + 1) * sizeof *ck->pbase);
	for (size_t i = 0; i < b->npour; i++) {
		ck->pbase[i] = n;
		n += ck->pours[i].cut.npiece;
	}
	ck->nnode = n;
	ck->up = pcb_alloc((n + 1) * sizeof *ck->up);
	for (size_t i = 0; i < n; i++) {
		ck->up[i] = i;
	}
	for (size_t i = 0; i < b->npour; i++) {
		size_t kept = 0;

		for (size_t p = 0; p < ck->pours[i].cut.npiece; p++) {
			kept += ck->pours[i].kept[p] != 0;
		}
		if (!kept) {
			printf("%s:%d: note: the %s of %s keeps no copper\n",
			       b->file, b->pour[i].line, kind_word(&b->pour[i]),
			       b->net[b->pour[i].net].name);
		}
		for (size_t j = 0; j < i; j++) {
			if (b->pour[j].net == b->pour[i].net &&
			    b->pour[j].layer == b->pour[i].layer) {
				join_overlaps(ck, j, i);
			}
		}
	}
}

// ---- The nets

// The item of end j of net t, or nit if its part is not placed.
static size_t end_item(const struct check *ck, const struct pcb_net *t,
		       size_t j)
{
	const struct pcb_end *e = &t->end[j];

	return ck->b.part[e->part].placed ? ck->padbase[e->part] + e->pad :
					    ck->nit;
}

// Of the first graze (joins_pad) from the piece of root r to another
// piece: adds "; a track (via) only grazes pad PART.PIN (REF)" to msg,
// of size n, and puts its place in at, the point of the copper nearest
// the pad's middle.
static void graze_said(const struct check *ck, size_t r, char *msg, size_t n,
		       double at[2])
{
	for (size_t g = 0; g < ck->ngraze; g++) {
		const struct item *a = &ck->it[ck->graze[g][0]];
		const struct item *c = &ck->it[ck->graze[g][1]];
		const struct pcb_part *p = &ck->b.part[a->part];
		const double mid[2] = { (a->ax + a->bx) / 2,
					(a->ay + a->by) / 2 };
		size_t m = strlen(msg);

		if ((find(ck, ck->graze[g][0]) == r) ==
		    (find(ck, ck->graze[g][1]) == r)) {
			continue;
		}
		(void)seg_dist(mid, (const double[2]){ c->ax, c->ay },
			       (const double[2]){ c->bx, c->by }, at);
		(void)snprintf(msg + m, n - m,
			       "; %s only grazes pad %s.%s (%s)",
			       c->kind == VIA ? "a via" : "a track", p->name,
			       p->fp->pad[a->pad].name, pcb_ref(p));
		return;
	}
}

// Tells net t if its pads are not all joined: each piece of its copper
// but the one of the most pads, by its first pad and how many it has,
// and a graze that would join it (graze_said).
static void net_pieces(struct check *ck, const struct pcb_net *t)
{
	size_t *size = pcb_alloc((ck->nnode + 1) * sizeof *size);
	size_t most = ck->nnode;
	char nm[NAME_LEN];

	for (size_t j = 0; j < t->nend; j++) {
		size_t i = end_item(ck, t, j);
		size_t r = i < ck->nit ? find(ck, i) : ck->nnode;

		size[r] += i < ck->nit;
		if (i < ck->nit &&
		    (most == ck->nnode || size[r] > size[most])) {
			most = r;
		}
	}
	for (size_t j = 0; j < t->nend; j++) {
		size_t i = end_item(ck, t, j);
		size_t r = i < ck->nit ? find(ck, i) : ck->nnode;
		const struct item *x = &ck->it[i < ck->nit ? i : 0];
		char msg[MSG_LEN];
		double at[2];

		if (i == ck->nit || r == most || !size[r]) {
			continue;
		}
		at[0] = (x->ax + x->bx) / 2;
		at[1] = (x->ay + x->by) / 2;
		if (size[r] == 1) {
			(void)snprintf(msg, sizeof msg,
				       "%s joins no other pad of its net",
				       item_name(ck, i, nm));
		} else {
			(void)snprintf(msg, sizeof msg,
				       "%s and the %zu pads its copper joins "
				       "join none of the rest of its net",
				       item_name(ck, i, nm), size[r] - 1);
		}
		graze_said(ck, r, msg, sizeof msg, at);
		fault(ck, x->line, at[0], at[1], "%s", msg);
		size[r] = 0; // Told.
	}
	free(size);
}

// Tells each net whose pads are not all joined, and each track and via
// joining none of its net's pads.
static void nets(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char *pad = pcb_alloc(ck->nnode + 1);
	char nm[NAME_LEN];

	for (size_t i = 0; i < ck->nit; i++) {
		if (ck->it[i].kind == PAD && ck->it[i].net >= 0) {
			pad[find(ck, i)] = 1;
		}
	}
	for (size_t n = 0; n < b->nnet; n++) {
		net_pieces(ck, &b->net[n]);
	}
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *x = &ck->it[i];

		if (x->kind != PAD && !pad[find(ck, i)] &&
		    (x->kind == VIA || x->seg == 1)) {
			fault(ck, x->line, x->ax, x->ay,
			      "%s joins none of its net's pads",
			      item_name(ck, i, nm));
		}
	}
	free(pad);
}

// Whether the point (x, y), an end of segment item s, touches copper
// other than its own track: another item on its layer, or a pour's
// kept piece.
static int end_meets(const struct check *ck, const struct item *s, double x,
		     double y)
{
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *o = &ck->it[i];

		if ((o->kind == SEG && o->track == s->track) ||
		    !same_layer(o, s) || x < o->box[0] - TOUCH ||
		    x > o->box[2] + TOUCH || y < o->box[1] - TOUCH ||
		    y > o->box[3] + TOUCH) {
			continue;
		}
		if (disk_gap(o, x, y, 0) <= TOUCH) {
			return 1;
		}
	}
	for (size_t i = 0; i < ck->b.npour; i++) {
		long p = ck->b.pour[i].layer == s->layer ?
				 pg_piece_at(&ck->pours[i].cut, x, y) :
				 -1;

		if (p >= 0 && ck->pours[i].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Tells each track end that touches no other copper, and each track
// narrower than its net's least width.
static void tracks(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];

	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *s = &ck->it[i];
		const struct pcb_track *t = NULL;
		const struct pcb_net *n = NULL;

		if (s->kind != SEG) {
			continue;
		}
		t = &b->track_[s->track];
		n = &b->net[t->net];
		if (s->seg == 1 && !end_meets(ck, s, s->ax, s->ay)) {
			fault(ck, s->line, s->ax, s->ay,
			      "%s starts on no copper", item_name(ck, i, nm));
		}
		if (s->seg + 1 == t->n && !end_meets(ck, s, s->bx, s->by)) {
			fault(ck, s->line, s->bx, s->by, "%s ends on no copper",
			      item_name(ck, i, nm));
		}
		if (s->seg == 1 && t->w < n->minwidth - SLACK) {
			fault(ck, s->line, s->ax, s->ay,
			      "%s is %.3f mm wide, under its least %.3f",
			      item_name(ck, i, nm), t->w, n->minwidth);
		}
	}
}

// ---- Holes, edge and mask

// Tells copper within rule holegap of an unplated hole, and copper
// within rule edge of the edge.
static void holes_and_edge(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];

	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *x = &ck->it[i];
		double at[2];
		double d =
			x->rect ?
				pcb_edge_dist(b, 1, x->box, 0, at) :
				pcb_edge_dist(b, 0,
					      (const double[4]){ x->ax, x->ay,
								 x->bx, x->by },
					      x->r, at);

		if (d < b->edge - SLACK &&
		    !(x->kind == PAD && b->part[x->part].overedge)) {
			fault(ck, x->line, at[0], at[1],
			      "%s is %.3f mm from the edge, under rule edge "
			      "%.3f",
			      item_name(ck, i, nm), d, b->edge);
		}
		for (size_t q = 0; q < b->npart; q++) {
			const struct pcb_part *p = &b->part[q];

			for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
				struct pcb_disk h;
				double g = 0;

				pcb_npth_at(p, k, &h);
				g = disk_gap(x, h.x, h.y, h.r);
				if (g < b->holegap - SLACK) {
					fault(ck, x->line, h.x, h.y,
					      "%s is %.3f mm from the unplated "
					      "hole of %s (%s), under rule "
					      "holegap %.3f",
					      item_name(ck, i, nm), g, p->name,
					      pcb_ref(p), b->holegap);
				}
			}
		}
	}
}

// Tells drills under the fab's least, rings too narrow, and drills
// nearer than rule drillgap.
static void drills(struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t n = 0;
	struct pcb_drill *d = pcb_drills(b, &n);

	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		if (v->drill < b->drillmin - SLACK ||
		    (v->dia - v->drill) / 2 < b->viaring - SLACK) {
			fault(ck, v->line, v->x, v->y,
			      "a via of %s, %.3f drilled %.3f, under rule drill "
			      "%.3f or viaring %.3f",
			      b->net[v->net].name, v->dia, v->drill,
			      b->drillmin, b->viaring);
		}
	}
	for (size_t i = 0; i < n; i++) {
		const struct pcb_part *p = &b->part[d[i].q];
		int line = d[i].via >= 0 ? b->via[d[i].via].line : p->line;

		if (d[i].via < 0 && !d[i].npth) {
			struct pcb_spot s;

			pcb_spot(b, p, d[i].k, &s);
			if (s.drill < b->drillmin - SLACK ||
			    (fmin(s.w, s.h) - s.drill) / 2 < b->ring - SLACK) {
				fault(ck, line, s.x, s.y,
				      "the hole of pad %s.%s (%s), drilled "
				      "%.3f in %.3f, under rule drill %.3f or "
				      "ring %.3f",
				      p->name, p->fp->pad[d[i].k].name,
				      pcb_ref(p), s.drill, fmin(s.w, s.h),
				      b->drillmin, b->ring);
			}
		}
		if (d[i].npth && d[i].d < b->unplated - SLACK) {
			fault(ck, line, d[i].x, d[i].y,
			      "the unplated hole of %s (%s), %.3f, under rule "
			      "unplated %.3f",
			      p->name, pcb_ref(p), d[i].d, b->unplated);
		}
		for (size_t j = i + 1; j < n; j++) {
			double w = hypot(d[i].x - d[j].x, d[i].y - d[j].y) -
				   (d[i].d / 2) - (d[j].d / 2);
			int lj = d[j].via >= 0 ? b->via[d[j].via].line :
						 b->part[d[j].q].line;

			if (w < b->drillgap - SLACK) {
				fault(ck, lj, d[j].x, d[j].y,
				      "a drill %.3f mm from the drill at %.3f "
				      "%.3f (line %d), under rule drillgap %.3f",
				      w, d[i].x, d[i].y, line, b->drillgap);
			}
		}
	}
	free(d);
}

// The mask opening of pad item x, of its shape (pcb_opening): the pad
// grown by its mask on each side, a box or a round one.
static struct item opening(const struct check *ck, const struct item *x)
{
	struct item o = *x;
	double m = ck->b.part[x->part].fp->pad[x->pad].mask;

	if (o.rect) {
		o.ax -= m;
		o.ay -= m;
		o.bx += m;
		o.by += m;
		o.box[0] = o.ax;
		o.box[1] = o.ay;
		o.box[2] = o.bx;
		o.box[3] = o.by;
	} else {
		o.r += m;
		for (int i = 0; i < 4; i++) {
			o.box[i] += i < 2 ? -m : m;
		}
	}
	return o;
}

// Tells mask openings nearer each other than rule maskweb (but of the
// pads of one pin of a part), and an opening nearer a via.
static void mask(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (int side = 0; side < 2; side++) {
		for (size_t i = 0; i < ck->nit; i++) {
			const struct item *x = &ck->it[i];
			struct pcb_end e = { x->part, x->pad };
			struct item ox;
			double o[4];

			if (x->kind != PAD || !pcb_opening(b, e, side, o)) {
				continue;
			}
			ox = opening(ck, x);
			for (size_t j = i + 1; j < ck->nit; j++) {
				const struct item *y = &ck->it[j];
				struct pcb_end f = { y->part, y->pad };
				double p[4];
				double at[2];
				double g = 0;

				if (y->kind == VIA && y->net == x->net) {
					continue; // Rule viagap's.
				}
				if (y->kind == VIA) {
					g = gap(&ox, y, at);
				} else if (y->kind != PAD ||
					   !pcb_opening(b, f, side, p) ||
					   (y->part == x->part &&
					    !strcmp(b->part[x->part]
							    .fp->pad[x->pad]
							    .name,
						    b->part[y->part]
							    .fp->pad[y->pad]
							    .name))) {
					continue;
				} else {
					struct item oy = opening(ck, y);

					g = gap(&ox, &oy, at);
				}
				if (g < b->maskweb - SLACK &&
				    !(x->net == y->net && x->net >= 0 &&
				      g <= 0)) {
					fault(ck, y->line, y->ax, y->ay,
					      "the mask web from %s to %s (line "
					      "%d) is %.3f mm, under rule "
					      "maskweb %.3f",
					      item_name(ck, j, n2),
					      item_name(ck, i, n1), x->line, g,
					      b->maskweb);
				}
			}
		}
	}
}

// ---- Parts

// Tells a courtyard of another part, a via, or a track on an outer
// layer not of the hole's net n, in the keep-out d of a hole of part h.
static void keep_of(struct check *ck, size_t h, const struct pcb_disk *d, int n)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[h];
	char nm[NAME_LEN];

	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *q = &b->part[o];

		if (o != h && q->placed && !q->fp->nocourt &&
		    pcb_court_dist(q, d->x, d->y) < d->r - SLACK) {
			fault(ck, q->line, d->x, d->y,
			      "the courtyard of %s (%s) is in the keep-out of "
			      "the screw hole of %s (%s)",
			      q->name, pcb_ref(q), p->name, pcb_ref(p));
		}
	}
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *x = &ck->it[i];
		int outer = x->layer == 0 || x->layer + 1 == (int)b->nlayer;

		if ((x->kind == VIA ||
		     (x->kind == SEG && outer && (n < 0 || x->net != n))) &&
		    disk_gap(x, d->x, d->y, d->r) <= 0) {
			fault(ck, x->line, d->x, d->y,
			      "%s is in the keep-out of the screw hole of %s "
			      "(%s)",
			      item_name(ck, i, nm), p->name, pcb_ref(p));
		}
	}
}

// Tells a pin of a net tie's tie record on no net, or on the net of
// another pin of the record (pcbfp(5)).
static void ties(struct check *ck, size_t q)
{
	const struct pcb_part *p = &ck->b.part[q];
	const struct fp *f = p->fp;
	char n1[NAME_LEN];

	for (size_t k = 0; k < f->npad; k++) {
		int n = pcb_net_of(&ck->b, q, k);
		int twice = 0;

		for (size_t m = 0; f->pad[k].tie && m < f->npad; m++) {
			twice |= f->pad[m].tie == f->pad[k].tie &&
				 strcmp(f->pad[m].name, f->pad[k].name) != 0 &&
				 pcb_net_of(&ck->b, q, m) == n;
		}
		if (f->pad[k].tie && (n < 0 || twice)) {
			const struct item *x = &ck->it[ck->padbase[q] + k];

			fault(ck, p->line, x->ax, x->ay,
			      "%s, of a net tie, is on %s",
			      item_name(ck, ck->padbase[q] + k, n1),
			      n < 0 ? "no net" :
				      "the net of another pin it ties");
		}
	}
}

// Whether an overlap statement lets the courtyards of parts q and o
// overlap.
static int overlap_allowed(const struct pcb *b, size_t q, size_t o)
{
	for (size_t i = 0; i < b->noverlap; i++) {
		const struct pcb_overlap *v = &b->overlap[i];

		if ((v->a == q && v->c == o) || (v->a == o && v->c == q)) {
			return 1;
		}
	}
	return 0;
}

// Tells overlapping courtyards of one side, courtyards past the edge,
// and what is in the keep-out of a screw hole.
static void parts(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed) {
			continue;
		}
		for (size_t o = 0; o < q; o++) {
			const struct pcb_part *r = &b->part[o];

			if (r->placed && r->bottom == p->bottom &&
			    !overlap_allowed(b, q, o) &&
			    pcb_courts_meet(p, r, SLACK)) {
				fault(ck, p->line, p->x, p->y,
				      "the courtyard of %s (%s) overlaps that "
				      "of %s (%s, line %d)",
				      p->name, pcb_ref(p), r->name, pcb_ref(r),
				      r->line);
			}
		}
		for (size_t i = 0; !p->overedge && i < pcb_ncourt(p); i++) {
			struct fp_court c = pcb_court_piece(p, i);
			double at[2];
			const double s[4] = { c.v[0], c.v[1], c.v[0], c.v[1] };
			double d = c.round ?
					   pcb_edge_dist(b, 0, s, c.v[2], at) :
					   pcb_edge_dist(b, 1, c.v, 0, at);

			if (d < -SLACK) {
				fault(ck, p->line, at[0], at[1],
				      "the courtyard of %s (%s) is past the edge",
				      p->name, pcb_ref(p));
			}
		}
		ties(ck, q);
		for (size_t k = 0; k < p->fp->npad; k++) {
			struct pcb_disk d;

			if (pcb_keepout(b, p, k, &d)) {
				keep_of(ck, q, &d, pcb_net_of(b, q, k));
			}
		}
		for (size_t k = 0; k < p->fp->nnpth; k++) {
			struct pcb_disk d;

			if (pcb_npth_keepout(p, k, &d)) {
				keep_of(ck, q, &d, -1);
			}
		}
	}
}

// Whether item x comes into the polygon xy of n corners.
static int in_area(const struct item *x, const double *xy, size_t n)
{
	const double a[2] = { x->ax, x->ay };
	const double c[2] = { x->bx, x->by };

	if (in_poly(xy, n, x->ax, x->ay) || in_poly(xy, n, x->bx, x->by)) {
		return 1;
	}
	for (size_t i = 0; i < n; i++) {
		double at[2];

		if (seg_seg(a, c, &xy[2 * i], &xy[2 * ((i + 1) % n)], at) <
		    x->r) {
			return 1;
		}
	}
	return 0;
}

// Tells each track or via in a footprint's keepout area forbidding it.
static void keepouts(struct check *ck)
{
	size_t n = 0;
	struct pcb_rulearea *a = pcb_ruleareas(&ck->b, &n);
	char nm[NAME_LEN];

	for (size_t k = 0; k < n; k++) {
		const struct pcb_part *p = &ck->b.part[a[k].part];

		for (size_t i = 0; i < ck->nit; i++) {
			const struct item *x = &ck->it[i];
			int forbid = x->kind == SEG ? PCB_KEEP_TRACKS :
				     x->kind == VIA ? PCB_KEEP_VIAS :
						      0;

			if ((a[k].forbid & forbid) &&
			    (a[k].layer < 0 || x->layer < 0 ||
			     x->layer == a[k].layer) &&
			    in_area(x, a[k].xy, a[k].n)) {
				fault(ck, x->line, x->ax, x->ay,
				      "%s is in the keepout of %s (%s), %s:%d",
				      item_name(ck, i, nm), p->name, pcb_ref(p),
				      a[k].fp->path, a[k].line);
			}
		}
	}
	pcb_free_ruleareas(a, n);
}

// ---- The silkscreen

// What stroke s draws, for a message, into buf.
static const char *ink_name(const struct check *ck, const struct pcb_stroke *s,
			    char *buf)
{
	const struct pcb *b = &ck->b;

	if (s->part < b->npart) {
		const struct pcb_part *p = &b->part[s->part];

		(void)snprintf(buf, NAME_LEN, "the %s of %s (%s)",
			       s->ref ? "designator" : "silkscreen", p->name,
			       pcb_ref(p));
	} else {
		(void)snprintf(buf, NAME_LEN, "the %s",
			       s->ref ? "text" : "silk line");
	}
	return buf;
}

// Whether strokes s and t are of one thing: one part's own silk, one
// designator, or one statement.
static int one_thing(const struct pcb_stroke *s, const struct pcb_stroke *t)
{
	return s->part == t->part && s->ref == t->ref && s->line == t->line;
}

// Tells ink within rule silkgap of each mask opening and unplated hole
// of its side.
static void ink_on_pads(struct check *ck, const struct pcb_stroke *s)
{
	const struct pcb *b = &ck->b;
	const double a[2] = { s->x0, s->y0 };
	const double c[2] = { s->x1, s->y1 };
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	struct item ink;

	memset(&ink, 0, sizeof ink);
	ink.ax = s->x0;
	ink.ay = s->y0;
	ink.bx = s->x1;
	ink.by = s->y1;
	ink.r = s->w / 2;
	for (size_t i = 0; i < ck->nit; i++) {
		struct item x = ck->it[i];
		struct pcb_end e = { x.part, x.pad };
		double o[4];
		double at[2];
		double g = 0;

		if (x.kind != PAD || !pcb_opening(b, e, s->bottom, o)) {
			continue;
		}
		// The opening: the pad grown by the mask's growth, round
		// about a round pad.
		if (x.rect) {
			memcpy(x.box, o, sizeof o);
		} else {
			x.r += (o[2] - o[0] - (x.box[2] - x.box[0])) / 2;
		}
		g = gap(&ink, &x, at);
		if (g < b->silkgap - SLACK) {
			fault(ck, s->line, at[0], at[1],
			      "%s comes within rule silkgap %.3f of the mask "
			      "opening of %s",
			      ink_name(ck, s, n1), b->silkgap,
			      item_name(ck, i, n2));
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
			struct pcb_disk h;
			double at[2];
			double g = 0;

			pcb_npth_at(p, k, &h);
			g = seg_dist((const double[2]){ h.x, h.y }, a, c, at) -
			    h.r - (s->w / 2);
			if (g < b->silkgap - SLACK) {
				fault(ck, s->line, at[0], at[1],
				      "%s comes within rule silkgap %.3f of the "
				      "unplated hole of %s (%s)",
				      ink_name(ck, s, n1), b->silkgap, p->name,
				      pcb_ref(p));
			}
		}
	}
}

// The gap from the filled polygon s (a clean set) to item x, 0 where
// they meet: from the edges of its rings, or 0 with the point (px, py)
// of x inside it.
static double fill_gap(const struct pg_set *s, const struct item *x, double px,
		       double py, double at[2])
{
	double best = HUGE_VAL;

	if (pg_piece_at(s, px, py) >= 0) {
		at[0] = px;
		at[1] = py;
		return 0;
	}
	for (size_t r = 0; r < s->n; r++) {
		double *xy = pg_ring_xy(&s->r[r]);

		for (size_t k = 0; k < s->r[r].n; k++) {
			struct item e;
			double q[2];
			double g = 0;

			memset(&e, 0, sizeof e);
			e.ax = xy[2 * k];
			e.ay = xy[(2 * k) + 1];
			e.bx = xy[(2 * k) + 2];
			e.by = xy[(2 * k) + 3];
			g = gap(&e, x, q);
			if (g < best) {
				best = g;
				at[0] = q[0];
				at[1] = q[1];
			}
		}
		free(xy);
	}
	return best;
}

// What fill i of part p is, for a message, into buf.
static const char *fill_name(const struct pcb_part *p, size_t i, char *buf)
{
	(void)snprintf(buf, NAME_LEN, "the silk fill of %s (%s), %s:%d",
		       p->name, pcb_ref(p), p->fp->path, p->fp->fill[i].line);
	return buf;
}

// Tells the fill s, fill i of part q, past the outline or in a cutout:
// an edge of it off the board, or a cutout's middle inside it.
static void fill_edge(struct check *ck, size_t q, size_t i,
		      const struct pg_set *s)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];
	double at[2] = { 0, 0 };
	int off = 0;

	for (size_t r = 0; !off && r < s->n; r++) {
		double *xy = pg_ring_xy(&s->r[r]);

		for (size_t k = 0; !off && k < s->r[r].n; k++) {
			off = pcb_edge_dist(b, 0, &xy[2 * k], 0, at) < -SLACK;
		}
		free(xy);
	}
	for (size_t c = 0; !off && c < b->ncut; c++) {
		at[0] = (b->cut[c][0] + b->cut[c][2]) / 2;
		at[1] = (b->cut[c][1] + b->cut[c][3]) / 2;
		off = pg_piece_at(s, at[0], at[1]) >= 0;
	}
	if (off) {
		fault(ck, b->part[q].line, at[0], at[1], "%s is off the board",
		      fill_name(&b->part[q], i, nm));
	}
}

// Tells the fill s, fill i of part q, within rule silkgap of a mask
// opening or an unplated hole of its side, as ink_on_pads a stroke.
static void fill_on_pads(struct check *ck, size_t q, size_t i,
			 const struct pg_set *s)
{
	const struct pcb *b = &ck->b;
	int bottom = b->part[q].bottom;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t j = 0; j < ck->nit; j++) {
		struct item x = ck->it[j];
		struct pcb_end e = { x.part, x.pad };
		double o[4];
		double at[2];
		double g = 0;

		if (x.kind != PAD || !pcb_opening(b, e, bottom, o)) {
			continue;
		}
		if (x.rect) {
			memcpy(x.box, o, sizeof o);
		} else {
			x.r += (o[2] - o[0] - (x.box[2] - x.box[0])) / 2;
		}
		g = fill_gap(s, &x, (o[0] + o[2]) / 2, (o[1] + o[3]) / 2, at);
		if (g < b->silkgap - SLACK) {
			fault(ck, b->part[q].line, at[0], at[1],
			      "%s comes within rule silkgap %.3f of the mask "
			      "opening of %s",
			      fill_name(&b->part[q], i, n1), b->silkgap,
			      item_name(ck, j, n2));
		}
	}
	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *p = &b->part[o];

		for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
			struct pcb_disk h;
			struct item x;
			double at[2];

			pcb_npth_at(p, k, &h);
			memset(&x, 0, sizeof x);
			x.ax = x.bx = h.x;
			x.ay = x.by = h.y;
			x.r = h.r;
			if (fill_gap(s, &x, h.x, h.y, at) <
			    b->silkgap - SLACK) {
				fault(ck, b->part[q].line, at[0], at[1],
				      "%s comes within rule silkgap %.3f of the "
				      "unplated hole of %s (%s)",
				      fill_name(&b->part[q], i, n1), b->silkgap,
				      p->name, pcb_ref(p));
			}
		}
	}
}

// Tells a designator or a text of the side of the fill s, fill i of
// part q, whose ink overlaps it.
static void fill_under_text(struct check *ck, size_t q, size_t i,
			    const struct pg_set *s,
			    const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t j = 0; j < ss->n; j++) {
		const struct pcb_stroke *t = &ss->s[j];
		struct item x;
		double at[2];

		if (!t->ref || t->bottom != b->part[q].bottom) {
			continue;
		}
		memset(&x, 0, sizeof x);
		x.ax = t->x0;
		x.ay = t->y0;
		x.bx = t->x1;
		x.by = t->y1;
		x.r = fmax((t->w / 2) - INK, 0);
		if (fill_gap(s, &x, t->x0, t->y0, at) <= TOUCH) {
			fault(ck, t->line, at[0], at[1],
			      "%s overlaps %s (line %d)", ink_name(ck, t, n1),
			      fill_name(&b->part[q], i, n2), b->part[q].line);
		}
	}
}

// Tells the fill s, fill i of part q, where it is narrower than rule
// silkwidth: of what a disk that wide inside it does not cover
// (pg_open), the longest part longer than twice the rule's width.
static void fill_width(struct check *ck, size_t q, size_t i,
		       const struct pg_set *s)
{
	const struct pcb_part *p = &ck->b.part[q];
	double w = ck->b.silkwidth;
	double best = 0;
	double wide = 0;
	double at[2] = { 0, 0 };
	char nm[NAME_LEN];
	struct pg_set open;
	struct pg_set thin;

	if (!(w > 2 * PG_CHORD)) {
		return;
	}
	// pg_open takes off up to PG_CHORD more than the disk would.
	open = pg_open(s, (w / 2) - PG_CHORD);
	thin = pg_op(s, &open, PG_DIFF);
	for (size_t k = 0; k < thin.n; k++) {
		const struct pg_ring *g = &thin.r[k];
		double *xy = NULL;
		double len = 0;
		double twice = 0;
		double most = -1;
		double mid[2] = { 0, 0 };

		if (g->hole) {
			continue;
		}
		xy = pg_ring_xy(g);
		for (size_t j = 0; j < g->n; j++) {
			const double *u = &xy[2 * j];
			double e = hypot(u[2] - u[0], u[3] - u[1]);

			len += e;
			twice += (u[0] * u[3]) - (u[2] * u[1]);
			if (e > most) {
				most = e;
				mid[0] = (u[0] + u[2]) / 2;
				mid[1] = (u[1] + u[3]) / 2;
			}
		}
		free(xy);
		if (len <= 2 * w || fabs(twice) / len < PG_CHORD ||
		    len <= best) {
			continue;
		}
		best = len;
		wide = fabs(twice) / len;
		at[0] = mid[0];
		at[1] = mid[1];
	}
	pg_free(&open);
	pg_free(&thin);
	if (best > 0) {
		fault(ck, p->line, at[0], at[1],
		      "%s is about %.3f mm wide for %.3f mm, under rule "
		      "silkwidth %.3f",
		      fill_name(p, i, nm), wide, best / 2, w);
	}
}

// Tells the faults of the silkscreen's fills (pcbfp(5), silk fill): off
// the board (but of a part overedge), within rule silkgap of a mask
// opening or an unplated hole, under a designator or a text, narrower
// than rule silkwidth.
static void fills(struct check *ck, const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t i = 0; p->placed && i < p->fp->nfill; i++) {
			struct pg_set s = pcb_fill_set(p, i);

			if (!p->overedge) {
				fill_edge(ck, q, i, &s);
			}
			fill_on_pads(ck, q, i, &s);
			fill_under_text(ck, q, i, &s, ss);
			fill_width(ck, q, i, &s);
			pg_free(&s);
		}
	}
}

// Warns of each character of text t, of the thing named what, of line,
// that the font draws as ? (stroke_missing): not a fault.
static void glyph_warn(const struct check *ck, int line, const char *what,
		       const char *t)
{
	char lack[NAME_LEN];
	size_t at = 0;

	while (stroke_missing(t, &at, lack, sizeof lack)) {
		printf("%s:%d: warning: %s has %s; drawn as ?\n", ck->b.file,
		       line, what, lack);
	}
}

// Warns of each designator drawn, by the line of the netlist statement,
// and each text statement, by its line, with a character the font
// draws as ?.
static void glyphs(const struct check *ck, const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;
	char what[NAME_LEN];

	for (size_t i = 0; i < ss->nt; i++) {
		const struct pcb_part *p = &b->part[ss->t[i].part];

		(void)snprintf(what, sizeof what, "the designator of %s",
			       p->name);
		glyph_warn(ck, b->netline, what, ss->t[i].text);
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		(void)snprintf(what, sizeof what, "the text %s",
			       b->label[i].text);
		glyph_warn(ck, b->label[i].line, what, b->label[i].text);
	}
}

// Tells the silkscreen's faults: thin lines, low text, ink on pads, a
// text over other ink, ink off the board; its fills' (fills); and
// warns of texts drawn with ? (glyphs).
static void silk(struct check *ck)
{
	const struct pcb *b = &ck->b;
	struct pcb_strokes ss = pcb_silk(b);
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		double h = p->refsize > 0 ? p->refsize : b->refsize;

		if (p->placed && p->refmode != 2 && h < b->silktext - SLACK) {
			fault(ck, p->refline ? p->refline : p->line,
			      p->refmode ? p->refx : p->x,
			      p->refmode ? p->refy : p->y,
			      "the designator of %s (%s) is %.3f mm high, under "
			      "rule silktext %.3f",
			      p->name, pcb_ref(p), h, b->silktext);
		}
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		if (b->label[i].size < b->silktext - SLACK) {
			fault(ck, b->label[i].line, b->label[i].x,
			      b->label[i].y,
			      "the text is %.3f mm high, under rule silktext "
			      "%.3f",
			      b->label[i].size, b->silktext);
		}
	}
	for (size_t i = 0; i < ss.n; i++) {
		const struct pcb_stroke *s = &ss.s[i];
		const double e[4] = { s->x0, s->y0, s->x1, s->y1 };
		double at[2];
		int over = s->part < b->npart && b->part[s->part].overedge;

		if (!s->ref && s->w < b->silkwidth - SLACK) {
			fault(ck, s->line, s->x0, s->y0,
			      "%s is %.3f mm wide, under rule silkwidth %.3f",
			      ink_name(ck, s, n1), s->w, b->silkwidth);
		}
		if (!over && pcb_edge_dist(b, 0, e, s->w / 2, at) < -SLACK) {
			fault(ck, s->line, at[0], at[1], "%s is off the board",
			      ink_name(ck, s, n1));
		}
		ink_on_pads(ck, s);
		for (size_t j = 0; s->ref && j < ss.n; j++) {
			const struct pcb_stroke *t = &ss.s[j];
			const double a0[2] = { s->x0, s->y0 };
			const double a1[2] = { s->x1, s->y1 };
			const double c0[2] = { t->x0, t->y0 };
			const double c1[2] = { t->x1, t->y1 };

			if (t->bottom != s->bottom || one_thing(s, t) ||
			    (t->ref && j < i)) {
				continue;
			}
			if (seg_seg(a0, a1, c0, c1, at) <
			    ((s->w + t->w) / 2) - INK) {
				fault(ck, s->line, at[0], at[1],
				      "%s overlaps %s (line %d)",
				      ink_name(ck, s, n1), ink_name(ck, t, n2),
				      t->line);
			}
		}
	}
	fills(ck, &ss);
	glyphs(ck, &ss);
	pcb_free_silk(&ss);
}

// Prints each net's track length and vias.
static void lengths(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t n = 0; n < b->nnet; n++) {
		double len = 0;
		size_t vias = 0;

		for (size_t i = 0; i < ck->nit; i++) {
			const struct item *x = &ck->it[i];

			if (x->net == (int)n && x->kind == SEG) {
				len += hypot(x->bx - x->ax, x->by - x->ay);
			}
			vias += x->net == (int)n && x->kind == VIA;
		}
		printf("length %s %.3f vias %zu\n", b->net[n].name, len, vias);
	}
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pcbcheck [-l] [-L LIB]... board.pcb";
	struct check ck;
	int lens = 0;
	int i = 1;

	memset(&ck, 0, sizeof ck);
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&ck.b, argv[++i]);
		} else if (!strcmp(argv[i], "-l")) {
			lens = 1;
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	pcb_read(&ck.b, argv[i]);
	gather(&ck);
	ck.reach = fmax(fmax(ck.b.clearance, ck.b.holegap), ck.b.viagap);
	for (size_t n = 0; n < ck.b.nnet; n++) {
		ck.reach = fmax(ck.reach, ck.b.net[n].clearance);
	}
	pours(&ck);
	for (size_t k = 0; k < ck.b.npour; k++) {
		join_pour(&ck, k);
	}
	pairs(&ck);
	joined_pins(&ck);
	nets(&ck);
	tracks(&ck);
	holes_and_edge(&ck);
	drills(&ck);
	mask(&ck);
	parts(&ck);
	keepouts(&ck);
	silk(&ck);
	if (lens) {
		lengths(&ck);
	}
	if (fflush(stdout) || ferror(stdout)) {
		pcb_die("pcbcheck: cannot write");
	}
	i = ck.faults || ck.b.failed;
	for (size_t k = 0; k < ck.ntold; k++) {
		free(ck.told[k]);
	}
	free((void *)ck.told);
	free(ck.it);
	free(ck.padbase);
	free(ck.up);
	free((void *)ck.graze);
	free(ck.pbase);
	pcb_free_pours(&ck.b, ck.pours);
	pcb_free(&ck.b);
	return i;
}
