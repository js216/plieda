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
//   the outline or a cutout, or past it (but pads of a part overedge);
//   pads of one part are checked against each other as any copper;
//   a net in pieces: pads of a net no copper joins to the rest of it
//   (pads of one pin are one only where the footprint's joined record
//   says so), told with a graze that would join it; a track, via or
//   piece of a pour or plane joining none of its net's pads; a track
//   end touching no other copper;
//   a track narrower than its net's width but no neck (neck), or
//   narrower than rule trackmin or its net's min;
//   a track's shape: a run askew, a pad left off its axis or a turn
//   short of its stub (shapes); a decoupling capacitor too far by
//   copper from its pin (decaps); a test point without probe room
//   (probes); a rail as a long track or without a pour (rails); a small
//   part of two pins heated unevenly (heat);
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
//   or via in a footprint's keepout area that forbids it, but a track's
//   way in to its own pad (way_in); a fiducial's pad nearer the edge
//   than rule fidedge, fewer fiducials than rule fiducials
//   (fiducials); a courtyard of a part on the surface nearer that of a
//   through-hole connector than rule conngap
//   (connectors); a hot pad with too few vias under it, a part of
//   hotvias of no hot pad (hot_pads); a
//   polarized part whose footprint's silkscreen marks no way round
//   (polarity);
//   silkscreen narrower than rule silkwidth, text lower than rule
//   silktext, ink within rule silkgap of a mask opening or an unplated
//   hole, a designator or a text overlapping other ink, ink off the
//   board; a silk fill (pcbfp(5)) off the board, within rule silkgap
//   of a mask opening or an unplated hole, under a designator or a
//   text, or narrower than rule silkwidth.
// Notes, not faults, tell what a track's shape could do better and a
// decoupling capacitor far from its pin or behind a series part.
// A warning, not a fault, tells a designator or a text statement with
// a character the stroke font draws as ? (glyphs).
// With -l it prints each net's track length and vias.  The exit status
// is 1 on a fault of the board or of the source.

#include "pcbsrc.h"
#include "stroke.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TOUCH 1e-6 // Copper this near touches, in mm.
#define SLACK 1e-6 // What a rule lets go of rounding, in mm.
#define INK 0.005 // Inked strokes this far into each other overlap.
#define STEP 0.05 // The step along a track that finds the pours it is on.
#define NECK_STEP 0.005 // The step along a neck that measures it.
enum { MSG_LEN = 2048, NAME_LEN = 600, UNTESTED_LEN = 1024 };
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
// soldered pad, but one with its middle in a hot pad (pcbfp(5)), which
// is where it belongs.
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
	    !(ck->b.part[y->part].fp->pad[y->pad].hot &&
	      disk_gap(y, (x->ax + x->bx) / 2, (x->ay + x->by) / 2, 0) <
		      TOUCH) &&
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
	if (x->kind == PAD && y->kind == PAD && x->part == y->part &&
	    (x->net == y->net || tied(ck, x, y))) {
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

// Tells each net whose pads are not all joined, and each track, via
// and kept piece of a pour or plane joining none of its net's pads.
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
	for (size_t r = 0; r < b->npour; r++) {
		const struct pg_set *cut = &ck->pours[r].cut;

		for (size_t a = 0; a < cut->n; a = piece_end(cut, a)) {
			size_t p = cut->r[a].piece;

			if (ck->pours[r].kept[p] &&
			    !pad[find(ck, ck->pbase[r] + p)]) {
				fault(ck, b->pour[r].line,
				      (double)cut->r[a].p[0].x * PG_UNIT,
				      (double)cut->r[a].p[0].y * PG_UNIT,
				      "a piece of the %s of %s joins none of "
				      "its net's pads: floating copper",
				      kind_word(&b->pour[r]),
				      b->net[b->pour[r].net].name);
			}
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

// The pad item of net n on layer l (a hole on every layer) whose copper
// holds the point (x, y), into *at; whether there is one.
static int pad_at(const struct check *ck, int n, int l, double x, double y,
		  size_t *at)
{
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *o = &ck->it[i];

		if (o->kind == PAD && o->net == n && n >= 0 &&
		    (o->layer < 0 || o->layer == l) && x >= o->box[0] - TOUCH &&
		    x <= o->box[2] + TOUCH && y >= o->box[1] - TOUCH &&
		    y <= o->box[3] + TOUCH && disk_gap(o, x, y, 0) <= TOUCH) {
			*at = i;
			return 1;
		}
	}
	return 0;
}

// The length of track t out of the copper of item o, by steps of at most
// NECK_STEP.
static double out_of(const struct pcb_track *t, const struct item *o)
{
	double len = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *a = &t->xy[(2 * j) - 2];
		double l = hypot(a[2] - a[0], a[3] - a[1]);
		size_t m = (size_t)(l / NECK_STEP) + 1;

		for (size_t k = 0; k < m; k++) {
			double u = ((double)k + 0.5) / (double)m;

			if (disk_gap(o, a[0] + (u * (a[2] - a[0])),
				     a[1] + (u * (a[3] - a[1])), 0) > TOUCH) {
				len += l / (double)m;
			}
		}
	}
	return len;
}

// Tells track i, narrower than its net's width, unless it is a neck: it
// starts or ends in a pad of its net, and its copper out of that pad is
// no longer than rule neck (pcb(5), Widths).
static void neck(struct check *ck, size_t i)
{
	const struct pcb *b = &ck->b;
	const struct pcb_track *t = &b->track_[i];
	const struct pcb_net *n = &b->net[t->net];
	double least = HUGE_VAL;
	size_t from = ck->nit;
	char nm[NAME_LEN];

	for (int e = 0; e < 2; e++) {
		const double *p = e ? &t->xy[(2 * t->n) - 2] : t->xy;
		size_t at = 0;

		if (pad_at(ck, t->net, t->layer, p[0], p[1], &at)) {
			double l = out_of(t, &ck->it[at]);

			if (l < least) {
				least = l;
				from = at;
			}
		}
	}
	if (from < ck->nit && least <= b->neck + NECK_STEP) {
		return;
	}
	if (from < ck->nit) {
		fault(ck, t->line, t->xy[0], t->xy[1],
		      "a track of %s is %.3f mm wide, under its net's width "
		      "%.3f, for %.3f mm out of %s, over rule neck %.3f",
		      n->name, t->w, n->minwidth, least,
		      item_name(ck, from, nm), b->neck);
	} else {
		fault(ck, t->line, t->xy[0], t->xy[1],
		      "a track of %s is %.3f mm wide, under its net's width "
		      "%.3f, and ends in no pad of its net: no neck",
		      n->name, t->w, n->minwidth);
	}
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
		if (s->seg == 1 && t->w < n->neckmin - SLACK) {
			fault(ck, s->line, s->ax, s->ay,
			      "%s is %.3f mm wide, under its least %.3f",
			      item_name(ck, i, nm), t->w, n->neckmin);
		} else if (s->seg == 1 && t->w < n->minwidth - SLACK) {
			neck(ck, s->track);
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

		if (x->kind == PAD && b->part[x->part].overedge) {
			// Its part stands over the edge.
		} else if (d < -SLACK) {
			fault(ck, x->line, at[0], at[1],
			      "%s runs past the edge", item_name(ck, i, nm));
		} else if (d < b->edge - SLACK) {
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
// pads of one pin of a part, or of one tie record), and an opening
// nearer a via.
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
					   tied(ck, x, y) ||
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

// The part of segment s (x0 y0 x1 y1) inside box c, into t; whether
// any is.
static int clip_seg(const double s[4], const double c[4], double t[4])
{
	double lo = 0;
	double hi = 1;
	const double d[2] = { s[2] - s[0], s[3] - s[1] };

	for (int k = 0; k < 2; k++) {
		if (fabs(d[k]) < TOUCH) {
			if (s[k] < c[k] - TOUCH || s[k] > c[k + 2] + TOUCH) {
				return 0;
			}
			continue;
		}
		double u0 = (c[k] - s[k]) / d[k];
		double u1 = (c[k + 2] - s[k]) / d[k];

		lo = fmax(lo, fmin(u0, u1));
		hi = fmin(hi, fmax(u0, u1));
	}
	if (lo > hi) {
		return 0;
	}
	t[0] = s[0] + (lo * d[0]);
	t[1] = s[1] + (lo * d[1]);
	t[2] = s[0] + (hi * d[0]);
	t[3] = s[1] + (hi * d[1]);
	return 1;
}

// Whether segment item x, a track's, is its net's way into keepout area
// a to its own pad: the part of it within its width of the area's box
// lies in the strip as wide as a pad of its net on its layer that the
// box so grown holds some of, from the pad straight out of the box by
// the side nearest the pad's middle (of sides as near, the first of
// right, up, left, down).
static int way_in(const struct check *ck, const struct pcb_rulearea *a,
		  const struct item *x)
{
	const double r = 2 * x->r;
	const double g[4] = { a->box[0] - r, a->box[1] - r, a->box[2] + r,
			      a->box[3] + r };
	const double sg[4] = { x->ax, x->ay, x->bx, x->by };
	double t[4];

	if (x->net < 0 || !clip_seg(sg, g, t)) {
		return 0;
	}
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *o = &ck->it[i];
		double c[4];
		double d[4];
		int way = 0;

		if (o->kind != PAD || o->net != x->net ||
		    (o->layer >= 0 && o->layer != x->layer) ||
		    o->box[0] > g[2] || o->box[2] < g[0] || o->box[1] > g[3] ||
		    o->box[3] < g[1]) {
			continue;
		}
		memcpy(c, o->box, sizeof c);
		d[0] = a->box[2] - ((c[0] + c[2]) / 2);
		d[1] = a->box[3] - ((c[1] + c[3]) / 2);
		d[2] = ((c[0] + c[2]) / 2) - a->box[0];
		d[3] = ((c[1] + c[3]) / 2) - a->box[1];
		for (int k = 1; k < 4; k++) {
			way = d[k] < d[way] ? k : way;
		}
		c[way < 2 ? way + 2 : way - 2] = way < 2 ? HUGE_VAL : -HUGE_VAL;
		if (t[0] >= c[0] - TOUCH && t[0] <= c[2] + TOUCH &&
		    t[1] >= c[1] - TOUCH && t[1] <= c[3] + TOUCH &&
		    t[2] >= c[0] - TOUCH && t[2] <= c[2] + TOUCH &&
		    t[3] >= c[1] - TOUCH && t[3] <= c[3] + TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Tells each track or via in a footprint's keepout area forbidding it,
// but a track's way in to its own pad (way_in).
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
			    in_area(x, a[k].xy, a[k].n) &&
			    !(x->kind == SEG && way_in(ck, &a[k], x))) {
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

// ---- Decoupling (pcb(5), Decoupling)

#define GROUND "GND" // A net whose name holds this is a ground.
#define POWER "power" // The class of a supply net, or POWER.NAME.
#define CAPACITOR "capacitor" // The symbol of a capacitor.
#define LOAD_PINS 3 // A part of this many pads or more is a load.

// Whether net n is of class power or power.NAME.
static int power_net(const struct pcb_net *n)
{
	size_t k = strlen(POWER);

	return n->klass && !strncmp(n->klass, POWER, k) &&
	       (!n->klass[k] || n->klass[k] == '.');
}

// Prints a note of line at (x, y).
static void note(const struct check *ck, int line, double x, double y,
		 const char *fmt, ...)
{
	char msg[MSG_LEN];
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(msg, sizeof msg, fmt, ap);
	va_end(ap);
	printf("%s:%d: note: %s at %.3f %.3f\n", ck->b.file, line, msg, x, y);
}

// The distance from (x, y) to the box of pad s, 0 inside.
static double spot_dist(const struct pcb_spot *s, double x, double y)
{
	return hypot(fmax(fabs(x - s->x) - (s->w / 2), 0),
		     fmax(fabs(y - s->y) - (s->h / 2), 0));
}

// A decoupling capacitor: the part, its pad on the supply net, the pad
// it decouples, the most copper allowed between and the line of the
// decap statement that allows it (0 for rule decap); how far its middle
// is from the pin's pad, and its length, pads end to end.
struct decap {
	size_t part, pad, pin;
	int net, line;
	double most, far, len;
};

static int ground(const struct pcb *b, int n)
{
	return n >= 0 && strstr(b->net[n].name, GROUND) != NULL;
}

// Whether net n is a supply: of class power, and no ground.
static int supply(const struct pcb *b, int n)
{
	return n >= 0 && power_net(&b->net[n]) && !ground(b, n);
}

// Whether part q is a load on supply n: of LOAD_PINS pads or more, with
// a pad on a ground or one pin alone on n.
static int load_on(const struct pcb *b, size_t q, int n)
{
	const struct pcb_part *p = &b->part[q];
	const char *on = NULL;
	int two = 0;

	if (!p->placed || p->fp->npad < LOAD_PINS) {
		return 0;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		int m = pcb_net_of(b, q, k);

		if (ground(b, m)) {
			return 1;
		}
		if (m == n) {
			two = two ||
			      (on && strcmp(on, p->fp->pad[k].name) != 0);
			on = p->fp->pad[k].name;
		}
	}
	return !two;
}

// Whether part p is a capacitor: its symbol capacitor, or with any, its
// designator C and a digit.
static int capacitor(const struct pcb_part *p, int any)
{
	const char *r = pcb_ref(p);

	return !strcmp(p->type, CAPACITOR) ||
	       (any && r[0] == 'C' && isdigit((unsigned char)r[1]));
}

// Whether part name nm lies in the group g of len characters.
static int in_group(const char *nm, const char *g, size_t len)
{
	return len && !strncmp(nm, g, len) && nm[len] == '.';
}

// The pad on the net of dc nearest the point (x, y), of a load on it
// with loads set, else of a part but a capacitor, in group g (len
// characters; 0 anywhere), into dc; whether there is one.
static int nearest_pin(const struct check *ck, struct decap *dc, double x,
		       double y, const char *g, size_t len, int loads)
{
	const struct pcb *b = &ck->b;
	const struct pcb_net *nt = &b->net[dc->net];
	int found = 0;

	dc->far = HUGE_VAL;
	for (size_t i = 0; i < nt->nend; i++) {
		const struct pcb_end *e = &nt->end[i];
		const struct pcb_part *p = &b->part[e->part];
		struct pcb_spot s;
		double d = 0;

		if (e->part == dc->part || !p->placed ||
		    (len && !in_group(p->name, g, len)) ||
		    (loads ? !load_on(b, e->part, dc->net) : capacitor(p, 1))) {
			continue;
		}
		pcb_spot(b, p, e->pad, &s);
		d = spot_dist(&s, x, y);
		if (d < dc->far) {
			dc->far = d;
			dc->pin = ck->padbase[e->part] + e->pad;
			found = 1;
		}
	}
	return found;
}

// The pin the capacitor of dc decouples, its middle at (x, y): of a
// decap statement naming its supply pin, the pad of the pin it names
// nearest; else the nearest pin of a load on its supply in its own
// group, else of a part there but a capacitor, else of a load in the
// group round that, and so out, else of a load anywhere.
static int decap_pin(const struct check *ck, struct decap *dc, double x,
		     double y)
{
	const struct pcb *b = &ck->b;
	const char *n = b->part[dc->part].name;
	const char *dot = strrchr(n, '.');
	size_t len = dot ? (size_t)(dot - n) : 0;
	const struct fp *cf = b->part[dc->part].fp;

	dc->most = b->decap;
	for (size_t i = 0; i < b->ndecap; i++) {
		const struct pcb_decap *d = &b->decaps[i];
		const struct pcb_part *p = &b->part[d->pin.part];

		if (d->cap.part != dc->part ||
		    strcmp(cf->pad[d->cap.pad].name, cf->pad[dc->pad].name) !=
			    0) {
			continue;
		}
		dc->far = HUGE_VAL;
		for (size_t k = 0; k < p->fp->npad; k++) {
			struct pcb_spot s;

			if (strcmp(p->fp->pad[k].name,
				   p->fp->pad[d->pin.pad].name) != 0) {
				continue;
			}
			pcb_spot(b, p, k, &s);
			if (spot_dist(&s, x, y) < dc->far) {
				dc->far = spot_dist(&s, x, y);
				dc->pin = ck->padbase[d->pin.part] + k;
			}
		}
		dc->most = d->len;
		dc->line = d->line;
		return 1;
	}
	if (len && (nearest_pin(ck, dc, x, y, n, len, 1) ||
		    nearest_pin(ck, dc, x, y, n, len, 0))) {
		return 1;
	}
	while (len) {
		while (len && n[--len] != '.') {
		}
		if (len && nearest_pin(ck, dc, x, y, n, len, 1)) {
			return 1;
		}
	}
	return nearest_pin(ck, dc, x, y, n, 0, 1);
}

// Whether placed part q is a decoupling capacitor (a capacitor, with any
// by its designator too, of two pads, one on a ground and the other on a
// supply, decoupling a pin of it: decap_pin), into dc.
static int is_decap(const struct check *ck, size_t q, int any, struct decap *dc)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[q];
	int n0 = 0;
	int n1 = 0;
	struct pcb_spot s0;
	struct pcb_spot s1;

	if (!p->placed || p->fp->npad != 2 || !capacitor(p, any)) {
		return 0;
	}
	memset(dc, 0, sizeof *dc);
	n0 = pcb_net_of(b, q, 0);
	n1 = pcb_net_of(b, q, 1);
	if (supply(b, n0) && ground(b, n1)) {
		dc->pad = 0;
	} else if (ground(b, n0) && supply(b, n1)) {
		dc->pad = 1;
	} else {
		return 0;
	}
	dc->part = q;
	dc->net = dc->pad ? n1 : n0;
	pcb_spot(b, p, 0, &s0);
	pcb_spot(b, p, 1, &s1);
	dc->len = fmax(fabs(s0.x - s1.x) + ((s0.w + s1.w) / 2),
		       fabs(s0.y - s1.y) + ((s0.h + s1.h) / 2));
	return decap_pin(ck, dc, (s0.x + s1.x) / 2, (s0.y + s1.y) / 2);
}

// The copper of a net as a graph: its track points, pads' middles and
// vias' middles, and the runs between them.
struct graph {
	double *xy;
	int *layer;
	size_t *item; // The pad or via of each node, nit for a track point.
	size_t n;
	size_t (*edge)[2];
	double *elen;
	size_t ne;
};

static size_t node(struct graph *g, double x, double y, int l, size_t it)
{
	g->xy = pcb_grow(g->xy, (2 * g->n) + 1, sizeof *g->xy);
	g->layer = pcb_grow(g->layer, g->n, sizeof *g->layer);
	g->item = pcb_grow(g->item, g->n, sizeof *g->item);
	g->xy[2 * g->n] = x;
	g->xy[(2 * g->n) + 1] = y;
	g->layer[g->n] = l;
	g->item[g->n] = it;
	return g->n++;
}

static void edge(struct graph *g, size_t a, size_t c)
{
	g->edge = pcb_grow((void *)g->edge, g->ne, sizeof *g->edge);
	g->elen = pcb_grow(g->elen, g->ne, sizeof *g->elen);
	g->edge[g->ne][0] = a;
	g->edge[g->ne][1] = c;
	g->elen[g->ne++] = hypot(g->xy[2 * a] - g->xy[2 * c],
				 g->xy[(2 * a) + 1] - g->xy[(2 * c) + 1]);
}

static void free_graph(struct graph *g)
{
	free(g->xy);
	free(g->layer);
	free(g->item);
	free((void *)g->edge);
	free(g->elen);
	memset(g, 0, sizeof *g);
}

// The parameters along segments, for the sort of the nodes on one.
static const double *along;

static int by_along(const void *lhs, const void *rhs)
{
	double a = along[*(const size_t *)lhs];
	double c = along[*(const size_t *)rhs];

	return (a > c) - (a < c);
}

// The graph of the copper of net n, pours aside: each segment of a
// track runs through the nodes on it (within its half width of its
// line, on its layer), in turn; a pad's middle joins each track point
// in its copper, a via's each track point on it.
static void net_graph(const struct check *ck, int n, struct graph *g)
{
	size_t first = 0;
	double *t = NULL;
	size_t *on = NULL;

	memset(g, 0, sizeof *g);
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *x = &ck->it[i];

		if (x->net == n && x->kind != SEG) {
			(void)node(g, (x->ax + x->bx) / 2, (x->ay + x->by) / 2,
				   x->layer, i);
		}
	}
	first = g->n;
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *r = &ck->b.track_[i];

		for (size_t j = 0; r->net == n && j < r->n; j++) {
			(void)node(g, r->xy[2 * j], r->xy[(2 * j) + 1],
				   r->layer, ck->nit);
		}
	}
	t = pcb_alloc((g->n + 1) * sizeof *t);
	on = pcb_alloc((g->n + 1) * sizeof *on);
	for (size_t i = 0; i < ck->nit; i++) {
		const struct item *x = &ck->it[i];
		const double a[2] = { x->ax, x->ay };
		const double c[2] = { x->bx, x->by };
		double l2 = ((x->bx - x->ax) * (x->bx - x->ax)) +
			    ((x->by - x->ay) * (x->by - x->ay));
		size_t m = 0;

		if (x->net != n || x->kind != SEG) {
			continue;
		}
		for (size_t k = 0; k < g->n; k++) {
			const double p[2] = { g->xy[2 * k],
					      g->xy[(2 * k) + 1] };
			double at[2];

			if ((g->layer[k] >= 0 && g->layer[k] != x->layer) ||
			    seg_dist(p, a, c, at) > x->r + TOUCH) {
				continue;
			}
			t[k] = l2 > 0 ? (((p[0] - a[0]) * (c[0] - a[0])) +
					 ((p[1] - a[1]) * (c[1] - a[1]))) /
						l2 :
					0;
			on[m++] = k;
		}
		along = t;
		qsort(on, m, sizeof *on, by_along);
		for (size_t k = 1; k < m; k++) {
			edge(g, on[k - 1], on[k]);
		}
	}
	for (size_t k = 0; k < first; k++) {
		const struct item *x = &ck->it[g->item[k]];

		for (size_t j = first; j < g->n; j++) {
			if ((x->layer < 0 || x->layer == g->layer[j]) &&
			    disk_gap(x, g->xy[2 * j], g->xy[(2 * j) + 1], 0) <=
				    TOUCH) {
				edge(g, k, j);
			}
		}
	}
	free(t);
	free(on);
}

// The node of item i in graph g, or g->n.
static size_t node_of(const struct graph *g, size_t i)
{
	for (size_t k = 0; k < g->n; k++) {
		if (g->item[k] == i) {
			return k;
		}
	}
	return g->n;
}

// The shortest copper of graph g from node src: to node dst, its length
// (-1 for none); with dst g->n, to the nearest pad of another part than
// the item of src, its node into *dst (g->n for none).
static double shortest(const struct check *ck, const struct graph *g,
		       size_t src, size_t *dst)
{
	double *d = pcb_alloc((g->n + 1) * sizeof *d);
	char *done = pcb_alloc(g->n + 1);
	double len = -1;
	size_t part = ck->it[g->item[src]].part;
	size_t goal = *dst;

	for (size_t k = 0; k < g->n; k++) {
		d[k] = HUGE_VAL;
		done[k] = 0;
	}
	d[src] = 0;
	*dst = g->n;
	for (;;) {
		size_t u = g->n;

		for (size_t k = 0; k < g->n; k++) {
			if (!done[k] && d[k] < HUGE_VAL &&
			    (u == g->n || d[k] < d[u])) {
				u = k;
			}
		}
		if (u == g->n) {
			break;
		}
		done[u] = 1;
		if (goal < g->n ? u == goal :
				  u != src && g->item[u] < ck->nit &&
					  ck->it[g->item[u]].kind == PAD &&
					  ck->it[g->item[u]].part != part) {
			len = d[u];
			*dst = u;
			break;
		}
		for (size_t e = 0; e < g->ne; e++) {
			size_t v = g->edge[e][0] == u ? g->edge[e][1] :
				   g->edge[e][1] == u ? g->edge[e][0] :
							g->n;

			if (v < g->n && d[u] + g->elen[e] < d[v]) {
				d[v] = d[u] + g->elen[e];
			}
		}
	}
	free(d);
	free(done);
	return len;
}

// The node of the union of the kept piece of a pour of net n holding the
// middle of pad item i on its layer, or nnode for none.
static size_t pour_piece(const struct check *ck, int n, size_t i)
{
	const struct item *x = &ck->it[i];

	for (size_t r = 0; r < ck->b.npour; r++) {
		const struct pcb_pour *o = &ck->b.pour[r];
		long p = 0;

		if (o->net != n || (x->layer >= 0 && x->layer != o->layer)) {
			continue;
		}
		p = pg_piece_at(&ck->pours[r].cut, (x->ax + x->bx) / 2,
				(x->ay + x->by) / 2);
		if (p >= 0 && ck->pours[r].kept[p]) {
			return find(ck, ck->pbase[r] + (size_t)p);
		}
	}
	return ck->nnode;
}

// Whether net n has a pour.
static int has_pour(const struct pcb *b, int n)
{
	for (size_t r = 0; r < b->npour; r++) {
		if (b->pour[r].net == n) {
			return 1;
		}
	}
	return 0;
}

// Whether part q is a series part on the supply of dc: of two pads, one
// on its supply and the other on neither net of the capacitor (a bead,
// a resistor).
static int in_series(const struct pcb *b, const struct decap *dc, size_t q)
{
	int g = pcb_net_of(b, dc->part, 1 - dc->pad);
	int n0 = 0;
	int n1 = 0;

	if (b->part[q].fp->npad != 2) {
		return 0;
	}
	n0 = pcb_net_of(b, q, 0);
	n1 = pcb_net_of(b, q, 1);
	return (n0 == dc->net && n1 != g && n1 != dc->net) ||
	       (n1 == dc->net && n0 != g && n0 != dc->net);
}

// Tells each decoupling capacitor (is_decap) whose supply pad reaches
// the pin it decouples by more copper than allowed, pad middle to pad
// middle, or only through a pour (but a capacitor on a pour of its net
// the pin is not on, the pour's; and of one pour piece, straight across
// it); notes one farther from its pin than its length, or whose copper
// from the pin reaches a series part first.
static void decaps(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t q = 0; q < b->npart; q++) {
		struct decap dc;
		struct graph g;
		size_t cap = 0;
		size_t src = 0;
		size_t dst = 0;
		size_t ca = 0;
		double len = -1;
		const struct item *x = NULL;
		const struct item *y = NULL;

		if (!is_decap(ck, q, 0, &dc)) {
			continue;
		}
		cap = ck->padbase[q] + dc.pad;
		x = &ck->it[cap];
		y = &ck->it[dc.pin];
		net_graph(ck, dc.net, &g);
		src = node_of(&g, cap);
		dst = node_of(&g, dc.pin);
		if (src < g.n && dst < g.n) {
			len = shortest(ck, &g, src, &dst);
		}
		ca = pour_piece(ck, dc.net, cap);
		if (ca < ck->nnode && ca != pour_piece(ck, dc.net, dc.pin)) {
			free_graph(&g);
			continue;
		}
		if (ca < ck->nnode) {
			double s =
				hypot(((x->ax + x->bx) - (y->ax + y->bx)) / 2,
				      ((x->ay + x->by) - (y->ay + y->by)) / 2);

			len = len < 0 ? s : fmin(len, s);
		}
		(void)item_name(ck, cap, n1);
		(void)item_name(ck, dc.pin, n2);
		if (len < 0 || len > dc.most + SLACK) {
			char over[NAME_LEN];

			if (dc.line) {
				(void)snprintf(over, sizeof over,
					       "line %d (decap) %.2f", dc.line,
					       dc.most);
			} else {
				(void)snprintf(over, sizeof over,
					       "rule decap %.2f", dc.most);
			}
			if (len >= 0) {
				fault(ck, x->line, x->ax, x->ay,
				      "%s decouples %s by %.2f mm of copper, "
				      "over %s",
				      n1, n2, len, over);
			} else {
				fault(ck, x->line, x->ax, x->ay,
				      "%s decouples %s, but %s", n1, n2,
				      has_pour(b, dc.net) ?
					      "reaches it only through a pour" :
					      "no track joins them");
			}
			free_graph(&g);
			continue;
		}
		if (dc.far > dc.len) {
			note(ck, x->line, x->ax, x->ay,
			     "%s decouples %s from %.1f mm away", n1, n2,
			     dc.far);
		}
		dst = g.n;
		src = node_of(&g, dc.pin);
		if (src < g.n && shortest(ck, &g, src, &dst) >= 0 &&
		    ck->it[g.item[dst]].part != q &&
		    in_series(b, &dc, ck->it[g.item[dst]].part)) {
			char n3[NAME_LEN];

			note(ck, x->line, x->ax, x->ay,
			     "%s decouples %s, but %s comes before it", n1, n2,
			     item_name(ck, g.item[dst], n3));
		}
		free_graph(&g);
	}
}

// ---- The shape of tracks (pcb(5), Shape)

// A run this near along an axis or 45 degrees lies so, in mm.
#define SQUARE 1e-3
#define SHORT_RUN 0.05 // A run shorter than this is short, in mm.
#define SIDE_ENTRY 3.0 // A pad this many tracks wide may be entered across.
#define RIGHT_COS 0.1737 // Runs meeting at 80 to 100 degrees: a right angle.

// Whether the run (dx, dy) goes along x or y or at 45 degrees to them.
static int square_run(double dx, double dy)
{
	double x = fabs(dx);
	double y = fabs(dy);

	return x < SQUARE || y < SQUARE || fabs(x - y) < SQUARE;
}

static double degrees(double dx, double dy)
{
	return atan2(dy, dx) * 180 / 3.14159265358979323846;
}

// The spot of pad item i.
static struct pcb_spot spot_of(const struct check *ck, size_t i)
{
	const struct item *t = &ck->it[i];
	struct pcb_spot s;

	pcb_spot(&ck->b, &ck->b.part[t->part], t->pad, &s);
	return s;
}

// The ways a track of width w may leave pad s from its point p: 1 along
// x, 2 along y, 3 either.  A long pad, twice as long as wide or more (not
// round), is left along its length, or across, through a long side,
// where that side is SIDE_ENTRY times w long or more and p a width w in
// from its ends; another either way.
static int exit_axes(const struct pcb_spot *s, double w, const double p[2])
{
	int alx = s->w > s->h;
	double len = fmax(s->w, s->h);
	double off = fabs(alx ? p[0] - s->x : p[1] - s->y);

	if (s->shape == PAD_CIRCLE || len < 2 * fmin(s->w, s->h)) {
		return 3;
	}
	if (len >= (SIDE_ENTRY * w) - SQUARE && off <= (len / 2) - w + SQUARE) {
		return 3;
	}
	return alx ? 1 : 2;
}

// Whether a via of net n stands with its copper over (x, y).
static int via_over(const struct check *ck, int n, double x, double y)
{
	for (size_t i = 0; i < ck->b.nvia; i++) {
		const struct pcb_via *v = &ck->b.via[i];

		if (v->net == n &&
		    hypot(v->x - x, v->y - y) <= (v->dia / 2) + TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether track t is a bridge: one straight run along x or y from the
// middle of a pad of its net to the middle of another, across a gap no
// longer than either pad along the run, the track no wider than either
// across it, square though it leaves a long pad across its length.
static int bridge(const struct check *ck, const struct pcb_track *t)
{
	const double *p = t->xy;
	const double *q = &t->xy[(2 * t->n) - 2];
	int alx = fabs(q[1] - p[1]) < SQUARE;
	size_t at[2];
	struct pcb_spot s[2];
	double across = 0;

	if ((!alx && fabs(q[0] - p[0]) >= SQUARE) ||
	    !pad_at(ck, t->net, t->layer, p[0], p[1], &at[0]) ||
	    !pad_at(ck, t->net, t->layer, q[0], q[1], &at[1]) ||
	    at[0] == at[1]) {
		return 0;
	}
	for (size_t k = 1; k + 1 < t->n; k++) {
		if (fabs(alx ? t->xy[(2 * k) + 1] - p[1] :
			       t->xy[2 * k] - p[0]) >= SQUARE) {
			return 0;
		}
	}
	s[0] = spot_of(ck, at[0]);
	s[1] = spot_of(ck, at[1]);
	if (hypot(p[0] - s[0].x, p[1] - s[0].y) >= SQUARE ||
	    hypot(q[0] - s[1].x, q[1] - s[1].y) >= SQUARE) {
		return 0;
	}
	across = fabs(alx ? q[0] - p[0] : q[1] - p[1]) -
		 ((alx ? s[0].w + s[1].w : s[0].h + s[1].h) / 2);
	return across > SQUARE &&
	       across <= fmin(alx ? s[0].w : s[0].h, alx ? s[1].w : s[1].h) +
				 SQUARE &&
	       t->w <= fmin(alx ? s[0].h : s[0].w, alx ? s[1].h : s[1].w) +
			       SQUARE;
}

// Tells msg of a track of line at point p: a fault, but a note of the
// join of a decoupling capacitor to its pin.
static void shape_told(struct check *ck, int line, int dj, const double p[2],
		       const char *msg)
{
	if (dj) {
		note(ck, line, p[0], p[1],
		     "%s: the join of a decoupling capacitor to its pin", msg);
	} else {
		fault(ck, line, p[0], p[1], "%s", msg);
	}
}

// The joins of decoupling capacitors to their pins: the pad items, two
// a join, into *j; returns how many.
static size_t decap_joins(const struct check *ck, size_t (**j)[2])
{
	size_t n = 0;

	*j = NULL;
	for (size_t q = 0; q < ck->b.npart; q++) {
		struct decap dc;

		if (is_decap(ck, q, 1, &dc)) {
			*j = pcb_grow((void *)*j, n, sizeof **j);
			(*j)[n][0] = ck->padbase[q] + dc.pad;
			(*j)[n++][1] = dc.pin;
		}
	}
	return n;
}

// Whether track t joins the two pads of one of the n joins j.
static int is_join(const struct check *ck, const struct pcb_track *t,
		   size_t (*j)[2], size_t n)
{
	const double *q = &t->xy[(2 * t->n) - 2];
	size_t a = 0;
	size_t c = 0;

	if (!pad_at(ck, t->net, t->layer, t->xy[0], t->xy[1], &a) ||
	    !pad_at(ck, t->net, t->layer, q[0], q[1], &c)) {
		return 0;
	}
	for (size_t k = 0; k < n; k++) {
		if ((j[k][0] == a && j[k][1] == c) ||
		    (j[k][0] == c && j[k][1] == a)) {
			return 1;
		}
	}
	return 0;
}

// Tells end e (0 its first point, 1 its last) of track i if it leaves
// the pad of its net it ends in off the pad's axis, or turns nearer the
// pad's edge than its width; the index of the run that crosses the
// pad's edge into *cross (0 for none).  Returns whether it told it.
static int exit_square(struct check *ck, size_t i, int e, int dj, size_t *cross)
{
	const struct pcb_track *t = &ck->b.track_[i];
	size_t n = t->n;
	const double *far = e ? t->xy : &t->xy[(2 * n) - 2];
	const double *in = e ? &t->xy[(2 * n) - 2] : t->xy;
	const double *out = NULL;
	size_t at = 0;
	struct pcb_spot s;
	double past = 0;
	char nm[NAME_LEN];
	char msg[MSG_LEN];

	*cross = 0;
	if (!pad_at(ck, t->net, t->layer, in[0], in[1], &at)) {
		return 0;
	}
	s = spot_of(ck, at);
	for (size_t k = 1; k < n && !out; k++) {
		size_t m = e ? n - 1 - k : k;
		const double *q = &t->xy[2 * m];

		past = disk_gap(&ck->it[at], q[0], q[1], 0);
		if (past > SQUARE) {
			out = q;
			*cross = e ? m + 1 : m;
		} else {
			in = q;
		}
	}
	if (!out) {
		return 0;
	}
	int axes = exit_axes(&s, t->w, in);
	double dx = out[0] - in[0];
	double dy = out[1] - in[1];

	(void)item_name(ck, at, nm);
	if (!((axes & 1) && fabs(dy) < SQUARE) &&
	    !((axes & 2) && fabs(dx) < SQUARE)) {
		(void)snprintf(msg, sizeof msg,
			       "a track of %s leaves %s at %.1f degrees, off "
			       "its axis",
			       ck->b.net[t->net].name, nm, degrees(dx, dy));
		shape_told(ck, t->line, dj, in, msg);
		return 1;
	}
	if (past >= t->w - SQUARE || out == far ||
	    (via_over(ck, t->net, far[0], far[1]) &&
	     hypot(far[0] - out[0], far[1] - out[1]) <=
		     (ck->b.via_dia / 2) + SQUARE)) {
		return 0;
	}
	(void)snprintf(msg, sizeof msg,
		       "a track of %s turns %.3f mm past the edge of %s, under "
		       "%.3f (the track's width)",
		       ck->b.net[t->net].name, past, nm, t->w);
	shape_told(ck, t->line, dj, out, msg);
	return 1;
}

// Whether point (x, y) of track i lies in a pad or on a via of its net.
static int in_pad_or_via(const struct check *ck, const struct pcb_track *t,
			 double x, double y)
{
	size_t at = 0;

	return pad_at(ck, t->net, t->layer, x, y, &at) ||
	       via_over(ck, t->net, x, y);
}

// Whether other copper of the net of track i joins it at (x, y): a pad,
// a via, another track, or a pour of its net on its layer.
static int joined_there(const struct check *ck, size_t i, double x, double y)
{
	const struct pcb_track *t = &ck->b.track_[i];

	if (in_pad_or_via(ck, t, x, y)) {
		return 1;
	}
	for (size_t k = 0; k < ck->nit; k++) {
		const struct item *o = &ck->it[k];

		if (o->kind == SEG && o->track != i && o->net == t->net &&
		    o->layer == t->layer && disk_gap(o, x, y, 0) <= TOUCH) {
			return 1;
		}
	}
	for (size_t k = 0; k < ck->b.npour; k++) {
		long p = ck->b.pour[k].layer == t->layer &&
					 ck->b.pour[k].net == t->net ?
				 pg_piece_at(&ck->pours[k].cut, x, y) :
				 -1;

		if (p >= 0 && ck->pours[k].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Whether a run of track i from (ax, ay) to (bx, by), as wide, keeps
// the clearance and rule holegap from copper of other nets and rule
// edge from the edge.
static int run_fits(const struct check *ck, size_t i, double ax, double ay,
		    double bx, double by)
{
	const struct pcb *b = &ck->b;
	const struct pcb_track *t = &b->track_[i];
	struct item c;
	double at[2];

	memset(&c, 0, sizeof c);
	c.kind = SEG;
	c.net = t->net;
	c.layer = t->layer;
	c.track = i;
	c.r = t->w / 2;
	c.ax = ax;
	c.ay = ay;
	c.bx = bx;
	c.by = by;
	if (pcb_edge_dist(b, 0, (const double[4]){ ax, ay, bx, by }, c.r, at) <
	    b->edge - SLACK) {
		return 0;
	}
	for (size_t j = 0; j < ck->nit; j++) {
		const struct item *o = &ck->it[j];
		double d = 0;

		if (o->net == t->net || !same_layer(o, &c)) {
			continue;
		}
		d = fmax(o->net >= 0 ? b->net[o->net].clearance : b->clearance,
			 b->net[t->net].clearance);
		if (gap(o, &c, at) < d - SLACK ||
		    hole_gap(o, &c) < b->holegap - SLACK) {
			return 0;
		}
	}
	return 1;
}

// Whether point (x, y) leaves each pad track i ends in a stub of its
// width: no nearer its edge.
static int keeps_stubs(const struct check *ck, size_t i, double x, double y)
{
	const struct pcb_track *t = &ck->b.track_[i];

	for (int e = 0; e < 2; e++) {
		const double *p = e ? &t->xy[(2 * t->n) - 2] : t->xy;
		size_t pd = 0;

		if (pad_at(ck, t->net, t->layer, p[0], p[1], &pd) &&
		    disk_gap(&ck->it[pd], x, y, 0) < t->w - SQUARE) {
			return 0;
		}
	}
	return 1;
}

// Whether the corner at point k of track i, of runs at right angles,
// can be cut at 45 degrees, legs the track's width: the cut fits
// (run_fits) and keeps the stubs.
static int cut_fits(const struct check *ck, size_t i, size_t k)
{
	const struct pcb_track *t = &ck->b.track_[i];
	const double *a = &t->xy[(2 * k) - 2];
	double la = hypot(a[2] - a[0], a[3] - a[1]);
	double lc = hypot(a[4] - a[2], a[5] - a[3]);
	double p[4];

	if (la < t->w - SQUARE || lc < t->w - SQUARE) {
		return 0;
	}
	p[0] = a[2] - (t->w * (a[2] - a[0]) / la);
	p[1] = a[3] - (t->w * (a[3] - a[1]) / la);
	p[2] = a[2] + (t->w * (a[4] - a[2]) / lc);
	p[3] = a[3] + (t->w * (a[5] - a[3]) / lc);
	return keeps_stubs(ck, i, p[0], p[1]) &&
	       keeps_stubs(ck, i, p[2], p[3]) &&
	       run_fits(ck, i, p[0], p[1], p[2], p[3]);
}

// Whether the jog, run j of track i (from point j - 1 to j, with a run
// before and after it), has a way round that fits: the runs either side
// met at one corner, forward on both, its turns no sharper; else, the
// runs either side parallel, one straight run along x or y or at 45
// degrees from the start of the run before to the end of the run after;
// keeping the stubs, the new runs fitting (run_fits).
static int jog_fits(const struct check *ck, size_t i, size_t j)
{
	const struct pcb_track *t = &ck->b.track_[i];
	const double *p = &t->xy[(2 * j) - 4]; // Points j - 2 to j + 1.
	const double u[2] = { p[2] - p[0], p[3] - p[1] };
	const double v[2] = { p[6] - p[4], p[7] - p[5] };
	double den = (u[0] * v[1]) - (u[1] * v[0]);

	if (fabs(den) > SQUARE * hypot(u[0], u[1]) * hypot(v[0], v[1])) {
		// Where the line of the run before meets that of the run after.
		double s =
			(((p[4] - p[0]) * v[1]) - ((p[5] - p[1]) * v[0])) / den;
		double r =
			(((p[4] - p[0]) * u[1]) - ((p[5] - p[1]) * u[0])) / den;
		const double m[2] = { p[0] + (s * u[0]), p[1] + (s * u[1]) };

		return s > 0 && r < 1 && (u[0] * v[0]) + (u[1] * v[1]) >= 0 &&
		       keeps_stubs(ck, i, m[0], m[1]) &&
		       run_fits(ck, i, p[0], p[1], m[0], m[1]) &&
		       run_fits(ck, i, m[0], m[1], p[6], p[7]);
	}
	return square_run(p[6] - p[0], p[7] - p[1]) &&
	       run_fits(ck, i, p[0], p[1], p[6], p[7]);
}

// Tells the shape of each track (pcb(5), Shape): a run askew, a track
// leaving a pad off its axis or turning short of its stub (faults); a
// turn at an acute angle, a short run, a jog, and a right angle a cut at
// 45 degrees would fit (notes).
static void shapes(struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t(*jn)[2] = NULL;
	size_t njn = decap_joins(ck, &jn);

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const char *net = b->net[t->net].name;
		size_t cross[2] = { 0, 0 };
		int bad[2] = { 0, 0 };
		int dj = is_join(ck, t, jn, njn);

		if (bridge(ck, t)) {
			continue;
		}
		for (int e = 0; e < 2; e++) {
			bad[e] = exit_square(ck, i, e, dj, &cross[e]);
		}
		for (size_t j = 1; j < t->n; j++) {
			const double *a = &t->xy[(2 * j) - 2];
			double dx = a[2] - a[0];
			double dy = a[3] - a[1];
			double len = hypot(dx, dy);
			int inside = in_pad_or_via(ck, t, a[0], a[1]) &&
				     in_pad_or_via(ck, t, a[2], a[3]);

			if (!square_run(dx, dy) && !(bad[0] && cross[0] == j) &&
			    !(bad[1] && cross[1] == j)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "a track of %s runs askew, at "
					       "%.1f degrees",
					       net, degrees(dx, dy));
				shape_told(ck, t->line, dj, a, msg);
			}
			if (len < SHORT_RUN - SLACK && !inside) {
				note(ck, t->line, a[0], a[1],
				     "a track of %s has a run %.3f mm long",
				     net, len);
			} else if (len < t->w - SLACK && !inside && j > 1 &&
				   j + 1 < t->n && jog_fits(ck, i, j)) {
				note(ck, t->line, a[0], a[1],
				     "a track of %s jogs, a run %.3f mm long "
				     "under its width %.3f, where a way round "
				     "it fits",
				     net, len, t->w);
			}
		}
		for (size_t k = 1; k + 1 < t->n; k++) {
			const double *a = &t->xy[(2 * k) - 2];
			double ux = a[2] - a[0];
			double uy = a[3] - a[1];
			double vx = a[4] - a[2];
			double vy = a[5] - a[3];
			double lu = hypot(ux, uy);
			double lv = hypot(vx, vy);
			double dot =
				lu > 0 && lv > 0 ?
					((ux * vx) + (uy * vy)) / (lu * lv) :
					1;

			if (in_pad_or_via(ck, t, a[2], a[3])) {
				continue;
			}
			if (dot < -SQUARE) {
				note(ck, t->line, a[2], a[3],
				     "a track of %s turns at an acute angle, "
				     "its runs meeting at %.1f degrees: an "
				     "acid trap",
				     net,
				     180 - (acos(fmax(dot, -1)) * 180 /
					    3.14159265358979323846));
			} else if (fabs(dot) <= RIGHT_COS &&
				   !joined_there(ck, i, a[2], a[3]) &&
				   cut_fits(ck, i, k)) {
				note(ck, t->line, a[2], a[3],
				     "a track of %s turns at a right angle "
				     "where a cut at 45 degrees fits",
				     net);
			}
		}
	}
	free((void *)jn);
}

// ---- Test points, rails and the heat of soldering

#define TESTPOINT "testpoint" // The symbol of a test point,
#define TP_REF "TP" // and the designators of test points begin so.
#define RAIL_PADS 6 // A rail of more pads has a pour.
#define SMALL_PAD 1.0 // A pad of a small part is no larger, in mm2.

// Whether part p is a test point: of the symbol testpoint, or of one
// pad and a designator beginning TP.
static int testpoint(const struct pcb_part *p)
{
	return !strcmp(p->type, TESTPOINT) ||
	       (p->fp->npad == 1 &&
		!strncmp(pcb_ref(p), TP_REF, strlen(TP_REF)));
}

// Whether part p is flat, no obstacle to a probe: a test point, or of
// contact pads alone (no paste, no hole: a fiducial).
static int flat(const struct pcb_part *p)
{
	if (testpoint(p)) {
		return 1;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (!p->fp->pad[k].nopaste || p->fp->pad[k].hole) {
			return 0;
		}
	}
	return 1;
}

// Tells test point q, probed from its own side, if its pad lies under
// the courtyard of part o of that side, or nearer it than rule probe.
static void probe_room(struct check *ck, size_t q, size_t o)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[q];
	const struct pcb_part *op = &b->part[o];
	char nm[NAME_LEN];

	for (size_t k = 0; k < p->fp->npad; k++) {
		const struct item *x = &ck->it[ck->padbase[q] + k];
		const double mid[2] = { (x->ax + x->bx) / 2,
					(x->ay + x->by) / 2 };
		double g = HUGE_VAL;
		int under = 0;

		for (size_t i = 0; i < pcb_ncourt(op); i++) {
			struct fp_court a = pcb_court_piece(op, i);
			struct item y;
			double at[2];

			memset(&y, 0, sizeof y);
			y.rect = !a.round;
			y.ax = a.v[0];
			y.ay = a.v[1];
			y.bx = a.round ? a.v[0] : a.v[2];
			y.by = a.round ? a.v[1] : a.v[3];
			y.r = a.round ? a.v[2] : 0;
			memcpy(y.box, a.v, sizeof y.box);
			g = fmin(g, gap(x, &y, at));
			under = under ||
				(a.round ? hypot(mid[0] - a.v[0],
						 mid[1] - a.v[1]) < a.v[2] :
					   mid[0] > a.v[0] && mid[0] < a.v[2] &&
						   mid[1] > a.v[1] &&
						   mid[1] < a.v[3]);
		}
		(void)item_name(ck, ck->padbase[q] + k, nm);
		if (under) {
			fault(ck, p->line, mid[0], mid[1],
			      "test point %s lies under the courtyard of %s "
			      "(%s): no probe reaches it",
			      nm, op->name, pcb_ref(op));
			return;
		}
		if (g < b->probe - SLACK) {
			fault(ck, p->line, mid[0], mid[1],
			      "the courtyard of %s (%s) comes %.2f mm from test "
			      "point %s, under rule probe %.2f",
			      op->name, pcb_ref(op), g, nm, b->probe);
			return;
		}
	}
}

// Tells each test point, probed from the side it stands on, with a part
// of that side not flat over it or nearer than rule probe.
static void probes(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed || !testpoint(p)) {
			continue;
		}
		for (size_t o = 0; o < b->npart; o++) {
			const struct pcb_part *op = &b->part[o];

			if (o != q && op->placed && op->bottom == p->bottom &&
			    !op->fp->nocourt && !flat(op)) {
				probe_room(ck, q, o);
			}
		}
	}
}

// Whether the point (x, y) of a track of net n on layer l lies on a
// kept piece of a pour of its net there.
static int on_pour(const struct check *ck, int n, int l, double x, double y)
{
	for (size_t r = 0; r < ck->b.npour; r++) {
		long p = ck->b.pour[r].net == n && ck->b.pour[r].layer == l ?
				 pg_piece_at(&ck->pours[r].cut, x, y) :
				 -1;

		if (p >= 0 && ck->pours[r].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Whether track t touches a pad of a test point at an end.
static int to_testpoint(const struct check *ck, const struct pcb_track *t)
{
	for (int e = 0; e < 2; e++) {
		const double *p = e ? &t->xy[(2 * t->n) - 2] : t->xy;
		size_t at = 0;

		if (pad_at(ck, t->net, t->layer, p[0], p[1], &at) &&
		    testpoint(&ck->b.part[ck->it[at].part])) {
			return 1;
		}
	}
	return 0;
}

// On a board with inner layers, tells each track of a rail (a net of
// class power) longer than rule railtrack off the pours of its net (but
// one to a test point), and each rail with no pour of more than
// RAIL_PADS pads, or pads farther apart than rule railtrack (test points
// aside), told for no track.
static void rails(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char *told = NULL;

	if (b->nlayer <= 2) {
		return;
	}
	told = pcb_alloc(b->nnet + 1);
	memset(told, 0, b->nnet + 1);
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const struct pcb_net *n = &b->net[t->net];
		double len = 0;

		if (!power_net(n) || to_testpoint(ck, t)) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			const double *a = &t->xy[(2 * j) - 2];
			double l = hypot(a[2] - a[0], a[3] - a[1]);
			size_t m = (size_t)(l / STEP) + 1;

			for (size_t k = 0; k < m; k++) {
				double u = ((double)k + 0.5) / (double)m;

				if (!on_pour(ck, t->net, t->layer,
					     a[0] + (u * (a[2] - a[0])),
					     a[1] + (u * (a[3] - a[1])))) {
					len += l / (double)m;
				}
			}
		}
		if (len > b->railtrack + SLACK) {
			told[t->net] = 1;
			fault(ck, t->line, t->xy[0], t->xy[1],
			      "a track of %s, a rail, runs %.1f mm off its "
			      "pours, over rule railtrack %.1f: on a board "
			      "with inner layers a rail is a pour",
			      n->name, len, b->railtrack);
		}
	}
	for (size_t k = 0; k < b->nnet; k++) {
		const struct pcb_net *n = &b->net[k];
		size_t pads = 0;
		double span = 0;
		double at[2] = { 0, 0 };

		if (told[k] || !power_net(n) || has_pour(b, (int)k)) {
			continue;
		}
		for (size_t i = 0; i < n->nend; i++) {
			const struct pcb_part *p = &b->part[n->end[i].part];
			struct pcb_spot s;

			if (!p->placed || testpoint(p)) {
				continue;
			}
			pcb_spot(b, p, n->end[i].pad, &s);
			pads++;
			for (size_t j = 0; j < i; j++) {
				const struct pcb_part *o =
					&b->part[n->end[j].part];
				struct pcb_spot r;

				if (!o->placed || testpoint(o)) {
					continue;
				}
				pcb_spot(b, o, n->end[j].pad, &r);
				if (hypot(s.x - r.x, s.y - r.y) > span) {
					span = hypot(s.x - r.x, s.y - r.y);
					at[0] = s.x;
					at[1] = s.y;
				}
			}
		}
		if (pads > RAIL_PADS || span > b->railtrack + SLACK) {
			fault(ck, b->netline, at[0], at[1],
			      "net %s, a rail of %zu pads %.1f mm apart, has no "
			      "pour: on a board with inner layers a rail is a "
			      "pour",
			      n->name, pads, span);
		}
	}
	free(told);
}

// Whether part p is a small part of two pins: two pads, no net tie, no
// hole, each no larger than SMALL_PAD.
static int small_two_pin(const struct pcb_part *p)
{
	if (p->fp->npad != 2 || p->fp->ntie) {
		return 0;
	}
	for (size_t k = 0; k < 2; k++) {
		const struct fp_pad *d = &p->fp->pad[k];

		if (d->hole || d->w * d->h > SMALL_PAD + SLACK) {
			return 0;
		}
	}
	return 1;
}

// The widest track of its net joining pad item i, 0 for none.
static double widest_join(const struct check *ck, size_t i)
{
	const struct item *x = &ck->it[i];
	double w = 0;

	for (size_t k = 0; k < ck->nit; k++) {
		const struct item *t = &ck->it[k];
		double at[2];

		if (t->kind == SEG && t->net == x->net && same_layer(t, x) &&
		    gap(t, x, at) <= TOUCH) {
			w = fmax(w, 2 * t->r);
		}
	}
	return w;
}

// Whether net n has a plane.
static int has_plane(const struct pcb *b, int n)
{
	for (size_t r = 0; r < b->npour; r++) {
		if (b->pour[r].net == n && b->pour[r].plane != PCB_POUR) {
			return 1;
		}
	}
	return 0;
}

// Tells a small part of two pins heated unevenly: one pad on a net with
// a plane, the other on a net with none, the one joined by a track wider
// than any joining the other, so the plane draws its heat.
static void heat(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed || !small_two_pin(p)) {
			continue;
		}
		for (size_t k = 0; k < 2; k++) {
			int n = pcb_net_of(b, q, k);
			int o = pcb_net_of(b, q, 1 - k);
			size_t a = ck->padbase[q] + k;
			size_t c = ck->padbase[q] + 1 - k;
			double wa = 0;
			double wc = 0;
			char n1[NAME_LEN];
			char n2[NAME_LEN];

			if (n < 0 || o < 0 || !has_plane(b, n) ||
			    has_plane(b, o)) {
				continue;
			}
			wa = widest_join(ck, a);
			wc = widest_join(ck, c);
			if (wc > 0 && wa > wc + SLACK) {
				fault(ck, p->line, ck->it[a].ax, ck->it[a].ay,
				      "heated unevenly: %s joins its net, which "
				      "has a plane, by a track %.3f mm wide, %s "
				      "by one %.3f mm wide at most",
				      item_name(ck, a, n1), wa,
				      item_name(ck, c, n2), wc);
			}
		}
	}
}

// The area of pad a, in mm2.
static double pad_area(const struct fp_pad *a)
{
	return a->shape == PAD_CIRCLE ? M_PI * a->w * a->h / 4 : a->w * a->h;
}

// Tells each part of hotvias (sch(5)) whose footprint has no hot pad,
// and each hot pin (pcbfp(5)) whose largest pad (not a hole) has fewer
// vias under it, vias of its net and plated holes of its pin or net
// whose middle lies in the pad, than its part's hotvias, or, of a part
// of none, than one for each whole square of rule hotpitch in its area,
// and at least one.
static void hot_pads(struct check *ck)
{
	const struct pcb *b = &ck->b;
	const double sq = b->hotpitch * b->hotpitch;
	char nm[NAME_LEN];

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;
		int hot = 0;

		for (size_t k = 0; f && k < f->npad; k++) {
			hot |= f->pad[k].hot;
		}
		if (f && p->hotvias && !hot) {
			fault(ck, p->line, p->x, p->y,
			      "%s (%s) has hotvias %d, but its footprint %s has "
			      "no hot pad (sch(5))",
			      p->name, pcb_ref(p), p->hotvias, p->fpname);
		}
		for (size_t k = 0; p->placed && k < f->npad; k++) {
			const struct fp_pad *a = &f->pad[k];
			const struct item *x = &ck->it[ck->padbase[q] + k];
			double area = pad_area(a);
			size_t need = 1;
			size_t has = 0;
			int largest = a->hot && !a->hole;

			for (size_t m = 0; largest && m < f->npad; m++) {
				const struct fp_pad *c = &f->pad[m];

				largest = m == k || c->hole ||
					  strcmp(c->name, a->name) != 0 ||
					  pad_area(c) < area ||
					  (pad_area(c) == area && m > k);
			}
			if (!largest) {
				continue;
			}
			if (p->hotvias) {
				need = (size_t)p->hotvias;
			} else if (sq > 0 && area / sq >= 2) {
				need = (size_t)floor((area / sq) + SLACK);
			}
			for (size_t i = 0; i < ck->nit; i++) {
				const struct item *y = &ck->it[i];
				int mine =
					y->kind == PAD && y->part == q &&
					!strcmp(f->pad[y->pad].name, a->name);

				if ((y->kind == VIA ||
				     (y->kind == PAD && y->drill > 0)) &&
				    (mine ||
				     (x->net >= 0 && y->net == x->net)) &&
				    disk_gap(x, (y->ax + y->bx) / 2,
					     (y->ay + y->by) / 2, 0) < TOUCH) {
					has++;
				}
			}
			if (has < need && p->hotvias) {
				fault(ck, p->line, (x->ax + x->bx) / 2,
				      (x->ay + x->by) / 2,
				      "hot %s has %zu via%s under it, under the "
				      "%zu of its part's hotvias (sch(5))",
				      item_name(ck, ck->padbase[q] + k, nm),
				      has, has == 1 ? "" : "s", need);
			} else if (has < need) {
				fault(ck, p->line, (x->ax + x->bx) / 2,
				      (x->ay + x->by) / 2,
				      "hot %s has %zu via%s under it, under the "
				      "%zu of rule hotpitch %.2f for its %.2f mm2",
				      item_name(ck, ck->padbase[q] + k, nm),
				      has, has == 1 ? "" : "s", need,
				      b->hotpitch, area);
			}
		}
	}
}

#define CONN_REF "J" // The designators of connectors begin so.

// Whether part p is a through-hole connector: of a designator that
// begins with J, with a plated hole.
static int th_connector(const struct pcb_part *p)
{
	if (strncmp(pcb_ref(p), CONN_REF, strlen(CONN_REF)) != 0) {
		return 0;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (p->fp->pad[k].hole) {
			return 1;
		}
	}
	return 0;
}

// Whether part p is mounted on its surface: soldered pads, no plated
// hole.
static int smt(const struct pcb_part *p)
{
	int soldered = 0;

	for (size_t k = 0; k < p->fp->npad; k++) {
		if (p->fp->pad[k].hole) {
			return 0;
		}
		soldered |= !p->fp->pad[k].nopaste;
	}
	return soldered;
}

// Piece c of a courtyard as an item, for gap.
static struct item court_item(const struct fp_court *c)
{
	struct item y;

	memset(&y, 0, sizeof y);
	y.rect = !c->round;
	y.ax = c->v[0];
	y.ay = c->v[1];
	y.bx = c->round ? c->v[0] : c->v[2];
	y.by = c->round ? c->v[1] : c->v[3];
	y.r = c->round ? c->v[2] : 0;
	memcpy(y.box, c->v, sizeof y.box);
	return y;
}

// Tells each part mounted on its surface whose courtyard comes nearer
// than rule conngap to that of a through-hole connector of its side,
// but overlapping it (parts tells that).
static void connectors(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *j = &b->part[o];

		if (!j->placed || !th_connector(j)) {
			continue;
		}
		for (size_t q = 0; q < b->npart; q++) {
			const struct pcb_part *p = &b->part[q];
			double g = HUGE_VAL;
			double at[2] = { p->x, p->y };

			if (!p->placed || p->bottom != j->bottom || !smt(p) ||
			    overlap_allowed(b, q, o) ||
			    pcb_courts_meet(p, j, SLACK)) {
				continue;
			}
			for (size_t i = 0; i < pcb_ncourt(p); i++) {
				struct fp_court a = pcb_court_piece(p, i);
				struct item x = court_item(&a);

				for (size_t k = 0; k < pcb_ncourt(j); k++) {
					struct fp_court c =
						pcb_court_piece(j, k);
					struct item y = court_item(&c);
					double here[2];
					double d = gap(&x, &y, here);

					if (d < g) {
						g = d;
						at[0] = here[0];
						at[1] = here[1];
					}
				}
			}
			if (g < b->conngap - SLACK) {
				fault(ck, p->line, at[0], at[1],
				      "the courtyard of %s (%s) comes %.2f mm "
				      "from that of connector %s (%s, line %d), "
				      "under rule conngap %.2f",
				      p->name, pcb_ref(p), g, j->name,
				      pcb_ref(j), j->line, b->conngap);
			}
		}
	}
}

#define FIDUCIAL "fiducial" // The symbol of a fiducial.

// Tells each pad of a fiducial whose middle is nearer the edge, the
// outline or a cutout, than rule fidedge, and a board of fewer
// fiducials placed than rule fiducials.
static void fiducials(struct check *ck)
{
	const struct pcb *b = &ck->b;
	int n = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed || strcmp(p->type, FIDUCIAL) != 0) {
			continue;
		}
		n++;
		for (size_t k = 0; k < p->fp->npad; k++) {
			struct pcb_spot s;
			double at[2];
			double d;

			pcb_spot(b, p, k, &s);
			d = pcb_edge_dist(
				b, 0, (const double[4]){ s.x, s.y, s.x, s.y },
				0, at);
			if (d < b->fidedge - SLACK) {
				fault(ck, p->line, s.x, s.y,
				      "fiducial %s (%s) is %.2f mm from the "
				      "edge, under rule fidedge %.2f",
				      p->name, pcb_ref(p), d, b->fidedge);
			}
		}
	}
	if (n < b->fiducials) {
		fault(ck, b->netline, b->board[0], b->board[1],
		      "the board has %d fiducials, under rule fiducials %d", n,
		      b->fiducials);
	}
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

// Whether item, KIND:NAME, is one of the untested list what.
static int lists(const char *what, const char *item)
{
	size_t n = strlen(item);

	for (const char *w = what; *w; w += strcspn(w, ",")) {
		w += *w == ',';
		if (!strncmp(w, item, n) && (w[n] == ',' || !w[n])) {
			return 1;
		}
	}
	return 0;
}

// Notes each untested symbol, pin table and footprint of a part, at
// the line of the part statement of its first part, with the
// designators of all its parts.
static void untested(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t n = b->npart + b->noff;
	char(*what)[UNTESTED_LEN] = pcb_alloc((n + 1) * sizeof *what);

	for (size_t i = 0; i < n; i++) {
		pcb_untested(i < b->npart ? &b->part[i] : &b->off[i - b->npart],
			     what[i], sizeof what[i]);
	}
	for (size_t i = 0; i < n; i++) {
		for (const char *w = what[i]; *w; w += strcspn(w, ",")) {
			char item[UNTESTED_LEN];
			size_t len = 0;
			int seen = 0;

			w += *w == ',';
			len = strcspn(w, ",");
			(void)snprintf(item, sizeof item, "%.*s", (int)len, w);
			for (size_t j = 0; j < i && !seen; j++) {
				seen = lists(what[j], item);
			}
			if (seen) {
				continue;
			}
			if (strchr(item, ':')) {
				*strchr(item, ':') = ' ';
			}
			for (size_t j = i; j < n; j++) {
				const struct pcb_part *q =
					j < b->npart ? &b->part[j] :
						       &b->off[j - b->npart];
				char key[UNTESTED_LEN];

				(void)snprintf(key, sizeof key, "%.*s",
					       (int)len, w);
				if (!lists(what[j], key)) {
					continue;
				}
				if (j == i) {
					printf("%s:%d: note: untested %s: %s",
					       b->file,
					       q->line ? q->line : b->netline,
					       item, pcb_ref(q));
				} else {
					printf(" %s", pcb_ref(q));
				}
			}
			printf("\n");
		}
	}
	free((void *)what);
}

#define MARK_EPS 0.001 // Points of a footprint this near are one, in mm.

// Turns the point (*x, *y) by t quarter turns counterclockwise about
// (cx, cy).
static void quarter(double cx, double cy, int t, double *x, double *y)
{
	double dx = *x - cx;
	double dy = *y - cy;

	for (int i = 0; i < t; i++) {
		double k = dx;

		dx = -dy;
		dy = k;
	}
	*x = cx + dx;
	*y = cy + dy;
}

static int same_pt(double ax, double ay, double bx, double by)
{
	return fabs(ax - bx) < MARK_EPS && fabs(ay - by) < MARK_EPS;
}

// The pad of f that pad k falls on, turned by t quarter turns about
// (cx, cy), alike in shape, size and drill; npad if none.
static size_t pad_onto(const struct fp *f, size_t k, int t, double cx,
		       double cy)
{
	const struct fp_pad *a = &f->pad[k];
	double x = a->x;
	double y = a->y;
	double w = t % 2 ? a->h : a->w;
	double h = t % 2 ? a->w : a->h;

	quarter(cx, cy, t, &x, &y);
	for (size_t m = 0; m < f->npad; m++) {
		const struct fp_pad *c = &f->pad[m];

		if (c->shape == a->shape && c->hole == a->hole &&
		    fabs(c->drill - a->drill) < MARK_EPS &&
		    same_pt(c->x, c->y, x, y) && same_pt(c->w, c->h, w, h)) {
			return m;
		}
	}
	return f->npad;
}

// Whether unplated hole k of f, turned by t quarter turns about
// (cx, cy), falls on one alike.
static int npth_onto(const struct fp *f, size_t k, int t, double cx, double cy)
{
	double x = f->npth[k].x;
	double y = f->npth[k].y;

	quarter(cx, cy, t, &x, &y);
	for (size_t m = 0; m < f->nnpth; m++) {
		if (fabs(f->npth[m].drill - f->npth[k].drill) < MARK_EPS &&
		    same_pt(f->npth[m].x, f->npth[m].y, x, y)) {
			return 1;
		}
	}
	return 0;
}

// Whether the silk line segment of width w from (ax, ay) to (bx, by),
// turned by t quarter turns about (cx, cy), falls on one of f alike.
static int seg_onto(const struct fp *f, double w, double ax, double ay,
		    double bx, double by, int t, double cx, double cy)
{
	quarter(cx, cy, t, &ax, &ay);
	quarter(cx, cy, t, &bx, &by);
	for (size_t i = 0; i < f->nsilk; i++) {
		const struct fp_line *l = &f->silk[i];

		for (size_t j = 0; fabs(l->w - w) < MARK_EPS && j + 1 < l->n;
		     j++) {
			const double *s = &l->xy[2 * j];

			if ((same_pt(s[0], s[1], ax, ay) &&
			     same_pt(s[2], s[3], bx, by)) ||
			    (same_pt(s[0], s[1], bx, by) &&
			     same_pt(s[2], s[3], ax, ay))) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the point (x, y), turned by t quarter turns about (cx, cy),
// falls on a corner of a silk fill of f.
static int corner_onto(const struct fp *f, double x, double y, int t, double cx,
		       double cy)
{
	quarter(cx, cy, t, &x, &y);
	for (size_t i = 0; i < f->nfill; i++) {
		const struct fp_fill *l = &f->fill[i];

		for (size_t j = 0; j < l->at[l->nring]; j++) {
			if (same_pt(l->xy[2 * j], l->xy[(2 * j) + 1], x, y)) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the silkscreen of f, its lines and fills, turned by t quarter
// turns about (cx, cy), falls on itself.
static int silk_onto(const struct fp *f, int t, double cx, double cy)
{
	for (size_t i = 0; i < f->nsilk; i++) {
		const struct fp_line *l = &f->silk[i];

		for (size_t j = 0; j + 1 < l->n; j++) {
			const double *s = &l->xy[2 * j];

			if (!seg_onto(f, l->w, s[0], s[1], s[2], s[3], t, cx,
				      cy)) {
				return 0;
			}
		}
	}
	for (size_t i = 0; i < f->nfill; i++) {
		const struct fp_fill *l = &f->fill[i];

		for (size_t j = 0; j < l->at[l->nring]; j++) {
			if (!corner_onto(f, l->xy[2 * j], l->xy[(2 * j) + 1], t,
					 cx, cy)) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether pins a and c of part p may trade: its netlist swap list
// holds both.
static int may_trade(const struct pcb_part *p, const char *a, const char *c)
{
	return p->swap && lists(p->swap, a) && lists(p->swap, c);
}

// Whether part p is polarized: two of its pads of pins that may not
// trade.
static int polarized(const struct pcb_part *p)
{
	const struct fp *f = p->fp;

	for (size_t k = 0; k < f->npad; k++) {
		for (size_t m = k + 1; m < f->npad; m++) {
			if (strcmp(f->pad[k].name, f->pad[m].name) != 0 &&
			    !may_trade(p, f->pad[k].name, f->pad[m].name)) {
				return 1;
			}
		}
	}
	return 0;
}

// The quarter turns, 1 to 3, about (cx, cy) that bring the pads and
// unplated holes of part p's footprint onto themselves, a pad onto one
// of a pin that may not trade with its own, and the silkscreen onto
// itself: the first, or 0 for none.
static int unmarked_turn(const struct pcb_part *p, double cx, double cy)
{
	const struct fp *f = p->fp;

	for (int t = 1; t < 4; t++) {
		int onto = 1;
		int moved = 0;

		for (size_t k = 0; onto && k < f->npad; k++) {
			size_t m = pad_onto(f, k, t, cx, cy);

			onto = m < f->npad;
			moved = moved ||
				(onto &&
				 strcmp(f->pad[k].name, f->pad[m].name) != 0 &&
				 !may_trade(p, f->pad[k].name, f->pad[m].name));
		}
		for (size_t k = 0; onto && k < f->nnpth; k++) {
			onto = npth_onto(f, k, t, cx, cy);
		}
		if (onto && moved && silk_onto(f, t, cx, cy)) {
			return t;
		}
	}
	return 0;
}

// Tells each polarized part placed by assembly (its footprint not cpl
// no) whose footprint's silkscreen marks no polarity: none, or one that
// a turn bringing its pads onto themselves, a pin onto another, brings
// onto itself.
static void polarity(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;
		double cx = 0;
		double cy = 0;
		int t = 0;

		if (!p->placed || f->nocpl || !polarized(p)) {
			continue;
		}
		for (size_t k = 0; k < f->npad; k++) {
			cx += f->pad[k].x / (double)f->npad;
			cy += f->pad[k].y / (double)f->npad;
		}
		if (!f->nsilk && !f->nfill) {
			fault(ck, p->line, p->x, p->y,
			      "%s (%s) is polarized, but its footprint %s has "
			      "no silkscreen to mark it",
			      p->name, pcb_ref(p), f->name);
		} else if ((t = unmarked_turn(p, cx, cy)) != 0) {
			fault(ck, p->line, p->x, p->y,
			      "%s (%s) is polarized, but the silkscreen of its "
			      "footprint %s marks no way round: turned %d "
			      "degrees, its pads and silkscreen fall on "
			      "themselves",
			      p->name, pcb_ref(p), f->name, 90 * t);
		}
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
	shapes(&ck);
	decaps(&ck);
	probes(&ck);
	rails(&ck);
	heat(&ck);
	fiducials(&ck);
	connectors(&ck);
	hot_pads(&ck);
	polarity(&ck);
	silk(&ck);
	untested(&ck);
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
