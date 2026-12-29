// SPDX-License-Identifier: GPL-3.0-only
// pcbcopper.c -- The copper of a board: its pieces, distances and joins
// Copyright (c) 2026 Stanford Research Systems, Inc.

#include "pcbcopper.h"
#include <ctype.h>
#include <math.h>
#include <string.h>

#define OUTSIDE 1e-3 // Past a box of a set's rings by this, outside them.
#define CAPACITOR "capacitor" // The symbol of a capacitor.
#define LOAD_PINS 3 // A part of this many pads or more is a load.
#define ROOT_HALF 0.70710678118654752440 // The cosine of 45 degrees.
#define RIGHT_COS 0.1737 // Runs meeting at 80 to 100 degrees: a right angle.
#define SLACK 1e-6 // What a rule lets go of rounding, in mm.

// ---- Distances

double pcb_seg_dist(const double p[2], const double a[2], const double b[2],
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

double pcb_seg_seg(const double a[2], const double b[2], const double c[2],
		   const double d[2], double at[2])
{
	const double *p[4] = { a, b, c, d };
	double best = HUGE_VAL;

	if (seg_cross(a, b, c, d)) {
		double q[2];

		(void)pcb_seg_dist(a, c, d, q);
		at[0] = q[0];
		at[1] = q[1];
		return 0;
	}
	for (int i = 0; i < 4; i++) {
		double q[2];
		double e = i < 2 ? pcb_seg_dist(p[i], c, d, q) :
				   pcb_seg_dist(p[i], a, b, q);

		if (e < best) {
			best = e;
			at[0] = (p[i][0] + q[0]) / 2;
			at[1] = (p[i][1] + q[1]) / 2;
		}
	}
	return best;
}

double pcb_seg_box(const double a[2], const double b[2], const double c[4],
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
		double e = pcb_seg_seg(a, b, &k[2 * i], &k[(2 * ((i + 1) % 4))],
				       q);

		if (e < best) {
			best = e;
			at[0] = q[0];
			at[1] = q[1];
		}
	}
	return best;
}

// The box of rect item t, x0 y0 x1 y1, not grown.
static void item_core(const struct pcb_item *t, double k[4])
{
	k[0] = t->ax;
	k[1] = t->ay;
	k[2] = t->bx;
	k[3] = t->by;
}

// The gap between items a and c, one of them a diag box d: all taken
// with d's box turned back square (pcb_unturn), the other's corners
// with it; a point between into at.
static double diag_gap(const struct pcb_item *a, const struct pcb_item *c,
		       double at[2])
{
	const struct pcb_item *d = a->rect && a->diag ? a : c;
	const struct pcb_item *o = d == a ? c : a;
	double k[4];
	double p[8];
	double g = HUGE_VAL;
	double q[2] = { 0, 0 };
	struct pcb_pt back;

	item_core(d, k);
	if (o->rect && o->diag) {
		// Square with it too: its box about its middle turned back.
		struct pcb_pt m =
			pcb_unturn(k, (o->ax + o->bx) / 2, (o->ay + o->by) / 2);
		double hx = (o->bx - o->ax) / 2;
		double hy = (o->by - o->ay) / 2;
		const double e[4] = { m.x - hx, m.y - hy, m.x + hx, m.y + hy };
		double dx = fmax(0, fmax(e[0] - k[2], k[0] - e[2]));
		double dy = fmax(0, fmax(e[1] - k[3], k[1] - e[3]));

		q[0] = (fmax(k[0], e[0]) + fmin(k[2], e[2])) / 2;
		q[1] = (fmax(k[1], e[1]) + fmin(k[3], e[3])) / 2;
		g = hypot(dx, dy);
	} else if (o->rect) {
		// A diamond: the least of its sides to the box, 0 where the
		// box lies in it.
		double e[4];

		item_core(o, e);
		pcb_box_corners(e, 0, p);
		for (int i = 0; i < 4; i++) {
			struct pcb_pt v =
				pcb_unturn(k, p[2 * i], p[(2 * i) + 1]);

			p[2 * i] = v.x;
			p[(2 * i) + 1] = v.y;
		}
		for (int i = 0; i < 4 && g > 0; i++) {
			double w[2];
			double h = pcb_seg_box(&p[2 * i], &p[2 * ((i + 1) % 4)],
					       k, w);

			if (h < g) {
				g = h;
				q[0] = w[0];
				q[1] = w[1];
			}
		}
		if (g > 0 && pcb_in_poly(p, 4, k[0], k[1])) {
			g = 0;
			q[0] = k[0];
			q[1] = k[1];
		}
	} else {
		struct pcb_pt u = pcb_unturn(k, o->ax, o->ay);
		struct pcb_pt v = pcb_unturn(k, o->bx, o->by);

		g = pcb_seg_box((const double[2]){ u.x, u.y },
				(const double[2]){ v.x, v.y }, k, q);
	}
	// The point back where it stands: turned forward about the middle.
	back = pcb_returned(k, q[0], q[1]);
	at[0] = back.x;
	at[1] = back.y;
	return fmax(g - a->r - c->r, 0);
}

double pcb_gap(const struct pcb_item *a, const struct pcb_item *c, double at[2])
{
	const double a0[2] = { a->ax, a->ay };
	const double a1[2] = { a->bx, a->by };
	const double c0[2] = { c->ax, c->ay };
	const double c1[2] = { c->bx, c->by };

	if ((a->rect && a->diag) || (c->rect && c->diag)) {
		return diag_gap(a, c, at);
	}
	if (a->rect && c->rect) {
		const double p[4] = { a->ax, a->ay, a->bx, a->by };
		const double q[4] = { c->ax, c->ay, c->bx, c->by };
		double dx = fmax(0, fmax(q[0] - p[2], p[0] - q[2]));
		double dy = fmax(0, fmax(q[1] - p[3], p[1] - q[3]));

		at[0] = (fmax(p[0], q[0]) + fmin(p[2], q[2])) / 2;
		at[1] = (fmax(p[1], q[1]) + fmin(p[3], q[3])) / 2;
		return fmax(hypot(dx, dy) - a->r - c->r, 0);
	}
	if (a->rect || c->rect) {
		const struct pcb_item *r = a->rect ? a : c;
		const struct pcb_item *s = a->rect ? c : a;
		const double s0[2] = { s->ax, s->ay };
		const double s1[2] = { s->bx, s->by };
		const double k[4] = { r->ax, r->ay, r->bx, r->by };

		return fmax(pcb_seg_box(s0, s1, k, at) - s->r - r->r, 0);
	}
	return fmax(pcb_seg_seg(a0, a1, c0, c1, at) - a->r - c->r, 0);
}

double pcb_gap_mids(const struct pcb_item *a, const struct pcb_item *c,
		    double at[2][2])
{
	(void)pcb_gap(c, a, at[1]);
	return pcb_gap(a, c, at[0]);
}

double pcb_wall_gap(const struct pcb_item *h, const struct pcb_item *c)
{
	struct pcb_item d = *h;
	double at[2];

	if (!(h->drill > 0)) {
		return HUGE_VAL;
	}
	d.rect = 0;
	d.diag = 0;
	d.ax = d.bx = (h->ax + h->bx) / 2;
	d.ay = d.by = (h->ay + h->by) / 2;
	d.r = h->drill / 2;
	return pcb_gap(&d, c, at);
}

double pcb_hole_rule(const struct pcb *b, const struct pcb_item *h)
{
	if (h->kind == PCB_VIA) {
		return b->viaholegap;
	}
	if (h->kind != PCB_PAD || !(h->drill > 0)) {
		return 0;
	}
	return pcb_pad_hole_rule(b, &b->part[h->part], h->pad);
}

int pcb_holes_keep(const struct pcb *b, const struct pcb_item *a,
		   const struct pcb_item *c, double m)
{
	return pcb_wall_gap(a, c) >= pcb_hole_rule(b, a) + m &&
	       pcb_wall_gap(c, a) >= pcb_hole_rule(b, c) + m;
}

double pcb_disk_gap(const struct pcb_item *c, double x, double y, double r)
{
	struct pcb_item d;
	double at[2];

	memset(&d, 0, sizeof d);
	d.ax = d.bx = x;
	d.ay = d.by = y;
	d.r = r;
	return pcb_gap(&d, c, at);
}

int pcb_same_layer(const struct pcb_item *a, const struct pcb_item *c)
{
	return a->layer < 0 || c->layer < 0 || a->layer == c->layer;
}

int pcb_in_poly(const double *xy, size_t n, double x, double y)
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

int pcb_on_pour(const struct pcb *b, const struct pcb_pour *r, size_t q,
		size_t k, const struct pcb_rulearea *a, size_t n)
{
	struct pcb_spot s;

	if (!b->part[q].placed || pcb_net_of(b, q, k) != r->net) {
		return 0;
	}
	pcb_spot(b, &b->part[q], k, &s);
	if ((s.layer >= 0 && s.layer != r->layer) ||
	    !pcb_in_poly(r->xy, r->n, s.x, s.y)) {
		return 0;
	}
	for (size_t i = 0; i < n; i++) {
		if ((a[i].forbid & PCB_KEEP_POURS) &&
		    (a[i].layer < 0 || a[i].layer == r->layer) &&
		    s.x >= a[i].box[0] && s.x <= a[i].box[2] &&
		    s.y >= a[i].box[1] && s.y <= a[i].box[3] &&
		    pcb_in_poly(a[i].xy, a[i].n, s.x, s.y)) {
			return 0;
		}
	}
	return 1;
}

// ---- The pieces of copper and what joins

void pcb_item_box(struct pcb_item *t)
{
	if (t->rect && t->diag) {
		double k[4];

		item_core(t, k);
		pcb_box_bounds(k, 1, t->box);
		t->box[0] -= t->r;
		t->box[1] -= t->r;
		t->box[2] += t->r;
		t->box[3] += t->r;
		return;
	}
	t->box[0] = fmin(t->ax, t->bx) - t->r;
	t->box[1] = fmin(t->ay, t->by) - t->r;
	t->box[2] = fmax(t->ax, t->bx) + t->r;
	t->box[3] = fmax(t->ay, t->by) + t->r;
}

// Adds item t, its box set from its shape.
static void pcb_cu_add(struct pcb_copper *cu, struct pcb_item t)
{
	pcb_item_box(&t);
	cu->it = pcb_grow(cu->it, cu->nit, sizeof *cu->it);
	cu->it[cu->nit++] = t;
}

struct pcb_item pcb_pad_item(const struct pcb *b, size_t q, size_t k)
{
	const struct pcb_part *p = &b->part[q];
	struct pcb_item t;
	struct pcb_spot s;
	double xy[4];

	memset(&t, 0, sizeof t);
	pcb_spot(b, p, k, &s);
	t.kind = PCB_PAD;
	t.net = pcb_net_of(b, q, k);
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
		t.diag = s.diag;
		t.r = pcb_spot_corner(&s);
		t.ax = s.x - (s.w / 2) + t.r;
		t.ay = s.y - (s.h / 2) + t.r;
		t.bx = s.x + (s.w / 2) - t.r;
		t.by = s.y + (s.h / 2) - t.r;
	}
	return t;
}

// Whether (x, y) lies in a hot pad (pcbfp(5)) of the pin of pad item c:
// c itself or another pad of that pin, as a paste window's big pad.
static int in_hot_pin(const struct pcb *b, const struct pcb_item *c, double x,
		      double y)
{
	const struct fp *f = b->part[c->part].fp;

	for (size_t k = 0; k < f->npad; k++) {
		struct pcb_item h;

		if (!f->pad[k].hot ||
		    strcmp(f->pad[k].name, f->pad[c->pad].name) != 0) {
			continue;
		}
		h = pcb_pad_item(b, c->part, k);
		pcb_item_box(&h);
		if (pcb_disk_gap(&h, x, y, 0) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

int pcb_via_near_soldered(const struct pcb *b, const struct pcb_item *x,
			  const struct pcb_item *y, double g, double m)
{
	return x->kind == PCB_VIA && y->kind == PCB_PAD &&
	       pcb_soldered(&b->part[y->part], y->pad) && g < b->viagap + m &&
	       !in_hot_pin(b, y, (x->ax + x->bx) / 2, (x->ay + x->by) / 2);
}

struct pcb_item pcb_seg_item(const struct pcb *b, size_t i, size_t j)
{
	const struct pcb_track *t = &b->track_[i];
	struct pcb_item s;

	memset(&s, 0, sizeof s);
	s.kind = PCB_SEG;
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
	return s;
}

struct pcb_item pcb_via_item(const struct pcb *b, size_t i)
{
	const struct pcb_via *v = &b->via[i];
	struct pcb_item s;

	memset(&s, 0, sizeof s);
	s.kind = PCB_VIA;
	s.net = v->net;
	s.layer = -1;
	s.line = v->line;
	s.ax = s.bx = v->x;
	s.ay = s.by = v->y;
	s.r = v->dia / 2;
	s.drill = v->drill;
	s.via = i;
	return s;
}

// Whether net n is one of b, one whose pads and vias by_net lists.
static int listed_net(const struct pcb *b, int n)
{
	return n >= 0 && (size_t)n < b->nnet;
}

// Lists into cu the pads and the vias of each net, each in order (a
// counting sort).
static void by_net(struct pcb_copper *cu)
{
	const struct pcb *b = cu->b;
	size_t *fill = pcb_alloc((b->nnet + 1) * sizeof *fill);

	cu->netpadat = pcb_alloc((b->nnet + 2) * sizeof *cu->netpadat);
	cu->netviaat = pcb_alloc((b->nnet + 2) * sizeof *cu->netviaat);
	memset(cu->netpadat, 0, (b->nnet + 2) * sizeof *cu->netpadat);
	memset(cu->netviaat, 0, (b->nnet + 2) * sizeof *cu->netviaat);
	for (size_t i = 0; i < cu->nit; i++) {
		const struct pcb_item *o = &cu->it[i];

		if (o->kind == PCB_PAD && listed_net(b, o->net)) {
			cu->netpadat[o->net + 1]++;
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		if (listed_net(b, b->via[i].net)) {
			cu->netviaat[b->via[i].net + 1]++;
		}
	}
	for (size_t n = 0; n < b->nnet; n++) {
		cu->netpadat[n + 1] += cu->netpadat[n];
		cu->netviaat[n + 1] += cu->netviaat[n];
	}
	cu->netpad =
		pcb_alloc((cu->netpadat[b->nnet] + 1) * sizeof *cu->netpad);
	cu->netvia =
		pcb_alloc((cu->netviaat[b->nnet] + 1) * sizeof *cu->netvia);
	memset(fill, 0, (b->nnet + 1) * sizeof *fill);
	for (size_t i = 0; i < cu->nit; i++) {
		const struct pcb_item *o = &cu->it[i];

		if (o->kind == PCB_PAD && listed_net(b, o->net)) {
			cu->netpad[cu->netpadat[o->net] + fill[o->net]++] = i;
		}
	}
	memset(fill, 0, (b->nnet + 1) * sizeof *fill);
	for (size_t i = 0; i < b->nvia; i++) {
		int n = b->via[i].net;

		if (listed_net(b, n)) {
			cu->netvia[cu->netviaat[n] + fill[n]++] = i;
		}
	}
	free(fill);
}

void pcb_gather(struct pcb_copper *cu, const struct pcb *b)
{
	memset(cu, 0, sizeof *cu);
	cu->b = b;
	cu->padbase = pcb_alloc((b->npart + 1) * sizeof *cu->padbase);
	for (size_t q = 0; q < b->npart; q++) {
		cu->padbase[q] = cu->nit;
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			pcb_cu_add(cu, pcb_pad_item(b, q, k));
		}
	}
	cu->padbase[b->npart] = cu->nit;
	for (size_t i = 0; i < b->ntrack; i++) {
		for (size_t j = 1; j < b->track_[i].n; j++) {
			pcb_cu_add(cu, pcb_seg_item(b, i, j));
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		pcb_cu_add(cu, pcb_via_item(b, i));
	}
	cu->reach = fmax(fmax(fmax(b->clearance, b->padgap),
			      fmax(b->holegap, b->holenote)),
			 fmax(b->viaholegap, b->viagap));
	for (size_t n = 0; n < b->nnet; n++) {
		cu->reach = fmax(cu->reach, b->net[n].clearance);
	}
	by_net(cu);
}

double pcb_clearance(const struct pcb *b, const struct pcb_item *x,
		     const struct pcb_item *y)
{
	double d = fmax(x->net >= 0 ? b->net[x->net].clearance : b->clearance,
			y->net >= 0 ? b->net[y->net].clearance : b->clearance);

	return x->kind == PCB_PAD || y->kind == PCB_PAD ? fmax(d, b->padgap) :
							  d;
}

size_t pcb_find(const struct pcb_copper *cu, size_t i)
{
	while (cu->up[i] != i) {
		cu->up[i] = cu->up[cu->up[i]];
		i = cu->up[i];
	}
	return i;
}

static void pcb_join(const struct pcb_copper *cu, size_t a, size_t c)
{
	if (cu->log) {
		struct pcb_joinlog *l = cu->log;

		l->pair = pcb_grow((void *)l->pair, l->n, sizeof *l->pair);
		l->pair[l->n][0] = a;
		l->pair[l->n++][1] = c;
	}
	a = pcb_find(cu, a);
	c = pcb_find(cu, c);
	if (a != c) {
		cu->up[a] = c;
	}
}

int pcb_tied(const struct pcb *b, const struct pcb_item *a,
	     const struct pcb_item *c)
{
	const struct fp *f = b->part[a->part].fp;

	return a->kind == PCB_PAD && c->kind == PCB_PAD && a->part == c->part &&
	       f->pad[a->pad].tie && f->pad[a->pad].tie == f->pad[c->pad].tie;
}

// The width of item a: a pad's narrow side, a track's width, a via's
// diameter.
static double item_width(const struct pcb_item *a)
{
	return (a->rect ? fmin(a->bx - a->ax, a->by - a->ay) : 0) + (2 * a->r);
}

// Item a taken in by d all round: a box first by what its round corners
// do not take.
static void take_in(struct pcb_item *a, double d)
{
	double k = a->rect ? fmax(d - a->r, 0) : 0;

	a->ax += k;
	a->ay += k;
	a->bx -= k;
	a->by -= k;
	a->r = fmax(a->r - d, 0);
}

int pcb_sound(struct pcb_item a, struct pcb_item c)
{
	double in = fmin(item_width(&a), item_width(&c)) / 4;
	double at[2];

	take_in(&a, in);
	take_in(&c, in);
	return pcb_gap(&a, &c, at) <= PCB_TOUCH;
}

int pcb_covered(const struct pcb_copper *cu, size_t a, size_t c)
{
	const struct pcb_item *x = &cu->it[a];
	const struct pcb_item *y = &cu->it[c];
	double at[2];

	(void)pcb_gap(x, y, at);
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *z = &cu->it[k];

		if (k != a && k != c && z->net == x->net &&
		    pcb_same_layer(z, x) && pcb_same_layer(z, y) &&
		    pcb_disk_gap(z, at[0], at[1], 0) <= PCB_TOUCH) {
			return 1;
		}
	}
	for (size_t k = 0; k < cu->b->npour; k++) {
		const struct pcb_pour *o = &cu->b->pour[k];
		struct pcb_item l;
		long p = -1;

		memset(&l, 0, sizeof l);
		l.layer = o->layer;
		if (o->net == x->net && pcb_same_layer(&l, x) &&
		    pcb_same_layer(&l, y)) {
			p = pg_piece_at(&cu->pours[k].cut, at[0], at[1]);
		}
		if (p >= 0 && cu->pours[k].kept[p]) {
			return 1;
		}
	}
	return 0;
}

int pcb_joins(const struct pcb_item *x, const struct pcb_item *y)
{
	double at[2];

	return x->net == y->net && x->net >= 0 && pcb_same_layer(x, y) &&
	       pcb_gap(x, y, at) <= PCB_TOUCH && pcb_sound(*x, *y);
}

int pcb_pair(struct pcb_copper *cu, size_t a, size_t c, double *g, double at[2])
{
	const struct pcb_item *x = &cu->it[a];
	const struct pcb_item *y = &cu->it[c];

	if (!pcb_same_layer(x, y) ||
	    (x->kind == PCB_SEG && y->kind == PCB_SEG &&
	     x->track == y->track)) {
		if (x->kind == PCB_SEG && y->kind == PCB_SEG &&
		    x->track == y->track) {
			pcb_join(cu, a, c);
		}
		return PCB_APART;
	}
	*g = pcb_gap(x, y, at);
	if (x->kind == PCB_PAD && y->kind == PCB_PAD && x->part == y->part &&
	    (x->net == y->net || pcb_tied(cu->b, x, y))) {
		// The footprint's own: pads of one pin join where they touch.
		if (*g <= PCB_TOUCH && x->net == y->net && x->net >= 0) {
			pcb_join(cu, a, c);
		}
		return PCB_APART;
	}
	if (x->net == y->net && x->net >= 0) {
		if (*g <= PCB_TOUCH && !pcb_sound(*x, *y)) {
			cu->graze = pcb_grow((void *)cu->graze, cu->ngraze,
					     sizeof *cu->graze);
			cu->graze[cu->ngraze][0] = a;
			cu->graze[cu->ngraze++][1] = c;
		} else if (*g <= PCB_TOUCH) {
			pcb_join(cu, a, c);
		}
		return PCB_SAME;
	}
	return pcb_tied(cu->b, x, y) ? PCB_APART : PCB_OTHER;
}

// The items, for the sort by their boxes' left sides.
static const struct pcb_item *sorting;

static int by_left(const void *lhs, const void *rhs)
{
	const struct pcb_item *a = &sorting[*(const size_t *)lhs];
	const struct pcb_item *c = &sorting[*(const size_t *)rhs];

	return (a->box[0] > c->box[0]) - (a->box[0] < c->box[0]);
}

// Sorted by their boxes' left sides, each against those after it that
// start before its box, grown by reach, ends.
void pcb_pairs(struct pcb_copper *cu,
	       void (*f)(struct pcb_copper *cu, size_t a, size_t c, void *ctx),
	       void *ctx)
{
	size_t *o = pcb_alloc((cu->nit + 1) * sizeof *o);

	for (size_t i = 0; i < cu->nit; i++) {
		o[i] = i;
	}
	sorting = cu->it;
	qsort(o, cu->nit, sizeof *o, by_left);
	for (size_t i = 0; i < cu->nit; i++) {
		const struct pcb_item *x = &cu->it[o[i]];

		for (size_t j = i + 1; j < cu->nit; j++) {
			const struct pcb_item *y = &cu->it[o[j]];

			if (y->box[0] > x->box[2] + cu->reach) {
				break;
			}
			if (y->box[1] <= x->box[3] + cu->reach &&
			    x->box[1] <= y->box[3] + cu->reach) {
				f(cu, o[i] < o[j] ? o[i] : o[j],
				  o[i] < o[j] ? o[j] : o[i], ctx);
			}
		}
	}
	free(o);
}

void pcb_joined_pins(const struct pcb_copper *cu)
{
	const struct pcb *b = cu->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			for (size_t m = k + 1;
			     p->fp->pad[k].joined && m < p->fp->npad; m++) {
				if (!strcmp(p->fp->pad[k].name,
					    p->fp->pad[m].name)) {
					pcb_join(cu, cu->padbase[q] + k,
						 cu->padbase[q] + m);
				}
			}
		}
	}
}

size_t pcb_piece_end(const struct pg_set *s, size_t i)
{
	size_t e = i + 1;

	while (e < s->n && s->r[e].hole) {
		e++;
	}
	return e;
}

// Joins each kept piece of pour i to each kept piece of pour j that it
// overlaps.
static void join_overlaps(const struct pcb_copper *cu, size_t i, size_t j)
{
	const struct pg_set *u = &cu->pours[i].cut;
	const struct pg_set *v = &cu->pours[j].cut;

	for (size_t a = 0; a < u->n; a = pcb_piece_end(u, a)) {
		struct pg_set pa = { &u->r[a], pcb_piece_end(u, a) - a, 1 };
		const int64_t *ba = u->r[a].box;

		if (!cu->pours[i].kept[u->r[a].piece]) {
			continue;
		}
		for (size_t c = 0; c < v->n; c = pcb_piece_end(v, c)) {
			struct pg_set pc = { &v->r[c], pcb_piece_end(v, c) - c,
					     1 };
			const int64_t *bc = v->r[c].box;
			struct pg_set both;

			if (!cu->pours[j].kept[v->r[c].piece] ||
			    ba[0] >= bc[2] || bc[0] >= ba[2] ||
			    ba[1] >= bc[3] || bc[1] >= ba[3]) {
				continue;
			}
			both = pg_op(&pa, &pc, PG_COMMON);
			if (both.n) {
				pcb_join(cu, cu->pbase[i] + u->r[a].piece,
					 cu->pbase[j] + v->r[c].piece);
			}
			pg_free(&both);
		}
	}
}

// Starts the nodes and their union-find from the pours as filled,
// pours, and joins the kept pieces of pours of one net and layer that
// overlap.
static void cu_pours(struct pcb_copper *cu, struct pcb_area *pours)
{
	const struct pcb *b = cu->b;
	size_t n = cu->nit;

	cu->pours = pours;
	cu->pbase = pcb_alloc((b->npour + 1) * sizeof *cu->pbase);
	for (size_t i = 0; i < b->npour; i++) {
		cu->pbase[i] = n;
		n += cu->pours[i].cut.npiece;
	}
	cu->pbase[b->npour] = n;
	cu->nnode = n;
	cu->up = pcb_alloc((n + 1) * sizeof *cu->up);
	for (size_t i = 0; i < n; i++) {
		cu->up[i] = i;
	}
	for (size_t i = 0; i < b->npour; i++) {
		for (size_t j = 0; j < i; j++) {
			if (b->pour[j].net == b->pour[i].net &&
			    b->pour[j].layer == b->pour[i].layer) {
				join_overlaps(cu, j, i);
			}
		}
	}
}

void pcb_cu_pours(struct pcb_copper *cu)
{
	cu_pours(cu, pcb_pours(cu->b));
}

void pcb_join_pour(const struct pcb_copper *cu, size_t i)
{
	const struct pcb *b = cu->b;
	const struct pcb_pour *r = &b->pour[i];
	const struct pcb_area *a = &cu->pours[i];
	const struct pcb_net *t = &b->net[r->net];
	char *on = pcb_alloc(a->cut.npiece + 1);
	double box[4] = { HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL };

	for (size_t j = 0; j < t->nend; j++) {
		const struct pcb_end *e = &t->end[j];

		if (!b->part[e->part].placed) {
			continue;
		}
		memset(on, 0, a->cut.npiece + 1);
		pcb_pad_pieces(b, &a->cut, r->layer, *e, on);
		for (size_t p = 0; p < a->cut.npiece; p++) {
			if (on[p] && a->kept[p]) {
				pcb_join(cu, cu->padbase[e->part] + e->pad,
					 cu->pbase[i] + p);
			}
		}
	}
	// The box of the rings of the pour, mm, a little more: copper
	// outside it meets no piece.
	for (size_t g = 0; g < a->cut.n; g++) {
		const int64_t *o = a->cut.r[g].box;

		box[0] = fmin(box[0], ((double)o[0] * PG_UNIT) - OUTSIDE);
		box[1] = fmin(box[1], ((double)o[1] * PG_UNIT) - OUTSIDE);
		box[2] = fmax(box[2], ((double)o[2] * PG_UNIT) + OUTSIDE);
		box[3] = fmax(box[3], ((double)o[3] * PG_UNIT) + OUTSIDE);
	}
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *x = &cu->it[k];
		const double s[4] = { x->ax, x->ay, x->bx, x->by };

		if (x->net != r->net || x->kind == PCB_PAD ||
		    (x->kind == PCB_SEG && x->layer != r->layer) ||
		    x->box[2] < box[0] || x->box[0] > box[2] ||
		    x->box[3] < box[1] || x->box[1] > box[3]) {
			continue;
		}
		memset(on, 0, a->cut.npiece + 1);
		pcb_round_pieces(b, &a->cut, s, x->r, a->kept, on);
		for (size_t p = 0; p < a->cut.npiece; p++) {
			if (on[p]) {
				pcb_join(cu, k, cu->pbase[i] + p);
			}
		}
	}
	free(on);
}

static void join_only(struct pcb_copper *cu, size_t a, size_t c, void *ctx)
{
	double g = 0;
	double at[2];

	(void)ctx;
	(void)pcb_pair(cu, a, c, &g, at);
}

void pcb_connect_pours(struct pcb_copper *cu, const struct pcb *b,
		       struct pcb_joinlog *log, struct pcb_area *pours)
{
	pcb_gather(cu, b);
	cu->log = log;
	cu_pours(cu, pours ? pours : pcb_pours(b));
	for (size_t k = 0; k < b->npour; k++) {
		pcb_join_pour(cu, k);
	}
	pcb_pairs(cu, join_only, NULL);
	pcb_joined_pins(cu);
	cu->log = NULL;
}

void pcb_cu_free(struct pcb_copper *cu)
{
	free(cu->it);
	free(cu->padbase);
	free(cu->netpad);
	free(cu->netpadat);
	free(cu->netvia);
	free(cu->netviaat);
	free(cu->up);
	free((void *)cu->graze);
	free(cu->pbase);
	if (cu->pours) {
		pcb_free_pours(cu->b, cu->pours);
	}
	memset(cu, 0, sizeof *cu);
}

int pcb_end_on(const struct pcb_item *o, const struct pcb_item *s, double x,
	       double y)
{
	return pcb_same_layer(o, s) && x >= o->box[0] - PCB_TOUCH &&
	       x <= o->box[2] + PCB_TOUCH && y >= o->box[1] - PCB_TOUCH &&
	       y <= o->box[3] + PCB_TOUCH &&
	       pcb_disk_gap(o, x, y, 0) <= PCB_TOUCH;
}

int pcb_end_meets(const struct pcb_copper *cu, const struct pcb_item *s,
		  double x, double y)
{
	for (size_t i = 0; i < cu->nit; i++) {
		const struct pcb_item *o = &cu->it[i];

		if (!(o->kind == PCB_SEG && o->track == s->track) &&
		    pcb_end_on(o, s, x, y)) {
			return 1;
		}
	}
	for (size_t i = 0; i < cu->b->npour; i++) {
		long p = cu->b->pour[i].layer == s->layer ?
				 pg_piece_at(&cu->pours[i].cut, x, y) :
				 -1;

		if (p >= 0 && cu->pours[i].kept[p]) {
			return 1;
		}
	}
	return 0;
}

int pcb_pad_at(const struct pcb_copper *cu, int n, int l, double x, double y,
	       size_t *at)
{
	// Of a net of b the pads it lists, else all the items.
	int listed = listed_net(cu->b, n);
	size_t k0 = listed ? cu->netpadat[n] : 0;
	size_t k1 = listed ? cu->netpadat[n + 1] : cu->nit;

	for (size_t k = k0; k < k1; k++) {
		size_t i = listed ? cu->netpad[k] : k;
		const struct pcb_item *o = &cu->it[i];

		if (pcb_pad_holds(o, n, l, x, y)) {
			*at = i;
			return 1;
		}
	}
	return 0;
}

int pcb_pad_holds(const struct pcb_item *o, int n, int l, double x, double y)
{
	return o->kind == PCB_PAD && o->net == n && n >= 0 &&
	       (o->layer < 0 || o->layer == l) && x >= o->box[0] - PCB_TOUCH &&
	       x <= o->box[2] + PCB_TOUCH && y >= o->box[1] - PCB_TOUCH &&
	       y <= o->box[3] + PCB_TOUCH &&
	       pcb_disk_gap(o, x, y, 0) <= PCB_TOUCH;
}

// Whether a via of net n stands with its copper over (x, y).
static int pcb_via_over(const struct pcb_copper *cu, int n, double x, double y)
{
	const struct pcb *b = cu->b;
	// Of a net of b the vias it lists, else all.
	int listed = listed_net(b, n);
	size_t k0 = listed ? cu->netviaat[n] : 0;
	size_t k1 = listed ? cu->netviaat[n + 1] : b->nvia;

	for (size_t k = k0; k < k1; k++) {
		const struct pcb_via *v = &b->via[listed ? cu->netvia[k] : k];

		if (v->net == n &&
		    hypot(v->x - x, v->y - y) <= (v->dia / 2) + PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// ---- Keepout areas and mask

int pcb_in_area(const struct pcb_item *x, const double *xy, size_t n)
{
	const double a[2] = { x->ax, x->ay };
	const double c[2] = { x->bx, x->by };
	// A box comes in past touching: its sides PCB_TOUCH in.
	double in = fmax(PCB_TOUCH - x->r, 0);
	const double k[4] = { x->ax + in, x->ay + in, x->bx - in, x->by - in };
	const int diag = x->rect && x->diag;

	if (diag ? pcb_in_poly(xy, n, (x->ax + x->bx) / 2,
			       (x->ay + x->by) / 2) :
		   pcb_in_poly(xy, n, x->ax, x->ay) ||
			    pcb_in_poly(xy, n, x->bx, x->by)) {
		return 1;
	}
	for (size_t i = 0; i < n; i++) {
		struct pcb_pt u =
			diag ? pcb_unturn(k, xy[2 * i], xy[(2 * i) + 1]) :
			       (struct pcb_pt){ xy[2 * i], xy[(2 * i) + 1] };
		size_t j = (i + 1) % n;
		struct pcb_pt v =
			diag ? pcb_unturn(k, xy[2 * j], xy[(2 * j) + 1]) :
			       (struct pcb_pt){ xy[2 * j], xy[(2 * j) + 1] };
		const double e0[2] = { u.x, u.y };
		const double e1[2] = { v.x, v.y };
		double at[2];

		if (x->rect ? pcb_seg_box(e0, e1, k, at) <=
				      fmax(x->r - PCB_TOUCH, 0) :
			      pcb_seg_seg(a, c, e0, e1, at) < x->r) {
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
		if (fabs(d[k]) < PCB_TOUCH) {
			if (s[k] < c[k] - PCB_TOUCH ||
			    s[k] > c[k + 2] + PCB_TOUCH) {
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

int pcb_way_in(const struct pcb_copper *cu, const struct pcb_rulearea *a,
	       const struct pcb_item *x)
{
	const double r = 2 * x->r;
	const double g[4] = { a->box[0] - r, a->box[1] - r, a->box[2] + r,
			      a->box[3] + r };
	const double sg[4] = { x->ax, x->ay, x->bx, x->by };
	double t[4];

	if (x->net < 0 || !clip_seg(sg, g, t)) {
		return 0;
	}
	for (size_t i = 0; i < cu->nit; i++) {
		const struct pcb_item *o = &cu->it[i];
		double c[4];
		double d[4];
		int way = 0;

		if (o->kind != PCB_PAD || o->net != x->net ||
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
		if (t[0] >= c[0] - PCB_TOUCH && t[0] <= c[2] + PCB_TOUCH &&
		    t[1] >= c[1] - PCB_TOUCH && t[1] <= c[3] + PCB_TOUCH &&
		    t[2] >= c[0] - PCB_TOUCH && t[2] <= c[2] + PCB_TOUCH &&
		    t[3] >= c[1] - PCB_TOUCH && t[3] <= c[3] + PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

struct pcb_item pcb_opening_item(const struct pcb *b, const struct pcb_item *x)
{
	struct pcb_item o = *x;
	double m = b->part[x->part].fp->pad[x->pad].mask;

	// A square box grows square, a round one round; what of m the
	// radius cannot take shrinks the box.
	double r = o.rect && !(o.r > 0) ? 0 : fmax(o.r + m, 0);
	double k = m - (r - o.r);

	if (o.rect) {
		o.ax -= k;
		o.ay -= k;
		o.bx += k;
		o.by += k;
	}
	o.r = r;
	pcb_item_box(&o);
	return o;
}

// ---- Decoupling

// The distance from (x, y) to the box of pad s, 0 inside.
static double spot_dist(const struct pcb_spot *s, double x, double y)
{
	if (s->diag) {
		const double c[4] = { s->x - (s->w / 2), s->y - (s->h / 2),
				      s->x + (s->w / 2), s->y + (s->h / 2) };
		struct pcb_pt p = pcb_unturn(c, x, y);

		x = p.x;
		y = p.y;
	}
	return hypot(fmax(fabs(x - s->x) - (s->w / 2), 0),
		     fmax(fabs(y - s->y) - (s->h / 2), 0));
}

static int pcb_ground(const struct pcb *b, int n)
{
	return n >= 0 && strstr(b->net[n].name, PCB_GROUND) != NULL;
}

// Whether net n is of class power or power.NAME.
static int pcb_power_net(const struct pcb_net *n)
{
	size_t k = strlen(PCB_POWER);

	return n->klass && !strncmp(n->klass, PCB_POWER, k) &&
	       (!n->klass[k] || n->klass[k] == '.');
}

// Whether net n is a supply: of class power, and no ground.
static int pcb_supply(const struct pcb *b, int n)
{
	return n >= 0 && pcb_power_net(&b->net[n]) && !pcb_ground(b, n);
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

		if (pcb_ground(b, m)) {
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
static int pcb_capacitor(const struct pcb_part *p, int any)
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
static int nearest_pin(const struct pcb_copper *cu, struct pcb_decoupling *dc,
		       double x, double y, const char *g, size_t len, int loads)
{
	const struct pcb *b = cu->b;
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
		    (loads ? !load_on(b, e->part, dc->net) :
			     pcb_capacitor(p, 1))) {
			continue;
		}
		pcb_spot(b, p, e->pad, &s);
		d = spot_dist(&s, x, y);
		if (d < dc->far) {
			dc->far = d;
			dc->pin = cu->padbase[e->part] + e->pad;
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
static int decap_pin(const struct pcb_copper *cu, struct pcb_decoupling *dc,
		     double x, double y)
{
	const struct pcb *b = cu->b;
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
				dc->pin = cu->padbase[d->pin.part] + k;
			}
		}
		dc->most = d->len;
		dc->line = d->line;
		return 1;
	}
	if (len && (nearest_pin(cu, dc, x, y, n, len, 1) ||
		    nearest_pin(cu, dc, x, y, n, len, 0))) {
		return 1;
	}
	while (len) {
		while (len && n[--len] != '.') {
		}
		if (len && nearest_pin(cu, dc, x, y, n, len, 1)) {
			return 1;
		}
	}
	return nearest_pin(cu, dc, x, y, n, 0, 1);
}

int pcb_is_decap(const struct pcb_copper *cu, size_t q, int any,
		 struct pcb_decoupling *dc)
{
	const struct pcb *b = cu->b;
	const struct pcb_part *p = &b->part[q];
	int n0 = 0;
	int n1 = 0;
	struct pcb_spot s0;
	struct pcb_spot s1;

	if (!p->placed || p->fp->npad != 2 || !pcb_capacitor(p, any)) {
		return 0;
	}
	memset(dc, 0, sizeof *dc);
	n0 = pcb_net_of(b, q, 0);
	n1 = pcb_net_of(b, q, 1);
	if (pcb_supply(b, n0) && pcb_ground(b, n1)) {
		dc->pad = 0;
	} else if (pcb_ground(b, n0) && pcb_supply(b, n1)) {
		dc->pad = 1;
	} else {
		return 0;
	}
	dc->part = q;
	dc->net = dc->pad ? n1 : n0;
	pcb_spot(b, p, 0, &s0);
	pcb_spot(b, p, 1, &s1);
	if (s0.diag) {
		// Along its own sides: s1 turned back about s0.
		const double c[4] = { s0.x, s0.y, s0.x, s0.y };
		struct pcb_pt t = pcb_unturn(c, s1.x, s1.y);

		s1.x = t.x;
		s1.y = t.y;
	}
	dc->len = fmax(fabs(s0.x - s1.x) + ((s0.w + s1.w) / 2),
		       fabs(s0.y - s1.y) + ((s0.h + s1.h) / 2));
	return decap_pin(cu, dc, (s0.x + s1.x) / 2, (s0.y + s1.y) / 2);
}

// ---- The shape of tracks

int pcb_square_run(double dx, double dy)
{
	double x = fabs(dx);
	double y = fabs(dy);

	return x < PCB_SQUARE || y < PCB_SQUARE || fabs(x - y) < PCB_SQUARE;
}

// The way along x or y or at 45 degrees run (dx, dy) goes, as
// pcb_square_run finds it, into d: each of x and y -1, 0 or 1; else
// (none of them, or a run too short to tell) 0 0.
static void square_dir(double dx, double dy, double d[2])
{
	double x = fabs(dx);
	double y = fabs(dy);
	double sx = dx < 0 ? -1 : 1;
	double sy = dy < 0 ? -1 : 1;

	d[0] = 0;
	d[1] = 0;
	if (x < PCB_SQUARE && y < PCB_SQUARE) {
		return;
	}
	if (y < PCB_SQUARE) {
		d[0] = sx;
	} else if (x < PCB_SQUARE) {
		d[1] = sy;
	} else if (fabs(x - y) < PCB_SQUARE) {
		d[0] = sx;
		d[1] = sy;
	}
}

void pcb_cut_ends(const double *a, double w, double p[4])
{
	for (int e = 0; e < 2; e++) {
		// The leg along the run before the corner (back from it), or
		// the run after it.
		double dx = e ? a[4] - a[2] : a[0] - a[2];
		double dy = e ? a[5] - a[3] : a[1] - a[3];
		double d[2];
		double off = 0;

		square_dir(dx, dy, d);
		if (d[0] == 0 && d[1] == 0) {
			d[0] = dx;
			d[1] = dy;
		}
		off = w / hypot(d[0], d[1]);
		p[2 * e] = a[2] + (off * d[0]);
		p[(2 * e) + 1] = a[3] + (off * d[1]);
	}
}

struct pcb_spot pcb_spot_of(const struct pcb_copper *cu, size_t i)
{
	const struct pcb_item *t = &cu->it[i];
	struct pcb_spot s;

	pcb_spot(cu->b, &cu->b->part[t->part], t->pad, &s);
	return s;
}

// A long pad, twice as long as wide or more (not round), is left along
// its length, or across, through a long side, where that side is
// PCB_SIDE_ENTRY times w long or more and p a width w in from its ends;
// another either way.
int pcb_exit_axes(const struct pcb_spot *s, double w, const double p[2])
{
	const double c[4] = { s->x, s->y, s->x, s->y };
	struct pcb_pt u = s->diag ? pcb_unturn(c, p[0], p[1]) :
				    (struct pcb_pt){ p[0], p[1] };
	int alx = s->w > s->h;
	double len = fmax(s->w, s->h);
	double off = fabs(alx ? u.x - s->x : u.y - s->y);

	if (s->shape == PAD_CIRCLE || len < 2 * fmin(s->w, s->h)) {
		return 3;
	}
	if (len >= (PCB_SIDE_ENTRY * w) - PCB_SQUARE &&
	    off <= (len / 2) - w + PCB_SQUARE) {
		return 3;
	}
	return alx ? 1 : 2;
}

// Piece c of a courtyard as an item, for gap.
static struct pcb_item court_item(const struct fp_court *c)
{
	struct pcb_item y;

	memset(&y, 0, sizeof y);
	y.rect = !c->round;
	y.ax = c->v[0];
	y.ay = c->v[1];
	y.bx = c->round ? c->v[0] : c->v[2];
	y.by = c->round ? c->v[1] : c->v[3];
	y.r = c->round ? c->v[2] : 0;
	y.diag = c->diag && !c->round;
	memcpy(y.box, c->v, sizeof y.box);
	return y;
}

double pcb_courts_gap(const struct pcb_part *q, const struct pcb_part *o,
		      double at[2])
{
	double g = HUGE_VAL;

	at[0] = q->x;
	at[1] = q->y;
	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);
		struct pcb_item x = court_item(&a);

		for (size_t k = 0; k < pcb_ncourt(o); k++) {
			struct fp_court c = pcb_court_piece(o, k);
			struct pcb_item y = court_item(&c);
			double here[2];
			double d = pcb_gap(&x, &y, here);

			if (d < g) {
				g = d;
				at[0] = here[0];
				at[1] = here[1];
			}
		}
	}
	return g;
}

int pcb_bridge(const struct pcb_copper *cu, const struct pcb_track *t)
{
	const double *p = t->xy;
	const double *q = &t->xy[(2 * t->n) - 2];
	int alx = fabs(q[1] - p[1]) < PCB_SQUARE;
	size_t at[2];
	struct pcb_spot s[2];
	double across = 0;

	if ((!alx && fabs(q[0] - p[0]) >= PCB_SQUARE) ||
	    !pcb_pad_at(cu, t->net, t->layer, p[0], p[1], &at[0]) ||
	    !pcb_pad_at(cu, t->net, t->layer, q[0], q[1], &at[1]) ||
	    at[0] == at[1]) {
		return 0;
	}
	for (size_t k = 1; k + 1 < t->n; k++) {
		if (fabs(alx ? t->xy[(2 * k) + 1] - p[1] :
			       t->xy[2 * k] - p[0]) >= PCB_SQUARE) {
			return 0;
		}
	}
	s[0] = pcb_spot_of(cu, at[0]);
	s[1] = pcb_spot_of(cu, at[1]);
	if (s[0].diag || s[1].diag) {
		return 0; // Its run is along x or y, not their sides.
	}
	if (hypot(p[0] - s[0].x, p[1] - s[0].y) >= PCB_SQUARE ||
	    hypot(q[0] - s[1].x, q[1] - s[1].y) >= PCB_SQUARE) {
		return 0;
	}
	across = fabs(alx ? q[0] - p[0] : q[1] - p[1]) -
		 ((alx ? s[0].w + s[1].w : s[0].h + s[1].h) / 2);
	return across > PCB_SQUARE &&
	       across <= fmin(alx ? s[0].w : s[0].h, alx ? s[1].w : s[1].h) +
				 PCB_SQUARE &&
	       t->w <= fmin(alx ? s[0].h : s[0].w, alx ? s[1].h : s[1].w) +
			       PCB_SQUARE;
}

int pcb_exit(const struct pcb_copper *cu, const struct pcb_track *t, int e,
	     size_t *pad, size_t *cross, double at[2], double d[2])
{
	const double *in = e ? &t->xy[(2 * t->n) - 2] : t->xy;

	*cross = 0;
	if (!pcb_pad_at(cu, t->net, t->layer, in[0], in[1], pad)) {
		return PCB_EXIT_OK;
	}
	return pcb_exit_from(cu, t, e, &cu->it[*pad], cross, at, d);
}

int pcb_exit_from(const struct pcb_copper *cu, const struct pcb_track *t, int e,
		  const struct pcb_item *x, size_t *cross, double at[2],
		  double d[2])
{
	size_t n = t->n;
	const double *far = e ? t->xy : &t->xy[(2 * n) - 2];
	const double *in = e ? &t->xy[(2 * n) - 2] : t->xy;
	const double *out = NULL;
	struct pcb_spot s;
	double past = 0;
	int axes = 0;
	double dx = 0;
	double dy = 0;
	double ex = 0;
	double ey = 0;

	*cross = 0;
	pcb_spot(cu->b, &cu->b->part[x->part], x->pad, &s);
	for (size_t k = 1; k < n && !out; k++) {
		size_t m = e ? n - 1 - k : k;
		const double *q = &t->xy[2 * m];

		past = pcb_disk_gap(x, q[0], q[1], 0);
		if (past > PCB_SQUARE) {
			out = q;
			*cross = e ? m + 1 : m;
		} else {
			in = q;
		}
	}
	if (!out) {
		return PCB_EXIT_OK;
	}
	axes = pcb_exit_axes(&s, t->w, in);
	dx = out[0] - in[0];
	dy = out[1] - in[1];
	// Of a diag pad, along its sides: the run turned back 45 degrees.
	ex = s.diag ? ROOT_HALF * (dx + dy) : dx;
	ey = s.diag ? ROOT_HALF * (dy - dx) : dy;
	// Where it may leave either way, at 45 degrees too.
	if (!((axes & 1) && fabs(ey) < PCB_SQUARE) &&
	    !((axes & 2) && fabs(ex) < PCB_SQUARE) &&
	    !(axes == 3 && pcb_square_run(ex, ey))) {
		at[0] = in[0];
		at[1] = in[1];
		d[0] = dx;
		d[1] = dy;
		return PCB_EXIT_AXIS;
	}
	if (past >= t->w - PCB_SQUARE || out == far ||
	    (pcb_via_over(cu, t->net, far[0], far[1]) &&
	     hypot(far[0] - out[0], far[1] - out[1]) <=
		     (cu->b->via_dia / 2) + PCB_SQUARE)) {
		return PCB_EXIT_OK;
	}
	at[0] = out[0];
	at[1] = out[1];
	d[0] = past;
	d[1] = 0;
	return PCB_EXIT_SHORT;
}

int pcb_in_pad_or_via(const struct pcb_copper *cu, const struct pcb_track *t,
		      double x, double y)
{
	size_t at = 0;

	return pcb_pad_at(cu, t->net, t->layer, x, y, &at) ||
	       pcb_via_over(cu, t->net, x, y);
}

// Whether other copper of the net of track i joins it at (x, y): a pad,
// a via, another track, or a pour of its net on its layer.
static int joined_there(const struct pcb_copper *cu, size_t i, double x,
			double y)
{
	const struct pcb_track *t = &cu->b->track_[i];

	if (pcb_in_pad_or_via(cu, t, x, y)) {
		return 1;
	}
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *o = &cu->it[k];

		if (o->kind == PCB_SEG && o->track != i && o->net == t->net &&
		    o->layer == t->layer &&
		    pcb_disk_gap(o, x, y, 0) <= PCB_TOUCH) {
			return 1;
		}
	}
	for (size_t k = 0; k < cu->b->npour; k++) {
		long p = cu->b->pour[k].layer == t->layer &&
					 cu->b->pour[k].net == t->net ?
				 pg_piece_at(&cu->pours[k].cut, x, y) :
				 -1;

		if (p >= 0 && cu->pours[k].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Whether point at lies in copper of the net of item c on its layer and
// that of item o: an item of cu but o and the runs of track i.
static int own_fills(const struct pcb_copper *cu, size_t i,
		     const struct pcb_item *o, const struct pcb_item *c,
		     const double at[2])
{
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *z = &cu->it[k];

		if (z != o && !(z->kind == PCB_SEG && z->track == i) &&
		    z->net == c->net && pcb_same_layer(z, c) &&
		    pcb_same_layer(z, o) &&
		    pcb_disk_gap(z, at[0], at[1], 0) <= PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether a run of track i from (ax, ay) to (bx, by), as wide, keeps
// the clearance and rule holegap from copper of other nets and rule
// edge from the edge, touches no copper of its net, but the track's,
// but where it joins it (pcb_sound) or, other than a pad, more copper
// of the net fills the points between (at both ends of a stretch they
// run side by side along), and comes no nearer other copper of its
// net, but the track's, than its clearance without touching it, but
// where more copper of the net fills the gap at the point midway
// (pnr(1)).
static int run_fits(const struct pcb_copper *cu, size_t i, double ax, double ay,
		    double bx, double by)
{
	const struct pcb *b = cu->b;
	const struct pcb_track *t = &b->track_[i];
	struct pcb_item c;
	double at[2];

	memset(&c, 0, sizeof c);
	c.kind = PCB_SEG;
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
	for (size_t j = 0; j < cu->nit; j++) {
		const struct pcb_item *o = &cu->it[j];
		double d = 0;

		if (!pcb_same_layer(o, &c)) {
			continue;
		}
		if (o->net == t->net) {
			double mid[2][2];
			double g = pcb_gap_mids(o, &c, mid);

			if (t->net >= 0 && g <= PCB_TOUCH &&
			    !(o->kind == PCB_SEG && o->track == i) &&
			    !pcb_sound(*o, c) &&
			    (o->kind == PCB_PAD ||
			     !own_fills(cu, SIZE_MAX, o, &c, mid[0]) ||
			     !own_fills(cu, SIZE_MAX, o, &c, mid[1]))) {
				return 0; // A graze.
			}
			if (t->net >= 0 &&
			    !(o->kind == PCB_SEG && o->track == i) &&
			    g > PCB_TOUCH &&
			    g < b->net[t->net].clearance - PCB_TOUCH &&
			    (!own_fills(cu, i, o, &c, mid[0]) ||
			     !own_fills(cu, i, o, &c, mid[1]))) {
				return 0; // A slot.
			}
			continue;
		}
		d = pcb_clearance(b, o, &c);
		if (pcb_gap(o, &c, at) < d - SLACK ||
		    !pcb_holes_keep(b, o, &c, -SLACK)) {
			return 0;
		}
	}
	return 1;
}

// Whether point (x, y) leaves each pad track i ends in a stub of its
// width: no nearer its edge.
static int keeps_stubs(const struct pcb_copper *cu, size_t i, double x,
		       double y)
{
	const struct pcb_track *t = &cu->b->track_[i];

	for (int e = 0; e < 2; e++) {
		const double *p = e ? &t->xy[(2 * t->n) - 2] : t->xy;
		size_t pd = 0;

		if (pcb_pad_at(cu, t->net, t->layer, p[0], p[1], &pd) &&
		    pcb_disk_gap(&cu->it[pd], x, y, 0) < t->w - PCB_SQUARE) {
			return 0;
		}
	}
	return 1;
}

// Whether the run from (x0, y0) to (x1, y1) of track i is no short run
// pcbcheck notes: 0.05 mm long or more, or in a pad or on a via of its
// net.
static int run_long(const struct pcb_copper *cu, size_t i, double x0, double y0,
		    double x1, double y1)
{
	const struct pcb_track *t = &cu->b->track_[i];

	return hypot(x1 - x0, y1 - y0) >= PCB_SHORT_RUN - SLACK ||
	       (pcb_in_pad_or_via(cu, t, x0, y0) &&
		pcb_in_pad_or_via(cu, t, x1, y1));
}

// Whether point j of the points p, between two runs, turns at an acute
// angle but in a pad or on a via of the net of track i.
static int turn_acute(const struct pcb_copper *cu, size_t i, const double *p,
		      size_t j)
{
	const double *a = &p[(2 * j) - 2];
	double ux = a[2] - a[0];
	double uy = a[3] - a[1];
	double vx = a[4] - a[2];
	double vy = a[5] - a[3];

	return (ux * vx) + (uy * vy) <
		       -PCB_SQUARE * hypot(ux, uy) * hypot(vx, vy) &&
	       !pcb_in_pad_or_via(cu, &cu->b->track_[i], a[2], a[3]);
}

// Whether the one run from point j - 2 to j + 1 of the n points xy
// of track i, the way round the jog from j - 1 to j, turns at an acute
// angle from neither run beyond it (turn_acute).
static int turns_kept(const struct pcb_copper *cu, size_t i, const double *xy,
		      size_t n, size_t j)
{
	double q[8]; // Points j - 3, j - 2, j + 1 and j + 2, those there are.
	int before = j >= 3;
	int after = j + 2 < n;
	size_t k = 0;

	if (before) {
		memcpy(q, &xy[(2 * j) - 6], 2 * sizeof *q);
		k = 2;
	}
	memcpy(&q[k], &xy[(2 * j) - 4], 2 * sizeof *q);
	memcpy(&q[k + 2], &xy[(2 * j) + 2], 2 * sizeof *q);
	if (after) {
		memcpy(&q[k + 4], &xy[(2 * j) + 4], 2 * sizeof *q);
	}
	return !(before && turn_acute(cu, i, q, 1)) &&
	       !(after && turn_acute(cu, i, q, before ? 2 : 1));
}

// Whether runs ja to jb of the n points q, track i as it would be, come
// no nearer its other runs than its net's clearance without touching
// them, but where another of its runs or more copper of the net fills
// the gap at the point midway (pnr(1)).
static int self_apart(const struct pcb_copper *cu, size_t i, const double *q,
		      size_t n, size_t ja, size_t jb)
{
	const struct pcb *b = cu->b;
	const struct pcb_track *t = &b->track_[i];
	struct pcb_item c;
	struct pcb_item o;
	struct pcb_item z;
	double at[2][2];

	if (t->net < 0) {
		return 1;
	}
	memset(&c, 0, sizeof c);
	c.kind = PCB_SEG;
	c.net = t->net;
	c.layer = t->layer;
	c.track = i;
	c.r = t->w / 2;
	o = c;
	z = c;
	for (size_t j = ja; j <= jb && j < n; j++) {
		c.ax = q[(2 * j) - 2];
		c.ay = q[(2 * j) - 1];
		c.bx = q[2 * j];
		c.by = q[(2 * j) + 1];
		for (size_t k = 1; k < n; k++) {
			double g = 0;

			if (k + 1 >= j && k <= j + 1) {
				continue; // Itself, or touching it at a point.
			}
			o.ax = q[(2 * k) - 2];
			o.ay = q[(2 * k) - 1];
			o.bx = q[2 * k];
			o.by = q[(2 * k) + 1];
			g = pcb_gap_mids(&o, &c, at);
			if (g <= PCB_TOUCH ||
			    g >= b->net[t->net].clearance - PCB_TOUCH) {
				continue;
			}
			for (int e = 0; e < 2; e++) {
				const double *pt = at[e];
				int filled = 0;

				for (size_t m = 1; m < n && !filled; m++) {
					z.ax = q[(2 * m) - 2];
					z.ay = q[(2 * m) - 1];
					z.bx = q[2 * m];
					z.by = q[(2 * m) + 1];
					filled = m != j && m != k &&
						 pcb_disk_gap(&z, pt[0], pt[1],
							      0) <= PCB_TOUCH;
				}
				if (!filled && !own_fills(cu, i, &o, &c, pt)) {
					return 0;
				}
			}
		}
	}
	return 1;
}

// Whether the run from a to b is one of the n points w, either way.
static int run_among(const double *w, size_t n, const double a[2],
		     const double c[2])
{
	for (size_t k = 1; k < n; k++) {
		const double *p = &w[(2 * k) - 2];

		if ((fabs(p[0] - a[0]) <= PCB_TOUCH &&
		     fabs(p[1] - a[1]) <= PCB_TOUCH &&
		     fabs(p[2] - c[0]) <= PCB_TOUCH &&
		     fabs(p[3] - c[1]) <= PCB_TOUCH) ||
		    (fabs(p[0] - c[0]) <= PCB_TOUCH &&
		     fabs(p[1] - c[1]) <= PCB_TOUCH &&
		     fabs(p[2] - a[0]) <= PCB_TOUCH &&
		     fabs(p[3] - a[1]) <= PCB_TOUCH)) {
			return 1;
		}
	}
	return 0;
}

// Whether pieces x and y of the ns pieces s, nearer each other than
// cl without touching, have a point midway that lies in one of the ng
// runs gone and in none of s but x and y; never two pads.
static int gap_opened(const struct pcb_item *s, size_t ns, size_t x, size_t y,
		      const struct pcb_item *gone, size_t ng, double cl)
{
	double mid[2][2];
	double g = 0;

	if ((s[x].kind == PCB_PAD && s[y].kind == PCB_PAD) ||
	    !pcb_same_layer(&s[x], &s[y])) {
		return 0;
	}
	g = pcb_gap_mids(&s[x], &s[y], mid);
	if (g <= PCB_TOUCH || g >= cl - PCB_TOUCH) {
		return 0;
	}
	for (int e = 0; e < 2; e++) {
		const double *pt = mid[e];
		int was = 0;
		int filled = 0;

		for (size_t m = 0; m < ng && !was; m++) {
			was = pcb_disk_gap(&gone[m], pt[0], pt[1], 0) <=
			      PCB_TOUCH;
		}
		for (size_t m = 0; was && m < ns && !filled; m++) {
			filled = m != x && m != y &&
				 pcb_disk_gap(&s[m], pt[0], pt[1], 0) <=
					 PCB_TOUCH;
		}
		if (was && !filled) {
			return 1;
		}
	}
	return 0;
}

// Whether track i as it would be, the n points w, leaves open no gap
// that copper it takes away filled: no two pieces of copper of its
// net on its layer, runs of w or items of cu but the track's, not two
// pads, nearer each other than its clearance without touching, a
// point midway between which lay in a run of the track taken away and
// lies in none of that copper but theirs (pnr(1)).
static int fills_kept(const struct pcb_copper *cu, size_t i, const double *w,
		      size_t n)
{
	const struct pcb *b = cu->b;
	const struct pcb_track *t = &b->track_[i];
	struct pcb_item *s = NULL; // The runs of w, then the items near.
	struct pcb_item *gone = NULL; // The runs taken away.
	size_t ns = 0;
	size_t ng = 0;
	double box[4] = { HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL };
	double cl = 0;
	int kept = 1;

	if (t->net < 0) {
		return 1;
	}
	cl = b->net[t->net].clearance;
	for (int pass = 0; pass < 2; pass++) {
		size_t m = pass ? t->n : n;
		const double *xy = pass ? t->xy : w;

		for (size_t k = 1; k < m; k++) {
			const double *a = &xy[(2 * k) - 2];
			struct pcb_item z;

			if (pass && run_among(w, n, a, &a[2])) {
				continue;
			}
			memset(&z, 0, sizeof z);
			z.kind = PCB_SEG;
			z.net = t->net;
			z.layer = t->layer;
			z.track = i;
			z.r = t->w / 2;
			z.ax = a[0];
			z.ay = a[1];
			z.bx = a[2];
			z.by = a[3];
			pcb_item_box(&z);
			if (pass) {
				gone = pcb_grow(gone, ng, sizeof *gone);
				gone[ng++] = z;
				box[0] = fmin(box[0], z.box[0]);
				box[1] = fmin(box[1], z.box[1]);
				box[2] = fmax(box[2], z.box[2]);
				box[3] = fmax(box[3], z.box[3]);
			} else {
				s = pcb_grow(s, ns, sizeof *s);
				s[ns++] = z;
			}
		}
	}
	for (size_t k = 0; ng && k < cu->nit; k++) {
		const struct pcb_item *o = &cu->it[k];

		if (o->net == t->net &&
		    !(o->kind == PCB_SEG && o->track == i) &&
		    pcb_same_layer(o, &gone[0]) && o->box[0] < box[2] + cl &&
		    o->box[2] > box[0] - cl && o->box[1] < box[3] + cl &&
		    o->box[3] > box[1] - cl) {
			s = pcb_grow(s, ns, sizeof *s);
			s[ns++] = *o;
		}
	}
	for (size_t x = 0; ng && x < ns && kept; x++) {
		for (size_t y = x + 1; y < ns && kept; y++) {
			kept = !gap_opened(s, ns, x, y, gone, ng, cl);
		}
	}
	free(s);
	free(gone);
	return kept;
}

// Whether track i as it would be, the n points w, leaves each pad it
// ends in as it may (pcb_exit) where the track does.
static int exits_kept(const struct pcb_copper *cu, size_t i, double *w,
		      size_t n)
{
	const struct pcb_track *t = &cu->b->track_[i];
	struct pcb_track u = *t;

	u.xy = w;
	u.n = n;
	for (int e = 0; e < 2; e++) {
		size_t pad = 0;
		size_t cross = 0;
		double at[2];
		double d[2];

		if (pcb_exit(cu, &u, e, &pad, &cross, at, d) != PCB_EXIT_OK &&
		    pcb_exit(cu, t, e, &pad, &cross, at, d) == PCB_EXIT_OK) {
			return 0;
		}
	}
	return 1;
}

// Run k, from point k - 1 to k, of the points xy of track i, into *z.
static void run_item(const struct pcb_copper *cu, size_t i, const double *xy,
		     size_t k, struct pcb_item *z)
{
	const struct pcb_track *t = &cu->b->track_[i];

	memset(z, 0, sizeof *z);
	z->kind = PCB_SEG;
	z->net = t->net;
	z->layer = t->layer;
	z->track = i;
	z->r = t->w / 2;
	z->ax = xy[(2 * k) - 2];
	z->ay = xy[(2 * k) - 1];
	z->bx = xy[2 * k];
	z->by = xy[(2 * k) + 1];
	pcb_item_box(z);
}

// Whether point (x, y) lies in a run of the n points q of track i but
// run j (0 for none): on it as pcb_end_on finds an end of segment s on
// it.
static int runs_hold(const struct pcb_copper *cu, size_t i, const double *q,
		     size_t n, size_t j, const struct pcb_item *s, double x,
		     double y)
{
	for (size_t k = 1; k < n; k++) {
		struct pcb_item z;

		run_item(cu, i, q, k, &z);
		if (k != j && pcb_end_on(&z, s, x, y)) {
			return 1;
		}
	}
	return 0;
}

// Whether end (x, y) of segment item o, which lay on a run of track i,
// lies on copper as the track would be, the n points q: a run of q, or
// copper but track i's that pcb_end_meets finds.
static int end_kept(const struct pcb_copper *cu, size_t i, const double *q,
		    size_t n, const struct pcb_item *o, double x, double y)
{
	if (runs_hold(cu, i, q, n, 0, o, x, y)) {
		return 1;
	}
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *z = &cu->it[k];

		if (!(z->kind == PCB_SEG &&
		      (z->track == i || z->track == o->track)) &&
		    pcb_end_on(z, o, x, y)) {
			return 1;
		}
	}
	for (size_t k = 0; k < cu->b->npour; k++) {
		long p = cu->b->pour[k].layer == o->layer ?
				 pg_piece_at(&cu->pours[k].cut, x, y) :
				 -1;

		if (p >= 0 && cu->pours[k].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Whether track i as it would be, the n points q, keeps the copper of
// its net that met its runs as pcbcheck judges it: each item that
// joined a run (pcb_joins) joins one of q, each end of another track
// that lay on a run (pcb_end_on) lies on copper still (pcb_end_meets),
// and a run of q touches no item of the net but a pad but soundly
// (pcb_sound) or where more copper of the net, not the runs taken away,
// fills the points between (at both ends of a stretch they run side by
// side along).
static int meets_kept(const struct pcb_copper *cu, size_t i, const double *q,
		      size_t n)
{
	const struct pcb_track *t = &cu->b->track_[i];
	double box[4] = { HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL };

	if (t->net < 0 || n < 2) {
		return 1;
	}
	for (size_t k = 0; k < t->n + n; k++) {
		const double *a = k < t->n ? &t->xy[2 * k] : &q[2 * (k - t->n)];

		box[0] = fmin(box[0], a[0] - t->w);
		box[1] = fmin(box[1], a[1] - t->w);
		box[2] = fmax(box[2], a[0] + t->w);
		box[3] = fmax(box[3], a[1] + t->w);
	}
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *o = &cu->it[k];
		struct pcb_item z;
		int was = 0;
		int is = 0;

		run_item(cu, i, q, 1, &z);
		if (o->net != t->net || !pcb_same_layer(o, &z) ||
		    (o->kind == PCB_SEG && o->track == i) ||
		    o->box[0] > box[2] || o->box[2] < box[0] ||
		    o->box[1] > box[3] || o->box[3] < box[1]) {
			continue;
		}
		for (size_t m = 1; m < t->n; m++) {
			run_item(cu, i, t->xy, m, &z);
			was |= pcb_joins(o, &z) ? 1 : 0;
			if (o->kind == PCB_SEG) {
				was |= pcb_end_on(&z, o, o->ax, o->ay) ? 2 : 0;
				was |= pcb_end_on(&z, o, o->bx, o->by) ? 4 : 0;
			}
		}
		for (size_t m = 1; m < n; m++) {
			double mid[2][2];

			run_item(cu, i, q, m, &z);
			is |= pcb_joins(o, &z) ? 1 : 0;
			if (o->kind == PCB_PAD ||
			    pcb_gap_mids(o, &z, mid) > PCB_TOUCH ||
			    pcb_sound(*o, z)) {
				continue;
			}
			for (int e = 0; e < 2; e++) {
				if (!own_fills(cu, i, o, &z, mid[e]) &&
				    !runs_hold(cu, i, q, n, m, &z, mid[e][0],
					       mid[e][1])) {
					return 0; // A graze.
				}
			}
		}
		if ((was & 2) && end_kept(cu, i, q, n, o, o->ax, o->ay)) {
			is |= 2;
		}
		if ((was & 4) && end_kept(cu, i, q, n, o, o->bx, o->by)) {
			is |= 4;
		}
		if (was & ~is) {
			return 0;
		}
	}
	return 1;
}

// fits: the runs either side met at one corner, forward on both, its
// turns no sharper; else, the runs either side parallel, one straight
// run along x or y or at 45 degrees from the start of the run before
// to the end of the run after; keeping the stubs, the new runs keeping
// the clearance and rule holegap from copper of other nets and rule
// edge from the edge, touching no pad of their net but where they join
// it (pcb_sound), none of them under PCB_SHORT_RUN but in a pad
// or on a via of its net, and the one run turning at an acute angle
// from neither run beyond (turn_acute), and the track as it would be
// coming no nearer itself than its clearance (self_apart), taking
// away no copper that filled a gap (fills_kept) nor that copper of its
// net met (meets_kept) and leaving the pads it ends in as it may where
// it did (exits_kept): 1 the runs met, at m,
// 2 one run; else 0.  The jog is the run from point j - 1 to j of the
// n points xy, 2 <= j < n - 1.
static int pcb_jog_fits(const struct pcb_copper *cu, size_t i, const double *xy,
			size_t n, size_t j, double m[2])
{
	const double *p = &xy[(2 * j) - 4]; // Points j - 2 to j + 1.
	const double u[2] = { p[2] - p[0], p[3] - p[1] };
	const double v[2] = { p[6] - p[4], p[7] - p[5] };
	double den = (u[0] * v[1]) - (u[1] * v[0]);
	int kind = 0;

	if (fabs(den) > PCB_SQUARE * hypot(u[0], u[1]) * hypot(v[0], v[1])) {
		// Where the line of the run before meets that of the run after.
		double s =
			(((p[4] - p[0]) * v[1]) - ((p[5] - p[1]) * v[0])) / den;
		double r =
			(((p[4] - p[0]) * u[1]) - ((p[5] - p[1]) * u[0])) / den;
		double du[2];
		double dv[2];
		double dd = 0;

		square_dir(u[0], u[1], du);
		square_dir(v[0], v[1], dv);
		dd = (du[0] * dv[1]) - (du[1] * dv[0]);
		if (dd != 0) {
			// Both runs square: the corner where the line of the
			// run before from its start, along x or y or at 45
			// degrees exactly, meets that of the run after to its
			// end, so the runs to and from it lie so too.
			double c = (((p[6] - p[0]) * dv[1]) -
				    ((p[7] - p[1]) * dv[0])) /
				   dd;

			m[0] = p[0] + (c * du[0]);
			m[1] = p[1] + (c * du[1]);
		} else {
			m[0] = p[0] + (s * u[0]);
			m[1] = p[1] + (s * u[1]);
		}
		// No sharper: at a right angle within PCB_SQUARE, as the
		// points of a cut (cut_fits) are worked out, not read.
		if (s > 0 && r < 1 &&
		    (u[0] * v[0]) + (u[1] * v[1]) >=
			    -PCB_SQUARE * hypot(u[0], u[1]) *
				    hypot(v[0], v[1]) &&
		    keeps_stubs(cu, i, m[0], m[1]) &&
		    run_long(cu, i, p[0], p[1], m[0], m[1]) &&
		    run_long(cu, i, m[0], m[1], p[6], p[7]) &&
		    run_fits(cu, i, p[0], p[1], m[0], m[1]) &&
		    run_fits(cu, i, m[0], m[1], p[6], p[7])) {
			kind = 1;
		}
	} else if (pcb_square_run(p[6] - p[0], p[7] - p[1]) &&
		   run_long(cu, i, p[0], p[1], p[6], p[7]) &&
		   turns_kept(cu, i, xy, n, j) &&
		   run_fits(cu, i, p[0], p[1], p[6], p[7])) {
		kind = 2;
	}
	if (kind) {
		// The track as it would be: the jog's points j - 1 and j
		// taken out, m in their place where the runs meet.
		double *q = pcb_alloc(2 * n * sizeof *q);
		size_t nq = 0;

		for (size_t k = 0; k < n; k++) {
			if (k == j - 1 && kind == 1) {
				q[2 * nq] = m[0];
				q[(2 * nq++) + 1] = m[1];
			} else if (k != j - 1 && k != j) {
				q[2 * nq] = xy[2 * k];
				q[(2 * nq++) + 1] = xy[(2 * k) + 1];
			}
		}
		if (!self_apart(cu, i, q, nq, j - 1, kind == 1 ? j : j - 1) ||
		    !fills_kept(cu, i, q, nq) || !meets_kept(cu, i, q, nq) ||
		    !exits_kept(cu, i, q, nq)) {
			kind = 0;
		}
		free(q);
	}
	return kind;
}

int pcb_jog_noted(const struct pcb_copper *cu, size_t i, size_t j, double m[2])
{
	const struct pcb_track *t = &cu->b->track_[i];
	const double *a = &t->xy[(2 * j) - 2];
	double len = hypot(a[2] - a[0], a[3] - a[1]);
	int inside = pcb_in_pad_or_via(cu, t, a[0], a[1]) &&
		     pcb_in_pad_or_via(cu, t, a[2], a[3]);

	if (inside || len < PCB_SHORT_RUN - SLACK || len >= t->w - SLACK ||
	    j < 2 || j + 1 >= t->n) {
		return 0;
	}
	return pcb_jog_fits(cu, i, t->xy, t->n, j, m);
}

// Whether the run from point j - 1 to j of the n points p, of track i
// cut (its width, pads and net), is short: under 0.05 mm, or between
// two others and shorter than the track is wide, but in a pad or on a
// via of its net; not whether a way round fits, which copper laid
// later can stop, so that a cut refused would come to fit.  A run with
// no point before or after it in p has none in the track.
static int run_short(const struct pcb_copper *cu, size_t i, const double *p,
		     size_t n, size_t j)
{
	const struct pcb_track *t = &cu->b->track_[i];
	const double *a = &p[(2 * j) - 2];
	double len = hypot(a[2] - a[0], a[3] - a[1]);

	if (pcb_in_pad_or_via(cu, t, a[0], a[1]) &&
	    pcb_in_pad_or_via(cu, t, a[2], a[3])) {
		return 0;
	}
	return len < PCB_SHORT_RUN - SLACK ||
	       (len < t->w - SLACK && j >= 2 && j + 1 < n);
}

// Whether point at lies in the copper of a run of track i as it would
// be: of the n points q, in place of its points lo to hi, but run j;
// else of its own runs out of those points.
static int runs_fill(const struct pcb_copper *cu, size_t i, const double *q,
		     size_t n, size_t j, size_t lo, size_t hi,
		     const double at[2])
{
	const struct pcb_track *t = &cu->b->track_[i];
	struct pcb_item z;

	memset(&z, 0, sizeof z);
	z.kind = PCB_SEG;
	z.net = t->net;
	z.layer = t->layer;
	z.track = i;
	z.r = t->w / 2;
	// Runs m - 1 to m of q, then of the track's own points.
	for (size_t m = 1; m < n + t->n; m++) {
		const double *a = NULL;

		if (m == j || m == n || (m > n && m - n > lo && m - n <= hi)) {
			continue;
		}
		a = m < n ? &q[(2 * m) - 2] : &t->xy[(2 * (m - n)) - 2];
		z.ax = a[0];
		z.ay = a[1];
		z.bx = a[2];
		z.by = a[3];
		if (pcb_disk_gap(&z, at[0], at[1], 0) <= PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether runs ja to jb of the n points q, which would be points lo to
// hi of track i, come no nearer other copper of its net, but the
// track's, than its clearance without touching it, but where more
// copper of the net, the track as it would be too, fills the gap at the
// point midway (pnr(1)).
static int runs_apart(const struct pcb_copper *cu, size_t i, const double *q,
		      size_t n, size_t ja, size_t jb, size_t lo, size_t hi)
{
	const struct pcb *b = cu->b;
	const struct pcb_track *t = &b->track_[i];
	struct pcb_item c;
	double at[2][2];

	if (t->net < 0) {
		return 1;
	}
	memset(&c, 0, sizeof c);
	c.kind = PCB_SEG;
	c.net = t->net;
	c.layer = t->layer;
	c.track = i;
	c.r = t->w / 2;
	for (size_t j = ja; j <= jb && j < n; j++) {
		c.ax = q[(2 * j) - 2];
		c.ay = q[(2 * j) - 1];
		c.bx = q[2 * j];
		c.by = q[(2 * j) + 1];
		for (size_t k = 0; k < cu->nit; k++) {
			const struct pcb_item *o = &cu->it[k];
			double g = 0;

			if (o->net != t->net || !pcb_same_layer(o, &c) ||
			    (o->kind == PCB_SEG && o->track == i)) {
				continue;
			}
			g = pcb_gap_mids(o, &c, at);
			if (g <= PCB_TOUCH ||
			    g >= b->net[t->net].clearance - PCB_TOUCH) {
				continue;
			}
			for (int e = 0; e < 2; e++) {
				if (!own_fills(cu, i, o, &c, at[e]) &&
				    !runs_fill(cu, i, q, n, j, lo, hi, at[e])) {
					return 0;
				}
			}
		}
	}
	return 1;
}

// Whether the corner at point k of track i, of runs at right angles,
// can be cut at 45 degrees, legs the track's width: the cut fits
// (run_fits), keeps the stubs and leaves none of the notes of shape: no
// run it shortens or makes under 0.05 mm or short between two others
// (run_short), and, where it takes a leg whole, no acute turn at the
// leg's far end nor the run beyond short.
static int cut_fits(const struct pcb_copper *cu, size_t i, size_t k)
{
	const struct pcb_track *t = &cu->b->track_[i];
	const double *a = &t->xy[(2 * k) - 2];
	double la = hypot(a[2] - a[0], a[3] - a[1]);
	double lc = hypot(a[4] - a[2], a[5] - a[3]);
	double p[4];
	double q[16] = { 0 }; // Points k - 3 to k + 3, the corner cut.
	size_t lo = k >= 3 ? k - 3 : 0;
	size_t hi = k + 3 < t->n ? k + 3 : t->n - 1;
	int keep[2];
	size_t n = 0;
	size_t ia = k - 1 - lo; // Points k - 1 and k + 1 in q.
	size_t ic = 0;

	if (la < t->w - PCB_SQUARE || lc < t->w - PCB_SQUARE) {
		return 0;
	}
	pcb_cut_ends(a, t->w, p);
	if (!keeps_stubs(cu, i, p[0], p[1]) ||
	    !keeps_stubs(cu, i, p[2], p[3]) ||
	    !run_fits(cu, i, p[0], p[1], p[2], p[3])) {
		return 0;
	}
	keep[0] = la - t->w >= PCB_SQUARE;
	keep[1] = lc - t->w >= PCB_SQUARE;
	for (size_t m = lo; m <= hi; m++) {
		for (int e = 0; m == k && e < 2; e++) {
			if (keep[e]) {
				q[2 * n] = p[2 * e];
				q[(2 * n++) + 1] = p[(2 * e) + 1];
			}
		}
		if (m != k) {
			q[2 * n] = t->xy[2 * m];
			q[(2 * n++) + 1] = t->xy[(2 * m) + 1];
		}
	}
	ic = ia + 1 + (size_t)keep[0] + (size_t)keep[1];
	for (size_t j = ia + 1; j <= ic; j++) {
		if (run_short(cu, i, q, n, j)) {
			return 0;
		}
	}
	// Nor a run left by it, the cut run's neighbours, nearer copper of
	// the net than clearance, that the corner filled.
	if (!runs_apart(cu, i, q, n, ia > 0 ? ia : 1, ic + 1, lo, hi)) {
		return 0;
	}
	// Nor nearer its own other runs, the whole track as it would be,
	// nor taking away copper that filled a gap (fills_kept) or that
	// copper of its net met (meets_kept).
	{
		double *w = pcb_alloc(2 * (t->n + 1) * sizeof *w);
		size_t nw = 0;
		int apart = 0;

		for (size_t m = 0; m < lo; m++) {
			w[2 * nw] = t->xy[2 * m];
			w[(2 * nw++) + 1] = t->xy[(2 * m) + 1];
		}
		memcpy(&w[2 * nw], q, 2 * n * sizeof *w);
		nw += n;
		for (size_t m = hi + 1; m < t->n; m++) {
			w[2 * nw] = t->xy[2 * m];
			w[(2 * nw++) + 1] = t->xy[(2 * m) + 1];
		}
		apart = self_apart(cu, i, w, nw, lo + (ia > 0 ? ia : 1),
				   lo + ic + 1) &&
			fills_kept(cu, i, w, nw) && meets_kept(cu, i, w, nw);
		free(w);
		if (!apart) {
			return 0;
		}
	}
	return (keep[0] || ia < 1 ||
		(!turn_acute(cu, i, q, ia) && !run_short(cu, i, q, n, ia))) &&
	       (keep[1] || ic + 1 >= n ||
		(!turn_acute(cu, i, q, ic) && !run_short(cu, i, q, n, ic + 1)));
}

int pcb_cut_noted(const struct pcb_copper *cu, size_t i, size_t k)
{
	const struct pcb_track *t = &cu->b->track_[i];
	const double *a = NULL;
	double ux = 0;
	double uy = 0;
	double vx = 0;
	double vy = 0;
	double lu = 0;
	double lv = 0;

	if (k < 1 || k + 1 >= t->n) {
		return 0;
	}
	a = &t->xy[(2 * k) - 2];
	ux = a[2] - a[0];
	uy = a[3] - a[1];
	vx = a[4] - a[2];
	vy = a[5] - a[3];
	lu = hypot(ux, uy);
	lv = hypot(vx, vy);
	return lu > 0 && lv > 0 &&
	       fabs(((ux * vx) + (uy * vy)) / (lu * lv)) <= RIGHT_COS &&
	       !pcb_in_pad_or_via(cu, t, a[2], a[3]) &&
	       !joined_there(cu, i, a[2], a[3]) && cut_fits(cu, i, k);
}
