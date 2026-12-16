// SPDX-License-Identifier: GPL-3.0-only
// pcbgeom.c -- The shapes of copper and the rules between them
// Copyright (c) 2026 Jakob Kastelic

#include "pcbgeom.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { BOX = 4, BOX_XY = 2 * BOX };
// Beyond what any rule reaches past the copper, in mm: a mask opening
// past its pad (more by the board's maskgrow), a drill's wall inside
// its ring.
#define REACH 1.0
#define ZONE_STEP 0.05 // The least step along a track that tests it in a zone.

// The piece of pad k of placed part q, but for its net (-1).
static struct pcb_piece pad_shape(const struct pcb *b, size_t q, size_t k)
{
	struct pcb_piece it;
	struct pcb_spot s;

	pcb_spot(b, &b->part[q], k, &s);
	memset(&it, 0, sizeof it);
	it.net = -1;
	it.layer = s.layer;
	it.part = (long)q;
	it.pad = (long)k;
	it.link = -1;
	it.what = b->part[q].name;
	it.drill = s.layer < 0 ? s.drill : 0;
	if (s.shape == PAD_CIRCLE) {
		it.ax = it.bx = s.x;
		it.ay = it.by = s.y;
		it.r = s.w / 2;
	} else if (s.shape == PAD_OVAL) {
		double xy[4];

		(void)pcb_spot_oval(&s, xy, &it.r);
		it.ax = xy[0];
		it.ay = xy[1];
		it.bx = xy[2];
		it.by = xy[3];
	} else {
		it.rect = 1;
		it.ax = s.x - (s.w / 2);
		it.ay = s.y - (s.h / 2);
		it.bx = s.x + (s.w / 2);
		it.by = s.y + (s.h / 2);
	}
	return it;
}

struct pcb_piece pcb_pad_piece(const struct pcb *b, size_t q, size_t k)
{
	struct pcb_piece it = pad_shape(b, q, k);

	it.net = pcb_net_of(b, q, k);
	return it;
}

// The piece of unplated hole k of part o (index q): a disk of its
// drill, on every layer, of no net; no copper, but what keeps off it.
static struct pcb_piece npth_piece(const struct pcb_part *o, size_t q, size_t k)
{
	struct pcb_piece h;
	struct pcb_disk d;

	pcb_npth_at(o, k, &d);
	memset(&h, 0, sizeof h);
	h.net = -1;
	h.layer = -1;
	h.ax = h.bx = d.x;
	h.ay = h.by = d.y;
	h.r = d.r;
	h.part = (long)q;
	h.pad = -1;
	h.link = -1;
	return h;
}

struct pcb_piece pcb_new_piece(int n, int l, struct pcb_seg s, double w)
{
	struct pcb_piece it;

	memset(&it, 0, sizeof it);
	it.net = n;
	it.layer = l;
	it.via = l < 0;
	it.ax = s.a.x;
	it.ay = s.a.y;
	it.bx = s.b.x;
	it.by = s.b.y;
	it.r = w / 2;
	it.part = it.pad = it.link = -1;
	return it;
}

struct pcb_piece pcb_seg_piece(const struct pcb *b, const struct pcb_track *t,
			       size_t j)
{
	struct pcb_seg s = { { t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
			     { t->xy[2 * j], t->xy[(2 * j) + 1] } };
	struct pcb_piece it = pcb_new_piece(t->net, t->layer, s, t->w);

	it.what = t->net >= 0 ? b->net[t->net].name : "a track";
	it.link = t->link;
	return it;
}

struct pcb_piece pcb_via_piece(const struct pcb *b, const struct pcb_via *v)
{
	struct pcb_seg s = { { v->x, v->y }, { v->x, v->y } };
	struct pcb_piece it = pcb_new_piece(v->net, -1, s, v->dia);

	(void)b;
	it.what = "a via";
	it.drill = v->drill;
	it.link = v->link;
	return it;
}

double pcb_seg_seg(const struct pcb_seg st[2])
{
	double ax = st[0].a.x;
	double ay = st[0].a.y;
	double bx = st[0].b.x;
	double by = st[0].b.y;
	double cx = st[1].a.x;
	double cy = st[1].a.y;
	double dx = st[1].b.x;
	double dy = st[1].b.y;
	double d = fmin(fmin(pcb_seg_dist(st[0].a, st[1]),
			     pcb_seg_dist(st[0].b, st[1])),
			fmin(pcb_seg_dist(st[1].a, st[0]),
			     pcb_seg_dist(st[1].b, st[0])));
	double d1 = ((bx - ax) * (cy - ay)) - ((by - ay) * (cx - ax));
	double d2 = ((bx - ax) * (dy - ay)) - ((by - ay) * (dx - ax));
	double d3 = ((dx - cx) * (ay - cy)) - ((dy - cy) * (ax - cx));
	double d4 = ((dx - cx) * (by - cy)) - ((dy - cy) * (bx - cx));

	return d1 * d2 < 0 && d3 * d4 < 0 ? 0 : d;
}

double pcb_box_gap(const double *a, const double *c)
{
	return hypot(fmax(0, fmax(c[0] - a[2], a[0] - c[2])),
		     fmax(0, fmax(c[1] - a[3], a[1] - c[3])));
}

// The gap from the segment s, grown by its radius, to the box r.
static double seg_box(const struct pcb_piece *r, const struct pcb_piece *s)
{
	const double c[BOX_XY] = { r->ax, r->ay, r->bx, r->ay,
				   r->bx, r->by, r->ax, r->by };
	double d = INFINITY;

	if ((s->ax >= r->ax && s->ax <= r->bx && s->ay >= r->ay &&
	     s->ay <= r->by) ||
	    (s->bx >= r->ax && s->bx <= r->bx && s->by >= r->ay &&
	     s->by <= r->by)) {
		return 0;
	}
	for (size_t i = 0; i < BOX; i++) {
		struct pcb_seg st[2] = { { { s->ax, s->ay }, { s->bx, s->by } },
					 { { c[2 * i], c[(2 * i) + 1] },
					   { c[((2 * i) + 2) % BOX_XY],
					     c[((2 * i) + 3) % BOX_XY] } } };

		d = fmin(d, pcb_seg_seg(st));
	}
	return fmax(d - s->r, 0);
}

double pcb_gap(const struct pcb_piece *a, const struct pcb_piece *b)
{
	if (a->rect && b->rect) {
		const double p[4] = { a->ax, a->ay, a->bx, a->by };
		const double q[4] = { b->ax, b->ay, b->bx, b->by };

		return pcb_box_gap(p, q);
	}
	if (a->rect || b->rect) {
		return a->rect ? seg_box(a, b) : seg_box(b, a);
	}
	{
		const struct pcb_seg st[2] = {
			{ { a->ax, a->ay }, { a->bx, a->by } },
			{ { b->ax, b->ay }, { b->bx, b->by } }
		};

		return fmax(pcb_seg_seg(st) - a->r - b->r, 0);
	}
}

// The plated hole of piece p into h: a disk at its middle, of its
// drill (of a via of none given, the rule's); returns 0 if it has none.
static int piece_hole(const struct pcb *b, const struct pcb_piece *p,
		      struct pcb_piece *h)
{
	double d = p->drill > 0 ? p->drill : p->via ? b->via_drill : 0;

	if (!(d > 0)) {
		return 0;
	}
	*h = *p;
	h->rect = 0;
	h->ax = h->bx = (p->ax + p->bx) / 2;
	h->ay = h->by = (p->ay + p->by) / 2;
	h->r = d / 2;
	return 1;
}

double pcb_hole_gap(const struct pcb *b, const struct pcb_piece *a,
		    const struct pcb_piece *c)
{
	struct pcb_piece h;
	double g = INFINITY;

	if (piece_hole(b, a, &h)) {
		g = pcb_gap(&h, c);
	}
	if (piece_hole(b, c, &h)) {
		g = fmin(g, pcb_gap(a, &h));
	}
	return g;
}

int pcb_same_layer(const struct pcb_piece *a, const struct pcb_piece *b)
{
	return a->layer < 0 || b->layer < 0 || a->layer == b->layer;
}

// The box of piece p, grown by d.
static void piece_box(const struct pcb_piece *p, double d, double c[4])
{
	double g = (p->rect ? 0 : p->r) + d;

	c[0] = fmin(p->ax, p->bx) - g;
	c[1] = fmin(p->ay, p->by) - g;
	c[2] = fmax(p->ax, p->bx) + g;
	c[3] = fmax(p->ay, p->by) + g;
}

int pcb_joins_pad(struct pcb_piece a, struct pcb_piece c)
{
	double side = a.rect ? fmin(a.bx - a.ax, a.by - a.ay) : 2 * a.r;
	double in = fmin(side, 2 * c.r) / 4;
	double ab[4];
	double cb[4];

	if (a.rect) {
		a.ax += in;
		a.ay += in;
		a.bx -= in;
		a.by -= in;
	} else {
		a.r -= in;
	}
	c.r -= in;
	piece_box(&a, 0, ab);
	piece_box(&c, 0, cb);
	return pcb_box_gap(ab, cb) <= PCB_TOUCH && pcb_same_layer(&a, &c) &&
	       pcb_gap(&a, &c) <= PCB_TOUCH;
}

// How far past a piece of copper a rule reaches, the farthest, in mm.
static double reach(const struct pcb *b)
{
	return fmax(fmax(fmax(b->clearance, b->viagap),
			 fmax(b->maskweb, b->drillgap)),
		    b->holegap) +
	       REACH + b->maskgrow;
}

// The gap between the boxes of pieces p and o.
// The gap between the boxes of pieces p and o along x or y, the
// larger: no more than the gap between the pieces.
static double box_gap(const struct pcb_piece *p, const struct pcb_piece *o)
{
	double c[4];
	double e[4];
	double g = 0;

	piece_box(p, 0, c);
	piece_box(o, 0, e);
	for (int i = 0; i < 2; i++) {
		double d = e[i] - c[i + 2] > c[i] - e[i + 2] ? e[i] - c[i + 2] :
							       c[i] - e[i + 2];

		g = d > g ? d : g;
	}
	return g;
}

static double rule_reach(const struct pcb *b);

// Whether piece o is farther from p than any rule reaches.
static int out_of_reach(const struct pcb *b, const struct pcb_piece *p,
			const struct pcb_piece *o)
{
	double d = rule_reach(b);
	double c[4];
	double e[4];

	piece_box(p, d, c);
	piece_box(o, 0, e);
	return e[0] > c[2] || c[0] > e[2] || e[1] > c[3] || c[1] > e[3];
}

// The index of the copper (pcbgeom.h): a grid of cells, IX_SIDE a side
// at most, each at least IX_CELL mm wide, and in each the pads, the
// segments of tracks and the vias whose boxes reach into it; an item
// whose box is no box (not finite) is in every look.
#define IX_CELL 1.0
// How far a look gathers past the reach of its piece, in mm, so the
// looks of the next pieces near it (the steps of a search along a way)
// find their items among those gathered already.
#define IX_GROW 1.0
enum { IX_PAD, IX_SEG, IX_VIA, IX_KINDS, IX_SIDE = 512, IX_MARGIN = 5 };

struct ix_list {
	size_t *id;
	size_t n, cap;
};

// A pad: its part and pad, its net and its shape.
struct ix_pad {
	size_t q, k;
	int net;
	struct pcb_piece shape;
	double box[4];
};

// A track as it was indexed, to tell that it changed.
struct ix_track {
	int net, layer;
	double w;
	size_t n;
	const double *xy;
	double *copy;
};

struct pcb_index {
	double x0, y0, cell;
	double reach; // Of the rules (reach).
	size_t nx, ny;
	struct ix_list *cells[IX_KINDS];
	struct ix_list always[IX_KINDS];
	struct ix_pad *pad;
	size_t npad;
	// The parts with keep-outs (pcb_keepout) or unplated holes, in
	// order.
	size_t *keep;
	size_t nkeep;
	// Of each segment its track and its point (from point j - 1 to j),
	// and its box.
	size_t (*seg)[2];
	double (*segbox)[4];
	size_t nseg, capseg;
	struct ix_track *track;
	size_t ntrack, captrack;
	struct pcb_via *via;
	double (*viabox)[4];
	size_t nvia, capvia;
	int stale;
	// The look an item was last found in, of each kind.
	unsigned *stamp[IX_KINDS];
	size_t nstamp[IX_KINDS];
	unsigned now;
	// The items of the last look, of each kind, in order, gathered from
	// the cells of box, while have.
	struct ix_list hit[IX_KINDS];
	double box[4];
	int have;
	// The box of the last look's piece, grown by the reach.
	double q[4];
};

// reach, of the index if b has one.
static double rule_reach(const struct pcb *b)
{
	return b->index ? b->index->reach : reach(b);
}

// Room in p (of *cap items of size) for item n.
static void *ix_room(void *p, size_t n, size_t *cap, size_t size)
{
	if (p && n < *cap) {
		return p;
	}
	*cap = *cap ? 2 * *cap : (size_t)16;
	p = realloc(p, *cap * size);
	if (!p) {
		pcb_die("out of memory");
	}
	return p;
}

static void ix_push(struct ix_list *l, size_t id)
{
	l->id = ix_room(l->id, l->n, &l->cap, sizeof *l->id);
	l->id[l->n++] = id;
}

static int ix_finite(const double c[4])
{
	return isfinite(c[0]) && isfinite(c[1]) && isfinite(c[2]) &&
	       isfinite(c[3]);
}

// The cell, of n along the axis from o, of coordinate v: the nearest
// for one off the grid.
static size_t ix_cell(const struct pcb_index *ix, double v, double o, size_t n)
{
	return (size_t)fmax(0,
			    fmin(floor((v - o) / ix->cell), (double)(n - 1)));
}

// The cells of box c, i0 j0 i1 j1, into r: the grid's nearest for a box
// off it, so two boxes that overlap share a cell.
static void ix_span(const struct pcb_index *ix, const double c[4], size_t r[4])
{
	r[0] = ix_cell(ix, c[0], ix->x0, ix->nx);
	r[1] = ix_cell(ix, c[1], ix->y0, ix->ny);
	r[2] = ix_cell(ix, c[2], ix->x0, ix->nx);
	r[3] = ix_cell(ix, c[3], ix->y0, ix->ny);
}

// Lists item id of kind in the cells of box c.
static void ix_put(struct pcb_index *ix, int kind, size_t id, const double c[4])
{
	size_t r[4];

	if (!ix_finite(c)) {
		ix_push(&ix->always[kind], id);
		return;
	}
	ix_span(ix, c, r);
	for (size_t j = r[1]; j <= r[3]; j++) {
		for (size_t i = r[0]; i <= r[2]; i++) {
			ix_push(&ix->cells[kind][(j * ix->nx) + i], id);
		}
	}
}

static void ix_add_track(struct pcb_index *ix, const struct pcb *b)
{
	size_t i = ix->ntrack;
	const struct pcb_track *t = &b->track_[i];
	struct ix_track *s = NULL;

	ix->track = ix_room(ix->track, ix->ntrack, &ix->captrack,
			    sizeof *ix->track);
	s = &ix->track[ix->ntrack++];
	s->net = t->net;
	s->layer = t->layer;
	s->w = t->w;
	s->n = t->n;
	s->xy = t->xy;
	s->copy = pcb_alloc(((2 * t->n) + 1) * sizeof *s->copy);
	if (t->n) {
		memcpy(s->copy, t->xy, 2 * t->n * sizeof *s->copy);
	}
	for (size_t j = 1; j < t->n; j++) {
		struct pcb_piece o = pcb_seg_piece(b, t, j);
		double c[4];

		piece_box(&o, 0, c);
		if (ix->nseg == ix->capseg) {
			size_t cap = ix->capseg;

			ix->segbox = ix_room(ix->segbox, ix->nseg, &cap,
					     sizeof *ix->segbox);
		}
		ix->seg = ix_room(ix->seg, ix->nseg, &ix->capseg,
				  sizeof *ix->seg);
		memcpy(ix->segbox[ix->nseg], c, sizeof c);
		ix->seg[ix->nseg][0] = i;
		ix->seg[ix->nseg][1] = j;
		ix_put(ix, IX_SEG, ix->nseg++, c);
	}
}

static void ix_add_via(struct pcb_index *ix, const struct pcb *b)
{
	struct pcb_piece o = pcb_via_piece(b, &b->via[ix->nvia]);
	double c[4];

	if (ix->nvia == ix->capvia) {
		size_t cap = ix->capvia;

		ix->viabox =
			ix_room(ix->viabox, ix->nvia, &cap, sizeof *ix->viabox);
	}
	ix->via = ix_room(ix->via, ix->nvia, &ix->capvia, sizeof *ix->via);
	ix->via[ix->nvia] = b->via[ix->nvia];
	piece_box(&o, 0, c);
	memcpy(ix->viabox[ix->nvia], c, sizeof c);
	ix_put(ix, IX_VIA, ix->nvia++, c);
}

static int ix_same_track(const struct pcb_index *ix, const struct pcb *b,
			 size_t i)
{
	const struct ix_track *s = &ix->track[i];
	const struct pcb_track *t = &b->track_[i];

	return i < b->ntrack && s->net == t->net && s->layer == t->layer &&
	       !memcmp(&s->w, &t->w, sizeof s->w) && s->n == t->n &&
	       s->xy == t->xy &&
	       (!t->n || !memcmp(s->copy, t->xy, 2 * t->n * sizeof *t->xy));
}

static int ix_same_via(const struct pcb_index *ix, const struct pcb *b,
		       size_t i)
{
	const struct pcb_via *u = &ix->via[i];
	const struct pcb_via *v = &b->via[i];

	return i < b->nvia && u->net == v->net &&
	       !memcmp(&u->x, &v->x, sizeof u->x) &&
	       !memcmp(&u->y, &v->y, sizeof u->y) &&
	       !memcmp(&u->dia, &v->dia, sizeof u->dia) &&
	       !memcmp(&u->drill, &v->drill, sizeof u->drill);
}

// Indexes the tracks and vias of b anew.
static void ix_anew(struct pcb_index *ix, const struct pcb *b)
{
	for (size_t c = 0; c < ix->nx * ix->ny; c++) {
		ix->cells[IX_SEG][c].n = 0;
		ix->cells[IX_VIA][c].n = 0;
	}
	ix->always[IX_SEG].n = ix->always[IX_VIA].n = 0;
	for (size_t i = 0; i < ix->ntrack; i++) {
		free(ix->track[i].copy);
	}
	ix->ntrack = ix->nseg = ix->nvia = 0;
	ix->have = 0;
	while (ix->ntrack < b->ntrack) {
		ix_add_track(ix, b);
	}
	while (ix->nvia < b->nvia) {
		ix_add_via(ix, b);
	}
	ix->stale = 0;
}

// Brings the index to the copper of b: the copper added since indexed,
// or, with copper taken off or changed, all of it anew; then the items
// gathered are no more.
static void ix_sync(struct pcb_index *ix, const struct pcb *b)
{
	if (ix->stale || b->ntrack < ix->ntrack || b->nvia < ix->nvia ||
	    (ix->ntrack && !ix_same_track(ix, b, ix->ntrack - 1)) ||
	    (ix->nvia && !ix_same_via(ix, b, ix->nvia - 1))) {
		ix_anew(ix, b);
		return;
	}
	ix->have = ix->have && ix->ntrack == b->ntrack && ix->nvia == b->nvia;
	while (ix->ntrack < b->ntrack) {
		ix_add_track(ix, b);
	}
	while (ix->nvia < b->nvia) {
		ix_add_via(ix, b);
	}
}

static int ix_order(const void *a, const void *c)
{
	size_t x = *(const size_t *)a;
	size_t y = *(const size_t *)c;

	return (x > y) - (x < y);
}

// The items of kind (n of them) whose boxes reach into the cells of box
// c, into ix->hit[kind], in order, each once.
static void ix_gather(struct pcb_index *ix, int kind, size_t n,
		      const double c[4])
{
	struct ix_list *h = &ix->hit[kind];
	unsigned *st = NULL;
	size_t r[4];

	if (ix->nstamp[kind] < n) {
		ix->stamp[kind] =
			realloc(ix->stamp[kind], n * sizeof *ix->stamp[kind]);
		if (!ix->stamp[kind]) {
			pcb_die("out of memory");
		}
		memset(ix->stamp[kind] + ix->nstamp[kind], 0,
		       (n - ix->nstamp[kind]) * sizeof *ix->stamp[kind]);
		ix->nstamp[kind] = n;
	}
	st = ix->stamp[kind];
	h->n = 0;
	if (!ix_finite(c)) {
		for (size_t i = 0; i < n; i++) {
			ix_push(h, i);
		}
		return;
	}
	ix_span(ix, c, r);
	for (size_t j = r[1]; j <= r[3]; j++) {
		for (size_t i = r[0]; i <= r[2]; i++) {
			const struct ix_list *l =
				&ix->cells[kind][(j * ix->nx) + i];

			for (size_t k = 0; k < l->n; k++) {
				if (st[l->id[k]] != ix->now) {
					st[l->id[k]] = ix->now;
					ix_push(h, l->id[k]);
				}
			}
		}
	}
	for (size_t k = 0; k < ix->always[kind].n; k++) {
		if (st[ix->always[kind].id[k]] != ix->now) {
			st[ix->always[kind].id[k]] = ix->now;
			ix_push(h, ix->always[kind].id[k]);
		}
	}
	if (h->n > 1) {
		qsort(h->id, h->n, sizeof *h->id, ix_order);
	}
}

// Whether the tracks and vias of the last look are as indexed.
static int ix_valid(const struct pcb_index *ix, const struct pcb *b)
{
	for (size_t i = 0; i < ix->hit[IX_SEG].n; i++) {
		if (!ix_same_track(ix, b, ix->seg[ix->hit[IX_SEG].id[i]][0])) {
			return 0;
		}
	}
	for (size_t i = 0; i < ix->hit[IX_VIA].n; i++) {
		if (!ix_same_via(ix, b, ix->hit[IX_VIA].id[i])) {
			return 0;
		}
	}
	return 1;
}

// Finds the pads, segments and vias of b whose boxes may come within
// reach of piece p (out_of_reach), into ix->hit: those gathered for an
// earlier look if its box holds p's reach, else those of the cells of
// that reach grown by IX_GROW.
static void ix_look(struct pcb_index *ix, const struct pcb *b,
		    const struct pcb_piece *p)
{
	double c[4];

	piece_box(p, ix->reach, c);
	memcpy(ix->q, c, sizeof c);
	ix_sync(ix, b);
	if (ix->have && c[0] >= ix->box[0] && c[1] >= ix->box[1] &&
	    c[2] <= ix->box[2] && c[3] <= ix->box[3]) {
		return;
	}
	piece_box(p, ix->reach + IX_GROW, ix->box);
	memcpy(c, ix->box, sizeof c);
	ix->have = 1;
	for (int again = 0; again < 2; again++) {
		if (!++ix->now) {
			for (int k = 0; k < IX_KINDS; k++) {
				if (ix->nstamp[k]) {
					memset(ix->stamp[k], 0,
					       ix->nstamp[k] *
						       sizeof *ix->stamp[k]);
				}
			}
			ix->now = 1;
		}
		ix_gather(ix, IX_PAD, ix->npad, c);
		ix_gather(ix, IX_SEG, ix->nseg, c);
		ix_gather(ix, IX_VIA, ix->nvia, c);
		if (again || ix_valid(ix, b)) {
			return;
		}
		ix_anew(ix, b);
		ix->have = 1;
	}
}

// Whether box e, an item's, may come within reach of the piece of the
// last look (out_of_reach).
static int ix_near(const struct pcb_index *ix, const double e[4])
{
	const double *c = ix->q;

	return !(e[0] > c[2] || c[0] > e[2] || e[1] > c[3] || c[1] > e[3]);
}

// The parameter along segment s, 0 to 1, of its point nearest q.
static double seg_param(struct pcb_seg s, double qx, double qy)
{
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double len = (dx * dx) + (dy * dy);

	if (len <= 0) {
		return 0;
	}
	return fmin(fmax((((qx - s.a.x) * dx) + ((qy - s.a.y) * dy)) / len, 0),
		    1);
}

// The parameter along segment s of its point nearest segment o: where
// they cross, else of the nearest pair of points of the two.
static double seg_near(struct pcb_seg s, struct pcb_seg o)
{
	double rx = s.b.x - s.a.x;
	double ry = s.b.y - s.a.y;
	double ux = o.b.x - o.a.x;
	double uy = o.b.y - o.a.y;
	double den = (rx * uy) - (ry * ux);
	double best = INFINITY;
	double t = 0;
	const double ts[2] = { 0, 1 };

	if (den != 0) {
		double wx = o.a.x - s.a.x;
		double wy = o.a.y - s.a.y;
		double a = ((wx * uy) - (wy * ux)) / den;
		double c = ((wx * ry) - (wy * rx)) / den;

		if (a >= 0 && a <= 1 && c >= 0 && c <= 1) {
			return a;
		}
	}
	// Each end of o to s, and each end of s to o.
	for (int i = 0; i < 2; i++) {
		struct pcb_pt q = i ? o.b : o.a;
		double k = seg_param(s, q.x, q.y);
		double d =
			hypot(s.a.x + (k * rx) - q.x, s.a.y + (k * ry) - q.y);

		if (d < best) {
			best = d;
			t = k;
		}
	}
	for (int i = 0; i < 2; i++) {
		struct pcb_pt q = { s.a.x + (ts[i] * rx),
				    s.a.y + (ts[i] * ry) };
		double d = pcb_seg_dist(q, o);

		if (d < best) {
			best = d;
			t = ts[i];
		}
	}
	return t;
}

// Tells br the rule broken at the point of p nearest the piece o (NULL:
// p's first end); returns 0.
static int breach(struct pcb_breach *br, const char *rule, double limit,
		  double d, const struct pcb_piece *p,
		  const struct pcb_piece *o)
{
	struct pcb_seg s = { { p->ax, p->ay }, { p->bx, p->by } };
	double t = 0;

	if (!br) {
		return 0;
	}
	if (o) {
		struct pcb_seg os = { { o->ax, o->ay }, { o->bx, o->by } };

		t = seg_near(s, os);
	}
	br->rule = rule;
	br->limit = limit;
	br->d = fmax(d, 0);
	br->link = o ? o->link : -1;
	br->at[0] = s.a.x + (t * (s.b.x - s.a.x));
	br->at[1] = s.a.y + (t * (s.b.y - s.a.y));
	return 0;
}

// Names pad o in br: the part as the router names what is in the way,
// the pad as a fault does.
static void name_pad(const struct pcb *b, const struct pcb_piece *o,
		     struct pcb_breach *br)
{
	const struct pcb_part *q = &b->part[o->part];

	if (br) {
		(void)snprintf(br->who, sizeof br->who, "%s (%s)", q->name,
			       pcb_ref(q));
		(void)snprintf(br->what, sizeof br->what, "pad %s.%s (%s)",
			       q->name, q->fp->pad[o->pad].name, pcb_ref(q));
	}
}

// Piece p, a via, against pad o: the via gap from the pads of its net
// soldered, the mask web from every opening soldered, the web of board
// from a hole.
static int via_by_pad(const struct pcb *b, const struct pcb_piece *p,
		      const struct pcb_piece *o, double g,
		      struct pcb_breach *br)
{
	const struct pcb_part *q = &b->part[o->part];
	struct pcb_end at = { (size_t)o->part, (size_t)o->pad };
	int sold = pcb_soldered(q, at.pad);
	struct pcb_spot s;
	double c[4];

	if (o->net == p->net && sold && g < b->viagap - PCB_SLACK) {
		name_pad(b, o, br);
		return breach(br, "viagap", b->viagap, g, p, o);
	}
	for (int side = 0; sold && side < 2; side++) {
		double web = NAN;

		if (!pcb_opening(b, at, side, c)) {
			continue;
		}
		web = pcb_box_disk_gap(c, p->ax, p->ay, p->r);
		if (web < b->maskweb - PCB_SLACK) {
			name_pad(b, o, br);
			return breach(br, "maskweb", b->maskweb, web, p, o);
		}
	}
	pcb_spot(b, q, at.pad, &s);
	if (s.drill > 0 && hypot(s.x - p->ax, s.y - p->ay) - (s.drill / 2) -
					   (b->via_drill / 2) <
				   b->drillgap - PCB_SLACK) {
		name_pad(b, o, br);
		return breach(br, "drillgap", b->drillgap,
			      hypot(s.x - p->ax, s.y - p->ay) - (s.drill / 2) -
				      (b->via_drill / 2),
			      p, o);
	}
	return 1;
}

// Piece p against pad k of part q, of net n: the clearance from a pad
// of another net on its layer, and rule holegap between the plated hole
// of either and the copper of the other; of a via, via_by_pad.
static int pad_legal(const struct pcb *b, const struct pcb_piece *p,
		     const struct pcb_piece *pad, int n, struct pcb_breach *br)
{
	struct pcb_piece o = *pad;
	double g = NAN;

	if (out_of_reach(b, p, &o)) {
		return 1;
	}
	o.net = n;
	// The gap of the boxes is no more than the gap, and past both rules
	// that measure it stands for it.
	g = box_gap(p, &o);
	if (!(g > fmax(b->clearance, b->viagap))) {
		g = pcb_gap(p, &o);
	}
	if (o.net != p->net && pcb_same_layer(p, &o) &&
	    g < b->clearance - PCB_SLACK) {
		name_pad(b, &o, br);
		return breach(br, "clearance", b->clearance, g, p, &o);
	}
	if (o.net != p->net && g < b->holegap - PCB_SLACK) {
		double hg = pcb_hole_gap(b, p, &o);

		if (hg < b->holegap - PCB_SLACK) {
			name_pad(b, &o, br);
			return breach(br, "holegap", b->holegap, hg, p, &o);
		}
	}
	return !p->via || via_by_pad(b, p, &o, g, br);
}

// Piece p against the pads of the board (pad_legal): those the index
// finds about it, or every pad.
static int pads_legal(const struct pcb *b, const struct pcb_piece *p,
		      struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;

	for (size_t i = 0; ix && i < ix->hit[IX_PAD].n; i++) {
		const struct ix_pad *d = &ix->pad[ix->hit[IX_PAD].id[i]];

		if (ix_near(ix, d->box) &&
		    !pad_legal(b, p, &d->shape, d->net, br)) {
			return 0;
		}
	}
	for (size_t q = 0; !ix && q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_piece o = pad_shape(b, q, k);

			if (!out_of_reach(b, p, &o) &&
			    !pad_legal(b, p, &o, pcb_net_of(b, q, k), br)) {
				return 0;
			}
		}
	}
	return 1;
}

// Names the copper o of net in br, a track or a via.
static int name_copper(const struct pcb *b, const char *what,
		       const struct pcb_piece *o, struct pcb_breach *br)
{
	if (br) {
		(void)snprintf(br->who, sizeof br->who, "%s",
			       b->net[o->net].name);
		(void)snprintf(br->what, sizeof br->what, "%s of %s", what,
			       b->net[o->net].name);
	}
	return 0;
}

// Piece p against segment j of track t, of another net.
static int seg_legal(const struct pcb *b, const struct pcb_piece *p,
		     const struct pcb_track *t, size_t j, struct pcb_breach *br)
{
	struct pcb_piece o = pcb_seg_piece(b, t, j);
	double g = NAN;

	if (!pcb_same_layer(p, &o) || out_of_reach(b, p, &o) ||
	    box_gap(p, &o) > fmax(b->clearance, b->holegap)) {
		return 1;
	}
	g = pcb_gap(p, &o);
	if (g < b->clearance - PCB_SLACK) {
		breach(br, "clearance", b->clearance, g, p, &o);
		return name_copper(b, "a track", &o, br);
	}
	g = p->via ? pcb_hole_gap(b, p, &o) : INFINITY;
	if (g < b->holegap - PCB_SLACK) {
		breach(br, "holegap", b->holegap, g, p, &o);
		return name_copper(b, "a track", &o, br);
	}
	return 1;
}

// Piece p against via v: the clearance from it, of another net; of a
// via, the web of board from its drill.
static int via_legal(const struct pcb *b, const struct pcb_piece *p,
		     const struct pcb_via *v, struct pcb_breach *br)
{
	struct pcb_piece o = pcb_via_piece(b, v);
	double g = NAN;
	double far = hypot(v->x - p->ax, v->y - p->ay);

	if (out_of_reach(b, p, &o)) {
		return 1;
	}
	g = pcb_gap(p, &o);
	if (o.net != p->net && g < b->clearance - PCB_SLACK) {
		breach(br, "clearance", b->clearance, g, p, &o);
		return name_copper(b, "a via", &o, br);
	}
	g = o.net != p->net ? pcb_hole_gap(b, p, &o) : INFINITY;
	if (g < b->holegap - PCB_SLACK) {
		breach(br, "holegap", b->holegap, g, p, &o);
		return name_copper(b, "a via", &o, br);
	}
	// Not itself: a via kept that stands there.
	if (p->via && far > PCB_TOUCH &&
	    far - (v->drill / 2) - (b->via_drill / 2) <
		    b->drillgap - PCB_SLACK) {
		breach(br, "drillgap", b->drillgap,
		       far - (v->drill / 2) - (b->via_drill / 2), p, &o);
		return name_copper(b, "a via", &o, br);
	}
	return 1;
}

// Piece p against the tracks and vias of other nets (seg_legal,
// via_legal): those the index finds about it, or all.
static int copper_legal(const struct pcb *b, const struct pcb_piece *p,
			struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;

	for (size_t i = 0; ix && i < ix->hit[IX_SEG].n; i++) {
		const size_t *sg = ix->seg[ix->hit[IX_SEG].id[i]];
		const struct pcb_track *t = &b->track_[sg[0]];

		if (t->net != p->net &&
		    ix_near(ix, ix->segbox[ix->hit[IX_SEG].id[i]]) &&
		    !seg_legal(b, p, t, sg[1], br)) {
			return 0;
		}
	}
	for (size_t i = 0; !ix && i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->net != p->net && j < t->n; j++) {
			if (!seg_legal(b, p, t, j, br)) {
				return 0;
			}
		}
	}
	for (size_t i = 0; ix && i < ix->hit[IX_VIA].n; i++) {
		size_t v = ix->hit[IX_VIA].id[i];

		if (ix_near(ix, ix->viabox[v]) &&
		    !via_legal(b, p, &b->via[v], br)) {
			return 0;
		}
	}
	for (size_t i = 0; !ix && i < b->nvia; i++) {
		if (!via_legal(b, p, &b->via[i], br)) {
			return 0;
		}
	}
	return 1;
}

int pcb_track_keepout(const struct pcb *b, const struct pcb_piece *p, char *why,
		      size_t n, double at[2])
{
	struct pcb_seg s = { { p->ax, p->ay }, { p->bx, p->by } };
	const struct pcb_index *ix = b->index;
	size_t m = ix ? ix->nkeep : b->npart;

	if (p->via || p->rect ||
	    (p->layer != 0 && p->layer + 1 != (int)b->nlayer)) {
		return 0;
	}
	for (size_t i = 0; i < m; i++) {
		size_t q = ix ? ix->keep[i] : i;
		const struct pcb_part *o = &b->part[q];

		for (size_t k = 0; o->placed && o->fp && k < o->fp->npad; k++) {
			struct pcb_disk d;
			struct pcb_pt c;

			if (!pcb_keepout(b, o, k, &d) ||
			    pcb_net_of(b, q, k) == p->net) {
				continue;
			}
			c.x = d.x;
			c.y = d.y;
			if (pcb_seg_dist(c, s) < d.r + p->r - PCB_SLACK) {
				struct pcb_piece h = pad_shape(b, q, k);
				struct pcb_breach br;

				breach(&br, "keepout", 0, 0, p, &h);
				memcpy(at, br.at, sizeof br.at);
				(void)snprintf(why, n, "hole %s.%s (%s)",
					       o->name, o->fp->pad[k].name,
					       pcb_ref(o));
				return (int)q + 1;
			}
		}
		for (size_t k = 0; o->placed && o->fp && k < o->fp->nnpth;
		     k++) {
			struct pcb_disk d;
			struct pcb_pt c;

			if (!pcb_npth_keepout(o, k, &d)) {
				continue;
			}
			c.x = d.x;
			c.y = d.y;
			if (pcb_seg_dist(c, s) < d.r + p->r - PCB_SLACK) {
				struct pcb_piece h = npth_piece(o, q, k);
				struct pcb_breach br;

				breach(&br, "keepout", 0, 0, p, &h);
				memcpy(at, br.at, sizeof br.at);
				pcb_npth_name(o, why, n);
				return (int)q + 1;
			}
		}
	}
	return 0;
}

// Piece p against the unplated holes of the board, whatever its net and
// on every layer: rule holegap from the wall; of a via, rule drillgap
// from it too.
static int npths_legal(const struct pcb *b, const struct pcb_piece *p,
		       struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;
	size_t m = ix ? ix->nkeep : b->npart;

	for (size_t i = 0; i < m; i++) {
		size_t q = ix ? ix->keep[i] : i;
		const struct pcb_part *o = &b->part[q];

		for (size_t k = 0; o->placed && o->fp && k < o->fp->nnpth;
		     k++) {
			struct pcb_piece h = npth_piece(o, q, k);
			const char *rule = NULL;
			double limit = NAN;
			double g = NAN;

			if (out_of_reach(b, p, &h)) {
				continue;
			}
			g = pcb_gap(p, &h);
			if (g < b->holegap - PCB_SLACK) {
				rule = "holegap";
				limit = b->holegap;
			} else if (p->via) {
				g = hypot(h.ax - p->ax, h.ay - p->ay) - h.r -
				    (b->via_drill / 2);
				if (g < b->drillgap - PCB_SLACK) {
					rule = "drillgap";
					limit = b->drillgap;
				}
			}
			if (!rule) {
				continue;
			}
			if (br) {
				(void)snprintf(br->who, sizeof br->who,
					       "%s (%s)", o->name, pcb_ref(o));
				pcb_npth_name(o, br->what, sizeof br->what);
			}
			return breach(br, rule, limit, g, p, &h);
		}
	}
	return 1;
}

// Piece p, a via, against the keep-outs of the holes, whatever its net;
// a track on an outer layer, against those of the holes of other nets.
static int keepouts_legal(const struct pcb *b, const struct pcb_piece *p,
			  struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;
	size_t m = ix ? ix->nkeep : b->npart;
	char hole[sizeof br->what];
	double at[2];
	int h = pcb_track_keepout(b, p, hole, sizeof hole, at);

	if (h) {
		if (br) {
			(void)snprintf(br->who, sizeof br->who, "%s (%s)",
				       b->part[h - 1].name,
				       pcb_ref(&b->part[h - 1]));
			(void)snprintf(br->what, sizeof br->what,
				       "the keep-out of %.1100s", hole);
		}
		breach(br, "keepout", 0, 0, p, NULL);
		if (br) {
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	for (size_t i = 0; p->via && i < m; i++) {
		const struct pcb_part *o = &b->part[ix ? ix->keep[i] : i];
		char why[sizeof br->what];

		if (pcb_keeps(b, o, p->ax, p->ay, p->r, why, sizeof why)) {
			if (br) {
				(void)snprintf(br->who, sizeof br->who,
					       "%s (%s)", o->name, pcb_ref(o));
				(void)snprintf(br->what, sizeof br->what, "%s",
					       why);
			}
			return breach(br, "keepout", 0, 0, p, NULL);
		}
	}
	return 1;
}

int pcb_piece_legal(const struct pcb *b, const struct pcb_piece *p, int edge,
		    struct pcb_breach *br)
{
	const double s[4] = { p->ax, p->ay, p->bx, p->by };
	const struct pcb_closed *c = NULL;
	const struct pcb_rulearea *ra = NULL;
	double at[2] = { p->ax, p->ay };
	double d = NAN;

	if (b->index) {
		ix_look(b->index, b, p);
	}
	if (!pads_legal(b, p, br) || !copper_legal(b, p, br) ||
	    !npths_legal(b, p, br) || !keepouts_legal(b, p, br)) {
		return 0;
	}
	d = edge ? pcb_edge_dist(b, 0, s, p->r, at) : INFINITY;
	if (d < b->edge - PCB_SLACK) {
		breach(br, "edge", b->edge, d, p, NULL);
		if (br) {
			(void)snprintf(br->who, sizeof br->who, "the edge");
			(void)snprintf(br->what, sizeof br->what, "the edge");
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	// A pad is no track or via: a part may stand in a rule area.
	ra = p->part >= 0 ? NULL :
			    pcb_in_rulearea(b, p->net, p->via ? -1 : p->layer,
					    s, p->r, at);
	if (ra) {
		breach(br, "keepout", 0, 0, p, NULL);
		if (br) {
			pcb_rulearea_name(b, ra, br->what, sizeof br->what);
			(void)snprintf(br->who, sizeof br->who, "%s", br->what);
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	c = p->via ? NULL : pcb_in_closed(b, p->net, p->layer, s, p->r, at);
	if (c) {
		breach(br, "strip", 0, 0, p, NULL);
		if (br) {
			(void)snprintf(br->who, sizeof br->who, "%s", c->by);
			(void)snprintf(br->what, sizeof br->what,
				       "line %d (%s)", c->line, c->by);
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	return 1;
}

// Whether the segment s, w wide, lies whole in piece p of the set c: a
// disk of its width at every step of half its width along it.
static int seg_in_piece(const struct pg_set *c, long p, const double *s,
			double w)
{
	double len = hypot(s[2] - s[0], s[3] - s[1]);
	int n = 1 + (int)(len / fmax(w / 2, ZONE_STEP));

	for (int k = 0; k <= n; k++) {
		double x = s[0] + ((s[2] - s[0]) * k / n);
		double y = s[1] + ((s[3] - s[1]) * k / n);

		if (pg_piece_at(c, x, y) != p || !pg_holds(c, x, y, w / 2)) {
			return 0;
		}
	}
	return 1;
}

int pcb_zone_here(const struct pcb *b, size_t l)
{
	const struct pcb_region *r = &b->region[l];

	for (size_t k = 0; k < r->nthing; k++) {
		if (!pcb_round_knows(b, r->thing[k], b->group)) {
			return 0;
		}
	}
	return 1;
}

const struct pcb_region *pcb_track_zoned(const struct pcb *b,
					 const struct pcb_area *a,
					 const struct pcb_track *t, size_t *j)
{
	for (*j = 1; !pcb_is_neck(b, t->link) && *j < t->n; (*j)++) {
		const double *s = t->xy + (2 * *j) - 2;

		for (size_t l = 0; l < b->nregion; l++) {
			long p = b->region[l].net == t->net &&
						 b->region[l].layer ==
							 t->layer &&
						 a[l].kept &&
						 pcb_zone_here(b, l) ?
					 pg_piece_at(&a[l].cut, s[0], s[1]) :
					 -1;

			if (p >= 0 && a[l].kept[p] &&
			    seg_in_piece(&a[l].cut, p, s, t->w)) {
				return pcb_is_stmt_track(b, t->link) ?
					       NULL :
					       &b->region[l];
			}
		}
	}
	return NULL;
}

int pcb_square_run(double dx, double dy)
{
	double x = fabs(dx);
	double y = fabs(dy);

	return x < PCB_SQUARE || y < PCB_SQUARE || fabs(x - y) < PCB_SQUARE;
}

int pcb_sharp_turn(const double *xy, size_t k)
{
	const double *a = xy + (2 * k) - 2;
	const double d[4] = { a[2] - a[0], a[3] - a[1], a[4] - a[2],
			      a[5] - a[3] };

	return (d[0] * d[2]) + (d[1] * d[3]) <
	       -PCB_SQUARE * fmax(hypot(d[0], d[1]), hypot(d[2], d[3]));
}

int pcb_short_run(double dx, double dy)
{
	return hypot(dx, dy) < PCB_SHORT_RUN - PCB_SLACK;
}

// Appends point q to the points xy (*m of them), unless it is the last.
static void jog_put(double *xy, size_t *m, const double *q)
{
	if (*m && hypot(xy[(2 * *m) - 2] - q[0], xy[(2 * *m) - 1] - q[1]) <
			  PCB_SLACK) {
		return;
	}
	xy[2 * *m] = q[0];
	xy[(2 * *m) + 1] = q[1];
	(*m)++;
}

// Of the points xy (n of them), the turns at right angles of runs
// neither of them short (pcb_short_run) into c[0], the sharp turns
// (pcb_sharp_turn) into c[1].
static void jog_turns(const double *xy, size_t n, size_t c[2])
{
	c[0] = c[1] = 0;
	for (size_t k = 1; k + 1 < n; k++) {
		const double *a = xy + (2 * k) - 2;
		const double d[4] = { a[2] - a[0], a[3] - a[1], a[4] - a[2],
				      a[5] - a[3] };
		double l1 = hypot(d[0], d[1]);
		double l2 = hypot(d[2], d[3]);

		c[0] += !pcb_short_run(d[0], d[1]) &&
			!pcb_short_run(d[2], d[3]) &&
			fabs((d[0] * d[2]) + (d[1] * d[3])) <=
				PCB_SQUARE * l1 * l2;
		c[1] += pcb_sharp_turn(xy, k) != 0;
	}
}

// Drops each point of q (*nq of them) but the first and the last where
// its runs go on the one way: one run.
static void jog_straight(double *q, size_t *nq)
{
	size_t m = 1;

	for (size_t k = 1; k < *nq; k++) {
		const double *a = q + (2 * m) - 2;
		const double *c = q + (2 * k) + 2;
		const double d[4] = { q[2 * k] - a[0], q[(2 * k) + 1] - a[1],
				      c[0] - q[2 * k], c[1] - q[(2 * k) + 1] };

		if (k + 1 < *nq &&
		    fabs((d[0] * d[3]) - (d[1] * d[2])) <=
			    PCB_SQUARE * hypot(d[0], d[1]) *
				    hypot(d[2], d[3]) &&
		    (d[0] * d[2]) + (d[1] * d[3]) > 0) {
			continue;
		}
		q[2 * m] = q[2 * k];
		q[(2 * m) + 1] = q[(2 * k) + 1];
		m++;
	}
	*nq = m;
}

// Keeps way w of the track along points xy (n of them), turning as
// often as c (jog_turns), in way[*got] if it lays each run square and
// turns no more often, at right angles and sharp together, nor sharp
// more often (up to max).
static void jog_keep(const double *xy, size_t n, const size_t c[2],
		     struct pcb_jog_way *w, struct pcb_jog_way *way,
		     size_t *got, size_t max)
{
	double *all = NULL;
	size_t m = 0;
	size_t d[2];

	jog_straight(w->q, &w->nq);
	if (*got >= max || w->nq < 2) {
		return;
	}
	for (size_t k = 1; k < w->nq; k++) {
		if (!pcb_square_run(w->q[2 * k] - w->q[(2 * k) - 2],
				    w->q[(2 * k) + 1] - w->q[(2 * k) - 1])) {
			return;
		}
	}
	all = pcb_alloc(2 * (n + PCB_JOG_REACH + 3) * sizeof *all);
	for (size_t k = 0; k < w->i; k++) {
		jog_put(all, &m, xy + (2 * k));
	}
	for (size_t k = 0; k < w->nq; k++) {
		jog_put(all, &m, w->q + (2 * k));
	}
	for (size_t k = w->j + 1; k < n; k++) {
		jog_put(all, &m, xy + (2 * k));
	}
	jog_turns(all, m, d);
	free(all);
	if (d[0] + d[1] <= c[0] + c[1] && d[1] <= c[1]) {
		way[(*got)++] = *w;
	}
}

// Marks in g (cols by rows, cells step wide from x0) the cells whose
// middles lie in piece o.
static void enclose_mark(unsigned char *g, size_t cols, size_t rows,
			 const double x0[2], double step,
			 const struct pcb_piece *o)
{
	const double lo[2] = { fmin(o->ax, o->bx) - o->r,
			       fmin(o->ay, o->by) - o->r };
	const double hi[2] = { fmax(o->ax, o->bx) + o->r,
			       fmax(o->ay, o->by) + o->r };
	long c0 = (long)floor((lo[0] - x0[0]) / step);
	long c1 = (long)ceil((hi[0] - x0[0]) / step);
	long r0 = (long)floor((lo[1] - x0[1]) / step);
	long r1 = (long)ceil((hi[1] - x0[1]) / step);

	for (long r = r0 < 0 ? 0 : r0; r <= r1 && r < (long)rows; r++) {
		for (long c = c0 < 0 ? 0 : c0; c <= c1 && c < (long)cols; c++) {
			double x = x0[0] + (((double)c + 0.5) * step);
			double y = x0[1] + (((double)r + 0.5) * step);
			struct pcb_seg at = { { x, y }, { x, y } };
			struct pcb_piece p =
				pcb_new_piece(o->net, o->layer, at, 0);
			size_t k = ((size_t)r * cols) + (size_t)c;

			if (!g[k] && pcb_gap(&p, o) < PCB_TOUCH) {
				g[k] = 1;
			}
		}
	}
}

size_t pcb_enclosed(const struct pcb_piece *own, size_t n, const double *xy,
		    size_t np, int net, int layer, double w,
		    const double box[4], double step)
{
	double bw = box[2] - box[0];
	double bh = box[3] - box[1];
	const double x0[2] = { box[0], box[1] };
	size_t cols = 0;
	size_t rows = 0;
	size_t top = 0;
	size_t got = 0;
	size_t *stack = NULL;
	unsigned char *g = NULL;

	if (!(bw > 0) || !(bh > 0) || !(step > 0)) {
		return 0;
	}
	if ((bw / step) * (bh / step) > PCB_ENCLOSED_CELLS) {
		step = sqrt(bw * bh / PCB_ENCLOSED_CELLS);
	}
	cols = (size_t)ceil(bw / step);
	rows = (size_t)ceil(bh / step);
	g = pcb_alloc(cols * rows);
	stack = pcb_alloc(cols * rows * sizeof *stack);
	memset(g, 0, cols * rows);
	for (size_t k = 0; k < n; k++) {
		enclose_mark(g, cols, rows, x0, step, &own[k]);
	}
	for (size_t j = 1; j < np; j++) {
		struct pcb_seg s = { { xy[(2 * j) - 2], xy[(2 * j) - 1] },
				     { xy[2 * j], xy[(2 * j) + 1] } };
		struct pcb_piece p = pcb_new_piece(net, layer, s, w);

		enclose_mark(g, cols, rows, x0, step, &p);
	}
	// Reach the cells of no copper from the box's edge.
	for (size_t k = 0; k < cols * rows; k++) {
		size_t r = k / cols;
		size_t c = k % cols;

		if ((r == 0 || c == 0 || r + 1 == rows || c + 1 == cols) &&
		    !g[k]) {
			g[k] = 2;
			stack[top++] = k;
		}
	}
	while (top) {
		size_t k = stack[--top];
		size_t r = k / cols;
		size_t c = k % cols;
		size_t nb[4];
		size_t nn = 0;

		if (r > 0) {
			nb[nn++] = k - cols;
		}
		if (r + 1 < rows) {
			nb[nn++] = k + cols;
		}
		if (c > 0) {
			nb[nn++] = k - 1;
		}
		if (c + 1 < cols) {
			nb[nn++] = k + 1;
		}
		for (size_t i = 0; i < nn; i++) {
			if (!g[nb[i]]) {
				g[nb[i]] = 2;
				stack[top++] = nb[i];
			}
		}
	}
	for (size_t k = 0; k < cols * rows; k++) {
		got += g[k] == 0;
	}
	free(stack);
	free(g);
	return got;
}

// Where the line from a through b meets the line through e along the
// run from b to f (that run laid through e), into m:
// on from a, and the new run from m to e (none where m is e) going the
// way of the run from b to f; 0 if they do not meet so.
static int jog_meet(const double a[2], const double b[2], const double e[2],
		    const double f[2], double m[2])
{
	const double d1[2] = { b[0] - a[0], b[1] - a[1] };
	const double d2[2] = { f[0] - b[0], f[1] - b[1] };
	double den = (d1[0] * d2[1]) - (d1[1] * d2[0]);
	double t = 0;

	if (!(fabs(den) >
	      PCB_SQUARE * hypot(d1[0], d1[1]) * hypot(d2[0], d2[1]))) {
		return 0;
	}
	t = (((e[0] - a[0]) * d2[1]) - ((e[1] - a[1]) * d2[0])) / den;
	m[0] = a[0] + (t * d1[0]);
	m[1] = a[1] + (t * d1[1]);
	return t > 0 && ((e[0] - m[0]) * d2[0]) + ((e[1] - m[1]) * d2[1]) >= 0;
}

// Whether the run dx dy lies exactly along x or y or at 45 degrees, to
// rounding: a way's run that is so only within PCB_SQUARE may leave a
// pad off its axis once the layout's rounding moves its end.
static int exact_run(double dx, double dy)
{
	double x = fabs(dx);
	double y = fabs(dy);

	return x < PCB_SLACK || y < PCB_SLACK || fabs(x - y) < PCB_SLACK;
}

size_t pcb_jog_ways(const double *xy, size_t n, size_t k,
		    struct pcb_jog_way *way, size_t max)
{
	const double v[2] = { xy[(2 * k) + 2] - xy[2 * k],
			      xy[(2 * k) + 3] - xy[(2 * k) + 1] };
	size_t got = 0;
	size_t c[2];

	if (k + 1 >= n) {
		return 0;
	}
	jog_turns(xy, n, c);
	// Joins, the fewest runs first: one straight run (exact_run), then
	// two at 45 degrees, the run along x or y first or last.
	for (size_t runs = 1; runs <= 2; runs++) {
		for (size_t i = k >= 2 ? k - 2 : 0; i <= k; i++) {
			for (size_t j = k + 1; j < n && j <= k + 3; j++) {
				const double *a = xy + (2 * i);
				const double *e = xy + (2 * j);
				double dx = e[0] - a[0];
				double dy = e[1] - a[1];
				int alx = fabs(dx) >= fabs(dy);
				double lng = alx ? fabs(dx) : fabs(dy);
				double sht = alx ? fabs(dy) : fabs(dx);
				const double u[2] = {
					alx ? (dx < 0 ? -1 : 1) : 0,
					alx ? 0 : (dy < 0 ? -1 : 1)
				};
				const double s[2] = { lng - sht, 0 };

				if (j - i <= runs ||
				    (runs == 1 ? !exact_run(dx, dy) :
						 pcb_square_run(dx, dy))) {
					continue;
				}
				for (size_t f = 0; f < runs; f++) {
					struct pcb_jog_way w = {
						i, j, 0, 0, { 0 }
					};
					const double b[2] = {
						a[0] + (s[f] * u[0]),
						a[1] + (s[f] * u[1])
					};

					jog_put(w.q, &w.nq, a);
					if (runs == 2) {
						jog_put(w.q, &w.nq, b);
					}
					jog_put(w.q, &w.nq, e);
					jog_keep(xy, n, c, &w, way, &got, max);
				}
			}
		}
	}
	// Where the lines of the runs either side meet: one corner.
	if (k > 0 && k + 2 < n) {
		const double *a = xy + (2 * k) - 2;
		const double d1[2] = { a[2] - a[0], a[3] - a[1] };
		const double d2[2] = { a[6] - a[4], a[7] - a[5] };
		double den = (d1[0] * d2[1]) - (d1[1] * d2[0]);
		double t = den != 0 ? (((a[4] - a[0]) * d2[1]) -
				       ((a[5] - a[1]) * d2[0])) /
					      den :
				      0;
		const double m[2] = { a[0] + (t * d1[0]), a[1] + (t * d1[1]) };
		struct pcb_jog_way w = { k - 1, k + 2, 0, 2, { 0 } };

		double was = hypot(d1[0], d1[1]) +
			     hypot(a[4] - a[2], a[5] - a[3]) +
			     hypot(d2[0], d2[1]);

		if (fabs(den) > PCB_SQUARE * hypot(d1[0], d1[1]) *
					hypot(d2[0], d2[1]) &&
		    t > 0 &&
		    ((a[6] - m[0]) * d2[0]) + ((a[7] - m[1]) * d2[1]) > 0 &&
		    hypot(m[0] - a[0], m[1] - a[1]) +
				    hypot(a[6] - m[0], a[7] - m[1]) <=
			    was + PCB_SLACK) {
			jog_put(w.q, &w.nq, a);
			jog_put(w.q, &w.nq, m);
			jog_put(w.q, &w.nq, a + 6);
			jog_keep(xy, n, c, &w, way, &got, max);
		}
	}
	// A short run at an end gone, the run before it laid through the
	// end and met with the one before that.
	if (pcb_short_run(v[0], v[1]) && k >= 2 && k + 2 == n) {
		struct pcb_jog_way w = { k - 2, k + 1, 0, 3, { 0 } };
		double m[2];

		if (jog_meet(xy + (2 * k) - 4, xy + (2 * k) - 2,
			     xy + (2 * k) + 2, xy + (2 * k), m)) {
			jog_put(w.q, &w.nq, xy + (2 * k) - 4);
			jog_put(w.q, &w.nq, m);
			jog_put(w.q, &w.nq, xy + (2 * k) + 2);
			jog_keep(xy, n, c, &w, way, &got, max);
		}
	}
	if (pcb_short_run(v[0], v[1]) && k == 0 && n >= 4) {
		struct pcb_jog_way w = { 0, 3, 0, 3, { 0 } };
		double m[2];

		if (jog_meet(xy + 6, xy + 4, xy, xy + 2, m)) {
			jog_put(w.q, &w.nq, xy);
			jog_put(w.q, &w.nq, m);
			jog_put(w.q, &w.nq, xy + 6);
			jog_keep(xy, n, c, &w, way, &got, max);
		}
	}
	// The jog moved to the end, then to the start.
	if (k + 2 < n) {
		struct pcb_jog_way w = { k ? k - 1 : k, n - 1, 0, 1, { 0 } };

		if (w.j - w.i <= PCB_JOG_REACH + 1) {
			for (size_t m = w.i; m <= k; m++) {
				jog_put(w.q, &w.nq, xy + (2 * m));
			}
			for (size_t m = k + 2; m < n; m++) {
				const double q[2] = { xy[2 * m] - v[0],
						      xy[(2 * m) + 1] - v[1] };

				jog_put(w.q, &w.nq, q);
			}
			jog_put(w.q, &w.nq, xy + (2 * n) - 2);
			jog_keep(xy, n, c, &w, way, &got, max);
		}
	}
	if (k > 0) {
		struct pcb_jog_way w = {
			0, k + 2 < n ? k + 2 : k + 1, 0, -1, { 0 }
		};

		if (w.j - w.i <= PCB_JOG_REACH + 1) {
			jog_put(w.q, &w.nq, xy);
			for (size_t m = 0; m <= k; m++) {
				const double q[2] = { xy[2 * m] + v[0],
						      xy[(2 * m) + 1] + v[1] };

				jog_put(w.q, &w.nq, q);
			}
			for (size_t m = k + 1; m <= w.j; m++) {
				jog_put(w.q, &w.nq, xy + (2 * m));
			}
			jog_keep(xy, n, c, &w, way, &got, max);
		}
	}
	return got;
}

int pcb_exit_axes(const struct pcb_spot *s, double w, const double *p)
{
	double e[2][2];
	int alx = s->w > s->h; // Long along x.
	double len = alx ? s->w : s->h;
	double off = p ? fabs(alx ? p[0] - s->x : p[1] - s->y) : 0;

	if (pcb_pad_ends(s, e) < 2) {
		return 3;
	}
	if (fmin(s->w, s->h) >= (PCB_SIDE_ENTRY * w) - PCB_SQUARE &&
	    off <= (len / 2) - w + PCB_SQUARE) {
		return 3;
	}
	return alx ? 1 : 2;
}

double pcb_stub(const struct pcb_spot *s, const double p[2], double ux,
		double uy, double w)
{
	double along = ((p[0] - s->x) * ux) + ((p[1] - s->y) * uy);
	double half = fabs(ux) > 0 ? s->w / 2 : s->h / 2;

	return fmax(half - along, 0) + w;
}

size_t pcb_neck_path(const struct pcb_spot *s, const double p[2],
		     const double v[2], double w, double ring, int jog,
		     double xy[8])
{
	double dx = v[0] - p[0];
	double dy = v[1] - p[1];
	int axes = pcb_exit_axes(s, w, p);
	int first = fabs(dx) >= fabs(dy) ? 1 : 2; // The nearer axis first.

	for (int k = 0; k < 2; k++) {
		int ax = k ? 3 - first : first;
		double ux = ax == 1 ? (dx < 0 ? -1 : 1) : 0;
		double uy = ax == 2 ? (dy < 0 ? -1 : 1) : 0;
		double nx = ax == 1 ? 0 : (dx < 0 ? -1 : 1);
		double ny = ax == 2 ? 0 : (dy < 0 ? -1 : 1);
		double a = (dx * ux) + (dy * uy);
		double c = fabs(ax == 1 ? dy : dx);
		double need = pcb_stub(s, p, ux, uy, w);
		size_t n = 0;

		if (!(axes & ax)) {
			continue;
		}
		xy[n++] = p[0];
		xy[n++] = p[1];
		if (c < PCB_SQUARE) {
			// Straight out to it.
		} else if (a - c >= need - PCB_SQUARE && jog) {
			xy[n++] = p[0] + ((a - c) * ux);
			xy[n++] = p[1] + ((a - c) * uy);
		} else if (a - c >= need - PCB_SQUARE) {
			xy[n++] = p[0] + (need * ux);
			xy[n++] = p[1] + (need * uy);
			xy[n++] = p[0] + ((need + c) * ux) + (c * nx);
			xy[n++] = p[1] + ((need + c) * uy) + (c * ny);
		} else if (a >= need - PCB_SQUARE) {
			xy[n++] = p[0] + (need * ux);
			xy[n++] = p[1] + (need * uy);
			xy[n++] = p[0] + (a * ux) + ((a - need) * nx);
			xy[n++] = p[1] + (a * uy) + ((a - need) * ny);
		} else if (a > PCB_SQUARE && c <= ring / 2) {
			xy[n++] = p[0] + (a * ux);
			xy[n++] = p[1] + (a * uy);
		} else {
			continue;
		}
		xy[n++] = v[0];
		xy[n++] = v[1];
		return n / 2;
	}
	return 0;
}

// The pad of net n on layer l that point p of a track ends at, its
// center or of a long pad a point of the line between its ends
// (pcb_pad_ends), as pcbcheck(1) finds it: its spot into s and its part
// and pad into at; returns 0 if none.
static int end_pad(const struct pcb *b, int n, int l, const double p[2],
		   struct pcb_spot *s, struct pcb_end *at)
{
	const struct pcb_net *nt = &b->net[n];

	for (size_t j = 0; j < nt->nend; j++) {
		const struct pcb_part *q = &b->part[nt->end[j].part];
		double e[2][2];
		struct pcb_seg line;
		int ne = 0;

		if (!q->placed || !q->fp) {
			continue;
		}
		pcb_spot(b, q, nt->end[j].pad, s);
		if ((s->layer >= 0 && s->layer != l) ||
		    fabs(p[0] - s->x) > s->w || fabs(p[1] - s->y) > s->h) {
			continue;
		}
		ne = pcb_pad_ends(s, e);
		line.a = (struct pcb_pt){ e[0][0], e[0][1] };
		line.b = (struct pcb_pt){ e[ne - 1][0], e[ne - 1][1] };
		if (pcb_seg_dist((struct pcb_pt){ p[0], p[1] }, line) <
		    PCB_ON) {
			*at = nt->end[j];
			return 1;
		}
	}
	return 0;
}

// Whether a via of net n stands at p.
static int via_at(const struct pcb *b, int n, const double p[2])
{
	for (size_t i = 0; i < b->nvia; i++) {
		if (b->via[i].net == n &&
		    hypot(b->via[i].x - p[0], b->via[i].y - p[1]) < PCB_ON) {
			return 1;
		}
	}
	return 0;
}

// The angle of the run (dx, dy), in degrees.
static double degrees(double dx, double dy)
{
	return atan2(dy, dx) * 180 / 3.14159265358979323846;
}

int pcb_bridge(const struct pcb *b, const struct pcb_track *t)
{
	const double *p = t->xy;
	const double *q = t->xy + (2 * t->n) - 2;
	struct pcb_spot s[2];
	struct pcb_end at[2];
	int alx = fabs(q[1] - p[1]) < PCB_SQUARE; // The run along x.
	double d = alx ? q[0] - p[0] : q[1] - p[1];
	double u = d < 0 ? -1 : 1;
	double last = 0;

	if (t->n < 2 || (!alx && fabs(q[0] - p[0]) >= PCB_SQUARE) ||
	    fabs(d) < PCB_SQUARE ||
	    !end_pad(b, t->net, t->layer, p, &s[0], &at[0]) ||
	    !end_pad(b, t->net, t->layer, q, &s[1], &at[1]) ||
	    (at[0].part == at[1].part && at[0].pad == at[1].pad) ||
	    hypot(p[0] - s[0].x, p[1] - s[0].y) >= PCB_ON ||
	    hypot(q[0] - s[1].x, q[1] - s[1].y) >= PCB_ON) {
		return 0;
	}
	// Each point on the run, onward from p to q.
	for (size_t k = 1; k < t->n; k++) {
		const double *c = t->xy + (2 * k);
		double on = (alx ? c[0] - p[0] : c[1] - p[1]) * u;

		if (fabs(alx ? c[1] - p[1] : c[0] - p[0]) >= PCB_SQUARE ||
		    on < last - PCB_SQUARE) {
			return 0;
		}
		last = on;
	}
	// Of a long pad left across its length, one at least.
	if ((pcb_exit_axes(&s[0], t->w, NULL) & (alx ? 1 : 2)) &&
	    (pcb_exit_axes(&s[1], t->w, NULL) & (alx ? 1 : 2))) {
		return 0;
	}
	const double len[2] = { alx ? s[0].w : s[0].h, alx ? s[1].w : s[1].h };
	const double wide[2] = { alx ? s[0].h : s[0].w, alx ? s[1].h : s[1].w };
	double gap = fabs(d) - ((len[0] + len[1]) / 2);

	return gap > PCB_SQUARE && gap <= fmin(len[0], len[1]) + PCB_SQUARE &&
	       t->w <= fmin(wide[0], wide[1]) + PCB_SQUARE;
}

// Of track t, the end e (0 its first, 1 its last): whether, at a pad,
// it leaves the pad square (pcb_track_square); else 0, told in br.  The
// run that crosses the pad's edge ends at point *out of the track (not
// NULL: n for none).
static int exit_square(const struct pcb *b, const struct pcb_track *t, size_t e,
		       struct pcb_breach *br, size_t *cross)
{
	size_t n = t->n;
	const double *far = e ? t->xy : t->xy + (2 * n) - 2;
	const double *in = e ? t->xy + (2 * n) - 2 : t->xy;
	const double *out = NULL;
	struct pcb_spot s;
	struct pcb_end at = { 0, 0 };
	double past = 0;

	if (cross) {
		*cross = n;
	}
	if (!end_pad(b, t->net, t->layer, in, &s, &at)) {
		return 1;
	}
	// The run that crosses the pad's edge, from in to out.
	for (size_t k = 1; k < n && !out; k++) {
		const double *q = t->xy + (2 * (e ? n - 1 - k : k));

		past = pcb_spot_dist(&s, q[0], q[1]);
		if (past > PCB_SQUARE) {
			out = q;
			if (cross) {
				*cross = e ? n - 1 - k : k;
			}
		} else {
			in = q;
		}
	}
	if (!out) {
		return 1;
	}
	double dx = out[0] - in[0];
	double dy = out[1] - in[1];
	int axes = pcb_exit_axes(&s, t->w, in);

	if (br) {
		const struct pcb_part *q = &b->part[at.part];

		(void)snprintf(br->who, sizeof br->who, "%s (%s)", q->name,
			       pcb_ref(q));
		(void)snprintf(br->what, sizeof br->what, "pad %s.%s (%s)",
			       q->name, q->fp->pad[at.pad].name, pcb_ref(q));
		br->at[0] = in[0];
		br->at[1] = in[1];
	}
	if (!((axes & 1) && fabs(dy) < PCB_SQUARE) &&
	    !((axes & 2) && fabs(dx) < PCB_SQUARE)) {
		if (br) {
			br->rule = "exit";
			br->limit = NAN;
			br->d = degrees(dx, dy);
		}
		return 0;
	}
	if (past >= t->w - PCB_SQUARE || out == far ||
	    (via_at(b, t->net, far) &&
	     hypot(far[0] - out[0], far[1] - out[1]) <= b->via_dia / 2)) {
		return 1;
	}
	if (br) {
		br->rule = "stub";
		br->limit = t->w;
		br->d = past;
	}
	return 0;
}

size_t pcb_track_breaks(const struct pcb *b, const struct pcb_track *t,
			struct pcb_breach *br, size_t max)
{
	size_t nb = 0;
	size_t cross[2] = { t->n, t->n };
	int bad[2] = { 0, 0 };

	if (pcb_bridge(b, t)) {
		return 0;
	}
	// Its ends first: a run askew across a pad's edge is told as the
	// way it leaves the pad, not again as askew.
	for (size_t e = 0; e < 2 && nb < max; e++) {
		bad[e] = !exit_square(b, t, e, br ? br + nb : NULL, &cross[e]);
		nb += (size_t)bad[e];
	}
	for (size_t j = 1; j < t->n && nb < max; j++) {
		const double *a = t->xy + (2 * j) - 2;
		const double *c = t->xy + (2 * j);

		if (pcb_square_run(c[0] - a[0], c[1] - a[1])) {
			continue;
		}
		if ((bad[0] && cross[0] == j) ||
		    (bad[1] && cross[1] + 1 == j)) {
			continue;
		}
		if (br) {
			br[nb].rule = "angle";
			br[nb].limit = NAN;
			br[nb].d = degrees(c[0] - a[0], c[1] - a[1]);
			(void)snprintf(br[nb].who, sizeof br[nb].who, "%s",
				       b->net[t->net].name);
			(void)snprintf(br[nb].what, sizeof br[nb].what,
				       "a track of %s", b->net[t->net].name);
			br[nb].at[0] = a[0];
			br[nb].at[1] = a[1];
		}
		nb++;
	}
	return nb;
}

int pcb_track_square(const struct pcb *b, const struct pcb_track *t,
		     struct pcb_breach *br)
{
	return pcb_track_breaks(b, t, br, 1) == 0;
}

// Of the end e of track t (0 its first, 1 its last), in a pad of its
// net: the pad into s and at, and the point of the track the run
// across the pad's edge ends at into *out; returns 0 if it ends in no
// pad or stays in it.
static int end_cross(const struct pcb *b, const struct pcb_track *t, size_t e,
		     struct pcb_spot *s, struct pcb_end *at, size_t *out)
{
	size_t n = t->n;

	if (!end_pad(b, t->net, t->layer, t->xy + (e ? (2 * n) - 2 : 0), s,
		     at)) {
		return 0;
	}
	for (size_t k = 1; k < n; k++) {
		size_t i = e ? n - 1 - k : k;

		if (pcb_spot_dist(s, t->xy[2 * i], t->xy[(2 * i) + 1]) >
		    PCB_SQUARE) {
			*out = i;
			return 1;
		}
	}
	return 0;
}

// Whether pad at[k] is the decoupling capacitor's pad (pcb_decap_any)
// of the pin at[1 - k], of either k.
static int decap_pair(const struct pcb *b, const struct pcb_end at[2])
{
	for (int k = 0; k < 2; k++) {
		struct pcb_decap dc;

		if (pcb_decap_any(b, at[k].part, &dc) && dc.pad == at[k].pad &&
		    dc.pin.part == at[1 - k].part &&
		    dc.pin.pad == at[1 - k].pad) {
			return 1;
		}
	}
	return 0;
}

// The end of net n whose pad key (pcb_pad_key) is k, into *e; whether
// there is one.
static int key_end(const struct pcb *b, int n, const char *k, struct pcb_end *e)
{
	const struct pcb_net *nt = &b->net[n];

	for (size_t j = 0; j < nt->nend; j++) {
		char *kj = pcb_pad_key(b, nt->end[j].part, nt->end[j].pad);
		int same = !strcmp(kj, k);

		free(kj);
		if (same) {
			*e = nt->end[j];
			return 1;
		}
	}
	return 0;
}

// Whether the connection of track t joins a decoupling capacitor's pad
// (pcb_decap_any) to its pin, a pad of it, the pin into *pin, the
// capacitor into *cap.
static int decap_join(const struct pcb *b, const struct pcb_track *t,
		      struct pcb_end *pin, size_t *cap)
{
	const struct pcb_link *k = NULL;
	struct pcb_end at[2];

	if (t->net < 0 || t->link < 0 || (size_t)t->link >= b->nlink) {
		return 0;
	}
	k = &b->link[t->link];
	if (!key_end(b, t->net, k->a, &at[0]) ||
	    !key_end(b, t->net, k->b, &at[1])) {
		return 0;
	}
	for (int j = 0; j < 2; j++) {
		struct pcb_decap dc;

		if (pcb_decap_any(b, at[j].part, &dc) && dc.pad == at[j].pad &&
		    dc.pin.part == at[1 - j].part &&
		    !strcmp(b->part[dc.pin.part].fp->pad[dc.pin.pad].name,
			    b->part[dc.pin.part].fp->pad[at[1 - j].pad].name)) {
			*pin = at[1 - j];
			*cap = at[j].part;
			return 1;
		}
	}
	return 0;
}

int pcb_decap_joins(const struct pcb *b, const struct pcb_track *t,
		    const struct pcb_track *u)
{
	struct pcb_end p[2];
	size_t c[2] = { 0, 0 };

	return decap_join(b, t, &p[0], &c[0]) &&
	       decap_join(b, u, &p[1], &c[1]) && c[0] != c[1] &&
	       (p[0].part != p[1].part ||
		strcmp(b->part[p[0].part].fp->pad[p[0].pad].name,
		       b->part[p[1].part].fp->pad[p[1].pad].name) != 0);
}

// Whether track t is the straight join of a decoupling capacitor to its
// pin (pcb_decap_bend): one run exactly along x or y from the center of
// the one pad to that of the other; the pad it leaves off its axis into
// *oblique.
static int decap_straight(const struct pcb *b, const struct pcb_track *t,
			  struct pcb_end *oblique)
{
	struct pcb_spot s[2];
	struct pcb_end at[2];
	double dx = t->n == 2 ? t->xy[2] - t->xy[0] : 0;
	double dy = t->n == 2 ? t->xy[3] - t->xy[1] : 0;
	int ax = fabs(dy) < PCB_SLACK ? 1 : 2;

	if (t->n != 2 || (fabs(dx) >= PCB_SLACK && fabs(dy) >= PCB_SLACK)) {
		return 0;
	}
	for (int k = 0; k < 2; k++) {
		if (!end_pad(b, t->net, t->layer, t->xy + (2 * k), &s[k],
			     &at[k]) ||
		    fabs(t->xy[2 * k] - s[k].x) > PCB_SLACK ||
		    fabs(t->xy[(2 * k) + 1] - s[k].y) > PCB_SLACK) {
			return 0;
		}
	}
	if (!decap_pair(b, at)) {
		return 0;
	}
	if (oblique) {
		*oblique = at[1];
	}
	for (int k = 0; oblique && k < 2; k++) {
		if (!(pcb_exit_axes(&s[k], t->w, NULL) & ax)) {
			*oblique = at[k];
		}
	}
	return 1;
}

int pcb_decap_bend(const struct pcb *b, const struct pcb_track *t,
		   struct pcb_end *oblique)
{
	struct pcb_spot s[2];
	struct pcb_end at[2];
	size_t out[2] = { 0, 0 };
	int cap = -1;

	if (decap_straight(b, t, oblique)) {
		return 2;
	}
	if (t->n < 3 || !end_cross(b, t, 0, &s[0], &at[0], &out[0]) ||
	    !end_cross(b, t, 1, &s[1], &at[1], &out[1]) || out[0] != out[1]) {
		return 0;
	}
	for (int k = 0; k < 2; k++) {
		struct pcb_decap dc;

		if (pcb_decap_any(b, at[k].part, &dc) && dc.pad == at[k].pad &&
		    dc.pin.part == at[1 - k].part &&
		    dc.pin.pad == at[1 - k].pad) {
			cap = k;
		}
	}
	for (size_t j = 1; cap >= 0 && j < t->n; j++) {
		const double *a = t->xy + (2 * j) - 2;

		if (!pcb_square_run(a[2] - a[0], a[3] - a[1])) {
			return 0;
		}
	}
	// One end square (its stub), the run on from its bend at 45
	// degrees into the other pad.
	for (size_t e = 0; cap >= 0 && e < 2; e++) {
		size_t o = out[0];
		size_t in = e ? o - 1 : o + 1;
		const double *bend = t->xy + (2 * o);
		const double *p = t->xy + (2 * in);

		if (exit_square(b, t, e, NULL, NULL) &&
		    fabs(p[0] - bend[0]) > PCB_SQUARE &&
		    fabs(p[1] - bend[1]) > PCB_SQUARE) {
			if (oblique) {
				*oblique = at[1 - e];
			}
			return 1;
		}
	}
	return 0;
}

// Whether pad key k (PART.PAD) and pin p (PART.PIN) are of one part.
static int one_part(const char *k, const char *p)
{
	const char *dk = strrchr(k, '.');
	const char *dp = strrchr(p, '.');

	return dk && dp && dk - k == dp - p && !strncmp(k, p, (size_t)(dk - k));
}

// Whether connection l is the neck of a pad to the via a statement
// via PIN at DX DY of PART places, PIN its pad's.
static int via_stated(const struct pcb *b, long l)
{
	const struct pcb_link *k = &b->link[l];
	struct pcb_pt pt;

	if (strcmp(k->b, "via") != 0) {
		return 0;
	}
	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		struct pcb_end p;
		char *ka = NULL;
		int same = 0;

		if (!pcb_is_via(st) || !one_part(k->a, st->w[1]) ||
		    !pcb_via_point(b, st, &pt) || !pcb_pin(b, st->w[1], &p)) {
			continue;
		}
		ka = pcb_pad_key(b, p.part, p.pad);
		// Of a pin of more pads, any of them.
		same = !strcmp(k->a, ka) ||
		       (!pcb_one_pad(st->w[1]) &&
			!strncmp(k->a, ka, strcspn(ka, "/")) &&
			(k->a[strcspn(ka, "/")] == '/' ||
			 !k->a[strcspn(ka, "/")]));
		free(ka);
		if (same) {
			return 1;
		}
	}
	return 0;
}

int pcb_link_stated(const struct pcb *b, long l)
{
	if (l >= 0 && (size_t)l < b->nlink && via_stated(b, l)) {
		return 2;
	}
	for (size_t s = 0; l >= 0 && (size_t)l < b->nlink && s < b->nstmt;
	     s++) {
		const struct pcb_link *k = &b->link[l];
		const struct pcb_stmt *st = &b->stmt[s];
		struct pcb_end p[2];
		char *ka = NULL;
		char *kb = NULL;
		int same = 0;

		if (strcmp(st->w[0], "track") != 0 || st->n < 3 ||
		    !((one_part(k->a, st->w[1]) && one_part(k->b, st->w[2])) ||
		      (one_part(k->a, st->w[2]) && one_part(k->b, st->w[1]))) ||
		    !pcb_pin(b, st->w[1], &p[0]) ||
		    !pcb_pin(b, st->w[2], &p[1])) {
			continue;
		}
		ka = pcb_pad_key(b, p[0].part, p[0].pad);
		kb = pcb_pad_key(b, p[1].part, p[1].pad);
		same = (!strcmp(k->a, ka) && !strcmp(k->b, kb)) ||
		       (!strcmp(k->a, kb) && !strcmp(k->b, ka));
		free(ka);
		free(kb);
		if (same) {
			return 1;
		}
	}
	return 0;
}

int pcb_link_legal(const struct pcb *b, long l, int edge, struct pcb_breach *br)
{
	int stated = -1;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->link == l && !pcb_track_square(b, t, NULL) &&
		    !pcb_decap_bend(b, t, NULL)) {
			stated = stated < 0 ? pcb_link_stated(b, l) : stated;
			if (!stated) {
				(void)pcb_track_square(b, t, br);
				return 0;
			}
		}
	}
	return pcb_link_fits(b, l, edge, br);
}

int pcb_link_fits(const struct pcb *b, long l, int edge, struct pcb_breach *br)
{
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->link == l && j < t->n; j++) {
			struct pcb_piece p = pcb_seg_piece(b, t, j);

			if (!pcb_piece_legal(b, &p, edge, br)) {
				return 0;
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		struct pcb_piece p = pcb_via_piece(b, &b->via[i]);

		if (b->via[i].link == l && !pcb_piece_legal(b, &p, edge, br)) {
			return 0;
		}
	}
	return 1;
}

void pcb_breach_text(const struct pcb_breach *br, char *buf, size_t n)
{
	if (!strcmp(br->rule, "angle")) {
		(void)snprintf(buf, n,
			       "runs askew, at %.1f degrees, at %.3f %.3f (a "
			       "track runs along x or y or at 45 degrees to "
			       "them)",
			       br->d, br->at[0], br->at[1]);
	} else if (!strcmp(br->rule, "exit")) {
		(void)snprintf(buf, n,
			       "leaves %s at %.1f degrees at %.3f %.3f, off "
			       "its axis",
			       br->what, br->d, br->at[0], br->at[1]);
	} else if (!strcmp(br->rule, "stub")) {
		(void)snprintf(buf, n,
			       "turns %.3f mm past the edge of %s at %.3f "
			       "%.3f, under %.3f (the track's width)",
			       br->d, br->what, br->at[0], br->at[1],
			       br->limit);
	} else if (!strcmp(br->rule, "keepout")) {
		(void)snprintf(buf, n, "is in %s at %.3f %.3f", br->what,
			       br->at[0], br->at[1]);
	} else if (!strcmp(br->rule, "strip")) {
		(void)snprintf(buf, n, "runs where %s lets none at %.3f %.3f",
			       br->what, br->at[0], br->at[1]);

	} else {
		(void)snprintf(buf, n,
			       "comes %.3f mm from %s at %.3f %.3f, under "
			       "rule %s %.3f",
			       br->d, br->what, br->at[0], br->at[1], br->rule,
			       br->limit);
	}
}

int pcb_doubles(const struct pcb *b, const struct pcb_track *t,
		const struct pcb_track *u, struct pcb_seg *s)
{
	const struct pcb_link *x = NULL;
	const struct pcb_link *y = NULL;

	if (pcb_is_neck(b, t->link) || pcb_is_neck(b, u->link)) {
		return 0;
	}
	if (t->link >= 0 && u->link >= 0 && (size_t)t->link < b->nlink &&
	    (size_t)u->link < b->nlink) {
		x = &b->link[t->link];
		y = &b->link[u->link];
		if (!strcmp(x->a, y->a) || !strcmp(x->a, y->b) ||
		    !strcmp(x->b, y->a) || !strcmp(x->b, y->b)) {
			return 0;
		}
	}
	return pcb_side_by_side(t, u, s);
}

int pcb_is_neck(const struct pcb *b, long l)
{
	return l >= 0 && (size_t)l < b->nlink &&
	       (!strcmp(b->link[l].b, "via") || !strcmp(b->link[l].b, "plane"));
}

int pcb_neck_narrowed(const struct pcb *b, const struct pcb_track *t, double w,
		      int edge)
{
	struct pcb_track u = *t;
	struct pcb_piece p;
	struct pcb_breach br;

	if (t->n != 2 || t->w >= w - PCB_SLACK || t->w < b->track - PCB_SLACK) {
		return 0;
	}
	u.w = w;
	p = pcb_seg_piece(b, &u, 1);
	return !pcb_piece_legal(b, &p, edge, &br);
}

// Grows box c over box e.
static void ix_over(double c[4], const double e[4])
{
	if (!ix_finite(e)) {
		return;
	}
	c[0] = fmin(c[0], e[0]);
	c[1] = fmin(c[1], e[1]);
	c[2] = fmax(c[2], e[2]);
	c[3] = fmax(c[3], e[3]);
}

void pcb_index_build(struct pcb *b)
{
	struct pcb_index *ix = pcb_alloc(sizeof *ix);
	double c[4] = { INFINITY, INFINITY, -INFINITY, -INFINITY };
	double side = 0;
	size_t cap = 0;

	pcb_index_free(b);
	memset(ix, 0, sizeof *ix);
	ix->reach = reach(b);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];
		int keep = 0;

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct ix_pad *d = NULL;
			double e[4];

			ix->pad = ix_room(ix->pad, ix->npad, &cap,
					  sizeof *ix->pad);
			d = &ix->pad[ix->npad++];
			d->q = q;
			d->k = k;
			d->net = pcb_net_of(b, q, k);
			d->shape = pad_shape(b, q, k);
			piece_box(&d->shape, 0, e);
			memcpy(d->box, e, sizeof e);
			ix_over(c, e);
			keep |= pt->fp->pad[k].hole && pt->fp->pad[k].keep > 0;
		}
		keep |= pt->placed && pt->fp && pt->fp->nnpth > 0;
		if (keep) {
			ix->keep =
				pcb_grow(ix->keep, ix->nkeep, sizeof *ix->keep);
			ix->keep[ix->nkeep++] = q;
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		for (size_t j = 1; j < b->track_[i].n; j++) {
			struct pcb_piece o = pcb_seg_piece(b, &b->track_[i], j);
			double e[4];

			piece_box(&o, 0, e);
			ix_over(c, e);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		struct pcb_piece o = pcb_via_piece(b, &b->via[i]);
		double e[4];

		piece_box(&o, 0, e);
		ix_over(c, e);
	}
	if (!(c[0] <= c[2])) {
		c[0] = c[1] = c[2] = c[3] = 0;
	}
	side = fmax(c[2] - c[0], c[3] - c[1]) + (2 * IX_MARGIN);
	ix->cell = fmax(IX_CELL, side / IX_SIDE);
	ix->x0 = c[0] - IX_MARGIN;
	ix->y0 = c[1] - IX_MARGIN;
	ix->nx = (size_t)ceil((c[2] - c[0] + (2 * IX_MARGIN)) / ix->cell) + 1;
	ix->ny = (size_t)ceil((c[3] - c[1] + (2 * IX_MARGIN)) / ix->cell) + 1;
	for (int k = 0; k < IX_KINDS; k++) {
		ix->cells[k] =
			pcb_alloc(ix->nx * ix->ny * sizeof *ix->cells[k]);
		memset(ix->cells[k], 0, ix->nx * ix->ny * sizeof *ix->cells[k]);
	}
	for (size_t i = 0; i < ix->npad; i++) {
		double e[4];

		piece_box(&ix->pad[i].shape, 0, e);
		ix_put(ix, IX_PAD, i, e);
	}
	ix_anew(ix, b);
	b->index = ix;
}

void pcb_index_stale(const struct pcb *b)
{
	if (b->index) {
		b->index->stale = 1;
	}
}

void pcb_index_free(struct pcb *b)
{
	struct pcb_index *ix = b->index;

	if (!ix) {
		return;
	}
	for (int k = 0; k < IX_KINDS; k++) {
		for (size_t c = 0; c < ix->nx * ix->ny; c++) {
			free(ix->cells[k][c].id);
		}
		free(ix->cells[k]);
		free(ix->always[k].id);
		free(ix->stamp[k]);
		free(ix->hit[k].id);
	}
	for (size_t i = 0; i < ix->ntrack; i++) {
		free(ix->track[i].copy);
	}
	free(ix->pad);
	free(ix->keep);
	free(ix->seg);
	free(ix->segbox);
	free(ix->track);
	free(ix->via);
	free(ix->viabox);
	free(ix);
	b->index = NULL;
}
