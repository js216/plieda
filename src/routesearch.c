// SPDX-License-Identifier: GPL-3.0-only
// routesearch.c -- The grid of the router and the search across it
// Copyright (c) 2026 Jakob Kastelic

#include "pcbroute.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const int way_di[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int way_dj[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };

int steps_upto(double len, double step)
{
	return (int)floor((len / step) + STEP_SLACK) + 1;
}

int steps_below(double len, double step)
{
	return (int)ceil((len / step) - STEP_SLACK);
}

// The whole number at or under, and at or over, v.
static int down_int(double v)
{
	double f = floor(v);

	return (int)f;
}

static int up_int(double v)
{
	double c = ceil(v);

	return (int)c;
}

double cx(const struct router *rt, int i)
{
	return ((rt->x0 + i) * rt->cell) + rt->ox;
}

double cy(const struct router *rt, int j)
{
	return ((rt->y0 + j) * rt->cell) + rt->oy;
}

int inside_spot(const struct pcb_spot *s, double x, double y, double grow)
{
	if (s->shape == PAD_CIRCLE) {
		return hypot(x - s->x, y - s->y) <= s->w / 2 + grow;
	}
	if (s->shape == PAD_OVAL) {
		return pcb_spot_dist(s, x, y) <= grow;
	}
	return fabs(x - s->x) <= s->w / 2 + grow &&
	       fabs(y - s->y) <= s->h / 2 + grow;
}

int free_at(const struct router *rt, const struct disk_on *d, const char **who)
{
	static struct pcb_breach br;
	struct pcb_seg s = { { d->x, d->y }, { d->x, d->y } };
	struct pcb_piece p = pcb_new_piece(d->net, d->layer, s, 2 * d->r);

	if (pcb_piece_legal(&rt->b, &p, !alone(rt), &br)) {
		return 1;
	}
	*who = br.who;
	return 0;
}

// What to mark bad: the cells within d of a box (a rectangle or, with
// round, a disk in it).
struct mark {
	double box[4];
	int round;
	double d;
};

// Whether hypot(dx, dy) < d, by the squares where they are not too
// near to tell, else by hypot itself: the same answer, sooner.
static int within(double dx, double dy, double d)
{
	double q = (dx * dx) + (dy * dy);
	double dd = d * d;

	if (q < dd * (1 - NEAR_SQ)) {
		return 1;
	}
	if (q > dd * (1 + NEAR_SQ)) {
		return 0;
	}
	return hypot(dx, dy) < d;
}

// Marks bad the cells of mk.
static void mark_box(struct router *rt, const struct mark *mk)
{
	const double *b = mk->box;
	double d = mk->d;
	int i0 = down_int((b[0] - d - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((b[2] + d - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((b[1] - d - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((b[3] + d - rt->oy) / rt->cell) - rt->y0;
	double mx = (b[0] + b[2]) / 2;
	double my = (b[1] + b[3]) / 2;
	double r = (b[2] - b[0]) / 2;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			double dx = NAN;
			double dy = NAN;

			if (mk->round) {
				if (within(x - mx, y - my, r + d)) {
					rt->bad[(j * WIN) + i] = 1;
				}
				continue;
			}
			dx = fmax(fmax(b[0] - x, x - b[2]), 0);
			dy = fmax(fmax(b[1] - y, y - b[3]), 0);
			if (within(dx, dy, d)) {
				rt->bad[(j * WIN) + i] = 1;
			}
		}
	}
}

// Marks in g (bad, or cross) the cells within d of the segment s
// (pcb_seg_dist).
static void mark_seg(const struct router *rt, unsigned char *g,
		     struct pcb_seg s, double d)
{
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double l = (dx * dx) + (dy * dy);

	int i0 =
		down_int((fmin(s.a.x, s.b.x) - d - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((fmax(s.a.x, s.b.x) + d - rt->ox) / rt->cell) - rt->x0;
	int j0 =
		down_int((fmin(s.a.y, s.b.y) - d - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((fmax(s.a.y, s.b.y) + d - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			double t =
				l > 0 ? ((x - s.a.x) * dx + (y - s.a.y) * dy) /
						l :
					0;

			t = t < 0 ? 0 : t > 1 ? 1 : t;
			if (within(x - (s.a.x + t * dx), y - (s.a.y + t * dy),
				   d)) {
				g[(j * WIN) + i] = 1;
			}
		}
	}
}

// The window of a connection about the point mid: the reach of what is
// marked in it, the clearance round the track, and half a diagonal step.
struct win_of {
	struct pcb_pt mid;
	double r, d, h;
};

// How far from a hole's wall the cells are marked for the track of cn:
// rule holegap past its edge, to the rule and not past, so a run may
// pass a hole at it; a diagonal step between two cells clear of it that
// cuts nearer breaks the rule, and the test of the track's copper
// finds it.
static double hole_mark(const struct router *rt, const struct conn *cn)
{
	return (cn->w / 2) + rt->b.holegap - PCB_SLACK;
}

// Marks the pads not of the net of cn, on its layer or of holes, in
// the window wo: their copper grown by the clearance, a plated hole's
// wall besides by rule holegap (pad_legal).
static void window_pads(struct router *rt, const struct conn *cn,
			const struct win_of *wo)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			const struct pcb_spot sp = rt->spot[q][k];
			struct mark mk;

			if ((rt->padnet[q][k] == cn->net && cn->net >= 0) ||
			    (sp.layer >= 0 && sp.layer != cn->layer) ||
			    fabs(sp.x - wo->mid.x) > wo->r + (sp.w / 2) ||
			    fabs(sp.y - wo->mid.y) > wo->r + (sp.h / 2)) {
				continue;
			}
			mk.box[0] = sp.x - (sp.w / 2);
			mk.box[1] = sp.y - (sp.h / 2);
			mk.box[2] = sp.x + (sp.w / 2);
			mk.box[3] = sp.y + (sp.h / 2);
			mk.round = sp.shape == PAD_CIRCLE;
			mk.d = hypot(wo->d, wo->h) + SNAP;
			mark_box(rt, &mk);
			if (sp.drill > 0) {
				double hr = sp.drill / 2;
				struct mark hole = { { sp.x - hr, sp.y - hr,
						       sp.x + hr, sp.y + hr },
						     1,
						     hole_mark(rt, cn) };

				mark_box(rt, &hole);
			}
		}
	}
}

// Marks, on an outer layer (the top or the bottom), the keep-out of each
// hole not of the net of cn in the window wo: no track of another net
// runs under a screw's head or washer (pcbfp(5)).
static void window_keepouts(struct router *rt, const struct conn *cn,
			    const struct win_of *wo)
{
	if (cn->layer != 0 && cn->layer + 1 != (int)rt->b.nlayer) {
		return;
	}
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_disk d;
			struct mark mk;

			if (!pcb_keepout(&rt->b, p, k, &d) ||
			    rt->padnet[q][k] == cn->net ||
			    fabs(d.x - wo->mid.x) > wo->r + d.r ||
			    fabs(d.y - wo->mid.y) > wo->r + d.r) {
				continue;
			}
			mk.box[0] = d.x - d.r;
			mk.box[1] = d.y - d.r;
			mk.box[2] = d.x + d.r;
			mk.box[3] = d.y + d.r;
			mk.round = 1;
			mk.d = hypot(cn->w / 2, wo->h) + SNAP;
			mark_box(rt, &mk);
		}
	}
}

// Marks the unplated holes in the window wo, on every layer, whatever
// the net of cn: their walls grown by rule holegap, or on an outer
// layer their keep-outs where larger.
static void window_npth(struct router *rt, const struct conn *cn,
			const struct win_of *wo)
{
	int outer = cn->layer == 0 || cn->layer + 1 == (int)rt->b.nlayer;

	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_disk d;
			struct pcb_disk e;
			struct mark mk;

			pcb_npth_at(p, k, &d);
			mk.d = hole_mark(rt, cn);
			if (outer && pcb_npth_keepout(p, k, &e) &&
			    e.r + hypot(cn->w / 2, wo->h) > d.r + mk.d) {
				d.r = e.r;
				mk.d = hypot(cn->w / 2, wo->h) + SNAP;
			}
			if (fabs(d.x - wo->mid.x) > wo->r + d.r ||
			    fabs(d.y - wo->mid.y) > wo->r + d.r) {
				continue;
			}
			mk.box[0] = d.x - d.r;
			mk.box[1] = d.y - d.r;
			mk.box[2] = d.x + d.r;
			mk.box[3] = d.y + d.r;
			mk.round = 1;
			mark_box(rt, &mk);
		}
	}
}

// Marks the tracks of the layer of cn and the vias, of every layer, not
// of its net in the window wo: a via's copper grown by the clearance,
// its hole's wall by rule holegap, whichever reaches farther.
static void window_copper(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	double mx = wo->mid.x;
	double my = wo->mid.y;
	double r = wo->r;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		unsigned char *g = rt->thru && rt->thru[t->net] ? rt->cross :
								  rt->bad;

		if (t->net == cn->net || t->layer != cn->layer) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			const double *e = &t->xy[(2 * j) - 2];
			struct pcb_seg s = { { e[0], e[1] }, { e[2], e[3] } };

			if (fmin(e[0], e[2]) > mx + r ||
			    fmax(e[0], e[2]) < mx - r ||
			    fmin(e[1], e[3]) > my + r ||
			    fmax(e[1], e[3]) < my - r) {
				continue;
			}
			mark_seg(rt, g, s,
				 hypot(wo->d + (t->w / 2), wo->h) + SNAP);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		if (v->net != cn->net && fabs(v->x - mx) < r + v->dia &&
		    fabs(v->y - my) < r + v->dia) {
			double hg =
				hole_mark(rt, cn) - ((v->dia - v->drill) / 2);
			struct mark mk = {
				{ v->x - (v->dia / 2), v->y - (v->dia / 2),
				  v->x + (v->dia / 2), v->y + (v->dia / 2) },
				1,
				fmax(hypot(wo->d, wo->h) + SNAP, hg)
			};

			mark_box(rt, &mk);
		}
	}
}

// Marks the boxes closed to the net of cn (pcb_closed), for its track.
static void window_closed(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	for (size_t i = 0; i < rt->b.nclosed; i++) {
		const struct pcb_closed *c = &rt->b.closed[i];
		struct mark mk = { { 0 }, 0, hypot(cn->w / 2, wo->h) + SNAP };

		// One in the window, before whose nets it is closed to.
		if (c->box[0] - mk.d < cx(rt, WIN) &&
		    c->box[2] + mk.d > cx(rt, 0) &&
		    c->box[1] - mk.d < cy(rt, WIN) &&
		    c->box[3] + mk.d > cy(rt, 0) &&
		    (c->layer < 0 || c->layer == cn->layer) &&
		    pcb_closed_to(&rt->b, c, cn->net)) {
			pcb_closed_box(c, cn->w / 2, mk.box);
			mark_box(rt, &mk);
		}
	}
}

void relief_box(const struct pcb *b, size_t q, size_t k, double box[4])
{
	struct pcb_spot s;
	double m = 0;

	pcb_spot(b, &b->part[q], k, &s);
	m = (fmax(s.w, s.h) / 2) + b->thermalgap + (2 * b->spokewidth);
	box[0] = s.x - m;
	box[1] = s.y - m;
	box[2] = s.x + m;
	box[3] = s.y + m;
}

// Marks the reliefs of the pads guarded (struct router: guard) on the
// layer of cn, of a zone of another net, kept clear of its track.
static void window_guards(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	for (size_t i = 0; i < rt->nguard; i++) {
		const struct guard *g = &rt->guard[i];
		const struct pcb_region *r = &rt->b.region[g->r];
		struct mark mk = { { 0 },
				   0,
				   hypot(cn->w / 2, wo->h) + rt->b.clearance +
					   SNAP };

		if (r->net == cn->net || r->layer != cn->layer) {
			continue;
		}
		relief_box(&rt->b, g->q, g->k, mk.box);
		mark_box(rt, &mk);
	}
}

// Marks the rule areas forbidding the track of cn (pcb_in_rulearea),
// but the ways in through them to the pads of its net.
static void window_ruleareas(struct router *rt, const struct conn *cn,
			     const struct win_of *wo)
{
	double d = hypot(cn->w / 2, wo->h) + SNAP;

	for (size_t i = 0; i < rt->b.nrulearea; i++) {
		const struct pcb_rulearea *a = &rt->b.rulearea[i];
		const double *b = a->box;
		double *way = NULL;
		size_t nway = 0;
		int i0 = down_int((b[0] - d - rt->ox) / rt->cell) - rt->x0;
		int i1 = up_int((b[2] + d - rt->ox) / rt->cell) - rt->x0;
		int j0 = down_int((b[1] - d - rt->oy) / rt->cell) - rt->y0;
		int j1 = up_int((b[3] + d - rt->oy) / rt->cell) - rt->y0;

		if (!(a->forbid & PCB_KEEP_TRACKS) ||
		    (a->layer >= 0 && a->layer != cn->layer) || i1 < 0 ||
		    j1 < 0 || i0 >= WIN || j0 >= WIN) {
			continue;
		}
		nway = pcb_rulearea_ways(&rt->b, a, cn->net, cn->layer,
					 cn->w / 2, &way);
		for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
			for (int k = i0 < 0 ? 0 : i0; k <= i1 && k < WIN; k++) {
				double x = cx(rt, k);
				double y = cy(rt, j);
				const double at[4] = { x, y, x, y };
				double near[2];
				int in = 0;

				for (size_t w = 0; !in && w < nway; w++) {
					const double *c = &way[4 * w];

					in = x >= c[0] && x <= c[2] &&
					     y >= c[1] && y <= c[3];
				}
				if (!in && pcb_rulearea_dist(a, at, near) < d) {
					rt->bad[(j * WIN) + k] = 1;
				}
			}
		}
		free(way);
	}
}

// Marks the edge, cell by cell, where the window comes near it, for a
// track of width w.
static void window_edge(struct router *rt, double w)
{
	const double win[4] = { cx(rt, 0), cy(rt, 0), cx(rt, WIN - 1),
				cy(rt, WIN - 1) };

	if (alone(rt) ||
	    pcb_edge_dist(&rt->b, 1, win, 0, NULL) > rt->b.edge + w) {
		return;
	}
	for (int j = 0; j < WIN; j++) {
		for (int i = 0; i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			const double at[4] = { x, y, x, y };
			const double *o = rt->b.board;
			double d = fmin(fmin(x - o[0], o[2] - x),
					fmin(y - o[1], o[3] - y)) -
				   (w / 2);

			// Too near the outline is too near the edge, whatever
			// the cutouts (pcb_edge_dist, the least of them).
			if (d < rt->b.edge) {
				rt->bad[(j * WIN) + i] |= 2U;
				continue;
			}
			d = pcb_edge_dist(&rt->b, 0, at, w / 2, NULL);
			if (d < rt->b.edge) {
				rt->bad[(j * WIN) + i] |= 2U;
			} else {
				// A cell this far off the edge: so are those
				// nearer it than the rest.
				i += (int)((d - rt->b.edge) / rt->cell);
			}
		}
	}
}

void window(struct router *rt, const struct conn *cn, struct pcb_pt mid,
	    struct pcb_pt grid)
{
	struct win_of wo;

	wo.mid = mid;
	wo.d = (cn->w / 2) + rt->b.clearance;
	wo.r = (WIN * rt->cell / 2) + wo.d + 1;
	wo.h = CELL * HALF_DIAG; // Half a diagonal step.
	rt->ox = fmod(grid.x, rt->cell);
	rt->oy = fmod(grid.y, rt->cell);
	rt->x0 = (int)lround((mid.x - rt->ox) / rt->cell) - (WIN / 2);
	rt->y0 = (int)lround((mid.y - rt->oy) / rt->cell) - (WIN / 2);
	memset(rt->bad, 0, sizeof rt->bad);
	memset(rt->cross, 0, sizeof rt->cross);
	window_pads(rt, cn, &wo);
	window_keepouts(rt, cn, &wo);
	window_npth(rt, cn, &wo);
	window_copper(rt, cn, &wo);
	window_closed(rt, cn, &wo);
	window_guards(rt, cn, &wo);
	window_ruleareas(rt, cn, &wo);
	window_edge(rt, cn->w);
}

// A span of cells, from lo to hi.
struct span {
	int lo, hi;
};

// How far v is outside the span s, 0 inside.
static int off_span(int v, struct span s)
{
	if (s.lo > v) {
		return s.lo - v;
	}
	return v > s.hi ? v - s.hi : 0;
}

// The least the path from cell c to the target can cost: the octile
// distance to the box of its cells (A*).
static double estimate(const struct router *rt, int c)
{
	int i = c % WIN;
	int j = c / WIN;
	int dx = off_span(i, (struct span){ rt->tb[0], rt->tb[2] });
	int dy = off_span(j, (struct span){ rt->tb[1], rt->tb[3] });
	int lo = dx < dy ? dx : dy;
	int hi = dx < dy ? dy : dx;

	return hi - lo + (lo * DIAG);
}

// The order of the heap: the cost and the estimate.
static double key(struct router *rt, int s)
{
	return rt->cost[s] + estimate(rt, s / WAYS);
}

static void swap_at(struct router *rt, int i, int j)
{
	int t = rt->heap[i];
	double k = rt->heapk[i];

	rt->heap[i] = rt->heap[j];
	rt->heap[j] = t;
	rt->heapk[i] = rt->heapk[j];
	rt->heapk[j] = k;
	rt->place[rt->heap[i]] = i;
	rt->place[rt->heap[j]] = j;
}

// Moves the state at place i of the heap up to its place by its key.
static void sift_up(struct router *rt, int i)
{
	while (i > 0 && i < rt->nheap &&
	       rt->heapk[(i - 1) / 2] > rt->heapk[i]) {
		swap_at(rt, i, (i - 1) / 2);
		i = (i - 1) / 2;
	}
}

// Takes the state of least key off the heap.
static int pop(struct router *rt)
{
	int top = rt->heap[0];
	int i = 0;

	rt->place[top] = -1;
	if (--rt->nheap > 0) {
		rt->heap[0] = rt->heap[rt->nheap];
		rt->heapk[0] = rt->heapk[rt->nheap];
		rt->place[rt->heap[0]] = 0;
	}
	for (;;) {
		int l = (2 * i) + 1;
		int r = l + 1;
		int m = i;

		if (l < rt->nheap && rt->heapk[l] < rt->heapk[m]) {
			m = l;
		}
		if (r < rt->nheap && rt->heapk[r] < rt->heapk[m]) {
			m = r;
		}
		if (m == i) {
			return top;
		}
		swap_at(rt, i, m);
		i = m;
	}
}

// A step of the search: to state s, at its cost, from a state entered
// the way d.
struct step {
	int s;
	double c;
	int d;
};

// Reaches the state of st: new, or cheaper than it was and not yet taken
// off the heap.
static void reach(struct router *rt, struct step st)
{
	int s = st.s;
	double c = st.c;
	int d = st.d;

	if (rt->stamp[s] != rt->search) {
		rt->stamp[s] = rt->search;
		rt->cost[s] = (float)c;
		rt->back[s] = (unsigned char)d;
		// Each state comes on the heap once a search: it has room.
		int at = rt->nheap++;

		rt->place[s] = at;
		rt->heapk[at] = key(rt, s);
		rt->heap[at] = s;
		sift_up(rt, at);
	} else if (rt->place[s] >= 0 && c < rt->cost[s]) {
		rt->cost[s] = (float)c;
		rt->back[s] = (unsigned char)d;
		rt->heapk[rt->place[s]] = key(rt, s);
		sift_up(rt, rt->place[s]);
	}
}

int cell_at(const struct router *rt, const double p[2])
{
	long i = lround((p[0] - rt->ox) / rt->cell) - rt->x0;
	long j = lround((p[1] - rt->oy) / rt->cell) - rt->y0;

	if (i < 0 || j < 0 || i >= WIN || j >= WIN) {
		return -1;
	}
	return (int)((j * WIN) + i);
}

const char *pad_label(struct router *rt, const struct pcb_end *e)
{
	static char buf[2][PAD_LABEL_LEN];
	static int k;
	const struct pcb_part *q = &rt->b.part[e->part];
	char *s = buf[k++ % 2];

	(void)snprintf(s, sizeof buf[0], "%s.%s (%s)", q->name,
		       q->fp->pad[e->pad].name, pcb_ref(q));
	return s;
}

// Whether a track of width w ending at p keeps the edge rule.
static int off_edge(const struct router *rt, const double p[2], double w)
{
	const double at[4] = { p[0], p[1], p[0], p[1] };

	return alone(rt) ||
	       pcb_edge_dist(&rt->b, 0, at, w / 2, NULL) >= rt->b.edge;
}

// The point of the line between the ends of long pad s (pcb_pad_ends)
// nearest to, to p.
static void on_line(const struct pcb_spot *s, const double to[2], double p[2])
{
	double x = to[0];
	double y = to[1];
	double e[2][2];
	double dx = NAN;
	double dy = NAN;
	double l = NAN;
	double t = NAN;

	pcb_pad_ends(s, e);
	dx = e[1][0] - e[0][0];
	dy = e[1][1] - e[0][1];
	l = (dx * dx) + (dy * dy);
	t = (((x - e[0][0]) * dx) + ((y - e[0][1]) * dy)) / l;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	p[0] = e[0][0] + (t * dx);
	p[1] = e[0][1] + (t * dy);
}

void pad_point(const struct router *rt, const struct pcb_spot *s,
	       const double to[2], double w, double p[2])
{
	double e[2][2];
	double q[2];
	double l = NAN;

	if (pcb_pad_ends(s, e) < 2) {
		memcpy(p, e[0], 2 * sizeof *p);
		return;
	}
	on_line(s, to, p);
	l = hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]);
	for (int k = 0; k <= 2 * (int)ceil(l / CELL); k++) {
		int half = (k + 1) / 2;
		double t = (k % 2 ? 1 : -1) * (double)half * CELL / l;
		const double at[2] = { p[0] + ((e[1][0] - e[0][0]) * t),
				       p[1] + ((e[1][1] - e[0][1]) * t) };

		on_line(s, at, q);
		if (off_edge(rt, q, w)) {
			memcpy(p, q, sizeof q);
			return;
		}
	}
}

// Whether a track of width w runs in pad s at q, whatever is about it:
// inside the pad by half that width, or on the row or column of cells
// through its center, as a track leaves a pad narrower than it.
static int in_pad(const struct router *rt, const struct pcb_spot *s,
		  const double q[2], double w)
{
	return inside_spot(s, q[0], q[1], 0) &&
	       (inside_spot(s, q[0], q[1], -w / 2) ||
		fabs(q[0] - s->x) <= rt->cell / 2 ||
		fabs(q[1] - s->y) <= rt->cell / 2);
}

// Marks the cells of the window in pad s (NULL: none) where a track of
// width w runs in it (in_pad), besides those marked.
static void mark_pad(const struct router *rt, unsigned char *in,
		     const struct pcb_spot *s, double w)
{
	int i0 = 0;
	int i1 = 0;
	int j0 = 0;
	int j1 = 0;

	if (!s) {
		return;
	}
	i0 = down_int((s->x - s->w / 2 - rt->ox) / rt->cell) - rt->x0;
	i1 = up_int((s->x + s->w / 2 - rt->ox) / rt->cell) - rt->x0;
	j0 = down_int((s->y - s->h / 2 - rt->oy) / rt->cell) - rt->y0;
	j1 = up_int((s->y + s->h / 2 - rt->oy) / rt->cell) - rt->y0;
	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			const double q[2] = { cx(rt, i), cy(rt, j) };

			in[(j * WIN) + i] |= (unsigned char)in_pad(rt, s, q, w);
		}
	}
}

// Marks pad s (NULL: none) of an end of a track w wide for its square
// way out (pcb_track_square): in okway the ways along its axes
// (pcb_exit_axes, of each cell) in its cells, in side those of them
// across a long pad's length, and in stub the cells
// nearer than w past its edge, where the track may not turn: so the
// run that crosses its edge goes along an axis and on straight past it
// by w; inside the pad, legs join its end to the pad's point
// (end_legs); and in nocut the cells past those by MITER_SHORT w, with
// the cost of a right angle there.
static void mark_square(struct router *rt, const struct pcb_spot *s, double w)
{
	double r = w - (PCB_SQUARE / 2);
	double rc = r + (MITER_SHORT * w); // Past the band of nocut.

	if (!s) {
		return;
	}
	int i0 =
		down_int((s->x - (s->w / 2) - rc - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((s->x + (s->w / 2) + rc - rt->ox) / rt->cell) - rt->x0;
	int j0 =
		down_int((s->y - (s->h / 2) - rc - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((s->y + (s->h / 2) + rc - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double q[2] = { cx(rt, i), cy(rt, j) };
			double d = pcb_spot_dist(s, q[0], q[1]);

			if (d <= 0) {
				// Of a long pad, its length alone (no track
				// is three times as wide), and the ways besides.
				int axes = pcb_exit_axes(s, w, q);
				int along = pcb_exit_axes(s, INFINITY, q);
				unsigned ways = (axes & 1) ? 0x11U : 0;
				unsigned len = (along & 1) ? 0x11U : 0;

				ways |= (axes & 2) ? 0x44U : 0;
				len |= (along & 2) ? 0x44U : 0;
				rt->okway[c] |= (unsigned char)ways;
				rt->side[c] |= (unsigned char)(ways & ~len);
			}
			if (d < r) {
				rt->stub[c] = 1;
			} else if (d < rc) {
				rt->nocut[c] = (unsigned char)fmin(
					ceil(NOCUT_COST * w / rt->cell), 255);
			}
		}
	}
}

// Marks 2 in g the cells along long pad s whose nearest point of the
// line between its ends keeps the edge rule for a track of width w.
static void mark_line(const struct router *rt, unsigned char *g,
		      const struct pcb_spot *s, double w)
{
	double e[2][2];
	double l = NAN;

	if (!s || pcb_pad_ends(s, e) != 2) {
		return;
	}
	l = hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]);
	int n = steps_upto(l, rt->cell / 2);

	for (int k = 0; k < n; k++) {
		double t = k * (rt->cell / 2);
		const double at[2] = { e[0][0] + ((e[1][0] - e[0][0]) * t / l),
				       e[0][1] +
					       ((e[1][1] - e[0][1]) * t / l) };
		int c = cell_at(rt, at);
		double q[2];
		double u = NAN;

		if (c < 0 || g[c]) {
			continue;
		}
		// The cell's own point of the line, not past its ends.
		{
			const double cp[2] = { cx(rt, c % WIN),
					       cy(rt, c / WIN) };

			u = (((cp[0] - e[0][0]) * (e[1][0] - e[0][0])) +
			     ((cp[1] - e[0][1]) * (e[1][1] - e[0][1]))) /
			    l;
			on_line(s, cp, q);
		}
		if (u >= -TOUCH && u <= l + TOUCH && off_edge(rt, q, w)) {
			g[c] = 2;
		}
	}
}

// Marks 1 in g, with aim k in aim_of (k < 0: none), the cells not
// marked yet where a track of width w may end in pad s (NULL: none), as
// it runs there (in_pad): legs inside the pad join it to the pad's
// point (end_legs).
static void mark_inside(struct router *rt, unsigned char *g,
			const struct pcb_spot *s, double w, int k)
{
	if (!s) {
		return;
	}
	int i0 = down_int((s->x - (s->w / 2) - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((s->x + (s->w / 2) - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((s->y - (s->h / 2) - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((s->y + (s->h / 2) - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double q[2] = { cx(rt, i), cy(rt, j) };

			if (!g[c] && in_pad(rt, s, q, w) &&
			    off_edge(rt, q, w)) {
				g[c] = 1;
				if (k >= 0) {
					rt->aim_of[c] = k;
				}
			}
		}
	}
}

// Marks in g the cells of the window a track of width w may end at on
// pad s (NULL: none) for point p: 2 the cells along a long pad whose
// nearest point of the line between its ends keeps the edge rule, then
// 1 the cell of p, if p keeps it, and the cells inside the pad where
// the track may end (mark_inside).  The box of the cells grows box
// (NULL: none).  Returns the number of cells.
static int mark_ends(struct router *rt, unsigned char *g,
		     const struct pcb_spot *s, const double p[2], double w,
		     int *box)
{
	int c = 0;
	int count = 0;

	mark_line(rt, g, s, w);
	c = cell_at(rt, p);
	if (c >= 0 && off_edge(rt, p, w)) {
		g[c] = 1;
	}
	mark_inside(rt, g, s, w, -1);
	for (c = 0; c < WIN * WIN; c++) {
		if (!g[c]) {
			continue;
		}
		count++;
		if (box) {
			box[0] = c % WIN < box[0] ? c % WIN : box[0];
			box[1] = c / WIN < box[1] ? c / WIN : box[1];
			box[2] = c % WIN > box[2] ? c % WIN : box[2];
			box[3] = c / WIN > box[3] ? c / WIN : box[3];
		}
	}
	return count;
}

// The point a track ending in cell c of g (mark_ends) joins at: p, or
// the point of the line of long pad s nearest the cell.
static void end_at(const struct router *rt, const unsigned char *g,
		   const struct pcb_spot *s, const double p[2], int c,
		   double q[2])
{
	if (g[c] == 2) {
		const double cp[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };

		on_line(s, cp, q);
	} else {
		memcpy(q, p, 2 * sizeof *q);
	}
}

void seg_point(struct pcb_seg g, const double to[2], double p[2])
{
	double dx = g.b.x - g.a.x;
	double dy = g.b.y - g.a.y;
	double l = (dx * dx) + (dy * dy);
	double t =
		l > 0 ? (((to[0] - g.a.x) * dx) + ((to[1] - g.a.y) * dy)) / l :
			0;

	t = fmin(fmax(t, 0), 1);
	p[0] = g.a.x + (t * dx);
	p[1] = g.a.y + (t * dy);
}

int in_pad_of(const struct aims *am, double x, double y)
{
	for (size_t k = 0; k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD &&
		    inside_spot(&am->a[k].s, x, y, 0)) {
			return 1;
		}
	}
	return 0;
}

// Whether cell c is in a pad of the aims (in_pad_of).
static int in_aim_pad(const struct router *rt, int c)
{
	return in_pad_of(rt->aims, cx(rt, c % WIN), cy(rt, c / WIN));
}

// Marks in gb the cell of p an end at aim k, 1, if p keeps the edge
// rule for a track of width w (and, on a track or via, is not bad, nor
// in a pad of the aims).
static void aim_point(struct router *rt, int k, const double p[2], double w)
{
	int c = cell_at(rt, p);

	if (c < 0 || !off_edge(rt, p, w) ||
	    (rt->aims->a[k].kind != AIM_PAD &&
	     (rt->bad[c] || in_aim_pad(rt, c)))) {
		return;
	}
	rt->gb[c] = 1;
	rt->aim_of[c] = k;
}

// Marks in gb the cells along the line of the pad of aim k (mark_line)
// not marked yet, then the cell of its point.
static void aim_pad(struct router *rt, int k, double w)
{
	const struct aim *am = &rt->aims->a[k];

	memset(rt->gt, 0, sizeof rt->gt);
	mark_line(rt, rt->gt, &am->s, w);
	for (int c = 0; c < WIN * WIN; c++) {
		if (rt->gt[c] && !rt->gb[c]) {
			rt->gb[c] = rt->gt[c];
			rt->aim_of[c] = k;
		}
	}
	aim_point(rt, k, am->p, w);
	mark_inside(rt, rt->gb, &am->s, w, k);
}

// Marks 3 in gb the cells on the segment of aim k, a track's, not
// marked yet nor bad nor in a pad of the aims, whose nearest point of it
// keeps the edge rule for a track of width w and lies square of the
// cell (a run along x or y or at 45 degrees to it); and, of a track to
// a pin that a join may tee onto (clip_aims), in hug the ways along it
// of the cells nearer it than w, where a track w wide would lie on it.
static void aim_seg(struct router *rt, int k, double w)
{
	struct pcb_seg g = rt->aims->a[k].g;
	double r = rt->cell * HALF_DIAG;
	double box = fmax(r, w);
	int i0 = down_int((fmin(g.a.x, g.b.x) - box - rt->ox) / rt->cell) -
		 rt->x0;
	int i1 =
		up_int((fmax(g.a.x, g.b.x) + box - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((fmin(g.a.y, g.b.y) - box - rt->oy) / rt->cell) -
		 rt->y0;
	int j1 =
		up_int((fmax(g.a.y, g.b.y) + box - rt->oy) / rt->cell) - rt->y0;
	unsigned along = 0;

	for (int d = 0; d < WAYS; d++) {
		double cr = ((g.b.x - g.a.x) * way_dj[d]) -
			    ((g.b.y - g.a.y) * way_di[d]);

		if (fabs(cr) < SAME * hypot(g.b.x - g.a.x, g.b.y - g.a.y)) {
			along |= 1U << d;
		}
	}
	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double cp[2] = { cx(rt, i), cy(rt, j) };
			struct pcb_pt pt = { cp[0], cp[1] };
			double q[2];

			if (pcb_seg_dist(pt, g) < w - TOUCH) {
				rt->hug[c] |= (unsigned char)along;
			}
			if (rt->gb[c] || rt->bad[c] ||
			    pcb_seg_dist(pt, g) > r + TOUCH) {
				continue;
			}
			seg_point(g, cp, q);
			// The run from the cell to the point is square: past
			// an end of the segment it may not be.
			if (off_edge(rt, q, w) && !in_aim_pad(rt, c) &&
			    pcb_square_run(q[0] - cp[0], q[1] - cp[1])) {
				rt->gb[c] = 3;
				rt->aim_of[c] = k;
			}
		}
	}
}

// Marks in gb the cells a track of width w may end at on the aims of
// the connection: along their pads and tracks and at their points, the
// point of the nearest last, so a run straight to it ends there; their
// box into tb.  Returns the number of cells.
static int mark_aims(struct router *rt, double w)
{
	const struct aims *am = rt->aims;
	int count = 0;

	for (size_t k = 0; k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD) {
			aim_pad(rt, (int)k, w);
		} else if (am->a[k].kind == AIM_SEG) {
			aim_seg(rt, (int)k, w);
		} else {
			aim_point(rt, (int)k, am->a[k].p, w);
		}
	}
	aim_point(rt, (int)am->near, am->a[am->near].p, w);
	for (int c = 0; c < WIN * WIN; c++) {
		if (!rt->gb[c]) {
			continue;
		}
		count++;
		rt->tb[0] = c % WIN < rt->tb[0] ? c % WIN : rt->tb[0];
		rt->tb[1] = c / WIN < rt->tb[1] ? c / WIN : rt->tb[1];
		rt->tb[2] = c % WIN > rt->tb[2] ? c % WIN : rt->tb[2];
		rt->tb[3] = c / WIN > rt->tb[3] ? c / WIN : rt->tb[3];
	}
	return count;
}

// The point a track ending in cell c of gb, marked by mark_aims, joins
// at: the point of its aim, or the point of the line of the aim's long
// pad, or of the aim's segment, nearest the cell.
static void aim_end(const struct router *rt, int c, double q[2])
{
	const struct aim *am = &rt->aims->a[rt->aim_of[c]];
	const double cp[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };

	if (rt->gb[c] == 1) {
		memcpy(q, am->p, 2 * sizeof *q);
	} else if (rt->gb[c] == 2) {
		on_line(&am->s, cp, q);
	} else {
		seg_point(am->g, cp, q);
	}
}

// Marks the cells of the pads of the aims in inq, and for a track w
// wide square into them (mark_square).
static void aim_pads(struct router *rt, double w)
{
	for (size_t k = 0; k < rt->aims->n; k++) {
		if (rt->aims->a[k].kind == AIM_PAD) {
			mark_pad(rt, rt->inq, &rt->aims->a[k].s, w);
			mark_square(rt, &rt->aims->a[k].s, w);
		}
	}
}

// The ends of a section: points a and b, each in its pad (sa, sb), or
// NULL for a point between; or b on the copper of aims (NULL: none);
// and the way it leaves a by, plus 1, or 0 for any (lead of the router).
// Of the whole connection, its end pads (ea, eb) and the copper it may
// end on (ends), which every section crosses square (mark_square); and
// the way the track comes into a, plus 1, or 0 (dir of the router).
struct sect {
	int lead;
	const double *a;
	const struct pcb_spot *sa;
	const double *b;
	const struct pcb_spot *sb;
	const struct aims *aims;
	const struct pcb_spot *ea;
	const struct pcb_spot *eb;
	const struct aims *ends;
	int dir;
};

void new_search(struct router *rt)
{
	memset(rt->inp, 0, sizeof rt->inp);
	memset(rt->inq, 0, sizeof rt->inq);
	memset(rt->ga, 0, sizeof rt->ga);
	memset(rt->gb, 0, sizeof rt->gb);
	memset(rt->hug, 0, sizeof rt->hug);
	memset(rt->okway, 0, sizeof rt->okway);
	memset(rt->side, 0, sizeof rt->side);
	memset(rt->stub, 0, sizeof rt->stub);
	memset(rt->nocut, 0, sizeof rt->nocut);
	rt->tb[0] = rt->tb[1] = WIN;
	rt->tb[2] = rt->tb[3] = -1;
	rt->aims = NULL;
	rt->lead = 0;
	rt->dir = 0;
	if (++rt->search == 0) {
		memset(rt->stamp, 0, sizeof rt->stamp);
		rt->search = 1;
	}
	rt->nheap = 0;
}

// Lays the window for the section sc of the connection cn and marks its
// ends; returns 0 if an end is off it or breaks the edge rule.
static int section_window(struct router *rt, const struct conn *cn,
			  const struct sect *sc, int ce[2])
{
	const double *a = sc->a;
	const double *b = sc->b;
	struct pcb_pt mid = { (a[0] + b[0]) / 2, (a[1] + b[1]) / 2 };
	struct pcb_pt grid = { a[0], a[1] };

	window(rt, cn, mid, grid);
	ce[0] = cell_at(rt, a);
	ce[1] = cell_at(rt, b);
	new_search(rt);
	rt->aims = sc->aims;
	// Nothing overrides the edge, not even at the ends.
	if (ce[0] < 0 || ce[1] < 0 ||
	    !mark_ends(rt, rt->ga, sc->sa, a, cn->w, NULL) ||
	    !(sc->aims ? mark_aims(rt, cn->w) :
			 mark_ends(rt, rt->gb, sc->sb, b, cn->w, rt->tb))) {
		return 0;
	}
	mark_pad(rt, rt->inp, sc->sa, cn->w);
	mark_pad(rt, rt->inq, sc->sb, cn->w);
	mark_square(rt, sc->sa, cn->w);
	mark_square(rt, sc->sb, cn->w);
	mark_square(rt, sc->ea, cn->w);
	mark_square(rt, sc->eb, cn->w);
	if (sc->aims) {
		aim_pads(rt, cn->w);
	}
	for (size_t k = 0; !sc->aims && sc->ends && k < sc->ends->n; k++) {
		if (sc->ends->a[k].kind == AIM_PAD) {
			mark_square(rt, &sc->ends->a[k].s, cn->w);
		}
	}
	return 1;
}

// Whether the search may leave its start cell c the way d: within a
// quarter of the lead, and where a track may not turn (mark_square),
// on the way it comes in by.
static int start_ok(const struct router *rt, int c, int d)
{
	if (rt->lead && abs(d - rt->lead + 1) > 2 &&
	    abs(d - rt->lead + 1) < WAYS - 2) {
		return 0;
	}
	return !rt->dir || (!rt->stub[c] && !rt->okway[c]) || d == rt->dir - 1;
}

// Whether a track may cross cell c the way d: any way but in a pad at
// an end, along its axes there (mark_square).
static int way_ok(const struct router *rt, int c, int d)
{
	return !rt->okway[c] || ((rt->okway[c] >> d) & 1U);
}

// Whether way d of cell c crosses a long pad's side (mark_square).
static int side_way(const struct router *rt, int c, int d)
{
	return (rt->side[c] >> d) & 1;
}

// In line: the section sc from cell ca to cell cb as one straight track,
// into out, if it is clear; returns whether it is.  In line are ends
// along x or y, and two joints, in no pad, on a diagonal.
static int straight(struct router *rt, const struct sect *sc, const int ce[2],
		    struct path *out)
{
	int ca = ce[0];
	int cb = ce[1];
	int ni = (cb % WIN) - (ca % WIN);
	int nj = (cb / WIN) - (ca / WIN);
	int di = (ni > 0) - (ni < 0);
	int dj = (nj > 0) - (nj < 0);
	int d = 0;
	int clear = 1;

	if (rt->ga[ca] != 1 || rt->gb[cb] != 1 ||
	    (fabs(sc->a[0] - sc->b[0]) >= SAME &&
	     fabs(sc->a[1] - sc->b[1]) >= SAME &&
	     (sc->sa || sc->sb || sc->aims || abs(ni) != abs(nj)))) {
		return 0;
	}
	for (int c = ca; clear && c != cb; c += (dj * WIN) + di) {
		clear = !(rt->bad[c] & 2U) &&
			(!rt->bad[c] || rt->inp[c] || rt->inq[c]);
	}
	while (d < WAYS && (way_di[d] != di || way_dj[d] != dj)) {
		d++;
	}
	if (!clear || d == WAYS || !way_ok(rt, ca, d) || !way_ok(rt, cb, d) ||
	    !start_ok(rt, ca, d)) {
		return 0;
	}
	out->xy = pcb_alloc(4 * sizeof *out->xy);
	memcpy(out->xy, sc->a, 2 * sizeof *out->xy);
	memcpy(out->xy + 2, sc->b, 2 * sizeof *out->xy);
	out->n = 2;
	return 1;
}

// Where the line through o along u meets segment g: the point into m
// and its place along the line (o + t u) into t; returns 0 where it
// meets none of g (the line along g).
static int line_meets(const double o[2], double ux, double uy, struct pcb_seg g,
		      double m[2], double *t)
{
	double vx = g.b.x - g.a.x;
	double vy = g.b.y - g.a.y;
	double den = (ux * vy) - (uy * vx);
	double s = 0;

	if (fabs(den) < SAME * hypot(ux, uy) * hypot(vx, vy) ||
	    fabs(den) < TOUCH) {
		return 0;
	}
	*t = (((g.a.x - o[0]) * vy) - ((g.a.y - o[1]) * vx)) / den;
	s = (((g.a.x - o[0]) * uy) - ((g.a.y - o[1]) * ux)) / den;
	if (s < -TOUCH || s > 1 + TOUCH) {
		return 0;
	}
	m[0] = o[0] + (*t * ux);
	m[1] = o[1] + (*t * uy);
	return 1;
}

// The most a run into a track is laid on or back to meet it (seg_meet),
// in cells.
#define MEET_CELLS (2 * HALF_DIAG)

// Whether the way found to state s is one straight run from its start.
static int straight_run(const struct router *rt, int s)
{
	int d = s % WAYS;

	for (int c = s / WAYS;; c -= (way_dj[d] * WIN) + way_di[d]) {
		int pd = rt->back[(c * WAYS) + d];

		if (pd == WAYS) {
			return 1;
		}
		if (pd != d) {
			return 0;
		}
	}
}

// Whether a track coming into state s, of a cell of gb, may end there:
// on a track (aim_seg, or the point of one), only where its run, on or
// back by no more than MEET_CELLS, meets it; where that is nearer than
// sq to the pad the track leaves (clip_aims), only a run straight from
// its start, square to it.
static int meets(const struct router *rt, int s)
{
	int c = s / WAYS;
	int d = s % WAYS;
	const struct aim *a = NULL;
	const double o[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };
	double m[2];
	double t = 0;

	if (!rt->aims || !rt->gb[c] || rt->gb[c] == 2) {
		return 1;
	}
	a = &rt->aims->a[rt->aim_of[c]];
	if (a->kind != AIM_SEG) {
		return 1;
	}
	if (!line_meets(o, way_di[d], way_dj[d], a->g, m, &t) ||
	    fabs(t) * hypot(way_di[d], way_dj[d]) > MEET_CELLS * rt->cell) {
		return 0;
	}
	return a->sq <= 0 || pcb_spot_dist(&a->ps, m[0], m[1]) >= a->sq ||
	       (straight_run(rt, s) &&
		fabs(((a->g.b.x - a->g.a.x) * way_di[d]) +
		     ((a->g.b.y - a->g.a.y) * way_dj[d])) <
			SAME * hypot(a->g.b.x - a->g.a.x, a->g.b.y - a->g.a.y));
}

// What ending in cell c costs more than a step: TEE_COST at an end on a
// track or via, none elsewhere.
static double tee_cost(const struct router *rt, int c)
{
	if (!rt->gb[c] || !rt->aims ||
	    rt->aims->a[rt->aim_of[c]].kind == AIM_PAD) {
		return 0;
	}
	return TEE_COST;
}

// Reaches from state s the states round its cell: straight while in a
// pad, never into a cell bad unless in a pad of an end (or the target),
// and no sharp turns.
static void expand(struct router *rt, int s)
{
	int c = s / WAYS;
	int d = s % WAYS;
	int i = c % WIN;
	int j = c / WIN;

	for (int nd = 0; nd < WAYS; nd++) {
		int ni = i + way_di[nd];
		int nj = j + way_dj[nd];
		int nc = 0;
		int turn = 0;
		struct step to;

		// Straight while in a pad, or by one at an end (mark_square).
		if ((rt->inp[c] || rt->inq[c] || rt->stub[c]) && nd != d) {
			continue;
		}
		if (ni < 0 || nj < 0 || ni >= WIN || nj >= WIN) {
			continue;
		}
		nc = (nj * WIN) + ni;
		if (!way_ok(rt, nc, nd)) {
			continue;
		}
		if (!rt->gb[nc] &&
		    ((rt->bad[nc] & 2U) ||
		     (rt->bad[nc] && !rt->inq[nc] && !rt->inp[nc]))) {
			continue;
		}
		turn = abs(nd - d);
		turn = turn > 4 ? WAYS - turn : turn;
		if (turn > 2) {
			continue; // No sharp turns.
		}
		to.s = (nc * WAYS) + nd;
		to.c = rt->cost[s] + (nd % 2 ? DIAG : 1) + (turn * BEND) +
		       tee_cost(rt, nc);
		if (rt->cross[nc]) {
			to.c += CROSS_COST;
		}
		if (((unsigned)rt->hug[nc] & (1U << nd)) != 0) {
			to.c += HUG_COST;
		}
		// A right angle with no room for its cut (nocut): as dear
		// as the way round by legs that fit.
		if (turn == 2 && rt->nocut[c]) {
			to.c += rt->nocut[c];
		}
		// Across a long pad's side, out of it or into it.
		if ((side_way(rt, c, nd) && !rt->okway[nc]) ||
		    (side_way(rt, nc, nd) && !rt->okway[c])) {
			to.c += SIDE_COST / rt->cell;
		}
		to.d = d;
		reach(rt, to);
	}
}

// Whether the search from the start cells may reach the target's at
// all: a flood of the cells, each step as the search takes it but for
// its turns and its way out of a pad, so of more cells than the search
// reaches.  If not, the cell of it nearest the target into *best, as
// the search would tell it.
static int can_reach(struct router *rt, int *best)
{
	double near = estimate(rt, *best);
	int n = 0;

	memset(rt->seen, 0, sizeof rt->seen);
	for (int c = 0; c < WIN * WIN; c++) {
		if (rt->ga[c]) {
			rt->seen[c] = 1;
			rt->flood[n++] = c;
		}
	}
	for (int k = 0; k < n; k++) {
		int c = rt->flood[k];
		double e = estimate(rt, c);

		if (e < near) {
			near = e;
			*best = c;
		}
		for (int nd = 0; nd < WAYS; nd++) {
			int ni = (c % WIN) + way_di[nd];
			int nj = (c / WIN) + way_dj[nd];
			int nc = (nj * WIN) + ni;

			if (ni < 0 || nj < 0 || ni >= WIN || nj >= WIN) {
				continue;
			}
			if (rt->gb[nc]) {
				return 1;
			}
			if (rt->seen[nc] || (rt->bad[nc] & 2U) ||
			    (rt->bad[nc] && !rt->inq[nc] && !rt->inp[nc])) {
				continue;
			}
			rt->seen[nc] = 1;
			rt->flood[n++] = nc;
		}
	}
	return 0;
}

int search_to(struct router *rt, int *best)
{
	double near = estimate(rt, *best);
	if (!can_reach(rt, best)) {
		return -1;
	}

	for (int c = 0; c < WIN * WIN; c++) {
		for (int d = 0; rt->ga[c] && d < WAYS; d++) {
			struct step to = { (c * WAYS) + d, 0, WAYS };

			if (!start_ok(rt, c, d) || !way_ok(rt, c, d)) {
				continue;
			}

			rt->inp[c] = 1;
			reach(rt, to);
		}
	}
	while (rt->nheap) {
		int s = pop(rt);
		int c = s / WAYS;
		double e = estimate(rt, c);

		if (!(++rt->steps & 0xfffUL) && spent(rt)) {
			return -1;
		}
		if (rt->gb[c] && rt->cost[s] > 0 && meets(rt, s)) {
			return s;
		}
		if (e < near) {
			near = e;
			*best = c;
		}
		expand(rt, s);
	}
	return -1;
}

int trace(struct router *rt, int goal, struct path *out)
{
	size_t m = 0;
	size_t cap = PATH_START;
	int start = -1;

	out->xy = pcb_alloc(2 * cap * sizeof *out->xy);
	for (int st = goal, last = -1;;) {
		int d = st % WAYS;
		int c = st / WAYS;
		int pd = rt->back[st];

		if (m + 1 >= cap) {
			double *more = NULL;

			cap *= 2;
			more = realloc(out->xy, 2 * cap * sizeof *out->xy);
			if (!more) {
				pcb_die("out of memory");
			}
			out->xy = more;
		}
		if (last < 0 || d != last || pd == WAYS) {
			out->xy[2 * m] = cx(rt, c % WIN);
			out->xy[(2 * m) + 1] = cy(rt, c / WIN);
			m++;
		}
		if (pd == WAYS) {
			start = c;
			break;
		}
		last = d;
		st = ((c - (way_dj[d] * WIN) - way_di[d]) * WAYS) + pd;
	}
	out->n = m;
	return start;
}

// Puts the first corner of p, a point of the grid, at q, the point
// it joins, by legs along x and y no longer than half a cell's
// diagonal, inside the copper it joins: the run to it goes on (or back)
// to q along its way if that is x or y, then a leg square to it; else
// a leg along x, then one along y.  So every run stays along x or y or
// at 45 degrees, and the run that crosses a pad's edge is the search's.
static void end_legs(struct path *p, const double q[2])
{
	double *xy = p->xy;
	double dx = q[0] - xy[0];
	double dy = q[1] - xy[1];
	int run_x = p->n >= 2 && fabs(xy[1] - xy[3]) < SAME;
	int run_y = p->n >= 2 && fabs(xy[0] - xy[2]) < SAME;
	double corner[2][2];
	size_t k = 0;

	if (run_x && !run_y) {
		xy[0] = q[0];
	} else if (run_y && !run_x) {
		xy[1] = q[1];
	} else if (fabs(dx) >= SAME && fabs(dy) >= SAME) {
		corner[k][0] = q[0];
		corner[k++][1] = xy[1];
	}
	if (fabs(q[0] - xy[0]) < SAME && fabs(q[1] - xy[1]) < SAME) {
		xy[0] = q[0];
		xy[1] = q[1];
		return;
	}
	corner[k][0] = q[0];
	corner[k++][1] = q[1];
	p->xy = pcb_grow(p->xy, (2 * (p->n + k)) - 1, sizeof *p->xy);
	memmove(p->xy + (2 * k), p->xy, 2 * p->n * sizeof *p->xy);
	for (size_t i = 0; i < k; i++) {
		p->xy[2 * i] = corner[k - 1 - i][0];
		p->xy[(2 * i) + 1] = corner[k - 1 - i][1];
	}
	p->n += k;
}

// Of a track ending on the segment g of an aim (meets): the point where
// the line of the last run of p (from b, its first corner) meets g,
// into q, where it is past the run's other end and at most MEET_CELLS
// from its own; returns 0 where there is none, q left alone.
static int seg_meet(const struct router *rt, const struct path *p,
		    struct pcb_seg g, double q[2])
{
	const double *xy = p->xy;
	double m[2];
	double t = 0;

	if (p->n < 2 ||
	    !line_meets(xy + 2, xy[0] - xy[2], xy[1] - xy[3], g, m, &t) ||
	    t <= 0 ||
	    hypot(m[0] - xy[0], m[1] - xy[1]) > MEET_CELLS * rt->cell) {
		return 0;
	}
	memcpy(q, m, sizeof m);
	return 1;
}

// Puts the ends of the corners of out, from b to a, where they join
// (qb, qa) by legs (end_legs), then turns them round, from a to b.
static void exact_ends(struct path *out, const double qa[2], const double qb[2])
{
	double *xy = NULL;
	size_t m = 0;

	end_legs(out, qb);
	xy = out->xy;
	m = out->n;
	for (size_t i = 0; i < m / 2; i++) {
		for (size_t k = 0; k < 2; k++) {
			double t = xy[(2 * i) + k];

			xy[(2 * i) + k] = xy[(2 * (m - 1 - i)) + k];
			xy[(2 * (m - 1 - i)) + k] = t;
		}
	}
	end_legs(out, qa);
}

// Routes the section sc of the connection cn, both ends in the window
// laid about their middle, straight while in the pad of either; a long
// pad is left or met at any point of the line between its ends.  Its
// corners, from a to b, go to out; returns 0 if there is no way, and
// where it got nearest goes to near.
static int section(struct router *rt, const struct conn *cn,
		   const struct sect *sc, struct path *out, double near[2])
{
	int ce[2] = { 0, 0 };
	int goal = -1;
	int best = 0;
	int start = -1;
	double qa[2];
	double qb[2];

	near[0] = sc->a[0];
	near[1] = sc->a[1];
	if (!section_window(rt, cn, sc, ce)) {
		return 0;
	}
	rt->lead = sc->lead;
	rt->dir = sc->dir;
	best = ce[0];
	// Straight to b only where b is the point of the aim marked there.
	if ((!sc->aims || rt->aim_of[ce[1]] == (int)sc->aims->near) &&
	    straight(rt, sc, ce, out)) {
		rt->hit = sc->aims ? rt->aim_of[ce[1]] : -1;
		return 1;
	}
	goal = search_to(rt, &best);
	if (goal < 0) {
		near[0] = cx(rt, best % WIN);
		near[1] = cy(rt, best / WIN);
		return 0;
	}
	start = trace(rt, goal, out);
	if (sc->aims) {
		int k = rt->aim_of[goal / WAYS];

		aim_end(rt, goal / WAYS, qb);
		rt->hit = k;
		// On a track the last run goes on, or back, to meet it.
		if (rt->aims->a[k].kind == AIM_SEG &&
		    seg_meet(rt, out, rt->aims->a[k].g, qb)) {
			out->xy[0] = qb[0];
			out->xy[1] = qb[1];
		}
	} else {
		end_at(rt, rt->gb, sc->sb, sc->b, goal / WAYS, qb);
	}
	end_at(rt, rt->ga, sc->sa, sc->a, start, qa);
	exact_ends(out, qa, qb);
	return 1;
}

int midpoint(const struct router *rt, const struct conn *cn, const double *p,
	     const double *u, double q[2])
{
	const char *who = NULL;

	for (int k = 0; k <= 2 * SLIDE; k++) {
		int half = (k + 1) / 2;
		double t = (k % 2 ? 1 : -1) * (double)half * CELL;
		struct disk_on d = { 0, 0, cn->w / 2, cn->layer, cn->net };

		q[0] = rt->ox +
		       ((double)lround((p[0] + (u[0] * t) - rt->ox) / CELL) *
			CELL);
		q[1] = rt->oy +
		       ((double)lround((p[1] + (u[1] * t) - rt->oy) / CELL) *
			CELL);
		d.x = q[0];
		d.y = q[1];
		if (free_at(rt, &d, &who)) {
			return 1;
		}
	}
	return 0;
}

int straight_on(const double a[2], const double b[2], const double c[2])
{
	double ux = b[0] - a[0];
	double uy = b[1] - a[1];
	double vx = c[0] - b[0];
	double vy = c[1] - b[1];

	return fabs((ux * vy) - (uy * vx)) < SAME * hypot(ux, uy) &&
	       (ux * vx) + (uy * vy) > 0;
}

// The way of the eight the last run of p goes, plus 1; 0 if none.
static int run_dir(const struct path *p)
{
	const double *e = p->xy + (2 * p->n) - 4;
	int di = 0;
	int dj = 0;

	if (p->n < 2) {
		return 0;
	}
	di = (e[2] - e[0] > SAME) - (e[2] - e[0] < -SAME);
	dj = (e[3] - e[1] > SAME) - (e[3] - e[1] < -SAME);
	for (int d = 0; d < WAYS; d++) {
		if (way_di[d] == di && way_dj[d] == dj && (di || dj)) {
			return d + 1;
		}
	}
	return 0;
}

int add_section(struct router *rt, const struct conn *cn, struct sections *sn,
		int i)
{
	double from[2];
	double to[2];
	struct path out = { NULL, 0 };
	struct sect sc;
	size_t nall = sn->all.n;
	int ok = 0;

	if (!i) {
		memcpy(from, sn->pa, sizeof from);
	} else {
		memcpy(from, sn->all.xy + (2 * nall) - 2, sizeof from);
	}
	memcpy(to, i == sn->k - 1 ? sn->pb : sn->joint + (2 * i), sizeof to);
	sc.a = from;
	sc.sa = i ? NULL : sn->s0;
	sc.b = to;
	sc.sb = i == sn->k - 1 ? sn->s1 : NULL;
	sc.aims = i == sn->k - 1 ? sn->aims : NULL;
	sc.lead = i ? 0 : sn->lead;
	sc.ea = sn->s0;
	sc.eb = sn->s1;
	sc.ends = sn->aims;
	sc.dir = i ? run_dir(&sn->all) : sn->dir;
	ok = section(rt, cn, &sc, &out, sn->near);
	// The sections end to end, each joint once, and none a corner of
	// a track that runs straight on through it.
	for (size_t j = nall ? 1 : 0; ok && j < out.n; j++) {
		const double *e = sn->all.xy;

		if (sn->all.n >= 2 && j == 1 &&
		    straight_on(e + (2 * sn->all.n) - 4,
				e + (2 * sn->all.n) - 2, out.xy + 2)) {
			sn->all.n--;
		}
		sn->all.xy = pcb_grow(sn->all.xy, (2 * sn->all.n) + 1,
				      sizeof *sn->all.xy);
		sn->all.xy[2 * sn->all.n] = out.xy[2 * j];
		sn->all.xy[(2 * sn->all.n) + 1] = out.xy[(2 * j) + 1];
		sn->all.n++;
	}
	free(out.xy);
	return ok;
}

void connect_ends(const struct router *rt, const struct conn *cn,
		  const struct pcb_spot sp[2], const double *at,
		  struct sections *sn)
{
	pad_point(rt, &sp[0], (const double[2]){ sp[1].x, sp[1].y }, cn->w,
		  sn->pa);
	pad_point(rt, &sp[1], sn->pa, cn->w, sn->pb);
	pad_point(rt, &sp[0], sn->pb, cn->w, sn->pa);
	sn->s0 = &sp[0];
	sn->s1 = &sp[1];
	if (at) {
		// From the point to the pad, so the point is on the grid.
		pad_point(rt, &sp[0], at, cn->w, sn->pb);
		memcpy(sn->pa, at, sizeof sn->pa);
		sn->s0 = NULL;
		sn->s1 = &sp[0];
	}
}
