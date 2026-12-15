// SPDX-License-Identifier: GPL-3.0-only
// routetidy.c -- The copper tidied: corners cut, tracks straight
// Copyright (c) 2026 Jakob Kastelic

#include "pcbroute.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The most tees a connection laid anew keeps (reshape).
enum { TEES = 8 };

// The pads of each net, as pcbcheck(1) has them (pcb_net_of), into
// pad[net] (npad[net] of them), for miter_track.
struct net_pads {
	struct pcb_piece **pad;
	size_t *npad;
};
static void net_pads(const struct pcb *b, struct net_pads *np);
static void free_net_pads(const struct pcb *b, struct net_pads *np);
static size_t straighten_track(struct router *rt, const struct net_pads *np,
			       size_t i, int edge);

// Straightens the tracks of connection j (straighten_track), so a tee
// on the old copper of a connection laid anew may find the new under
// it; lays them back as they were where that leaves the connection's
// copper not legal or starving a pad of spokes (starves).
static void straighten_link(struct router *rt, const struct net_pads *np,
			    size_t j)
{
	struct pcb_track *was = NULL;
	size_t nwas = 0;
	size_t did = 0;
	struct guard g;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];

		if (t.link != (long)j) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		was = pcb_grow(was, nwas, sizeof *was);
		was[nwas++] = t;
		did += straighten_track(rt, np, i, !alone(rt));
	}
	if (did && (!pcb_link_legal(&rt->b, (long)j, !alone(rt), NULL) ||
		    starves(rt, (long)j, &g))) {
		size_t k = 0;

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			struct pcb_track *t = &rt->b.track_[i];

			if (t->link == (long)j) {
				free(t->xy);
				*t = was[k];
				was[k++].xy = NULL;
			}
		}
		pcb_index_stale(&rt->b);
	}
	for (size_t k = 0; k < nwas; k++) {
		free(was[k].xy);
	}
	free(was);
}

// Whether point p is on a track of net n: of connection l (and off
// its ends, with mid), or with l < 0, of any connection but not.
static int on_track(const struct router *rt, int n, long l, long not,
		    struct pcb_pt p, int mid)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != n || (l >= 0 && t->link != l) || t->link == not) {
			continue;
		}
		if (mid && (hypot(p.x - t->xy[0], p.y - t->xy[1]) < PCB_ON ||
			    hypot(p.x - t->xy[2 * t->n - 2],
				  p.y - t->xy[2 * t->n - 1]) < PCB_ON)) {
			continue;
		}
		for (size_t k = 1; k < t->n; k++) {
			struct pcb_seg sg = {
				{ t->xy[2 * k - 2], t->xy[2 * k - 1] },
				{ t->xy[2 * k], t->xy[2 * k + 1] }
			};

			if (pcb_seg_dist(p, sg) < PCB_ON) {
				return 1;
			}
		}
	}
	return 0;
}

// The ends, up to max, of tracks of other connections of net n that
// meet the copper of connection l on its way (tees); their number.
static size_t tee_ends(const struct router *rt, int n, long l,
		       struct pcb_pt *at, long *by, size_t max)
{
	size_t m = 0;

	for (size_t j = 0; j < rt->b.ntrack; j++) {
		const struct pcb_track *u = &rt->b.track_[j];

		for (int e = 0; u->net == n && u->link != l && e < 2; e++) {
			const double *p = u->xy + (e ? 2 * u->n - 2 : 0);
			struct pcb_pt pt = { p[0], p[1] };

			if (on_track(rt, n, l, -1, pt, 1)) {
				if (m < max) {
					at[m] = pt;
					by[m] = u->link;
				}
				m++;
			}
		}
	}
	return m;
}

void reshape(struct router *rt)
{
	struct net_pads np = { NULL, NULL };

	for (size_t l = 0; l < rt->nkept && !spent(rt); l++) {
		const struct pcb_link *k = &rt->b.link[l];
		int n = k->net;
		struct pcb_end e[2];
		size_t pad[2] = { 0, 0 };
		long q[2] = { -1, -1 };
		struct conn cn = { n, k->w, 0 };

		if (!rt->square[l] || !rt->kept[l] || n < 0 || k->tee ||
		    !strcmp(k->b, "via") || !strcmp(k->b, "plane")) {
			continue;
		}
		q[0] = part_of_key(rt, n, k->a, &pad[0]);
		q[1] = part_of_key(rt, n, k->b, &pad[1]);
		struct pcb_pt tee[TEES];
		long by[TEES];
		size_t ntee = 0;
		size_t nlink = rt->b.nlink;

		if (q[0] < 0 || q[1] < 0 ||
		    (ntee = tee_ends(rt, n, (long)l, tee, by, TEES)) > TEES) {
			continue;
		}
		e[0] = (struct pcb_end){ (size_t)q[0], pad[0] };
		e[1] = (struct pcb_end){ (size_t)q[1], pad[1] };
		cn.layer = pcb_on_layer(&rt->b, n, e[0], e[1]);
		save_old(rt, (long)l);
		rt->kept[l] = 0;
		rip(rt, n, (long)l);
		int ok = connect(rt, &cn, &e[0], &e[1], NULL);

		// A tee on the old copper must find the new under it, the new
		// laid with the fewest runs.
		if (ok && ntee && !np.pad) {
			net_pads(&rt->b, &np);
		}
		for (size_t j = l; ok && ntee && j < rt->b.nlink; j++) {
			if (j == l || (j >= nlink && rt->b.link[j].net == n)) {
				straighten_link(rt, &np, j);
			}
		}
		for (size_t j = 0; ok && j < ntee; j++) {
			ok = on_track(rt, n, -1, by[j], tee[j], 0);
		}
		if (!ok) {
			for (size_t j = nlink; j < rt->b.nlink; j++) {
				if (rt->b.link[j].net == n) {
					rip(rt, n, (long)j);
				}
			}
			rip(rt, n, (long)l);
			put_old(rt, (long)l, n);
			rt->kept[l] = 1;
		}
		// The links grow as it connects.
		k = &rt->b.link[l];
		if (rt->all->verbose) {
			(void)fprintf(stderr, "%s: %s to %s %s\n",
				      rt->b.net[n].name, k->a, k->b,
				      ok ? "laid anew, square" :
					   "keeps its copper, not square: no "
					   "square way is found");
		}
		free_old(rt);
	}
	if (np.pad) {
		free_net_pads(&rt->b, &np);
	}
}

// The copper of a net on a layer, besides a track's own, that tidying
// the track must keep joined (struct miter): its pads, its vias and the
// runs of its other tracks, each piece of a kind.
enum { OWN_PAD, OWN_VIA, OWN_RUN };

// A track being tidied (straighten_track, miter_track): it; its points
// as they stand (p, n of them); room for points laid anew (out, m of
// them) and to try them (try), each of 4n; the copper of its net on its
// layer not its own (own, nown of them, each of kind kind); the ends of
// the other tracks of its net there (end, nend of them); whether
// the edge holds; how much longer than the points it lays anew a span
// may be (span_ok); whether the points a span gives up may lie on
// other copper of its net, its joins kept all the same (snap: a run laid
// on its net's copper, a jog's way, a turn back); and whether a span
// may open no sliver or hole there (sliver).
struct miter {
	const struct pcb_track *t;
	const double *p;
	size_t n;
	double *out, *try;
	size_t m;
	struct pcb_piece *own;
	int *kind;
	size_t nown;
	struct pcb_pt *end;
	size_t nend;
	int edge;
	double slack;
	int snap, sliver;
};

// Whether net n is one of a pair statement's: its runs lie beside the
// other's.
static int in_pair(const struct router *rt, int n)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];

		if (!strcmp(st->w[0], "pair") && (st->n == 3 || st->n == 4) &&
		    (!strcmp(st->w[1], rt->b.net[n].name) ||
		     !strcmp(st->w[2], rt->b.net[n].name))) {
			return 1;
		}
	}
	return 0;
}

// Adds piece o of kind k to the copper of mt.
static void own_add(struct miter *mt, struct pcb_piece o, int k)
{
	mt->own = pcb_grow(mt->own, mt->nown, sizeof *mt->own);
	mt->kind = pcb_grow(mt->kind, mt->nown, sizeof *mt->kind);
	mt->own[mt->nown] = o;
	mt->kind[mt->nown++] = k;
}

// The copper of the net of the track of mt on its layer but its own,
// and the ends of its other tracks there, into mt.
static void own_copper(const struct router *rt, const struct net_pads *np,
		       struct miter *mt)
{
	const struct pcb_track *t = mt->t;

	for (size_t j = 0; j < np->npad[t->net]; j++) {
		const struct pcb_piece *o = &np->pad[t->net][j];

		if (o->layer < 0 || o->layer == t->layer) {
			own_add(mt, *o, OWN_PAD);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].net == t->net) {
			own_add(mt, pcb_via_piece(&rt->b, &rt->b.via[i]),
				OWN_VIA);
		}
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];

		if (u == t || u->net != t->net || u->layer != t->layer ||
		    !u->n) {
			continue;
		}
		for (size_t j = 1; j < u->n; j++) {
			own_add(mt, pcb_seg_piece(&rt->b, u, j), OWN_RUN);
		}
		for (int e = 0; e < 2; e++) {
			const double *q = u->xy + (e ? (2 * u->n) - 2 : 0);

			mt->end = pcb_grow(mt->end, mt->nend, sizeof *mt->end);
			mt->end[mt->nend++] = (struct pcb_pt){ q[0], q[1] };
		}
	}
}

// Sets mt up to tidy track t, its points p (n of them), copper kept to
// the edge or not.
static void miter_open(const struct router *rt, const struct net_pads *np,
		       struct miter *mt, const struct pcb_track *t, int edge)
{
	memset(mt, 0, sizeof *mt);
	mt->t = t;
	mt->p = t->xy;
	mt->n = t->n;
	mt->edge = edge;
	mt->out = pcb_alloc(4 * t->n * sizeof *mt->out);
	mt->try = pcb_alloc(4 * t->n * sizeof *mt->try);
	own_copper(rt, np, mt);
}

static void miter_close(struct miter *mt)
{
	free(mt->out);
	free(mt->try);
	free(mt->own);
	free(mt->kind);
	free(mt->end);
}

// The turn at point k of p (n points) of two runs at right angles,
// each along x or y or at 45 degrees: 1 left, -1 right; else 0.
static int right_turn(const double *p, size_t n, size_t k)
{
	const double *a = p + (2 * k) - 2;
	double d[4] = { 0, 0, 0, 0 };
	double l1 = 0;
	double l2 = 0;

	if (k < 1 || k + 1 >= n) {
		return 0;
	}
	d[0] = a[2] - a[0];
	d[1] = a[3] - a[1];
	d[2] = a[4] - a[2];
	d[3] = a[5] - a[3];
	l1 = hypot(d[0], d[1]);
	l2 = hypot(d[2], d[3]);
	if (l1 < SAME || l2 < SAME || !pcb_square_run(d[0], d[1]) ||
	    !pcb_square_run(d[2], d[3]) ||
	    fabs((d[0] * d[2]) + (d[1] * d[3])) > MITER_SQUARE * l1 * l2) {
		return 0;
	}
	return (d[0] * d[3]) - (d[1] * d[2]) > 0 ? 1 : -1;
}

// How much of the run from point k of p to its neighbor j (k - 1 or
// k + 1) a cut at k may take: all of it to an end of the track, else
// half, and a third where j turns the same way (a flat stays between
// the two cuts).
static double run_room(const double *p, size_t n, size_t k, size_t j)
{
	double len =
		hypot(p[2 * j] - p[2 * k], p[(2 * j) + 1] - p[(2 * k) + 1]);
	int tk = right_turn(p, n, k);

	if (j == 0 || j + 1 == n) {
		return len;
	}
	return tk && right_turn(p, n, j) == tk ? len / 3 : len / 2;
}

// Appends point q to the points xy (*m of them), unless it is the last.
static void put_point(double *xy, size_t *m, const double q[2])
{
	if (*m &&
	    hypot(xy[(2 * *m) - 2] - q[0], xy[(2 * *m) - 1] - q[1]) < SAME) {
		return;
	}
	xy[2 * *m] = q[0];
	xy[(2 * *m) + 1] = q[1];
	(*m)++;
}

// Whether an end of the track of mt is in piece o.
static int end_in(const struct miter *mt, const struct pcb_piece *o)
{
	for (int e = 0; e < 2; e++) {
		const double *q = mt->p + (e ? (2 * mt->n) - 2 : 0);
		struct pcb_seg qs = { { q[0], q[1] }, { q[0], q[1] } };
		struct pcb_piece qp =
			pcb_new_piece(mt->t->net, mt->t->layer, qs, 0);

		if (pcb_gap(&qp, o) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether point v of the track of mt may go (or move): it is in no pad
// or via of its net (but, with ends set, one an end of the track is in,
// which stays joined there), on no other track's run of its net (but,
// with ends set, in such a pad or via: the run touches what stays,
// keeps_joins), nor in an area of its net: copper is joined there.
static int point_free(const struct router *rt, const struct miter *mt,
		      const double v[2], int ends)
{
	const struct pcb_track *t = mt->t;
	struct pcb_seg at = { { v[0], v[1] }, { v[0], v[1] } };
	struct pcb_piece pt = pcb_new_piece(t->net, t->layer, at, 0);
	int in_end = 0;

	for (size_t j = 0; ends && j < mt->nown; j++) {
		in_end |= mt->kind[j] != OWN_RUN &&
			  pcb_gap(&pt, &mt->own[j]) < PCB_ON &&
			  end_in(mt, &mt->own[j]);
	}
	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];

		if (pcb_gap(&pt, o) >= PCB_ON ||
		    (in_end && (mt->kind[j] == OWN_RUN || end_in(mt, o)))) {
			continue;
		}
		return 0;
	}
	for (size_t l = 0; l < rt->b.nregion; l++) {
		const struct pcb_region *r = &rt->b.region[l];

		if (r->net == t->net && r->layer == t->layer &&
		    v[0] >= r->box[0] - t->w && v[1] >= r->box[1] - t->w &&
		    v[0] <= r->box[2] + t->w && v[1] <= r->box[3] + t->w) {
			return 0;
		}
	}
	return 1;
}

// Whether piece j of the copper of mt's net touches a pad or via of the
// net that the pieces s (ns of them) touch: joined through it.
static int stays_by(const struct miter *mt, size_t j, const struct pcb_piece *s,
		    size_t ns)
{
	for (size_t k = 0; k < mt->nown; k++) {
		const struct pcb_piece *o = &mt->own[k];

		if (k == j || mt->kind[k] == OWN_RUN ||
		    pcb_gap(&mt->own[j], o) >= PCB_TOUCH) {
			continue;
		}
		for (size_t i = 0; i < ns; i++) {
			if (pcb_gap(o, &s[i]) < PCB_TOUCH) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether point q is in a pad or via of the net of the track of mt.
static int in_own_pad(const struct miter *mt, struct pcb_pt q)
{
	struct pcb_seg qs = { q, q };
	struct pcb_piece qp = pcb_new_piece(mt->t->net, mt->t->layer, qs, 0);

	for (size_t k = 0; k < mt->nown; k++) {
		if (mt->kind[k] != OWN_RUN &&
		    pcb_gap(&qp, &mt->own[k]) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether the copper of the track of mt along the runs gone (ngone of
// them) may give way to that along the runs stay (nstay of them; the
// rest of the track stays as it is): no other track of its net ends on
// the copper gone (a tee) but on a run that stays, or in a pad or via
// of its net (joined there, as below), and each pad, via and run of
// its net that touches the copper gone touches what stays, itself or
// through a pad or via of its net (stays_by).
static int keeps_joins(const struct miter *mt, const struct pcb_seg *gone,
		       size_t ngone, const struct pcb_seg *stay, size_t nstay)
{
	const struct pcb_track *t = mt->t;
	struct pcb_piece g[STRAIGHT_RUNS], s[STRAIGHT_RUNS + 2];

	for (size_t i = 0; i < ngone; i++) {
		g[i] = pcb_new_piece(t->net, t->layer, gone[i], t->w);
	}
	for (size_t i = 0; i < nstay; i++) {
		s[i] = pcb_new_piece(t->net, t->layer, stay[i], t->w);
	}
	for (size_t j = 0; j < mt->nend; j++) {
		int on = 0;
		int kept = 0;

		for (size_t i = 0; i < ngone; i++) {
			on |= pcb_seg_dist(mt->end[j], gone[i]) <=
			      (t->w / 2) + PCB_ON;
		}
		for (size_t i = 0; on && i < nstay; i++) {
			kept |= pcb_seg_dist(mt->end[j], stay[i]) <= PCB_ON;
		}
		if (on && !kept && !in_own_pad(mt, mt->end[j])) {
			return 0;
		}
	}
	for (size_t j = 0; j < mt->nown; j++) {
		int on = 0;
		int kept = 0;

		for (size_t i = 0; i < ngone; i++) {
			on |= pcb_gap(&mt->own[j], &g[i]) < PCB_TOUCH;
		}
		for (size_t i = 0; on && i < nstay; i++) {
			kept |= pcb_gap(&mt->own[j], &s[i]) < PCB_TOUCH;
		}
		if (on && !kept && !stays_by(mt, j, s, nstay)) {
			return 0;
		}
	}
	return 1;
}

// Whether the runs along q (nq points) of the track of mt open a sliver
// of no copper between it and other copper of its net: they come nearer
// than the board's clearance without touching it, where the runs gone
// (ngone of them) touched it or came no nearer.
static int opens_sliver(const struct router *rt, const struct miter *mt,
			const struct pcb_seg *gone, size_t ngone,
			const double *q, size_t nq)
{
	const struct pcb_track *t = mt->t;
	double cl = rt->b.clearance - PCB_SLACK;

	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];
		double now = FAR;
		double was = FAR;

		for (size_t k = 1; k < nq; k++) {
			struct pcb_seg sg = { { q[(2 * k) - 2],
						q[(2 * k) - 1] },
					      { q[2 * k], q[(2 * k) + 1] } };
			struct pcb_piece p =
				pcb_new_piece(t->net, t->layer, sg, t->w);

			now = fmin(now, pcb_gap(&p, o));
		}
		if (now <= PCB_TOUCH || now >= cl) {
			continue;
		}
		for (size_t k = 0; k < ngone; k++) {
			struct pcb_piece p =
				pcb_new_piece(t->net, t->layer, gone[k], t->w);

			was = fmin(was, pcb_gap(&p, o));
		}
		if (was <= PCB_TOUCH || was >= cl) {
			return 1;
		}
	}
	return 0;
}

// Whether the run of the track of mt from a to c keeps every rule of
// copper (pcb_piece_legal).
static int run_legal(struct router *rt, const struct miter *mt,
		     const double a[2], const double c[2])
{
	double ac[4] = { a[0], a[1], c[0], c[1] };
	struct pcb_track run = *mt->t;
	struct pcb_piece pc;

	run.xy = ac;
	run.n = 2;
	pc = pcb_seg_piece(&rt->b, &run, 1);
	return pcb_piece_legal(&rt->b, &pc, mt->edge, NULL);
}

// Whether the track of mt laid along points xy (m of them) is square
// (pcb_track_square: of its runs out of its pads, the stubs).
static int track_square(const struct router *rt, const struct miter *mt,
			double *xy, size_t m)
{
	struct pcb_track run = *mt->t;

	run.xy = xy;
	run.n = m;
	return pcb_track_square(&rt->b, &run, NULL);
}

// The turns at right angles or sharp (pcb_sharp_turn) of the points xy
// (n of them): a sharp turn may give way to one at right angles
// (no_worse holds the sharp turns).
static size_t right_turns(const double *xy, size_t n)
{
	size_t r = 0;

	for (size_t k = 1; k + 1 < n; k++) {
		r += right_turn(xy, n, k) != 0 || pcb_sharp_turn(xy, k);
	}
	return r;
}

// The sharp turns (pcb_sharp_turn) of the points xy (n of them) into
// c[0], their short runs (pcb_short_run) into c[1].
static void unfair(const double *xy, size_t n, size_t c[2])
{
	c[0] = c[1] = 0;
	for (size_t k = 1; k < n; k++) {
		if (k + 1 < n && pcb_sharp_turn(xy, k)) {
			c[0]++;
		}
		if (pcb_short_run(xy[2 * k] - xy[(2 * k) - 2],
				  xy[(2 * k) + 1] - xy[(2 * k) - 1])) {
			c[1]++;
		}
	}
}

// Whether the points xy (n of them) turn sharp and run short no more
// often (unfair) than the points was (nwas of them).
static int no_worse(const double *xy, size_t n, const double *was, size_t nwas)
{
	size_t c[2], d[2];

	unfair(xy, n, c);
	unfair(was, nwas, d);
	return c[0] <= d[0] && c[1] <= d[1];
}

// The length of the points xy from point i to point j.
static double run_length(const double *xy, size_t i, size_t j)
{
	double len = 0;

	for (size_t k = i + 1; k <= j; k++) {
		len += hypot(xy[2 * k] - xy[(2 * k) - 2],
			     xy[(2 * k) + 1] - xy[(2 * k) - 1]);
	}
	return len;
}

// How far the track of mt runs from its end at point e (0 or n - 1)
// the way (ux, uy) before a bend, for the stub out of the pad of its
// net it ends in (pcb_stub), to the steps of the layout; 0 if it ends
// in none.
static double end_stub(const struct router *rt, const struct miter *mt,
		       size_t e, double ux, double uy)
{
	const double *q = mt->p + (2 * e);
	struct pcb_seg qs = { { q[0], q[1] }, { q[0], q[1] } };
	struct pcb_piece qp = pcb_new_piece(mt->t->net, mt->t->layer, qs, 0);

	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];
		struct pcb_spot sp;

		if (mt->kind[j] != OWN_PAD || pcb_gap(&qp, o) >= PCB_TOUCH) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[o->part], (size_t)o->pad, &sp);
		return ceil(pcb_stub(&sp, q, ux, uy, mt->t->w) * LAYOUT_UNITS) /
		       LAYOUT_UNITS;
	}
	return 0;
}

// Whether the run from a to c, at 45 degrees, lies in a pad of the net
// of the track of mt: legs in a pad go along x and y (pcb(5) Shape).
static int in_one_pad(const struct miter *mt, const double a[2],
		      const double c[2])
{
	struct pcb_seg sa = { { a[0], a[1] }, { a[0], a[1] } };
	struct pcb_seg sc = { { c[0], c[1] }, { c[0], c[1] } };
	struct pcb_piece pa = pcb_new_piece(mt->t->net, mt->t->layer, sa, 0);
	struct pcb_piece pc = pcb_new_piece(mt->t->net, mt->t->layer, sc, 0);

	if (fabs(c[0] - a[0]) < PCB_SQUARE || fabs(c[1] - a[1]) < PCB_SQUARE) {
		return 0;
	}
	for (size_t j = 0; j < mt->nown; j++) {
		if (mt->kind[j] == OWN_PAD &&
		    pcb_gap(&pa, &mt->own[j]) < PCB_TOUCH &&
		    pcb_gap(&pc, &mt->own[j]) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

double runs_along(const double a[2], const double c[2], double w,
		  const struct pcb_piece *o)
{
	const double d[2] = { c[0] - a[0], c[1] - a[1] };
	const double e[2] = { o->bx - o->ax, o->by - o->ay };
	double l = hypot(d[0], d[1]);
	double m = hypot(e[0], e[1]);
	double n = fmin(w, 2 * o->r);
	double off = 0;
	double r[2];

	if (l < PCB_SHORT_RUN || m < PCB_SHORT_RUN ||
	    fabs((d[0] * e[1]) - (d[1] * e[0])) > PCB_SQUARE * l * m) {
		return -1;
	}
	off = fabs(((o->ax - a[0]) * d[1]) - ((o->ay - a[1]) * d[0])) / l;
	r[0] = (((o->ax - a[0]) * d[0]) + ((o->ay - a[1]) * d[1])) / l;
	r[1] = (((o->bx - a[0]) * d[0]) + ((o->by - a[1]) * d[1])) / l;
	return off < n - PCB_SLACK && fmin(fmax(r[0], r[1]),
					   l) - fmax(fmin(r[0], r[1]), 0) >
					      n ?
		       off :
		       -1;
}

// Whether the run from a to c of a track w wide lies on run o of its
// net: parallel, their lines off by less than the narrower width but
// not one, beside each other for more than that width (pcbcheck(1)
// notes it: copper widened).
static int lies_on(const double a[2], const double c[2], double w,
		   const struct pcb_piece *o)
{
	return runs_along(a, c, w, o) >= PCB_SQUARE;
}

// Whether the runs along q (nq points) of the track of mt lie on a run
// of its net (lies_on) that none of the runs gone (ngone) lay on.
static int lays_on(const struct miter *mt, const struct pcb_seg *gone,
		   size_t ngone, const double *q, size_t nq)
{
	double w = mt->t->w;

	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];
		int now = 0;
		int was = 0;

		for (size_t k = 1; mt->kind[j] == OWN_RUN && !now && k < nq;
		     k++) {
			now = lies_on(q + (2 * k) - 2, q + (2 * k), w, o);
		}
		for (size_t k = 0; now && !was && k < ngone; k++) {
			const double ga[2] = { gone[k].a.x, gone[k].a.y };
			const double gc[2] = { gone[k].b.x, gone[k].b.y };

			was = lies_on(ga, gc, w, o);
		}
		if (now && !was) {
			return 1;
		}
	}
	return 0;
}

// The cell, in mm, the copper round a way is looked over in for holes.
#define HOLE_STEP 0.02

// Whether the track of mt laid along xy (np points) for points i to j
// (given way to q, nq of them) leaves more of no copper wholly enclosed
// by its net's copper (pcb_enclosed) near them than it did: an acid trap.
static int opens_hole(const struct router *rt, const struct miter *mt, size_t i,
		      size_t j, const double *q, size_t nq, const double *xy,
		      size_t np)
{
	const struct pcb_track *t = mt->t;
	double pad = (2 * t->w) + rt->b.clearance;
	double box[4] = { FAR, FAR, -FAR, -FAR };

	for (size_t k = 0; k < nq + (j + 1 - i); k++) {
		const double *a = k < nq ? q + (2 * k) :
					   mt->p + (2 * (i + k - nq));

		box[0] = fmin(box[0], a[0] - pad);
		box[1] = fmin(box[1], a[1] - pad);
		box[2] = fmax(box[2], a[0] + pad);
		box[3] = fmax(box[3], a[1] + pad);
	}
	return pcb_enclosed(mt->own, mt->nown, xy, np, t->net, t->layer, t->w,
			    box, HOLE_STEP) >
	       pcb_enclosed(mt->own, mt->nown, mt->p, mt->n, t->net, t->layer,
			    t->w, box, HOLE_STEP);
}

// Whether the points of the track of mt from i to j may give way to the
// points q (nq of them, q[0] point i and the last point j), the rest
// as they are: the points that go free (point_free), the copper joined
// as it was (keeps_joins), with mt->sliver no sliver or hole opened
// (opens_sliver, opens_hole) nor run laid on another of its net
// (lays_on), the runs no longer (but by mt->slack) and legal
// (run_legal), in no pad at 45 degrees (in_one_pad), the track square and with no
// more turns at right angles, sharp turns or short runs (no_worse); if
// so, lays it so in mt->p (from mt->try).
static int span_ok(struct router *rt, struct miter *mt, size_t i, size_t j,
		   const double *q, size_t nq)
{
	struct pcb_seg gone[STRAIGHT_RUNS], stay[STRAIGHT_RUNS + 2];
	size_t ngone = 0;
	size_t nstay = 0;
	size_t m = 0;
	double len = 0;

	for (size_t k = i + 1; !mt->snap && k < j; k++) {
		if (!point_free(rt, mt, mt->p + (2 * k), 1)) {
			return 0;
		}
	}
	for (size_t k = 1; k < nq; k++) {
		len += hypot(q[2 * k] - q[(2 * k) - 2],
			     q[(2 * k) + 1] - q[(2 * k) - 1]);
	}
	if (len > run_length(mt->p, i, j) + mt->slack + SAME) {
		return 0;
	}
	for (size_t k = 0; k < i; k++) {
		put_point(mt->try, &m, mt->p + (2 * k));
	}
	for (size_t k = 0; k < nq; k++) {
		put_point(mt->try, &m, q + (2 * k));
	}
	for (size_t k = j + 1; k < mt->n; k++) {
		put_point(mt->try, &m, mt->p + (2 * k));
	}
	if (right_turns(mt->try, m) > right_turns(mt->p, mt->n) ||
	    !no_worse(mt->try, m, mt->p, mt->n) ||
	    !track_square(rt, mt, mt->try, m)) {
		return 0;
	}
	for (size_t k = i + 1; k <= j; k++) {
		const double *a = mt->p + (2 * k) - 2;

		gone[ngone++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	if (i > 0) {
		const double *a = mt->p + (2 * i) - 2;

		stay[nstay++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	for (size_t k = 1; k < nq; k++) {
		const double *a = q + (2 * k) - 2;

		stay[nstay++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	if (j + 1 < mt->n) {
		const double *a = mt->p + (2 * j);

		stay[nstay++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	if (!keeps_joins(mt, gone, ngone, stay, nstay) ||
	    (mt->sliver && (opens_sliver(rt, mt, gone, ngone, q, nq) ||
			    lays_on(mt, gone, ngone, q, nq)))) {
		return 0;
	}
	for (size_t k = 1; k < nq; k++) {
		if (!run_legal(rt, mt, q + (2 * k) - 2, q + (2 * k)) ||
		    in_one_pad(mt, q + (2 * k) - 2, q + (2 * k))) {
			return 0;
		}
	}
	if (mt->sliver && opens_hole(rt, mt, i, j, q, nq, mt->try, m)) {
		return 0;
	}
	memcpy(mt->out, mt->try, 2 * m * sizeof *mt->out);
	mt->p = mt->out;
	mt->n = m;
	return 1;
}

// Lays points i to j of the track of mt anew with fewer runs, along x
// or y or at 45 degrees, no longer (span_ok): one run where it is
// straight, else a run along the longer of x and y and one at 45
// degrees, either way round, or the run along x or y in two, the cut
// at 45 degrees between them right past the stub out of the pad an end
// of the track is in (end_stub).  Returns whether it did.
static int straighten_span(struct router *rt, struct miter *mt, size_t i,
			   size_t j)
{
	const double *a = mt->p + (2 * i);
	const double *c = mt->p + (2 * j);
	double dx = c[0] - a[0];
	double dy = c[1] - a[1];
	int alx = fabs(dx) >= fabs(dy); // The longer along x.
	double lng = alx ? fabs(dx) : fabs(dy);
	double sht = alx ? fabs(dy) : fabs(dx);
	double ux = alx ? (dx < 0 ? -1 : 1) : 0;
	double uy = alx ? 0 : (dy < 0 ? -1 : 1);
	double s[4];
	size_t ns = 0;

	if (pcb_square_run(dx, dy)) {
		const double q[4] = { a[0], a[1], c[0], c[1] };

		return j - i > 1 && span_ok(rt, mt, i, j, q, 2);
	}
	if (j - i < 3) {
		// Two runs at least as they are: no fewer.
		return 0;
	}
	// The first run along x or y this long, then the cut, then the
	// rest along x or y.
	s[ns++] = lng - sht;
	s[ns++] = 0;
	if (i == 0) {
		s[ns++] = end_stub(rt, mt, 0, ux, uy);
	}
	if (j + 1 == mt->n) {
		s[ns++] = lng - sht - end_stub(rt, mt, j, -ux, -uy);
	}
	for (size_t k = 0; k < ns; k++) {
		double q[8];
		size_t nq = 0;
		double b1[2] = { a[0] + (s[k] * ux), a[1] + (s[k] * uy) };
		double b2[2] = { b1[0] + (alx ? sht * ux : dx),
				 b1[1] + (alx ? dy : sht * uy) };

		if (s[k] < -SAME || s[k] > lng - sht + SAME) {
			continue;
		}
		put_point(q, &nq, a);
		put_point(q, &nq, b1);
		put_point(q, &nq, b2);
		put_point(q, &nq, c);
		if (nq - 1 < j - i && span_ok(rt, mt, i, j, q, nq)) {
			return 1;
		}
	}
	return 0;
}

// Takes off each point where the track of mt turns right back on its
// line (0 degrees): the copper beyond the next point goes, and the
// point need not be free (point_free) where its joins are kept
// (span_ok, as mt->snap).
static void unturn(struct router *rt, struct miter *mt)
{
	for (size_t k = 1; k + 1 < mt->n; k++) {
		const double *a = mt->p + (2 * k) - 2;
		double ux = a[2] - a[0];
		double uy = a[3] - a[1];
		double vx = a[4] - a[2];
		double vy = a[5] - a[3];
		const double q[4] = { a[0], a[1], a[4], a[5] };
		int ok = 0;

		if (fabs((ux * vy) - (uy * vx)) >= SAME * hypot(ux, uy) ||
		    (ux * vx) + (uy * vy) >= 0) {
			continue;
		}
		mt->snap = 1;
		ok = span_ok(rt, mt, k - 1, k + 1, q, 2);
		mt->snap = 0;
		if (ok) {
			k = 0;
		}
	}
}

// Lays track i anew without its turns right back (unturn), then with
// the fewest runs that keep every rule, no longer (straighten_span over
// each stretch of up to STRAIGHT_RUNS runs, the longest first, again
// while it takes any off); returns the runs taken off.
static size_t straighten_track(struct router *rt, const struct net_pads *np,
			       size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t was = t->n;
	int more = 1;

	if (t->n < 3) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	mt.sliver = 1;
	unturn(rt, &mt);
	while (more) {
		more = 0;
		for (size_t a = 0; !more && a + 2 < mt.n; a++) {
			for (size_t c = a + STRAIGHT_RUNS < mt.n ?
						a + STRAIGHT_RUNS :
						mt.n - 1;
			     !more && c > a + 1; c--) {
				// mt.out holds the points once they
				// change: tried in mt.try.
				more = straighten_span(rt, &mt, a, c);
			}
		}
	}
	if (mt.n < was) {
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.n;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return was - t->n;
}

// Whether run k of the points xy of the track of mt is a jog: shorter
// than the track is wide, and short (under PCB_SHORT_RUN) or not in one
// pad or via of its net, whose copper it is.
static int is_jog(const struct miter *mt, const double *xy, size_t k)
{
	const double *a = xy + (2 * k);
	struct pcb_seg sa = { { a[0], a[1] }, { a[0], a[1] } };
	struct pcb_seg sc = { { a[2], a[3] }, { a[2], a[3] } };
	struct pcb_piece pa = pcb_new_piece(mt->t->net, mt->t->layer, sa, 0);
	struct pcb_piece pc = pcb_new_piece(mt->t->net, mt->t->layer, sc, 0);

	double len = hypot(a[2] - a[0], a[3] - a[1]);

	if (len >= mt->t->w - SAME) {
		return 0;
	}
	for (size_t j = 0; len >= PCB_SHORT_RUN && j < mt->nown; j++) {
		if (mt->kind[j] != OWN_RUN &&
		    pcb_gap(&pa, &mt->own[j]) < PCB_TOUCH &&
		    pcb_gap(&pc, &mt->own[j]) < PCB_TOUCH) {
			return 0;
		}
	}
	return 1;
}

// The jogs (is_jog) of the points xy (n of them) of the track of mt.
static size_t jogs(const struct miter *mt, const double *xy, size_t n)
{
	size_t c = 0;

	for (size_t k = 0; k + 1 < n; k++) {
		c += is_jog(mt, xy, k) != 0;
	}
	return c;
}

// Whether way w round a jog of the track of mt leaves it fewer jogs
// (jogs) and no more runs; laid in buf.
static int unjogs(const struct miter *mt, const struct pcb_jog_way *w,
		  double *buf)
{
	size_t m = 0;

	for (size_t k = 0; k < w->i; k++) {
		put_point(buf, &m, mt->p + (2 * k));
	}
	for (size_t k = 0; k < w->nq; k++) {
		put_point(buf, &m, w->q + (2 * k));
	}
	for (size_t k = w->j + 1; k < mt->n; k++) {
		put_point(buf, &m, mt->p + (2 * k));
	}
	return m <= mt->n && jogs(mt, buf, m) < jogs(mt, mt->p, mt->n);
}

// Lays track i anew without its jogs (is_jog), one at a time, by the
// first way round it (pcb_jog_ways) that leaves the track fewer jogs
// and no more runs (unjogs), and keeps every rule (span_ok), while one
// does; returns the jogs gone.
static size_t unjog_track(struct router *rt, const struct net_pads *np,
			  size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct pcb_jog_way way[JOG_WAYS];
	struct miter mt;
	double *buf = NULL;
	size_t had = 0;
	size_t now = 0;
	int more = 1;

	if (t->n < 3) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	mt.sliver = 1;
	had = jogs(&mt, mt.p, mt.n);
	buf = pcb_alloc(2 * (t->n + PCB_JOG_REACH + 3) * sizeof *buf);
	while (more && had) {
		more = 0;
		for (size_t k = 0; !more && k + 1 < mt.n; k++) {
			size_t nw = 0;

			if (!is_jog(&mt, mt.p, k)) {
				continue;
			}
			nw = pcb_jog_ways(mt.p, mt.n, k, way, JOG_WAYS);
			for (size_t w = 0; !more && w < nw; w++) {
				// mt.out holds the points once they
				// change: tried in mt.try.
				// The points given up may lie on other
				// copper of the net (at a tee): its
				// joins are kept all the same (span_ok).
				mt.snap = 1;
				more = unjogs(&mt, &way[w], buf) &&
				       span_ok(rt, &mt, way[w].i, way[w].j,
					       way[w].q, way[w].nq);
				mt.snap = 0;
			}
		}
	}
	free(buf);
	if (mt.p != t->xy) {
		size_t m = 1;

		// Runs a way leaves going on one way made one: the copper
		// as it is.
		for (size_t k = 1; k < mt.n; k++) {
			if (k + 1 < mt.n &&
			    straight_on(mt.out + (2 * m) - 2, mt.out + (2 * k),
					mt.out + (2 * k) + 2)) {
				continue;
			}
			mt.out[2 * m] = mt.out[2 * k];
			mt.out[(2 * m) + 1] = mt.out[(2 * k) + 1];
			m++;
		}
		mt.n = m;
		now = jogs(&mt, mt.p, mt.n);
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.n;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	} else {
		now = had;
	}
	miter_close(&mt);
	return had > now ? had - now : 0;
}

// Where the line through a the way d meets the line through b the way
// e, into x; whether they meet (not parallel).
static int lines_meet(const double a[2], const double d[2], const double b[2],
		      const double e[2], double x[2])
{
	double c = (d[0] * e[1]) - (d[1] * e[0]);
	double s = 0;

	if (fabs(c) < SAME * hypot(d[0], d[1]) * hypot(e[0], e[1])) {
		return 0;
	}
	s = (((b[0] - a[0]) * e[1]) - ((b[1] - a[1]) * e[0])) / c;
	x[0] = a[0] + (s * d[0]);
	x[1] = a[1] + (s * d[1]);
	return 1;
}

// Of run j (from point j - 1 to j) of the track of mt and run o of other
// copper of its net, parallel, their middle lines nearer than the
// narrower width but not one, side by side along a stretch: whether
// the run laid on o's line, its ends where the runs before and after it
// (their ways kept) meet that line, keeps every rule (span_ok, the
// points that go on o's copper, still joined there by it, the track no
// more than the offset longer).
static int snap_run(struct router *rt, struct miter *mt, size_t j,
		    const struct pcb_piece *o)
{
	const double *a = mt->p + (2 * j) - 2;
	const double d[2] = { a[2] - a[0], a[3] - a[1] };
	double e[2] = { o->bx - o->ax, o->by - o->ay };
	double oa[2] = { o->ax, o->ay };
	double l = hypot(d[0], d[1]);
	double m = hypot(e[0], e[1]);
	double off = 0;
	double r[2];
	double q[8];
	double x[2][2];
	size_t nq = 0;
	size_t i = j >= 2 ? j - 2 : 0;
	size_t k = j + 1 < mt->n ? j + 1 : j;
	int ok = 0;

	if (l < SAME || m < SAME ||
	    fabs((d[0] * e[1]) - (d[1] * e[0])) > PCB_SQUARE * l * m) {
		return 0;
	}
	off = fabs(((o->ax - a[0]) * d[1]) - ((o->ay - a[1]) * d[0])) / l;
	r[0] = (((o->ax - a[0]) * d[0]) + ((o->ay - a[1]) * d[1])) / l;
	r[1] = (((o->bx - a[0]) * d[0]) + ((o->by - a[1]) * d[1])) / l;
	if (off < PCB_SQUARE || off >= fmin(mt->t->w, 2 * o->r) - SAME ||
	    fmin(fmax(r[0], r[1]), l) - fmax(fmin(r[0], r[1]), 0) <
		    PCB_SHORT_RUN) {
		return 0;
	}
	for (int s = 0; s < 2; s++) {
		size_t at = s ? j : j - 1; // The point moved.
		size_t by = s ? k : i; // The point of the run kept.
		const double *pa = mt->p + (2 * at);
		const double *pb = mt->p + (2 * by);
		double f[2] = { pa[0] - pb[0], pa[1] - pb[1] };

		if (at == by) {
			// An end of the track: only where it lies on the line.
			if (fabs(((pa[0] - oa[0]) * e[1]) -
				 ((pa[1] - oa[1]) * e[0])) /
				    m >
			    SAME) {
				return 0;
			}
			x[s][0] = pa[0];
			x[s][1] = pa[1];
			continue;
		}
		if (!lines_meet(pb, f, oa, e, x[s]) ||
		    ((x[s][0] - pb[0]) * f[0]) + ((x[s][1] - pb[1]) * f[1]) <
			    -SAME) {
			return 0;
		}
	}
	if (i < j - 1) {
		put_point(q, &nq, mt->p + (2 * i));
	}
	put_point(q, &nq, x[0]);
	put_point(q, &nq, x[1]);
	if (k > j) {
		put_point(q, &nq, mt->p + (2 * k));
	}
	mt->snap = 1;
	mt->slack = off;
	ok = nq >= 2 && span_ok(rt, mt, i, k, q, nq);
	mt->snap = 0;
	mt->slack = 0;
	return ok;
}

// Lays each run of track i that lies on other copper of its net, off
// its line by less than the narrower width, on that line (snap_run):
// the copper no wider there than a track.  Returns the runs so laid.
static size_t snap_track(struct router *rt, const struct net_pads *np, size_t i,
			 int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t got = 0;
	int more = 1;

	if (t->n < 2) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	mt.sliver = 1;
	for (size_t tries = 0; more && tries < 2 * t->n; tries++) {
		more = 0;
		for (size_t j = 1; !more && j < mt.n; j++) {
			for (size_t o = 0; !more && o < mt.nown; o++) {
				// mt.out holds the points once they
				// change: tried in mt.try.
				more = mt.kind[o] == OWN_RUN &&
				       snap_run(rt, &mt, j, &mt.own[o]);
			}
		}
		got += (size_t)more;
	}
	if (got) {
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.n;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return got;
}

// Whether the cut of corner k from a to c keeps every rule: the point
// of the corner may go (point_free, in no pad of its net at all), the
// copper joined as it was (keeps_joins), its run at 45 degrees legal
// (run_legal) and the track square (pad stubs not shortened), with no
// more sharp turns or short runs (no_worse).
static int cut_ok(struct router *rt, struct miter *mt, size_t k,
		  const double a[2], const double c[2])
{
	const double *v = mt->p + (2 * k);
	const double *prev = mt->out + (2 * mt->m) - 2;
	const double *next = mt->p + (2 * k) + 2;
	const struct pcb_seg gone[2] = { { { a[0], a[1] }, { v[0], v[1] } },
					 { { v[0], v[1] }, { c[0], c[1] } } };
	const struct pcb_seg stay[3] = {
		{ { prev[0], prev[1] }, { a[0], a[1] } },
		{ { a[0], a[1] }, { c[0], c[1] } },
		{ { c[0], c[1] }, { next[0], next[1] } }
	};
	size_t m = mt->m;

	if (!keeps_joins(mt, gone, 2, stay, 3) || !run_legal(rt, mt, a, c)) {
		return 0;
	}
	memcpy(mt->try, mt->out, 2 * mt->m * sizeof *mt->try);
	put_point(mt->try, &m, a);
	put_point(mt->try, &m, c);
	for (size_t j = k + 1; j < mt->n; j++) {
		put_point(mt->try, &m, mt->p + (2 * j));
	}
	return no_worse(mt->try, m, mt->p, mt->n) &&
	       track_square(rt, mt, mt->try, m);
}

// The ends of the cut of corner k of the track of mt with legs leg
// long along its runs (unit vectors u), into a and c, along x and y
// alike to the steps of the layout so the cut runs at 45 degrees as
// written; returns whether the cut keeps every rule (cut_ok).
static int try_leg(struct router *rt, struct miter *mt, size_t k,
		   const double u[4], double leg, double a[2], double c[2])
{
	const double *v = mt->p + (2 * k);

	for (int i = 0; i < 2; i++) {
		a[i] = v[i] - (round(u[i] * leg * LAYOUT_UNITS) / LAYOUT_UNITS);
		c[i] = v[i] +
		       (round(u[2 + i] * leg * LAYOUT_UNITS) / LAYOUT_UNITS);
	}
	return cut_ok(rt, mt, k, a, c);
}

// Whether d, of length l, runs along the unit vector u.
static int along(const double d[2], double l, const double u[2])
{
	return l > SAME && fabs((d[0] / l) - u[0]) < MITER_SQUARE &&
	       fabs((d[1] / l) - u[1]) < MITER_SQUARE;
}

// The leg of the cut of the corner at v of the track of mt, its runs
// along the unit vectors u, concentric with the cut of the nearest
// corner inside it (of a track on its layer turning the same ways and
// cut, the runs of the two no further apart than the room the tracks
// take and MITER_BESIDE widths): the two cuts as far apart as the
// nearer of the two pairs of runs, so the innermost cut of a bus sets
// the others'.  Into *leg; returns whether there is one.
static int concentric_leg(const struct router *rt, const struct miter *mt,
			  const double v[2], const double u[4], double *leg)
{
	const struct pcb_track *t = mt->t;
	double best = FAR;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *o = &rt->b.track_[i];

		for (size_t j = 1;
		     o != t && o->layer == t->layer && j + 2 < o->n; j++) {
			// The cut from point j to j + 1, between runs along u.
			const double *a = o->xy + (2 * j);
			double d[6] = {
				a[0] - a[-2], a[1] - a[-1], a[2] - a[0],
				a[3] - a[1],  a[4] - a[2],  a[5] - a[3]
			};
			double leg_o = hypot(d[2], d[3]) / sqrt(2);
			const double cv[2] = { a[0] + (leg_o * u[0]),
					       a[1] + (leg_o * u[1]) };
			// Its corner from this one, along u and across.
			double s1 = ((cv[0] - v[0]) * u[0]) +
				    ((cv[1] - v[1]) * u[1]);
			double s2 = ((cv[0] - v[0]) * u[2]) +
				    ((cv[1] - v[1]) * u[3]);
			double gap = fmin(fabs(s1), fabs(s2));

			if (!along(d, hypot(d[0], d[1]), u) ||
			    !along(d + 4, hypot(d[4], d[5]), u + 2) ||
			    fabs(d[2] - (leg_o * (u[0] + u[2]))) > PCB_SQUARE ||
			    fabs(d[3] - (leg_o * (u[1] + u[3]))) > PCB_SQUARE ||
			    s1 >= 0 || s2 <= 0 || gap < SAME ||
			    fmax(fabs(s1), fabs(s2)) - ((t->w + o->w) / 2) >
				    MITER_BESIDE * t->w ||
			    fabs(s1) + fabs(s2) >= best) {
				continue;
			}
			best = fabs(s1) + fabs(s2);
			*leg = leg_o - (s1 - s2) + copysign(sqrt(2) * gap, s1);
		}
	}
	return best < FAR;
}

// Cuts corner k of the track of mt with a run at 45 degrees, the legs
// concentric with the cut inside it (concentric_leg) where that fits,
// else as long as fit (try_leg), up to MITER_LONG track widths, the
// room its runs leave, and no shorter than MITER_SHORT: the longest if
// it fits, else the shortest if it does, and between the two the
// longest found by halving to MITER_STEP; puts its points on mt->out.
// Returns whether it cut it.
static int miter_corner(struct router *rt, struct miter *mt, size_t k)
{
	const double *v = mt->p + (2 * k);
	double w = mt->t->w;
	double u[4] = { v[0] - v[-2], v[1] - v[-1], v[2] - v[0], v[3] - v[1] };
	double l1 = hypot(u[0], u[1]);
	double l2 = hypot(u[2], u[3]);
	double room = fmin(run_room(mt->p, mt->n, k, k - 1),
			   run_room(mt->p, mt->n, k, k + 1));
	double hi = fmin(room, MITER_LONG * w);
	double lo = MITER_SHORT * w;
	double cl = 0;
	double a[2], c[2], best[4];

	for (int i = 0; i < 4; i++) {
		u[i] /= i < 2 ? l1 : l2;
	}
	if (concentric_leg(rt, mt, v, u, &cl) && cl >= lo - SAME &&
	    try_leg(rt, mt, k, u, fmin(cl, room), a, c)) {
		put_point(mt->out, &mt->m, a);
		put_point(mt->out, &mt->m, c);
		return 1;
	}
	if (hi < lo - SAME) {
		put_point(mt->out, &mt->m, v);
		return 0;
	}
	if (!try_leg(rt, mt, k, u, hi, a, c)) {
		if (!try_leg(rt, mt, k, u, lo, a, c)) {
			put_point(mt->out, &mt->m, v);
			return 0;
		}
		best[0] = a[0];
		best[1] = a[1];
		best[2] = c[0];
		best[3] = c[1];
		while (hi - lo > MITER_STEP * w) {
			double mid = (lo + hi) / 2;

			if (try_leg(rt, mt, k, u, mid, a, c)) {
				lo = mid;
				best[0] = a[0];
				best[1] = a[1];
				best[2] = c[0];
				best[3] = c[1];
			} else {
				hi = mid;
			}
		}
		a[0] = best[0];
		a[1] = best[1];
		c[0] = best[2];
		c[1] = best[3];
	}
	put_point(mt->out, &mt->m, a);
	put_point(mt->out, &mt->m, c);
	return 1;
}

// Cuts each corner of track i at right angles with a run at 45 degrees
// where it fits (miter_corner); returns the corners cut.
static size_t miter_track(struct router *rt, const struct net_pads *np,
			  size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t cut = 0;

	if (t->n < 3) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	put_point(mt.out, &mt.m, t->xy);
	for (size_t k = 1; k + 1 < t->n; k++) {
		// A corner in a pad is the pad's copper.
		if (right_turn(t->xy, t->n, k) &&
		    point_free(rt, &mt, t->xy + (2 * k), 0)) {
			cut += (size_t)miter_corner(rt, &mt, k);
		} else {
			put_point(mt.out, &mt.m, t->xy + (2 * k));
		}
	}
	put_point(mt.out, &mt.m, t->xy + (2 * t->n) - 2);
	if (cut) {
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.m;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return cut;
}

// Where the line through a along u and that through b along v meet,
// into x; returns whether they do (are not parallel).
static int meet(const double a[2], const double u[2], const double b[2],
		const double v[2], double x[2])
{
	double d = (u[0] * v[1]) - (u[1] * v[0]);
	double s = 0;

	if (fabs(d) < SAME) {
		return 0;
	}
	s = (((b[0] - a[0]) * v[1]) - ((b[1] - a[1]) * v[0])) / d;
	x[0] = a[0] + (s * u[0]);
	x[1] = a[1] + (s * u[1]);
	return 1;
}

// Point b moved by d, along x and y alike to the steps of the layout
// (where d is at 45 degrees, it stays so), into x.
static void step_to(const double b[2], const double d[2], double x[2])
{
	double m = round(fabs(d[0]) * LAYOUT_UNITS) / LAYOUT_UNITS;
	double r = round(fabs(d[1]) * LAYOUT_UNITS) / LAYOUT_UNITS;

	if (fabs(fabs(d[0]) - fabs(d[1])) < PCB_SQUARE) {
		r = m;
	}
	x[0] = b[0] + copysign(m, d[0]);
	x[1] = b[1] + copysign(r, d[1]);
}

// Cuts corner k of the track of mt, which a cut in place does not fit
// (the run before it the stub out of a pad, say), with a run at 45
// degrees legs leg long from the corner on, the run after it moved out
// by leg along the run before it, the run after that taking up the
// move (back: the same the other way along the track).  The cut and
// the moved run must keep every rule (span_ok), the track no more than
// MITER_PUSH legs longer.  Returns whether it did.
static int push_cut(struct router *rt, struct miter *mt, size_t k, int back,
		    double leg)
{
	size_t n = mt->n;
	size_t kk = back ? n - 1 - k : k; // k seen from the end walked from
	double p[4][2], u[3][2], e[2], x[2], d[2], q[8];
	int ok = 0;

	if (kk < 1 || kk + 2 >= n) {
		return 0;
	}
	for (size_t i = 0; i < 4; i++) {
		size_t o = back ? n - 1 - (kk - 1 + i) : kk - 1 + i;

		p[i][0] = mt->p[2 * o];
		p[i][1] = mt->p[(2 * o) + 1];
	}
	for (size_t i = 0; i < 3; i++) {
		double l = hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]);

		if (l < SAME) {
			return 0;
		}
		u[i][0] = (p[i + 1][0] - p[i][0]) / l;
		u[i][1] = (p[i + 1][1] - p[i][1]) / l;
	}
	d[0] = leg * (u[0][0] + u[1][0]);
	d[1] = leg * (u[0][1] + u[1][1]);
	step_to(p[1], d, e);
	if (!meet(e, u[1], p[2], u[2], x)) {
		return 0;
	}
	d[0] = x[0] - p[2][0];
	d[1] = x[1] - p[2][1];
	step_to(p[2], d, x);
	if (((p[3][0] - x[0]) * u[2][0]) + ((p[3][1] - x[1]) * u[2][1]) <
		    SAME ||
	    ((x[0] - e[0]) * u[1][0]) + ((x[1] - e[1]) * u[1][1]) < SAME) {
		return 0;
	}
	for (size_t i = 0; i < 4; i++) {
		const double *r = i == 0 ? p[1] :
				  i == 1 ? e :
				  i == 2 ? x :
					   p[3];
		size_t o = back ? 3 - i : i;

		q[2 * o] = r[0];
		q[(2 * o) + 1] = r[1];
	}
	mt->slack = MITER_PUSH * leg;
	ok = back ? span_ok(rt, mt, k - 2, k, q, 4) :
		    span_ok(rt, mt, k, k + 2, q, 4);
	mt->slack = 0;
	return ok;
}

// Cuts each corner of track i at right angles left by miter_track, the
// last first, by moving a run out (push_cut): the legs the longest
// that fit up to
// MITER_LONG track widths and the room the run moved leaves (run_room,
// for the cut of its other corner too, which is left to miter_track),
// shrinking by MITER_SHRINK down to MITER_SHORT; returns the corners
// cut.
static size_t push_track(struct router *rt, const struct net_pads *np, size_t i,
			 int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t cut = 0;
	double hi = MITER_LONG * t->w;
	double lo = MITER_SHORT * t->w;

	if (t->n < 4) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	for (size_t k = mt.n - 2; k >= 1; k--) {
		int done = 0;

		if (!right_turn(mt.p, mt.n, k) ||
		    !point_free(rt, &mt, mt.p + (2 * k), 0)) {
			continue;
		}
		for (int back = 0; !done && back < 2; back++) {
			double room =
				run_room(mt.p, mt.n, k, back ? k - 1 : k + 1);

			for (double leg = fmin(hi, room);
			     !done && leg > lo - SAME;
			     leg = leg > lo ? fmax(lo, leg * MITER_SHRINK) :
					      0) {
				done = push_cut(rt, &mt, k, back, leg);
			}
			// The corner the moved run ends at is the next
			// one: it is cut in place, after (miter_track).
			if (done && back && k > 1) {
				k--;
			}
		}
		cut += (size_t)done;
	}
	if (cut) {
		free(t->xy);
		t->xy = pcb_alloc(2 * mt.n * sizeof *t->xy);
		memcpy(t->xy, mt.p, 2 * mt.n * sizeof *t->xy);
		t->n = mt.n;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return cut;
}

// Cuts anew each cut of a corner of track i (a run at 45 degrees between
// two at right angles) whose legs are not those concentric with the
// cut inside it (concentric_leg, to MITER_STEP widths), where that
// fits (span_ok);
// returns the cuts laid anew.
static size_t recut_track(struct router *rt, const struct net_pads *np,
			  size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t cut = 0;

	if (t->n < 4) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	for (size_t j = 1; j + 2 < mt.n; j++) {
		const double *a = mt.p + (2 * j);
		const double d[6] = { a[0] - a[-2], a[1] - a[-1], a[2] - a[0],
				      a[3] - a[1],  a[4] - a[2],  a[5] - a[3] };
		double l0 = hypot(d[0], d[1]);
		double l2 = hypot(d[4], d[5]);
		double leg = hypot(d[2], d[3]) / sqrt(2);
		double u[4], v[2], q[8], to = 0;

		if (l0 < SAME || l2 < SAME) {
			continue;
		}
		for (int e = 0; e < 2; e++) {
			u[e] = d[e] / l0;
			u[2 + e] = d[4 + e] / l2;
			v[e] = a[e] + (leg * u[e]);
		}
		if (fabs((u[0] * u[2]) + (u[1] * u[3])) > MITER_SQUARE ||
		    !pcb_square_run(d[0], d[1]) ||
		    fabs(d[2] - (leg * (u[0] + u[2]))) > PCB_SQUARE ||
		    fabs(d[3] - (leg * (u[1] + u[3]))) > PCB_SQUARE ||
		    !concentric_leg(rt, &mt, v, u, &to) ||
		    fabs(to - leg) < MITER_STEP * t->w ||
		    to < MITER_SHORT * t->w || to > fmin(l0, l2) + leg) {
			continue;
		}
		q[0] = a[-2];
		q[1] = a[-1];
		q[6] = a[4];
		q[7] = a[5];
		for (int e = 0; e < 2; e++) {
			q[2 + e] = v[e] - (round(u[e] * to * LAYOUT_UNITS) /
					   LAYOUT_UNITS);
			q[4 + e] = v[e] + (round(u[2 + e] * to * LAYOUT_UNITS) /
					   LAYOUT_UNITS);
		}
		mt.slack = fmax(0, (2 - sqrt(2)) * (leg - to));
		cut += (size_t)span_ok(rt, &mt, j - 1, j + 2, q, 4);
		mt.slack = 0;
	}
	if (cut) {
		free(t->xy);
		t->xy = pcb_alloc(2 * mt.n * sizeof *t->xy);
		memcpy(t->xy, mt.p, 2 * mt.n * sizeof *t->xy);
		t->n = mt.n;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return cut;
}

// Whether the copper of connection l may be tidied: the round's own
// (not a block's), legal and square, of no pair, neck or statement's
// track.
static int may_tidy(const struct router *rt, long l)
{
	int n = rt->b.link[l].net;
	int any = 0;

	if (n < 0 || ((size_t)l >= rt->ours && (size_t)l < rt->nkept) ||
	    in_pair(rt, n) || pcb_is_neck(&rt->b, l) ||
	    pcb_link_stated(&rt->b, l)) {
		return 0;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link != l) {
			continue;
		}
		if (!pcb_track_square(&rt->b, t, NULL)) {
			return 0;
		}
		any |= t->n > 2;
	}
	return any && pcb_link_legal(&rt->b, l, !alone(rt), NULL);
}

// The pads of each net of b, into np.
static void net_pads(const struct pcb *b, struct net_pads *np)
{
	np->pad = pcb_alloc((b->nnet + 1) * sizeof *np->pad);
	np->npad = pcb_alloc((b->nnet + 1) * sizeof *np->npad);
	memset(np->pad, 0, (b->nnet + 1) * sizeof *np->pad);
	memset(np->npad, 0, (b->nnet + 1) * sizeof *np->npad);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			int n = pcb_net_of(b, q, k);

			if (n < 0) {
				continue;
			}
			np->pad[n] = pcb_grow(np->pad[n], np->npad[n],
					      sizeof *np->pad[n]);
			np->pad[n][np->npad[n]++] = pcb_pad_piece(b, q, k);
		}
	}
}

// Frees the pads of each net of b (net_pads) in np.
static void free_net_pads(const struct pcb *b, struct net_pads *np)
{
	for (size_t n = 0; n < b->nnet; n++) {
		free(np->pad[n]);
	}
	free(np->pad);
	free(np->npad);
	np->pad = NULL;
	np->npad = NULL;
}

// Whether the tracks of connection l, tidied, turn sharp and run short
// no more often than as they were (was, in their order).
static int tidier(const struct router *rt, size_t l,
		  const struct pcb_track *was)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link != (long)l) {
			continue;
		}
		if (!no_worse(t->xy, t->n, was[k].xy, was[k].n)) {
			return 0;
		}
		k++;
	}
	return 1;
}

// Tidies the copper of connection l: in the first pass each track laid
// with the fewest runs that keep every rule (straighten_track) and
// without its jogs (unjog_track), its runs on other tracks of its net
// laid on their lines (snap_track), then each corner at right angles
// cut with a run at 45 degrees where it fits (miter_track), else by
// moving a run out (push_track), and the corners that leaves cut; in
// later passes each cut cut anew concentric with the one inside it
// (recut_track).  The connection is then held to every rule of its
// copper as a whole (pcb_link_legal) and to starve no pad of spokes
// (starves), and each track to no more sharp
// turns or short runs (no_worse), else laid back as it was.  Adds the
// runs taken off, the corners cut, those cut anew, the jogs gone and
// the runs laid on others to got.
static void tidy_link(struct router *rt, const struct net_pads *np, size_t l,
		      int pass, size_t got[5])
{
	struct guard g;
	struct pcb_track *was = NULL;
	size_t nwas = 0;
	size_t did[4] = { 0, 0, 0, 0 };

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];
		size_t pushed = 0;

		if (t.link != (long)l) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		was = pcb_grow(was, nwas, sizeof *was);
		was[nwas++] = t;
		if (pass) {
			did[1] += recut_track(rt, np, i, !alone(rt));
			continue;
		}
		did[0] += straighten_track(rt, np, i, !alone(rt));
		did[2] += unjog_track(rt, np, i, !alone(rt));
		did[3] += snap_track(rt, np, i, !alone(rt));
		did[1] += miter_track(rt, np, i, !alone(rt));
		pushed = push_track(rt, np, i, !alone(rt));
		if (pushed) {
			did[1] += pushed + miter_track(rt, np, i, !alone(rt));
		}
	}
	if ((did[0] || did[1] || did[2] || did[3]) &&
	    (!pcb_link_legal(&rt->b, (long)l, !alone(rt), NULL) ||
	     !tidier(rt, l, was) || starves(rt, (long)l, &g))) {
		size_t k = 0;

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			struct pcb_track *t = &rt->b.track_[i];

			if (t->link == (long)l) {
				free(t->xy);
				*t = was[k];
				was[k++].xy = NULL;
			}
		}
		pcb_index_stale(&rt->b);
		did[0] = did[1] = did[2] = did[3] = 0;
	}
	for (size_t k = 0; k < nwas; k++) {
		free(was[k].xy);
	}
	free(was);
	got[0] += did[0];
	got[pass ? 2 : 1] += did[1];
	got[3] += did[2];
	got[4] += did[3];
}

// The pad of net n on layer y whose center is point q, into *o;
// whether there is one.
static int pad_centered(const struct router *rt, const struct net_pads *np,
			int n, int y, const double *q, struct pcb_piece *o)
{
	for (size_t k = 0; n >= 0 && k < np->npad[n]; k++) {
		const struct pcb_piece *p = &np->pad[n][k];
		struct pcb_spot sp;

		pcb_spot(&rt->b, &rt->b.part[p->part], (size_t)p->pad, &sp);
		if ((sp.layer < 0 || sp.layer == y) &&
		    hypot(sp.x - q[0], sp.y - q[1]) < SAME) {
			*o = *p;
			return 1;
		}
	}
	return 0;
}

// Whether copper w wide (0 a point) at point q touches pad o.
static int touches_pad(const struct pcb_piece *o, const double *q, double w)
{
	struct pcb_seg qs = { { q[0], q[1] }, { q[0], q[1] } };
	struct pcb_piece qp = pcb_new_piece(o->net, o->layer, qs, w);

	return pcb_gap(&qp, o) < PCB_TOUCH;
}

// Where the ray from point p the way of run a to p first meets the
// line of a run of track t (but in pad o), into h; its length along
// the ray, or -1 if it meets none (h then NAN).
static double ray_meets(const double *a, const double *p,
			const struct pcb_track *t, const struct pcb_piece *o,
			double h[2])
{
	double dx = p[0] - a[0];
	double dy = p[1] - a[1];
	double l = hypot(dx, dy);
	double best = -1;

	h[0] = h[1] = NAN;
	if (l < SAME) {
		return -1;
	}
	dx /= l;
	dy /= l;
	for (size_t k = 1; k < t->n; k++) {
		const double *s = t->xy + (2 * k) - 2;
		double ex = s[2] - s[0];
		double ey = s[3] - s[1];
		double den = (dx * ey) - (dy * ex);
		double r = 0;
		double u = 0;
		double q[2];

		if (fabs(den) < SAME * hypot(ex, ey)) {
			continue;
		}
		r = (((s[0] - p[0]) * ey) - ((s[1] - p[1]) * ex)) / den;
		u = (((s[0] - p[0]) * dy) - ((s[1] - p[1]) * dx)) / den;
		q[0] = p[0] + (r * dx);
		q[1] = p[1] + (r * dy);
		if (r < -SAME || u < -SAME || u > 1 + SAME ||
		    touches_pad(o, q, t->w) || (best >= 0 && r >= best)) {
			continue;
		}
		best = fmax(r, 0);
		h[0] = q[0];
		h[1] = q[1];
	}
	return best;
}

// Lays track u, whose last point is the center of pad o, anew to end
// as a tee on track t (of its net, leaving o): through its points to
// one, then straight on the way of the run into it to meet a run of t
// out of o (ray_meets), the shortest so, shorter than it was; the
// points into xy (room for u's), their number, 0 if none.
static size_t tee_onto(const struct pcb_track *u, const struct pcb_track *t,
		       const struct pcb_piece *o, double *xy, double h[2])
{
	double len = 0;
	double best = FAR;
	size_t m = 0;

	for (size_t k = 1; k < u->n; k++) {
		len += hypot(u->xy[2 * k] - u->xy[(2 * k) - 2],
			     u->xy[(2 * k) + 1] - u->xy[(2 * k) - 1]);
	}
	for (size_t k = 1; k + 1 < u->n; k++) {
		const double *p = u->xy + (2 * k);
		double at[2];
		double r = ray_meets(p - 2, p, t, o, at);
		double l = 0;

		if (r < 0) {
			continue;
		}
		for (size_t j = 1; j <= k; j++) {
			l += hypot(u->xy[2 * j] - u->xy[(2 * j) - 2],
				   u->xy[(2 * j) + 1] - u->xy[(2 * j) - 1]);
		}
		l += r;
		if (l < len - SAME && l < best) {
			best = l;
			m = r < SAME ? k + 1 : k + 2;
			memcpy(xy, u->xy, 2 * (k + 1) * sizeof *xy);
			xy[(2 * m) - 2] = at[0];
			xy[(2 * m) - 1] = at[1];
			h[0] = at[0];
			h[1] = at[1];
		}
	}
	return m;
}

// The track of connection l other than track i whose end is point q,
// of a connection that may be tidied (may_tidy) and of no tee; its
// index, or -1.
static long other_end_at(const struct router *rt, size_t i, const double *q)
{
	const struct pcb_track *t = &rt->b.track_[i];

	for (size_t j = 0; j < rt->b.ntrack; j++) {
		const struct pcb_track *u = &rt->b.track_[j];

		if (j == i || u->net != t->net || u->layer != t->layer ||
		    u->link == t->link || u->link < 0 || u->n < 2 ||
		    rt->b.link[u->link].tee || !may_tidy(rt, u->link)) {
			continue;
		}
		if (hypot(u->xy[0] - q[0], u->xy[1] - q[1]) < SAME ||
		    hypot(u->xy[(2 * u->n) - 2] - q[0],
			  u->xy[(2 * u->n) - 1] - q[1]) < SAME) {
			return (long)j;
		}
	}
	return -1;
}

// Reverses the points of track t.
static void reverse_track(struct pcb_track *t)
{
	for (size_t k = 0; k < t->n / 2; k++) {
		size_t j = t->n - 1 - k;
		double x = t->xy[2 * k];
		double y = t->xy[(2 * k) + 1];

		t->xy[2 * k] = t->xy[2 * j];
		t->xy[(2 * k) + 1] = t->xy[(2 * j) + 1];
		t->xy[2 * j] = x;
		t->xy[(2 * j) + 1] = y;
	}
}

// Whether the tracks a and c (as they were wa and wc) keep every rule
// of their connections' copper, square, starving no pad of spokes and
// turning sharp and running short no more often (no_worse).
static int shared_ok(struct router *rt, const struct pcb_track *a,
		     const struct pcb_track *wa, const struct pcb_track *c,
		     const struct pcb_track *wc)
{
	struct guard g;

	return pcb_track_square(&rt->b, a, NULL) &&
	       pcb_track_square(&rt->b, c, NULL) &&
	       no_worse(a->xy, a->n, wa->xy, wa->n) &&
	       no_worse(c->xy, c->n, wc->xy, wc->n) &&
	       pcb_link_legal(&rt->b, a->link, !alone(rt), NULL) &&
	       pcb_link_legal(&rt->b, c->link, !alone(rt), NULL) &&
	       !starves(rt, a->link, &g) && !starves(rt, c->link, &g);
}

// Of track i, ending at the center of a pad and leaving it by a leg in
// it, and another track of its net ending there too (other_end_at):
// each alone may not leave the pad on its line, as either moved would
// come too near the other there (a sliver).  So the two are laid
// together: track i with the fewest runs (straighten_track) as if the
// other were not there, then the other anew as a tee on it (tee_onto),
// its connection named as a tee is, by the first pad of track i's.
// Returns whether it did.
static int straighten_shared(struct router *rt, const struct net_pads *np,
			     size_t i)
{
	struct pcb_track *t = &rt->b.track_[i];

	for (int e = 0; t->n >= 3 && e < 2; e++) {
		const double *q = t->xy + (e ? (2 * t->n) - 2 : 0);
		const double *nx = t->xy + (e ? (2 * t->n) - 4 : 2);
		struct pcb_piece o;
		struct pcb_track wa = *t;
		struct pcb_track wc;
		struct pcb_track *c = NULL;
		struct pcb_link *lc = NULL;
		double h[2] = { 0, 0 };
		double *xy = NULL;
		size_t m = 0;
		long j = 0;
		char *pk = NULL;

		if (!pad_centered(rt, np, t->net, t->layer, q, &o) ||
		    !touches_pad(&o, nx, 0) ||
		    (j = other_end_at(rt, i, q)) < 0) {
			continue;
		}
		c = &rt->b.track_[j];
		wc = *c;
		wa.xy = pcb_alloc(2 * t->n * sizeof *wa.xy);
		memcpy(wa.xy, t->xy, 2 * t->n * sizeof *wa.xy);
		wc.xy = pcb_alloc(2 * c->n * sizeof *wc.xy);
		memcpy(wc.xy, c->xy, 2 * c->n * sizeof *wc.xy);
		c->n = 0;
		pcb_index_stale(&rt->b);
		(void)straighten_track(rt, np, i, !alone(rt));
		t = &rt->b.track_[i];
		c = &rt->b.track_[j];
		c->n = wc.n;
		q = t->xy + (e ? (2 * t->n) - 2 : 0);
		nx = t->xy + (e ? (2 * t->n) - 4 : 2);
		if (hypot(c->xy[0] - q[0], c->xy[1] - q[1]) < SAME) {
			reverse_track(c);
		}
		xy = pcb_alloc(2 * c->n * sizeof *xy);
		if (!touches_pad(&o, nx, 0) &&
		    (m = tee_onto(c, t, &o, xy, h)) > 1) {
			free(c->xy);
			c->xy = xy;
			c->n = m;
			xy = NULL;
		}
		pcb_index_stale(&rt->b);
		lc = &rt->b.link[c->link];
		pk = pcb_pad_key(&rt->b, (size_t)o.part, (size_t)o.pad);
		if (m > 1 && shared_ok(rt, t, &wa, c, &wc)) {
			if (!strcmp(lc->a, pk)) {
				free(lc->a);
				lc->a = lc->b;
				lc->b = NULL;
			}
			free(lc->b);
			lc->b = pcb_strdup(rt->b.link[t->link].a);
			lc->tee = 1;
			lc->at = (struct pcb_pt){ h[0], h[1] };
			free(pk);
			free(xy);
			free(wa.xy);
			free(wc.xy);
			return 1;
		}
		free(pk);
		free(xy);
		free(t->xy);
		*t = wa;
		free(c->xy);
		*c = wc;
		pcb_index_stale(&rt->b);
	}
	return 0;
}

void tidy(struct router *rt)
{
	struct net_pads np;
	size_t got[5] = { 0, 0, 0, 0, 0 };
	size_t recut = 1;

	net_pads(&rt->b, &np);
	for (int pass = 0; pass <= MITER_PASSES && recut; pass++) {
		size_t had = got[2];

		for (size_t l = 0; l < rt->b.nlink; l++) {
			if ((double)rt->steps > TIDY_SHARE * ROUND_STEPS) {
				break;
			}
			if (may_tidy(rt, (long)l)) {
				for (size_t i = 0; !pass && i < rt->b.ntrack;
				     i++) {
					if (rt->b.track_[i].link == (long)l) {
						got[0] += (size_t)
							straighten_shared(
								rt, &np, i);
					}
				}
				tidy_link(rt, &np, l, pass, got);
				rt->steps += TIDY_STEPS;
			}
		}
		recut = pass ? got[2] - had : 1;
	}
	free_net_pads(&rt->b, &np);
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: %zu runs taken off tracks, %zu jogs, %zu "
			      "runs laid on their net's tracks, %zu corners "
			      "cut at 45 degrees, %zu cut anew concentric\n",
			      rt->b.file, got[0], got[3], got[4], got[1],
			      got[2]);
	}
}

// Whether a track of connection l, of no statement or neck, turns
// sharp (pcb_sharp_turn).
static int turns_sharp(const struct router *rt, long l)
{
	if (pcb_link_stated(&rt->b, l) || pcb_is_neck(&rt->b, l)) {
		return 0;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t k = 1; t->link == l && k + 1 < t->n; k++) {
			if (pcb_sharp_turn(t->xy, k)) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether connection l joins two pads that face each other across a
// gap (pcb_bridge) by a track of its own that is not that bridge, and
// the bridge would keep every rule of copper.
static int bridges(const struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];
	const struct pcb_track *one = NULL;
	struct pcb_spot s[2];
	size_t pad[2] = { 0, 0 };
	long q[2] = { -1, -1 };

	if (k->tee || pcb_link_stated(&rt->b, l) || pcb_is_neck(&rt->b, l) ||
	    in_pair(rt, k->net)) {
		return 0;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l) {
			if (one) {
				return 0;
			}
			one = &rt->b.track_[i];
		}
	}
	q[0] = part_of_key(rt, k->net, k->a, &pad[0]);
	q[1] = part_of_key(rt, k->net, k->b, &pad[1]);
	if (!one || q[0] < 0 || q[1] < 0 || pcb_bridge(&rt->b, one)) {
		return 0;
	}
	pcb_spot(&rt->b, &rt->b.part[q[0]], pad[0], &s[0]);
	pcb_spot(&rt->b, &rt->b.part[q[1]], pad[1], &s[1]);
	double xy[4] = { s[0].x, s[0].y, s[1].x, s[1].y };
	struct pcb_track t = { k->net, one->layer, one->link, k->w, xy, 2 };
	struct pcb_piece p = pcb_seg_piece(&rt->b, &t, 1);

	return pcb_bridge(&rt->b, &t) &&
	       pcb_piece_legal(&rt->b, &p, !alone(rt), NULL);
}

int keep_legal(struct router *rt)
{
	int changed = 0;

	// The round's own copper first (before ours): one that comes on a
	// block's copper goes, not the block's; a block's that comes on
	// the round's parts goes.
	for (size_t l = 0; l < rt->nkept && !spent(rt); l++) {
		int n = rt->b.link[l].net;
		struct pcb_breach br;

		memset(&br, 0, sizeof br);
		if (rt->kept[l] && n >= 0 && l < rt->ours) {
			square_neck(rt, (long)l);
		}
		// A tee of a plane's net wider than the neck of the pad whose
		// copper it ends on, a small part's that must heat alike, goes
		// too.
		int hot = n >= 0 && rt->b.link[l].tee &&
			  rt->b.net[n].plane >= 0 &&
			  !heats_alike(rt, n, rt->b.link[l].b, rt->b.link[l].w);

		if (rt->kept[l] && n >= 0 &&
		    (hot ||
		     (!pcb_link_legal(&rt->b, (long)l, !alone(rt), &br) &&
		      !(l >= rt->ours && (block_on_block(rt, l, &br) ||
					  block_on_foreign(rt, l, &br)))))) {
			if (!hot && !(l < rt->ours && rt->b.link[l].tee) &&
			    pcb_link_fits(&rt->b, (long)l, !alone(rt), NULL)) {
				// Not square alone: it stays for now
				// (reshape; a tee of the round's own,
				// which reshape does not lay, is made
				// anew).
				rt->square[l] = 1;
				continue;
			}
			rt->kept[l] = 0;
			if (hot) {
				drop_hot_why(rt, l);
			} else {
				drop_why(rt, l, &br);
			}
			rip(rt, n, (long)l);
			// Its net stays, for the fork, pair and tee kept with it.
			rt->b.link[l].net = n;
			changed = 1;
		} else if (rt->kept[l] && n >= 0 && l < rt->ours &&
			   (turns_sharp(rt, (long)l) || bridges(rt, (long)l))) {
			// Legal, but laid before tidying kept from sharp
			// turns, or before bridges: laid anew (reshape).
			rt->square[l] = 1;
		}
	}
	return changed;
}
