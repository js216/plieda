// SPDX-License-Identifier: GPL-3.0-only
// routeconn.c -- A connection laid, in sections, to a pad or copper
// Copyright (c) 2026 Jakob Kastelic

#include "pcbroute.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The pin of a pad's key, its place among the pads of the pin cut off
// (j.2/1 is pin j.2), into buf of n.
static const char *key_pin(const char *key, char *buf, size_t n)
{
	const char *slash = strchr(key, '/');

	(void)snprintf(buf, n, "%.*s",
		       (int)(slash ? (size_t)(slash - key) : strlen(key)), key);
	return buf;
}

void tell_illegal(struct router *rt, const struct conn *cn, const char *ka,
		  const char *kb, const struct pcb_breach *br)
{
	char text[STUCK_LEN / 2];
	char pa[STUCK_LEN / 8];
	char pb[STUCK_LEN / 8];
	char fix[STUCK_LEN / 2] = "move the part or what is in the way";
	double w = floor((cn->w - (2 * (br->limit - br->d))) * 1000) / 1000;

	pcb_breach_text(br, text, sizeof text);
	if ((!strcmp(br->rule, "clearance") || !strcmp(br->rule, "edge")) &&
	    w > 0) {
		(void)snprintf(fix, sizeof fix,
			       "width %s %s %.3f, or move the part or what is "
			       "in the way",
			       key_pin(ka, pa, sizeof pa),
			       key_pin(kb, pb, sizeof pb), w);
	}
	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "the copper from %s to %s on %s, %.3f wide, is not "
		       "laid: it %.1500s; try: %.1500s",
		       ka, kb, rt->b.layer[cn->layer].name, cn->w, text, fix);
	rt->stuck_cell = 0;
}

// Adds the track of corners all of the connection cn named by the pads
// of keys ka and kb, and the connection, if its copper is legal
// (pcb_link_legal, as pcbcheck(1) holds it); returns it, or -1, and the
// fault in stuck, if it is not.
// Takes off each segment of a connection's track, of this round, that
// lies on a zone of its net as laid (pcb_track_zoned): the zone joins
// the copper on either side of it, which ends in the zone, so the
// segment would double it; the rest of the track stays, in pieces.
// Whether track t is of this round's copper: a block's is as its
// section has it.
static int ours_track(const struct router *rt, const struct pcb_track *t)
{
	return t->link >= 0 &&
	       ((size_t)t->link < rt->ours || (size_t)t->link >= rt->nkept);
}

void unzone(struct router *rt)
{
	char *need = pcb_alloc(rt->b.nregion + 1);
	struct pcb_area *a = NULL;
	size_t k = 0;
	int any = 0;

	// Only the areas a track of the round could lie on are laid
	// (pcb_track_zoned looks at no other): none, often.
	memset(need, 0, rt->b.nregion + 1);
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t l = 0; ours_track(rt, t) && l < rt->b.nregion;
		     l++) {
			const struct pcb_region *r = &rt->b.region[l];

			need[l] |= (char)(r->area && r->net == t->net &&
					  r->layer == t->layer);
			any |= need[l];
		}
	}
	a = any ? pcb_areas_of(&rt->b, 0, need) : NULL;
	free(need);
	for (size_t i = 0; a && i < rt->b.ntrack; i++) {
		struct pcb_track *t = &rt->b.track_[i];
		struct pcb_track rest = *t;
		size_t j = 0;

		if (!ours_track(rt, t) || !pcb_track_zoned(&rt->b, a, t, &j)) {
			continue;
		}
		// Segment j goes: the points after it make a track of their
		// own, looked at in its turn.
		rest.n = t->n - j;
		rest.xy = pcb_alloc(2 * rest.n * sizeof *rest.xy);
		memcpy(rest.xy, t->xy + (2 * j), 2 * rest.n * sizeof *rest.xy);
		t->n = j;
		rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
					sizeof *rt->b.track_);
		rt->b.track_[rt->b.ntrack++] = rest;
		i--;
	}
	// The pieces of fewer than two points go.
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].n < 2) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	pcb_index_stale(&rt->b);
	pcb_free_areas(&rt->b, a);
}

// Whether track t of connection l starves pad g->k of part g->q of
// spokes to region g->r (starves).
static int starves_pad(struct router *rt, long l, const struct pcb_track *t,
		       const struct guard *g)
{
	struct pcb *b = &rt->b;
	const struct pcb_region *r = &b->region[g->r];
	double box[4];
	double m = (t->w / 2) + b->clearance;
	int near = 0;
	int all = 0;
	int was = 0;

	if (!pcb_spoked(b, r, g->q, g->k)) {
		return 0;
	}
	relief_box(b, g->q, g->k, box);
	for (size_t j = 1; !near && j < t->n; j++) {
		const double *a = t->xy + (2 * j) - 2;

		near = fmin(a[0], a[2]) - m < box[2] &&
		       fmax(a[0], a[2]) + m > box[0] &&
		       fmin(a[1], a[3]) - m < box[3] &&
		       fmax(a[1], a[3]) + m > box[1];
	}
	if (!near ||
	    pcb_spokes_joined(b, r, NULL, g->q, g->k, &all) >= b->spokes ||
	    all < 0) {
		return 0;
	}
	// The copper of l on no layer: as it was without it.
	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == l) {
			b->track_[i].layer += (int)b->nlayer;
		}
	}
	was = pcb_spokes_joined(b, r, NULL, g->q, g->k, &all);
	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == l) {
			b->track_[i].layer -= (int)b->nlayer;
		}
	}
	return was >= b->spokes;
}

int starves(struct router *rt, long l, struct guard *g)
{
	struct pcb *b = &rt->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t ri = 0; t->link == l && ri < b->nregion; ri++) {
			const struct pcb_region *r = &b->region[ri];

			if (r->open || r->net < 0 || r->net == t->net ||
			    r->layer != t->layer) {
				continue;
			}
			for (size_t q = 0; q < b->npart; q++) {
				const struct pcb_part *p = &b->part[q];

				for (size_t k = 0;
				     p->placed && p->fp && k < p->fp->npad;
				     k++) {
					*g = (struct guard){ q, k, ri };
					if (starves_pad(rt, l, t, g)) {
						return 1;
					}
				}
			}
		}
	}
	return 0;
}

// Tells in stuck that the copper of the connection cn from the pad of
// key ka to that of kb starves pad g of spokes (starves), so it is not
// laid.
static void tell_starved(struct router *rt, const struct conn *cn,
			 const char *ka, const char *kb, const struct guard *g)
{
	const struct pcb_part *p = &rt->b.part[g->q];

	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "the copper from %s to %s on %s, %.3f wide, is not "
		       "laid: it starves the thermal of pad %s.%s (%s) to %s "
		       "of spokes, fewer than rule spokes %d; try: move the "
		       "part or what is in the way",
		       ka, kb, rt->b.layer[cn->layer].name, cn->w, p->name,
		       p->fp->pad[g->k].name, pcb_ref(p), rt->b.region[g->r].by,
		       rt->b.spokes);
	rt->stuck_cell = 0;
}

// Guards pad g (struct router: guard), if it is not yet, and marks the
// connection to be searched again.
static void guard(struct router *rt, const struct guard *g)
{
	for (size_t i = 0; i < rt->nguard; i++) {
		if (rt->guard[i].q == g->q && rt->guard[i].k == g->k &&
		    rt->guard[i].r == g->r) {
			return;
		}
	}
	rt->guard = pcb_grow(rt->guard, rt->nguard, sizeof *rt->guard);
	rt->guard[rt->nguard++] = *g;
	rt->guarded = 1;
}

int add_link_track(struct router *rt, const struct conn *cn, const char *ka,
		   const char *kb, struct path all)
{
	struct guard g;
	int l = pcb_add_link(&rt->b, cn->net, ka, kb, cn->w);
	struct pcb_track t;
	struct pcb_breach br;

	t.net = cn->net;
	t.layer = cn->layer;
	t.link = l;
	t.w = cn->w;
	t.n = all.n;
	t.xy = all.xy;
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
	if (!pcb_link_legal(&rt->b, l, !alone(rt), &br)) {
		tell_illegal(rt, cn, ka, kb, &br);
		rip(rt, cn->net, l);
		return -1;
	}
	if (starves(rt, l, &g)) {
		tell_starved(rt, cn, ka, kb, &g);
		rip(rt, cn->net, l);
		guard(rt, &g);
		return -1;
	}
	return l;
}

// How far p is from q along x or y, the farther.
static double apart(const double p[2], const double q[2])
{
	return fmax(fabs(p[0] - q[0]), fabs(p[1] - q[1]));
}

// Whether q lies within w of the copper sn's last section ends on: pad
// s1, or the pads, vias and runs of its aims.
static int near_end(const struct sections *sn, const double q[2], double w)
{
	const struct aims *am = sn->aims;

	if (sn->s1 && inside_spot(sn->s1, q[0], q[1], w)) {
		return 1;
	}
	for (size_t k = 0; am && k < am->n; k++) {
		const struct aim *a = &am->a[k];
		struct pcb_seg st[2] = { a->g,
					 { { q[0], q[1] }, { q[0], q[1] } } };

		if (a->kind == AIM_SEG ? pcb_seg_seg(st) <= w :
					 inside_spot(&a->s, q[0], q[1], w)) {
			return 1;
		}
	}
	return 0;
}

// The joints of the way round of sn, of the corners p of its search,
// from pb to pa, in cells of the coarse grid: each corner, and the cells
// along a run that keep two joints no more than SPAN cells apart, but
// none within MARGIN cells of an end, which a section reaches.  The
// first within a track's width w of the copper the way ends on (near_end)
// ends them, where the last section from the joint before fits: it goes
// on to that copper, not round it to a joint on it and back.
static void joints(const struct router *rt, struct sections *sn, struct path p,
		   double w)
{
	const double *last = sn->pa;
	size_t nj = 0;

	sn->joint = pcb_alloc(2 * sizeof *sn->joint);
	for (size_t c = p.n - 1; c > 0; c--) {
		const double *a = &p.xy[2 * c];
		const double *b = &p.xy[(2 * c) - 2];
		int n = (int)lround(apart(a, b) / rt->cell);

		for (int s = 1; s <= n; s++) {
			const double q[2] = { a[0] + ((b[0] - a[0]) * s / n),
					      a[1] + ((b[1] - a[1]) * s / n) };

			if ((s < n && apart(q, last) < SPAN * CELL) ||
			    apart(q, sn->pa) <= MARGIN * CELL ||
			    apart(q, sn->pb) <= MARGIN * CELL ||
			    (c == 1 && s == n)) {
				continue;
			}
			if (near_end(sn, q, w) &&
			    apart(last, sn->pb) < SPAN * CELL) {
				sn->k = (int)nj + 1;
				return;
			}
			sn->joint = pcb_grow(sn->joint, (2 * nj) + 1,
					     sizeof *sn->joint);
			memcpy(sn->joint + (2 * nj), q, sizeof q);
			last = sn->joint + (2 * nj++);
		}
	}
	sn->k = (int)nj + 1;
}

// The cells of the way round of ends far apart along x or y, in a
// window of room times that: as coarse as makes it fit, in mm.
static double coarse_cell(double far, double room)
{
	return ceil(far * room / ((WIN - 1) * CELL)) * CELL;
}

// The way of the connection cn of sn, too long for one window, round
// whatever lies between its ends: one window laid over both, with room
// round them, its cells as coarse as makes it fit, searched from pa to
// pb as any window is.  A cell need only be clear itself, as a cell of
// the grid is: the sections find the way from one to the next, and
// fail where a wall thinner than the cells let the search through.
// A gap is seen only where the center of a cell falls in it: one with
// less room to spare than a cell is found by chance, and the way goes
// round it or is none (the fault says so, told_way).
// With no way in that window (a cutout to go round the far way, as a
// pass statement asks) it is looked for in the window laid as far up,
// down, left and right of there as keeps both ends MARGIN cells in it,
// then in one of 2 and of 4 times the room.  The points of the way
// found are the joints of sn; returns 0 if there is none.
static int way_round(struct router *rt, const struct conn *cn,
		     struct sections *sn)
{
	static const signed char lay[WINDOWS][2] = {
		{ 0, 0 }, { 0, 1 }, { 0, -1 }, { -1, 0 }, { 1, 0 }
	};
	struct pcb_pt grid = { sn->pa[0], sn->pa[1] };
	struct path p = { NULL, 0 };
	int ca = 0;
	int goal = -1;

	for (int k = 0; goal < 0 && k < WINDOWS; k++) {
		double far = apart(sn->pa, sn->pb);
		double room = k < LAYS ? ROOM : ROOM * 2 * (k - LAYS + 1);
		double slack = NAN;
		struct pcb_pt mid;

		rt->cell = coarse_cell(far, room);
		slack = (((WIN / 2) - MARGIN) * rt->cell) - (far / 2);
		mid.x = ((sn->pa[0] + sn->pb[0]) / 2) + (lay[k][0] * slack);
		mid.y = ((sn->pa[1] + sn->pb[1]) / 2) + (lay[k][1] * slack);
		window(rt, cn, mid, grid);
		new_search(rt);
		ca = cell_at(rt, sn->pa);
		int cb = cell_at(rt, sn->pb);

		rt->ga[ca] = rt->gb[cb] = 1;
		rt->tb[0] = rt->tb[2] = cb % WIN;
		rt->tb[1] = rt->tb[3] = cb / WIN;
		goal = search_to(rt, &ca);
	}
	sn->joint = NULL;
	if (goal < 0) {
		sn->near[0] = cx(rt, ca % WIN);
		sn->near[1] = cy(rt, ca / WIN);
	} else {
		trace(rt, goal, &p);
		joints(rt, sn, p, cn->w);
		free(p.xy);
	}
	rt->cell = CELL;
	return goal >= 0;
}

// The joints of the straight way of the connection cn of sn: as few
// sections as keep each within the window, their joints points of the
// straight line from pa to pb on the grid, each slid across the line
// off copper if need be (midpoint); returns 0 if one finds no clear
// place.
static int straight_way(struct router *rt, const struct conn *cn,
			struct sections *sn)
{
	double dx = sn->pb[0] - sn->pa[0];
	double dy = sn->pb[1] - sn->pa[1];
	double len = hypot(dx, dy);
	const double u[2] = { len > 0 ? -dy / len : 0, len > 0 ? dx / len : 1 };

	sn->k = (int)ceil(apart(sn->pa, sn->pb) / (SPAN * CELL));
	sn->k = sn->k < 1 ? 1 : sn->k;
	sn->joint = pcb_alloc((size_t)(2 * sn->k) * sizeof *sn->joint);
	rt->ox = fmod(sn->pa[0], CELL);
	rt->oy = fmod(sn->pa[1], CELL);
	for (int i = 1; i < sn->k; i++) {
		const double p[2] = { sn->pa[0] + (dx * i / sn->k),
				      sn->pa[1] + (dy * i / sn->k) };

		if (!midpoint(rt, cn, p, u, sn->joint + (2 * i) - 2)) {
			memcpy(sn->near, p, sizeof p);
			return 0;
		}
	}
	return 1;
}

const char *in_way(const struct router *rt, const struct conn *cn,
		   const double p[2])
{
	const char *who = NULL;

	for (int k = 0; k < WHO_STEPS; k++) {
		struct disk_on d = { p[0], p[1], (cn->w / 2) + (k * CELL),
				     cn->layer, cn->net };

		if (!free_at(rt, &d, &who)) {
			return who;
		}
	}
	return "nothing near";
}

// The part that who, what is in the way, names (its label, NAME
// (REF)), or "THING" if it names none.
static const char *way_part(const struct router *rt, const char *who)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const char *n = rt->b.part[q].name;
		size_t len = strlen(n);

		if (!strncmp(who, n, len) && !strncmp(who + len, " (", 2)) {
			return n;
		}
	}
	return "THING";
}

// Whether net n has copper this round laid, not kept.
static int laid_here(const struct router *rt, int n)
{
	for (size_t l = rt->nkept; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// The block statement whose round laid copper of net n kept here, or
// -1.
static long laid_by_block(const struct router *rt, int n)
{
	for (size_t l = rt->ours; n >= 0 && l < rt->nkept; l++) {
		if (rt->b.link[l].net == n && rt->owner[l - rt->ours] >= 0) {
			return rt->owner[l - rt->ours];
		}
	}
	return -1;
}

// Tells in stuck where the connection cn from pad a to pad b (to, the
// words between them) found no way: the point near, what is in the way
// there, and the answers, the plainest first: move what is in the way
// or its part; pass, to take the other side of it; last, if the board
// has another signal layer, the statement that moves the connection
// there, at the price of two vias.
static void tell_stuck(struct router *rt, const struct conn *cn,
		       const struct pcb_end *a, const struct pcb_end *b,
		       const char *to, const double near[2])
{
	const struct pcb_part *pa = &rt->b.part[a->part];
	const struct pcb_part *pb = &rt->b.part[b->part];
	const char *who = in_way(rt, cn, near);
	char what[STUCK_LEN / 4];
	char on[STUCK_LEN / 2] = "";
	size_t len = 0;
	int layers = 0;

	// who may be the label of a part, kept in a buffer of its own.
	(void)snprintf(what, sizeof what, "%s", who);
	if (net_of_name(rt, what) >= 0 && net_of_name(rt, what) != cn->net) {
		// A track of another net: hop crosses it.
		char pin_a[PAD_LABEL_LEN];

		if (rt->b.net[cn->net].nend == 2) {
			(void)snprintf(pin_a, sizeof pin_a, "%s",
				       rt->b.net[cn->net].name);
		} else {
			(void)snprintf(pin_a, sizeof pin_a, "%s.%s %s.%s",
				       pa->name, pa->fp->pad[a->pad].name,
				       pb->name, pb->fp->pad[b->pad].name);
		}
		len = (size_t)snprintf(on, sizeof on,
				       "; or hop %s under %s crosses its track "
				       "by a via each side of it",
				       pin_a, what);
		if (laid_here(rt, net_of_name(rt, what))) {
			// Laid before it in this round: the order walls it.
			len += (size_t)snprintf(
				on + len, sizeof on - len,
				"; %s, laid before %s in this round, walls "
				"it in: statements lay their tracks first, in "
				"source order, so a path of %s before any of "
				"%s lays it first",
				what, rt->b.net[cn->net].name,
				rt->b.net[cn->net].name, what);
		} else if (laid_by_block(rt, net_of_name(rt, what)) >= 0) {
			long g = laid_by_block(rt, net_of_name(rt, what));

			len += (size_t)snprintf(
				on + len, sizeof on - len,
				"; %s, laid by the round of block %s before "
				"this round, walls it in: a path of %s between "
				"pins of that block lays it in that round, in "
				"source order with its statements",
				what, rt->b.stmt[g].w[1],
				rt->b.net[cn->net].name);
		}
	}
	for (size_t l = 0; l < rt->b.nlayer && len + 1 < sizeof on; l++) {
		if (rt->b.layer[l].kind == LAYER_SIGNAL &&
		    (int)l != cn->layer) {
			len += (size_t)snprintf(on + len, sizeof on - len,
						"%s%s",
						layers++ ? "|" : "; last, on ",
						rt->b.layer[l].name);
		}
	}
	if (layers && len + 1 < sizeof on) {
		(void)snprintf(on + len, sizeof on - len,
			       " %s.%s %s.%s moves the connection to that "
			       "layer at the price of a via at each end: use "
			       "it for a crossing that cannot be undone on "
			       "this layer",
			       pa->name, pa->fp->pad[a->pad].name, pb->name,
			       pb->fp->pad[b->pad].name);
	}
	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "no way from %s %s %s on %s, stuck at %.3f %.3f; in "
		       "the way: %s; "
		       "move it or its part to open the way, or pass %s WAY "
		       "of %s takes the other side of it%s",
		       pad_label(rt, a), to, pad_label(rt, b),
		       rt->b.layer[cn->layer].name, near[0], near[1], what,
		       rt->b.net[cn->net].name, way_part(rt, what), on);
}

int run_sections(struct router *rt, const struct conn *cn, struct sections *sn)
{
	double far = apart(sn->pa, sn->pb);

	for (int line = 0; line < 2; line++) {
		int ok = line ? straight_way(rt, cn, sn) :
				far > SPAN * CELL && way_round(rt, cn, sn);

		sn->all.n = 0;
		for (int i = 0; ok && i < sn->k; i++) {
			ok = add_section(rt, cn, sn, i);
		}
		free(sn->joint);
		sn->joint = NULL;
		if (ok) {
			return 1;
		}
	}
	rt->stuck_cell = far > SPAN * CELL ? coarse_cell(far, ROOM) : 0;
	return 0;
}

// Turns the corners of p round.
static void turn_round(struct path *p)
{
	for (size_t i = 0; i < p->n / 2; i++) {
		for (size_t k = 0; k < 2; k++) {
			double t = p->xy[(2 * i) + k];

			p->xy[(2 * i) + k] = p->xy[(2 * (p->n - 1 - i)) + k];
			p->xy[(2 * (p->n - 1 - i)) + k] = t;
		}
	}
}

// Routes sn, of the connection cn, as run_sections; of two pads (both),
// from the narrower, so the grid is laid through the center of the pad
// with the least room to enter square, and with no way so, from the
// other; the corners go from pa to pb all the same.
static int pad_sections(struct router *rt, const struct conn *cn,
			struct sections *sn, int both)
{
	struct sections rv = *sn;
	int back = both && sn->s0 && sn->s1 &&
		   fmin(sn->s1->w, sn->s1->h) < fmin(sn->s0->w, sn->s0->h);

	memcpy(rv.pa, sn->pb, sizeof rv.pa);
	memcpy(rv.pb, sn->pa, sizeof rv.pb);
	rv.s0 = sn->s1;
	rv.s1 = sn->s0;
	for (int k = 0; k < (both ? 2 : 1); k++, back = !back) {
		struct sections *u = back ? &rv : sn;

		u->all.xy = NULL;
		u->all.n = 0;
		if (run_sections(rt, cn, u)) {
			if (back) {
				turn_round(&rv.all);
				sn->all = rv.all;
				sn->k = rv.k;
			}
			return 1;
		}
		memcpy(sn->near, u->near, sizeof sn->near);
		free(u->all.xy);
		u->all.xy = NULL;
	}
	sn->all.xy = NULL;
	return 0;
}

int unmade(struct router *rt, size_t first)
{
	for (size_t l = first; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net >= 0) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	return 0;
}

// Of pads a and c, the one that is the pin a decoupling capacitor at
// the other decouples (pcb_decap): 1 c, 2 a; 0 if neither.
static int decap_pin(const struct router *rt, const struct pcb_end *a,
		     const struct pcb_end *c)
{
	for (int k = 0; k < 2; k++) {
		const struct pcb_end *p = k ? c : a;
		const struct pcb_end *o = k ? a : c;
		struct pcb_decap dc;

		if (pcb_decap_any(&rt->b, p->part, &dc) && dc.pad == p->pad &&
		    dc.pin.part == o->part && dc.pin.pad == o->pad) {
			return k ? 2 : 1;
		}
	}
	return 0;
}

// The most copper a decoupling capacitor's pad a may have to its pin c,
// or c to a: L of a statement decap naming the two, else rule decap
// (pcb(5)).
static double decap_room(const struct router *rt, const struct pcb_end *a,
			 const struct pcb_end *c)
{
	for (size_t i = 0; i < rt->b.nown; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end e[2];
		char *end = NULL;
		double l = 0;

		if (st->n != 4 || strcmp(st->w[0], "decap") != 0 ||
		    !pcb_pin(&rt->b, st->w[1], &e[0]) ||
		    !pcb_pin(&rt->b, st->w[2], &e[1])) {
			continue;
		}
		l = strtod(st->w[3], &end);
		for (int k = 0; *end == '\0' && l > 0 && k < 2; k++) {
			const struct pcb_end *x = k ? c : a;
			const struct pcb_end *y = k ? a : c;

			if (e[0].part == x->part && e[0].pad == x->pad &&
			    e[1].part == y->part && e[1].pad == y->pad) {
				return l;
			}
		}
	}
	return rt->b.decap;
}

// The join from point p of pad s to point q, w wide, square out of s
// along its axis ax (1 x, 2 y) for its stub and on (pcb_stub), then one
// run at 45 degrees to q, into xy; returns 0 if there is none such.
static int bend_path(const struct pcb_spot *s, const double p[2],
		     const double q[2], double w, int ax, double xy[6])
{
	double dx = q[0] - p[0];
	double dy = q[1] - p[1];
	double ux = ax == 1 ? (dx < 0 ? -1 : 1) : 0;
	double uy = ax == 2 ? (dy < 0 ? -1 : 1) : 0;
	double run = ((dx * ux) + (dy * uy)) - fabs(ax == 1 ? dy : dx);

	if (fabs(ax == 1 ? dy : dx) < PCB_SQUARE ||
	    run < pcb_stub(s, p, ux, uy, w) - PCB_SQUARE) {
		return 0;
	}
	xy[0] = p[0];
	xy[1] = p[1];
	xy[2] = p[0] + (run * ux);
	xy[3] = p[1] + (run * uy);
	xy[4] = q[0];
	xy[5] = q[1];
	return 1;
}

// Where no square join of a decoupling capacitor to its pin fits (the
// capacitor at a pin of a fine pitch, in front of others): the join of
// pads a and b of cn, spots sp, at the points of sn: of centers in line
// along x or y, one straight run; else square out of the pin, or else
// of the capacitor's pad, and one run at 45 degrees into the other
// (pcb_decap_bend), as the first of those that is legal;
// returns its connection, or -1.
static int decap_bend(struct router *rt, const struct conn *cn,
		      const struct pcb_end *a, const struct pcb_end *b,
		      const struct pcb_spot sp[2], const struct sections *sn,
		      const char *ka, const char *kb)
{
	int pin = decap_pin(rt, a, b);

	// The two centers in line along x or y: one straight run.
	if (pin && (fabs(sp[0].x - sp[1].x) < PCB_SLACK ||
		    fabs(sp[0].y - sp[1].y) < PCB_SLACK)) {
		struct path all = { NULL, 2 };
		int l = -1;

		all.xy = pcb_alloc(4 * sizeof *all.xy);
		all.xy[0] = sp[0].x;
		all.xy[1] = sp[0].y;
		all.xy[2] = sp[1].x;
		all.xy[3] = sp[1].y;
		l = add_link_track(rt, cn, ka, kb, all);
		if (l >= 0) {
			return l;
		}
	}
	for (int k = 0; pin && k < 2; k++) {
		// From the pin first.
		int from = (pin == 1) == !k ? 1 : 0;
		const double *p = from ? sn->pb : sn->pa;
		const double *q = from ? sn->pa : sn->pb;
		int axes = pcb_exit_axes(&sp[from], cn->w, p);

		for (int ax = 1; ax <= 2; ax++) {
			double xy[6];
			struct path all = { NULL, 3 };

			if (!(axes & ax) ||
			    !bend_path(&sp[from], p, q, cn->w, ax, xy)) {
				continue;
			}
			all.xy = pcb_alloc(sizeof xy);
			for (size_t i = 0; i < 3; i++) {
				size_t j = from ? 2 - i : i;

				all.xy[2 * i] = xy[2 * j];
				all.xy[(2 * i) + 1] = xy[(2 * j) + 1];
			}
			int l = add_link_track(rt, cn, ka, kb, all);

			if (l >= 0) {
				return l;
			}
		}
	}
	return -1;
}

// Of pads sp of cn that face each other across a gap (pcb_bridge): the
// one straight run between their centers, if it is legal, the fault
// of none in stuck as it was; returns its connection, or -1.
static int bridge(struct router *rt, const struct conn *cn,
		  const struct pcb_spot sp[2], const char *ka, const char *kb)
{
	double xy[4] = { sp[0].x, sp[0].y, sp[1].x, sp[1].y };
	struct pcb_track t = { cn->net, cn->layer, -1, cn->w, xy, 2 };
	struct path all = { NULL, 2 };
	char *was = NULL;
	int l = -1;

	if (!pcb_bridge(&rt->b, &t)) {
		return -1;
	}
	was = pcb_alloc(sizeof rt->stuck);
	memcpy(was, rt->stuck, sizeof rt->stuck);
	all.xy = pcb_alloc(sizeof xy);
	memcpy(all.xy, xy, sizeof xy);
	l = add_link_track(rt, cn, ka, kb, all);
	if (l < 0) {
		memcpy(rt->stuck, was, sizeof rt->stuck);
	}
	free(was);
	return l;
}

// Joins pad a to pad b by the connection cn, on its layer: from the
// center of a to the center of b (of a long pad, from any point of the
// line between its ends, the nearest the other pad first; of a pad not
// on the layer, from its via, end_spot), in sections (run_sections),
// each within the window; or, with at, from the point at on copper of
// the net, left any way, to a, on a grid laid through at, the
// connection named by a and b all the same.  Pads facing each other
// across a gap are joined straight, where that is legal (bridge).  A
// decoupling capacitor and its pin with no square way joined, or none
// within the copper decap_room allows, are joined as decap_bend says.
// Returns 0 if there is no way, and stuck says where.
static int connect_once(struct router *rt, const struct conn *cn,
			const struct pcb_end *a, const struct pcb_end *b,
			const double *at)
{
	struct pcb_spot sp[2];
	struct sections sn;
	char *ka = NULL;
	char *kb = NULL;
	char why[STUCK_LEN / 2] = "";
	size_t first = rt->b.nlink;
	int l = 0;

	memset(&sn, 0, sizeof sn);
	if (!end_spot(rt, cn, a, &sp[0], why) ||
	    !end_spot(rt, cn, b, &sp[1], why)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "no way from %s to %s on %s: %s",
			       pad_label(rt, a), pad_label(rt, b),
			       rt->b.layer[cn->layer].name, why);
		rt->stuck_cell = 0;
		return unmade(rt, first);
	}
	connect_ends(rt, cn, sp, at, &sn);
	ka = pcb_pad_key(&rt->b, a->part, a->pad);
	kb = pcb_pad_key(&rt->b, b->part, b->pad);
	l = at ? -1 : bridge(rt, cn, sp, ka, kb);
	if (l >= 0) {
		if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, a bridge\n",
				      rt->b.net[cn->net].name, pad_label(rt, a),
				      pad_label(rt, b), cn->w);
		}
		free(ka);
		free(kb);
		return 1;
	}
	if (!pad_sections(rt, cn, &sn, !at)) {
		tell_stuck(rt, cn, a, b, "to", sn.near);
		free(sn.all.xy);
	} else if (!at && decap_pin(rt, a, b) &&
		   path_len(&sn.all) > decap_room(rt, a, b) + PCB_SLACK) {
		// A way round, longer than the decoupling join may be: the
		// straight run or the stub and the run at 45 degrees, if one
		// fits, else it.
		l = decap_bend(rt, cn, a, b, sp, &sn, ka, kb);
		if (l < 0) {
			l = add_link_track(rt, cn, ka, kb, sn.all);
		} else {
			free(sn.all.xy);
			if (rt->all->verbose) {
				(void)fprintf(stderr,
					      "%s: %s to %s, %.3f wide, laid "
					      "straight or as a stub and one "
					      "run at 45 degrees\n",
					      rt->b.net[cn->net].name,
					      pad_label(rt, a),
					      pad_label(rt, b), cn->w);
			}
			free(ka);
			free(kb);
			return 1;
		}
	} else {
		l = add_link_track(rt, cn, ka, kb, sn.all);
	}
	if (l < 0 && !at && decap_pin(rt, a, b)) {
		char *was = pcb_alloc(sizeof rt->stuck);

		memcpy(was, rt->stuck, sizeof rt->stuck);
		l = decap_bend(rt, cn, a, b, sp, &sn, ka, kb);
		if (l < 0) {
			memcpy(rt->stuck, was, sizeof rt->stuck);
		} else if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, laid straight "
				      "or as a stub and one run at 45 "
				      "degrees\n",
				      rt->b.net[cn->net].name, pad_label(rt, a),
				      pad_label(rt, b), cn->w);
		}
		free(was);
		free(ka);
		free(kb);
		return l < 0 ? unmade(rt, first) : 1;
	}
	free(ka);
	free(kb);
	if (l < 0) {
		return unmade(rt, first);
	}
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: %s to %s%s, %.3f wide, %d sections\n",
			      rt->b.net[cn->net].name, pad_label(rt, a),
			      at ? "the middle of " : "", pad_label(rt, b),
			      cn->w, sn.k);
	}
	return 1;
}

// The widths a connection of width w of net n narrows to, one by one,
// where it finds no way at w (width NET W min M): of a net with a
// least width, as wide as the net, NECK_TRIES steps down to the least
// width; else none (0).
static int neck_widths(const struct router *rt, const struct conn *cn,
		       double w[NECK_TRIES])
{
	const struct pcb_net *n = &rt->b.net[cn->net];
	double step = NAN;

	if (n->minwidth <= 0 || fabs(cn->w - n->width) > SAME ||
	    cn->w <= n->minwidth + SAME) {
		return 0;
	}
	step = (cn->w - n->minwidth) / NECK_TRIES;
	for (int i = 0; i < NECK_TRIES; i++) {
		w[i] = cn->w - (step * (i + 1));
	}
	w[NECK_TRIES - 1] = n->minwidth;
	return NECK_TRIES;
}

// The tracks of connection l as they were laid narrowed (widen_runs),
// and of each run whether it is laid at the connection's width.
struct necked {
	struct pcb_track *t;
	size_t nt;
	char **wide;
};

// Lays the copper of connection l anew from nk: each track split into
// tracks where its width steps, a run marked wide w wide, the rest as
// narrowed; the pieces join end to end.
static void lay_necked(struct router *rt, long l, const struct necked *nk,
		       double w)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	for (size_t i = 0; i < nk->nt; i++) {
		const struct pcb_track *o = &nk->t[i];

		for (size_t a = 0; a + 1 < o->n;) {
			size_t c = a + 1;
			struct pcb_track t = *o;

			while (c + 1 < o->n &&
			       nk->wide[i][c] == nk->wide[i][a]) {
				c++;
			}
			t.n = c - a + 1;
			t.w = nk->wide[i][a] ? w : o->w;
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			memcpy(t.xy, o->xy + (2 * a), 2 * t.n * sizeof *t.xy);
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = t;
			a = c;
		}
	}
	pcb_index_stale(&rt->b);
}

// Of connection l of a net with a least width, laid narrowed: each run,
// in order, laid at the connection's width w again where the copper of
// the connection then keeps every rule (pcb_link_legal), each track
// square, and starves no pad of spokes (starves); the rest stays
// narrowed.  Returns the runs left narrowed,
// adds its runs to all, and puts where the first narrowed starts in at.
static size_t widen_runs(struct router *rt, long l, double w, size_t *all,
			 double at[2])
{
	struct necked nk = { NULL, 0, NULL };
	struct guard g;
	size_t narrow = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];

		if (t.link != l) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		nk.t = pcb_grow(nk.t, nk.nt, sizeof *nk.t);
		nk.wide = pcb_grow(nk.wide, nk.nt, sizeof *nk.wide);
		nk.wide[nk.nt] = pcb_alloc(t.n);
		memset(nk.wide[nk.nt], 0, t.n);
		nk.t[nk.nt++] = t;
	}
	for (size_t i = 0; i < nk.nt; i++) {
		for (size_t r = 0; r + 1 < nk.t[i].n; r++) {
			nk.wide[i][r] = 1;
			lay_necked(rt, l, &nk, w);
			if (!pcb_link_legal(&rt->b, l, !alone(rt), NULL) ||
			    starves(rt, l, &g)) {
				nk.wide[i][r] = 0;
			}
		}
	}
	lay_necked(rt, l, &nk, w);
	for (size_t i = 0; i < nk.nt; i++) {
		for (size_t r = 0; r + 1 < nk.t[i].n; r++) {
			if (!nk.wide[i][r] && !narrow++) {
				at[0] = nk.t[i].xy[2 * r];
				at[1] = nk.t[i].xy[(2 * r) + 1];
			}
			++*all;
		}
		free(nk.t[i].xy);
		free(nk.wide[i]);
	}
	free(nk.t);
	free(nk.wide);
	return narrow;
}

// Keeps the connection of cn's net just laid w wide, under its width,
// its links from first on, for widen_necks, with where it found no way
// at its width (was, the fault).
static void tell_neck(struct router *rt, const struct conn *cn, double w,
		      size_t first, const char *was)
{
	rt->neck = pcb_grow(rt->neck, rt->nneck, sizeof *rt->neck);
	rt->neck[rt->nneck++] = (struct neck){ first,	rt->b.nlink,
					       cn->net, w,
					       cn->w,	pcb_strdup(was) };
}

void widen_necks(struct router *rt)
{
	for (size_t k = 0; k < rt->nneck; k++) {
		const struct neck *nk = &rt->neck[k];
		size_t narrow = 0;
		size_t all = 0;
		double at[2] = { NAN, NAN };

		for (size_t l = nk->first; l < nk->last; l++) {
			size_t n = 0;
			double a[2] = { NAN, NAN };

			if (rt->b.link[l].net != nk->net) {
				continue;
			}
			n = widen_runs(rt, (long)l, nk->full, &all, a);
			if (n && !narrow) {
				at[0] = a[0];
				at[1] = a[1];
			}
			narrow += n;
		}
		if (narrow) {
			(void)fprintf(stderr,
				      "%s: note: net %s: a connection laid "
				      "%.3f mm wide, narrowed from %.3f (min "
				      "%.3f) along %zu of its %zu runs, from "
				      "%.3f %.3f: at %.3f, %s\n",
				      rt->b.file, rt->b.net[nk->net].name,
				      nk->w, nk->full,
				      rt->b.net[nk->net].minwidth, narrow, all,
				      at[0], at[1], nk->full, nk->was);
		}
		free(nk->was);
	}
	free(rt->neck);
	rt->neck = NULL;
	rt->nneck = 0;
}

// The most times a connection is searched again round the pads its ways
// starved (connect_guarded).
#define GUARD_TRIES 8

// Joins pad a to pad b as connect_once, searched again while a way
// found starves a pad newly guarded (starves), GUARD_TRIES times at
// most.
static int connect_guarded(struct router *rt, const struct conn *cn,
			   const struct pcb_end *a, const struct pcb_end *b,
			   const double *at)
{
	int ok = 0;

	for (int i = 0; !ok && i < GUARD_TRIES; i++) {
		rt->guarded = 0;
		ok = connect_once(rt, cn, a, b, at);
		if (!rt->guarded) {
			break;
		}
	}
	rt->guarded = 0;
	return ok;
}

int connect(struct router *rt, const struct conn *cn, const struct pcb_end *a,
	    const struct pcb_end *b, const double *at)
{
	unsigned long t = rt->steps;
	int ok = 0;
	char la[PAD_LABEL_LEN];
	double nw[NECK_TRIES];
	int nn = 0;

	rt->last[0] = *a;
	rt->last[1] = *b;
	if (spent(rt)) {
		return 0;
	}
	ok = connect_guarded(rt, cn, a, b, at);
	nn = ok ? 0 : neck_widths(rt, cn, nw);
	if (nn) {
		char *was = pcb_strdup(rt->stuck);

		for (int i = 0; !ok && i < nn && !spent(rt); i++) {
			struct conn c = *cn;
			size_t first = rt->b.nlink;

			c.w = nw[i];
			ok = connect_guarded(rt, &c, a, b, at);
			if (ok) {
				tell_neck(rt, cn, nw[i], first, was);
			}
		}
		if (!ok) {
			memcpy(rt->stuck, was, strlen(was) + 1);
		}
		free(was);
	}
	rt->made += (size_t)ok;
	rt->tried++;
	rt->tried_n += rt->steps - t;
	(void)snprintf(la, sizeof la, "%s", pad_label(rt, a));
	note_slow(rt, cn->net, la, pad_label(rt, b), rt->steps - t);
	return ok;
}

// The point of each aim of am toward to, for a track of width w (of a
// pad, pad_point; of a segment, its nearest point; of a via, its
// center), and the nearest of them, of those not in a pad of am (where
// mark_aims marks no end of a track or via).
static void aim_points(const struct router *rt, struct aims *am,
		       const double to[2], double w)
{
	double best = FAR;

	for (size_t k = 0; k < am->n; k++) {
		struct aim *a = &am->a[k];
		double d = NAN;

		if (a->kind == AIM_PAD) {
			pad_point(rt, &a->s, to, w, a->p);
		} else if (a->kind == AIM_SEG) {
			seg_point(a->g, to, a->p);
		} else {
			a->p[0] = a->g.a.x;
			a->p[1] = a->g.a.y;
		}
		d = hypot(a->p[0] - to[0], a->p[1] - to[1]);
		// A point of a track in a pad is no end: the pad's point is.
		if (d < best - TOUCH &&
		    (a->kind == AIM_PAD || !in_pad_of(am, a->p[0], a->p[1]))) {
			best = d;
			am->near = k;
		}
	}
}

// Whether q is the point a track joins pad s at: its center, or of a
// long pad a point of the line between its ends.
static int at_pad_point(const struct pcb_spot *s, const double q[2])
{
	double e[2][2];
	struct pcb_pt p = { q[0], q[1] };
	struct pcb_seg line;

	if (pcb_pad_ends(s, e) < 2) {
		return hypot(q[0] - e[0][0], q[1] - e[0][1]) < SAME;
	}
	line.a = (struct pcb_pt){ e[0][0], e[0][1] };
	line.b = (struct pcb_pt){ e[1][0], e[1][1] };
	return pcb_seg_dist(p, line) < SAME;
}

// The aim the track of corners all ends on: the aim the search ended
// on, or, a track's end there, the pad of am whose point it is.
static const struct aim *aim_hit(const struct router *rt, const struct aims *am,
				 struct path all)
{
	const double *q = &all.xy[(2 * all.n) - 2];

	for (size_t k = 0; am->a[rt->hit].kind != AIM_PAD && k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD && at_pad_point(&am->a[k].s, q)) {
			return &am->a[k];
		}
	}
	return &am->a[rt->hit];
}

// Adds the track of corners all of the connection cn from pad a to the
// aim it ends on, and the connection: to the aim's pad, or, a tee, to
// the end of all on the copper of the connection of the aim, named by
// its first pad.  Returns 0 if its copper is not legal (add_link_track).
static int add_tee(struct router *rt, const struct conn *cn,
		   const struct pcb_end *a, const struct aims *am,
		   struct path all)
{
	const struct aim *h = aim_hit(rt, am, all);
	char *ka = pcb_pad_key(&rt->b, a->part, a->pad);
	char *kb = h->kind == AIM_PAD ?
			   pcb_pad_key(&rt->b, h->e.part, h->e.pad) :
			   pcb_strdup(rt->b.link[h->link].a);
	int l = add_link_track(rt, cn, ka, kb, all);

	if (l >= 0 && h->kind != AIM_PAD) {
		rt->b.link[l].tee = 1;
		rt->b.link[l].at.x = all.xy[(2 * all.n) - 2];
		rt->b.link[l].at.y = all.xy[(2 * all.n) - 1];
	}
	free(ka);
	free(kb);
	return l >= 0;
}

// Joins pad a to the copper of am by the connection cn: from the
// center of a (of a long pad, any point of its line) to whichever of
// its pads, or point of its tracks or vias, makes the cheapest path, in
// sections along the straight line to the nearest, each within the
// window, the last ending on any of them in its window.  Returns 0 if
// there is no way, and stuck says where.
static int connect_to_once(struct router *rt, const struct conn *cn,
			   const struct pcb_end *a, struct aims *am)
{
	struct pcb_spot s0;
	struct sections sn;
	double c0[2] = { 0, 0 };
	char why[STUCK_LEN / 2] = "";
	size_t first = rt->b.nlink;

	memset(&sn, 0, sizeof sn);
	if (!end_spot(rt, cn, a, &s0, why)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "no way from %s to the copper of %s on %s: %s",
			       pad_label(rt, a), pad_label(rt, am->to),
			       rt->b.layer[cn->layer].name, why);
		rt->stuck_cell = 0;
		return unmade(rt, first);
	}
	c0[0] = s0.x;
	c0[1] = s0.y;
	aim_points(rt, am, c0, cn->w);
	pad_point(rt, &s0, am->a[am->near].p, cn->w, sn.pa);
	aim_points(rt, am, sn.pa, cn->w);
	memcpy(sn.pb, am->a[am->near].p, sizeof sn.pb);
	sn.s0 = &s0;
	sn.aims = am;
	if (!run_sections(rt, cn, &sn)) {
		tell_stuck(rt, cn, a, am->to, "to the copper of", sn.near);
		free(sn.all.xy);
		return unmade(rt, first);
	}
	if (!add_tee(rt, cn, a, am, sn.all)) {
		return unmade(rt, first);
	}
	if (rt->all->verbose) {
		const struct pcb_link *l = &rt->b.link[rt->b.nlink - 1];

		(void)fprintf(stderr, "%s: %s to %s%s", rt->b.net[cn->net].name,
			      pad_label(rt, a), l->tee ? "the copper of " : "",
			      l->b);
		if (l->tee) {
			(void)fprintf(stderr, " at %.3f %.3f", l->at.x,
				      l->at.y);
		}
		(void)fprintf(stderr, ", %.3f wide, %d sections\n", cn->w,
			      sn.k);
	}
	return 1;
}

// Joins pad a to the copper of am as connect_to_once, searched again
// while a way found starves a pad newly guarded, as connect_guarded.
static int connect_to_guarded(struct router *rt, const struct conn *cn,
			      const struct pcb_end *a, struct aims *am)
{
	int ok = 0;

	for (int i = 0; !ok && i < GUARD_TRIES; i++) {
		rt->guarded = 0;
		ok = connect_to_once(rt, cn, a, am);
		if (!rt->guarded) {
			break;
		}
	}
	rt->guarded = 0;
	return ok;
}

int connect_to(struct router *rt, const struct conn *cn,
	       const struct pcb_end *a, struct aims *am)
{
	unsigned long t = rt->steps;
	int ok = 0;
	char la[PAD_LABEL_LEN];
	char to[PAD_LABEL_LEN + 20];
	double nw[NECK_TRIES];
	int nn = 0;

	rt->last[0] = *a;
	rt->last[1] = am->to ? *am->to : *a;
	if (spent(rt)) {
		return 0;
	}
	ok = connect_to_guarded(rt, cn, a, am);
	nn = ok ? 0 : neck_widths(rt, cn, nw);
	if (nn) {
		char *was = pcb_strdup(rt->stuck);

		for (int i = 0; !ok && i < nn && !spent(rt); i++) {
			struct conn c = *cn;
			size_t first = rt->b.nlink;

			c.w = nw[i];
			ok = connect_to_guarded(rt, &c, a, am);
			if (ok) {
				tell_neck(rt, cn, nw[i], first, was);
			}
		}
		if (!ok) {
			memcpy(rt->stuck, was, strlen(was) + 1);
		}
		free(was);
	}
	rt->made += (size_t)ok;
	rt->tried++;
	rt->tried_n += rt->steps - t;
	(void)snprintf(la, sizeof la, "%s", pad_label(rt, a));
	(void)snprintf(to, sizeof to, "the copper of %s",
		       pad_label(rt, am->to));
	note_slow(rt, cn->net, la, to, rt->steps - t);
	return ok;
}
