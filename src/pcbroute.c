// SPDX-License-Identifier: GPL-3.0-only
// pcbroute.c -- Route the copper of a board as its source says
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbroute [-v] [-L LIB]... GROUP board.pcb [LAYOUT] > new.layout
//
// Reads the source (pcb(5)), its netlist and footprints, and a layout with
// the parts placed (from pcbplace), and writes the layout with the copper.
// The copper is kept by connection, from a pad to a pad, to its via, or
// to the copper of its net (a tee): a connection keeps its copper if the
// statements about its net, its pads and its width are as the layout says
// they were made from, and its copper is clear of the pads as they now
// stand and keeps the edge rule, its via the via gap from the pads of
// its net and the mask web, a tee only with the copper it ends on;
// any other is made anew, among the copper kept, which nothing moves.  A
// net whose tracks in the layout run side by side, doubled, is made anew.
// So an edit makes anew only the connections it touches.  Routing is
// best effort: the same source and layout need not give the same copper.
// When a net finds no way, its pads and where it got stuck are named.
//
// The statements:
//   width NET W [min M]    its tracks W mm wide (its class's width, else
//                          rule track, by default); with no way at W,
//                          as narrow as needs, down to M (neck_widths)
//   width PIN PIN W        the copper between two pins of one net
//   class CLASS width W    the tracks of the nets of the class W mm wide
//   path NET PIN PIN...    its pins wired in this order, one to the next
//   fork NET PIN to PIN PIN  the two last joined, the first to the
//                          middle of their copper
//   pair NET NET [GAP]     the second net's two pads farthest apart
//                          joined by one track beside the first net's
//                          longest, GAP (rule clearance) apart
//   pass NET WAY of THING [to THING]  no track of the net passes the
//                          cutout, part, group or pin on the side
//                          opposite WAY (up to the second thing)
//   clear PART|GROUP       no track of a net with no pad on the part
//                          in its courtyard, a group's parts'
//   via PIN WAY            the via of a pin goes that way
//   on LAYER NET           its tracks run on that signal layer
//   on LAYER PIN PIN       the two pins joined by a track on that layer
//   hop NET under NET2... [on LAYER], hop PIN PIN under NET2... [on
//   LAYER]                 the connection crosses the tracks of the nets
//                          named by one run on the other layer, from a
//                          via before the first to a via after the last
//   track PIN PIN [on LAYER] [width W] poly X Y [via X Y]... of PART
//                          the two pins joined by a track through the
//                          points of the part's frame, laid exactly
// A net of a plane layer gets a via by each of its pads, on a neck
// track square out of the pad (pcb_neck_path), the nearest place clear
// of all else straight out of the pad or the way a via statement says;
// with no statement and none clear there, the nearest straight along x
// or y another way, and no other; the via joins the pad to the plane.  A pad on the top
// with no room for one (its capacitor right at it) joins, by a track
// as wide as its neck, routed as any connection to the copper of its
// net, the nearest copper of its net that has a via: a pad with one,
// its neck, or the via; one with neither room nor way is a fault naming
// what is in the way.  Holes join every layer.  A decoupling capacitor
// that stands at its supply pin, of a plane's net, is joined to the pin
// first of all, pad to pad, by a track of their own as wide as its neck
// (decap_tracks); each has its way to the plane besides.  A net with
// pins on parts not placed yet (unplaced GROUP) waits whole: none of it is routed, and its copper leaves the
// layout; a plane net still gets its vias.  So does a net with a pad on a
// part with no place (no_place), a fault told once.  Every
// other net is routed, each connection on its layer (pcb_on_layer: of
// an on statement, else of its pads; a pad not on it by a via,
// end_spot), as a tree of connections from a
// pad's center to another's, or to the copper of the net laid already:
// the pins of its forks first (the two last pins joined, then the first
// pin to the middle of that copper, a point met any way), then those of
// its paths, each next pin to the pad of the one before, then the
// pins of its widths, pad to pad, then the connection of a pair it is
// the second net of (pair_net), then the nearest pad not yet joined
// to the copper of the nearest joined, ending on whichever of its pads,
// points of its tracks or vias makes the cheapest path (a track a cell
// dearer than a pad); each by the cheapest path over a grid of 0.05 mm
// in eight ways laid through the center of its first pad, by A*
// (Dijkstra's method led by the octile distance), from the narrower of
// two pads, its grid through that pad's center, keeping its clearance
// from all copper of other nets, a run between two cells as well as
// the cells, and from the edge; a bend costs a little more than its
// length.  Every run is along x or y or at 45 degrees, and the track
// leaves and enters each pad square (pcb_track_square): across its
// edge along its axis (of a long pad, its length, or across it where
// three times as wide as the track and the track clear of its ends:
// pcb_exit_axes), straight on for the
// track's width past it (mark_square); inside the pad, legs along x
// and y join the grid to the pad's point (end_legs).  So pads in line
// are joined by one straight track.  A long pad (twice as long as wide
// or more) is joined at any point of the line between its ends
// (pcb_pad_ends), never at a point where the track would break the
// edge rule.  The search keeps to one
// fixed window of 256 by 256 cells (12.8 mm) laid about the middle of
// what it joins; a connection whose ends do not fit is routed in
// sections, each in the window.  Their joints are points of the way
// found first in one window over both ends, in cells as coarse as
// makes it fit, so a jog, a cutout or a field of parts between the
// ends is gone round as a whole; if that finds no way, points of the
// straight line between the ends, each slid sideways off copper if
// need be.  The nets are routed once, the fewest and nearest pads
// first; a connection with no way is a fault, and all the rest is
// routed and written.
// A round lays, in order: the copper kept; the tracks of decoupling
// capacitors at their pins; the vias of the plane nets' pads, keeping
// off the copper of the track statements not laid yet (reserve); the
// tracks the statements ask for, of all nets in the order of the
// source, those of the track statements first (stmt_tracks), each pad
// of an on statement off its layer getting its via as its turn comes
// (end_spot), a statement
// naming a block's pin and parts fixed outside it in that block's round
// (pcb_stmt_home), a track statement again in a round round it whose kept
// copper the block's track came too near; the other connections; the joins of pads with no room
// for a via.  With -v each connection and via is told on stderr, and
// the CPU time and steps of the round and the time of each stage.
//
// A run routes one round: GROUP names the group of a block statement,
// or board the board's round, in its section of the layout (the layout from
// LAYOUT, or stdin; a file not there is nothing laid out yet).  A group is
// routed alone, as pcbplace laid it out:
// its nets whose pads are all of it (a net to a port waits for the
// layout round it), and the vias of its pads, with no outline; of a
// group with a fixed part, laid out on the board, with the outline and
// the cutouts, and, of one in no other block, its nets to parts fixed
// outside it of no block too.
// The
// copper of a block (block GROUP) is its section's, moved with its
// parts, and kept as it is, but for a connection that breaks the edge
// rule on the board (a group alone has no outline) or whose via has no
// room among the parts round the block: that is made anew, and kept in
// place of the block's while the block's cannot stay (twins).
// A copy (block GROUP as SRC) is not routed: its sections are SRC's,
// renamed part for part and net for net (pcb_round).

#include "pcbroute.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

// The CPU time of the process, in seconds.
static double cpu(void)
{
	struct timespec ts;

	(void)clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
	return (double)ts.tv_sec + ((double)ts.tv_nsec * 1e-9);
}

int spent(struct router *rt)
{
	if (!rt->over && rt->steps > ROUND_STEPS) {
		rt->over = 1;
		rt->over_in = rt->stage;
	}
	return rt->over;
}

void note_slow(struct router *rt, int n, const char *a, const char *what,
	       unsigned long t)
{
	int k = t > rt->slow_n[0] ? 0 : 1;

	if (t <= rt->slow_n[1]) {
		return;
	}
	if (!k) {
		rt->slow_n[1] = rt->slow_n[0];
		memcpy(rt->slow[1], rt->slow[0], sizeof rt->slow[1]);
	}
	rt->slow_n[k] = t;
	if (!what) {
		(void)snprintf(rt->slow[k], sizeof rt->slow[k],
			       "%s, its statement %.400s,", rt->b.net[n].name,
			       a);
		return;
	}
	(void)snprintf(rt->slow[k], sizeof rt->slow[k], "%s %.200s to %.300s",
		       rt->b.net[n].name, a, what);
}

int of_group(const char *name, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(name, group, n) && name[n] == '.';
}

int net_in_scope(struct router *rt, size_t n)
{
	return pcb_net_routed(&rt->b, rt->scope, n);
}

int alone(const struct router *rt)
{
	return rt->scope && !rt->b.onboard;
}

int net_waits(struct router *rt, size_t n)
{
	return rt->b.net[n].waits && rt->b.net[n].plane < 0;
}

// Whether net n has a pad here.
static int net_here(const struct router *rt, size_t n)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		if (!rt->scope ||
		    of_group(rt->b.part[rt->b.net[n].end[j].part].name,
			     rt->scope)) {
			return 1;
		}
	}
	return 0;
}

// The nets in the order routed, the fewest and nearest pads first.
static void net_order(const struct router *rt, int *order)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		order[k] = (int)k;
	}
	for (size_t a = 1; a < rt->b.nnet; a++) {
		for (size_t b = a;
		     b > 0 && size_of(rt, order[b]) < size_of(rt, order[b - 1]);
		     b--) {
			int t = order[b];

			order[b] = order[b - 1];
			order[b - 1] = t;
		}
	}
}

// Whether net n is a signal net routed here whose pads are apart yet,
// by the copper laid so far: its free connections are to come.
static int zone_apart(struct router *rt, int n)
{
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 0 };
	int split = 0;

	if (rt->b.net[n].plane >= 0 || net_waits(rt, (size_t)n) ||
	    !net_in_scope(rt, (size_t)n)) {
		return 0;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	groups(rt, &ne);
	for (size_t j = 0; j < ne.m; j++) {
		split |= ne.g[j] != ne.g[0];
	}
	free(ne.e);
	free(ne.g);
	return split;
}

// Joins end j of a net to piece k of an area, whose first end found is
// owner[k] (none for no end yet), in zg.
static void zone_own(size_t *zg, size_t *owner, size_t k, size_t j, size_t none)
{
	if (owner[k] == none) {
		owner[k] = j;
	} else {
		zone_join(zg, owner[k], j);
	}
}

// The end of the first pad of connection l among the ends of its net,
// or their count.
static size_t link_end(const struct router *rt, int l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t pad = 0;
	long q = k->net >= 0 ? part_of_key(rt, k->net, k->a, &pad) : -1;
	struct pcb_end e = { q >= 0 ? (size_t)q : 0, pad };

	return q >= 0 ? net_end(rt, k->net, e) : rt->b.net[k->net].nend;
}

// Joins in zg the ends of the net of area l, poured as a, that a piece
// of it joins, as pcbcheck(1) joins them: a pad to each piece that
// holds it (pcb_pad_pieces: by its spokes, or solid), and the first pad
// of a connection to the piece a via or an end of a track of it on the
// area's layer stands on.
static void zone_marks(const struct router *rt, size_t l,
		       const struct pcb_area *a, size_t *zg)
{
	const struct pcb *b = &rt->b;
	const struct pcb_region *r = &b->region[l];
	const struct pcb_net *nt = &b->net[r->net];
	size_t none = nt->nend;
	size_t np = a->cut.npiece;
	size_t *owner = pcb_alloc((np + 1) * sizeof *owner);
	char *on = pcb_alloc(np + 1);

	for (size_t k = 0; k < np; k++) {
		owner[k] = none;
	}
	for (size_t j = 0; j < nt->nend; j++) {
		memset(on, 0, np + 1);
		pcb_pad_pieces(b, &a->cut, r->layer, nt->end[j], on);
		for (size_t k = 0; k < np; k++) {
			if (on[k] && a->kept[k]) {
				zone_own(zg, owner, k, j, none);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		long p = v->net == r->net && v->link >= 0 ?
				 pg_piece_at(&a->cut, v->x, v->y) :
				 -1;
		size_t j = p >= 0 && a->kept[p] ? link_end(rt, v->link) : none;

		if (j < none) {
			zone_own(zg, owner, (size_t)p, j, none);
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t e = 0; t->net == r->net && t->layer == r->layer &&
				   t->link >= 0 && e < t->n;
		     e += t->n > 1 ? t->n - 1 : 1) {
			long p = pg_piece_at(&a->cut, t->xy[2 * e],
					     t->xy[(2 * e) + 1]);
			size_t j = p >= 0 && a->kept[p] ?
					   link_end(rt, t->link) :
					   none;

			if (j < none) {
				zone_own(zg, owner, (size_t)p, j, none);
			}
		}
	}
	free(owner);
	free(on);
}

// Pours the areas of the nets routed here whose pads are apart yet
// (with the areas before them on their layers, that they are poured
// round), round the copper laid so far, and marks in zg the pads each
// joins, as pcbcheck(1) does (zone_marks): the free connections take
// them as joined.  None is poured for a round with no such net; the
// pours do no steps, so are not of the budget.
static void zone_joins(struct router *rt)
{
	struct pcb *b = &rt->b;
	char *split = pcb_alloc(b->nnet + 1);
	char *need = pcb_alloc(b->nregion + 1);
	struct pcb_area *a = NULL;
	double t0 = cpu();
	int any = 0;

	for (size_t l = 0; l < b->nregion; l++) {
		const struct pcb_region *r = &b->region[l];

		if (!r->area || r->net < 0 || !pcb_zone_here(b, l)) {
			continue;
		}
		if (!split[r->net]) {
			split[r->net] = zone_apart(rt, r->net) ? 1 : 2;
		}
		need[l] = (char)(split[r->net] == 1);
		any |= need[l];
	}
	free(split);
	if (!any) {
		free(need);
		return;
	}
	a = pcb_areas_of(b, 0, need);
	rt->zg = (size_t **)pcb_alloc((b->nnet + 1) * sizeof *rt->zg);
	for (size_t l = 0; l < b->nregion; l++) {
		int n = b->region[l].net;

		if (!need[l]) {
			continue;
		}
		if (!rt->zg[n]) {
			rt->zg[n] = pcb_alloc((b->net[n].nend + 1) *
					      sizeof **rt->zg);
			for (size_t j = 0; j < b->net[n].nend; j++) {
				rt->zg[n][j] = j;
			}
		}
		zone_marks(rt, l, &a[l], rt->zg[n]);
	}
	pcb_free_areas(b, a);
	rt->zneed = need;
	rt->zlink = b->nlink;
	rt->poured += cpu() - t0;
}

// Whether area l may be cut by copper of another net laid since its
// pour for zone_joins: a track on its layer or a via; or copper of the
// round's was taken off since.
static int zone_cut(const struct router *rt, size_t l)
{
	const struct pcb *b = &rt->b;
	const struct pcb_region *r = &b->region[l];
	int cut = rt->zripped;

	for (size_t i = 0; !cut && i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		cut = t->link >= 0 && (size_t)t->link >= rt->zlink &&
		      t->net != r->net && t->layer == r->layer;
	}
	for (size_t i = 0; !cut && i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		cut = v->link >= 0 && (size_t)v->link >= rt->zlink &&
		      v->net != r->net;
	}
	return cut;
}

// After the free connections: the areas poured for them (zone_joins)
// of each net one of whose areas the copper laid since may cut
// (zone_cut) are poured anew, and of the net the pads they joined but
// join no longer are joined by connections; a pad apart then is not
// tried again, its fault told.
static void zone_recheck(struct router *rt)
{
	struct pcb *b = &rt->b;
	struct pcb_area *a = NULL;
	size_t **old = rt->zg;
	char *again = NULL;
	char *redo = NULL;
	double t0 = cpu();
	int any = 0;

	if (!rt->zneed || rt->over) {
		return;
	}
	again = pcb_alloc(b->nregion + 1);
	redo = pcb_alloc(b->nnet + 1);
	for (size_t l = 0; l < b->nregion; l++) {
		if (rt->zneed[l] && !redo[b->region[l].net] &&
		    zone_cut(rt, l)) {
			redo[b->region[l].net] = 1;
			any = 1;
		}
	}
	for (size_t l = 0; l < b->nregion; l++) {
		again[l] = (char)(rt->zneed[l] && redo[b->region[l].net]);
	}
	if (!any) {
		free(again);
		free(redo);
		return;
	}
	a = pcb_areas_of(b, 0, again);
	rt->zg = (size_t **)pcb_alloc((b->nnet + 1) * sizeof *rt->zg);
	for (size_t l = 0; l < b->nregion; l++) {
		int n = b->region[l].net;

		if (!again[l]) {
			continue;
		}
		if (!rt->zg[n]) {
			rt->zg[n] = pcb_alloc((b->net[n].nend + 1) *
					      sizeof **rt->zg);
			for (size_t j = 0; j < b->net[n].nend; j++) {
				rt->zg[n][j] = j;
			}
		}
		zone_marks(rt, l, &a[l], rt->zg[n]);
	}
	pcb_free_areas(b, a);
	rt->poured += cpu() - t0;
	for (size_t n = 0; n < b->nnet; n++) {
		if (!redo[n]) {
			rt->zg[n] = old[n];
			old[n] = NULL;
		}
	}
	for (size_t n = 0; n < b->nnet && !rt->over; n++) {
		struct net_ends ne = { (int)n, NULL, 0, NULL, 0, NULL, 1 };
		size_t **now = rt->zg;
		unsigned char *out = NULL;

		if (!redo[n]) {
			continue;
		}
		ne.m = top_ends(rt, (int)n, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		out = pcb_alloc(ne.m + 1);
		rt->zg = old;
		groups(rt, &ne);
		for (size_t j = 0; j < ne.m; j++) {
			out[j] = ne.g[j] != ne.g[0];
		}
		rt->zg = now;
		free_pairs(rt, &ne, out);
		if (ne.lost) {
			rt->done[n] = 2;
		}
		free(ne.e);
		free(ne.g);
		free(out);
	}
	for (size_t n = 0; n < b->nnet; n++) {
		free(old[n]);
	}
	free((void *)old);
	free(again);
	free(redo);
}

// Routes the nets routed here in order, each once: a signal net whole,
// a plane's net the tracks of its on statements.  Nothing a fault
// leaves undone stops the rest: every net is routed as far as it has a
// way.
static size_t route_all(struct router *rt, const int *order)
{
	size_t left = 0;

	// The nets a try again lays first, then the rest.
	for (int sweep = 0; sweep < 2; sweep++) {
		for (size_t o = 0; o < rt->b.nnet; o++) {
			int k = order[o];

			if ((rt->first[k] & 1) != (sweep == 0) ||
			    net_waits(rt, (size_t)k) ||
			    !net_in_scope(rt, (size_t)k)) {
				continue;
			}
			left += spent(rt) ? 1U : 0U;
			if (!rt->over) {
				(void)route_net(rt, k, 0);
			}
		}
	}
	return left;
}

// The step, in mm, a run of a track is walked in by clip_aims.
#define CLIP_STEP 0.01

// Of the aims of am from had on, the runs of the track of connection k:
// each cut to the part of it off the pad k leaves, one with no such part
// dropped; on the part nearer the pad than the width of cn, in that
// pad's stub, a track of cn ends by one run square to it alone (meets).
static void clip_aims(const struct router *rt, const struct pcb_link *k,
		      struct aims *am, size_t had, const struct conn *cn)
{
	size_t pad = 0;
	long q = part_of_key(rt, k->net, k->a, &pad);
	struct pcb_spot s;
	size_t m = had;

	if (q < 0) {
		return;
	}
	pcb_spot(&rt->b, &rt->b.part[q], pad, &s);
	for (size_t i = had; i < am->n; i++) {
		struct aim a = am->a[i];
		double dx = a.g.b.x - a.g.a.x;
		double dy = a.g.b.y - a.g.a.y;
		int n = steps_upto(hypot(dx, dy), CLIP_STEP);
		int t0 = -1;
		int t1 = -1;

		if (a.kind != AIM_SEG ||
		    (s.layer >= 0 && s.layer != cn->layer)) {
			am->a[m++] = a;
			continue;
		}
		for (int j = 0; j <= n; j++) {
			double t = n ? (double)j / n : 0;

			if (pcb_spot_dist(&s, a.g.a.x + (t * dx),
					  a.g.a.y + (t * dy)) >= TOUCH) {
				t0 = t0 < 0 ? j : t0;
				t1 = j;
			}
		}
		if (t0 < 0) {
			continue;
		}
		a.g.a.x = am->a[i].g.a.x + ((n ? (double)t0 / n : 0) * dx);
		a.g.a.y = am->a[i].g.a.y + ((n ? (double)t0 / n : 0) * dy);
		a.g.b.x = am->a[i].g.a.x + ((n ? (double)t1 / n : 0) * dx);
		a.g.b.y = am->a[i].g.a.y + ((n ? (double)t1 / n : 0) * dy);
		a.ps = s;
		a.sq = cn->w;
		am->a[m++] = a;
	}
	am->n = m;
}

int lies_beside(const struct router *rt, int n, size_t first, double off)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != n || t->link < (long)first) {
			continue;
		}
		for (size_t j = 0; j < rt->b.ntrack; j++) {
			const struct pcb_track *u = &rt->b.track_[j];

			if (u->net != n || u->layer != t->layer ||
			    u->link >= (long)first || u->link < 0) {
				continue;
			}
			for (size_t k = 1; k < t->n; k++) {
				for (size_t m = 1; m < u->n; m++) {
					struct pcb_seg g = {
						{ u->xy[(2 * m) - 2],
						  u->xy[(2 * m) - 1] },
						{ u->xy[2 * m],
						  u->xy[(2 * m) + 1] }
					};
					struct pcb_piece o = pcb_new_piece(
						n, u->layer, g, u->w);

					if (runs_along(t->xy + (2 * k) - 2,
						       t->xy + (2 * k), t->w,
						       &o) >= off) {
						return 1;
					}
				}
			}
		}
	}
	return 0;
}

// The length of the tracks of the connections from first on.
static double copper_len(const struct router *rt, size_t first)
{
	double len = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t j = 1; t->link >= (long)first && j < t->n; j++) {
			len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
				     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
		}
	}
	return len;
}

// Of the connections from first on from pad key ka, ends each on kb: a
// connection from ka to kb all the same, a tee on its copper.
static void rename_to(struct router *rt, size_t first, const char *ka,
		      const char *kb)
{
	for (size_t l = first; l < rt->b.nlink; l++) {
		struct pcb_link *k = &rt->b.link[l];

		if (!strcmp(k->a, ka) && strcmp(k->b, kb) != 0) {
			free(k->b);
			k->b = pcb_strdup(kb);
		}
	}
}

// Whether a track of the connections from first on is the join of a
// decoupling capacitor laid as a stub and a run at 45 degrees, or
// straight off its axis (pcb_decap_bend), where no square join fit.
static int bent_from(const struct router *rt, size_t first)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link >= (long)first && pcb_decap_bend(&rt->b, t, NULL)) {
			return 1;
		}
	}
	return 0;
}

int connect_pin(struct router *rt, const struct conn *cn,
		const struct pcb_end *a, const struct pcb_end *b)
{
	char *ka = pcb_pad_key(&rt->b, a->part, a->pad);
	char *kb = pcb_pad_key(&rt->b, b->part, b->pad);
	struct aims am = { NULL, 0, 0, b };
	struct aim p = new_aim(AIM_PAD, -1);
	size_t first = rt->b.nlink;
	int copper = 0;
	int ok = 0;

	p.e = *b;
	pcb_spot(&rt->b, &rt->b.part[b->part], b->pad, &p.s);
	if (p.s.layer < 0 || p.s.layer == cn->layer) {
		add_aim(&am, p);
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];
		size_t had = am.n;

		if (k->net != cn->net || !strcmp(k->a, ka) ||
		    (strcmp(k->b, kb) != 0 &&
		     (strcmp(k->a, kb) != 0 || strcmp(k->b, "via") != 0))) {
			continue;
		}
		link_aims(rt, (long)l, &am, cn->layer);
		clip_aims(rt, k, &am, had, cn);
		copper |= am.n > had;
	}
	ok = connect(rt, cn, a, b, NULL);
	if (ok && copper && !lies_beside(rt, cn->net, first, 0) &&
	    bent_from(rt, first)) {
		// A decoupling join bent for want of a square one: the way
		// round, if it lies on the copper of b, ends there instead,
		// if that is no longer than the join may be.
		unmade(rt, first);
		rt->unbent = 1;
		ok = connect(rt, cn, a, b, NULL);
		rt->unbent = 0;
		ok = ok && lies_beside(rt, cn->net, first, 0);
		if (ok) {
			unmade(rt, first);
			ok = connect_to(rt, cn, a, &am) &&
			     copper_len(rt, first) <=
				     decap_room(rt, a, b) + PCB_SLACK;
		}
		if (ok) {
			rename_to(rt, first, ka, kb);
			free(am.a);
			free(ka);
			free(kb);
			return 1;
		}
		unmade(rt, first);
		ok = connect(rt, cn, a, b, NULL);
	} else if (ok && copper && lies_beside(rt, cn->net, first, 0)) {
		unmade(rt, first);
		ok = connect_to(rt, cn, a, &am);
		if (ok) {
			rename_to(rt, first, ka, kb);
		}
	}
	if (!ok) {
		ok = connect(rt, cn, a, b, NULL);
	}
	free(am.a);
	free(ka);
	free(kb);
	return ok;
}

// Joins each decoupling capacitor that stands at its supply pin, of a
// plane's net (decap_at_pin), to the pin: its pad to the pin's pad by a
// track of their own, as wide as the capacitor's neck, routed as any
// connection from pad to pad; each pad has its way to the plane
// besides.  One that finds no way goes without, which pcbcheck(1) notes.
static void decap_tracks(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart && !spent(rt); q++) {
		struct pcb_end e[2];
		struct conn cn = { -1, NAN, 0 };
		char *ka = NULL;
		char *kb = NULL;

		if (!decap_at_pin(rt, q, e)) {
			continue;
		}
		cn.net = pcb_net_of(&rt->b, q, e[0].pad);
		cn.layer = pcb_on_layer(&rt->b, cn.net, e[0], e[1]);
		ka = pcb_pad_key(&rt->b, e[0].part, e[0].pad);
		kb = pcb_pad_key(&rt->b, e[1].part, e[1].pad);
		cn.w = pcb_pads_width(&rt->b, cn.net, e[0], ka, kb);
		if (link_of(rt, cn.net, ka, kb) < 0) {
			connect(rt, &cn, &e[0], &e[1], NULL);
		}
		free(ka);
		free(kb);
	}
}

// The vias of the plane nets, in order, those a statement places
// exactly (exact) first, so the others keep out of their places; with
// join, each pad with no room for its own joins its net's copper that
// has one, and a pad that finds no way is a fault.
static void plane_vias(struct router *rt, const int *order, int join)
{
	for (int pass = 1; pass >= 0; pass--) {
		rt->exact_only = pass;
		for (rt->collect = pass; rt->collect >= 0; rt->collect--) {
			for (size_t o = 0; o < rt->b.nnet; o++) {
				if (rt->b.net[order[o]].plane >= 0) {
					vias(rt, order[o], join);
				} else if (pcb_net_area(&rt->b, order[o])) {
					area_vias(rt, order[o], join);
				}
			}
		}
		rt->collect = 0;
		free(rt->pend);
		rt->pend = NULL;
		rt->npend = 0;
	}
}

int stmt_net(const struct router *rt, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int on = !strcmp(st->w[0], "on");

	if ((!strcmp(st->w[0], "fork") && st->n == FORK_WORDS) ||
	    (!strcmp(st->w[0], "path") && st->n >= 4)) {
		return net_of_name(rt, st->w[1]);
	}
	if (st->n == 4 && (on || !strcmp(st->w[0], "width")) &&
	    pcb_pin(&rt->b, st->w[on ? 2 : 1], &at)) {
		return pcb_net_of(&rt->b, at.part, at.pad);
	}
	return -1;
}

int stmt_here(struct router *rt, const struct pcb_stmt *st, int n)
{
	size_t s = (size_t)(st - rt->b.stmt);
	const char *home = NULL;

	if (!rt->homed[s]) {
		rt->home[s] = pcb_stmt_home(&rt->b, st);
		rt->homed[s] = 1;
	}
	home = rt->home[s];

	if (home) {
		return rt->scope && !strcmp(home, rt->scope);
	}
	return net_in_scope(rt, (size_t)n);
}

// Of a round laid out on the board within a round round it: places the
// vias of the plane pads of parts fixed outside it, as the round round
// it will place them (plane_vias), each that has but one place
// (sole_way), and keeps them and their necks as copper of no connection
// (LATER): obstacles to the tracks the round lays, so it leaves them
// their room.  Nothing is told of them.
static void later_vias(struct router *rt, const int *order)
{
	size_t first = rt->b.nlink;
	int mute = rt->b.mute;
	int failed = rt->b.failed;

	if (!rt->scope || !rt->b.onboard) {
		return;
	}
	rt->later = 1;
	rt->b.mute = 1;
	plane_vias(rt, order, 0);
	rt->b.mute = mute;
	rt->b.failed = failed;
	rt->later = 0;
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link >= (int)first) {
			rt->b.track_[i].link = LATER;
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].link >= (int)first) {
			rt->b.via[i].link = LATER;
		}
	}
	for (size_t l = first; l < rt->b.nlink; l++) {
		free(rt->b.link[l].a);
		free(rt->b.link[l].b);
	}
	rt->b.nlink = first;
}

// Takes the copper later_vias laid off the board.
static void unlater(struct router *rt)
{
	struct pcb *b = &rt->b;
	size_t k = 0;

	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == LATER) {
			free(b->track_[i].xy);
		} else {
			b->track_[k++] = b->track_[i];
		}
	}
	b->ntrack = k;
	k = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		if (b->via[i].link != LATER) {
			b->via[k++] = b->via[i];
		}
	}
	b->nvia = k;
	pcb_index_stale(b);
}

// Puts on the board, as copper of no connection (RESERVED), the copper
// each track statement of the source states that is not laid yet, its
// pins and part placed (of a round laid out alone, parts outside it
// stand in its frame: pcb_read), whatever round lays it: so no via
// placed before it is laid stands on it (pcb(5), track).
static void reserve(struct router *rt)
{
	struct pcb *b = &rt->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		struct pcb_trackst t;
		struct pcb_trackrun *run = NULL;
		size_t nrun = 0;
		char *ka = NULL;
		char *kb = NULL;
		double w = NAN;

		if (strcmp(b->stmt[i].w[0], "track") != 0 ||
		    !pcb_trackst(b, &b->stmt[i], &t, NULL, 0)) {
			continue;
		}
		if (t.net < 0 || b->net[t.net].plane >= 0 ||
		    net_waits(rt, (size_t)t.net) || !b->part[t.part].placed ||
		    !b->part[t.pin[0].part].placed ||
		    !b->part[t.pin[1].part].placed) {
			pcb_free_trackst(&t);
			continue;
		}
		ka = pcb_pad_key(b, t.pin[0].part, t.pin[0].pad);
		kb = pcb_pad_key(b, t.pin[1].part, t.pin[1].pad);
		run = pcb_alloc((t.n + 1) * sizeof *run);
		if (link_of(rt, t.net, ka, kb) < 0 &&
		    pcb_trackst_runs(b, &t, run, &nrun, NULL, 0)) {
			w = pcb_link_width(b, t.net, ka, kb);
		}
		for (size_t r = 0; r < nrun; r++) {
			struct pcb_track tr = { t.net, run[r].layer, RESERVED,
						w,     run[r].xy,    run[r].n };

			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = tr;
			if (r + 1 < nrun) {
				struct pcb_via v = {
					t.net,
					RESERVED,
					run[r].xy[(2 * run[r].n) - 2],
					run[r].xy[(2 * run[r].n) - 1],
					b->via_dia,
					b->via_drill
				};

				b->via = pcb_grow(b->via, b->nvia,
						  sizeof *b->via);
				b->via[b->nvia++] = v;
			}
		}
		free(run);
		free(ka);
		free(kb);
		pcb_free_trackst(&t);
	}
}

// Takes the copper reserve put on the board off it.
static void unreserve(struct router *rt)
{
	struct pcb *b = &rt->b;
	size_t k = 0;

	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == RESERVED) {
			free(b->track_[i].xy);
		} else {
			b->track_[k++] = b->track_[i];
		}
	}
	b->ntrack = k;
	k = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		if (b->via[i].link != RESERVED) {
			b->via[k++] = b->via[i];
		}
	}
	b->nvia = k;
	pcb_index_stale(b);
}

// Tells statement st of tracks, of this round, of net n that waits
// (net_waits), a fault: none of its copper is laid, so it is never
// left untold.  It names a part of the net with no place, if it has one.
static void waits_told(struct router *rt, const struct pcb_stmt *st, int n)
{
	char *all = pcb_words(st->w, st->n);
	const struct pcb_part *p = NULL;

	for (size_t j = 0; !p && j < rt->b.net[n].nend; j++) {
		const struct pcb_part *q =
			&rt->b.part[rt->b.net[n].end[j].part];

		p = q->placed ? NULL : q;
	}
	if (p) {
		pcb_error(&rt->b, st->line,
			  "%s: laid none: its net %s waits for %s (%s), %s",
			  all, rt->b.net[n].name, p->name, pcb_ref(p),
			  p->unplaced ? "of a group left unplaced" :
					"which has no place yet (pcbplace(1))");
	} else {
		pcb_error(&rt->b, st->line,
			  "%s: laid none: its net %s waits for parts of an "
			  "unplaced group",
			  all, rt->b.net[n].name);
	}
	free(all);
}

// Lays the tracks the statements ask for: first those of the track
// statements, exactly (track_stmt); then fork, path, width PIN PIN, on
// LAYER PIN PIN, of every net routed here, in the order of the source;
// of a plane's net, those of on and path; of a net not routed here
// whole, those laid in this round (stmt_here).  A connection that finds
// no way is a fault, and counted for its net; so is a statement of this
// round whose net waits (waits_told).
static void stmt_tracks(struct router *rt)
{
	// The track statements first, exactly as they say: each of this
	// round, and of a net routed here each a block's round laid whose
	// copper did not stay (keep_legal); past the budget each is told.
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };
		struct net_ends ne = { -1, NULL, 0, NULL, 0, NULL, 0 };

		if (strcmp(st->w[0], "track") != 0 || st->n < 3 ||
		    !pcb_pin(&rt->b, st->w[1], &at)) {
			continue;
		}
		ne.net = pcb_net_of(&rt->b, at.part, at.pad);
		if (ne.net < 0 || rt->b.net[ne.net].plane >= 0 ||
		    (!stmt_here(rt, st, ne.net) &&
		     !net_in_scope(rt, (size_t)ne.net))) {
			continue;
		}
		if (net_waits(rt, (size_t)ne.net)) {
			waits_told(rt, st, ne.net);
			continue;
		}
		ne.m = top_ends(rt, ne.net, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		groups(rt, &ne);
		track_stmt(rt, &ne, st);
		rt->slost[ne.net] += ne.lost;
		free(ne.e);
		free(ne.g);
	}
	// In source order, those of the nets a try again lays first
	// (tries) before the rest.
	for (size_t j = 0; j < 2 * rt->b.nstmt && !spent(rt); j++) {
		size_t i = j % rt->b.nstmt;
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int n = stmt_net(rt, st);
		struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 0 };

		if (n < 0 || (rt->first[n] & 1) != (j < rt->b.nstmt) ||
		    !stmt_here(rt, st, n) ||
		    (rt->b.net[n].plane >= 0 && strcmp(st->w[0], "on") != 0 &&
		     strcmp(st->w[0], "path") != 0)) {
			continue;
		}
		if (net_waits(rt, (size_t)n)) {
			waits_told(rt, st, n);
			continue;
		}
		ne.m = top_ends(rt, n, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		groups(rt, &ne);
		if (is_fork(rt, st, n)) {
			fork_net(rt, &ne, st);
		} else {
			path_net(rt, &ne, st);
		}
		rt->slost[n] += ne.lost;
		free(ne.e);
		free(ne.g);
	}
}

// Tells in the layout what the copper of each net is made from now, words,
// for the nets with a pad here.
static void tell_lock(struct router *rt, char **words)
{
	// A round that failed (not one short of time) settles none of the
	// copper it made: each net it laid copper of anew, or that lost a
	// connection, is told unsettled, so the next round lays it anew in
	// the order of the source, not walled by what this one laid.
	unsigned char *unsettled = pcb_alloc(rt->b.nnet + 1);

	memset(unsettled, 0, rt->b.nnet + 1);
	for (size_t l = rt->nkept; rt->b.failed && !rt->over && l < rt->b.nlink;
	     l++) {
		if (rt->b.link[l].net >= 0) {
			unsettled[rt->b.link[l].net] = 1;
		}
	}
	for (size_t k = 0; rt->b.failed && !rt->over && k < rt->b.nnet; k++) {
		unsettled[k] |= rt->slost[k] > 0 || rt->done[k] == 2;
	}
	// The layout tells what the copper is made from now, for the nets
	// with a pad here.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		// An anew statement acts once: the copper made, it is told
		// acted on, and lays nothing anew until it changes.
		if (net_here(rt, k)) {
			words[k] = pcb_net_anewed(&rt->b, k, words[k]);
		}
		if (unsettled[k] && net_here(rt, k)) {
			char *w = pcb_net_unsettled(words[k]);

			free(words[k]);
			words[k] = w;
		}
		for (size_t j = 0; j < rt->b.nnetpad[k]; j++) {
			free(rt->b.netpad[k][j]);
		}
		free((void *)rt->b.netpad[k]);
		free(rt->b.netby[k]);
		rt->b.netby[k] = net_here(rt, k) ? words[k] : NULL;
		if (!net_here(rt, k)) {
			free(words[k]);
		}
		rt->b.netpad[k] = pcb_net_pads(&rt->b, k, &rt->b.nnetpad[k]);
	}
	free(unsettled);
}

// Frees the net of each pad.
static void free_padnet(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		free(rt->padnet[q]);
		free(rt->spot[q]);
	}
	free((void *)rt->padnet);
	free((void *)rt->spot);
	rt->padnet = NULL;
	rt->spot = NULL;
}

// Tells the fault of a round past its budget by the end of its stages
// (stage, the steps done when each ended): the copper made so far is
// kept, the rest left, left nets not tried; the steps of each stage;
// and the two connections that took the most.  What follows the
// stages, the faults and the areas as laid, is not of the budget.
static void over_budget(struct router *rt, size_t left,
			const unsigned long *stage)
{
	char slow[STUCK_LEN] = "";

	if (!rt->over) {
		return;
	}
	for (int k = 0; k < 2 && rt->slow_n[k] > 0; k++) {
		size_t len = strlen(slow);

		(void)snprintf(slow + len, sizeof slow - len,
			       "%s%s took %lu steps", k ? "; " : "",
			       rt->slow[k], rt->slow_n[k]);
	}
	pcb_error(&rt->b, 0,
		  "the round of %s passed its budget of %lu steps, in its "
		  "stage %s (keep %lu steps, vias %lu, statement tracks %lu, "
		  "free connections %lu); %zu connections made of %zu tried "
		  "in %lu steps, %zu nets not routed: a round is to take "
		  "milliseconds: lay out smaller blocks, or say the way (path, "
		  "pass, on) of the connections that search long: %s",
		  rt->scope ? rt->scope : "the board", ROUND_STEPS, rt->over_in,
		  stage[0], stage[1] - stage[0], stage[2] - stage[1],
		  stage[3] - stage[2], rt->made, rt->tried, rt->tried_n, left,
		  *slow ? slow : "none was slow alone");
	// Each pad of a plane's net the stop left with no way to its plane
	// is a fault of its own: a connection lost is never silent.
	for (size_t n = 0; n < rt->b.nnet; n++) {
		for (size_t j = 0;
		     rt->b.net[n].plane >= 0 && j < rt->b.net[n].nend; j++) {
			const struct pcb_end *e = &rt->b.net[n].end[j];
			const struct pcb_part *q = &rt->b.part[e->part];
			char *pkey = NULL;
			int has = 0;

			if (!q->placed || q->outside ||
			    rt->onfrom[e->part][e->pad] ||
			    pin_on_plane(rt, (int)n, *e)) {
				continue;
			}
			pkey = pcb_pad_key(&rt->b, e->part, e->pad);
			has = has_link(rt, (int)n, pkey, 1);
			free(pkey);
			if (!has) {
				pcb_error(&rt->b, 0,
					  "net %s: %s.%s (%s) is not joined to "
					  "its plane: the round stopped before "
					  "its via",
					  rt->b.net[n].name, q->name,
					  q->fp->pad[e->pad].name, pcb_ref(q));
			}
		}
	}
}

// Makes each net with a pad on a part of the round that has no place
// (pcbplace found it no room, or nothing placed it) wait, as for a part
// not placed yet: none of it is routed, and its copper leaves the layout.
// Such parts are one fault, naming the first and how many more, each
// told once over the rounds.
static void no_place(struct router *rt)
{
	long first = -1;
	size_t more = 0;

	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];
		int told = 0;

		if (!p->fp || p->placed ||
		    (rt->scope && !of_group(p->name, rt->scope))) {
			continue;
		}
		for (size_t k = 0; k < rt->b.nnet; k++) {
			for (size_t j = 0; j < rt->b.net[k].nend; j++) {
				if (rt->b.net[k].end[j].part == q) {
					rt->b.net[k].waits = 1;
				}
			}
		}
		for (size_t i = 0; i < rt->all->ntold; i++) {
			told = told || !strcmp(rt->all->told[i], p->name);
		}
		if (told) {
			continue;
		}
		rt->all->told = (char **)pcb_grow((void *)rt->all->told,
						  rt->all->ntold,
						  sizeof *rt->all->told);
		rt->all->told[rt->all->ntold++] = pcb_strdup(p->name);
		more += first >= 0;
		first = first < 0 ? (long)q : first;
	}
	if (first >= 0 && !more) {
		const struct pcb_part *p = &rt->b.part[first];

		pcb_error(&rt->b, 0,
			  "%s (%s) has no place: the nets of its pads wait "
			  "for it, not routed; place it (pcbplace(1))",
			  p->name, pcb_ref(p));
	} else if (first >= 0) {
		const struct pcb_part *p = &rt->b.part[first];

		pcb_error(&rt->b, 0,
			  "%s (%s) and %zu more parts have no place: the nets "
			  "of their pads wait for them, not routed; place them "
			  "(pcbplace(1))",
			  p->name, pcb_ref(p), more);
	}
}

int named(char **list, size_t n, const char *name)
{
	for (size_t i = 0; i < n; i++) {
		if (!strcmp(list[i], name)) {
			return 1;
		}
	}
	return 0;
}

// The first word a hint the round lays its net without is given.
static char hint_off_word[] = "unmet";

// Whether the round lays hint st of net k: a path or on LAYER PIN PIN
// in the round of its tracks (stmt_here), a pass or on LAYER NET in any
// of its net.
static int hint_here(struct router *rt, const struct pcb_stmt *st, long k)
{
	const char *home = NULL;

	if (stmt_net(rt, st) < 0) {
		return 1;
	}
	home = pcb_stmt_home(&rt->b, st);
	return home ? rt->scope && !strcmp(home, rt->scope) :
		      net_in_scope(rt, (size_t)k);
}

// Whether the layout's unmet mark of hint st of net k (pcb_unmet)
// stands: made by this round, which lays the hint, with the net's
// statements as they are (pcb_net_restated, words the words of each
// net now) and no anew statement of it not acted on, its pads where
// they were (pcb_net_moved).  Else the hint is tried again.
static int unmet_stands(struct router *rt, const struct pcb_stmt *st, long k,
			char **words)
{
	const char *by = rt->b.netby[k];

	return pcb_unmet(&rt->b, st) && hint_here(rt, st, k) &&
	       !pcb_net_restated(by, words[k]) &&
	       !pcb_net_anew(&rt->b, (size_t)k, by) &&
	       !pcb_net_moved(&rt->b, (size_t)k);
}

// Takes off the hints (pass, path, on) of each net a try lays without
// them (tries), and those the layout marks unmet where the mark stands
// (unmet_stands, words the words of each net now): the round lays the
// net as if they were not there.
static void hints_off(struct router *rt, char **words)
{
	rt->hint_w0 =
		(char **)pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->hint_w0);
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		struct pcb_stmt *st = &rt->b.stmt[i];
		long k = pcb_hint_net(&rt->b, st);
		char line[24];

		(void)snprintf(line, sizeof line, "%d", st->line);
		if (k >= 0 && (named(rt->all->loose, rt->all->nloose, line) ||
			       unmet_stands(rt, st, k, words))) {
			rt->hint_w0[i] = st->w[0];
			st->w[0] = hint_off_word;
		}
	}
}

// Whether a link of net n joins pins a and c (keys), either way, with a
// track on layer ly (-1 any) or, ly -1, at all.
static int pins_joined(const struct router *rt, int n, const char *a,
		       const char *c, int ly)
{
	for (size_t l = 0; a && c && l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net != n || !((!strcmp(k->a, a) && !strcmp(k->b, c)) ||
				     (!strcmp(k->a, c) && !strcmp(k->b, a)))) {
			continue;
		}
		if (ly < 0) {
			return 1;
		}
		for (size_t i = 0; i < rt->b.ntrack; i++) {
			if (rt->b.track_[i].link == (long)l &&
			    rt->b.track_[i].layer == ly) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the copper of net n breaks hint st, put back: runs in its
// pass strip, off its on layer, or leaves two pins of its path in turn
// unjoined.
static int hint_broken(struct router *rt, const struct pcb_stmt *st, int n)
{
	struct pcb *b = &rt->b;
	int broken = 0;

	if (!strcmp(st->w[0], "pass")) {
		struct pcb_closed *keep = b->closed;
		size_t nkeep = b->nclosed;

		b->closed = NULL;
		b->nclosed = 0;
		(void)pcb_closed_one(b, st);
		for (size_t i = 0; b->nclosed && !broken && i < b->ntrack;
		     i++) {
			const struct pcb_track *t = &b->track_[i];

			for (size_t j = 1; t->net == n && !broken && j < t->n;
			     j++) {
				broken = pcb_in_closed(b, n, t->layer,
						       &t->xy[(2 * j) - 2],
						       t->w / 2, NULL) != NULL;
			}
		}
		for (size_t i = 0; i < b->nclosed; i++) {
			free(b->closed[i].by);
		}
		free(b->closed);
		b->closed = keep;
		b->nclosed = nkeep;
	} else if (!strcmp(st->w[0], "on") && st->n == 3) {
		int ly = pcb_layer(b, st->w[1]);

		for (size_t i = 0; !broken && i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];

			broken = t->net == n && t->layer != ly &&
				 t->link >= 0 &&
				 strcmp(b->link[t->link].b, "via") != 0;
		}
	} else {
		int on = !strcmp(st->w[0], "on");

		for (int j = 2; !broken && j + 1 < st->n; j++) {
			char *a = pin_key(rt, st->w[j]);
			char *c = pin_key(rt, st->w[j + 1]);

			broken = !pins_joined(rt, n, a, c,
					      on ? pcb_layer(b, st->w[1]) : -1);
			free(a);
			free(c);
		}
	}
	return broken;
}

// Whether pin w names pad e: a pad of its pin.
static int pin_is(const struct router *rt, const char *w,
		  const struct pcb_end *e)
{
	struct pcb_end at = { 0, 0 };
	const struct fp *f = rt->b.part[e->part].fp;

	return f && pcb_pin(&rt->b, w, &at) && at.part == e->part &&
	       !strcmp(f->pad[at.pad].name, f->pad[e->pad].name);
}

// Whether hint st of net k is in the way of a connection told lost or
// with no way: a pass or an on LAYER NET of its net; a path or an on
// LAYER PIN PIN naming a pad of it.
static int hint_in_way(const struct router *rt, const struct pcb_stmt *st,
		       long k)
{
	int pins = !strcmp(st->w[0], "path") ||
		   (!strcmp(st->w[0], "on") && st->n == 4);

	for (size_t f = 0; f < rt->nfailed_at; f++) {
		const struct pcb_end *e = &rt->failed_at[f];

		if (pcb_net_of(&rt->b, e->part, e->pad) != k) {
			continue;
		}
		if (!pins) {
			return 1;
		}
		for (int j = 2; j < st->n; j++) {
			if (pin_is(rt, st->w[j], e)) {
				return 1;
			}
		}
	}
	return 0;
}

// Writes to the file of the tries (across) the line of each hint in
// force in the way of a connection told lost or with no way
// (hint_in_way): the hints a try may lay without.
static void hinted(struct router *rt)
{
	if (!rt->all->hinted || !rt->b.failed) {
		return;
	}
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		long k = rt->hint_w0[i] ? -1 : pcb_hint_net(&rt->b, st);

		if (k >= 0 && net_here(rt, (size_t)k) &&
		    hint_in_way(rt, st, k)) {
			(void)fprintf(rt->all->hinted, "%d\n", st->line);
		}
	}
	(void)fflush(rt->all->hinted);
}

// Whether net n, its copper all taken up, routes whole on layer ly as
// on LAYER NET has it: tried in a process of its own, on trial, so the
// round's own copper stays as it is.
static int routes_on(struct router *rt, int n, int ly)
{
	pid_t pid = 0;
	int ws = 0;

	(void)fflush(stdout);
	(void)fflush(stderr);
	pid = fork();
	if (pid < 0) {
		return 0;
	}
	if (pid == 0) {
		static char on[] = "on";
		struct pcb_stmt st = { NULL, 3, 0 };
		int ok = 0;

		rt->b.mute = 1;
		st.w = (char **)pcb_alloc(4 * sizeof *st.w);
		st.w[0] = on;
		st.w[1] = rt->b.layer[ly].name;
		st.w[2] = rt->b.net[n].name;
		rt->b.stmt =
			pcb_grow(rt->b.stmt, rt->b.nstmt, sizeof *rt->b.stmt);
		rt->b.stmt[rt->b.nstmt++] = st;
		for (size_t l = 0; l < rt->b.nlink; l++) {
			if (rt->b.link[l].net == n) {
				rip(rt, n, (long)l);
			}
		}
		rt->done[n] = 0;
		rt->trial = 1;
		ok = route_net(rt, n, 1);
		_exit(ok ? 0 : 1);
	}
	return waitpid(pid, &ws, 0) == pid && WIFEXITED(ws) &&
	       WEXITSTATUS(ws) == 0;
}

// Of each net here, of signals and with no on LAYER NET, that found no
// way: whether it routes whole on the other outer layer (routes_on);
// if so, a note says which on statement routes it.  The router chooses
// no layer itself.
static void layer_hints(struct router *rt)
{
	int last = (int)rt->b.nlayer - 1;

	if (!rt->b.failed || rt->over || rt->b.mute || last <= 0) {
		return;
	}
	for (size_t k = 0; k < rt->b.nnet && !spent(rt); k++) {
		struct pcb_end *e = NULL;
		size_t m = 0;
		int stated = 0;

		if (rt->done[k] != 2 || rt->b.net[k].plane >= 0 ||
		    !net_here(rt, k)) {
			continue;
		}
		for (size_t i = 0; !stated && i < rt->b.nstmt; i++) {
			const struct pcb_stmt *st = &rt->b.stmt[i];

			stated = !strcmp(st->w[0], "on") && st->n == 3 &&
				 !strcmp(st->w[2], rt->b.net[k].name);
		}
		m = top_ends(rt, (int)k, &e);
		if (!stated && m >= 2) {
			int ly = pcb_on_layer(&rt->b, (int)k, e[0], e[1]) == 0 ?
					 last :
					 0;

			if (routes_on(rt, (int)k, ly)) {
				(void)fprintf(stderr,
					      "%s: note: net %s: on %s %s "
					      "routes it whole\n",
					      rt->b.file, rt->b.net[k].name,
					      rt->b.layer[ly].name,
					      rt->b.net[k].name);
			}
		}
		free(e);
	}
}

// Puts back the hints the round laid without (hints_off), and tells
// each it lays (hint_here) that its net's copper breaks: a warning, and
// its mark in the words of the net (pcb_net_unmet), so the next round
// lays the net without it.
static void hints_told(struct router *rt, char **words)
{
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		struct pcb_stmt *st = &rt->b.stmt[i];
		long k = 0;
		char *w = NULL;

		if (!rt->hint_w0[i]) {
			continue;
		}
		st->w[0] = rt->hint_w0[i];
		k = pcb_hint_net(&rt->b, st);
		if (k < 0 || !net_here(rt, (size_t)k) ||
		    !hint_here(rt, st, k) || !hint_broken(rt, st, (int)k)) {
			continue;
		}
		w = pcb_words(st->w, st->n);
		(void)fprintf(stderr,
			      "%s:%d: warning: %s: net %s finds no way with "
			      "it, and is laid without it\n",
			      rt->b.file, st->line, w, rt->b.net[k].name);
		free(w);
		words[k] = pcb_net_unmet(words[k], st);
	}
}

// One pass: the copper of the group (the board, for NULL), from its
// section of the layout read from in; the whole layout written to out.
// Which connections keep their copper, into kept: of a net made by the
// same statements (not fresh), their pads where they were, their widths
// as they were and their copper clear of the pads; the connections from
// ours on, a block's, kept as its layout has them; none with a via that
// has lost its room.
static int pass(const struct pcb_run *r)
{
	struct router *rt = pcb_alloc(sizeof *rt);
	char **words = NULL;
	size_t nfresh = 0;
	size_t ours = 0;
	size_t left = 0;
	int *fresh = NULL;
	int *order = NULL;
	int status = 0;
	int vias_made = 0;
	double stage[4] = { 0, 0, 0, 0 };
	unsigned long steps[4] = { 0, 0, 0, 0 };

	rt->t0 = cpu();
	rt->stage = "keep";
	rt->all = r->ctx;
	rt->lib = r->lib;
	rt->scope = r->group;
	rt->cell = CELL;
	rt->crossed = -1;
	rt->cross_to = -1;
	pcb_read(&rt->b, r->file, r->lib, r->in, rt->scope);
	if (!rt->scope && rt->b.loose) {
		// Laid out in one go: the board's round is not routed.
		pcb_write_lock(&rt->b, r->out);
		pcb_free(&rt->b);
		free(rt);
		return 1;
	}
	// The words of each net's statements, before any hint is off.
	words = (char **)pcb_alloc((rt->b.nnet + 1) * sizeof *words);
	for (size_t k = 0; k < rt->b.nnet; k++) {
		words[k] = pcb_net_words(&rt->b, k);
	}
	hints_off(rt, words);
	no_place(rt);
	rt->onfrom = pcb_on_table(&rt->b);
	stmt_lines(rt);
	rt->padnet = (int **)pcb_alloc((rt->b.npart + 1) * sizeof *rt->padnet);
	rt->spot = (struct pcb_spot **)pcb_alloc((rt->b.npart + 1) *
						 sizeof *rt->spot);
	ours = block_copper(rt, words);
	rt->ours = ours;
	twins(rt, ours);
	for (size_t q = 0; q < rt->b.npart; q++) {
		size_t np = rt->b.part[q].fp ? rt->b.part[q].fp->npad : 0;

		rt->padnet[q] = pcb_alloc((np + 1) * sizeof **rt->padnet);
		rt->spot[q] = pcb_alloc((np + 1) * sizeof **rt->spot);
		for (size_t k = 0; k < np; k++) {
			rt->padnet[q][k] = pcb_net_of(&rt->b, q, k);
			if (rt->b.part[q].placed) {
				pcb_spot(&rt->b, &rt->b.part[q], k,
					 &rt->spot[q][k]);
			}
		}
	}
	pcb_closed(&rt->b);
	pcb_regions(&rt->b, !rt->scope);
	pcb_index_build(&rt->b);
	rt->told = pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->told);
	rt->home =
		(const char **)pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->home);
	rt->homed = pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->homed);
	memset(rt->told, 0, (rt->b.nstmt + 1) * sizeof *rt->told);
	rt->done = pcb_alloc(rt->b.nnet + 1);
	rt->slost = pcb_alloc((rt->b.nnet + 1) * sizeof *rt->slost);
	fresh = pcb_alloc((rt->b.nnet + 1) * sizeof *fresh);
	rt->first = pcb_alloc(rt->b.nnet + 1);
	order = pcb_alloc((rt->b.nnet + 1) * sizeof *order);
	for (size_t k = 0; k < rt->b.nnet; k++) {
		fresh[k] =
			pcb_net_stale(&rt->b, k, rt->b.netby[k], words[k]) ||
			named(rt->all->anew, rt->all->nanew, rt->b.net[k].name);
		rt->first[k] =
			(unsigned char)(named(rt->all->first, rt->all->nfirst,
					      rt->b.net[k].name) |
					(fresh[k] && named(rt->all->anew,
							   rt->all->nanew,
							   rt->b.net[k].name) ?
						 2 :
						 0));
	}
	doubled_nets(rt, fresh, ours);
	rt->nkept = rt->b.nlink;
	rt->kept = pcb_alloc((rt->nkept + 1) * sizeof *rt->kept);
	rt->square = pcb_alloc(rt->nkept + 1);
	rt->was = pcb_alloc((rt->nkept + 1) * sizeof *rt->was);
	rt->why = (char **)pcb_alloc((rt->nkept + 1) * sizeof *rt->why);
	for (size_t l = 0; l < rt->nkept; l++) {
		rt->was[l] = rt->b.link[l].net;
		rt->why[l] = NULL;
	}
	keep_links(rt, fresh, ours);
	do {
		twin_way(rt);
		keep_forks(rt);
		keep_pairs(rt);
		keep_tees(rt);
		rip_fresh(rt);
	} while (keep_legal(rt));
	drop_aside(rt);
	outer_copper(rt);
	net_order(rt, order);
	stage[0] = cpu();
	steps[0] = rt->steps;
	rt->stage = "vias";
	decap_tracks(rt);
	reserve(rt);
	plane_vias(rt, order, 0);
	later_vias(rt, order);
	unreserve(rt);
	vias_made = !spent(rt);
	stage[1] = cpu();
	steps[1] = rt->steps;
	rt->stage = "statement tracks";
	stmt_tracks(rt);
	stage[2] = cpu();
	steps[2] = rt->steps;
	rt->stage = "free connections";
	zone_joins(rt);
	left = route_all(rt, order);
	zone_recheck(rt);
	plane_vias(rt, order, 1);
	reshape(rt);
	tidy(rt);
	widen_necks(rt);
	lost_faults(rt);
	(void)spent(rt);
	stage[3] = cpu();
	steps[3] = rt->steps;
	if (vias_made) {
		by_faults(rt);
	}
	region_faults(rt);
	unzone(rt);
	for (size_t l = rt->nkept; l < rt->b.nlink; l++) {
		nfresh += rt->b.link[l].net >= 0;
	}
	hinted(rt);
	layer_hints(rt);
	hints_told(rt, words);
	tell_lock(rt, words);
	over_budget(rt, left, steps);
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: %zu connections made anew\n",
			      rt->b.file, nfresh);
		(void)fprintf(stderr,
			      "%s: the round of %s took %.3f s CPU, %lu "
			      "steps\n",
			      rt->b.file, rt->scope ? rt->scope : "the board",
			      cpu() - rt->t0, rt->steps);
		(void)fprintf(stderr,
			      "%s: its stages: keep %.3f s, vias %.3f s, "
			      "statement tracks %.3f s, free connections "
			      "%.3f s, of it areas poured %.3f s\n",
			      rt->b.file, stage[0] - rt->t0,
			      stage[1] - stage[0], stage[2] - stage[1],
			      stage[3] - stage[2], rt->poured);
	}
	unlater(rt);
	pcb_write_lock(&rt->b, r->out);
	status = rt->b.failed;
	free_padnet(rt);
	free(fresh);
	free(order);
	free((void *)words);
	free(rt->kept);
	free(rt->square);
	for (size_t l = 0; l < rt->nkept; l++) {
		free(rt->why[l]);
	}
	free((void *)rt->why);
	free(rt->was);
	free(rt->owner);
	free(rt->twin);
	free(rt->own);
	free(rt->outer_track);
	free(rt->outer_via);
	free(rt->later_track);
	free(rt->later_via);
	free(rt->told);
	free((void *)rt->home);
	free(rt->homed);
	free(rt->done);
	free(rt->slost);
	free(rt->first);
	free((void *)rt->hint_w0);
	free(rt->failed_at);
	free(rt->guard);
	for (size_t n = 0; rt->zg && n < rt->b.nnet; n++) {
		free(rt->zg[n]);
	}
	free((void *)rt->zg);
	free(rt->zneed);
	pcb_free_on_table(&rt->b, rt->onfrom);
	free((void *)rt->by);
	free(rt->line);
	pcb_index_free(&rt->b);
	pcb_free(&rt->b);
	free(rt);
	return status;
}

// Adds the name of n bytes at w to list, if new; returns 1 if added.
static int add_name(char ***list, size_t *n, const char *w, size_t len)
{
	char *name = NULL;

	if (!len) {
		return 0;
	}
	name = pcb_alloc(len + 1);
	memcpy(name, w, len);
	for (size_t i = 0; i < *n; i++) {
		if (!strcmp((*list)[i], name)) {
			free(name);
			return 0;
		}
	}
	*list = xrealloc((void *)*list, (*n + 1) * sizeof **list);
	(*list)[(*n)++] = name;
	return 1;
}

// Adds to the connections of the first try that found no way that of
// the fault whose net's name starts at w and whose words after no way
// from start at p: NET: A to B, its words up to the layer.
static void noway_name(struct across *all, const char *w, const char *p)
{
	const char *on = strstr(p, " on ");
	size_t nw = strcspn(w, ": ");
	size_t np = on ? (size_t)(on - p) : strcspn(p, ",;:\n");
	char *s = pcb_alloc(nw + np + 3);

	(void)sprintf(s, "%.*s: %.*s", (int)nw, w, (int)np, p);
	(void)add_name(&all->noway, &all->nnoway, s, strlen(s));
	free(s);
}

// Reads the faults a try told, from their copy flt (pcb_fault_copy),
// not from its stderr, which holds its verbose lines too (tries):
// counts the lines that are neither notes nor warnings; adds the net of
// each connection that found no way or was not laid (net NAME:) to
// first, and it and what stood in its way (in the way: NAME, a track of
// NAME) to anew; of the first try (t 0), each connection with no way
// to noway.  Returns the count; *grew 1 if a name was added.
static size_t try_faults(FILE *flt, struct across *all, int t, int *grew,
			 int *lgrew)
{
	char line[4096];
	size_t faults = 0;

	rewind(flt);
	while (fgets(line, sizeof line, flt)) {
		const char *w = strstr(line, ": net ");
		const char *in = strstr(line, "in the way: ");
		const char *trk = strstr(line, "a track of ");

		if (strstr(line, ": note") || strstr(line, "warning")) {
			continue;
		}
		faults++;
		if (w && strstr(line, ": no way from ")) {
			const char *p = strstr(line, ": no way from ") +
					strlen(": no way from ");

			*grew |= add_name(&all->stitch, &all->nstitch, p,
					  strcspn(p, " ;\n"));
		}
		if (w && t == 0 && strstr(line, ": no way from ")) {
			noway_name(all, w + strlen(": net "),
				   strstr(line, ": no way from ") +
					   strlen(": no way from "));
		}
		if (!w || (!in && !trk && !strstr(line, "not laid"))) {
			continue;
		}
		w += strlen(": net ");
		*grew |= add_name(&all->first, &all->nfirst, w,
				  strcspn(w, ": "));
		*grew |= add_name(&all->anew, &all->nanew, w, strcspn(w, ": "));
		if (in) {
			in += strlen("in the way: ");
			*grew |= add_name(&all->anew, &all->nanew, in,
					  strcspn(in, ";, \n"));
		}
		if (trk) {
			trk += strlen("a track of ");
			*grew |= add_name(&all->anew, &all->nanew, trk,
					  strcspn(trk, ";, \n"));
		}
	}
	// The hints in the way of what found no way, from the second try
	// on, are left out in the next.
	rewind(all->hinted);
	while (t >= 1 && fgets(line, sizeof line, all->hinted)) {
		*lgrew |= add_name(&all->loose, &all->nloose, line,
				   strcspn(line, "\n"));
	}
	return faults;
}

// Copies f from its start to the stream to.
static void copy_out(FILE *f, FILE *to)
{
	char buf[BUFSIZ];
	size_t n = 0;

	rewind(f);
	while ((n = fread(buf, 1, sizeof buf, f)) > 0) {
		if (fwrite(buf, 1, n, to) != n) {
			pcb_die("cannot write the layout");
		}
	}
	(void)fflush(to);
}

// A file of a try, temporary.
static FILE *try_file(void)
{
	FILE *f = tmpfile();

	if (!f) {
		pcb_die("cannot make a file for a try");
	}
	return f;
}

// Routes the round, and, while connections find no way, tries again,
// up to TRIES times: the nets that found none laid first (in source
// order among them, statements and the rest), their copper and the
// copper of the nets in their way laid anew after them.  Each try runs
// from the same layout read, in a process of its own; the one with the
// fewest faults (the first of them) is written, with its faults; a
// try that does no better than the best before it is the last.
// Returns its status.
static int tries(struct pcb_run *r)
{
	struct across *all = r->ctx;
	char *buf = NULL;
	size_t len = 0;
	FILE *mem = open_memstream(&buf, &len);
	FILE *best_out = NULL;
	FILE *best_err = NULL;
	size_t best = (size_t)-1;
	int status = 0;
	int won = 0;

	if (!mem) {
		pcb_die("cannot hold the layout");
	}
	if (r->in) {
		copy_out(r->in, mem);
	}
	(void)fclose(mem);
	for (int t = 0; t < TRIES; t++) {
		FILE *out = try_file();
		FILE *err = try_file();
		FILE *hint = try_file();
		FILE *flt = try_file();
		int grew = 0;
		int lgrew = 0;
		int better = 0;
		int ws = 0;
		pid_t pid = 0;
		size_t faults = 0;

		all->hinted = hint;
		(void)fflush(stdout);
		(void)fflush(stderr);
		pid = fork();
		if (pid < 0) {
			pcb_die("cannot fork a try");
		}
		if (pid == 0) {
			int st = 0;

			(void)dup2(fileno(out), 1);
			(void)dup2(fileno(err), 2);
			if (r->in) {
				r->in = len ? fmemopen(buf, len, "r") :
					      fopen("/dev/null", "r");
			}
			pcb_fault_copy(flt);
			st = pcb_round(r, pass);
			(void)fflush(flt);
			(void)fflush(stdout);
			(void)fflush(stderr);
			_exit(st);
		}
		if (waitpid(pid, &ws, 0) < 0 || !WIFEXITED(ws)) {
			// A try that crashed: its faults, and the signal.
			copy_out(err, stderr);
			(void)fclose(out);
			(void)fclose(err);
			(void)fclose(hint);
			(void)fclose(flt);
			all->hinted = NULL;
			if (best_out) {
				(void)fclose(best_out);
				(void)fclose(best_err);
			}
			free(buf);
			return 128 + (WIFSIGNALED(ws) ? WTERMSIG(ws) : 0);
		}
		faults = WEXITSTATUS(ws) ?
				 try_faults(flt, all, t, &grew, &lgrew) :
				 0;
		better = best == (size_t)-1 || faults < best;
		(void)fclose(hint);
		(void)fclose(flt);
		all->hinted = NULL;
		if (better) {
			if (best_out) {
				(void)fclose(best_out);
				(void)fclose(best_err);
			}
			best_out = out;
			best_err = err;
			best = faults;
			status = WEXITSTATUS(ws);
			won = t;
		} else {
			(void)fclose(out);
			(void)fclose(err);
		}
		// A try that does better than none before it ends the tries:
		// each pours the areas anew, the most of a round's time.
		// A try that did no better ends the tries, but that one laid in
		// a new order (the second) whose hints in the way of what found
		// no way it leaves out in the next.
		if (!status || (!(grew && better) && !lgrew)) {
			break;
		}
	}
	copy_out(best_err, stderr);
	if (won) {
		(void)fprintf(stderr,
			      "%s: note: in source order connections found "
			      "no way",
			      r->file);
		for (size_t i = 0; i < all->nnoway; i++) {
			(void)fprintf(stderr, "%s%s", i ? "; " : " (",
				      all->noway[i]);
		}
		(void)fprintf(stderr,
			      "%s; try %d of the round laid their nets first:",
			      all->nnoway ? ")" : "", won + 1);
		for (size_t i = 0; i < all->nfirst; i++) {
			(void)fprintf(stderr, " %s", all->first[i]);
		}
		(void)fprintf(stderr, "\n");
	}
	copy_out(best_out, stdout);
	(void)fclose(best_out);
	(void)fclose(best_err);
	free(buf);
	return status;
}

int main(int argc, char **argv)
{
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 0 };
	struct across all = { 0 };
	struct pcb_run r = { NULL, &lib, NULL, NULL, stdout, &all };
	int i = 1;
	const char *usage = "usage: pcbroute [-v] [-L LIB]... GROUP "
			    "board.pcb [LAYOUT] > new.layout";
	int failed = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-v")) {
			all.verbose = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	pcb_round_args(&r, argc, argv, i, usage);
	failed = tries(&r);
	if (r.in && r.in != stdin) {
		(void)fclose(r.in);
	}
	pcb_free_lib(&lib);
	for (size_t k = 0; k < all.ntold; k++) {
		free(all.told[k]);
	}
	free((void *)all.told);
	free(all.trk);
	for (size_t k = 0; k < all.nfirst; k++) {
		free(all.first[k]);
	}
	free((void *)all.first);
	for (size_t k = 0; k < all.nanew; k++) {
		free(all.anew[k]);
	}
	free((void *)all.anew);
	for (size_t k = 0; k < all.nloose; k++) {
		free(all.loose[k]);
	}
	free((void *)all.loose);
	for (size_t k = 0; k < all.nstitch; k++) {
		free(all.stitch[k]);
	}
	free((void *)all.stitch);
	for (size_t k = 0; k < all.nnoway; k++) {
		free(all.noway[k]);
	}
	free((void *)all.noway);
	return failed;
}
