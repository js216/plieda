// SPDX-License-Identifier: GPL-3.0-only
// routekeep.c -- The copper kept from the layout, a block's too
// Copyright (c) 2026 Jakob Kastelic

#include "pcbroute.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The line of a pad by its key among lines (the layout's, or the pads'
// as they stand), or NULL.
static const char *pad_line(char **lines, size_t n, const char *key)
{
	size_t len = strlen(key);

	for (size_t i = 0; i < n; i++) {
		if (!strncmp(lines[i], key, len) && lines[i][len] == ' ') {
			return lines[i];
		}
	}
	return NULL;
}

// Whether the vias of connection l, of a plane's net, each stand in a
// region of the plane still; the via of a pad that the track of an on
// statement joins need not.
static int link_in_region(const struct router *rt, long l)
{
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		size_t k = 0;
		long q = v->link == l ?
				 part_of_key(rt, v->net, rt->b.link[l].a, &k) :
				 -1;

		if (q >= 0 && rt->b.net[v->net].plane >= 0 &&
		    !rt->onfrom[q][k] &&
		    !pcb_region_at(&rt->b, v->net, -1, v->x, v->y,
				   (v->dia / 2) - SNAP)) {
			return 0;
		}
	}
	return 1;
}

// Whether connection l, a neck, is laid narrower than its width w as it
// may be (pcb_neck_narrowed), as wide as its connection says.
static int kept_narrowed(const struct router *rt, long l, double w)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link == l) {
			return fabs(t->w - rt->b.link[l].w) < SAME &&
			       pcb_neck_narrowed(&rt->b, t, w, !alone(rt));
		}
	}
	return 0;
}

// Whether connection l of net n may be kept: its pads where they stood
// (now, as the layout tells them) and its width what the statements give
// now, of a neck or narrowed as it may be (kept_narrowed).
static int keep_link(struct router *rt, long l, char **now, size_t nnow)
{
	const struct pcb_link *k = &rt->b.link[l];
	int n = k->net;
	int to_pad = !pcb_is_neck(&rt->b, l);
	const char *a0 = pad_line(rt->b.netpad[n], rt->b.nnetpad[n], k->a);
	const char *a1 = pad_line(now, nnow, k->a);
	size_t pad = 0;
	long q = part_of_key(rt, n, k->a, &pad);
	struct pcb_end e = { 0, 0 };
	double w = NAN;

	if (!a0 || !a1 || strcmp(a0, a1) != 0 || q < 0) {
		return 0;
	}
	if (to_pad) {
		const char *b0 =
			pad_line(rt->b.netpad[n], rt->b.nnetpad[n], k->b);
		const char *b1 = pad_line(now, nnow, k->b);

		if (!b0 || !b1 || strcmp(b0, b1) != 0) {
			return 0;
		}
	}
	e.part = (size_t)q;
	e.pad = pad;
	w = to_pad ? pcb_pads_width(&rt->b, n, e, k->a, k->b) :
		     pcb_neck_width(&rt->b, e.part, e.pad, n);
	return fabs(w - k->w) < SAME || (!to_pad && kept_narrowed(rt, l, w));
}

double size_of(const struct router *rt, int n)
{
	double x0 = BIG;
	double y0 = BIG;
	double x1 = -BIG;
	double y1 = -BIG;

	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		struct pcb_spot s;

		pcb_spot(&rt->b, &rt->b.part[rt->b.net[n].end[j].part],
			 rt->b.net[n].end[j].pad, &s);
		x0 = fmin(x0, s.x);
		y0 = fmin(y0, s.y);
		x1 = fmax(x1, s.x);
		y1 = fmax(y1, s.y);
	}
	return (x1 - x0) + (y1 - y0) + (double)rt->b.net[n].nend;
}

// Whether block statement s is in scope and held by no other block.
static int top_block(const struct router *rt, size_t s)
{
	const struct pcb_stmt *st = &rt->b.stmt[s];

	if (st->n != 2 || strcmp(st->w[0], "block") != 0 ||
	    (rt->scope && !of_group(st->w[1], rt->scope))) {
		return 0;
	}
	for (size_t o = 0; o < rt->b.nstmt; o++) {
		const struct pcb_stmt *ot = &rt->b.stmt[o];

		if (o != s && !strcmp(ot->w[0], "block") && ot->n == 2 &&
		    of_group(st->w[1], ot->w[1]) &&
		    (!rt->scope || of_group(ot->w[1], rt->scope))) {
			return 0;
		}
	}
	return 1;
}

// Whether signal net n is routed with the block of the group laid out
// on the board, in no other block: a pad of it on the group, the others
// on parts fixed outside it of no block.
static int routed_on_board(const struct router *rt, int n, const char *group)
{
	int own = 0;

	if (rt->b.net[n].plane >= 0 || !pcb_fixed_in(&rt->b, group) ||
	    pcb_block_stmt(&rt->b, group) >= 0) {
		return 0;
	}
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		size_t k = rt->b.net[n].end[j].part;
		const struct pcb_stmt *st = pcb_placed_by(&rt->b, k);

		if (of_group(rt->b.part[k].name, group)) {
			own = 1;
		} else if (!st || strcmp(st->w[0], "fix") != 0 ||
			   pcb_block_stmt(&rt->b, rt->b.part[k].name) >= 0) {
			return 0;
		}
	}
	return own;
}

// Whether net n has every pad on the group.
static int net_within(const struct router *rt, int n, const char *group)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		if (!of_group(rt->b.part[rt->b.net[n].end[j].part].name,
			      group)) {
			return 0;
		}
	}
	return 1;
}

// Whether connection l has a twin in the block's layout lk: of its net,
// from and to the same pads.
static int in_block_lock(const struct router *rt, const struct pcb *lk,
			 size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t j = 0; j < lk->nlink; j++) {
		const struct pcb_link *o = &lk->link[j];

		if (o->net == k->net && o->tee == k->tee &&
		    !strcmp(o->a, k->a) && !strcmp(o->b, k->b)) {
			return 1;
		}
	}
	return 0;
}

// Takes the connections before first that the layout had of the block of
// the group, lk its own layout, off the board: of a net it routes, whole
// on it or routed on the board, that its layout has no twin of.  One its
// layout has too (the via of a pad, a connection the round made in place
// of the block's) is its twin (twins), and goes only if the block's is
// kept.  A connection of a net to a port, between two of its pads, is
// routed in the round of the group round the block, and stays.
static void rip_block(struct router *rt, const struct pcb *lk,
		      const char *group, size_t first)
{
	for (size_t l = 0; l < first; l++) {
		int n = rt->b.link[l].net;

		if (n >= 0 &&
		    (routed_on_board(rt, n, group) ||
		     net_within(rt, n, group)) &&
		    !in_block_lock(rt, lk, l)) {
			rip(rt, n, (long)l);
		}
	}
}

// Takes in the copper of connection l of the block's layout lk, as
// connection nl, moved by mv.
static void copy_link(struct router *rt, const struct pcb *lk, size_t l,
		      struct pcb_pt mv)
{
	long nl = pcb_add_link(&rt->b, lk->link[l].net, lk->link[l].a,
			       lk->link[l].b, lk->link[l].w);

	rt->b.link[nl].tee = lk->link[l].tee;
	rt->b.link[nl].at.x = lk->link[l].at.x + mv.x;
	rt->b.link[nl].at.y = lk->link[l].at.y + mv.y;

	for (size_t i = 0; i < lk->ntrack; i++) {
		struct pcb_track t = lk->track_[i];

		if (t.link != (int)l) {
			continue;
		}
		t.link = (int)nl;
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		for (size_t j = 0; j < t.n; j++) {
			t.xy[2 * j] = lk->track_[i].xy[2 * j] + mv.x;
			t.xy[(2 * j) + 1] =
				lk->track_[i].xy[(2 * j) + 1] + mv.y;
		}
		rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
					sizeof *rt->b.track_);
		rt->b.track_[rt->b.ntrack++] = t;
	}
	for (size_t i = 0; i < lk->nvia; i++) {
		struct pcb_via v = lk->via[i];

		if (v.link != (int)l) {
			continue;
		}
		v.link = (int)nl;
		v.x += mv.x;
		v.y += mv.y;
		rt->b.via = pcb_grow(rt->b.via, rt->b.nvia, sizeof *rt->b.via);
		rt->b.via[rt->b.nvia++] = v;
	}
}

// Faults each net whose copper the block of statement st, its layout
// lk, laid by other statements than the net's words now (words): its
// round lays them anew, so the block is routed first.  So is one of
// a connection to a pad that its width now (keep_link) is not.
static void block_stale(struct router *rt, const struct pcb_stmt *st,
			const struct pcb *lk, char **words)
{
	unsigned char *told = pcb_alloc(rt->b.nnet + 1);

	memset(told, 0, rt->b.nnet + 1);
	for (size_t l = 0; l < lk->nlink; l++) {
		const struct pcb_link *k = &lk->link[l];
		int n = k->net;
		const char *by = NULL;
		char *was = NULL;
		size_t pad = 0;
		long q = -1;
		double w = k->w;
		int moved = 0;

		if (n < 0) {
			continue;
		}
		by = lk->netby[n];
		was = by && !pcb_net_is_unsettled(by) ? pcb_net_settled(by) :
							NULL;
		q = part_of_key(rt, n, k->a, &pad);
		if (q >= 0 && !pcb_is_neck(lk, (long)l)) {
			struct pcb_end e = { (size_t)q, pad };

			w = pcb_pads_width(&rt->b, n, e, k->a, k->b);
		}
		moved = was && strcmp(was, words[n]) != 0;
		if (moved && !told[n]) {
			pcb_error(&rt->b, st->line,
				  "block %s: its copper of net %s is laid by "
				  "the net's statements as they were, not as "
				  "they are now; route it first: pcbroute %s",
				  st->w[1], rt->b.net[n].name, st->w[1]);
		} else if (!moved && fabs(w - k->w) >= SAME) {
			pcb_error(&rt->b, st->line,
				  "block %s: its connection from %s to %s of "
				  "net %s is %.4f wide, not %.4f as the "
				  "statements give it now; route it first: "
				  "pcbroute %s",
				  st->w[1], k->a, k->b, rt->b.net[n].name, k->w,
				  w, st->w[1]);
		}
		told[n] = (unsigned char)(told[n] | moved);
		free(was);
	}
	free(told);
}

// Takes in the copper of the block of statement st, before first in
// the layout; its own layout read from its section, told stale where
// its statements changed (block_stale).
static void take_block(struct router *rt, const struct pcb_stmt *st,
		       size_t first, char **words)
{
	struct pcb lk;
	const char *text = pcb_section(&rt->b, st->w[1]);
	FILE *f = text ? text_stream(text, strlen(text)) : NULL;
	long r = -1;
	struct pcb_pt mv = { NAN, NAN };

	if (!f) {
		pcb_error(&rt->b, st->line,
			  "block %s: no section of it in the layout; lay it "
			  "out first",
			  st->w[1]);
		return;
	}
	pcb_read(&lk, rt->b.file, rt->lib, f, NULL);
	(void)fclose(f);
	for (size_t q = 0; q < rt->b.npart && r < 0; q++) {
		if (of_group(rt->b.part[q].name, st->w[1]) &&
		    rt->b.part[q].placed && lk.part[q].placed) {
			r = (long)q;
		}
	}
	if (r < 0) {
		pcb_free(&lk);
		return;
	}
	mv.x = round((rt->b.part[r].x - lk.part[r].x) * LAYOUT_UNITS) /
	       LAYOUT_UNITS;
	mv.y = round((rt->b.part[r].y - lk.part[r].y) * LAYOUT_UNITS) /
	       LAYOUT_UNITS;
	block_stale(rt, st, &lk, words);
	// What the layout had of the block's copper goes.
	rip_block(rt, &lk, st->w[1], first);
	for (size_t l = 0; l < lk.nlink; l++) {
		if (lk.link[l].net >= 0) {
			copy_link(rt, &lk, l, mv);
		}
	}
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: the copper of block %s, moved %.4f %.4f\n",
			      rt->b.file, st->w[1], mv.x, mv.y);
	}
	pcb_free(&lk);
}

// Whether connection l of lk, the layout of a round round this one, is
// still there to stay: of a net, a pad of it on a part outside the group
// routed, each part of its pads placed here where lk has it, the round's
// layout holding no twin of it (of its net, from and to the same pads:
// the round's own copper, or its copy in the layout round it), and none
// of the round's connections from a pad of it on the group made anew:
// copper ending on what goes is laid anew round it too.
static int outer_stays(const struct router *rt, const struct pcb *lk, size_t l)
{
	const struct pcb_link *k = &lk->link[l];
	const char *keys[2] = { k->a, k->b };
	int ours[2] = { 0, 0 };
	int out = 0;

	if (k->net < 0 || (size_t)k->net >= rt->b.nnet) {
		return 0;
	}
	for (int e = 0; e < 2; e++) {
		long q = -1;
		const struct pcb_part *p = NULL;
		const struct pcb_part *o = NULL;

		if (!strcmp(keys[e], "via") || !strcmp(keys[e], "plane")) {
			continue;
		}
		q = part_of_key(rt, k->net, keys[e], NULL);
		p = q >= 0 ? &rt->b.part[q] : NULL;
		o = q >= 0 ? &lk->part[q] : NULL;
		if (!p || !p->placed || !o->placed || p->rot != o->rot ||
		    p->bottom != o->bottom || fabs(p->x - o->x) > SNAP ||
		    fabs(p->y - o->y) > SNAP) {
			return 0;
		}
		ours[e] = of_group(p->name, rt->scope);
		out = out || !ours[e];
	}
	for (size_t j = 0; out && j < rt->nkept; j++) {
		const struct pcb_link *o = &rt->b.link[j];

		if (rt->was[j] != k->net) {
			continue;
		}
		if (o->tee == k->tee && !strcmp(o->a, k->a) &&
		    !strcmp(o->b, k->b)) {
			return 0;
		}
		// Copper that ends on the round's own, which goes.
		for (int e = 0; e < 2 && !rt->kept[j]; e++) {
			if (ours[e] && (!strcmp(o->a, keys[e]) ||
					!strcmp(o->b, keys[e]))) {
				return 0;
			}
		}
	}
	return out;
}

// Takes in the copper of the section of group g (the board's, g NULL),
// a round round this one, as obstacles never written (OUTER): of
// each connection that stays (outer_stays).
static void take_outer(struct router *rt, const char *g)
{
	struct pcb lk;
	const char *text = pcb_section(&rt->b, g);
	FILE *f = text ? text_stream(text, strlen(text)) : NULL;

	if (!f) {
		return;
	}
	pcb_read(&lk, rt->b.file, rt->lib, f, NULL);
	(void)fclose(f);
	for (size_t l = 0; l < lk.nlink; l++) {
		if (!outer_stays(rt, &lk, l)) {
			continue;
		}
		for (size_t i = 0; i < lk.ntrack; i++) {
			struct pcb_track t = lk.track_[i];

			if (t.link != (int)l) {
				continue;
			}
			t.link = OUTER;
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			memcpy(t.xy, lk.track_[i].xy, 2 * t.n * sizeof *t.xy);
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = t;
		}
		for (size_t i = 0; i < lk.nvia; i++) {
			struct pcb_via v = lk.via[i];

			if (v.link != (int)l) {
				continue;
			}
			v.link = OUTER;
			rt->b.via = pcb_grow(rt->b.via, rt->b.nvia,
					     sizeof *rt->b.via);
			rt->b.via[rt->b.nvia++] = v;
		}
	}
	pcb_free(&lk);
}

void outer_copper(struct router *rt)
{
	if (!rt->scope || !rt->b.onboard) {
		return;
	}
	take_outer(rt, NULL);
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];

		if (st->n == 2 && !strcmp(st->w[0], "block") &&
		    of_group(rt->scope, st->w[1]) &&
		    pcb_fixed_in(&rt->b, st->w[1])) {
			take_outer(rt, st->w[1]);
		}
	}
}

size_t block_copper(struct router *rt, char **words)
{
	size_t first = rt->b.nlink;

	rt->owner = NULL;
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		size_t from = rt->b.nlink;

		if (!top_block(rt, s)) {
			continue;
		}
		take_block(rt, &rt->b.stmt[s], first, words);
		for (size_t l = from; l < rt->b.nlink; l++) {
			rt->owner = pcb_grow(rt->owner, l - first,
					     sizeof *rt->owner);
			rt->owner[l - first] = (long)s;
		}
	}
	return first;
}

void twins(struct router *rt, size_t ours)
{
	rt->twin = pcb_alloc((rt->b.nlink + 1) * sizeof *rt->twin);
	rt->own = pcb_alloc((rt->b.nlink + 1) * sizeof *rt->own);
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		rt->twin[l] = -1;
		rt->own[l] = 0;
		for (size_t j = ours; l < ours && k->net >= 0 &&
				      rt->twin[l] < 0 && j < rt->b.nlink;
		     j++) {
			const struct pcb_link *o = &rt->b.link[j];

			if (o->net == k->net && o->tee == k->tee &&
			    !strcmp(o->a, k->a) && !strcmp(o->b, k->b)) {
				rt->twin[l] = (long)j;
			}
		}
	}
}

// Moves the copper of connection l off the board to the copper set
// aside (back, 0), or back from it (back, 1).
static void set_aside(struct router *rt, long l, int back)
{
	struct pcb_track **from = back ? &rt->aside_track : &rt->b.track_;
	size_t *nfrom = back ? &rt->naside_track : &rt->b.ntrack;
	struct pcb_track **to = back ? &rt->b.track_ : &rt->aside_track;
	size_t *nto = back ? &rt->b.ntrack : &rt->naside_track;
	struct pcb_via **vfrom = back ? &rt->aside_via : &rt->b.via;
	size_t *nvfrom = back ? &rt->naside_via : &rt->b.nvia;
	struct pcb_via **vto = back ? &rt->b.via : &rt->aside_via;
	size_t *nvto = back ? &rt->b.nvia : &rt->naside_via;
	size_t k = 0;

	for (size_t i = 0; i < *nfrom; i++) {
		if ((*from)[i].link == l) {
			*to = pcb_grow(*to, *nto, sizeof **to);
			(*to)[(*nto)++] = (*from)[i];
		} else {
			(*from)[k++] = (*from)[i];
		}
	}
	*nfrom = k;
	k = 0;
	for (size_t i = 0; i < *nvfrom; i++) {
		if ((*vfrom)[i].link == l) {
			*vto = pcb_grow(*vto, *nvto, sizeof **vto);
			(*vto)[(*nvto)++] = (*vfrom)[i];
		} else {
			(*vfrom)[k++] = (*vfrom)[i];
		}
	}
	*nvfrom = k;
}

void drop_aside(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept; l++) {
		if (!rt->kept[l] && rt->b.link[l].net >= 0) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	for (size_t i = 0; i < rt->naside_track; i++) {
		free(rt->aside_track[i].xy);
	}
	free(rt->aside_track);
	free(rt->aside_via);
	rt->aside_track = NULL;
	rt->aside_via = NULL;
	rt->naside_track = rt->naside_via = 0;
}

void twin_way(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept; l++) {
		long t = rt->twin[l];

		if (t < 0) {
			continue;
		}
		if (rt->kept[t] && rt->kept[l]) {
			rt->kept[l] = 0;
			set_aside(rt, (long)l, 0);
		} else if (!rt->kept[t] && rt->own[l] == 1) {
			rt->kept[l] = 1;
			rt->own[l] = 2;
			set_aside(rt, (long)l, 1);
		}
	}
}

// Whether a statement of tracks laid in this round (stmt_here) names
// both pins of connection l.
static int stmt_lays(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = 0;
		int c = 0;
		int n = stmt_net(rt, st);
		struct pcb_end at = { 0, 0 };

		// A track statement's net is that of its first pin.
		if (n < 0 && !strcmp(st->w[0], "track") && st->n >= 3 &&
		    pcb_pin(&rt->b, st->w[1], &at)) {
			n = pcb_net_of(&rt->b, at.part, at.pad);
		}
		if (n != k->net || !stmt_here(rt, st, k->net)) {
			continue;
		}
		for (int j = 1; j < st->n; j++) {
			char *pkey = pin_key(rt, st->w[j]);

			a |= pkey && !strcmp(pkey, k->a);
			c |= pkey && !strcmp(pkey, k->b);
			free(pkey);
		}
		if (a && c) {
			return 1;
		}
	}
	return 0;
}

// Whether a statement that lays a track in an order or a way (path,
// fork, on LAYER PIN PIN, track) names both pins of connection l: a
// block's such copper a try again does not lay anew (tries), as the
// round round the block does not lay its statements.
static int stmt_shapes(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = 0;
		int c = 0;

		if (strcmp(st->w[0], "path") != 0 &&
		    strcmp(st->w[0], "fork") != 0 &&
		    strcmp(st->w[0], "on") != 0 &&
		    strcmp(st->w[0], "track") != 0) {
			continue;
		}
		for (int j = 1; j < st->n; j++) {
			char *pkey = pin_key(rt, st->w[j]);

			a |= pkey && !strcmp(pkey, k->a);
			c |= pkey && !strcmp(pkey, k->b);
			free(pkey);
		}
		if (a && (c || pcb_is_neck(&rt->b, l))) {
			return 1;
		}
	}
	return 0;
}

// Whether the round's own connection l may stay as a connection of
// this round: of a net it routes, or between pads of its own parts, or
// laid by a statement of this round; else it is another round's now.
static int ours_still(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t n = rt->scope ? strlen(rt->scope) : 0;
	// A pad's key is PART.PAD: of a part of the group, GROUP.REST.PAD.
	int own_a = rt->scope && !strncmp(k->a, rt->scope, n) && k->a[n] == '.';
	int own_b =
		pcb_is_neck(&rt->b, l) ||
		(rt->scope && !strncmp(k->b, rt->scope, n) && k->b[n] == '.');

	return !rt->scope || (own_a && own_b) ||
	       net_in_scope(rt, (size_t)k->net) || stmt_lays(rt, l);
}

void keep_links(struct router *rt, const int *fresh, size_t ours)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		int k = rt->b.link[l].net;
		size_t np = 0;
		char **now = NULL;

		if (k < 0) {
			continue;
		}
		if (spent(rt)) {
			// Past the budget: kept as the layout has it.
			rt->kept[l] = rt->own[l] = 1;
			continue;
		}
		now = pcb_net_pads(&rt->b, (size_t)k, &np);
		// A block's copper is kept as its layout has it, but for a via
		// in no region of its plane, and copper not legal in this
		// round (keep_legal); a net that waits keeps none.  The
		// round's own via in no region, laid so by this round, is
		// kept as it laid it, and told (region_faults).
		rt->kept[l] =
			!net_waits(rt, (size_t)k) &&
			(l >= ours ? link_in_region(rt, (long)l) &&
					     (!(rt->first[k] & 2) ||
					      stmt_shapes(rt, (long)l)) :
				     !fresh[k] && now &&
					     keep_link(rt, (long)l, now, np) &&
					     ours_still(rt, (long)l));
		rt->own[l] = rt->kept[l];
		for (size_t j = 0; now && j < np; j++) {
			free(now[j]);
		}
		free((void *)now);
	}
}

// Whether connection l is kept, or stands for its twin that is.
static int held(const struct router *rt, long l)
{
	return rt->kept[l] || ((size_t)l < rt->nkept && rt->twin[l] >= 0 &&
			       rt->kept[rt->twin[l]]);
}

void keep_forks(struct router *rt)
{
	// A fork's first connection, to the middle of its second, is kept
	// only with it.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		for (size_t s = 0; s < rt->b.nstmt; s++) {
			const struct pcb_stmt *st = &rt->b.stmt[s];
			char *kp = NULL;
			char *ka = NULL;
			char *kb = NULL;
			long stem = 0;
			long trunk = 0;

			if (!is_fork(rt, st, (int)k)) {
				continue;
			}
			kp = pin_key(rt, st->w[2]);
			ka = pin_key(rt, st->w[FORK_WORDS - 2]);
			kb = pin_key(rt, st->w[FORK_WORDS - 1]);
			stem = kp && ka ? link_of(rt, (int)k, kp, ka) : -1;
			trunk = ka && kb ? link_of(rt, (int)k, ka, kb) : -1;
			if (stem >= 0 && (trunk < 0 || !held(rt, trunk))) {
				rt->kept[stem] = 0;
			}
			free(kp);
			free(ka);
			free(kb);
		}
	}
}

void keep_pairs(struct router *rt)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = -1;
		int b = -1;
		int kept = 0;

		if (strcmp(st->w[0], "pair") != 0 || st->n < 3) {
			continue;
		}
		a = net_of_name(rt, st->w[1]);
		b = net_of_name(rt, st->w[2]);
		for (size_t l = 0; l < rt->nkept; l++) {
			if (rt->b.link[l].net == a && a >= 0) {
				kept = kept < 0 || !held(rt, (long)l) ? -1 : 1;
			}
		}
		if (!kept && (a < 0 || net_waits(rt, (size_t)a) ||
			      !net_in_scope(rt, (size_t)a))) {
			continue;
		}
		for (size_t l = 0; kept <= 0 && l < rt->nkept; l++) {
			if (rt->b.link[l].net == b && b >= 0) {
				rt->kept[l] = 0;
			}
		}
	}
}

// Whether the point of tee l lies on the copper of another connection
// of its net kept: a segment of its tracks, or a via.
static int on_kept(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != k->net || t->link < 0 || (size_t)t->link == l ||
		    (size_t)t->link >= rt->nkept || !rt->kept[t->link]) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			struct pcb_seg s = {
				{ t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] }
			};

			if (pcb_seg_dist(k->at, s) < TEE_ON) {
				return 1;
			}
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		if (v->net == k->net && v->link >= 0 && (size_t)v->link != l &&
		    (size_t)v->link < rt->nkept && rt->kept[v->link] &&
		    hypot(v->x - k->at.x, v->y - k->at.y) < TEE_ON) {
			return 1;
		}
	}
	return 0;
}

// Whether a via of net n of a connection kept, or of connection l,
// stands at p.
static int kept_via_at(const struct router *rt, int n, long l, const double *p)
{
	for (size_t j = 0; j < rt->b.nvia; j++) {
		const struct pcb_via *v = &rt->b.via[j];

		if (v->net == n && v->link >= 0 &&
		    (v->link == l ||
		     ((size_t)v->link < rt->nkept && rt->kept[v->link])) &&
		    hypot(v->x - p[0], v->y - p[1]) < TEE_ON) {
			return 1;
		}
	}
	return 0;
}

// Drops each connection kept with a track that ends at a via of another
// connection of its net that is not kept: the via of a pad not on the
// track's layer.  A via kept stands there too, the twin of the one not
// kept (the layout's copy of a block's), and the track stays.  Returns
// whether it dropped any.
static int via_lost(struct router *rt)
{
	int changed = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link < 0 || (size_t)t->link >= rt->nkept ||
		    !rt->kept[t->link] || !t->n) {
			continue;
		}
		for (size_t j = 0; rt->kept[t->link] && j < rt->b.nvia; j++) {
			const struct pcb_via *v = &rt->b.via[j];
			const double *p = t->xy;
			const double *q = t->xy + (2 * t->n) - 2;
			int at_p = hypot(v->x - p[0], v->y - p[1]) < TEE_ON;
			int at_q = hypot(v->x - q[0], v->y - q[1]) < TEE_ON;

			if (v->net == t->net && v->link >= 0 &&
			    v->link != t->link && (size_t)v->link < rt->nkept &&
			    !rt->kept[v->link] &&
			    ((at_p && !kept_via_at(rt, t->net, t->link, p)) ||
			     (at_q && !kept_via_at(rt, t->net, t->link, q)))) {
				rt->kept[t->link] = 0;
				changed = 1;
			}
		}
	}
	return changed;
}

void keep_tees(struct router *rt)
{
	for (int changed = 1; changed;) {
		changed = via_lost(rt);
		for (size_t l = 0; l < rt->nkept; l++) {
			if (rt->kept[l] && rt->b.link[l].tee &&
			    rt->b.link[l].net >= 0 && !on_kept(rt, l)) {
				rt->kept[l] = 0;
				changed = 1;
			}
		}
	}
}

// Whether track t, of a connection before ours, is the layout's copy of
// a track of its twin, a block's: the same layer, width and points.
static int block_track(const struct router *rt, const struct pcb_track *t)
{
	long j = rt->twin[t->link];

	for (size_t i = 0; j >= 0 && i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];
		int same = u->link == j && u->layer == t->layer &&
			   u->n == t->n && fabs(u->w - t->w) < SAME;

		for (size_t k = 0; same && k < 2 * t->n; k++) {
			same = fabs(u->xy[k] - t->xy[k]) < SNAP;
		}
		if (same) {
			return 1;
		}
	}
	return 0;
}

// Whether connection l is one the round lays from pad to pad, never to
// its net's copper: of two pins a statement names one after the other
// (on LAYER PIN PIN, width PIN PIN, path, a fork's second connection),
// or the track of a decoupling capacitor to its pin.
static int pad_to_pad(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	int found = !k->tee && decap_link(rt, l);

	for (size_t s = 0; !k->tee && !found && s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		char *kp = NULL;

		if (stmt_net(rt, st) != k->net) {
			continue;
		}
		for (int i = 1; !found && i < st->n; i++) {
			char *kq = pin_key(rt, st->w[i]);

			found = kp && kq &&
				((!strcmp(kp, k->a) && !strcmp(kq, k->b)) ||
				 (!strcmp(kp, k->b) && !strcmp(kq, k->a)));
			free(kp);
			kp = kq;
		}
		free(kp);
	}
	return found;
}

// Whether track t is of a tee that ends on the copper of the
// connection of track u: a tee routed in sections runs beside that
// copper until its last section, the only one that may end on it.
static int tee_beside(const struct router *rt, const struct pcb_track *t,
		      const struct pcb_track *u)
{
	const struct pcb_link *a = &rt->b.link[t->link];
	const struct pcb_link *b = &rt->b.link[u->link];

	return a->tee && !strcmp(a->b, b->a);
}

void doubled_nets(const struct router *rt, int *fresh, size_t ours)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link < 0 || (size_t)t->link >= ours || fresh[t->net]) {
			continue;
		}
		for (size_t j = i + 1; !fresh[t->net] && j < rt->b.ntrack;
		     j++) {
			const struct pcb_track *u = &rt->b.track_[j];

			fresh[t->net] =
				u->net == t->net && u->layer == t->layer &&
				u->link >= 0 && (size_t)u->link < ours &&
				pcb_doubles(&rt->b, t, u, NULL) &&
				!block_track(rt, t) && !block_track(rt, u) &&
				!(pad_to_pad(rt, (size_t)t->link) &&
				  pad_to_pad(rt, (size_t)u->link)) &&
				!tee_beside(rt, t, u) && !tee_beside(rt, u, t);
		}
	}
}

void rip_fresh(struct router *rt)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (!rt->kept[l] && rt->b.link[l].net >= 0 &&
		    !(l < rt->nkept && rt->own[l] == 1 && rt->twin[l] >= 0 &&
		      rt->kept[rt->twin[l]])) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	// Copper of no connection in the section (of a layout not made here,
	// or by hand) is made anew, by connection: of every net, a plane's
	// too, whose vias the round makes for its pads, so none stays in
	// the way of the via of its own pad.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		rip(rt, (int)k, -1);
	}
}

long top_block_of(const struct router *rt, const char *name)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		if (top_block(rt, s) && of_group(name, rt->b.stmt[s].w[1])) {
			return (long)s;
		}
	}
	return -1;
}

// Whether what is named, a part or the net of a track or via, is of the
// block of group g: a part of it, or a net whose pads are all its own; a
// net between blocks is the copper of the round round them.
static int blocks_copper(const struct router *rt, const char *who,
			 const char *g)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (strcmp(rt->b.net[k].name, who) != 0) {
			continue;
		}
		for (size_t j = 0; j < rt->b.net[k].nend; j++) {
			if (!of_group(rt->b.part[rt->b.net[k].end[j].part].name,
				      g)) {
				return 0;
			}
		}
		return 1;
	}
	return 1;
}

// Which of the rounds of blocks g and o sees the other (pcb_sees), in
// words, into s, n long.
static void block_seen(const struct router *rt, const char *g, const char *o,
		       char *s, size_t n)
{
	int a = pcb_sees(&rt->b, g, o);
	int c = pcb_sees(&rt->b, o, g);

	if (a && c) {
		(void)snprintf(s, n,
			       "the rounds of both see each other, as the "
			       "layout had them before (pcb(5), Blocks)");
	} else if (a || c) {
		(void)snprintf(s, n,
			       "the round of %s sees %s, as the layout had it "
			       "before, and that of %s does not see %s "
			       "(pcb(5), Blocks)",
			       a ? g : o, a ? o : g, a ? o : g, a ? g : o);
	} else {
		(void)snprintf(s, n,
			       "neither round sees the other: the place of %s "
			       "or %s is known to no round before the "
			       "board's (pcb(5), Blocks)",
			       g, o);
	}
}

int block_on_block(struct router *rt, size_t l, const struct pcb_breach *br)
{
	char who[sizeof br->who];
	char *cut = NULL;
	long own = rt->owner[l - rt->ours];
	long other = -1;

	(void)snprintf(who, sizeof who, "%s", br->who);
	cut = strstr(who, " (");
	if (cut) {
		*cut = '\0';
	}
	other = top_block_of(rt, who);
	if (own < 0 || other < 0 || other == own ||
	    !blocks_copper(rt, who, rt->b.stmt[other].w[1])) {
		return 0;
	}
	if (!rt->told[own]) {
		const struct pcb_stmt *st = &rt->b.stmt[own];
		const char *o = rt->b.stmt[other].w[1];
		char words[2 * sizeof br->who];
		char seen[2 * sizeof br->who];

		rt->told[own] = 1;
		pcb_breach_text(br, words, sizeof words);
		block_seen(rt, st->w[1], o, seen, sizeof seen);
		pcb_error(&rt->b, st->line,
			  "block %s stands too near block %s: its copper of "
			  "net %s, %s to %s, %s; a block's copper is kept as "
			  "its layout has it: move the block; %s",
			  st->w[1], o, rt->b.net[rt->b.link[l].net].name,
			  rt->b.link[l].a, rt->b.link[l].b, words, seen);
	}
	return 1;
}

// Sets the net of the copper of other blocks the round knows the place
// of (PCB_FOREIGN) to n, or back to its own from was (n -1), so a test
// of net n's copper passes it by; was is as long as the tracks and vias.
static void foreign_net(struct router *rt, int n, int *was)
{
	size_t m = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++, m++) {
		if (rt->b.track_[i].link == PCB_FOREIGN) {
			was[m] = n >= 0 ? rt->b.track_[i].net : was[m];
			rt->b.track_[i].net = n >= 0 ? n : was[m];
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++, m++) {
		if (rt->b.via[i].link == PCB_FOREIGN) {
			was[m] = n >= 0 ? rt->b.via[i].net : was[m];
			rt->b.via[i].net = n >= 0 ? n : was[m];
		}
	}
}

int block_on_foreign(struct router *rt, size_t l, const struct pcb_breach *br)
{
	long own = rt->owner[l - rt->ours];
	int *was = NULL;
	int ok = 0;
	char words[2 * sizeof br->who];

	if (br->link != PCB_FOREIGN || own < 0) {
		return 0;
	}
	was = pcb_alloc((rt->b.ntrack + rt->b.nvia + 1) * sizeof *was);
	foreign_net(rt, rt->b.link[l].net, was);
	ok = pcb_link_legal(&rt->b, (long)l, !alone(rt), NULL);
	foreign_net(rt, -1, was);
	free(was);
	if (!ok) {
		return 0;
	}
	if (rt->b.mute) {
		return 1;
	}
	pcb_breach_text(br, words, sizeof words);
	(void)fprintf(stderr,
		      "%s:%d: warning: net %s: the connection from %s to %s, "
		      "laid by the round of block %s, stays, though its "
		      "copper %s, the copper of another block, laid before "
		      "this block stood here: lay that block's copper again "
		      "in its own round\n",
		      rt->b.file, rt->b.stmt[own].line,
		      rt->b.net[rt->b.link[l].net].name, rt->b.link[l].a,
		      rt->b.link[l].b, rt->b.stmt[own].w[1], words);
	return 1;
}

// Whose the thing a breach names is (its who, a part or a net), in
// words, into s, n long: a block's (a part of it, or a net whose pads
// are all its own), else this round's own; "" for another thing (the
// edge, a statement).
static void breach_whose(const struct router *rt, const struct pcb_breach *br,
			 char *s, size_t n)
{
	char who[sizeof br->who];
	char *cut = NULL;
	int net = 0;
	int part = 0;
	long b = -1;

	(void)snprintf(who, sizeof who, "%s", br->who);
	cut = strstr(who, " (");
	if (cut) {
		*cut = '\0';
	}
	net = net_of_name(rt, who) >= 0;
	for (size_t q = 0; !net && !part && q < rt->b.npart; q++) {
		part = !strcmp(rt->b.part[q].name, who);
	}
	b = net || part ? top_block_of(rt, who) : -1;
	if (!net && !part) {
		s[0] = '\0';
	} else if (net && br->link == PCB_FOREIGN) {
		(void)snprintf(s, n, ", the copper of another block");
	} else if (b >= 0 && blocks_copper(rt, who, rt->b.stmt[b].w[1])) {
		(void)snprintf(s, n, ", %s of block %s",
			       net ? "the copper" : "a part",
			       rt->b.stmt[b].w[1]);
	} else {
		(void)snprintf(s, n, ", this round's own %s",
			       net ? "copper" : "part");
	}
}

// The on LAYER PIN PIN statement that names both pins of connection l,
// or NULL.
static const struct pcb_stmt *on_of_link(const struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; l >= 0 && s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		char *a = NULL;
		char *c = NULL;
		int hit = 0;

		if (strcmp(st->w[0], "on") != 0 || st->n != 4) {
			continue;
		}
		a = pin_key(rt, st->w[2]);
		c = pin_key(rt, st->w[3]);
		hit = a && c &&
		      ((!strcmp(a, k->a) && !strcmp(c, k->b)) ||
		       (!strcmp(a, k->b) && !strcmp(c, k->a)));
		free(a);
		free(c);
		if (hit) {
			return st;
		}
	}
	return NULL;
}

// Adds to s, n long, the on statements of the net of another block's
// copper that breach br met (its who), on the layer of on statement s0,
// whose pins span the place it met: the statements whose tracks cross.
static void on_across(const struct router *rt, const struct pcb_stmt *s0,
		      const struct pcb_breach *br, char *s, size_t n)
{
	char who[sizeof br->who];
	int other = -1;
	int any = 0;
	size_t len = strlen(s);

	(void)snprintf(who, sizeof who, "%s", br->who);
	other = net_of_name(rt, who);
	for (size_t i = 0; other >= 0 && i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end e[2];
		struct pcb_spot sp[2];

		if (strcmp(st->w[0], "on") != 0 || st->n != 4 ||
		    strcmp(st->w[1], s0->w[1]) != 0 ||
		    !pcb_pin(&rt->b, st->w[2], &e[0]) ||
		    !pcb_pin(&rt->b, st->w[3], &e[1]) ||
		    pcb_net_of(&rt->b, e[0].part, e[0].pad) != other ||
		    !rt->b.part[e[0].part].placed ||
		    !rt->b.part[e[1].part].placed) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[e[0].part], e[0].pad, &sp[0]);
		pcb_spot(&rt->b, &rt->b.part[e[1].part], e[1].pad, &sp[1]);
		if (br->at[0] < fmin(sp[0].x, sp[1].x) - SPAN_NEAR ||
		    br->at[0] > fmax(sp[0].x, sp[1].x) + SPAN_NEAR ||
		    br->at[1] < fmin(sp[0].y, sp[1].y) - SPAN_NEAR ||
		    br->at[1] > fmax(sp[0].y, sp[1].y) + SPAN_NEAR) {
			continue;
		}
		if (!any) {
			len += (size_t)snprintf(s + len, len < n ? n - len : 0,
						"; line %d (on %s %s %s) lays "
						"a track that crosses that of",
						s0->line, s0->w[1], s0->w[2],
						s0->w[3]);
		}
		len += (size_t)snprintf(s + len, len < n ? n - len : 0,
					"%s line %d (on %s %s %s)",
					any ? " or" : "", st->line, st->w[1],
					st->w[2], st->w[3]);
		any = 1;
	}
}

// Keeps words and whose as why connection l's copper is dropped in this
// round.
static void keep_why(struct router *rt, size_t l, const char *words,
		     const char *whose)
{
	size_t len = strlen(words) + strlen(whose) + 1;

	rt->why[l] = pcb_alloc(len);
	(void)snprintf(rt->why[l], len, "%s%s", words, whose);
}

void drop_why(struct router *rt, size_t l, const struct pcb_breach *br)
{
	char words[2 * sizeof br->who];
	char whose[(2 * sizeof br->who) + 64];

	if (l >= rt->nkept || rt->why[l]) {
		return;
	}
	const struct pcb_stmt *s0 = on_of_link(rt, (long)l);
	const struct pcb_stmt *s1 = NULL;

	if (br->link >= 0 && (size_t)br->link < rt->b.nlink) {
		s1 = on_of_link(rt, br->link);
	}

	pcb_breach_text(br, words, sizeof words);
	breach_whose(rt, br, whose, sizeof whose);
	if (s0 && s1 && s0 != s1) {
		// Two on statements whose tracks cross: both named.
		size_t n = strlen(whose);

		(void)snprintf(whose + n, sizeof whose - n,
			       "; lines %d (on %s %s %s) and %d (on "
			       "%s %s %s) lay tracks that cross",
			       s0->line, s0->w[1], s0->w[2], s0->w[3], s1->line,
			       s1->w[1], s1->w[2], s1->w[3]);
	} else if (s0 && br->link == PCB_FOREIGN) {
		on_across(rt, s0, br, whose, sizeof whose);
	}
	keep_why(rt, l, words, whose);
}

void drop_hot_why(struct router *rt, size_t l)
{
	if (l >= rt->nkept || rt->why[l]) {
		return;
	}
	keep_why(rt, l,
		 "is wider than the neck of the pad whose copper it ends on, "
		 "which must heat alike",
		 "");
}

// Whether pad key of net n has a connection to its via, to its plane,
// or as a tee to its net's copper.
static int plane_way(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net == n && !strcmp(k->a, key) &&
		    (k->tee || !strcmp(k->b, "via") ||
		     !strcmp(k->b, "plane"))) {
			return 1;
		}
	}
	return 0;
}

// Whether connection l of net n, its copper dropped, is made again, or
// need not be: its pads of the net no longer, or not placed; to a via
// or a plane, its pad joined by the connections there are to a pad
// that has its way to the plane (plane_way), its own or another's, as
// a decoupling capacitor's; else its two pads (a tee's, its pad and the
// first pad of the copper it ends on) so joined, or by an area of the
// net (zone_joins).
static int made_again(struct router *rt, size_t l, int n)
{
	const struct pcb_link *k = &rt->b.link[l];
	int to_plane = !k->tee &&
		       (!strcmp(k->b, "via") || !strcmp(k->b, "plane"));
	long qa = part_of_key(rt, n, k->a, NULL);
	long qb = to_plane ? qa : part_of_key(rt, n, k->b, NULL);
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 1 };
	char **keys = NULL;
	size_t x = 0;
	size_t y = 0;
	int joined = 0;

	if (qa < 0 || qb < 0 || !rt->b.part[qa].placed ||
	    !rt->b.part[qb].placed) {
		return 1;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	keys = (char **)pcb_alloc((ne.m + 1) * sizeof *keys);
	groups(rt, &ne);
	x = y = ne.m;
	for (size_t j = 0; j < ne.m; j++) {
		keys[j] = pcb_pad_key(&rt->b, ne.e[j].part, ne.e[j].pad);
		x = !strcmp(keys[j], k->a) ? j : x;
		y = !to_plane && !strcmp(keys[j], k->b) ? j : y;
	}
	for (size_t j = 0; x < ne.m && j < ne.m && !joined; j++) {
		joined = to_plane ? ne.g[j] == ne.g[x] &&
					    plane_way(rt, n, keys[j]) :
				    j == y && ne.g[x] == ne.g[y];
	}
	for (size_t j = 0; j < ne.m; j++) {
		free(keys[j]);
	}
	free((void *)keys);
	free(ne.e);
	free(ne.g);
	return joined;
}

void lost_faults(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept && !rt->over; l++) {
		int n = rt->was[l];
		long own = l >= rt->ours ? rt->owner[l - rt->ours] : -1;
		const char *why = rt->why[l];
		char from[STUCK_LEN / 2];
		char in[STUCK_LEN / 4];

		if (n < 0 || rt->kept[l] || held(rt, (long)l) ||
		    (!why && own < 0) || net_waits(rt, (size_t)n) ||
		    (rt->b.net[n].plane < 0 && net_in_scope(rt, (size_t)n)) ||
		    made_again(rt, l, n)) {
			continue;
		}
		if (own >= 0) {
			(void)snprintf(from, sizeof from,
				       ", laid by the round of block %s,",
				       rt->b.stmt[own].w[1]);
		} else {
			from[0] = '\0';
		}
		if (rt->scope) {
			(void)snprintf(in, sizeof in, "the round of %s",
				       rt->scope);
		} else {
			(void)snprintf(in, sizeof in, "the board's round");
		}
		if (!why) {
			why = !link_in_region(rt, (long)l) ?
				      "has a via in no region of its plane" :
				      "goes with copper it is kept with that "
				      "did not stay";
		}
		{
			struct pcb_end ea = { 0, 0 };
			struct pcb_end eb = { 0, 0 };
			size_t pa = 0;
			size_t pb = 0;
			long qa = part_of_key(rt, n, rt->b.link[l].a, &pa);
			long qb = part_of_key(rt, n, rt->b.link[l].b, &pb);

			ea.part = qa >= 0 ? (size_t)qa : 0;
			ea.pad = pa;
			eb.part = qb >= 0 ? (size_t)qb : ea.part;
			eb.pad = qb >= 0 ? pb : pa;
			if (qa >= 0) {
				failed_at(rt, ea, eb);
			}
		}
		pcb_error(&rt->b, own >= 0 ? rt->b.stmt[own].line : 0,
			  "net %s: the connection from %s to %s%s is lost in "
			  "%s: its copper %s, and the round does not make it "
			  "again; move %s or what is in the way, or name the "
			  "way in a statement",
			  rt->b.net[n].name, rt->b.link[l].a, rt->b.link[l].b,
			  from, in, why, own >= 0 ? "the block" : "the part");
	}
}

void square_neck(struct router *rt, long l)
{
	struct pcb_track *t = NULL;
	const struct pcb_via *v = NULL;
	const struct pcb_net *nt = &rt->b.net[rt->b.link[l].net];

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l) {
			if (t) {
				return;
			}
			t = &rt->b.track_[i];
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		v = rt->b.via[i].link == l ? &rt->b.via[i] : v;
	}
	if (strcmp(rt->b.link[l].b, "via") != 0 || !t || !v || t->n < 2 ||
	    pcb_track_square(&rt->b, t, NULL)) {
		return;
	}
	for (size_t j = 0; j < nt->nend; j++) {
		const struct pcb_part *q = &rt->b.part[nt->end[j].part];
		const double at[2] = { v->x, v->y };
		double *was = t->xy;
		size_t nwas = t->n;
		struct pcb_spot sp;
		double xy[8];

		if (!q->placed || !q->fp) {
			continue;
		}
		pcb_spot(&rt->b, q, nt->end[j].pad, &sp);
		if (hypot(sp.x - t->xy[0], sp.y - t->xy[1]) > SAME ||
		    (sp.layer >= 0 && sp.layer != t->layer)) {
			continue;
		}
		for (int jog = 0; jog < 2; jog++) {
			const double p[2] = { sp.x, sp.y };
			size_t n = pcb_neck_path(&sp, p, at, t->w, v->dia, jog,
						 xy);

			if (!n) {
				continue;
			}
			t->xy = pcb_alloc(2 * n * sizeof *t->xy);
			memcpy(t->xy, xy, 2 * n * sizeof *t->xy);
			t->n = n;
			pcb_index_stale(&rt->b);
			if (pcb_link_legal(&rt->b, l, !alone(rt), NULL)) {
				free(was);
				return;
			}
			free(t->xy);
			t->xy = was;
			t->n = nwas;
			pcb_index_stale(&rt->b);
		}
		return;
	}
}

void save_old(struct router *rt, long l)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];

		if (t.link != l) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		rt->old_track = pcb_grow(rt->old_track, rt->nold_track,
					 sizeof *rt->old_track);
		rt->old_track[rt->nold_track++] = t;
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].link == l) {
			rt->old_via = pcb_grow(rt->old_via, rt->nold_via,
					       sizeof *rt->old_via);
			rt->old_via[rt->nold_via++] = rt->b.via[i];
		}
	}
}

void put_old(struct router *rt, long l, int n)
{
	rt->b.link[l].net = n;
	for (size_t k = 0; k < rt->nold_track; k++) {
		struct pcb_track t = rt->old_track[k];

		if (t.link == l) {
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			memcpy(t.xy, rt->old_track[k].xy,
			       2 * t.n * sizeof *t.xy);
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = t;
		}
	}
	for (size_t k = 0; k < rt->nold_via; k++) {
		if (rt->old_via[k].link == l) {
			rt->b.via = pcb_grow(rt->b.via, rt->b.nvia,
					     sizeof *rt->b.via);
			rt->b.via[rt->b.nvia++] = rt->old_via[k];
		}
	}
	pcb_index_stale(&rt->b);
}

void free_old(struct router *rt)
{
	for (size_t i = 0; i < rt->nold_track; i++) {
		free(rt->old_track[i].xy);
	}
	free(rt->old_track);
	free(rt->old_via);
	rt->old_track = NULL;
	rt->old_via = NULL;
	rt->nold_track = rt->nold_via = 0;
}
