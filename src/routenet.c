// SPDX-License-Identifier: GPL-3.0-only
// routenet.c -- The connections of a net: forks, paths, pairs, hops
// Copyright (c) 2026 Jakob Kastelic

#include "pcbroute.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

size_t top_ends(struct router *rt, int n, struct pcb_end **ends)
{
	size_t m = 0;

	*ends = pcb_alloc((rt->b.net[n].nend + 1) * sizeof **ends);
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];

		if (!rt->b.part[e->part].placed) {
			continue;
		}
		(*ends)[m++] = *e;
	}
	return m;
}

void failed_at(struct router *rt, struct pcb_end a, struct pcb_end b)
{
	rt->failed_at =
		pcb_grow(rt->failed_at, rt->nfailed_at, sizeof *rt->failed_at);
	rt->failed_at[rt->nfailed_at++] = a;
	rt->failed_at =
		pcb_grow(rt->failed_at, rt->nfailed_at, sizeof *rt->failed_at);
	rt->failed_at[rt->nfailed_at++] = b;
}

// Tells the fault of a connection of the net of ne that found no way
// (ok 0): its pads, where it got stuck (stuck) and, routed in sections,
// the cells its way was looked for in; counts it.  A fault held is kept
// for its pad, neither told nor counted yet, but on trial.  Returns ok.
static int told_way(struct router *rt, struct net_ends *ne, int ok)
{
	char cells[STUCK_LEN] = "";

	if (ok) {
		return 1;
	}
	if (rt->trial || rt->over) {
		ne->lost++;
		return 0;
	}
	failed_at(rt, rt->last[0], rt->last[1]);
	if (rt->stuck_cell > 0) {
		(void)snprintf(cells, sizeof cells,
			       "; its way was looked for in cells of %.2f mm, "
			       "and a gap with less room to spare is found "
			       "only by chance",
			       rt->stuck_cell);
	}
	if (ne->held) {
		size_t len = strlen(rt->stuck) + strlen(cells) + 1;

		free(*ne->held);
		*ne->held = pcb_alloc(len);
		(void)snprintf(*ne->held, len, "%s%s", rt->stuck, cells);
		return 0;
	}
	ne->lost++;
	pcb_error(&rt->b, 0, "net %s: %s%s", rt->b.net[ne->net].name, rt->stuck,
		  cells);
	return 0;
}

// Whether pads a and c are two of one pin of one part (a tab and a lead
// of one number).
static int one_pin(const struct router *rt, struct pcb_end a, struct pcb_end c)
{
	const struct fp *f = rt->b.part[a.part].fp;

	return a.part == c.part && a.pad != c.pad &&
	       !strcmp(f->pad[a.pad].name, f->pad[c.pad].name);
}

// Merges the groups of ends x and y of ne, joined by a connection.
static int merge(struct net_ends *ne, size_t x, size_t y)
{
	size_t *g = ne->g;
	size_t lo = g[x] < g[y] ? g[x] : g[y];
	size_t hi = g[x] < g[y] ? g[y] : g[x];

	if (g[x] == g[y]) {
		return 0;
	}
	for (size_t j = 0; j < ne->m; j++) {
		g[j] = g[j] == hi ? lo : g[j];
	}
	return 1;
}

// The end of the group of end k in zg (zone_joins).
static size_t zone_find(size_t *zg, size_t k)
{
	while (zg[k] != k) {
		zg[k] = zg[zg[k]];
		k = zg[k];
	}
	return k;
}

void zone_join(size_t *zg, size_t x, size_t y)
{
	x = zone_find(zg, x);
	y = zone_find(zg, y);
	if (x != y) {
		zg[x > y ? x : y] = x < y ? x : y;
	}
}

size_t net_end(const struct router *rt, int n, struct pcb_end e)
{
	const struct pcb_net *nt = &rt->b.net[n];

	for (size_t j = 0; j < nt->nend; j++) {
		if (nt->end[j].part == e.part && nt->end[j].pad == e.pad) {
			return j;
		}
	}
	return nt->nend;
}

// Merges, with ne zoned, the groups of the ends of ne an area of their
// net joins (zone_joins).
static void zone_groups(const struct router *rt, struct net_ends *ne)
{
	size_t *zg = ne->zoned && rt->zg ? rt->zg[ne->net] : NULL;
	size_t nend = rt->b.net[ne->net].nend;
	size_t *mark = NULL;

	if (!zg) {
		return;
	}
	mark = pcb_alloc((ne->m + 1) * sizeof *mark);
	for (size_t j = 0; j < ne->m; j++) {
		size_t k = net_end(rt, ne->net, ne->e[j]);

		mark[j] = k < nend ? zone_find(zg, k) : nend + j;
	}
	for (size_t j = 0; j < ne->m; j++) {
		for (size_t i = 0; i < j; i++) {
			if (mark[i] == mark[j]) {
				(void)merge(ne, i, j);
			}
		}
	}
	free(mark);
}

// Whether copper c, a run of a track or a via, joins pad a: on a layer
// they share, they overlap, as pcbcheck(1) joins copper, and soundly,
// not by a graze or a nick of a corner: their overlap holds a disk
// half as wide as the narrower of the two.
static int joins_pad(struct pcb_piece a, struct pcb_piece c)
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
	ab[0] = fmin(a.ax, a.bx) - a.r;
	ab[1] = fmin(a.ay, a.by) - a.r;
	ab[2] = fmax(a.ax, a.bx) + a.r;
	ab[3] = fmax(a.ay, a.by) + a.r;
	cb[0] = fmin(c.ax, c.bx) - c.r;
	cb[1] = fmin(c.ay, c.by) - c.r;
	cb[2] = fmax(c.ax, c.bx) + c.r;
	cb[3] = fmax(c.ay, c.by) + c.r;
	return pcb_box_gap(ab, cb) <= PCB_TOUCH && pcb_same_layer(&a, &c) &&
	       pcb_gap(&a, &c) <= PCB_TOUCH;
}

// Merges, with ne zoned, the group of each end of ne whose pad the
// copper of a connection of its net overlaps (joins_pad) into the
// connection's: the pad is joined by it, whatever pads it names.
// The statements' connections are joined by name alone, as pcbcheck(1)
// checks them.
static void touch_groups(const struct router *rt, struct net_ends *ne,
			 char **keys)
{
	size_t m = ne->m;
	struct pcb_piece *pad = pcb_alloc((m + 1) * sizeof *pad);
	size_t *of = pcb_alloc((rt->b.nlink + 1) * sizeof *of);

	for (size_t j = 0; j < m; j++) {
		pad[j] = pcb_pad_piece(&rt->b, ne->e[j].part, ne->e[j].pad);
	}
	// The end of each connection of the net: its first pad's.
	for (size_t l = 0; l < rt->b.nlink; l++) {
		of[l] = m;
		for (size_t j = 0; rt->b.link[l].net == ne->net && j < m; j++) {
			of[l] = !strcmp(keys[j], rt->b.link[l].a) ? j : of[l];
		}
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		size_t x = t->link >= 0 ? of[t->link] : m;

		for (size_t k = 1; x < m && t->net == ne->net && k < t->n;
		     k++) {
			struct pcb_piece p = pcb_seg_piece(&rt->b, t, k);

			for (size_t j = 0; j < m; j++) {
				if (ne->g[j] != ne->g[x] &&
				    joins_pad(pad[j], p)) {
					(void)merge(ne, x, j);
				}
			}
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		size_t x = v->link >= 0 ? of[v->link] : m;
		struct pcb_piece p = pcb_via_piece(&rt->b, v);

		for (size_t j = 0; x < m && v->net == ne->net && j < m; j++) {
			if (ne->g[j] != ne->g[x] && joins_pad(pad[j], p)) {
				(void)merge(ne, x, j);
			}
		}
	}
	free(of);
	free(pad);
}

void groups(const struct router *rt, struct net_ends *ne)
{
	size_t m = ne->m;
	char **keys = (char **)pcb_alloc((m + 1) * sizeof *keys);

	for (size_t j = 0; j < m; j++) {
		ne->g[j] = j;
		keys[j] = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	}
	// The pads of one pin join inside the part (pcbfp(5)).
	for (size_t j = 0; j < m; j++) {
		for (size_t i = 0; i < j; i++) {
			if (one_pin(rt, ne->e[i], ne->e[j])) {
				(void)merge(ne, i, j);
			}
		}
	}
	for (int changed = 1; changed;) {
		changed = 0;
		for (size_t l = 0; l < rt->b.nlink; l++) {
			size_t x = m;
			size_t y = m;

			if (rt->b.link[l].net != ne->net) {
				continue;
			}
			for (size_t j = 0; j < m; j++) {
				x = !strcmp(keys[j], rt->b.link[l].a) ? j : x;
				y = !strcmp(keys[j], rt->b.link[l].b) ? j : y;
			}
			if (x < m && y < m && merge(ne, x, y)) {
				changed = 1;
			}
		}
	}
	if (ne->zoned) {
		touch_groups(rt, ne, keys);
	}
	zone_groups(rt, ne);
	for (size_t j = 0; j < m; j++) {
		free(keys[j]);
	}
	free((void *)keys);
}

// The end of a pin among the ends of ne, or m.
static size_t end_of(const struct router *rt, const char *pin,
		     const struct net_ends *ne)
{
	struct pcb_end at = { 0, 0 };

	for (size_t j = 0; pcb_pin(&rt->b, pin, &at) && j < ne->m; j++) {
		if (ne->e[j].part == at.part && ne->e[j].pad == at.pad) {
			return j;
		}
	}
	return ne->m;
}

// Joins ends i and j of ne, if not joined yet.
static int join(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	if (i >= ne->m || j >= ne->m || ne->g[i] == ne->g[j]) {
		return 1;
	}
	ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
	kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	cn.w = pcb_pads_width(&rt->b, ne->net, ne->e[i], ka, kb);
	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	free(ka);
	free(kb);
	ok = told_way(rt, ne, connect_pin(rt, &cn, &ne->e[i], &ne->e[j]));
	if (ok) {
		groups(rt, ne);
	}
	return ok;
}

// Whether end j of ne is alone in its group: no copper joins it yet.
static int lone(const struct net_ends *ne, size_t j)
{
	size_t count = 0;

	for (size_t k = 0; k < ne->m; k++) {
		count += ne->g[k] == ne->g[j];
	}
	return count == 1;
}

struct aim new_aim(int kind, long l)
{
	struct aim a;

	memset(&a, 0, sizeof a);
	a.kind = kind;
	a.link = l;
	return a;
}

void add_aim(struct aims *am, struct aim a)
{
	am->a = pcb_grow(am->a, am->n, sizeof *am->a);
	am->a[am->n++] = a;
}

void link_aims(const struct router *rt, long l, struct aims *am, int ly)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t j = 1; t->link == l && t->layer == ly && j < t->n;
		     j++) {
			struct aim a = new_aim(AIM_SEG, l);

			a.g.a.x = t->xy[(2 * j) - 2];
			a.g.a.y = t->xy[(2 * j) - 1];
			a.g.b.x = t->xy[2 * j];
			a.g.b.y = t->xy[(2 * j) + 1];
			add_aim(am, a);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		struct aim a = new_aim(AIM_VIA, l);

		if (v->link == l) {
			a.g.a.x = a.g.b.x = v->x;
			a.g.a.y = a.g.b.y = v->y;
			add_aim(am, a);
		}
	}
}

// The aims of a connection on layer ly to the copper of the group of
// end j of ne, into am: its pads on the layer and its holes, and the
// copper of its connections there.
static void gather_aims(const struct router *rt, const struct net_ends *ne,
			size_t j, struct aims *am, int ly)
{
	char **keys = (char **)pcb_alloc((ne->m + 1) * sizeof *keys);

	for (size_t k = 0; k < ne->m; k++) {
		struct aim a = new_aim(AIM_PAD, -1);

		a.e = ne->e[k];
		keys[k] = pcb_pad_key(&rt->b, ne->e[k].part, ne->e[k].pad);
		pcb_spot(&rt->b, &rt->b.part[a.e.part], a.e.pad, &a.s);
		if (ne->g[k] == ne->g[j] &&
		    (a.s.layer < 0 || a.s.layer == ly)) {
			add_aim(am, a);
		}
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		size_t x = ne->m;

		for (size_t k = 0; rt->b.link[l].net == ne->net && k < ne->m;
		     k++) {
			x = !strcmp(keys[k], rt->b.link[l].a) ? k : x;
		}
		if (x < ne->m && ne->g[x] == ne->g[j]) {
			link_aims(rt, (long)l, am, ly);
		}
	}
	for (size_t k = 0; k < ne->m; k++) {
		free(keys[k]);
	}
	free((void *)keys);
	am->to = &ne->e[j];
}

// Joins end i of ne, of a group with copper, to end j, alone, as join
// does, pad to pad; but where that track would lie on copper of the
// net, beside it off its line (lies_beside: pcbcheck(1) notes it), j
// joins the copper of the group of i on the layer instead, as join_to:
// a tee on it, or to a pad of the group, whichever way is shortest.
// With no way so, pad to pad.
static int join_own(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	struct aims am = { NULL, 0, 0, NULL };
	size_t first = rt->b.nlink;
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	gather_aims(rt, ne, i, &am, cn.layer);
	ok = join(rt, ne, i, j);
	if (ok && am.n && lies_beside(rt, ne->net, first, PCB_SQUARE)) {
		(void)unmade(rt, first);
		groups(rt, ne);
		ka = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
		kb = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
		cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
		free(ka);
		free(kb);
		ok = connect_to(rt, &cn, &ne->e[j], &am);
		if (ok) {
			groups(rt, ne);
		} else {
			ok = join(rt, ne, i, j);
		}
	}
	free(am.a);
	return ok;
}

// Joins end i of ne to the copper of the group of end j, if not joined
// yet, on the layer of the connection (pcb_on_layer): at whichever of
// its pads or point of its tracks on that layer, or of its vias, makes
// the cheapest path; a connection named by pad i and pad j, its width
// theirs.  To pad j alone as join does, while no copper joins it (as
// join_own, while copper joins pad i), or none on that layer.
static int join_to(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	struct aims am = { NULL, 0, 0, NULL };
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	if (i >= ne->m || j >= ne->m || ne->g[i] == ne->g[j]) {
		return 1;
	}
	if (lone(ne, j)) {
		return lone(ne, i) ? join(rt, ne, i, j) :
				     join_own(rt, ne, i, j);
	}
	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	gather_aims(rt, ne, j, &am, cn.layer);
	if (!am.n) {
		// No copper of the group on the layer: to the pad, by its via.
		free(am.a);
		return join(rt, ne, i, j);
	}
	ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
	kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
	free(ka);
	free(kb);
	ok = told_way(rt, ne, connect_to(rt, &cn, &ne->e[i], &am));
	free(am.a);
	if (ok) {
		groups(rt, ne);
	}
	return ok;
}

int is_fork(const struct router *rt, const struct pcb_stmt *st, int n)
{
	return !strcmp(st->w[0], "fork") && st->n == FORK_WORDS &&
	       !strcmp(st->w[3], "to") && !strcmp(st->w[1], rt->b.net[n].name);
}

long link_of(const struct router *rt, int n, const char *ka, const char *kb)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net == n && ((!strcmp(k->a, ka) && !strcmp(k->b, kb)) ||
				    (!strcmp(k->a, kb) && !strcmp(k->b, ka)))) {
			return (long)l;
		}
	}
	return -1;
}

char *pin_key(const struct router *rt, const char *pin)
{
	struct pcb_end at = { 0, 0 };

	return pcb_pin(&rt->b, pin, &at) ?
		       pcb_pad_key(&rt->b, at.part, at.pad) :
		       NULL;
}

// The middle of the copper of connection l, by its length.
static void middle(const struct router *rt, long l, double p[2])
{
	const struct pcb_track *t = NULL;
	double len = 0;
	double f = NAN;

	for (size_t i = 0; !t && i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l && rt->b.track_[i].n) {
			t = &rt->b.track_[i];
		}
	}
	if (!t) {
		p[0] = p[1] = 0;
		return;
	}
	for (size_t j = 1; j < t->n; j++) {
		len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
			     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
	}
	f = len / 2;
	p[0] = t->xy[(2 * t->n) - 2];
	p[1] = t->xy[(2 * t->n) - 1];
	for (size_t j = 1; j < t->n; j++) {
		const double *e = &t->xy[(2 * j) - 2];
		double d = hypot(e[2] - e[0], e[3] - e[1]);

		if (f <= d) {
			p[0] = d > 0 ? e[0] + ((e[2] - e[0]) * f / d) : e[0];
			p[1] = d > 0 ? e[1] + ((e[3] - e[1]) * f / d) : e[1];
			return;
		}
		f -= d;
	}
}

// Joins the first pin p of the fork st to the middle of the copper
// joining its pin a to the next, a connection named by p and a.
static void fork_stem(struct router *rt, struct net_ends *ne,
		      const struct pcb_stmt *st, const size_t pa[2])
{
	char *ka = pin_key(rt, st->w[FORK_WORDS - 2]);
	char *kb = pin_key(rt, st->w[FORK_WORDS - 1]);
	char *kp = pin_key(rt, st->w[2]);
	long l = link_of(rt, ne->net, ka, kb);

	if (l < 0) {
		pcb_error(&rt->b, st->line, "fork: %s and %s joined otherwise",
			  st->w[FORK_WORDS - 2], st->w[FORK_WORDS - 1]);
	} else if (ne->g[pa[0]] != ne->g[pa[1]]) {
		double mid[2];
		struct conn cn = { ne->net,
				   pcb_link_width(&rt->b, ne->net, kp, ka), 0 };

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			if (rt->b.track_[i].link == l) {
				cn.layer = rt->b.track_[i].layer;
			}
		}
		middle(rt, l, mid);
		if (told_way(rt, ne,
			     connect(rt, &cn, &ne->e[pa[0]], &ne->e[pa[1]],
				     mid))) {
			groups(rt, ne);
		}
	}
	free(ka);
	free(kb);
	free(kp);
}

void fork_net(struct router *rt, struct net_ends *ne, const struct pcb_stmt *st)
{
	size_t p = end_of(rt, st->w[2], ne);
	size_t a = end_of(rt, st->w[FORK_WORDS - 2], ne);
	size_t b = end_of(rt, st->w[FORK_WORDS - 1], ne);
	size_t m = ne->m;
	const size_t pa[2] = { p, a };

	if (p == m || a == m || b == m || p == a || p == b || a == b) {
		pcb_error(&rt->b, st->line,
			  "fork NET PIN to PIN PIN, three pins of the net");
	} else if (join(rt, ne, a, b)) {
		fork_stem(rt, ne, st, pa);
	}
}

// The words of the segment of the runs of track statement t nearest the
// point at, by its points: the pads named by their pins, the points of
// the statement by their number and in its part's frame, into buf.
static void track_near(const struct pcb_stmt *st, const struct pcb_trackst *t,
		       const struct pcb_trackrun *run, size_t nrun,
		       const double at[2], char *buf, size_t len)
{
	struct pcb_pt p = { at[0], at[1] };
	double best = FAR;
	size_t from = 0;
	size_t k = 0; // The point of the statement a run's point is.

	for (size_t r = 0; r < nrun; r++) {
		for (size_t j = 1; j < run[r].n; j++, k++) {
			const double *e = &run[r].xy[(2 * j) - 2];
			struct pcb_seg sg = { { e[0], e[1] }, { e[2], e[3] } };
			double d = pcb_seg_dist(p, sg);

			if (d < best) {
				best = d;
				from = k;
			}
		}
	}
	for (int e = 0; e < 2; e++) {
		size_t i = from + (size_t)e; // 0 the first pad, n + 1 the last.
		size_t used = strlen(buf);

		if (i == 0 || i > t->n) {
			(void)snprintf(buf + used, len - used, "%s%s",
				       e ? " to " : "from ", st->w[i ? 2 : 1]);
		} else {
			(void)snprintf(buf + used, len - used,
				       "%spoint %zu (%.4g %.4g)",
				       e ? " to " : "from ", i,
				       t->xy[2 * (i - 1)], t->xy[(2 * i) - 1]);
		}
	}
}

// Whether track statement st was told not laid in a round of this run
// before this one: its pins are then joined by no connection, and it is
// not told again.
static int track_told(const struct router *rt, const struct pcb_stmt *st)
{
	for (size_t i = 0; i < rt->all->ntrk; i++) {
		if (rt->all->trk[i] == st->line) {
			return 1;
		}
	}
	return 0;
}

// Notes track statement st (number si of the source) told not laid.
static void track_mark(struct router *rt, const struct pcb_stmt *st, size_t si)
{
	struct across *all = rt->all;

	rt->told[si] = 1;
	all->trk = pcb_grow(all->trk, all->ntrk, sizeof *all->trk);
	all->trk[all->ntrk++] = st->line;
}

// Tells that track statement st (number si of the source) is not laid,
// and why: once in the run.
static void track_fault(struct router *rt, const struct pcb_stmt *st, size_t si,
			const char *why)
{
	track_mark(rt, st, si);
	pcb_error(&rt->b, st->line, "track %s %s is not laid: %s", st->w[1],
		  st->w[2], why);
}

void track_stmt(struct router *rt, struct net_ends *ne,
		const struct pcb_stmt *st)
{
	size_t si = (size_t)(st - rt->b.stmt);
	struct pcb *b = &rt->b;
	struct pcb_trackst t;
	struct pcb_trackrun *run = NULL;
	struct pcb_breach br;
	size_t nrun = 0;
	char why[STUCK_LEN / 2] = "";
	char *ka = NULL;
	char *kb = NULL;
	unsigned long t0 = rt->steps;
	double w = NAN;
	int ok = 0;
	long l = -1;

	if (!pcb_trackst(b, st, &t, NULL, 0)) {
		return; // Told by the reader.
	}
	size_t a = end_of(rt, st->w[1], ne);
	size_t c = end_of(rt, st->w[2], ne);

	if (t.net != ne->net || a >= ne->m || c >= ne->m ||
	    ne->g[a] == ne->g[c] || (!rt->told[si] && track_told(rt, st))) {
		pcb_free_trackst(&t);
		return;
	}
	if (rt->told[si] || !b->part[t.part].placed || spent(rt)) {
		if (rt->told[si]) {
			// Told in this round already.
		} else if (!b->part[t.part].placed) {
			(void)snprintf(why, sizeof why,
				       "its part %s has no place",
				       st->w[st->n - 1]);
			track_fault(rt, st, si, why);
		} else {
			(void)snprintf(why, sizeof why,
				       "the round was past its budget of "
				       "%lu steps before it (pcbroute(1))",
				       ROUND_STEPS);
			track_fault(rt, st, si, why);
		}
		ne->lost++;
		pcb_free_trackst(&t);
		return;
	}
	run = pcb_alloc((t.n + 1) * sizeof *run);
	if (!pcb_trackst_runs(b, &t, run, &nrun, why, sizeof why)) {
		track_mark(rt, st, si);
		pcb_error(b, st->line, "%s", why);
		ne->lost++;
		free(run);
		pcb_free_trackst(&t);
		return;
	}
	ka = pcb_pad_key(b, ne->e[a].part, ne->e[a].pad);
	kb = pcb_pad_key(b, ne->e[c].part, ne->e[c].pad);
	w = pcb_link_width(b, ne->net, ka, kb);
	l = pcb_add_link(b, ne->net, ka, kb, w);
	for (size_t r = 0; r < nrun; r++) {
		struct pcb_track tr = { ne->net, run[r].layer, (int)l,
					w,	 run[r].xy,    run[r].n };

		b->track_ = pcb_grow(b->track_, b->ntrack, sizeof *b->track_);
		b->track_[b->ntrack++] = tr;
		if (r + 1 < nrun) {
			struct pcb_via v = { ne->net,
					     (int)l,
					     run[r].xy[(2 * run[r].n) - 2],
					     run[r].xy[(2 * run[r].n) - 1],
					     b->via_dia,
					     b->via_drill };

			b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
			b->via[b->nvia++] = v;
		}
	}
	ok = pcb_link_legal(b, l, !alone(rt), &br);
	if (!ok) {
		char text[STUCK_LEN / 2];
		char seg[STUCK_LEN / 4] = "";
		char words[STUCK_LEN];

		pcb_breach_text(&br, text, sizeof text);
		track_near(st, &t, run, nrun, br.at, seg, sizeof seg);
		(void)snprintf(words, sizeof words,
			       "it %s, on its piece %s of %s", text, seg,
			       st->w[st->n - 1]);
		track_fault(rt, st, si, words);
		rip(rt, ne->net, l); // Frees the runs' points.
	} else {
		rt->made++;
		groups(rt, ne);
		if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, as line %d "
				      "says, %zu points, %zu vias\n",
				      b->net[ne->net].name,
				      pad_label(rt, &ne->e[a]),
				      pad_label(rt, &ne->e[c]), w, st->line,
				      t.n, nrun - 1);
		}
	}
	ne->lost += !ok;
	rt->tried++;
	rt->tried_n += rt->steps - t0;
	note_slow(rt, ne->net, ka, kb, rt->steps - t0);
	free(ka);
	free(kb);
	free(run);
	pcb_free_trackst(&t);
}

// Whether the two pins of statement st, width PIN PIN, are the pin of
// a fork of net n and one of its targets: then the fork lays that
// branch, and the width statement says only its width.
static int fork_branch(const struct router *rt, int n,
		       const struct pcb_stmt *st)
{
	char *k1 = pin_key(rt, st->w[1]);
	char *k2 = pin_key(rt, st->w[2]);
	int hit = 0;

	for (size_t i = 0; k1 && k2 && !hit && i < rt->b.nstmt; i++) {
		const struct pcb_stmt *f = &rt->b.stmt[i];
		char *kp = NULL;

		if (!is_fork(rt, f, n)) {
			continue;
		}
		kp = pin_key(rt, f->w[2]);
		for (int t = FORK_WORDS - 2; kp && !hit && t < FORK_WORDS;
		     t++) {
			char *kt = pin_key(rt, f->w[t]);

			hit = kt && ((!strcmp(kp, k1) && !strcmp(kt, k2)) ||
				     (!strcmp(kp, k2) && !strcmp(kt, k1)));
			free(kt);
		}
		free(kp);
	}
	free(k1);
	free(k2);
	return hit;
}

void path_net(struct router *rt, struct net_ends *ne, const struct pcb_stmt *st)
{
	size_t m = ne->m;

	if (!strcmp(st->w[0], "path") && st->n >= 4 &&
	    !strcmp(st->w[1], rt->b.net[ne->net].name)) {
		for (int k = 3; k < st->n; k++) {
			size_t a = end_of(rt, st->w[k - 1], ne);
			size_t b = end_of(rt, st->w[k], ne);

			if (a == m || b == m) {
				pcb_error(&rt->b, st->line,
					  "no pin %s of the net",
					  st->w[a == m ? k - 1 : k]);
				continue;
			}
			// The next pin joins the pad of the one before, never
			// its other copper: the pins in their order.
			(void)join(rt, ne, a, b);
		}
	} else if ((!strcmp(st->w[0], "width") || !strcmp(st->w[0], "on")) &&
		   st->n == 4) {
		int k = !strcmp(st->w[0], "on") ? 2 : 1;
		size_t a = end_of(rt, st->w[k], ne);
		size_t b = end_of(rt, st->w[k + 1], ne);

		if (a < m && b < m &&
		    (k == 2 || !fork_branch(rt, ne->net, st))) {
			(void)join(rt, ne, a, b);
		}
	}
}

// The nearest pad of ne not joined to the group of the first, nor out
// (it found no way), and the nearest joined, into ij; returns 0 if
// there is none.
static int nearest_pair(const struct router *rt, const struct net_ends *ne,
			const unsigned char *out, size_t ij[2])
{
	size_t m = ne->m;
	double bd = FAR;

	ij[0] = ij[1] = m;
	for (size_t i = 0; i < m; i++) {
		struct pcb_spot a;

		if (ne->g[i] == ne->g[0] || out[i]) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[ne->e[i].part], ne->e[i].pad, &a);
		for (size_t j = 0; j < m; j++) {
			struct pcb_spot o;
			double d = NAN;

			if (ne->g[j] != ne->g[0]) {
				continue;
			}
			pcb_spot(&rt->b, &rt->b.part[ne->e[j].part],
				 ne->e[j].pad, &o);
			d = hypot(a.x - o.x, a.y - o.y);
			if (d < bd - TOUCH) {
				bd = d;
				ij[0] = i;
				ij[1] = j;
			}
		}
	}
	return ij[0] != m;
}

// The nearest pad to end i of ne of a group neither its own nor the
// first's, or m.
static size_t nearest_other(const struct router *rt, const struct net_ends *ne,
			    size_t i)
{
	struct pcb_spot a;
	size_t best = ne->m;
	double bd = FAR;

	pcb_spot(&rt->b, &rt->b.part[ne->e[i].part], ne->e[i].pad, &a);
	for (size_t j = 0; j < ne->m; j++) {
		struct pcb_spot o;

		if (ne->g[j] == ne->g[i] || ne->g[j] == ne->g[0]) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[ne->e[j].part], ne->e[j].pad, &o);
		if (hypot(a.x - o.x, a.y - o.y) < bd - TOUCH) {
			bd = hypot(a.x - o.x, a.y - o.y);
			best = j;
		}
	}
	return best;
}

// The pads of ne left out, the n of left in their order, join each
// other where they can: each is tried once toward the copper of the
// nearest group that is neither its own nor the first's, and no fault
// is told of it.  Then one fault is told for each group still apart
// from the first's (a pad left out may have joined it since, by
// another of its group), that of its first pad left out (why, by end),
// and counted.
static void join_left(struct router *rt, struct net_ends *ne,
		      const size_t *left, size_t n, char **why)
{
	char *scrap = NULL;

	ne->held = &scrap;
	for (size_t k = 0; k < n; k++) {
		(void)join_to(rt, ne, left[k], nearest_other(rt, ne, left[k]));
	}
	ne->held = NULL;
	free(scrap);
	for (size_t k = 0; k < n; k++) {
		size_t first = 0;

		while (ne->g[left[first]] != ne->g[left[k]]) {
			first++;
		}
		if (first == k && ne->g[left[k]] != ne->g[0] && !rt->over) {
			ne->lost++;
			pcb_error(&rt->b, 0, "net %s: %s",
				  rt->b.net[ne->net].name, why[left[k]]);
		}
	}
}

// Whether statement st is a pair with net n its second: pair NET NET
// [GAP].
static int is_pair(const struct router *rt, const struct pcb_stmt *st, int n)
{
	return !strcmp(st->w[0], "pair") && (st->n == 3 || st->n == 4) &&
	       !strcmp(st->w[2], rt->b.net[n].name);
}

int net_of_name(const struct router *rt, const char *name)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (!strcmp(rt->b.net[k].name, name)) {
			return (int)k;
		}
	}
	return -1;
}

// The longest track of net n on the top, or NULL.
static const struct pcb_track *long_track(const struct router *rt, int n)
{
	const struct pcb_track *best = NULL;
	double most = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		double len = 0;

		for (size_t j = 1; t->net == n && t->layer == 0 && j < t->n;
		     j++) {
			len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
				     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
		}
		if (len > most) {
			most = len;
			best = t;
		}
	}
	return best;
}

// A straight line: a point of it and its way, of length 1.
struct line {
	double o[2];
	double u[2];
};

// Where lines a and b cross; of two in line, the point of b.
static void cross_at(const struct line *a, const struct line *b, double p[2])
{
	double c = (a->u[0] * b->u[1]) - (a->u[1] * b->u[0]);
	double t = 0;

	if (fabs(c) < SAME) {
		memcpy(p, b->o, 2 * sizeof *p);
		return;
	}
	t = (((b->o[0] - a->o[0]) * b->u[1]) -
	     ((b->o[1] - a->o[1]) * b->u[0])) /
	    c;
	p[0] = a->o[0] + (t * a->u[0]);
	p[1] = a->o[1] + (t * a->u[1]);
}

// The run beside track t, d to its left (d under 0: to its right), into
// q: each of its segments moved over by d, met corner for corner; a
// segment too short to be left on the inside of two turns is left out,
// the two round it met instead.
static void beside(const struct pcb_track *t, double d, struct path *q)
{
	struct line *ln = pcb_alloc((t->n + 1) * sizeof *ln);
	double end[2] = { 0, 0 };
	size_t m = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *e = &t->xy[(2 * j) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (len < SAME) {
			continue;
		}
		ln[m].u[0] = (e[2] - e[0]) / len;
		ln[m].u[1] = (e[3] - e[1]) / len;
		ln[m].o[0] = e[0] - (d * ln[m].u[1]);
		ln[m].o[1] = e[1] + (d * ln[m].u[0]);
		end[0] = e[2] - (d * ln[m].u[1]);
		end[1] = e[3] + (d * ln[m].u[0]);
		m++;
	}
	q->xy = pcb_alloc((2 * (m + 2)) * sizeof *q->xy);
	q->n = 0;
	for (size_t k = 0; k < m;) {
		double *v = q->xy;

		// The corners of the lines left: the first one's point,
		// each crossing, and the end.
		memcpy(v, ln[0].o, 2 * sizeof *v);
		for (size_t i = 1; i < m; i++) {
			cross_at(&ln[i - 1], &ln[i], v + (2 * i));
		}
		memcpy(v + (2 * m), end, sizeof end);
		q->n = m + 1;
		// The first segment that runs backward is left out.
		for (k = 0; k < m; k++) {
			if (((v[(2 * k) + 2] - v[2 * k]) * ln[k].u[0]) +
				    ((v[(2 * k) + 3] - v[(2 * k) + 1]) *
				     ln[k].u[1]) <
			    -TOUCH) {
				break;
			}
		}
		if (k < m) {
			if (k == m - 1) {
				// The end, on the line now last.
				memcpy(end, v + (2 * k), sizeof end);
			}
			memmove(ln + k, ln + k + 1, (m - k - 1) * sizeof *ln);
			m--;
			k = 0;
			q->n = 0;
		}
	}
	free(ln);
}

// The point of the run q at length s along it.
static void run_at(const struct path *q, double s, double p[2])
{
	for (size_t k = 1; k < q->n; k++) {
		const double *e = &q->xy[(2 * k) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (s <= len || k == q->n - 1) {
			double f = len > 0 ? fmin(s / len, 1) : 0;

			p[0] = e[0] + ((e[2] - e[0]) * f);
			p[1] = e[1] + ((e[3] - e[1]) * f);
			return;
		}
		s -= len;
	}
}

// A pair under way: the second net's connection cn between its ends e
// (of ne), beside the first net's track, a copy of its corners at p,
// their centers d apart; and why the side tried last failed.
struct pair {
	struct conn cn;
	size_t e[2];
	struct path p;
	double d;
	char why[STUCK_LEN];
	double shut[4]; // The box of the place its run found no room.
	const struct pcb_end *cut; // The pad its piece found no way to.
};

// How far along the run q its point nearest pad end e is.
static double run_near(const struct router *rt, const struct path *q,
		       const struct pcb_end *e)
{
	struct pcb_spot s;
	double best = 0;
	double bd = FAR;
	double len = 0;

	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &s);
	for (size_t k = 1; k < q->n; k++) {
		const double *c = &q->xy[(2 * k) - 2];
		struct pcb_seg g = { { c[0], c[1] }, { c[2], c[3] } };
		const double to[2] = { s.x, s.y };
		double p[2];

		seg_point(g, to, p);
		if (hypot(p[0] - s.x, p[1] - s.y) < bd) {
			bd = hypot(p[0] - s.x, p[1] - s.y);
			best = len + hypot(p[0] - c[0], p[1] - c[1]);
		}
		len += hypot(c[2] - c[0], c[3] - c[1]);
	}
	return best;
}

// The way of the eight nearest the run q's own at s mm along it, plus
// 1; turned about if back.
static int run_way(const struct path *q, double s, int back)
{
	double a[2];
	double b[2];
	double turn = NAN;

	run_at(q, s > SNAP ? s - SNAP : 0, a);
	run_at(q, s > SNAP ? s : SNAP, b);
	turn = atan2(b[1] - a[1], b[0] - a[0]) / (PI / 4);
	return 1 +
	       ((((int)lround(turn) + (back ? WAYS / 2 : 0)) + WAYS) % WAYS);
}

// Whether the track of pr is clear s mm along the run q; if not, where
// and of what into pr.
static int run_clear(const struct router *rt, struct pair *pr,
		     const struct path *q, double s)
{
	struct disk_on d = { 0, 0, pr->cn.w / 2, 0, pr->cn.net };
	const char *who = "";
	double at[2];

	run_at(q, s, at);
	d.x = at[0];
	d.y = at[1];
	if (free_at(rt, &d, &who)) {
		return 1;
	}
	(void)snprintf(pr->why, sizeof pr->why,
		       "no room at %.3f %.3f, in the way: %s", at[0], at[1],
		       who);
	return 0;
}

// The longest clear stretch of the run q of pr between its steps i[0]
// and i[1], into i; returns 0 if it is shorter than PAIR_LEAST or than
// half the way between the two, why (the place it ends at, on its
// longer side, and what is in the way there) in pr.
static int run_stretch(const struct router *rt, struct pair *pr,
		       const struct path *q, long i[2])
{
	long best[2] = { i[0], i[0] - 1 };
	long from = i[0];
	long at = 0;

	for (long k = i[0]; k <= i[1] + 1; k++) {
		if (k <= i[1] && run_clear(rt, pr, q, (double)k * CELL)) {
			continue;
		}
		if (k - 1 - from > best[1] - best[0]) {
			best[0] = from;
			best[1] = k - 1;
		}
		from = k + 1;
	}
	if (best[1] - best[0] >= PAIR_LEAST &&
	    2 * (best[1] - best[0]) >= i[1] - i[0]) {
		i[0] = best[0];
		i[1] = best[1];
		return 1;
	}
	at = best[0] - i[0] > i[1] - best[1] ? best[0] - 1 : best[1] + 1;
	at = at < i[0] ? i[0] : at;
	at = at > i[1] ? i[1] : at;
	// The place with no room: from there on, away from the stretch.
	for (long k = at;
	     k >= i[0] && k <= i[1] && !run_clear(rt, pr, q, (double)k * CELL);
	     k += at < best[0] ? -1 : 1) {
		double p[2];

		run_at(q, (double)k * CELL, p);
		pr->shut[0] = fmin(pr->shut[0], p[0]);
		pr->shut[1] = fmin(pr->shut[1], p[1]);
		pr->shut[2] = fmax(pr->shut[2], p[0]);
		pr->shut[3] = fmax(pr->shut[3], p[1]);
	}
	if (run_clear(rt, pr, q, (double)at * CELL)) {
		double p[2];

		run_at(q, (double)at * CELL, p);
		(void)snprintf(pr->why, sizeof pr->why,
			       "its ends too near, at %.3f %.3f", p[0], p[1]);
	}
	return 0;
}

// The piece from an end of the run q of pr, s mm along it, to pad end e
// of its connection, routed as any connection from a point of its
// net's copper to a pad, but that it leaves the run onward or sideways,
// never back along it (back: the run's first end); if there is no way,
// from the point 1 mm further in, and so on, PAIR_BACK times at most
// and never past stop.  Its corners go to out, from the run to the pad,
// and where it leaves the run to *s.  Returns 0 if there is no way, why
// in pr.
static int run_stub(struct router *rt, struct pair *pr, const struct path *q,
		    double *s, double stop, const struct pcb_end *e,
		    struct path *out)
{
	int back = stop > *s;
	struct pcb_spot sp;

	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &sp);
	for (int k = 0; k < PAIR_BACK; k++) {
		struct sections sn;
		double at = *s + (back ? k : -k);

		if (k && (fabs(stop - at) < PAIR_LEAST * CELL ||
			  (stop > at) != back || !run_clear(rt, pr, q, at))) {
			break;
		}
		memset(&sn, 0, sizeof sn);
		run_at(q, at, sn.pa);
		pad_point(rt, &sp, sn.pa, pr->cn.w, sn.pb);
		sn.s1 = &sp;
		sn.lead = run_way(q, at, back);
		sn.dir = sn.lead;
		if (run_sections(rt, &pr->cn, &sn)) {
			*out = sn.all;
			*s = at;
			return 1;
		}
		if (!k) {
			pr->cut = e;
			(void)snprintf(pr->why, sizeof pr->why,
				       "no way from its run at %.3f %.3f to "
				       "%s, stuck at %.3f %.3f",
				       sn.pa[0], sn.pa[1], pad_label(rt, e),
				       sn.near[0], sn.near[1]);
		}
		free(sn.all.xy);
	}
	return 0;
}

// Adds point p to the corners of all, unless it is its last.
static void add_corner(struct path *all, const double p[2])
{
	if (all->n && hypot(p[0] - all->xy[(2 * all->n) - 2],
			    p[1] - all->xy[(2 * all->n) - 1]) < SAME) {
		return;
	}
	all->xy = pcb_grow(all->xy, (2 * all->n) + 1, sizeof *all->xy);
	all->xy[2 * all->n] = p[0];
	all->xy[(2 * all->n) + 1] = p[1];
	all->n++;
}

// Lays the connection of pr on one side of the first net's track (side
// 1 its left, -1 its right): the run beside it, the longest clear
// stretch between its steps nearest the two ends of the second net
// (run_stretch); then a piece from each end of the run to its pad.
// Returns 0 if there is no such run, or a piece finds no way: why in
// pr.
static int pair_side(struct router *rt, const struct net_ends *ne,
		     struct pair *pr, int side)
{
	struct pcb_track t = { 0 };
	struct path q = { NULL, 0 };
	struct path stub[2] = { { NULL, 0 }, { NULL, 0 } };
	struct path all = { NULL, 0 };
	size_t e[2] = { pr->e[0], pr->e[1] };
	double near[2] = { 0, 0 };
	double s[2] = { 0, 0 };
	long i[2] = { 0, 0 };
	int ok = 0;

	t.n = pr->p.n;
	t.xy = pr->p.xy;
	pr->shut[0] = pr->shut[1] = FAR;
	pr->shut[2] = pr->shut[3] = -FAR;
	pr->cut = NULL;
	beside(&t, side * pr->d, &q);
	if (q.n < 2) {
		(void)snprintf(pr->why, sizeof pr->why, "no run beside it");
		free(q.xy);
		return 0;
	}
	near[0] = run_near(rt, &q, &ne->e[e[0]]);
	near[1] = run_near(rt, &q, &ne->e[e[1]]);
	if (near[0] > near[1]) {
		double far = near[0];

		near[0] = near[1];
		near[1] = far;
		e[0] = pr->e[1];
		e[1] = pr->e[0];
	}
	i[0] = (long)ceil(near[0] / CELL);
	i[1] = (long)floor(near[1] / CELL);
	if (run_stretch(rt, pr, &q, i)) {
		// An end not moved in: at the very point nearest its pad.
		s[0] = (double)i[0] * CELL;
		s[1] = (double)i[1] * CELL;
		if (s[0] - near[0] < CELL && run_clear(rt, pr, &q, near[0])) {
			s[0] = near[0];
		}
		if (near[1] - s[1] < CELL && run_clear(rt, pr, &q, near[1])) {
			s[1] = near[1];
		}
		ok = run_stub(rt, pr, &q, &s[0], s[1], &ne->e[e[0]],
			      &stub[0]) &&
		     run_stub(rt, pr, &q, &s[1], s[0], &ne->e[e[1]], &stub[1]);
	}
	if (ok) {
		char *ka =
			pcb_pad_key(&rt->b, ne->e[e[0]].part, ne->e[e[0]].pad);
		char *kb =
			pcb_pad_key(&rt->b, ne->e[e[1]].part, ne->e[e[1]].pad);
		double len = 0;

		// The piece of the first end backward, the run corner for
		// corner, and the piece of the second end.
		for (size_t k = stub[0].n; k > 0; k--) {
			add_corner(&all, stub[0].xy + (2 * k) - 2);
		}
		for (size_t k = 1; k + 1 < q.n; k++) {
			len += hypot(q.xy[2 * k] - q.xy[(2 * k) - 2],
				     q.xy[(2 * k) + 1] - q.xy[(2 * k) - 1]);
			if (len > s[0] && len < s[1]) {
				add_corner(&all, q.xy + (2 * k));
			}
		}
		for (size_t k = 0; k < stub[1].n; k++) {
			add_corner(&all, stub[1].xy + (2 * k));
		}
		if (add_link_track(rt, &pr->cn, ka, kb, all) < 0) {
			(void)snprintf(pr->why, sizeof pr->why, "%s",
				       rt->stuck);
			ok = 0;
		} else if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, beside its "
				      "pair for %.3f mm\n",
				      rt->b.net[pr->cn.net].name, ka, kb,
				      pr->cn.w, s[1] - s[0]);
		}
		free(ka);
		free(kb);
	}
	free(stub[0].xy);
	free(stub[1].xy);
	free(q.xy);
	return ok;
}

// The side of the track of pr that end e of ne lies on: 1 its left, -1
// its right, by the segment nearest it.
static int pair_way(const struct router *rt, const struct net_ends *ne,
		    const struct pair *pr, size_t e)
{
	struct pcb_spot s;
	double bd = FAR;
	int side = 1;

	pcb_spot(&rt->b, &rt->b.part[ne->e[e].part], ne->e[e].pad, &s);
	for (size_t k = 1; k < pr->p.n; k++) {
		const double *c = &pr->p.xy[(2 * k) - 2];
		struct pcb_seg g = { { c[0], c[1] }, { c[2], c[3] } };
		double d = pcb_seg_dist((struct pcb_pt){ s.x, s.y }, g);

		if (d < bd) {
			bd = d;
			side = ((c[2] - c[0]) * (s.y - c[1])) - ((c[3] - c[1]) *
								 (s.x - c[0])) <
					       0 ?
				       -1 :
				       1;
		}
	}
	return side;
}

// Whether connection l is of the layout, and kept.
static int was_kept(const struct router *rt, size_t l)
{
	return l < rt->nkept && rt->kept[l];
}

// Makes room for the second net of a pair: routes its first net a
// again, clear of where one, laid beside it, failed, which is closed to
// it for the rest of the pass: the place its run found no room, grown
// by the pair's offset; else, of the pad its piece found no way to, the
// strip from the pad out on the side the first net passes it, so that
// it passes on the other.  Its connections the layout keeps stay.
// Returns 0 if a keeps its copper: there is no such place, the layout
// keeps all of it, or it finds no way clear of the place.
static int pair_room(struct router *rt, int a, const struct pair *one)
{
	struct pcb *b = &rt->b;
	const double *x = one->shut;
	struct pcb_closed c = { { x[0] - one->d, x[1] - one->d, x[2] + one->d,
				  x[3] + one->d },
				a,
				0,
				NULL,
				0,
				0,
				0,
				0,
				0 };
	static const char by[] = "the room of its pair";
	int trial = rt->trial;
	int ok = 0;

	for (size_t l = 0; l < b->nlink; l++) {
		ok = ok || (b->link[l].net == a && !was_kept(rt, l));
	}
	if (!ok || (x[2] < x[0] && !one->cut)) {
		return 0;
	}
	if (x[2] < x[0]) {
		struct pcb_spot sp;
		double at[2] = { 0, 0 };
		double bd = FAR;

		pcb_spot(b, &b->part[one->cut->part], one->cut->pad, &sp);
		for (size_t k = 1; k < one->p.n; k++) {
			const double *e = &one->p.xy[(2 * k) - 2];
			struct pcb_seg g = { { e[0], e[1] }, { e[2], e[3] } };
			const double to[2] = { sp.x, sp.y };
			double p[2];

			seg_point(g, to, p);
			if (hypot(p[0] - sp.x, p[1] - sp.y) < bd) {
				bd = hypot(p[0] - sp.x, p[1] - sp.y);
				at[0] = p[0] - sp.x;
				at[1] = p[1] - sp.y;
			}
		}
		c.box[0] = sp.x - (sp.w / 2);
		c.box[1] = sp.y - (sp.h / 2);
		c.box[2] = sp.x + (sp.w / 2);
		c.box[3] = sp.y + (sp.h / 2);
		if (fabs(at[0]) >= fabs(at[1])) {
			pcb_strip(c.box, at[0] > 0 ? 2 : 0);
		} else {
			pcb_strip(c.box, at[1] > 0 ? 3 : 1);
		}
	}
	b->closed = pcb_grow(b->closed, b->nclosed, sizeof *b->closed);
	c.by = pcb_strdup(by);
	b->closed[b->nclosed++] = c;
	for (int with = 1; with >= 0; with--) {
		for (size_t l = 0; l < b->nlink; l++) {
			if (b->link[l].net == a && !was_kept(rt, l)) {
				rip(rt, a, (long)l);
			}
		}
		rt->pairs++;
		rt->done[a] = 0;
		rt->trial = trial || with; // Clear of the place: on trial.
		ok = route_net(rt, a, 1);
		rt->trial = trial;
		rt->pairs--;
		if (ok) {
			return with;
		}
		b->nclosed -= (size_t)with; // No way clear of it: as it was.
	}
	return 0;
}

// Carries out statement st (number si of the source), a pair with the
// net of ne its second: the first net is routed (if not yet), then the
// second net's two pads farthest apart are joined by one connection
// that runs beside the first net's longest track, their copper GAP
// apart (rule clearance by default), on the side its ends lie on, or
// else the other (pair_side).  With no run on either side it is a
// fault, told once, and the net is routed as any other, as it is when
// the first net lost a connection.
static void pair_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st, size_t si)
{
	int a = net_of_name(rt, st->w[1]);
	struct pair pr;
	struct pair one;
	double gap = st->n == 4 ? strtod(st->w[3], NULL) : rt->b.clearance;
	double far = -1;
	char *ka = NULL;
	char *kb = NULL;
	int ok = 0;

	if (a < 0 || a == ne->net || rt->b.net[a].plane >= 0 ||
	    gap < rt->b.clearance || rt->pairs > PAIR_DEEP) {
		if (!rt->told[si]) {
			pcb_error(&rt->b, st->line,
				  "pair NET NET [GAP], two nets routed on "
				  "the top, GAP no less than the clearance");
		}
		rt->told[si] = 1;
		return;
	}
	memset(&pr, 0, sizeof pr);
	for (size_t i = 0; i < ne->m; i++) {
		for (size_t j = i + 1; j < ne->m; j++) {
			struct pcb_spot x;
			struct pcb_spot y;

			pcb_spot(&rt->b, &rt->b.part[ne->e[i].part],
				 ne->e[i].pad, &x);
			pcb_spot(&rt->b, &rt->b.part[ne->e[j].part],
				 ne->e[j].pad, &y);
			if (hypot(x.x - y.x, x.y - y.y) > far) {
				far = hypot(x.x - y.x, x.y - y.y);
				pr.e[0] = i;
				pr.e[1] = j;
			}
		}
	}
	if (far < 0 || ne->g[pr.e[0]] == ne->g[pr.e[1]]) {
		return;
	}
	if (!net_waits(rt, (size_t)a) && net_in_scope(rt, (size_t)a)) {
		rt->pairs++;
		ok = route_net(rt, a, 0);
		rt->pairs--;
		if (!ok) {
			return;
		}
	}
	ka = pcb_pad_key(&rt->b, ne->e[pr.e[0]].part, ne->e[pr.e[0]].pad);
	kb = pcb_pad_key(&rt->b, ne->e[pr.e[1]].part, ne->e[pr.e[1]].pad);
	pr.cn.net = ne->net;
	pr.cn.layer = 0;
	pr.cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
	free(ka);
	free(kb);
	// Beside the first net's track; with no room there, beside the
	// track it makes clear of that place (pair_room).
	ok = 0;
	for (int tries = 0; !ok; tries++) {
		const struct pcb_track *t = long_track(rt, a);

		if (!t) {
			return; // Nothing to run beside yet.
		}
		pr.d = (t->w / 2) + gap + (pr.cn.w / 2) + SNAP;
		pr.p.n = t->n;
		pr.p.xy = pcb_alloc((2 * t->n) * sizeof *pr.p.xy);
		memcpy(pr.p.xy, t->xy, (2 * t->n) * sizeof *pr.p.xy);
		int lean = pair_way(rt, ne, &pr, pr.e[0]) +
			   pair_way(rt, ne, &pr, pr.e[1]);
		int side = lean < 0 ? -1 : 1;

		ok = pair_side(rt, ne, &pr, side);
		one = pr;
		ok = ok || pair_side(rt, ne, &pr, -side);
		int again = !ok && tries < PAIR_TRIES && pair_room(rt, a, &one);

		free(pr.p.xy);
		if (!again) {
			break;
		}
	}
	if (ok) {
		groups(rt, ne);
	} else if (!rt->told[si]) {
		pcb_error(&rt->b, st->line,
			  "pair: %s beside %s: %s; on its other side: %s",
			  rt->b.net[ne->net].name, rt->b.net[a].name, one.why,
			  pr.why);
		rt->told[si] = 1;
	}
}

// Leaves out the first pin of statement st, on LAYER PIN PIN of the net
// of ne, if its track found no way (its fault told): the pin is joined
// by no other connection, never tried twice; of a track statement not
// laid, both its pins.
static void on_out(const struct router *rt, const struct net_ends *ne,
		   const struct pcb_stmt *st, unsigned char *out)
{
	int k = !strcmp(st->w[0], "track") ? 1 : 2;

	if ((strcmp(st->w[0], "on") != 0 || st->n != 4) &&
	    (k != 1 || st->n < 3)) {
		return;
	}
	size_t a = end_of(rt, st->w[k], ne);
	size_t b = end_of(rt, st->w[k + 1], ne);

	if (a < ne->m && b < ne->m && ne->g[a] != ne->g[b]) {
		out[a] = 1;
		// A track statement's two pins alike, as a hop's.
		out[b] = out[b] || k == 1;
	}
}

// The word "under" of statement st, a hop (hop NET under NET2...
// [on LAYER], or hop PIN PIN under NET2... [on LAYER]), or 0.
static int hop_under(const struct pcb_stmt *st)
{
	int u = 0;

	if (strcmp(st->w[0], "hop") != 0 || st->n < 4) {
		return 0;
	}
	u = !strcmp(st->w[2], "under") ? 2 : !strcmp(st->w[3], "under") ? 3 : 0;
	for (int k = u + 1; u && k < st->n; k++) {
		if (!strcmp(st->w[k], "on") && (k == u + 1 || k + 2 != st->n)) {
			return 0;
		}
	}
	return u && st->n >= u + 2 ? u : 0;
}

// One past the last net a hop st crosses, its word "under" u.
static int hop_end(const struct pcb_stmt *st, int u)
{
	return st->n >= u + 4 && !strcmp(st->w[st->n - 2], "on") ? st->n - 2 :
								   st->n;
}

// The two ends, in ne, of the connection hop st joins, its word "under"
// u, into e; returns 0 if they are not two pads of its net.
static int hop_ends(const struct router *rt, const struct net_ends *ne,
		    const struct pcb_stmt *st, int u, size_t e[2])
{
	e[0] = 0;
	e[1] = 1;
	if (u == 3) {
		e[0] = end_of(rt, st->w[1], ne);
		e[1] = end_of(rt, st->w[2], ne);
	}
	return e[0] < ne->m && e[1] < ne->m && e[0] != e[1] &&
	       (u != 2 || ne->m == 2);
}

// Where the segment p0 p1 crosses the segment q0 q1, as the share t of
// the way from p0; -1 if it does not.
static double cross_share(const double p[4], const double q[4])
{
	double rx = p[2] - p[0];
	double ry = p[3] - p[1];
	double sx = q[2] - q[0];
	double sy = q[3] - q[1];
	double d = (rx * sy) - (ry * sx);
	double t = NAN;
	double u = NAN;

	if (fabs(d) < TOUCH) {
		return -1;
	}
	t = (((q[0] - p[0]) * sy) - ((q[1] - p[1]) * sx)) / d;
	u = (((q[0] - p[0]) * ry) - ((q[1] - p[1]) * rx)) / d;
	return t >= 0 && t <= 1 && u >= 0 && u <= 1 ? t : -1;
}

// The point at the length d along the path p into q.
static void path_at(const struct path *p, double d, double q[2])
{
	q[0] = p->xy[0];
	q[1] = p->xy[1];
	for (size_t j = 1; j < p->n; j++) {
		const double *e = &p->xy[(2 * j) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (d <= len) {
			q[0] = e[0] + (len > 0 ? (e[2] - e[0]) * d / len : 0);
			q[1] = e[1] + (len > 0 ? (e[3] - e[1]) * d / len : 0);
			return;
		}
		d -= len;
		q[0] = e[2];
		q[1] = e[3];
	}
}

double path_len(const struct path *p)
{
	double len = 0;

	for (size_t j = 1; j < p->n; j++) {
		len += hypot(p->xy[2 * j] - p->xy[(2 * j) - 2],
			     p->xy[(2 * j) + 1] - p->xy[(2 * j) - 1]);
	}
	return len;
}

// A hop's via of net n beside the crossing at the length s of the path
// p, the way dir (-1 back, 1 on) along it: the nearest place clear of
// all copper, into v; returns 0 if there is none (to the path's end),
// what is in the way at the first place off the crossed track's
// clearance (clear, along the path) into who, of PAD_LABEL_LEN.
static int hop_via(const struct router *rt, int n, const struct path *p,
		   double s, int dir, double clear, double v[2], char *who)
{
	double end = dir < 0 ? s : path_len(p) - s;
	int told = 0;

	(void)snprintf(who, PAD_LABEL_LEN, "nothing near");
	for (double t = 0; t <= end; t += CELL) {
		struct disk_on d = { 0, 0, rt->b.via_dia / 2, -1, n };
		const char *by = "";
		double q[2];

		path_at(p, s + (dir * t), q);
		d.x = q[0];
		d.y = q[1];
		if (free_at(rt, &d, &by)) {
			v[0] = d.x;
			v[1] = d.y;
			return 1;
		}
		if (!told && t >= clear) {
			(void)snprintf(who, PAD_LABEL_LEN, "%s", by);
			told = 1;
		}
	}
	return 0;
}

// The route of the piece of a hop on layer of cn from the spot a to the
// spot b into p; returns 0 if it finds no way.
static int hop_piece(struct router *rt, const struct conn *cn,
		     const struct pcb_spot *a, const struct pcb_spot *b,
		     struct path *p)
{
	struct pcb_spot sp[2] = { *a, *b };
	struct sections sn;

	memset(&sn, 0, sizeof sn);
	connect_ends(rt, cn, sp, NULL, &sn);
	if (!run_sections(rt, cn, &sn)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "stuck at %.3f %.3f on %s; in the way: %s",
			       sn.near[0], sn.near[1],
			       rt->b.layer[cn->layer].name,
			       in_way(rt, cn, sn.near));
		free(sn.all.xy);
		return 0;
	}
	*p = sn.all;
	return 1;
}

// The net of statement st, a hop, or -1.
static int hop_of(const struct router *rt, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int u = hop_under(st);

	if (u == 2) {
		return net_of_name(rt, st->w[1]);
	}
	return u == 3 && pcb_pin(&rt->b, st->w[1], &at) ?
		       pcb_net_of(&rt->b, at.part, at.pad) :
		       -1;
}

// The first and last crossing of the path way, on layer, with the
// tracks of the nets of rt->thru: their lengths along it into s, the
// room a via keeps from each track there (along the way) into clear,
// and the points into x; returns 0 if it crosses none.
static int hop_crossings(const struct router *rt, const struct path *way,
			 int layer, double s[2], double clear[2],
			 double x[2][2])
{
	const struct pcb *b = &rt->b;
	double at = 0;

	s[0] = FAR;
	s[1] = -1;
	for (size_t j = 1; j < way->n; j++) {
		const double *w = &way->xy[(2 * j) - 2];
		double len = hypot(w[2] - w[0], w[3] - w[1]);

		for (size_t i = 0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];

			for (size_t k = 1;
			     rt->thru[t->net] && t->layer == layer && k < t->n;
			     k++) {
				const double *q = &t->xy[(2 * k) - 2];
				double f = cross_share(w, q);
				double gl = hypot(q[2] - q[0], q[3] - q[1]);
				double sn = len > 0 && gl > 0 ?
						    fabs(((w[2] - w[0]) *
							  (q[3] - q[1])) -
							 ((w[3] - w[1]) *
							  (q[2] - q[0]))) /
							    (len * gl) :
						    1;
				double d = at + (f * len);

				for (int h = 0; f >= 0 && h < 2; h++) {
					if (h ? d <= s[1] : d >= s[0]) {
						continue;
					}
					s[h] = d;
					clear[h] = ((t->w / 2) + b->clearance +
						    (b->via_dia / 2)) /
						   fmax(sn, TOUCH);
					x[h][0] = w[0] + (f * (w[2] - w[0]));
					x[h][1] = w[1] + (f * (w[3] - w[1]));
				}
			}
		}
		at += len;
	}
	return s[1] >= 0;
}

// Carries out statement st of the net of ne, a hop: its connection
// between its two pins (its net's two pads) stays on its layer and
// crosses the tracks of the nets it names there, one run on the other
// layer (the bottom, of a connection on the top, else the top; or
// LAYER) from a via just before the first of those tracks its way
// crosses to a via just after the last, as near them as the via rules
// allow; its way is found as if the tracks of those nets were not
// there.  A pin of a hole is that end of the run, with no via.  A fault
// says what is in the way; two hops of one connection are one.
static void hop_net(struct router *rt, struct net_ends *ne,
		    const struct pcb_stmt *st, unsigned char *out)
{
	struct pcb *b = &rt->b;
	int u = hop_under(st);
	int end = u ? hop_end(st, u) : 0;
	size_t e[2] = { 0, 1 };
	struct conn cn = { ne->net, NAN, 0 };
	struct pcb_spot sp[2];
	struct pcb_spot via[2];
	struct path p[3] = { { NULL, 0 }, { NULL, 0 }, { NULL, 0 } };
	struct path way = { NULL, 0 };
	double x[2][2] = { { 0, 0 }, { 0, 0 } };
	double cs[2] = { 0, 0 };
	double clear[2] = { 0, 0 };
	int other = -1;
	char who[PAD_LABEL_LEN];
	char nets[STUCK_LEN / 4] = "";
	char *ka = NULL;
	char *kb = NULL;
	unsigned long t0 = 0;
	int ok = u && hop_ends(rt, ne, st, u, e);

	for (int k = u + 1; ok && k < end; k++) {
		int n2 = net_of_name(rt, st->w[k]);
		size_t len = strlen(nets);

		ok = n2 >= 0 && n2 != ne->net;
		(void)snprintf(nets + len, sizeof nets - len, "%s%s",
			       k > u + 1 ? " " : "", st->w[k]);
	}
	if (!ok) {
		pcb_error(b, st->line,
			  "hop NET under NET2... [on LAYER], of a net of two "
			  "pads, or hop PIN PIN under NET2... [on LAYER], two "
			  "pins of a net, NET2... other nets");
		return;
	}
	// Two hops of one connection: the first is the hop.
	for (const struct pcb_stmt *o = b->stmt; o < st; o++) {
		size_t f[2];
		int v = hop_of(rt, o) == ne->net ? hop_under(o) : 0;

		if (v && hop_ends(rt, ne, o, v, f) &&
		    ((f[0] == e[0] && f[1] == e[1]) ||
		     (f[0] == e[1] && f[1] == e[0]))) {
			pcb_error(b, st->line,
				  "hop: %s to %s has a hop already, line %d: "
				  "write one hop under both",
				  pad_label(rt, &ne->e[e[0]]),
				  pad_label(rt, &ne->e[e[1]]), o->line);
			return;
		}
	}
	if (ne->g[e[0]] == ne->g[e[1]]) {
		return; // Joined, kept.
	}
	out[e[0]] = out[e[1]] = 1; // Joined by no other connection.
	for (int k = u + 1; k < end; k++) {
		int n2 = net_of_name(rt, st->w[k]);

		if (rt->b.net[n2].plane < 0 && !net_waits(rt, (size_t)n2) &&
		    net_in_scope(rt, (size_t)n2) && rt->pairs <= PAIR_DEEP) {
			rt->pairs++;
			(void)route_net(rt, n2, 0);
			rt->pairs--;
		}
	}
	if (spent(rt)) {
		return;
	}
	// Counted from here, the crossed nets' own connections told by
	// themselves.
	t0 = rt->steps;
	ka = pcb_pad_key(b, ne->e[e[0]].part, ne->e[e[0]].pad);
	kb = pcb_pad_key(b, ne->e[e[1]].part, ne->e[e[1]].pad);
	cn.w = pcb_pads_width(b, ne->net, ne->e[e[0]], ka, kb);
	cn.layer = pcb_on_layer(b, ne->net, ne->e[e[0]], ne->e[e[1]]);
	other = end < st->n   ? pcb_layer(b, st->w[st->n - 1]) :
		cn.layer == 0 ? (int)b->nlayer - 1 :
				0;
	for (int k = 0; k < 2; k++) {
		pcb_spot(b, &b->part[ne->e[e[k]].part], ne->e[e[k]].pad,
			 &sp[k]);
	}
	if (other < 0 || other == cn.layer ||
	    b->layer[other].kind != LAYER_SIGNAL) {
		pcb_error(b, st->line,
			  "hop: no other signal layer to cross on; name one: "
			  "on LAYER");
		ok = 0;
	}
	// The connection's way, through the tracks of the nets crossed.
	rt->thru = pcb_alloc(b->nnet + 1);
	memset(rt->thru, 0, b->nnet + 1);
	for (int k = u + 1; k < end; k++) {
		rt->thru[net_of_name(rt, st->w[k])] = 1;
	}
	ok = ok && hop_piece(rt, &cn, &sp[0], &sp[1], &way);
	if (ok && !hop_crossings(rt, &way, cn.layer, cs, clear, x)) {
		pcb_error(b, st->line,
			  "hop: the way from %s to %s crosses no track of %s "
			  "on %s; route the connection as any other",
			  pad_label(rt, &ne->e[e[0]]),
			  pad_label(rt, &ne->e[e[1]]), nets,
			  b->layer[cn.layer].name);
		ok = 0;
	} else if (!ok && other >= 0 && other != cn.layer &&
		   b->layer[other].kind == LAYER_SIGNAL) {
		const char *in = strstr(rt->stuck, "in the way: ");
		int n3 = in ? net_of_name(rt, in + strlen("in the way: ")) : -1;
		char more[STUCK_LEN / 2] = "";

		// The track of another net in the way: one hop crosses both.
		if (n3 >= 0 && n3 != ne->net && !rt->thru[n3]) {
			(void)snprintf(more, sizeof more,
				       "; a track of %s in the way: name it "
				       "too, hop ... under %s %s",
				       b->net[n3].name, nets, b->net[n3].name);
		}
		pcb_error(b, st->line,
			  "hop: %s to %s finds no way even across %s: %s%s",
			  pad_label(rt, &ne->e[e[0]]),
			  pad_label(rt, &ne->e[e[1]]), nets, rt->stuck, more);
	}
	free(rt->thru);
	rt->thru = NULL;
	for (int k = 0; ok && k < 2; k++) {
		double v[2];

		via[k] = sp[k];
		if (sp[k].layer < 0) {
			continue; // A hole is that end of the run.
		}
		if (!hop_via(rt, ne->net, &way, cs[k], k ? 1 : -1, clear[k], v,
			     who)) {
			pcb_error(b, st->line,
				  "hop: no room for the via on the side of %s "
				  "of the tracks of %s at %.3f %.3f; in the "
				  "way: %s",
				  pad_label(rt, &ne->e[e[k]]), nets, x[k][0],
				  x[k][1], who);
			ok = 0;
			break;
		}
		via[k].x = v[0];
		via[k].y = v[1];
		via[k].w = via[k].h = b->via_dia;
		via[k].shape = PAD_CIRCLE;
		via[k].layer = -1;
	}
	free(way.xy);
	if (ok) {
		struct conn co = cn;

		co.layer = other;
		ok = (sp[0].layer < 0 ||
		      hop_piece(rt, &cn, &sp[0], &via[0], &p[0])) &&
		     hop_piece(rt, &co, &via[0], &via[1], &p[1]) &&
		     (sp[1].layer < 0 ||
		      hop_piece(rt, &cn, &via[1], &sp[1], &p[2]));
		if (!ok) {
			pcb_error(b, st->line,
				  "hop: %s to %s by vias at %.3f %.3f and "
				  "%.3f %.3f finds no way: %s",
				  pad_label(rt, &ne->e[e[0]]),
				  pad_label(rt, &ne->e[e[1]]), via[0].x,
				  via[0].y, via[1].x, via[1].y, rt->stuck);
		}
	}
	if (ok) {
		int l = pcb_add_link(b, ne->net, ka, kb, cn.w);
		struct pcb_breach br;

		for (int k = 0; k < 3; k++) {
			struct pcb_track t = {
				ne->net, k == 1 ? other : cn.layer,
				l,	 cn.w,
				p[k].xy, p[k].n
			};

			if (!p[k].n) {
				continue;
			}
			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = t;
			p[k].xy = NULL;
		}
		for (int k = 0; k < 2; k++) {
			struct pcb_via v = {
				ne->net,  l,	      via[k].x,
				via[k].y, b->via_dia, b->via_drill
			};

			if (sp[k].layer >= 0) {
				b->via = pcb_grow(b->via, b->nvia,
						  sizeof *b->via);
				b->via[b->nvia++] = v;
			}
		}
		ok = pcb_link_legal(b, l, !alone(rt), &br);
		if (!ok) {
			tell_illegal(rt, &cn, ka, kb, &br);
			pcb_error(b, st->line, "hop: %s", rt->stuck);
			rip(rt, ne->net, l);
		} else {
			rt->made++;
			out[e[0]] = out[e[1]] = 0;
			groups(rt, ne);
			if (rt->all->verbose) {
				(void)fprintf(stderr,
					      "%s: %s to %s, hopping %s from "
					      "%.3f %.3f to %.3f %.3f\n",
					      b->net[ne->net].name,
					      pad_label(rt, &ne->e[e[0]]),
					      pad_label(rt, &ne->e[e[1]]), nets,
					      x[0][0], x[0][1], x[1][0],
					      x[1][1]);
			}
		}
	}
	for (int k = 0; k < 3; k++) {
		free(p[k].xy);
	}
	ne->lost += !ok;
	free(ka);
	free(kb);
	{
		char words[STUCK_LEN / 4] = "";

		for (int k = 0; k < st->n; k++) {
			size_t len = strlen(words);

			(void)snprintf(words + len, sizeof words - len, "%s%s",
				       k ? " " : "", st->w[k]);
		}
		note_slow(rt, ne->net, words, NULL, rt->steps - t0);
		rt->tried++;
		rt->tried_n += rt->steps - t0;
	}
}

// Whether the routing of the net of ne goes on: a fault ends a trial
// only.
static int goes_on(const struct router *rt, const struct net_ends *ne)
{
	return (!rt->trial || !ne->lost) && !rt->over;
}

// Joins each decoupling capacitor's pad of ne (pcb_decap_any) to the
// pin it decouples, of ne too, no farther than rule decap from it and
// apart from it yet, pad to pad first; one that finds no way is left to
// the nearest pairs, untold.
static void decap_joins(struct router *rt, struct net_ends *ne)
{
	for (size_t i = 0; goes_on(rt, ne) && i < ne->m; i++) {
		struct pcb_decap dc;
		struct conn cn = { ne->net, NAN, 0 };
		char *ka = NULL;
		char *kb = NULL;
		size_t j = 0;

		memset(&dc, 0, sizeof dc);
		if (!pcb_decap_any(&rt->b, ne->e[i].part, &dc) ||
		    dc.pad != ne->e[i].pad || dc.far > rt->b.decap) {
			continue;
		}
		while (j < ne->m && (ne->e[j].part != dc.pin.part ||
				     ne->e[j].pad != dc.pin.pad)) {
			j++;
		}
		if (j == ne->m || ne->g[i] == ne->g[j]) {
			continue;
		}
		ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
		kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
		cn.w = pcb_pads_width(&rt->b, ne->net, ne->e[i], ka, kb);
		cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
		free(ka);
		free(kb);
		if (connect(rt, &cn, &ne->e[i], &ne->e[j], NULL)) {
			groups(rt, ne);
		}
	}
}

void free_pairs(struct router *rt, struct net_ends *ne, unsigned char *out)
{
	size_t *left = pcb_alloc((ne->m + 1) * sizeof *left);
	char **why = (char **)pcb_alloc((ne->m + 1) * sizeof *why);
	size_t nleft = 0;
	size_t ij[2] = { 0, 0 };

	ne->zoned = 1;
	groups(rt, ne);
	decap_joins(rt, ne);
	while (goes_on(rt, ne) && nearest_pair(rt, ne, out, ij)) {
		ne->held = &why[ij[0]];
		out[ij[0]] = !join_to(rt, ne, ij[0], ij[1]);
		ne->held = NULL;
		if (out[ij[0]]) {
			left[nleft++] = ij[0];
		}
	}
	if (!rt->trial) {
		join_left(rt, ne, left, nleft, why);
	}
	for (size_t j = 0; j < ne->m; j++) {
		free(why[j]);
	}
	free((void *)why);
	free(left);
}

// Whether pass strip i of net n is in the way of what it found no way
// for: the net, its copper laid so far kept, joins whole without it,
// tried in a process of its own, on trial, so the round's copper stays.
static int pass_blocks(struct router *rt, int n, size_t i)
{
	pid_t pid = 0;
	int ws = 0;

	(void)fflush(stdout);
	(void)fflush(stderr);
	pid = fork();
	if (pid < 0) {
		return 1;
	}
	if (pid == 0) {
		rt->b.mute = 1;
		// On no layer: the strip is gone.
		rt->b.closed[i].layer = (int)rt->b.nlayer;
		rt->done[n] = 0;
		rt->trial = 1;
		_exit(route_net(rt, n, 1) ? 0 : 1);
	}
	return waitpid(pid, &ws, 0) == pid && WIFEXITED(ws) &&
	       WEXITSTATUS(ws) == 0;
}

int route_net(struct router *rt, int n, int stmts)
{
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 0 };
	unsigned char *out = NULL;
	int plane = rt->b.net[n].plane >= 0;

	if (rt->done[n]) {
		return rt->done[n] == 1;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	out = pcb_alloc(ne.m + 1);
	groups(rt, &ne);
	ne.lost = stmts ? 0 : rt->slost[n];
	for (size_t i = 0;
	     stmts && goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (!strcmp(rt->b.stmt[i].w[0], "track")) {
			track_stmt(rt, &ne, &rt->b.stmt[i]);
		}
	}
	for (size_t i = 0;
	     stmts && goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (is_fork(rt, &rt->b.stmt[i], n)) {
			fork_net(rt, &ne, &rt->b.stmt[i]);
		}
	}
	// Of a plane's net, the tracks of its on and path statements alone.
	for (size_t i = 0; goes_on(rt, &ne) && i < rt->b.nstmt; i++) {
		if (!plane || !strcmp(rt->b.stmt[i].w[0], "on") ||
		    !strcmp(rt->b.stmt[i].w[0], "path")) {
			if (stmts) {
				path_net(rt, &ne, &rt->b.stmt[i]);
			}
			on_out(rt, &ne, &rt->b.stmt[i], out);
		}
	}
	for (size_t i = 0; goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (is_pair(rt, &rt->b.stmt[i], n)) {
			pair_net(rt, &ne, &rt->b.stmt[i], i);
		}
	}
	for (size_t i = 0; goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (hop_of(rt, &rt->b.stmt[i]) == n) {
			hop_net(rt, &ne, &rt->b.stmt[i], out);
		}
	}
	if (!plane) {
		free_pairs(rt, &ne, out);
	}
	for (size_t i = 0;
	     ne.lost && !rt->trial && !rt->over && i < rt->b.nclosed; i++) {
		const struct pcb_closed *c = &rt->b.closed[i];

		if (c->net == n && pass_blocks(rt, n, i)) {
			pcb_error(&rt->b, c->line,
				  "%s: the net finds no way with it", c->by);
		}
	}
	if (goes_on(rt, &ne)) {
		rt->done[n] = ne.lost ? 2 : 1;
	}
	free(ne.e);
	free(ne.g);
	free(out);
	return !ne.lost;
}
