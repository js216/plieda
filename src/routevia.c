// SPDX-License-Identifier: GPL-3.0-only
// routevia.c -- The vias of pads and their joins to the planes
// Copyright (c) 2026 Jakob Kastelic

#include "pcbroute.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The word of way i of the four.
static const char *way_name(int i)
{
	static const char *const w[] = { "right", "up", "left", "down" };

	return w[i];
}

static int way_word(const char *s)
{
	for (int i = 0; i < 4; i++) {
		if (!strcmp(s, way_name(i))) {
			return i;
		}
	}
	return -1;
}

// Adds a track like t (its net, connection, layer and width) along s.
static void add_track(struct router *rt, struct pcb_track t, struct pcb_seg s)
{
	t.n = 2;
	t.xy = pcb_alloc(4 * sizeof *t.xy);
	t.xy[0] = s.a.x;
	t.xy[1] = s.a.y;
	t.xy[2] = s.b.x;
	t.xy[3] = s.b.y;
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
}

// The neck of pad s of part q on its plane's layer, a track like t: out
// of the pad along its longer side, away from the middle of the part,
// past the clearance of the pour, so the pad joins its plane by the neck
// alone.
static void neck(struct router *rt, struct pcb_track t,
		 const struct pcb_part *q, const struct pcb_spot *s)
{
	int along_x = s->w >= s->h;
	double ox = s->x - q->x;
	double oy = s->y - q->y;
	double ux = 0;
	double uy = 0;
	double len =
		((along_x ? s->w : s->h) / 2) + rt->b.clearance + (2 * t.w);
	struct pcb_seg sg;

	if (along_x) {
		ux = ox < 0 ? -1 : 1;
	} else {
		uy = oy < 0 ? -1 : 1;
	}
	sg.a = (struct pcb_pt){ s->x, s->y };
	sg.b = (struct pcb_pt){ s->x + (ux * len), s->y + (uy * len) };
	t.layer = s->layer;
	add_track(rt, t, sg);
	if (rt->all->verbose && !rt->later) {
		(void)fprintf(stderr, "%s: neck of %s (%s) on its plane\n",
			      rt->b.net[t.net].name, q->name, pcb_ref(q));
	}
}

long part_of_key(const struct router *rt, int n, const char *key, size_t *pad)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		char *k = pcb_pad_key(&rt->b, rt->b.net[n].end[j].part,
				      rt->b.net[n].end[j].pad);
		int same = !strcmp(k, key);

		free(k);
		if (same) {
			if (pad) {
				*pad = rt->b.net[n].end[j].pad;
			}
			return (long)rt->b.net[n].end[j].part;
		}
	}
	return -1;
}

int decap_at_pin(const struct router *rt, size_t q, struct pcb_end e[2])
{
	struct pcb_decap dc;
	struct pcb_spot s;
	int lay = -1;

	memset(&dc, 0, sizeof dc);
	if (rt->b.part[q].outside || !pcb_decap(&rt->b, q, &dc) ||
	    dc.far > dc.len || rt->b.net[dc.net].plane < 0 ||
	    rt->b.part[dc.pin.part].outside) {
		return 0;
	}
	e[0].part = q;
	e[0].pad = dc.pad;
	e[1] = dc.pin;
	for (int k = 0; k < 2; k++) {
		pcb_spot(&rt->b, &rt->b.part[e[k].part], e[k].pad, &s);
		if (s.layer >= 0 && lay >= 0 && s.layer != lay) {
			return 0;
		}
		lay = s.layer >= 0 ? s.layer : lay;
	}
	return 1;
}

int decap_link(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	struct pcb_end e[2];
	size_t pad = 0;
	long q = k->tee ? -1 : part_of_key(rt, k->net, k->a, &pad);
	char *pin = NULL;
	int same = 0;

	if (q < 0 || !decap_at_pin(rt, (size_t)q, e) || e[0].pad != pad) {
		return 0;
	}
	pin = pcb_pad_key(&rt->b, e[1].part, e[1].pad);
	same = !strcmp(pin, k->b);
	free(pin);
	return same;
}

// Whether connection l, of a plane's net, ends on a pad that has no
// via of its own, joined by the track of an on or path statement
// (pcb_on_table): then it is that pad's way to the plane, not its first
// pad's, whose via the pad shares.
static int to_viafree(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t pad = 0;
	long q = k->tee || rt->b.net[k->net].plane < 0 ?
			 -1 :
			 part_of_key(rt, k->net, k->b, &pad);

	return q >= 0 && rt->onfrom[q][pad] != NULL;
}

int has_link(const struct router *rt, int n, const char *key, int decap)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].a, key) &&
		    decap_link(rt, l) == decap && !to_viafree(rt, l)) {
			return 1;
		}
	}
	return 0;
}

// Whether pad key of net n, a pin, has the track of a decoupling
// capacitor to it, and the capacitor its own way to the plane.
static int decap_way(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].b, key) &&
		    decap_link(rt, l) && has_link(rt, n, rt->b.link[l].a, 0)) {
			return 1;
		}
	}
	return 0;
}

// Whether a decoupling capacitor of a block not routed here, placed,
// decouples pad e of net n: the round of its block joins them, and
// the capacitor's via is the pad's way to the plane.
static int decap_later(const struct router *rt, int n, const struct pcb_end *e)
{
	for (size_t q = 0; rt->scope && q < rt->b.npart; q++) {
		struct pcb_decap dc;

		if (rt->b.part[q].placed &&
		    !of_group(rt->b.part[q].name, rt->scope) &&
		    pcb_decap_any(&rt->b, q, &dc) && dc.net == n &&
		    dc.pin.part == e->part && dc.pin.pad == e->pad) {
			return 1;
		}
	}
	return 0;
}

// A pad of a plane net that wants a via: its end, its spot, its part,
// the width of its neck, the way the source says (-1 for none) and the
// distance it says (NAN for none); of via PIN at DX DY of PART, its
// statement, else NULL, and the place it says; whether its neck may be
// narrowed to pass straight (neck_narrow).
struct via_pad {
	const struct pcb_end *e;
	struct pcb_spot s;
	const struct pcb_part *q;
	double w;
	int want;
	int net;
	double dist;
	const struct pcb_stmt *at;
	struct pcb_pt pt;
	int narrow;
	int got; // The way its via was found, or -1.
	// Whether its neck keeps off the necks of its net too, not only
	// its other tracks (neck_ok).
	int apart;
	const struct pcb_stmt *bare; // Its statement via PIN, if so.
};

// Whether the pad of vp has a pin with a hole too, which needs no via.
static int holed(const struct via_pad *vp)
{
	const struct fp *f = vp->q->fp;

	for (size_t p = 0; p < f->npad; p++) {
		if (f->pad[p].hole &&
		    !strcmp(f->pad[p].name, f->pad[vp->e->pad].name)) {
			return 1;
		}
	}
	return 0;
}

// The way a via statement says the via of the pad of vp goes, or -1;
// its distance, if it says one, into vp->dist, else NAN; of via PIN at
// DX DY of PART, the statement into vp->at and its place into vp->pt.
static int via_way(const struct router *rt, struct via_pad *vp)
{
	int want = -1;

	vp->dist = NAN;
	vp->at = NULL;
	vp->bare = NULL;
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };

		if (pcb_is_via(st) && pcb_pin(&rt->b, st->w[1], &at) &&
		    at.part == vp->e->part &&
		    (pcb_one_pad(st->w[1]) ?
			     at.pad == vp->e->pad :
			     !strcmp(vp->q->fp->pad[at.pad].name,
				     vp->q->fp->pad[vp->e->pad].name))) {
			int exactly = pcb_via_point(&rt->b, st, &vp->pt);

			want = exactly || st->n < 3 ? -1 : way_word(st->w[2]);
			vp->dist = st->n == 4 ? pcb_via_dist(st) : NAN;
			vp->at = exactly ? st : NULL;
			vp->bare = st->n == 2 ? st : NULL;
		}
	}
	return want;
}

// Whether the neck from the pad of vp to a via at (x, y) keeps clear,
// and doubles no track of its net (pcb_side_by_side: a neck along the
// track of a capacitor to its pin, which the next run would make anew
// as copper laid twice).
// Whether neck t of the pad of vp runs along the line from that pad to
// another pad on its layer that a statement joins it to by a track laid
// after the vias (rt->line: on LAYER PIN PIN, path, via PIN by PIN2):
// the neck would double that track.
static int along_line(const struct router *rt, const struct via_pad *vp,
		      const struct pcb_track *t)
{
	const struct fp *f = vp->q->fp;

	for (size_t i = 0; i < 2 * rt->nline; i++) {
		struct pcb_end p = rt->line[i];
		struct pcb_end o = rt->line[i ^ 1U];
		struct pcb_spot sp;

		if (p.part != vp->e->part ||
		    strcmp(f->pad[p.pad].name, f->pad[vp->e->pad].name) != 0 ||
		    !rt->b.part[o.part].placed) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[o.part], o.pad, &sp);
		double xy[4] = { sp.x, sp.y, vp->s.x, vp->s.y };
		struct pcb_track u = { vp->net, vp->s.layer, -1, vp->w, xy, 2 };

		if (sp.layer == vp->s.layer && pcb_side_by_side(t, &u, NULL)) {
			return 1;
		}
	}
	return 0;
}

// Takes into rt->line the pair of a decoupling capacitor that stands
// at its supply pin (as decap_at_pin) and that pin, one of them a part
// of this round and the other outside it: the round round both lays
// their track, after this round's vias, so no neck here doubles it.
static void decap_lines(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		struct pcb_decap dc;
		struct pcb_spot s[2];
		const struct pcb_part *p = &rt->b.part[q];

		memset(&dc, 0, sizeof dc);
		if (!p->placed || !pcb_decap(&rt->b, q, &dc) ||
		    dc.far > dc.len || rt->b.net[dc.net].plane < 0 ||
		    !p->outside == !rt->b.part[dc.pin.part].outside) {
			continue;
		}
		pcb_spot(&rt->b, p, dc.pad, &s[0]);
		pcb_spot(&rt->b, &rt->b.part[dc.pin.part], dc.pin.pad, &s[1]);
		if (s[0].layer >= 0 && s[1].layer >= 0 &&
		    s[0].layer != s[1].layer) {
			continue;
		}
		rt->line[2 * rt->nline].part = q;
		rt->line[2 * rt->nline].pad = dc.pad;
		rt->line[(2 * rt->nline) + 1] = dc.pin;
		rt->nline++;
	}
}

void stmt_lines(struct router *rt)
{
	size_t room = 1 + rt->b.npart;

	for (size_t i = 0; i < rt->b.nstmt; i++) {
		room += (size_t)rt->b.stmt[i].n;
	}
	rt->line = pcb_alloc(2 * room * sizeof *rt->line);
	rt->by = (const struct pcb_stmt **)pcb_alloc((rt->b.nstmt + 1) *
						     sizeof *rt->by);
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int by = pcb_is_via_by(st);
		int from = by ? 1 : 2;
		int step = by ? 2 : 1;

		if (by) {
			rt->by[rt->nby++] = st;
		} else if (!(!strcmp(st->w[0], "on") && st->n == 4) &&
			   !(!strcmp(st->w[0], "path") && st->n >= 4)) {
			continue;
		}
		for (int j = from; j + step < st->n; j += step) {
			struct pcb_end a = { 0, 0 };
			struct pcb_end c = { 0, 0 };

			if (pcb_pin(&rt->b, st->w[j], &a) &&
			    pcb_pin(&rt->b, st->w[j + step], &c)) {
				rt->line[2 * rt->nline] = a;
				rt->line[(2 * rt->nline) + 1] = c;
				rt->nline++;
			}
			if (by) {
				break;
			}
		}
	}
	decap_lines(rt);
}

// The neck of the pad of vp to a via at at, square out of the pad
// (pcb_neck_path), its jog by the pad or else by the via, into t, its
// corners at xy (room for 4); returns 0 if there is no such neck.
static int neck_track(const struct router *rt, const struct via_pad *vp,
		      const double at[2], int jog, double xy[8],
		      struct pcb_track *t)
{
	const double p[2] = { vp->s.x, vp->s.y };

	*t = (struct pcb_track){ vp->net, vp->s.layer, -1, vp->w, xy, 0 };
	t->n = pcb_neck_path(&vp->s, p, at, vp->w, rt->b.via_dia, jog, xy);
	return t->n > 0;
}

// Whether a neck t of the pad of vp keeps clear: each run keeps every
// rule of copper (pcb_piece_legal, the rule broken into br), and it
// doubles no track of its net (pcb_side_by_side: a neck along the
// track of a capacitor to its pin, which the next run would make anew
// as copper laid twice; the neck of another pad beside it, each square
// out of its pad, is none), nor a statement's (along_line); else 0,
// what is in the way into *who.
static int neck_ok(const struct router *rt, const struct via_pad *vp,
		   const struct pcb_track *t, const char **who,
		   struct pcb_breach *br)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];

		if (u->net == vp->net && u->layer == vp->s.layer &&
		    (vp->apart || !pcb_is_neck(&rt->b, u->link)) &&
		    pcb_side_by_side(t, u, NULL)) {
			*who = "a track of its own net, which it would double";
			return 0;
		}
	}
	if (along_line(rt, vp, t)) {
		*who = "the track a statement lays to another pin, which it "
		       "would double";
		return 0;
	}
	for (size_t j = 1; j < t->n; j++) {
		struct pcb_piece p = pcb_seg_piece(&rt->b, t, j);

		if (!pcb_piece_legal(&rt->b, &p, !alone(rt), br)) {
			*who = br->who;
			return 0;
		}
		for (size_t i = 0; i < rt->npend; i++) {
			const struct pcb_via *v = &rt->pend[i];
			struct pcb_piece o = pcb_via_piece(&rt->b, v);

			if (v->net != vp->net &&
			    (pcb_gap(&p, &o) < rt->b.clearance - PCB_SLACK ||
			     pcb_hole_gap(&rt->b, &p, &o) <
				     rt->b.holegap - PCB_SLACK)) {
				*who = "the via a statement places beside it";
				return 0;
			}
		}
	}
	return 1;
}

// Whether neck t of the pad of vp, one straight run that does not keep
// clear at its width, does narrowed (pcb(5) Widths): the widest of
// steps of NECK_STEP down from its width to rule track that keeps
// clear (neck_ok), into t->w.
static int neck_narrow(const struct router *rt, const struct via_pad *vp,
		       struct pcb_track *t)
{
	const char *by = NULL;
	struct pcb_breach br;
	double w = t->w;
	double lo = rt->b.track;
	int k0 = 0;
	int k1 = 0;

	if (t->n != 2 || lo >= w - NECK_STEP) {
		return 0;
	}
	// Steps above lo: k0 keeps clear, k1 does not.
	k1 = (int)floor(((w - lo) / NECK_STEP) + SAME);
	t->w = lo;
	if (!neck_ok(rt, vp, t, &by, &br)) {
		t->w = w;
		return 0;
	}
	while (k1 - k0 > 1) {
		int k = (k0 + k1) / 2;

		t->w = lo + (k * NECK_STEP);
		if (neck_ok(rt, vp, t, &by, &br)) {
			k0 = k;
		} else {
			k1 = k;
		}
	}
	t->w = lo + (k0 * NECK_STEP);
	return 1;
}

// Whether a neck of the pad of vp to a via at at keeps clear (neck_ok):
// of the shapes of neck_track, the first that does into t over xy, else
// with vp->narrow the straight one narrowed (neck_narrow); else 0, what
// is in the way of the first into *who, and br the rule it breaks (its
// rule NULL for none).
static int neck_shape(const struct router *rt, const struct via_pad *vp,
		      const double at[2], double xy[8], struct pcb_track *t,
		      const char **who, struct pcb_breach *br)
{
	static struct pcb_breach first;
	const char *by = NULL;

	*who = NULL;
	br->rule = NULL;
	for (int jog = 0; jog < 2; jog++) {
		if (!neck_track(rt, vp, at, jog, xy, t)) {
			continue;
		}
		first.rule = NULL;
		if (neck_ok(rt, vp, t, &by, &first)) {
			return 1;
		}
		if (!*who) {
			*who = by;
			*br = first;
		}
	}
	if (vp->narrow && neck_track(rt, vp, at, 0, xy, t) &&
	    neck_narrow(rt, vp, t)) {
		return 1;
	}
	if (!*who) {
		*who = "the pad's edge: no neck square out of the pad reaches "
		       "it";
	}
	return 0;
}

// Whether a neck of the pad of vp to a via at at keeps clear
// (neck_shape); else 0, what is in the way into *who.
static int neck_clear(const struct router *rt, const struct via_pad *vp,
		      const double at[2], const char **who)
{
	static struct pcb_breach br;
	double xy[8];
	struct pcb_track t;

	return neck_shape(rt, vp, at, xy, &t, who, &br);
}

// The score of the first place clear along the way d (0 right, 1 up, 2
// left, 3 down) from the pad of vp (out from the part rather than over it), its place into at;
// FAR if none is, and what is in the way at the first of them the via
// gap off the pad, where a designer looks first, copied into who (of
// PAD_LABEL_LEN, if not NULL: a label is a buffer the next overwrites).
// The places run VIA_TO - VIA_FROM long from the first the via gap off
// the pad's edge along the way, however large the pad (a D2PAK's tab),
// but never nearer its center than VIA_FROM.
static double via_along(const struct router *rt, const struct via_pad *vp,
			int d, double at[2], char *who)
{
	const struct pcb_spot *s = &vp->s;
	double a = d * PI / VIA_HALF;
	double ux = cos(a);
	double uy = sin(a);
	double ox = s->x - vp->q->x;
	double oy = s->y - vp->q->y;
	double out = 1;

	if (hypot(ox, oy) > TOUCH) {
		out = ((ux * ox) + (uy * oy)) / hypot(ox, oy);
	}
	int n = steps_below(VIA_TO - VIA_FROM, CELL);
	int k0 = 0;
	int told = 0;

	while (k0 < steps_below(VIA_PAD_MAX, CELL) &&
	       pcb_spot_dist(s, s->x + (ux * (VIA_FROM + (k0 * CELL))),
			     s->y + (uy * (VIA_FROM + (k0 * CELL)))) <
		       (rt->b.via_dia / 2) + rt->b.viagap - TOUCH) {
		k0++;
	}
	at[0] = s->x; // The pad's, should no place be tried.
	at[1] = s->y;
	for (int k = k0; k < k0 + n; k++) {
		double t = VIA_FROM + (k * CELL);
		struct disk_on v = { s->x + (ux * t), s->y + (uy * t),
				     rt->b.via_dia / 2, -1, vp->net };
		const char *by = "";

		at[0] = v.x;
		at[1] = v.y;
		if (free_at(rt, &v, &by) && neck_clear(rt, vp, at, &by)) {
			return t - (out * OUT_SHARE);
		}
		if (who && !told &&
		    pcb_spot_dist(s, v.x, v.y) > v.r + rt->b.viagap - TOUCH) {
			(void)snprintf(who, PAD_LABEL_LEN, "%s",
				       *by ? by : "the pad itself");
			told = 1;
		}
	}
	return FAR;
}

// Whether a straight neck from the pad of vp to a via at at keeps clear
// (neck_ok): the neck to a via a statement places where no square one
// reaches, the source's own (pcb_link_stated).
static int straight_neck(const struct router *rt, const struct via_pad *vp,
			 const double at[2])
{
	double xy[4] = { vp->s.x, vp->s.y, at[0], at[1] };
	struct pcb_track t = { vp->net, vp->s.layer, -1, vp->w, xy, 2 };
	struct pcb_breach br;
	const char *by = NULL;

	br.rule = NULL;
	return neck_ok(rt, vp, &t, &by, &br);
}

// Whether the via at (x, y) of the pad of vp, and its neck square out
// of the pad (neck_track), or with none clear straight from it
// (straight_neck), keep every rule (as free_at and neck_clear
// hold them);
// else 0, the rule broken, by how much and where into who, of
// PAD_LABEL_LEN.
static int via_here(const struct router *rt, const struct via_pad *vp,
		    const double at[2], char *who)
{
	struct pcb_breach br;
	struct pcb_seg dot = { { at[0], at[1] }, { at[0], at[1] } };
	struct pcb_piece v = pcb_new_piece(vp->net, -1, dot, rt->b.via_dia);
	double xy[8];
	struct pcb_track t;
	const char *by = "";
	char text[PAD_LABEL_LEN];

	memset(&br, 0, sizeof br);
	if (!pcb_piece_legal(&rt->b, &v, !alone(rt), &br)) {
		pcb_breach_text(&br, text, sizeof text);
		(void)snprintf(who, PAD_LABEL_LEN, "it %.1100s", text);
		return 0;
	}
	if (!neck_shape(rt, vp, at, xy, &t, &by, &br) &&
	    !straight_neck(rt, vp, at)) {
		if (br.rule) {
			pcb_breach_text(&br, text, sizeof text);
			(void)snprintf(who, PAD_LABEL_LEN, "it %.1100s", text);
		} else {
			(void)snprintf(who, PAD_LABEL_LEN, "%s", by);
		}
		return 0;
	}
	return 1;
}

// The place a via statement says for the via of the pad of vp, exactly
// (exact): at the distance it says out along its way, or at the point
// it says; into at.
static void exact_place(const struct via_pad *vp, double at[2])
{
	double a = vp->want * PI / VIA_HALF;

	if (vp->at) {
		at[0] = vp->pt.x;
		at[1] = vp->pt.y;
	} else {
		at[0] = vp->s.x + (cos(a) * vp->dist);
		at[1] = vp->s.y + (sin(a) * vp->dist);
	}
}

// Takes into rt->pend the via of the pad of vp at the place its
// statement says (exact_place).
static void pend_via(struct router *rt, const struct via_pad *vp)
{
	double at[2];

	exact_place(vp, at);
	rt->pend = pcb_grow(rt->pend, rt->npend, sizeof *rt->pend);
	rt->pend[rt->npend++] = (struct pcb_via){
		vp->net, -1, at[0], at[1], rt->b.via_dia, rt->b.via_drill
	};
}

// The place of the via of the pad of vp at the distance its via
// statement says, out along its way, or at the point it says, into at,
// if it is clear there; else 0, what is in the way there into who, of
// PAD_LABEL_LEN.
static int via_at(const struct router *rt, const struct via_pad *vp,
		  double at[2], char *who)
{
	struct disk_on v = { 0, 0, rt->b.via_dia / 2, -1, vp->net };
	const char *by = "";

	exact_place(vp, at);
	if (vp->at) {
		return via_here(rt, vp, at, who);
	}
	v.x = at[0];
	v.y = at[1];
	if (free_at(rt, &v, &by) && neck_clear(rt, vp, at, &by)) {
		return 1;
	}
	(void)snprintf(who, PAD_LABEL_LEN, "%s", *by ? by : "the pad itself");
	return 0;
}

// Whether the via statement of the pad of vp says where its via stands.
static int exact(const struct via_pad *vp)
{
	return vp->at || (vp->want >= 0 && isfinite(vp->dist));
}

static int pad_way(const struct via_pad *vp);

// The words of where the via of vp was looked for, the way (and the
// distance its statement says) of the pad, or the point it says, into
// buf of VIA_WHERE_LEN.
static const char *via_where(const struct via_pad *vp, char *buf)
{
	const char *way = way_name(vp->want >= 0 ? vp->want : pad_way(vp));

	if (vp->at) {
		(void)snprintf(buf, VIA_WHERE_LEN,
			       "at %.3f %.3f (%.20s %.20s "
			       "of the frame of %.40s)",
			       vp->pt.x, vp->pt.y, vp->at->w[3], vp->at->w[4],
			       vp->at->w[6]);
	} else if (exact(vp)) {
		(void)snprintf(buf, VIA_WHERE_LEN, "%s at %.3f mm of the pad",
			       way, vp->dist);
	} else {
		(void)snprintf(buf, VIA_WHERE_LEN, "%s of the pad", way);
	}
	return buf;
}

// Notes the way via PIN, saying none, found for the via of vp at at.
static void via_chosen(const struct router *rt, const struct via_pad *vp,
		       const double at[2])
{
	if (!vp->bare || vp->got < 0 || rt->later) {
		return;
	}
	(void)fflush(stdout);
	(void)fprintf(stderr,
		      "%s:%d: note: via %s: %s, its via %.3f mm from the "
		      "pad's center, the shortest neck that fits\n",
		      rt->b.file, vp->bare->line, vp->bare->w[1],
		      way_name(vp->got),
		      hypot(at[0] - vp->s.x, at[1] - vp->s.y));
}

// The words a fault of no room for the via of vp tries, into buf of
// VIA_TRY_LEN: of a via its statement places exactly, another place;
// else the ways (via PIN WAY) whose via fits, each measured from the
// pad's center, or that none does.
static const char *via_try(const struct router *rt, const struct via_pad *vp,
			   char *buf)
{
	size_t n = 0;

	if (vp->at) {
		return "try: via PIN at DX DY of PART, another point, or move "
		       "the part or what is in the way";
	}
	if (exact(vp)) {
		return "try: via PIN WAY DIST, another way or distance";
	}
	buf[0] = 0;
	for (int d = 0; d < VIA_WAYS; d++) {
		double here[2];

		if (d == vp->want ||
		    via_along(rt, vp, d, here, NULL) > NEAR_FAR) {
			continue;
		}
		n += (size_t)snprintf(
			buf + n, VIA_TRY_LEN - n, "%svia %s.%s %s (at %.3f mm)",
			n ? ", " : "the ways that fit: ", vp->q->name,
			vp->q->fp->pad[vp->e->pad].name, way_name(d),
			hypot(here[0] - vp->s.x, here[1] - vp->s.y));
		n = n < VIA_TRY_LEN ? n : VIA_TRY_LEN - 1;
	}
	return n ? buf :
		   "no way of the pad fits a via: move the part or what is "
		   "in the way";
}

// The way straight out of the pad of vp, of right, up, left and down,
// away from the middle of its part: along a long pad (pcb_pad_ends), a
// lead's; of any other, along x or y, as the pad stands farther out.
static int pad_way(const struct via_pad *vp)
{
	const struct pcb_spot *s = &vp->s;
	double e[2][2];
	double ox = s->x - vp->q->x;
	double oy = s->y - vp->q->y;
	int along_x = pcb_pad_ends(s, e) == 2 ? s->w > s->h :
						fabs(ox) >= fabs(oy);

	if (along_x) {
		return ox < 0 ? 2 : 0;
	}
	return oy < 0 ? 3 : 1;
}

// The place for the via of the pad of vp, into at: where its statement
// says exactly, its neck narrowed if it must be (via_at); else the
// nearest clear straight out of the pad (pad_way), or the way the
// source says; with no statement and none clear there, the best of the
// other ways along x and y (via_along), and no other.  Returns 0 if
// none is, what is in the way straight out (or the way the source says)
// into who, of PAD_LABEL_LEN.
static int via_spot_once(const struct router *rt, struct via_pad *vp,
			 double at[2], char *who)
{
	vp->narrow = exact(vp);
	vp->got = -1;
	if (vp->narrow) {
		return via_at(rt, vp, at, who);
	}
	int out = vp->want >= 0 ? vp->want : pad_way(vp);
	double best = via_along(rt, vp, out, at, who);

	vp->got = out;
	// Of no way said, the way of the shortest neck that fits, the first
	// of right, up, left, down if two tie; the pad's own way first.
	for (int d = 0;
	     vp->want < 0 && (best > NEAR_FAR || vp->bare) && d < VIA_WAYS;
	     d++) {
		double here[2];
		double score = d == out ? FAR :
					  via_along(rt, vp, d, here, NULL);

		if (score < best - TOUCH) {
			best = score;
			vp->got = d;
			at[0] = here[0];
			at[1] = here[1];
		}
	}
	return best <= NEAR_FAR;
}

// The place for the via of the pad of vp, as via_spot_once: but for
// one its statement places exactly, first one whose neck keeps off the
// necks of its net too (apart), else any.
static int via_spot(const struct router *rt, struct via_pad *vp, double at[2],
		    char *who)
{
	vp->apart = !exact(vp);
	if (vp->apart && via_spot_once(rt, vp, at, NULL)) {
		return 1;
	}
	vp->apart = 0;
	return via_spot_once(rt, vp, at, who);
}

// Takes the copper of the rounds round this one off the board (on 0)
// or puts it back (on 1).
static void outer_set(struct router *rt, int on)
{
	size_t k = 0;

	if (on) {
		for (size_t i = 0; i < rt->nouter_track; i++) {
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = rt->outer_track[i];
		}
		for (size_t i = 0; i < rt->nouter_via; i++) {
			rt->b.via = pcb_grow(rt->b.via, rt->b.nvia,
					     sizeof *rt->b.via);
			rt->b.via[rt->b.nvia++] = rt->outer_via[i];
		}
		rt->nouter_track = rt->nouter_via = 0;
		return;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == OUTER) {
			rt->outer_track = pcb_grow(rt->outer_track,
						   rt->nouter_track,
						   sizeof *rt->outer_track);
			rt->outer_track[rt->nouter_track++] = rt->b.track_[i];
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	k = 0;
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].link == OUTER) {
			rt->outer_via = pcb_grow(rt->outer_via, rt->nouter_via,
						 sizeof *rt->outer_via);
			rt->outer_via[rt->nouter_via++] = rt->b.via[i];
		} else {
			rt->b.via[k++] = rt->b.via[i];
		}
	}
	rt->b.nvia = k;
}

// Takes the copper later_vias laid off the board (on 0), or puts back
// (on 1) what of it keeps clear of a via at at (NULL: all), and the
// necks of those vias and the vias of those necks that do.
static void later_set(struct router *rt, int on, const double *at)
{
	struct pcb *b = &rt->b;

	if (!on) {
		size_t k = 0;

		for (size_t i = 0; i < b->ntrack; i++) {
			if (b->track_[i].link == LATER) {
				rt->later_track = pcb_grow(
					rt->later_track, rt->nlater_track,
					sizeof *rt->later_track);
				rt->later_track[rt->nlater_track++] =
					b->track_[i];
			} else {
				b->track_[k++] = b->track_[i];
			}
		}
		b->ntrack = k;
		k = 0;
		for (size_t i = 0; i < b->nvia; i++) {
			if (b->via[i].link == LATER) {
				rt->later_via = pcb_grow(rt->later_via,
							 rt->nlater_via,
							 sizeof *rt->later_via);
				rt->later_via[rt->nlater_via++] = b->via[i];
			} else {
				b->via[k++] = b->via[i];
			}
		}
		b->nvia = k;
		pcb_index_stale(b);
		return;
	}
	unsigned char *gone = pcb_alloc(rt->nlater_via + 1);
	struct pcb_seg dot = { { at ? at[0] : 0, at ? at[1] : 0 },
			       { at ? at[0] : 0, at ? at[1] : 0 } };
	struct pcb_piece v = pcb_new_piece(-1, -1, dot, b->via_dia);

	memset(gone, 0, rt->nlater_via + 1);
	for (size_t i = 0; at && i < rt->nlater_via; i++) {
		const struct pcb_via *w = &rt->later_via[i];
		struct pcb_seg d = { { w->x, w->y }, { w->x, w->y } };
		struct pcb_piece o = pcb_new_piece(-1, -1, d, w->dia);

		gone[i] = pcb_gap(&v, &o) < b->clearance;
	}
	for (size_t i = 0; i < rt->nlater_track; i++) {
		struct pcb_track *t = &rt->later_track[i];
		int drop = 0;

		for (size_t j = 1; at && !drop && j < t->n; j++) {
			struct pcb_seg g = {
				{ t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] }
			};
			struct pcb_piece o = pcb_new_piece(-1, -1, g, t->w);

			drop = pcb_gap(&v, &o) < b->clearance;
		}
		for (size_t j = 0; j < rt->nlater_via; j++) {
			const struct pcb_via *w = &rt->later_via[j];
			int end = hypot(t->xy[(2 * t->n) - 2] - w->x,
					t->xy[(2 * t->n) - 1] - w->y) < TOUCH;

			drop |= end && gone[j];
			gone[j] |= (unsigned char)(end && drop);
		}
		if (drop) {
			free(t->xy);
		} else {
			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = *t;
		}
	}
	for (size_t i = 0; i < rt->nlater_via; i++) {
		if (!gone[i]) {
			b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
			b->via[b->nvia++] = rt->later_via[i];
		}
	}
	rt->nlater_track = rt->nlater_via = 0;
	free(gone);
	pcb_index_stale(b);
}

// Finds the place of the via of vp (via_spot); one its statement places
// exactly takes its place whatever copper of the rounds round this one
// is there, which their rounds then lay anew round it.  The vias
// later_vias laid give way: the round's own come first, and those it
// comes on go (later_set).
static int place_via(struct router *rt, struct via_pad *vp, double at[2],
		     char *who)
{
	int ok = 0;

	later_set(rt, 0, NULL);
	if (!exact(vp)) {
		ok = via_spot(rt, vp, at, who);
	} else {
		outer_set(rt, 0);
		ok = via_spot(rt, vp, at, who);
		outer_set(rt, 1);
	}
	later_set(rt, 1, ok ? at : NULL);
	return ok;
}

// Adds the via at to the pad of vp, of key, on a neck track, narrowed
// if it must be (neck_shape) to a via its statement places exactly.
static void add_via(struct router *rt, const struct via_pad *vp,
		    const char *key, const double at[2])
{
	int n = vp->net;
	int l = pcb_add_link(&rt->b, n, key, "via", vp->w);
	struct pcb_via v = {
		n, l, at[0], at[1], rt->b.via_dia, rt->b.via_drill
	};
	struct via_pad np = *vp;
	struct pcb_track t;
	double xy[8];

	rt->b.via = pcb_grow(rt->b.via, rt->b.nvia, sizeof *rt->b.via);
	rt->b.via[rt->b.nvia++] = v;
	const char *by = NULL;
	struct pcb_breach br;

	np.narrow = exact(vp);
	if (!neck_shape(rt, &np, at, xy, &t, &by, &br)) {
		// None square is clear (via_here holds the via a statement
		// places): straight, the source's own (pcb_link_stated).
		t = (struct pcb_track){ n, vp->s.layer, l, vp->w, xy, 2 };
		xy[0] = vp->s.x;
		xy[1] = vp->s.y;
		xy[2] = at[0];
		xy[3] = at[1];
	}
	rt->b.link[l].w = t.w;
	t.link = l;
	t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
	memcpy(t.xy, xy, 2 * t.n * sizeof *t.xy);
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
	if (rt->all->verbose && !rt->later) {
		(void)fprintf(stderr, "%s: via of %s.%s (%s) at %.3f %.3f\n",
			      rt->b.net[n].name, vp->q->name,
			      vp->q->fp->pad[vp->e->pad].name, pcb_ref(vp->q),
			      at[0], at[1]);
	}
}

// The via of the pad of key of net n, of its own connection to it, or
// NULL.
static const struct pcb_via *own_via(const struct router *rt, int n,
				     const char *key)
{
	for (size_t i = 0; i < rt->b.nvia; i++) {
		long l = rt->b.via[i].link;

		if (l >= 0 && rt->b.link[l].net == n &&
		    !strcmp(rt->b.link[l].a, key) &&
		    !strcmp(rt->b.link[l].b, "via")) {
			return &rt->b.via[i];
		}
	}
	return NULL;
}

int end_spot(struct router *rt, const struct conn *cn, const struct pcb_end *e,
	     struct pcb_spot *s, char *why)
{
	int n = cn->net;
	struct via_pad vp;
	const struct pcb_via *v = NULL;
	char *pkey = NULL;
	double at[2] = { 0, 0 };
	int ok = 1;

	vp.e = e;
	vp.q = &rt->b.part[e->part];
	vp.net = n;
	vp.narrow = 0;
	vp.apart = 0;
	pcb_spot(&rt->b, vp.q, e->pad, &vp.s);
	*s = vp.s;
	if (vp.s.layer < 0 || vp.s.layer == cn->layer) {
		return 1;
	}
	pkey = pcb_pad_key(&rt->b, e->part, e->pad);
	v = own_via(rt, n, pkey);
	if (v) {
		at[0] = v->x;
		at[1] = v->y;
	} else {
		char who[PAD_LABEL_LEN] = "";

		vp.w = pcb_neck_width(&rt->b, e->part, e->pad, n);
		vp.want = via_way(rt, &vp);
		ok = place_via(rt, &vp, at, who);
		if (ok) {
			add_via(rt, &vp, pkey, at);
		} else {
			char where[VIA_WHERE_LEN];
			char try[VIA_TRY_LEN];

			(void)snprintf(why, STUCK_LEN / 2,
				       "no room for the via of %s.%s (%s), not "
				       "on that layer; in the way %s: %s; %s",
				       vp.q->name, vp.q->fp->pad[e->pad].name,
				       pcb_ref(vp.q), via_where(&vp, where),
				       who, via_try(rt, &vp, try));
		}
	}
	free(pkey);
	s->x = at[0];
	s->y = at[1];
	s->w = s->h = rt->b.via_dia;
	s->shape = PAD_CIRCLE;
	s->layer = -1;
	return ok;
}

void region_faults(struct router *rt)
{
	for (size_t i = 0; !rt->scope && i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		const char *net = rt->b.net[v->net].name;
		size_t k = 0;
		long q = v->link < 0 ? -1 :
				       part_of_key(rt, v->net,
						   rt->b.link[v->link].a, &k);

		if (q < 0 || rt->b.net[v->net].plane < 0 || rt->onfrom[q][k] ||
		    pcb_region_at(&rt->b, v->net, -1, v->x, v->y,
				  (v->dia / 2) - SNAP)) {
			continue;
		}
		pcb_error(&rt->b, 0,
			  "net %s: the via of %s.%s (%s) at %.3f %.3f stands "
			  "in no region of its plane; name a thing there in a "
			  "statement layer NAME plane %s over THING..., turn "
			  "the via (via PIN WAY), or join the pin by a track "
			  "to one that has a region: on LAYER PIN PIN",
			  net, rt->b.part[q].name,
			  rt->b.part[q].fp->pad[k].name,
			  pcb_ref(&rt->b.part[q]), v->x, v->y, net);
	}
	for (size_t q = 0; !rt->scope && q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			int n = rt->padnet[q][k];
			struct pcb_spot sp;

			pcb_spot(&rt->b, p, k, &sp);
			if (n < 0 || rt->b.net[n].plane < 0 || sp.layer >= 0 ||
			    rt->onfrom[q][k] ||
			    pcb_region_at(&rt->b, n, -1, sp.x, sp.y,
					  (sp.w / 2) - SNAP)) {
				continue;
			}
			pcb_error(&rt->b, 0,
				  "net %s: the hole of %s.%s (%s) at %.3f %.3f "
				  "stands in no region of its plane; name its "
				  "part in a statement layer NAME plane %s "
				  "over THING..., or join the pin by a track "
				  "to one that has a region: on LAYER PIN PIN",
				  rt->b.net[n].name, p->name,
				  p->fp->pad[k].name, pcb_ref(p), sp.x, sp.y,
				  rt->b.net[n].name);
		}
	}
}

int heats_alike(const struct router *rt, int n, const char *key, double w)
{
	size_t k = 0;
	long q = part_of_key(rt, n, key, &k);
	int o = q >= 0 ? pcb_net_of(&rt->b, (size_t)q, 1 - k) : -1;

	return q < 0 || !pcb_small_two_pin(&rt->b.part[q]) || o < 0 ||
	       rt->b.net[o].plane >= 0 ||
	       w <= pcb_neck_width(&rt->b, (size_t)q, k, n) + SNAP;
}

// The root of node i of the joins up (union-find, its paths halved).
static size_t up_root(size_t *up, size_t i)
{
	while (up[i] != i) {
		up[i] = up[up[i]];
		i = up[i];
	}
	return i;
}

// The node of key among keys, the n pad keys of a net, or the plane's,
// n, for a via or the plane; n + 1 for none.
static size_t key_node(char **keys, size_t n, const char *key)
{
	if (!strcmp(key, "via") || !strcmp(key, "plane")) {
		return n;
	}
	for (size_t i = 0; i < n; i++) {
		if (!strcmp(keys[i], key)) {
			return i;
		}
	}
	return n + 1;
}

// Of net n, whose copper reaches its plane, into a new array: of each
// pad (its ends in order), then of each connection (by its first pad),
// 1 if it is joined through connections, either way, to a via or the
// plane, a hole or a pad in a region of its plane on its layer being
// on it.
static unsigned char *plane_joins(const struct router *rt, int n)
{
	size_t m = rt->b.net[n].nend;
	char **keys = (char **)pcb_alloc((m + 1) * sizeof *keys);
	size_t *up = pcb_alloc((m + 1) * sizeof *up);
	size_t *node = pcb_alloc((rt->b.nlink + 1) * sizeof *node);
	unsigned char *at = pcb_alloc(m + rt->b.nlink + 1);

	for (size_t j = 0; j <= m; j++) {
		up[j] = j;
	}
	for (size_t j = 0; j < m; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];
		struct pcb_spot sp;

		keys[j] = pcb_pad_key(&rt->b, e->part, e->pad);
		pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &sp);
		if (rt->b.part[e->part].placed &&
		    (sp.layer < 0 ||
		     pcb_region_at(&rt->b, n, sp.layer, sp.x, sp.y, 0))) {
			up[up_root(up, j)] = up_root(up, m);
		}
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];
		size_t y = m + 1;

		node[l] = m + 1;
		if (k->net == n) {
			node[l] = key_node(keys, m, k->a);
			y = key_node(keys, m, k->b);
		}
		if (node[l] <= m && y <= m) {
			up[up_root(up, node[l])] = up_root(up, y);
		}
	}
	for (size_t j = 0; j < m; j++) {
		at[j] = up_root(up, j) == up_root(up, m);
		free(keys[j]);
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		at[m + l] = node[l] <= m &&
			    up_root(up, node[l]) == up_root(up, m);
	}
	free((void *)keys);
	free(up);
	free(node);
	return at;
}

// Joins the pad of vp, of key, on its layer, by a track as wide as its
// neck, to the nearest copper of its net that reaches the plane: a pad
// with a via or a hole, or the copper of a via's connection, as a
// connection to the copper of a net is routed (connect_to); returns 0
// if there is none, or no way to it.
static int join_plane(struct router *rt, const struct via_pad *vp,
		      const char *key)
{
	int n = vp->net;
	struct aims am = { NULL, 0, 0, vp->e };
	struct conn cn = { n, vp->w, vp->s.layer };
	size_t m = rt->b.net[n].nend;
	unsigned char *at = plane_joins(rt, n);
	int own = 0;
	int ok = 0;

	for (size_t j = 0; j < m; j++) {
		own |= rt->b.net[n].end[j].part == vp->e->part &&
		       rt->b.net[n].end[j].pad == vp->e->pad && at[j];
	}
	for (size_t j = 0; !own && j < m; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];
		struct aim a = new_aim(AIM_PAD, -1);
		char *k = NULL;

		// A part of another block the round sees is an obstacle,
		// never joined.
		if (!rt->b.part[e->part].placed ||
		    rt->b.part[e->part].outside == PCB_FOREIGN_PART) {
			continue;
		}
		k = pcb_pad_key(&rt->b, e->part, e->pad);
		a.e = *e;
		pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &a.s);
		if (strcmp(k, key) != 0 && heats_alike(rt, n, k, cn.w) &&
		    at[j] &&
		    (a.s.layer < 0 ||
		     (a.s.layer == cn.layer && has_link(rt, n, k, 0)))) {
			add_aim(&am, a);
		}
		free(k);
	}
	for (size_t l = 0; !own && l < rt->b.nlink; l++) {
		if (at[m + l] && !decap_link(rt, l) &&
		    heats_alike(rt, n, rt->b.link[l].a, cn.w)) {
			link_aims(rt, (long)l, &am, cn.layer);
		}
	}
	// Its copper reaching the plane already, it is joined.
	ok = own;
	if (am.n) {
		ok = connect_to(rt, &cn, vp->e, &am);
	}
	free(at);
	free(am.a);
	return ok;
}

// Whether pad key of net n, of part q, is a pad of a block inside the
// round whose section did not join it to its plane: its via is the
// block's, so the round makes none for it.  A block's pad its section
// joined, whose copper the round dropped (it breaks a rule here), is
// joined anew.
static int blocks_pad(const struct router *rt, int n, const char *key,
		      const struct pcb_part *q)
{
	long s = top_block_of(rt, q->name);
	const char *t = NULL;
	size_t kn = strlen(key);
	size_t nn = strlen(rt->b.net[n].name);

	if (s < 0 || (rt->scope && !strcmp(rt->b.stmt[s].w[1], rt->scope))) {
		return 0;
	}
	t = pcb_section(&rt->b, rt->b.stmt[s].w[1]);
	while (t && *t) {
		const char *nl = strchr(t, '\n');

		if (!strncmp(t, "link ", 5) &&
		    !strncmp(t + 5, rt->b.net[n].name, nn) &&
		    t[5 + nn] == ' ' && !strncmp(t + 6 + nn, key, kn) &&
		    t[6 + nn + kn] == ' ') {
			return 0;
		}
		t = nl ? nl + 1 : NULL;
	}
	return 1;
}

// Whether pad key of net n has its via: a connection of it to one.
static int has_via_link(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].a, key) &&
		    !strcmp(rt->b.link[l].b, "via")) {
			return 1;
		}
	}
	return 0;
}

// The step, in mm, a neck is walked in for pads it crosses.
#define CROSS_STEP 0.01

// The first other pad of the net of vp on its layer that its neck to a
// via at at crosses: its index in the net's ends, or -1.
static long crossed_pad(const struct router *rt, const struct via_pad *vp,
			const double at[2])
{
	int n = vp->net;
	double dx = at[0] - vp->s.x;
	double dy = at[1] - vp->s.y;
	int k = steps_upto(hypot(dx, dy), CROSS_STEP);

	for (int i = 1; i <= k; i++) {
		double t = (double)i / k;
		double x = vp->s.x + (t * dx);
		double y = vp->s.y + (t * dy);

		for (size_t j = 0; j < rt->b.net[n].nend; j++) {
			const struct pcb_end *e = &rt->b.net[n].end[j];
			const struct pcb_part *q = &rt->b.part[e->part];
			struct pcb_spot s;

			if ((e->part == vp->e->part && e->pad == vp->e->pad) ||
			    !q->placed || q->outside) {
				continue;
			}
			pcb_spot(&rt->b, q, e->pad, &s);
			if (s.layer == vp->s.layer &&
			    pcb_spot_dist(&s, x, y) <= 0) {
				return (long)j;
			}
		}
	}
	return -1;
}

// Joins the pad of vp (key) to pad j of its net, which has its via, in
// the stead of a via of its own: a run straight on along the axis
// toward that pad, to the line through its middle, then within it to
// its middle.  Not where the track breaks a rule.  Returns whether it
// did.
static int join_pad(struct router *rt, const struct via_pad *vp,
		    const char *key, long j)
{
	int n = vp->net;
	const struct pcb_end *e = &rt->b.net[n].end[j];
	struct pcb_spot s;
	struct conn cn = { n, vp->w, vp->s.layer };
	struct path all = { NULL, 0 };
	char *kb = pcb_pad_key(&rt->b, e->part, e->pad);
	int alx = 0;
	int l = -1;

	if (!has_via_link(rt, n, kb)) {
		free(kb);
		return 0;
	}
	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &s);
	alx = fabs(s.x - vp->s.x) >= fabs(s.y - vp->s.y);
	all.xy = pcb_alloc(6 * sizeof *all.xy);
	all.xy[0] = vp->s.x;
	all.xy[1] = vp->s.y;
	all.xy[2] = alx ? s.x : vp->s.x;
	all.xy[3] = alx ? vp->s.y : s.y;
	all.xy[4] = s.x;
	all.xy[5] = s.y;
	all.n = hypot(all.xy[4] - all.xy[2], all.xy[5] - all.xy[3]) < SAME ? 2 :
									     3;
	l = add_link_track(rt, &cn, key, kb, all);
	free(kb);
	return l >= 0;
}

// Whether copper of net n, a track's end or a via, stands in pad s.
static int copper_at(const struct router *rt, int n, const struct pcb_spot *s)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net == n && (inside_spot(s, t->xy[0], t->xy[1], 0) ||
				    inside_spot(s, t->xy[(2 * t->n) - 2],
						t->xy[(2 * t->n) - 1], 0))) {
			return 1;
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].net == n &&
		    inside_spot(s, rt->b.via[i].x, rt->b.via[i].y, 0)) {
			return 1;
		}
	}
	return 0;
}

// Whether the via of the pad of vp has one place alone: its statement
// places it exactly or says its way, or of the ways of its pad one alone
// fits a via (via_along).
static int sole_way(const struct router *rt, const struct via_pad *vp)
{
	int n = 0;

	if (exact(vp) || vp->want >= 0) {
		return 1;
	}
	for (int d = 0; d < VIA_WAYS; d++) {
		double here[2];

		n += via_along(rt, vp, d, here, NULL) <= NEAR_FAR;
	}
	return n <= 1;
}

// Gives pad e of plane net n its via, or on the plane's own layer its
// neck if it needs one; with no room for the via, if join, joins it to
// its net's copper that has one (join_plane).  Returns 0 if it finds
// neither, which with join is a fault naming what is in the way.  Of
// later_vias, a pad of a part fixed outside the round instead, its via
// kept only where it has but one place (sole_way).
static int pad_via(struct router *rt, int n, const struct pcb_end *e, int join)
{
	struct via_pad vp;
	char *pkey = NULL;
	int ok = 1;
	// Of an area's net: a via its statement asks for, joining no other
	// copper in its stead.
	int area = rt->b.net[n].plane < 0;

	vp.e = e;
	vp.q = &rt->b.part[e->part];
	vp.net = n;
	vp.narrow = 0;
	vp.apart = 0;
	if (!vp.q->placed ||
	    (rt->later ? vp.q->outside != 1 : vp.q->outside != 0)) {
		return 1;
	}
	pcb_spot(&rt->b, vp.q, e->pad, &vp.s);
	if (rt->later && copper_at(rt, n, &vp.s)) {
		return 1; // Its round's copper is there already.
	}
	if (vp.s.layer < 0 || rt->onfrom[e->part][e->pad]) {
		// A hole is on the plane already; the first pin of an on
		// statement is joined by its track.
		return 1;
	}
	pkey = pcb_pad_key(&rt->b, e->part, e->pad);
	vp.w = pcb_neck_width(&rt->b, e->part, e->pad, n);
	// A stitch via is the round's own, at a block's pad too: the round
	// joins the pad to its area.
	if ((area ? has_via_link(rt, n, pkey) : has_link(rt, n, pkey, 0)) ||
	    (!rt->stitching && blocks_pad(rt, n, pkey, vp.q))) {
		free(pkey);
		return 1; // Kept, or a block's.
	}
	if (rt->stitching) {
		join = 0;
	}
	if (!rt->stitching &&
	    pcb_region_at(&rt->b, n, vp.s.layer, vp.s.x, vp.s.y, 0)) {
		if (pcb_relieved(&rt->b, e->part, e->pad)) {
			struct pcb_track t = { 0 };

			t.net = n;
			t.link = pcb_add_link(&rt->b, n, pkey, "plane", vp.w);
			t.w = vp.w;
			neck(rt, t, vp.q, &vp.s);
		}
	} else if (!holed(&vp)) {
		char who[PAD_LABEL_LEN] = "";
		double at[2] = { 0, 0 };

		vp.want = via_way(rt, &vp);
		if (rt->exact_only != exact(&vp)) {
			// Its pass is the other.
			free(pkey);
			return 1;
		}
		if (rt->collect) {
			pend_via(rt, &vp);
			free(pkey);
			return 1;
		}
		// A neck over a pad of its net ends there (vias): in the
		// second sweep at the pad it waited for, which has its via by
		// then, if it joins it.
		long over = area || vp.at || vp.bare ? -1 : rt->cross_to;

		if (over >= 0 && join_pad(rt, &vp, pkey, over)) {
			free(pkey);
			return 1;
		}
		int placed = place_via(rt, &vp, at, who);

		if (placed && rt->later && !sole_way(rt, &vp)) {
			// Its round finds it another place if this one is taken.
			free(pkey);
			return 1;
		}
		if (placed) {
			over = area || vp.at || vp.bare ?
				       -1 :
				       crossed_pad(rt, &vp, at);
			if (over >= 0 && join_pad(rt, &vp, pkey, over)) {
				free(pkey);
				return 1;
			}
			if (over >= 0 && rt->wait_crossed) {
				rt->crossed = over;
				free(pkey);
				return 1;
			}
			add_via(rt, &vp, pkey, at);
			via_chosen(rt, &vp, at);
		} else if (exact(&vp)) {
			ok = 0; // The place its statement says, or none.
		} else if (area) {
			ok = 0;
		} else if (has_link(rt, n, pkey, 1) ||
			   (join && (decap_way(rt, n, pkey) ||
				     decap_later(rt, n, e)))) {
			// The track of a capacitor to its pin is the way of
			// the one of them with no room.
			ok = 1;
		} else if (pin_on_plane(rt, n, *e)) {
			// Another pad of its pin reaches the plane, joined to
			// it inside the part.
			ok = 1;
		} else if (!join) {
			ok = 0;
		} else if (!join_plane(rt, &vp, pkey)) {
			ok = 0;
		}
		// A via at the point its statement says is told in either
		// pass, once: it joins no copper in its place.
		if (!ok && vp.at) {
			size_t si = (size_t)(vp.at - rt->b.stmt);

			join = !rt->told[si];
			rt->told[si] = 1;
		}
		if (!ok && join) {
			char where[VIA_WHERE_LEN];
			char try[VIA_TRY_LEN];

			pcb_error(&rt->b, 0,
				  "net %s: no room for the via of %s.%s (%s); "
				  "in the way %s: %s; %s",
				  rt->b.net[n].name, vp.q->name,
				  vp.q->fp->pad[e->pad].name, pcb_ref(vp.q),
				  via_where(&vp, where), who,
				  via_try(rt, &vp, try));
		}
	}
	free(pkey);
	return ok;
}

// Whether a via statement names the pin of pad e (via_way's test).
static int via_stated(const struct router *rt, const struct pcb_end *e)
{
	const struct fp *f = rt->b.part[e->part].fp;

	for (size_t i = 0; f && i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };

		if (pcb_is_via(st) && pcb_pin(&rt->b, st->w[1], &at) &&
		    at.part == e->part &&
		    (pcb_one_pad(st->w[1]) ? at.pad == e->pad :
					     !strcmp(f->pad[at.pad].name,
						     f->pad[e->pad].name))) {
			return 1;
		}
	}
	return 0;
}

// Whether pad e of area net n found no way in a try before (across)
// and the box of an area of its net on another layer holds it (its pour
// tells whether the via joins it): it is given a via
// of its own (area_vias).
static int stitched(const struct router *rt, int n, const struct pcb_end *e)
{
	const struct pcb_part *q = &rt->b.part[e->part];
	char name[PAD_LABEL_LEN];
	struct pcb_spot sp;
	int found = 0;

	if (!q->fp || q->outside) {
		return 0;
	}
	(void)snprintf(name, sizeof name, "%s.%s", q->name,
		       q->fp->pad[e->pad].name);
	if (!named(rt->all->stitch, rt->all->nstitch, name)) {
		return 0;
	}
	pcb_spot(&rt->b, q, e->pad, &sp);
	for (size_t l = 0; !found && sp.layer >= 0 && l < rt->b.nregion; l++) {
		const struct pcb_region *r = &rt->b.region[l];

		found = r->area && r->net == n && r->layer != sp.layer &&
			sp.x >= r->box[0] && sp.x <= r->box[2] &&
			sp.y >= r->box[1] && sp.y <= r->box[3];
	}
	return found;
}

void area_vias(struct router *rt, int n, int join)
{
	for (size_t j = 0; j < rt->b.net[n].nend && !spent(rt); j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];

		if (!rt->b.part[e->part].placed) {
			continue;
		}
		if (via_stated(rt, e)) {
			pad_via(rt, n, e, join);
		} else if (!rt->collect && stitched(rt, n, e)) {
			char *pkey = pcb_pad_key(&rt->b, e->part, e->pad);
			int had = has_via_link(rt, n, pkey);

			rt->stitching = 1;
			(void)pad_via(rt, n, e, 0);
			rt->stitching = 0;
			if (!had && has_via_link(rt, n, pkey) && !rt->b.mute) {
				(void)fprintf(stderr,
					      "%s: note: net %s: %s found no "
					      "way on its own layer, and a via "
					      "of its own joins it to its area "
					      "on another\n",
					      rt->b.file, rt->b.net[n].name,
					      pad_label(rt, e));
			}
			free(pkey);
		}
	}
}

void vias(struct router *rt, int n, int join)
{
	long *wait = pcb_alloc((2 * rt->b.net[n].nend + 1) * sizeof *wait);
	size_t nwait = 0;

	// A pad whose neck crosses a pad of its net with no via yet waits
	// for the second sweep: by then that pad has its via, or it gets
	// one of its own.
	for (int sweep = 0; sweep < 2; sweep++) {
		size_t m = sweep ? nwait : rt->b.net[n].nend;

		rt->wait_crossed = !sweep;
		for (size_t i = 0; i < m && !spent(rt); i++) {
			size_t j = sweep ? (size_t)wait[2 * i] : i;
			const struct pcb_end *e = &rt->b.net[n].end[j];
			char la[PAD_LABEL_LEN];
			unsigned long t = rt->steps;

			rt->crossed = -1;
			rt->cross_to = sweep ? wait[(2 * i) + 1] : -1;
			pad_via(rt, n, e, join);
			if (rt->crossed >= 0) {
				wait[2 * nwait] = (long)j;
				wait[(2 * nwait) + 1] = rt->crossed;
				nwait++;
			}
			(void)snprintf(la, sizeof la, "%s",
				       rt->b.part[e->part].placed ?
					       pad_label(rt, e) :
					       "");
			note_slow(rt, n, la, "its via", rt->steps - t);
		}
	}
	rt->wait_crossed = 0;
	rt->crossed = -1;
	rt->cross_to = -1;
	free(wait);
}

int pin_on_plane(const struct router *rt, int n, struct pcb_end p)
{
	const struct pcb_part *q = &rt->b.part[p.part];
	int on = 0;

	if (!q->placed || q->outside) {
		return 1;
	}
	for (size_t k = 0; !on && k < q->fp->npad; k++) {
		struct pcb_spot sp;
		char *pkey = NULL;

		if (strcmp(q->fp->pad[k].name, q->fp->pad[p.pad].name) != 0) {
			continue;
		}
		pcb_spot(&rt->b, q, k, &sp);
		pkey = pcb_pad_key(&rt->b, p.part, k);
		on = sp.layer < 0 || own_via(rt, n, pkey) ||
		     blocks_pad(rt, n, pkey, q) ||
		     pcb_region_at(&rt->b, n, sp.layer, sp.x, sp.y, 0);
		free(pkey);
	}
	return on;
}

void by_faults(struct router *rt)
{
	for (size_t i = 0; i < rt->nby; i++) {
		const struct pcb_stmt *st = rt->by[i];
		struct pcb_end p = { 0, 0 };
		int n = -1;

		if (!pcb_pin(&rt->b, st->w[3], &p)) {
			continue;
		}
		n = pcb_net_of(&rt->b, p.part, p.pad);
		if (n < 0 || rt->b.net[n].plane < 0 || pin_on_plane(rt, n, p)) {
			continue;
		}
		pcb_error(&rt->b, st->line,
			  "via %s by %s: %s has no via to the plane; give it "
			  "one (via %s WAY) or name a pin that has one",
			  st->w[1], st->w[3], st->w[3], st->w[3]);
	}
}

void rip(struct router *rt, int n, long l)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].net == n && rt->b.track_[i].link == l) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	pcb_index_stale(&rt->b);
	k = 0;
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].net != n || rt->b.via[i].link != l) {
			rt->b.via[k++] = rt->b.via[i];
		}
	}
	rt->b.nvia = k;
	if (l >= 0) {
		rt->b.link[l].net = -1;
	}
	rt->zripped = rt->zneed != NULL;
}
