// SPDX-License-Identifier: GPL-3.0-only
// pnrroute.c -- The connections of pnr and the search for their ways
// Copyright (c) 2026 Stanford Research Systems, Inc.

// A connection joins two pieces of a net's copper.  Its way is searched
// on an octilinear lattice of PITCH mm per copper layer, anchored at
// the pad it starts from (so every run lies along x, y or at 45 degrees
// and every point on the 0.001 mm grid), by A* in a window round its
// ends that grows when no way is found.  Each proposal is then tested
// exactly, as pcbcheck tests it (pcbcopper.h), and a proposal that fails
// is blocked where it failed and searched again.

#include "pnr.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PITCH 50 // The lattice, in um.
#define UM 1e-3 // An um in mm.
#define BUCKET 2.0 // The side of a bucket of the grid of items, mm.
#define MARGIN 0.004 // Kept beyond each rule on the lattice, mm.
#define SLACK (-1e-7) // Kept beyond each rule in the exact test, mm.
#define RAY 2.0 // How far out a pad is entered from, at most, mm.
#define CUT_IN 3 // Corners of a way's end a cut in to a pad may give up.
#define CUT_COST 1.0 // A way's end cut in to a pad (cut_in), as mm of track.
#define VIA_COST 1.5 // A via's cost, as mm of track.
#define BEND45 0.1 // A turn of 45 degrees, as mm of track.
#define BEND90 0.4 // A turn of 90 degrees.
#define BACK_COST 1.25 // Track on the bottom costs this much more.
#define INNER_COST 1.1 // Track on an inner layer.
#define PLANE_COST 16.0 // Track over another net's pour (or plane), times more.
#define TRIES 12 // Proposals of one search, at most.
#define DETOUR 3.0 // A way costs at most this times the distance of its ends,
#define DETOUR_ADD 10.0 // and this much more, mm.
#define FAILS 3 // Fails of a join after which it waits for its ends to change,
#define NEAR_ENDS 1.0 // as its net's copper this near either end does, mm.
#define CORRIDOR_MIN 40000 // Windows of more cells search a corridor first.
#define LANE 2 // The corridor's half width beyond its way, coarse cells.
#define NECKS 6 // Widths tried out of a pad: the net's, halved, and so on.
#define NEAR_LAYER 1.5 // Off a layer hint's layer only this near an end, mm.
#define SHORT 0.05 // The shortest run laid, mm.
#define INSIDE 0.005 // A way's start this far in copper it joins, mm.
#define NEAR_OWN (PITCH * UM) // Least gap to a pad of its net not joined.
#define NECK_STEP 0.005 // The step along a neck that measures it, as pcbcheck.
#define REACH_CELL 5.0 // The side of a cell of the grid of reach, mm.
#define LIVE_MOST 200000 // Cells joined to a goal worked out before it is live.
#define FAULTS 16 // Ways of a search failing at one point before it is blocked.
#define LB_Q 2 // The side of a cell of the bound from below (lower), in cells.
#define LB_ALL ((1U << (LB_Q * LB_Q)) - 1) // Each cell of one, as bits.
#define LB_ON 0x10U // Of lbound k, that the coarse cell is worked out.
#define LB_AFTER 20000 // Steps of a search before it bounds from below.
#define LB_EPS 1e-3f // Kept beyond the bound when bounding from below, mm.
#define BIN_SLACK 0.01 // A query of the buckets reaches this much further, mm.

enum { NDIR = 8, HOW_VIA = 8, HOW_STUB = 32, HOW_SHUT = 64, HOW_NONE = 255 };
enum { OWN_PAD = 1, OWN_TRACK = 2, OWN_PIECE = 4, OWN_OFF = 8 };
static const int DX[NDIR] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int DY[NDIR] = { 0, 1, 1, 1, 0, -1, -1, -1 };

// ---- The pieces and the grid of items

size_t pnr_find(const struct pnr *p, size_t i)
{
	while (p->up[i] != i) {
		p->up[i] = p->up[p->up[i]];
		i = p->up[i];
	}
	return i;
}

// The root of the piece of piece k of pour r: its node's piece in the
// copper as joined at the start of the pass, as an item's.
static size_t pour_root(const struct pnr *p, size_t r, size_t k)
{
	return pnr_find(p, pcb_find(&p->cu, p->cu.pbase[r] + k));
}

static void bucket_add(struct pnr *p, size_t i)
{
	const struct pcb_item *t = &p->it[i];
	long x0 = (long)floor((t->box[0] - p->gx) / BUCKET);
	long y0 = (long)floor((t->box[1] - p->gy) / BUCKET);
	long x1 = (long)floor((t->box[2] - p->gx) / BUCKET);
	long y1 = (long)floor((t->box[3] - p->gy) / BUCKET);

	for (long y = y0 < 0 ? 0 : y0; y <= y1 && y < (long)p->gh; y++) {
		for (long x = x0 < 0 ? 0 : x0; x <= x1 && x < (long)p->gw;
		     x++) {
			size_t k = ((size_t)y * p->gw) + (size_t)x;

			if (p->nbk[k] == p->capbk[k]) {
				p->capbk[k] = p->capbk[k] ? 2 * p->capbk[k] : 8;
				p->bk[k] =
					realloc(p->bk[k],
						p->capbk[k] * sizeof *p->bk[k]);
				if (!p->bk[k]) {
					pcb_die("pnr: out of memory");
				}
			}
			p->bk[k][p->nbk[k]++] = i;
		}
	}
}

// The items whose boxes meet box c, each once, into *out (grown), their
// number returned.
static size_t items_near(const struct pnr *p, const double c[4], size_t **out,
			 size_t *cap, uint32_t *stamp, uint32_t mark)
{
	long x0 = (long)floor((c[0] - p->gx) / BUCKET);
	long y0 = (long)floor((c[1] - p->gy) / BUCKET);
	long x1 = (long)floor((c[2] - p->gx) / BUCKET);
	long y1 = (long)floor((c[3] - p->gy) / BUCKET);
	size_t n = 0;

	for (long y = y0 < 0 ? 0 : y0; y <= y1 && y < (long)p->gh; y++) {
		for (long x = x0 < 0 ? 0 : x0; x <= x1 && x < (long)p->gw;
		     x++) {
			size_t k = ((size_t)y * p->gw) + (size_t)x;

			for (size_t j = 0; j < p->nbk[k]; j++) {
				size_t i = p->bk[k][j];
				const double *b = p->it[i].box;

				if (stamp[i] == mark || b[0] > c[2] ||
				    b[2] < c[0] || b[1] > c[3] || b[3] < c[1]) {
					continue;
				}
				stamp[i] = mark;
				if (n == *cap) {
					*cap = *cap ? 2 * *cap : 64;
					*out = realloc(*out,
						       *cap * sizeof **out);
					if (!*out) {
						pcb_die("pnr: out of memory");
					}
				}
				(*out)[n++] = i;
			}
		}
	}
	return n;
}

// A query of the grid: its list and the stamps of the items seen.
struct query {
	size_t *got, cap;
	uint32_t *stamp, mark;
	size_t nstamp;
};

static size_t query(const struct pnr *p, struct query *qy, const double c[4])
{
	if (!qy->stamp || qy->nstamp < p->nit) {
		qy->stamp =
			realloc(qy->stamp, (p->nit + 1) * sizeof *qy->stamp);
		if (!qy->stamp) {
			pcb_die("pnr: out of memory");
		}
		memset(qy->stamp + qy->nstamp, 0,
		       (p->nit + 1 - qy->nstamp) * sizeof *qy->stamp);
		qy->nstamp = p->nit + 1;
	}
	if (++qy->mark == 0) {
		memset(qy->stamp, 0, qy->nstamp * sizeof *qy->stamp);
		qy->mark = 1;
	}
	return items_near(p, c, &qy->got, &qy->cap, qy->stamp, qy->mark);
}

static void free_query(struct query *qy)
{
	free(qy->got);
	free(qy->stamp);
	memset(qy, 0, sizeof *qy);
}

// The buckets x0..x1, y0..y1 kept to the grid: a box off it is in the
// buckets of its rim.
static void bins_clamp(const struct pnr *p, long *x0, long *y0, long *x1,
		       long *y1)
{
	long w = (long)p->gw - 1;
	long h = (long)p->gh - 1;

	*x0 = *x0 < 0 ? 0 : *x0 > w ? w : *x0;
	*x1 = *x1 < 0 ? 0 : *x1 > w ? w : *x1;
	*y0 = *y0 < 0 ? 0 : *y0 > h ? h : *y0;
	*y1 = *y1 < 0 ? 0 : *y1 > h ? h : *y1;
}

// Puts thing i, of box c, into the buckets of s that box c meets.
static void bins_add(const struct pnr *p, struct pnr_bins *s, size_t i,
		     const double c[4])
{
	long x0 = (long)floor((c[0] - p->gx) / BUCKET);
	long y0 = (long)floor((c[1] - p->gy) / BUCKET);
	long x1 = (long)floor((c[2] - p->gx) / BUCKET);
	long y1 = (long)floor((c[3] - p->gy) / BUCKET);

	if (!s->bk) {
		s->bk = pcb_alloc((p->gw * p->gh + 1) * sizeof *s->bk);
		s->n = pcb_alloc((p->gw * p->gh + 1) * sizeof *s->n);
		s->cap = pcb_alloc((p->gw * p->gh + 1) * sizeof *s->cap);
		memset((void *)s->bk, 0, (p->gw * p->gh + 1) * sizeof *s->bk);
		memset(s->n, 0, (p->gw * p->gh + 1) * sizeof *s->n);
		memset(s->cap, 0, (p->gw * p->gh + 1) * sizeof *s->cap);
	}
	bins_clamp(p, &x0, &y0, &x1, &y1);
	for (long y = y0; y <= y1; y++) {
		for (long x = x0; x <= x1; x++) {
			size_t k = ((size_t)y * p->gw) + (size_t)x;

			if (s->n[k] == s->cap[k]) {
				s->cap[k] = s->cap[k] ? 2 * s->cap[k] : 4;
				s->bk[k] = realloc(
					s->bk[k], s->cap[k] * sizeof *s->bk[k]);
				if (!s->bk[k]) {
					pcb_die("pnr: out of memory");
				}
			}
			s->bk[k][s->n[k]++] = i;
		}
	}
}

static int by_index(const void *lhs, const void *rhs)
{
	size_t a = *(const size_t *)lhs;
	size_t c = *(const size_t *)rhs;

	return (a > c) - (a < c);
}

// The things of s, of n in all, in the buckets that box c meets, each
// once and in their order, into s->got; their number returned.  A
// superset of those whose boxes meet c.
static size_t bins_near(const struct pnr *p, struct pnr_bins *s, size_t n,
			const double c[4])
{
	long x0 = (long)floor((c[0] - p->gx) / BUCKET);
	long y0 = (long)floor((c[1] - p->gy) / BUCKET);
	long x1 = (long)floor((c[2] - p->gx) / BUCKET);
	long y1 = (long)floor((c[3] - p->gy) / BUCKET);
	size_t m = 0;

	if (!s->bk) {
		return 0;
	}
	if (s->nstamp < n + 1) {
		s->stamp = realloc(s->stamp, (n + 1) * sizeof *s->stamp);
		if (!s->stamp) {
			pcb_die("pnr: out of memory");
		}
		memset(s->stamp + s->nstamp, 0,
		       (n + 1 - s->nstamp) * sizeof *s->stamp);
		s->nstamp = n + 1;
	}
	if (++s->mark == 0) {
		memset(s->stamp, 0, s->nstamp * sizeof *s->stamp);
		s->mark = 1;
	}
	bins_clamp(p, &x0, &y0, &x1, &y1);
	for (long y = y0; y <= y1; y++) {
		for (long x = x0; x <= x1; x++) {
			size_t k = ((size_t)y * p->gw) + (size_t)x;

			for (size_t j = 0; j < s->n[k]; j++) {
				size_t i = s->bk[k][j];

				if (s->stamp[i] == s->mark) {
					continue;
				}
				s->stamp[i] = s->mark;
				if (m == s->room) {
					s->room = s->room ? 2 * s->room : 64;
					s->got = realloc(
						s->got,
						s->room * sizeof *s->got);
					if (!s->got) {
						pcb_die("pnr: out of memory");
					}
				}
				s->got[m++] = i;
			}
		}
	}
	if (m > 1) {
		qsort(s->got, m, sizeof *s->got, by_index);
	}
	return m;
}

static void bins_free(const struct pnr *p, struct pnr_bins *s)
{
	for (size_t k = 0; s->bk && k < p->gw * p->gh; k++) {
		free(s->bk[k]);
	}
	free((void *)s->bk);
	free(s->n);
	free(s->cap);
	free(s->stamp);
	free(s->got);
	memset(s, 0, sizeof *s);
}

// The drill k of the board or pnr's vias, into the buckets of drills.
static void drill_bin(struct pnr *p, size_t k)
{
	const struct pcb_drill *e = &p->dr[k];
	double r = e->d / 2;

	bins_add(p, &p->drbin, k,
		 (const double[4]){ e->x - r, e->y - r, e->x + r, e->y + r });
}

// Adds item t of node piece to what pnr laid.
static void add_item(struct pnr *p, struct pcb_item t, size_t piece)
{
	p->it = pcb_grow(p->it, p->nit, sizeof *p->it);
	p->piece = pcb_grow(p->piece, p->nit, sizeof *p->piece);
	pcb_item_box(&t);
	p->it[p->nit] = t;
	p->piece[p->nit] = piece;
	bucket_add(p, p->nit++);
}

// The spokes of each thermal of each pour, of each pad on it
// (pcb_on_pour): from the pad's middle out past the gap, so a track of
// another net keeps clear of them.
static void spokes(struct pnr *p)
{
	const struct pcb *b = &p->b;
	size_t nra = 0;
	struct pcb_rulearea *ra = pcb_ruleareas(b, &nra);

	for (size_t r = 0; r < b->npour; r++) {
		const struct pcb_pour *o = &b->pour[r];
		const struct pcb_net *t = &b->net[o->net];

		for (size_t j = 0; j < t->nend; j++) {
			const struct pcb_end *e = &t->end[j];
			struct pcb_spot s;
			double w = 0;

			if (!b->part[e->part].placed ||
			    !pcb_spoked(b, o, e->part, e->pad)) {
				continue;
			}
			pcb_spot(b, &b->part[e->part], e->pad, &s);
			if (!pcb_on_pour(b, o, e->part, e->pad, ra, nra)) {
				continue;
			}
			w = pcb_spoke_width(b, e->part, e->pad);
			for (int i = 0; w > 0 && i < PCB_SPOKES; i++) {
				int round = s.shape == PAD_CIRCLE;
				double a =
					(i * M_PI / 2) + (round ? M_PI / 4 : 0);
				double dx = cos(a);
				double dy = sin(a);
				double half = round	     ? s.w / 2 :
					      fabs(dx) > 0.5 ? s.w / 2 :
							       s.h / 2;
				double len = half + b->thermalgap + w;
				long pc = pg_piece_at(
					&p->cu.pours[r].cut,
					s.x + (dx * (len - (w / 2))),
					s.y + (dy * (len - (w / 2))));
				struct pnr_spoke k;

				if (pc < 0 || !p->cu.pours[r].kept[pc] ||
				    !pcb_has_spoke(&p->cu.pours[r], e->part,
						   e->pad, i)) {
					continue; // No copper there to join.
				}
				k.xy[0] = s.x;
				k.xy[1] = s.y;
				k.xy[2] = s.x + (dx * len);
				k.xy[3] = s.y + (dy * len);
				k.r = w / 2;
				k.layer = o->layer;
				k.net = o->net;
				p->sp = pcb_grow(p->sp, p->nsp, sizeof *p->sp);
				p->sp[p->nsp++] = k;
			}
		}
	}
	pcb_free_ruleareas(ra, nra);
}

static void disk_add(struct pnr *p, const struct pcb_disk *h, int keep, int net)
{
	struct pnr_disk d = { h->x, h->y, h->r, keep, net };

	p->dk = pcb_grow(p->dk, p->ndk, sizeof *p->dk);
	p->dk[p->ndk++] = d;
}

// The unplated holes and the keep-outs of the screw holes.
static void disks(struct pnr *p)
{
	const struct pcb *b = &p->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && k < pt->fp->nnpth; k++) {
			struct pcb_disk h;

			pcb_npth_at(pt, k, &h);
			disk_add(p, &h, 0, -1);
			if (pcb_npth_keepout(pt, k, &h)) {
				disk_add(p, &h, 1, -1);
			}
		}
		for (size_t k = 0; pt->placed && k < pt->fp->npad; k++) {
			struct pcb_disk h;

			if (pcb_keepout(b, pt, k, &h)) {
				disk_add(p, &h, 2, pcb_net_of(b, q, k));
			}
		}
	}
}

// The grid of reach, freed.
static void reach_free(struct pnr *p)
{
	free(p->rstart);
	free(p->rlist);
	free(p->rgot);
	free(p->rstamp);
	p->rstart = p->rlist = p->rgot = NULL;
	p->rstamp = NULL;
}

// Adds the n bytes v to the bytes of buf (*len, room *cap).
static void put_bytes(unsigned char **buf, size_t *len, size_t *cap,
		      const void *v, size_t n)
{
	if (!*buf || *len + n > *cap) {
		size_t room = ((*len + n) * 2) + 1;
		unsigned char *q = pcb_alloc(room);

		if (*buf && *len) {
			memcpy(q, *buf, *len);
		}
		free(*buf);
		*buf = q;
		*cap = room;
	}
	if (n) {
		memcpy(*buf + *len, v, n);
	}
	*len += n;
}

// The parts' places, added to the bytes of buf (put_bytes).
static void put_parts(const struct pcb *b, unsigned char **buf, size_t *n,
		      size_t *cap)
{
	put_bytes(buf, n, cap, &b->npart, sizeof b->npart);
	for (size_t i = 0; i < b->npart; i++) {
		const struct pcb_part *q = &b->part[i];
		const int g[7] = { q->rot,   q->bottom, q->placed,  q->line,
				   q->solid, q->spokes, q->overedge };
		const double x[3] = { q->x, q->y, q->spokewidth };

		put_bytes(buf, n, cap, g, sizeof g);
		put_bytes(buf, n, cap, x, sizeof x);
	}
}

static int by_key(const void *lhs, const void *rhs)
{
	const struct pnr_key *a = lhs;
	const struct pnr_key *c = rhs;
	int d = memcmp(a->k, c->k, a->n < c->n ? a->n : c->n);

	return d ? d : (a->n > c->n) - (a->n < c->n);
}

// Of each track and via of b, what fills a pour round it, as bytes, and
// its box; sorted by the bytes, their number into *n.
static struct pnr_key *copper_keys(const struct pcb *b, size_t *n)
{
	struct pnr_key *ks = pcb_alloc((b->ntrack + b->nvia + 1) * sizeof *ks);

	*n = 0;
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const int g[2] = { t->net, t->layer };
		struct pnr_key *k = &ks[(*n)++];
		size_t cap = 0;
		double r = t->w / 2;

		k->k = NULL;
		k->n = 0;
		put_bytes(&k->k, &k->n, &cap, g, sizeof g);
		put_bytes(&k->k, &k->n, &cap, &t->w, sizeof t->w);
		put_bytes(&k->k, &k->n, &cap, t->xy, 2 * t->n * sizeof *t->xy);
		k->box[0] = k->box[1] = HUGE_VAL;
		k->box[2] = k->box[3] = -HUGE_VAL;
		for (size_t j = 0; j < t->n; j++) {
			k->box[0] = fmin(k->box[0], t->xy[2 * j] - r);
			k->box[1] = fmin(k->box[1], t->xy[(2 * j) + 1] - r);
			k->box[2] = fmax(k->box[2], t->xy[2 * j] + r);
			k->box[3] = fmax(k->box[3], t->xy[(2 * j) + 1] + r);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double x[4] = { v->x, v->y, v->dia, v->drill };
		struct pnr_key *k = &ks[(*n)++];
		size_t cap = 0;
		double r = fmax(v->dia, v->drill) / 2;

		k->k = NULL;
		k->n = 0;
		put_bytes(&k->k, &k->n, &cap, &v->net, sizeof v->net);
		put_bytes(&k->k, &k->n, &cap, x, sizeof x);
		k->box[0] = v->x - r;
		k->box[1] = v->y - r;
		k->box[2] = v->x + r;
		k->box[3] = v->y + r;
	}
	if (*n > 1) {
		qsort(ks, *n, sizeof *ks, by_key);
	}
	return ks;
}

static void free_keys(struct pnr_key *ks, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(ks[i].k);
	}
	free(ks);
}

// The boxes of the tracks and vias of a (na) not in c (nc) and of c not
// in a, both sorted (copper_keys); their number into *n.
static double (*changed(const struct pnr_key *a, size_t na,
			const struct pnr_key *c, size_t nc, size_t *n))[4]
{
	double(*box)[4] = pcb_alloc((na + nc + 1) * sizeof *box);
	size_t i = 0;
	size_t j = 0;

	*n = 0;
	while (i < na || j < nc) {
		int d = i == na ? 1 : j == nc ? -1 : by_key(&a[i], &c[j]);
		const struct pnr_key *k = d < 0 ? &a[i] : &c[j];

		if (!d) {
			i++;
			j++;
			continue;
		}
		memcpy(box[(*n)++], k->box, sizeof k->box);
		i += d < 0;
		j += d > 0;
	}
	return box;
}

// What pnr_begin reads of the board that pnr changes, as bytes: the
// tracks, the vias and the parts' places; their number into *n.
static unsigned char *made_of(const struct pcb *b, size_t *n)
{
	unsigned char *buf = NULL;
	size_t cap = 0;

	*n = 0;
	put_bytes(&buf, n, &cap, &b->ntrack, sizeof b->ntrack);
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const int g[3] = { t->net, t->layer, t->line };

		put_bytes(&buf, n, &cap, g, sizeof g);
		put_bytes(&buf, n, &cap, &t->w, sizeof t->w);
		put_bytes(&buf, n, &cap, &t->n, sizeof t->n);
		put_bytes(&buf, n, &cap, t->xy, 2 * t->n * sizeof *t->xy);
	}
	put_bytes(&buf, n, &cap, &b->nvia, sizeof b->nvia);
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const int g[2] = { v->net, v->line };
		const double x[4] = { v->x, v->y, v->dia, v->drill };

		put_bytes(&buf, n, &cap, g, sizeof g);
		put_bytes(&buf, n, &cap, x, sizeof x);
	}
	put_parts(b, &buf, n, &cap);
	return buf;
}

// Whether the copper as joined is as pnr_begin made it, of the board as
// it is: nothing laid nor joined since, and the board's copper and
// parts as they were.
static int as_begun(const struct pnr *p)
{
	unsigned char *now = NULL;
	size_t n = 0;
	int same = 0;

	if (!p->it || !p->made || p->nit != p->cu.nit) {
		return 0;
	}
	for (size_t i = 0; i < p->nnode; i++) {
		if (p->up[i] != i) {
			return 0;
		}
	}
	now = made_of(&p->b, &n);
	same = n == p->nmade && !memcmp(now, p->made, n);
	free(now);
	return same;
}

void pnr_begin(struct pnr *p)
{
	const struct pcb *b = &p->b;

	// Made anew, it would be as it is.
	if (as_begun(p)) {
		reach_free(p);
		return;
	}
	// The pours of the last time, filled again only near what changed.
	{
		struct pcb_area *pours = p->cu.pours;
		struct pnr_key *fill = p->fill;
		size_t nfill = p->nfill;
		unsigned char *fparts = p->fparts;
		size_t nfparts = p->nfparts;
		size_t cap = 0;

		p->cu.pours = NULL;
		p->fill = NULL;
		p->nfill = 0;
		p->fparts = NULL;
		p->nfparts = 0;
		pnr_end(p);
		p->made = made_of(b, &p->nmade);
		p->fill = copper_keys(b, &p->nfill);
		p->nfparts = 0;
		put_parts(b, &p->fparts, &p->nfparts, &cap);
		if (pours && nfparts == p->nfparts &&
		    !memcmp(fparts, p->fparts, nfparts)) {
			size_t n = 0;
			double(*box)[4] =
				changed(fill, nfill, p->fill, p->nfill, &n);

			pours = pcb_pours_again(b, pours,
						(const double(*)[4])box, n);
			free((void *)box);
		} else if (pours) {
			pcb_free_pours(b, pours);
			pours = NULL;
		}
		free_keys(fill, nfill);
		free(fparts);
		pcb_connect_pours(&p->cu, b, &p->log, pours);
	}
	p->nit = 0;
	p->nnode = p->cu.nnode;
	p->up = pcb_alloc((p->nnode + 1) * sizeof *p->up);
	for (size_t i = 0; i < p->nnode; i++) {
		p->up[i] = i;
	}
	p->gx = b->board[0] - BUCKET;
	p->gy = b->board[1] - BUCKET;
	p->gw = (size_t)((b->board[2] - p->gx) / BUCKET) + 3;
	p->gh = (size_t)((b->board[3] - p->gy) / BUCKET) + 3;
	p->bk = pcb_alloc((p->gw * p->gh + 1) * sizeof *p->bk);
	p->nbk = pcb_alloc((p->gw * p->gh + 1) * sizeof *p->nbk);
	p->capbk = pcb_alloc((p->gw * p->gh + 1) * sizeof *p->capbk);
	for (size_t i = 0; i < p->cu.nit; i++) {
		add_item(p, p->cu.it[i], pcb_find(&p->cu, i));
	}
	p->dr = pcb_drills(b, &p->ndr);
	for (size_t k = 0; k < p->ndr; k++) {
		drill_bin(p, k);
	}
	disks(p);
	for (size_t k = 0; k < p->ndk; k++) {
		const struct pnr_disk *h = &p->dk[k];

		bins_add(p, &p->dkbin, k,
			 (const double[4]){ h->x - h->r, h->y - h->r,
					    h->x + h->r, h->y + h->r });
	}
	for (size_t r = 0; r < b->npour; r++) {
		bins_add(p, &p->pobin, r, b->pour[r].box);
	}
	p->ra = pcb_ruleareas(b, &p->nra);
	spokes(p);
	p->sbk = pcb_alloc((p->gw * p->gh + 1) * sizeof *p->sbk);
	p->nsbk = pcb_alloc((p->gw * p->gh + 1) * sizeof *p->nsbk);
	p->sstamp = pcb_alloc((p->nsp + 1) * sizeof *p->sstamp);
	for (size_t i = 0; i < p->nsp; i++) {
		const struct pnr_spoke *k = &p->sp[i];
		long x0 = (long)floor(
			(fmin(k->xy[0], k->xy[2]) - k->r - p->gx) / BUCKET);
		long y0 = (long)floor(
			(fmin(k->xy[1], k->xy[3]) - k->r - p->gy) / BUCKET);
		long x1 = (long)floor(
			(fmax(k->xy[0], k->xy[2]) + k->r - p->gx) / BUCKET);
		long y1 = (long)floor(
			(fmax(k->xy[1], k->xy[3]) + k->r - p->gy) / BUCKET);

		for (long y = y0 < 0 ? 0 : y0; y <= y1 && y < (long)p->gh;
		     y++) {
			for (long x = x0 < 0 ? 0 : x0;
			     x <= x1 && x < (long)p->gw; x++) {
				size_t c = ((size_t)y * p->gw) + (size_t)x;

				p->sbk[c] = pcb_grow(p->sbk[c], p->nsbk[c],
						     sizeof *p->sbk[c]);
				p->sbk[c][p->nsbk[c]++] = i;
			}
		}
	}
}

void pnr_end(struct pnr *p)
{
	pcb_cu_free(&p->cu);
	free((void *)p->log.pair);
	p->log.pair = NULL;
	p->log.n = 0;
	free(p->made);
	p->made = NULL;
	p->nmade = 0;
	free_keys(p->fill, p->nfill);
	p->fill = NULL;
	p->nfill = 0;
	free(p->fparts);
	p->fparts = NULL;
	p->nfparts = 0;
	free(p->it);
	free(p->piece);
	free(p->up);
	for (size_t k = 0; p->bk && k < p->gw * p->gh; k++) {
		free(p->bk[k]);
	}
	free((void *)p->bk);
	free(p->nbk);
	free(p->capbk);
	free(p->dr);
	if (p->ra) {
		pcb_free_ruleareas(p->ra, p->nra);
	}
	free(p->sp);
	for (size_t k = 0; p->sbk && k < p->gw * p->gh; k++) {
		free(p->sbk[k]);
	}
	free((void *)p->sbk);
	free(p->nsbk);
	free(p->sstamp);
	free(p->sgot);
	p->sbk = NULL;
	p->nsbk = NULL;
	p->sstamp = NULL;
	p->sgot = NULL;
	p->nsgot = 0;
	free(p->dk);
	p->dk = NULL;
	p->ndk = 0;
	bins_free(p, &p->dkbin);
	bins_free(p, &p->drbin);
	bins_free(p, &p->pobin);
	reach_free(p);
	p->it = NULL;
	p->piece = NULL;
	p->up = NULL;
	p->bk = NULL;
	p->nbk = p->capbk = NULL;
	p->dr = NULL;
	p->ra = NULL;
	p->sp = NULL;
	p->nit = p->nnode = p->ndr = p->nra = p->nsp = 0;
}

// The spokes whose boxes come within r of box c, each once, into
// p->sgot; their number returned.
static size_t spokes_near(struct pnr *p, const double c[4], double r)
{
	long x0 = (long)floor((c[0] - r - p->gx) / BUCKET);
	long y0 = (long)floor((c[1] - r - p->gy) / BUCKET);
	long x1 = (long)floor((c[2] + r - p->gx) / BUCKET);
	long y1 = (long)floor((c[3] + r - p->gy) / BUCKET);
	size_t n = 0;

	if (++p->smark == 0) {
		memset(p->sstamp, 0, (p->nsp + 1) * sizeof *p->sstamp);
		p->smark = 1;
	}
	for (long y = y0 < 0 ? 0 : y0; y <= y1 && y < (long)p->gh; y++) {
		for (long x = x0 < 0 ? 0 : x0; x <= x1 && x < (long)p->gw;
		     x++) {
			size_t k = ((size_t)y * p->gw) + (size_t)x;

			for (size_t j = 0; j < p->nsbk[k]; j++) {
				size_t i = p->sbk[k][j];

				if (p->sstamp[i] == p->smark) {
					continue;
				}
				p->sstamp[i] = p->smark;
				if (n == p->nsgot) {
					p->nsgot = p->nsgot ? 2 * p->nsgot : 64;
					p->sgot = realloc(
						p->sgot,
						p->nsgot * sizeof *p->sgot);
					if (!p->sgot) {
						pcb_die("pnr: out of memory");
					}
				}
				p->sgot[n++] = i;
			}
		}
	}
	return n;
}

// ---- Rules of a piece of new copper

// The clearance between copper of nets n and m (-1 none), rule padgap
// at least where one is a pad.
static double clear_of(const struct pcb *b, int n, int m, int pad)
{
	double d = fmax(n >= 0 ? b->net[n].clearance : b->clearance,
			m >= 0 ? b->net[m].clearance : b->clearance);

	return pad ? fmax(d, b->padgap) : d;
}

static int outer(const struct pcb *b, int l)
{
	return l == 0 || l + 1 == (int)b->nlayer;
}

// Whether boxes a and c are more than t apart along x or y.
static int box_far(const double a[4], const double c[4], double t)
{
	return fmax(fmax(a[0] - c[2], c[0] - a[2]),
		    fmax(a[1] - c[3], c[1] - a[3])) > t + 1e-6;
}

// Whether via x keeps each rule of fits from item o, m beyond it, by
// their boxes alone: the box of o's copper, of its hole and of its mask
// opening further from x's than any rule they keep (rule viagap and
// the clearances and hole gaps are no more than cu.reach).
static int via_far(const struct pcb *b, const struct pnr *p,
		   const struct pcb_item *o, const struct pcb_item *x, double m)
{
	double hx = (o->ax + o->bx) / 2;
	double hy = (o->ay + o->by) / 2;
	double h = o->drill / 2;
	const double hole[4] = { hx - h, hy - h, hx + h, hy + h };

	if (!box_far(o->box, x->box, p->cu.reach + m) ||
	    (o->drill > 0 && !box_far(hole, x->box, p->cu.reach + m))) {
		return 0;
	}
	if (o->kind == PCB_PAD) {
		struct pcb_item op = pcb_opening_item(b, o);

		return box_far(op.box, x->box, b->maskweb + m);
	}
	return 1;
}

// Whether point at lies in copper of the net of new copper x on its
// layer and that of item o: an item but o and the runs of x's track.
static int own_fills(struct pnr *p, const struct pcb_item *x, size_t o,
		     const double at[2])
{
	struct query qy = { NULL, 0, NULL, 0, 0 };
	size_t n =
		query(p, &qy, (const double[4]){ at[0], at[1], at[0], at[1] });
	int found = 0;

	for (size_t k = 0; k < n && !found; k++) {
		const struct pcb_item *z = &p->it[qy.got[k]];

		found = qy.got[k] != o &&
			!(z->kind == PCB_SEG && x->track != SIZE_MAX &&
			  z->track == x->track) &&
			z->net == x->net && pcb_same_layer(z, x) &&
			pcb_same_layer(z, &p->it[o]) &&
			pcb_disk_gap(z, at[0], at[1], 0) <= PCB_TOUCH;
	}
	free_query(&qy);
	return found;
}

// Whether the points between new copper x and item o (pcb_gap_mids),
// at both ends of a stretch they run side by side along, lie in copper
// of the net of x on its layer and that of o: an item but o, the runs
// of x's track too.  The first that does not into at.
static int covered(struct pnr *p, const struct pcb_item *x, size_t o,
		   double at[2])
{
	struct pcb_item c = *x;
	double mid[2][2];

	c.track = SIZE_MAX;
	(void)pcb_gap_mids(&p->it[o], x, mid);
	for (int e = 0; e < 2; e++) {
		if (!own_fills(p, &c, o, mid[e])) {
			at[0] = mid[e][0];
			at[1] = mid[e][1];
			return 0;
		}
	}
	return 1;
}

// Whether new copper x, a segment of a track or a via of net x->net,
// keeps every rule, each m beyond it, and comes within NEAR_OWN of no
// pad of its net but where it joins it or more copper of the net fills
// the gap at the point midway, as pcbcheck's way round a jog (else a
// gap finer than the lattice, which copper as made would close, parts
// it from the pad); and, a run of a track laid, touches no track or via
// of its net, but its track, but where it joins it (pcb_sound) or more
// copper of the net covers the points between (a way's copper is so
// judged whole, way_apart); nohints, but the keepout hints.  Where it
// does not into at.
static int fits(struct pnr *p, struct query *qy, const struct pcb_item *x,
		double m, int nohints, double at[2])
{
	const struct pcb *b = &p->b;
	double reach = p->cu.reach + x->r + 1;
	const double c[4] = { x->box[0] - reach, x->box[1] - reach,
			      x->box[2] + reach, x->box[3] + reach };
	size_t n = query(p, qy, c);
	int via = x->kind == PCB_VIA;

	at[0] = x->ax;
	at[1] = x->ay;
	if (x->kind == PCB_VIA ?
		    pcb_edge_near(b, 0,
				  (const double[4]){ x->ax, x->ay, x->ax,
						     x->ay },
				  x->r, b->edge + m) :
		    pcb_edge_near(b, 0,
				  (const double[4]){ x->ax, x->ay, x->bx,
						     x->by },
				  x->r, b->edge + m)) {
		return 0;
	}
	for (size_t k = 0; k < n; k++) {
		const struct pcb_item *o = &p->it[qy->got[k]];
		double g = 0;

		if (!pcb_same_layer(o, x) || (via && via_far(b, p, o, x, m))) {
			continue;
		}
		g = pcb_gap(o, x, at);
		if (o->net == x->net && x->net >= 0) {
			if (o->kind == PCB_PAD && g < NEAR_OWN + m &&
			    (g > PCB_TOUCH ? !own_fills(p, x, qy->got[k], at) :
					     !pcb_sound(*o, *x))) {
				return 0;
			}
			if (o->kind != PCB_PAD && x->kind == PCB_SEG &&
			    x->track != SIZE_MAX && g <= PCB_TOUCH &&
			    !(o->kind == PCB_SEG && o->track == x->track) &&
			    !pcb_sound(*o, *x) &&
			    !covered(p, x, qy->got[k], at)) {
				return 0; // A graze.
			}
			if (pcb_via_near_soldered(b, x, o, g, m)) {
				return 0;
			}
			continue;
		}
		if (g < clear_of(b, o->net, x->net, o->kind == PCB_PAD) + m ||
		    !pcb_holes_keep(b, o, x, m)) {
			return 0;
		}
		if (via && o->kind == PCB_PAD) {
			for (int side = 0; side < 2; side++) {
				struct pcb_end e = { o->part, o->pad };
				double box[4];
				struct pcb_item op;

				if (!pcb_opening(b, e, side, box)) {
					continue;
				}
				op = pcb_opening_item(b, o);
				if (pcb_gap(&op, x, at) < b->maskweb + m) {
					return 0;
				}
			}
		}
	}
	double far = reach + 5 + BIN_SLACK;
	size_t nd = bins_near(p, &p->dkbin, p->ndk,
			      (const double[4]){ x->ax - far, x->ay - far,
						 x->ax + far, x->ay + far });

	for (size_t di = 0; di < nd; di++) {
		const struct pnr_disk *h = &p->dk[p->dkbin.got[di]];

		if (fabs(h->x - x->ax) > reach + h->r + 5 ||
		    fabs(h->y - x->ay) > reach + h->r + 5) {
			continue;
		}
		if (h->keep == 0 &&
		    pcb_disk_gap(x, h->x, h->y, h->r) < b->viaholegap + m) {
			return 0;
		}
		if (h->keep &&
		    (via || (outer(b, x->layer) &&
			     (h->keep == 1 || h->net != x->net))) &&
		    pcb_disk_gap(x, h->x, h->y, h->r) <= m) {
			return 0;
		}
	}
	if (via) {
		double d = (x->drill / 2) + fmax(b->viadrillgap, b->drillgap) +
			   m + BIN_SLACK;
		size_t ne =
			bins_near(p, &p->drbin, p->ndr,
				  (const double[4]){ x->ax - d, x->ay - d,
						     x->ax + d, x->ay + d });

		for (size_t ei = 0; ei < ne; ei++) {
			const struct pcb_drill *e = &p->dr[p->drbin.got[ei]];

			if (hypot(e->x - x->ax, e->y - x->ay) - (e->d / 2) -
				    (x->drill / 2) <
			    (e->via >= 0 || (!e->npth &&
					     pcb_pad_via(&b->part[e->q], e->k)) ?
				     b->viadrillgap :
				     b->drillgap) +
				    m) {
				return 0;
			}
		}
	}
	for (size_t i = 0; i < p->nra; i++) {
		const struct pcb_rulearea *a = &p->ra[i];

		if ((a->forbid & (via ? PCB_KEEP_VIAS : PCB_KEEP_TRACKS)) &&
		    (a->layer < 0 || via || a->layer == x->layer) &&
		    x->box[2] >= a->box[0] - m && x->box[0] <= a->box[2] + m &&
		    x->box[3] >= a->box[1] - m && x->box[1] <= a->box[3] + m) {
			struct pcb_item g = *x;

			g.r += m;
			if (pcb_in_area(&g, a->xy, a->n) &&
			    (via || !pcb_way_in(&p->cu, a, x))) {
				return 0;
			}
		}
	}
	size_t nsn = spokes_near(p, x->box, p->cu.reach + m + 1);

	for (size_t si = 0; si < nsn; si++) {
		const struct pnr_spoke *s = &p->sp[p->sgot[si]];
		struct pcb_item k;

		double cl = clear_of(b, s->net, x->net, 0) + m + s->r;

		if (s->net == x->net || (!via && s->layer != x->layer) ||
		    fmin(s->xy[0], s->xy[2]) - cl > x->box[2] ||
		    fmax(s->xy[0], s->xy[2]) + cl < x->box[0] ||
		    fmin(s->xy[1], s->xy[3]) - cl > x->box[3] ||
		    fmax(s->xy[1], s->xy[3]) + cl < x->box[1]) {
			continue;
		}
		memset(&k, 0, sizeof k);
		k.ax = s->xy[0];
		k.ay = s->xy[1];
		k.bx = s->xy[2];
		k.by = s->xy[3];
		k.r = s->r;
		k.layer = s->layer;
		pcb_item_box(&k);
		if (pcb_gap(&k, x, at) < clear_of(b, s->net, x->net, 0) + m) {
			return 0;
		}
	}
	for (size_t i = 0; !nohints && i < p->nh; i++) {
		if (pnr_hint_keeps(p, i, x->net, via ? -1 : x->layer, x->ax,
				   x->ay, x->r + m) ||
		    pnr_hint_keeps(p, i, x->net, via ? -1 : x->layer, x->bx,
				   x->by, x->r + m) ||
		    pnr_hint_keeps(p, i, x->net, via ? -1 : x->layer,
				   (x->ax + x->bx) / 2, (x->ay + x->by) / 2,
				   x->r + m)) {
			return 0;
		}
	}
	return 1;
}

// ---- The connections

// The distance between items a and c, whatever their layers.
static double item_dist(const struct pcb_item *a, const struct pcb_item *c)
{
	double at[2];

	return pcb_gap(a, c, at);
}

// The pin of the hint pin k as a node.
static size_t pin_item(const struct pnr *p, const struct pnr_pin *k)
{
	return p->cu.padbase[k->part] + k->pad;
}

size_t pnr_plane_at(const struct pnr *p, int n, double x, double y)
{
	for (size_t r = 0; r < p->b.npour; r++) {
		const struct pcb_area *ar = &p->cu.pours[r];
		long k = p->b.pour[r].plane && p->b.pour[r].net == n ?
				 pg_piece_at(&ar->cut, x, y) :
				 -1;

		if (k >= 0 && ar->kept[k]) {
			return pour_root(p, r, (size_t)k);
		}
	}
	return SIZE_MAX;
}

int pnr_via_own(const struct pnr *p, size_t i)
{
	const struct pcb_item *x = &p->it[i];
	size_t r = pnr_find(p, p->piece[i]);
	double at[2];

	for (size_t v = 0; v < p->nit; v++) {
		const struct pcb_item *y = &p->it[v];

		if (y->kind != PCB_VIA || y->net != x->net ||
		    pnr_find(p, p->piece[v]) != r ||
		    pcb_gap(x, y, at) > PNR_VIA_OUT + p->b.via_dia) {
			continue;
		}
		if (pcb_gap(x, y, at) <= PCB_TOUCH) {
			return 1;
		}
		for (size_t t = 0; t < p->nit; t++) {
			const struct pcb_item *z = &p->it[t];

			if (z->kind == PCB_SEG && z->net == x->net &&
			    pcb_gap(z, x, at) <= PCB_TOUCH &&
			    pcb_gap(z, y, at) <= PCB_TOUCH) {
				return 1;
			}
		}
	}
	return 0;
}

size_t pnr_via_hint(const struct pnr *p, size_t i)
{
	for (size_t k = 0; k < p->nh; k++) {
		if (p->h[k].kind == H_VIA && p->h[k].npin &&
		    pin_item(p, &p->h[k].pin[0]) == i) {
			return k;
		}
	}
	return SIZE_MAX;
}

static int by_conn(const void *lhs, const void *rhs)
{
	const struct pnr_conn *a = lhs;
	const struct pnr_conn *c = rhs;

	if (a->rank != c->rank) {
		return a->rank - c->rank;
	}
	if (a->len != c->len) {
		return a->len < c->len ? -1 : 1;
	}
	if (a->net != c->net) {
		return a->net - c->net;
	}
	return (a->from > c->from) - (a->from < c->from);
}

// The hint of kind naming pads a and c (either way), or NULL.
static const struct pnr_hint *hint_of(const struct pnr *p, int kind, size_t a,
				      size_t c)
{
	for (size_t i = 0; i < p->nh; i++) {
		const struct pnr_hint *h = &p->h[i];

		if (h->kind == kind && h->npin >= 2) {
			size_t x = pin_item(p, &h->pin[0]);
			size_t y = pin_item(p, &h->pin[1]);

			if ((x == a && y == c) || (x == c && y == a)) {
				return h;
			}
		}
	}
	return NULL;
}

// The width of the tracks of its net that leave pad item x (touch it,
// an end out of it), summed, as pcbcheck(1) counts them.
static double pad_tracks(const struct pnr *p, const struct pcb_item *x)
{
	double w = 0;

	for (size_t k = 0; k < p->nit; k++) {
		const struct pcb_item *t = &p->it[k];
		double at[2];

		if (t->kind == PCB_SEG && t->net == x->net &&
		    pcb_same_layer(t, x) && pcb_gap(t, x, at) <= PCB_TOUCH &&
		    (pcb_disk_gap(x, t->ax, t->ay, 0) > PCB_TOUCH ||
		     pcb_disk_gap(x, t->bx, t->by, 0) > PCB_TOUCH)) {
			w += 2 * t->r;
		}
	}
	return w;
}

// The width of a track into pad item i, w where it may be as wide: of
// a pad heating a small part of two pins from a plane (pcb(5)), no
// wider than the tracks joining the other pad, else than its own net's
// least neck, which no track of the other is narrower than, less the
// tracks that join it already; 0 where none more may.  So narrow, the
// track is a neck: its copper out of the pad no longer than rule neck,
// and none at w touches the pad.
static double heat_width(const struct pnr *p, size_t i, double w)
{
	const struct pcb *b = &p->b;
	const struct pcb_item *x = NULL;
	double most = 0;

	if (i >= p->nit || p->it[i].kind != PCB_PAD) {
		return w;
	}
	x = &p->it[i];
	if (!pcb_heat_pad(b, x->part, x->pad)) {
		return w;
	}
	most = pad_tracks(p, &p->it[p->cu.padbase[x->part] + 1 - x->pad]);
	most = (most > 0 ? most : b->net[x->net].neckmin) - pad_tracks(p, x);
	return most < b->net[x->net].neckmin - 1e-9 ? 0 : fmin(w, most);
}

static void add_conn(const struct pnr *p, struct pnr_conn **cs, size_t *n,
		     int net, size_t a, size_t c, size_t from, size_t to,
		     int rank, double len)
{
	struct pnr_conn k;
	const struct pnr_hint *h = NULL;

	memset(&k, 0, sizeof k);
	k.net = net;
	k.a = a;
	k.c = c;
	k.from = from;
	k.to = to;
	k.rank = rank;
	k.len = len;
	k.layer = -1;
	k.width = p->b.net[net].width;
	if (to != SIZE_MAX && (h = hint_of(p, H_WIDTH, from, to)) != NULL) {
		k.width = fmax(h->width, p->b.net[net].minwidth);
		k.hintline = h->line;
	}
	if (to != SIZE_MAX && (h = hint_of(p, H_LAYER, from, to)) != NULL) {
		k.layer = h->layer;
		k.hintline = h->line;
	}
	*cs = pcb_grow(*cs, *n, sizeof **cs);
	(*cs)[(*n)++] = k;
}

// The lengths of the edges, for their sort.
static const double *sort_len;

static int by_len(const void *lhs, const void *rhs)
{
	size_t a = *(const size_t *)lhs;
	size_t c = *(const size_t *)rhs;

	if (sort_len[a] != sort_len[c]) {
		return sort_len[a] < sort_len[c] ? -1 : 1;
	}
	return (a > c) - (a < c);
}

// The index in pc (of np pieces) of the piece of the plane under pad
// item i, np if none.
static size_t plane_ix(const struct pnr *p, size_t i, const size_t *pc,
		       size_t np)
{
	struct pcb_spot s = pcb_spot_of(&p->cu, i);
	size_t r = pnr_plane_at(p, p->it[i].net, s.x, s.y);
	size_t k = 0;

	while (k < np && pc[k] != r) {
		k++;
	}
	return k;
}

// The connections of net n: its pieces, its planes' too, joined by a
// tree: via hints', first hints' and a chain hint's first, then
// decoupling capacitors to their pins, then the least over the distance
// between them, a pad over a plane a via's width from it.  A via hint's
// pad not yet with its via goes to the plane under it, else the nearest
// piece.  With -g, only pieces of pads of the groups' parts alone are
// joined: the pieces holding pads of parts outside them that one piece
// held before the run count as joined already (a connection between
// two such is not the run's).
static void net_conns(struct pnr *p, int n, struct pnr_conn **cs, size_t *nc)
{
	const struct pcb *b = &p->b;
	const struct pcb_net *t = &b->net[n];
	size_t *pc = pcb_alloc((t->nend + 1) * sizeof *pc);
	size_t np = 0;
	size_t *its = NULL;
	size_t nits = 0;
	uint8_t *plane = NULL; // Of each piece, whether it holds a plane.
	// With -g, of each piece, the piece before the run of a pad of a
	// part outside the groups it holds (SIZE_MAX: none).
	size_t *old = NULL;

	for (size_t j = 0; j < t->nend; j++) {
		const struct pcb_end *e = &t->end[j];
		size_t i = 0;
		size_t r = 0;
		size_t k = 0;

		if (!b->part[e->part].placed) {
			continue;
		}
		i = p->cu.padbase[e->part] + e->pad;
		r = pnr_find(p, p->piece[i]);
		while (k < np && pc[k] != r) {
			k++;
		}
		if (k == np) {
			pc[np++] = r;
		}
	}
	plane = pcb_alloc(np + 1);
	memset(plane, 0, np + 1);
	for (size_t r = 0; r < b->npour; r++) {
		const struct pcb_area *ar = &p->cu.pours[r];

		for (size_t g = 0;
		     b->pour[r].plane && b->pour[r].net == n && g < ar->cut.n;
		     g++) {
			size_t q = ar->cut.r[g].piece;
			size_t k = 0;

			if (!ar->kept[q]) {
				continue;
			}
			q = pour_root(p, r, q);
			while (k < np && pc[k] != q) {
				k++;
			}
			if (k == np) {
				pc = pcb_grow(pc, np, sizeof *pc);
				plane = pcb_grow(plane, np + 1, sizeof *plane);
				pc[np++] = q;
			}
			plane[k] = 1;
		}
	}
	if (np < 2) {
		free(pc);
		free(plane);
		return;
	}
	old = pcb_alloc((np + 1) * sizeof *old);
	for (size_t k = 0; k < np; k++) {
		old[k] = SIZE_MAX;
	}
	for (size_t j = 0; p->was && j < t->nend; j++) {
		const struct pcb_end *e = &t->end[j];
		size_t k = 0;
		size_t r = 0;

		if (p->was[n][j] == SIZE_MAX) {
			continue;
		}
		r = pnr_find(p, p->piece[p->cu.padbase[e->part] + e->pad]);
		while (k < np && pc[k] != r) {
			k++;
		}
		old[k] = p->was[n][j];
	}
	for (size_t i = 0; i < p->nit; i++) {
		if (p->it[i].net == n) {
			its = pcb_grow(its, nits, sizeof *its);
			its[nits++] = i;
		}
	}
	// A union-find of the pieces, by their index in pc.
	size_t *u = pcb_alloc((np + 1) * sizeof *u);

	for (size_t k = 0; k < np; k++) {
		u[k] = k;
	}
#define PIECE_OF(i) (pnr_find(p, p->piece[(i)]))
	size_t(*e)[2] = NULL; // Pairs: from item, to piece (in pc).
	double *el = NULL;
	size_t ne = 0;
	struct pnr_decap {
		size_t cap, pin;
		double most;
	} *dj = NULL;
	size_t ndj = 0;

	for (size_t q = 0; q < b->npart; q++) {
		struct pcb_decoupling dc;

		if (pcb_is_decap(&p->cu, q, 0, &dc) && dc.net == n) {
			dj = pcb_grow(dj, ndj, sizeof *dj);
			dj[ndj].cap = p->cu.padbase[q] + dc.pad;
			dj[ndj].most = dc.most;
			dj[ndj++].pin = dc.pin;
		}
	}
	// Of each pair of pieces, the nearest pair of their items, the
	// first a pad, or a pad and a plane under it.
	size_t *px = pcb_alloc((nits + 1) * sizeof *px);

	{
		double *bd = pcb_alloc((np * np + 1) * sizeof *bd);
		size_t *bi = pcb_alloc((np * np + 1) * sizeof *bi);
		size_t *bj = pcb_alloc((np * np + 1) * sizeof *bj);

		for (size_t i = 0; i < nits; i++) {
			size_t r = PIECE_OF(its[i]);

			px[i] = 0;
			while (px[i] < np && pc[px[i]] != r) {
				px[i]++;
			}
		}
		for (size_t k = 0; k < np * np; k++) {
			bd[k] = HUGE_VAL;
		}
		for (size_t i = 0; i < nits; i++) {
			const struct pcb_item *a = &p->it[its[i]];

			if (a->kind != PCB_PAD || px[i] == np) {
				continue;
			}
			for (size_t j = 0; j < nits; j++) {
				size_t k = 0;
				double d = 0;

				if (px[j] == np || px[j] == px[i]) {
					continue;
				}
				k = px[i] < px[j] ? (px[i] * np) + px[j] :
						    (px[j] * np) + px[i];
				d = item_dist(a, &p->it[its[j]]);
				if (d < bd[k]) {
					bd[k] = d;
					bi[k] = its[i];
					bj[k] = px[j];
				}
			}
			size_t y = plane_ix(p, its[i], pc, np);

			if (y < np && y != px[i]) {
				size_t k = px[i] < y ? (px[i] * np) + y :
						       (y * np) + px[i];

				if (b->via_dia < bd[k]) {
					bd[k] = b->via_dia;
					bi[k] = its[i];
					bj[k] = y;
				}
			}
		}
		for (size_t x = 0; x < np; x++) {
			for (size_t y = x + 1; y < np; y++) {
				size_t k = (x * np) + y;

				if (bd[k] < HUGE_VAL) {
					e = pcb_grow((void *)e, ne, sizeof *e);
					el = pcb_grow(el, ne, sizeof *el);
					e[ne][0] = bi[k];
					e[ne][1] = bj[k];
					el[ne++] = bd[k];
				}
			}
		}
		free(bd);
		free(bi);
		free(bj);
	}
	// The order of the least: by distance.
	size_t *ord = pcb_alloc((ne + 1) * sizeof *ord);

	for (size_t k = 0; k < ne; k++) {
		ord[k] = k;
	}
	sort_len = el;
	qsort(ord, ne, sizeof *ord, by_len);
	// With -g, first the pieces of pads outside the groups that one
	// piece held before the run joined again, by the least; then all
	// such pieces as one.
	for (size_t oi = 0; p->was && oi < ne; oi++) {
		size_t ia = 0;
		size_t ic = e[ord[oi]][1];

		while (ia < np && pc[ia] != PIECE_OF(e[ord[oi]][0])) {
			ia++;
		}
		if (old[ia] == SIZE_MAX || old[ia] != old[ic]) {
			continue;
		}
		while (u[ia] != ia) {
			ia = u[ia];
		}
		while (u[ic] != ic) {
			ic = u[ic];
		}
		if (ia == ic) {
			continue;
		}
		u[ia] = ic;
		add_conn(p, cs, nc, n, PIECE_OF(e[ord[oi]][0]),
			 pc[e[ord[oi]][1]], e[ord[oi]][0], SIZE_MAX, 2,
			 el[ord[oi]]);
	}
	for (size_t k = 0, f = np; p->was && k < np; k++) {
		size_t r = k;

		while (u[r] != r) {
			r = u[r];
		}
		if (old[k] != SIZE_MAX && f == np) {
			f = r;
		} else if (old[k] != SIZE_MAX && r != f) {
			u[r] = f;
		}
	}
	// Via hints' pads first: each without its via yet to the plane
	// under it, else to the nearest other piece.
	for (size_t i = 0; i < p->nh; i++) {
		const struct pnr_hint *h = &p->h[i];
		size_t a = 0;
		size_t ia = 0;
		size_t ic = np;

		if (h->kind != H_VIA || !h->npin || h->pin[0].net != n ||
		    !b->part[h->pin[0].part].placed) {
			continue;
		}
		a = pin_item(p, &h->pin[0]);
		while (ia < np && pc[ia] != PIECE_OF(a)) {
			ia++;
		}
		if (ia == np || pnr_via_own(p, a)) {
			continue;
		}
		ic = plane_ix(p, a, pc, np);
		if (ic == ia) {
			continue; // On the plane already.
		}
		if (ic == np) {
			double best = HUGE_VAL;

			for (size_t j = 0; j < nits; j++) {
				double d = 0;

				if (px[j] == np || px[j] == ia) {
					continue;
				}
				d = item_dist(&p->it[a], &p->it[its[j]]);
				if (d < best) {
					best = d;
					ic = px[j];
				}
			}
		}
		if (ic == np) {
			continue;
		}
		size_t ra = ia;
		size_t rc = ic;

		while (u[ra] != ra) {
			ra = u[ra];
		}
		while (u[rc] != rc) {
			rc = u[rc];
		}
		if (ra == rc) {
			continue;
		}
		u[ra] = rc;
		add_conn(p, cs, nc, n, pc[ia], pc[ic], a, SIZE_MAX, 0,
			 (double)h->line);
	}
	free(px);
	// Chains, first hints and decoupling capacitors first; the pins
	// of a width or layer hint joined to each other.
	for (size_t i = 0; i < p->nh; i++) {
		const struct pnr_hint *h = &p->h[i];

		if ((h->kind != H_FIRST && h->kind != H_CHAIN &&
		     h->kind != H_WIDTH && h->kind != H_LAYER) ||
		    !h->npin || h->pin[0].net != n) {
			continue;
		}
		for (size_t k = 0; k + 1 < h->npin; k++) {
			size_t a = pin_item(p, &h->pin[k]);
			size_t c = pin_item(p, &h->pin[k + 1]);
			size_t ia = 0;
			size_t ic = 0;

			while (ia < np && pc[ia] != PIECE_OF(a)) {
				ia++;
			}
			while (ic < np && pc[ic] != PIECE_OF(c)) {
				ic++;
			}
			while (u[ia] != ia) {
				ia = u[ia];
			}
			while (u[ic] != ic) {
				ic = u[ic];
			}
			if (ia == ic) {
				continue;
			}
			u[ia] = ic;
			add_conn(p, cs, nc, n, PIECE_OF(a), PIECE_OF(c), a, c,
				 h->kind == H_FIRST ? 0 : 2,
				 h->kind == H_FIRST ?
					 (double)h->line :
					 item_dist(&p->it[a], &p->it[c]));
		}
	}
	for (size_t k = 0; k < ndj; k++) {
		size_t ia = 0;
		size_t ic = 0;

		while (ia < np && pc[ia] != PIECE_OF(dj[k].cap)) {
			ia++;
		}
		while (ic < np && pc[ic] != PIECE_OF(dj[k].pin)) {
			ic++;
		}
		if (ia == np || ic == np) {
			continue;
		}
		while (u[ia] != ia) {
			ia = u[ia];
		}
		while (u[ic] != ic) {
			ic = u[ic];
		}
		if (ia == ic) {
			continue;
		}
		u[ia] = ic;
		add_conn(p, cs, nc, n, PIECE_OF(dj[k].cap), PIECE_OF(dj[k].pin),
			 dj[k].cap, dj[k].pin, 1,
			 item_dist(&p->it[dj[k].cap], &p->it[dj[k].pin]));
		(*cs)[*nc - 1].decap = 1;
		(*cs)[*nc - 1].most = dj[k].most;
	}
	// Kruskal over the rest.
	for (size_t oi = 0; oi < ne; oi++) {
		size_t best = ord[oi];

		size_t ia = 0;
		size_t ic = 0;

		while (ia < np && pc[ia] != PIECE_OF(e[best][0])) {
			ia++;
		}
		ic = e[best][1];
		while (u[ia] != ia) {
			ia = u[ia];
		}
		while (u[ic] != ic) {
			ic = u[ic];
		}
		if (ia == ic) {
			continue;
		}
		u[ia] = ic;
		add_conn(p, cs, nc, n, PIECE_OF(e[best][0]), pc[e[best][1]],
			 e[best][0], SIZE_MAX, 2, el[best]);
	}
	free(ord);
	free(plane);
	free(old);
#undef PIECE_OF
	free(u);
	free(pc);
	free(its);
	free((void *)e);
	free(el);
	free(dj);
}

struct pnr_conn *pnr_conns(struct pnr *p, size_t *n)
{
	struct pnr_conn *cs = NULL;

	*n = 0;
	for (size_t k = 0; k < p->b.nnet; k++) {
		int skip = p->netin && !p->netin[k];

		for (size_t i = 0; i < p->nh && !skip; i++) {
			for (size_t j = 0;
			     p->h[i].kind == H_SKIP && j < p->h[i].npin; j++) {
				skip |= p->h[i].pin[j].net == (int)k;
			}
		}
		if (!skip) {
			net_conns(p, (int)k, &cs, n);
		}
	}
	if (*n) {
		qsort(cs, *n, sizeof *cs, by_conn);
	}
	return cs;
}

// ---- The lattice

// The search of one connection: its net, width and layer; its window of
// the lattice, W by H cells of each of L layers, anchored at (ax, ay) um
// with cell (0, 0) at lattice point (i0, j0); per cell of each layer
// whether a track is blocked there, a goal, in a pour of the target;
// per cell whether a via fits (0 not known, 1 yes, 2 no) and the
// distance to the nearest goal; per state the cost so far and how it
// was reached.
//
// A page of PG states of a window, one after another, made the first
// time one of them is written: a search reaches few of a window's
// states.  Of each state the cost so far (g) and how it was reached,
// of this search (else INFINITY and HOW_NONE); whether a
// track is blocked there (blk, cell_test); whether a track of the
// search there touches the source pad (OWN_PAD), a track of its piece
// (OWN_TRACK), other copper of its piece (OWN_PIECE) or a pad of its
// net off its piece (OWN_OFF) (own); whether a track of the search
// there comes nearer copper of its net than clearance without touching
// it (band, slot); whether a goal; of a goal of a ray, whether no way
// can end there (ray_runs): still a goal to the heuristic, never
// tried; and of a goal, whether no way reaches it (goals_live) (nofin).
enum { PG = 64 };

struct cpage {
	float g[PG];
	uint8_t how[PG], blk[PG], own[PG], band[PG], goal[PG], nofin[PG];
};

struct lat {
	struct pnr *p;
	int net, layer, nohints;
	double w, neck; // The width, and the least of a neck.
	size_t src; // The pad item the search leaves.
	double *stubw; // Of each way out of the source and layer, its width.
	long ax, ay, i0, j0;
	size_t W, H, L, N;
	uint8_t *pour, *via;
	int cut; // Whether the last way ended cut in to a pad (cut_in).
	size_t srcroot; // The root of the source's piece.
	uint8_t *lane; // Of each coarse cell, whether the corridor holds it.
	int nolane; // Whether the corridor failed.
	double bound; // The most a way may cost, mm.
	float *dt;
	// Its states, in pages of PG made as written (cell_page), the
	// rest at none, which is never written: g INFINITY, how HOW_NONE,
	// all else 0.  The pages made, by number (made, nmade of room for
	// capmade).
	struct cpage **pg, none;
	size_t *made, nmade, capmade;
	struct query qy;
	// The goals entering a pad: its item, layer, the way out of it, and
	// the lattice line it is entered along (fixed coordinate in um, and
	// the offset e of the pad's middle from it).
	struct ray {
		size_t item;
		int layer, dir;
		long fix, e;
		double hw; // Into a pad heating a small part, a neck this wide.
	} *ray;
	size_t nray;
	size_t target; // The root of the target piece, or the target pad.
	size_t live; // The goal cells not yet tried and failed.
	int single;
	size_t *pours; // The pours of the target's net.
	// Per pour and row, where the kept pieces of the target cross the
	// row: their x in turn, in and out (done once the row is worked).
	struct prow {
		double *x;
		size_t n;
		int done;
	} *rows;
	size_t npours;
	size_t nseed; // The stubs out of the source, of the last search.
	// Whether the last search took every step it could, within the
	// window, and none from a cell on its border (shut in).
	int shut;
	long took; // The steps the last search took.
	// Where the last ways found failed to keep apart (way_apart), at
	// (mm) on layer fl, and how many in turn there.
	double fat[2];
	int fl, nfault;
	struct lbound *lbd; // The window's bound from below.
};

// The bound from below of a window of a join (lower), on its lattice
// (column i0, row j0 from the source, W by H cells): of each
// layer and cell of LB_Q cells a side (lw by lh), the least a way on
// from it to a goal may cost, and the cells of it a track may pass
// (free, bit e for cell e, row by row, two to a byte: lb_cells); of
// each such cell those a via may fit at, bits as free, with LB_ON once
// worked out (k).
struct lbound {
	long i0, j0;
	size_t W, H, lw, lh;
	float *lb;
	uint8_t *k, *free;
	int on; // Whether worked out.
	int dead; // Whether no way out of the source is within the bound.
	long stale; // Goals since given up, the bound worked out without.
	long wait; // The steps of a search before it is worked out again.
};

static double cx(const struct lat *a, size_t i)
{
	return (double)(a->ax + ((a->i0 + (long)i) * PITCH)) * UM;
}

static double cy(const struct lat *a, size_t j)
{
	return (double)(a->ay + ((a->j0 + (long)j) * PITCH)) * UM;
}

// Of a page, g INFINITY and how HOW_NONE: of no search yet.
static void page_clear(struct cpage *c)
{
	for (size_t i = 0; i < PG; i++) {
		c->g[i] = INFINITY;
		c->how[i] = HOW_NONE;
	}
}

// The page of state n, made if not yet.
static struct cpage *cell_page(struct lat *a, size_t n)
{
	struct cpage **c = &a->pg[n / PG];

	if (*c == &a->none) {
		*c = pcb_alloc(sizeof **c);
		page_clear(*c);
		if (a->nmade == a->capmade) {
			a->capmade = a->capmade ? 2 * a->capmade : 64;
			a->made = pcb_grow(a->made, a->capmade - 1,
					   sizeof *a->made);
		}
		a->made[a->nmade++] = n / PG;
	}
	return *c;
}

// Whether the page of state n is made: else none of its states was
// written.
static int made(const struct lat *a, size_t n)
{
	return a->pg[n / PG] != &a->none;
}

static float g_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->g[n % PG];
}

static int how_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->how[n % PG];
}

static int blk_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->blk[n % PG];
}

static int own_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->own[n % PG];
}

static int band_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->band[n % PG];
}

static int goal_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->goal[n % PG];
}

static int nofin_of(const struct lat *a, size_t n)
{
	return a->pg[n / PG]->nofin[n % PG];
}

// The cells a box of mm covers, clipped, into ix0..ix1 and iy0..iy1;
// whether any.
static int cells_of(const struct lat *a, double x0, double y0, double x1,
		    double y1, long r[4])
{
	r[0] = (long)ceil(((x0 / UM) - (double)a->ax) / PITCH) - a->i0;
	r[1] = (long)ceil(((y0 / UM) - (double)a->ay) / PITCH) - a->j0;
	r[2] = (long)floor(((x1 / UM) - (double)a->ax) / PITCH) - a->i0;
	r[3] = (long)floor(((y1 / UM) - (double)a->ay) / PITCH) - a->j0;
	r[0] = r[0] < 0 ? 0 : r[0];
	r[1] = r[1] < 0 ? 0 : r[1];
	r[2] = r[2] >= (long)a->W ? (long)a->W - 1 : r[2];
	r[3] = r[3] >= (long)a->H ? (long)a->H - 1 : r[3];
	return r[0] <= r[2] && r[1] <= r[3];
}

// The distance from (x, y) to the copper of item o, negative within
// its r of its segment or box.
static double pt_dist(const struct pcb_item *o, double x, double y)
{
	if (o->rect && o->diag) {
		const double c[4] = { o->ax, o->ay, o->bx, o->by };
		struct pcb_pt u = pcb_unturn(c, x, y);

		x = u.x;
		y = u.y;
	}
	if (o->rect) {
		return hypot(fmax(fmax(o->ax - x, x - o->bx), 0),
			     fmax(fmax(o->ay - y, y - o->by), 0)) -
		       o->r;
	}
	return pcb_seg_dist((const double[2]){ x, y },
			    (const double[2]){ o->ax, o->ay },
			    (const double[2]){ o->bx, o->by },
			    (double[2]){ 0, 0 }) -
	       o->r;
}

// The layers (bit m layer m) where the outline of a plane or pour of
// a net other than n covers (x, y), of a plane into *pl; none where
// all of them do.
static unsigned long other_copper(struct pnr *p, int n, double x, double y,
				  unsigned long *pl)
{
	const struct pcb *b = &p->b;
	unsigned long on = 0;
	unsigned long all = (1UL << b->nlayer) - 1;
	size_t no =
		bins_near(p, &p->pobin, b->npour,
			  (const double[4]){ x - BIN_SLACK, y - BIN_SLACK,
					     x + BIN_SLACK, y + BIN_SLACK });

	*pl = 0;
	for (size_t oi = 0; oi < no; oi++) {
		const struct pcb_pour *o = &b->pour[p->pobin.got[oi]];

		if (o->net != n && o->layer >= 0 && x >= o->box[0] &&
		    x <= o->box[2] && y >= o->box[1] && y <= o->box[3] &&
		    pcb_in_poly(o->xy, o->n, x, y)) {
			on |= 1UL << o->layer;
			*pl |= o->plane != PCB_POUR ? 1UL << o->layer : 0;
		}
	}
	*pl = on == all ? 0 : *pl;
	return on == all ? 0 : on;
}

// Works out which layers a track of the search may pass cell k on:
// a->blk of each layer of it 1 free, 2 blocked, 3 free but over
// another net's pour, 4 over another net's plane: blocked but with
// p->planes.
static void cell_test(struct lat *a, size_t k)
{
	struct pnr *p = a->p;
	const struct pcb *b = &p->b;
	size_t LC = a->W * a->H;
	double x = cx(a, k % a->W);
	double y = cy(a, k / a->W);
	double hw = a->w / 2;
	double r = p->cu.reach + hw + MARGIN + 0.01;
	const double c[4] = { x - r, y - r, x + r, y + r };
	unsigned long bad = 0; // Bit m: layer m blocked.
	unsigned long all = (1UL << a->L) - 1;
	unsigned long pad = 0; // Bit m: on layer m touching the source pad,
	unsigned long track = 0; // a track of its piece,
	unsigned long piece = 0; // other copper of its piece,
	unsigned long off = 0; // a pad of its net off its piece.
	double cl = a->net >= 0 ? b->net[a->net].clearance : 0;
	unsigned long band = 0; // Bit m: on layer m near copper of its net.
	int edge = x - b->board[0] < 1 + b->edge + a->w ||
		   b->board[2] - x < 1 + b->edge + a->w ||
		   y - b->board[1] < 1 + b->edge + a->w ||
		   b->board[3] - y < 1 + b->edge + a->w;

	for (size_t m = 0; !edge && m < b->ncut; m++) {
		edge = x > b->cut[m][0] - 2 && x < b->cut[m][2] + 2 &&
		       y > b->cut[m][1] - 2 && y < b->cut[m][3] + 2;
	}
	if (edge && pcb_edge_near(b, 0, (const double[4]){ x, y, x, y }, hw,
				  b->edge + MARGIN)) {
		bad = all;
	}
	if (bad != all) {
		size_t n = query(p, &a->qy, c);

		for (size_t i = 0; i < n && bad != all; i++) {
			size_t oi = a->qy.got[i];
			const struct pcb_item *o = &p->it[oi];
			unsigned long on = o->layer < 0 ? all : 1UL << o->layer;

			if (o->net == a->net && a->net >= 0) {
				double d = pt_dist(o, x, y) - hw;

				band |= d > PCB_TOUCH && d < cl ? on : 0;
				if (o->kind == PCB_PAD && d < PCB_TOUCH &&
				    pnr_find(p, p->piece[oi]) != a->srcroot) {
					off |= on;
				}
				if (pnr_find(p, p->piece[oi]) == a->srcroot &&
				    d < PCB_TOUCH) {
					if (oi == a->src) {
						pad |= on;
					} else if (o->kind == PCB_SEG) {
						track |= on;
					} else {
						piece |= on;
					}
				}
				continue;
			}
			if ((bad & on) == on) {
				continue;
			}
			if (pt_dist(o, x, y) - hw <
			    clear_of(b, o->net, a->net, o->kind == PCB_PAD) +
				    MARGIN) {
				bad |= on;
			}
			if (o->drill > 0 &&
			    hypot(x - ((o->ax + o->bx) / 2),
				  y - ((o->ay + o->by) / 2)) -
					    (o->drill / 2) - hw <
				    pcb_hole_rule(b, o) + MARGIN) {
				bad = all;
			}
		}
	}
	size_t nd = bad == all ?
			    0 :
			    bins_near(p, &p->dkbin, p->ndk,
				      (const double[4]){ x - r - BIN_SLACK,
							 y - r - BIN_SLACK,
							 x + r + BIN_SLACK,
							 y + r + BIN_SLACK });

	for (size_t di = 0; bad != all && di < nd; di++) {
		const struct pnr_disk *h = &p->dk[p->dkbin.got[di]];
		double d = 0;

		if (fabs(h->x - x) > h->r + r || fabs(h->y - y) > h->r + r) {
			continue;
		}
		d = hypot(h->x - x, h->y - y) - h->r - hw;
		if (h->keep == 0 && d < b->viaholegap + MARGIN) {
			bad = all;
		} else if (h->keep && (h->keep == 1 || h->net != a->net) &&
			   d < MARGIN) {
			bad |= 1UL | (1UL << (b->nlayer - 1));
		}
	}
	size_t nsn = spokes_near(p, (const double[4]){ x, y, x, y }, r);

	for (size_t si = 0; bad != all && si < nsn; si++) {
		const struct pnr_spoke *sp = &p->sp[p->sgot[si]];

		if (sp->net == a->net || (bad >> sp->layer) & 1 ||
		    x < fmin(sp->xy[0], sp->xy[2]) - r ||
		    x > fmax(sp->xy[0], sp->xy[2]) + r ||
		    y < fmin(sp->xy[1], sp->xy[3]) - r ||
		    y > fmax(sp->xy[1], sp->xy[3]) + r) {
			continue;
		}
		if (pcb_seg_dist((const double[2]){ x, y }, sp->xy, sp->xy + 2,
				 (double[2]){ 0, 0 }) -
			    sp->r - hw <
		    clear_of(b, sp->net, a->net, 0) + MARGIN) {
			bad |= 1UL << sp->layer;
		}
	}
	for (size_t i = 0; bad != all && i < p->nra; i++) {
		const struct pcb_rulearea *ra = &p->ra[i];
		struct pcb_item t;

		if (!(ra->forbid & PCB_KEEP_TRACKS) || x < ra->box[0] - a->w ||
		    x > ra->box[2] + a->w || y < ra->box[1] - a->w ||
		    y > ra->box[3] + a->w) {
			continue;
		}
		memset(&t, 0, sizeof t);
		t.kind = PCB_SEG;
		t.net = a->net;
		t.ax = t.bx = x;
		t.ay = t.by = y;
		t.r = hw + MARGIN;
		for (size_t m = 0; m < a->L; m++) {
			t.layer = (int)m;
			if ((ra->layer < 0 || ra->layer == (int)m) &&
			    pcb_in_area(&t, ra->xy, ra->n) &&
			    !pcb_way_in(&p->cu, ra, &t)) {
				bad |= 1UL << m;
			}
		}
	}
	for (size_t h = 0; !a->nohints && bad != all && h < p->nh; h++) {
		for (size_t m = 0; m < a->L; m++) {
			if (pnr_hint_keeps(p, h, a->net, (int)m, x, y,
					   hw + MARGIN)) {
				bad |= 1UL << m;
			}
		}
	}
	unsigned long pl = 0;
	unsigned long cu = bad == all ? 0 : other_copper(p, a->net, x, y, &pl);

	for (size_t m = 0; m < a->L; m++) {
		size_t n = (m * LC) + k;
		struct cpage *pg = cell_page(a, n);
		uint8_t *v = &pg->blk[n % PG];

		pg->band[n % PG] = (uint8_t)((band >> m) & 1);
		pg->own[n % PG] =
			(uint8_t)((((pad >> m) & 1) ? OWN_PAD : 0) |
				  (((track >> m) & 1) ? OWN_TRACK : 0) |
				  (((piece >> m) & 1) ? OWN_PIECE : 0) |
				  (((off >> m) & 1) ? OWN_OFF : 0));
		*v = *v		      ? *v :
		     ((bad >> m) & 1) ? 2 :
		     ((pl >> m) & 1)  ? 4 :
		     ((cu >> m) & 1)  ? 3 :
					1;
	}
}

// Whether a track of the search is blocked at cell k of layer m.
static int blocked(struct lat *a, size_t m, size_t k)
{
	size_t LC = a->W * a->H;
	int v = blk_of(a, (m * LC) + k);

	if (!v) {
		cell_test(a, k);
		v = blk_of(a, (m * LC) + k);
	}
	return v == 2 || (v == 4 && !a->p->planes);
}

static int own_covers(const struct pnr *p, struct query *qy,
		      const struct pcb_item *x, const struct pcb_item *y,
		      size_t o, const struct pcb_item *wi, size_t n,
		      const double pt[2]);

// A track of the search, half its width hw, on layer l from (ax, ay)
// to (bx, by), into *s.
static void lat_seg(struct pcb_item *s, int net, int l, double hw,
		    const double ab[4])
{
	memset(s, 0, sizeof *s);
	s->kind = PCB_SEG;
	s->net = net;
	s->layer = l;
	s->ax = ab[0];
	s->ay = ab[1];
	s->bx = ab[2];
	s->by = ab[3];
	s->r = hw;
	s->track = SIZE_MAX;
	pcb_item_box(s);
}

// Whether a run of the search on layer l on from (x, y) along direction
// d touches item o within its clearance and a mm.
static int run_meets(const struct lat *a, const struct pcb_item *o, int l,
		     double x, double y, int d)
{
	double e =
		(a->p->b.net[a->net].clearance + 1) / ((d & 1) ? M_SQRT2 : 1);
	struct pcb_item s;
	double mid[2];

	lat_seg(&s, a->net, l, a->w / 2,
		(const double[4]){ x, y, x + (DX[d] * e), y + (DY[d] * e) });
	return pcb_gap(o, &s, mid) <= PCB_TOUCH;
}

// Whether a step of the search from state st to state n on its layer,
// along direction d, runs into the band nearer an item of its net than
// clearance without touching it, where no more copper of the net fills
// the gap at the point midway (way_apart), and neither runs on to touch
// the item nor moves off it: along a slot beside it, or zigzagging
// beside it, whose runs come near it and turn away.
static int slot(struct lat *a, size_t st, size_t n, int d)
{
	struct pnr *p = a->p;
	size_t LC = a->W * a->H;
	int l = (int)(n / LC);
	double cl = p->b.net[a->net].clearance;
	double hw = a->w / 2;
	double ux = cx(a, st % LC % a->W);
	double uy = cy(a, st % LC / a->W);
	double vx = cx(a, n % LC % a->W);
	double vy = cy(a, n % LC / a->W);
	double r = cl + hw + 1;
	const double c[4] = { fmin(ux, vx) - r, fmin(uy, vy) - r,
			      fmax(ux, vx) + r, fmax(uy, vy) + r };
	size_t nq = 0;
	size_t *got = NULL;
	struct pcb_item s;
	int found = 0;

	if (!band_of(a, n)) {
		return 0;
	}
	lat_seg(&s, a->net, l, hw, (const double[4]){ ux, uy, vx, vy });
	nq = query(p, &a->qy, c);
	got = pcb_alloc((nq + 1) * sizeof *got);
	memcpy(got, a->qy.got, nq * sizeof *got);
	for (size_t k = 0; k < nq && !found; k++) {
		const struct pcb_item *o = &p->it[got[k]];
		double gu = 0;
		double gv = 0;
		double mid[2];

		if (o->net != a->net || !pcb_same_layer(o, &s)) {
			continue;
		}
		gu = pt_dist(o, ux, uy) - hw;
		gv = pt_dist(o, vx, vy) - hw;
		found = gv > PCB_TOUCH && gv < cl && gv < gu + (UM / 2) &&
			!run_meets(a, o, l, vx, vy, d) &&
			pcb_gap(o, &s, mid) > PCB_TOUCH &&
			!own_covers(p, &a->qy, &s, o, got[k], NULL, 0, mid);
	}
	free(got);
	return found;
}

static size_t cell_at(const struct lat *a, long x, long y);

// Whether a run of the search out from (x, y) um on layer m along
// direction d, n um long, runs along a slot (slot) between two of its
// lattice points.
static int run_slot(struct lat *a, size_t m, long x, long y, int d, long n)
{
	size_t LC = a->W * a->H;

	for (long t = PITCH; t <= n; t += PITCH) {
		size_t u = cell_at(a, x + (DX[d] * (t - PITCH)),
				   y + (DY[d] * (t - PITCH)));
		size_t v = cell_at(a, x + (DX[d] * t), y + (DY[d] * t));

		if (u == SIZE_MAX || v == SIZE_MAX) {
			continue;
		}
		blocked(a, m, u);
		blocked(a, m, v);
		if (slot(a, (m * LC) + u, (m * LC) + v, d)) {
			return 1;
		}
	}
	return 0;
}

// Whether a via of the search fits at cell k.
static int via_fits(struct lat *a, size_t k)
{
	struct pnr *p = a->p;
	struct pcb_item v;
	double at[2];

	if (a->via[k]) {
		return a->via[k] == 1;
	}
	memset(&v, 0, sizeof v);
	v.kind = PCB_VIA;
	v.net = a->net;
	v.layer = -1;
	v.ax = v.bx = cx(a, k % a->W);
	v.ay = v.by = cy(a, k / a->W);
	v.r = p->b.via_dia / 2;
	v.drill = p->b.via_drill;
	pcb_item_box(&v);
	a->via[k] = fits(p, &a->qy, &v, MARGIN, a->nohints, at) ? 1 : 2;
	return a->via[k] == 1;
}

// The way pad s may be left along x (1), y (2) or both (3), for a
// track of width w from its middle; none (0) of a diag pad, whose sides
// run at 45 degrees to the lattice's rays.
static int pad_ways(const struct pcb_spot *s, double w)
{
	const double mid[2] = { s->x, s->y };

	return s->diag ? 0 : pcb_exit_axes(s, w, mid);
}

// How far a track out of pad s along direction d (0, 2, 4, 6) must run
// straight, in um: past its edge by w.
static long out_len(const struct pcb_spot *s, int d, double w)
{
	double half = (d == 0 || d == 4) ? s->w / 2 : s->h / 2;

	return (long)ceil(((half + w) / UM) - 0.01);
}

// The stub out of pad s along d, in um on the lattice.
static long stub_len(const struct pcb_spot *s, int d, double w)
{
	return ((out_len(s, d, w) + PITCH - 1) / PITCH) * PITCH;
}

// Rounds mm to whole um.
static long um(double v)
{
	return lround(v / UM);
}

// Whether pour r has a kept piece in the target.
static int pour_in_target(const struct lat *a, size_t r)
{
	const struct pnr *p = a->p;
	const struct pcb_area *ar = &p->cu.pours[r];

	for (size_t i = 0; i < ar->cut.n; i++) {
		size_t piece = ar->cut.r[i].piece;

		if (ar->kept[piece] && pour_root(p, r, piece) == a->target) {
			return 1;
		}
	}
	return 0;
}

// Whether a track of the search at (x, y) um on layer m touches copper
// of the target but pad item i.
static int on_target(struct lat *a, size_t i, long x, long y, size_t m)
{
	struct pnr *p = a->p;
	double px = (double)x * UM;
	double py = (double)y * UM;
	const double box[4] = { px - a->w, py - a->w, px + a->w, py + a->w };
	size_t n = query(p, &a->qy, box);

	for (size_t k = 0; k < n; k++) {
		size_t o = a->qy.got[k];
		const struct pcb_item *t = &p->it[o];

		if (o != i && t->net == a->net &&
		    (t->layer < 0 || t->layer == (int)m) &&
		    (a->single ? o == a->target :
				 pnr_find(p, p->piece[o]) == a->target) &&
		    pcb_disk_gap(t, px, py, a->w / 2) <= PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

static int run_fits(struct lat *a, int l, double ax, double ay, double bx,
		    double by, double wd, double at[2]);

// Whether a way may end in to the pad s of ray r at all: every way
// that ends on the ray runs in along the pad's axis to its middle, at
// a width it may enter at (the net's, else a neck no narrower than
// the net's neck; into a pad heating a small part, its neck), from
// past the pad's edge by that width at least; so it may not unless
// such a run, the shortest, keeps the rules.
static int ray_runs(struct lat *a, const struct ray *r,
		    const struct pcb_spot *s)
{
	int along_x = r->dir == 0 || r->dir == 4;
	double sg = r->dir == 0 || r->dir == 2 ? 1 : -1; // Out of the pad.
	double half = (along_x ? s->w : s->h) / 2;
	int heat = r->hw < a->w - 1e-9;
	double nk = fmax(a->w / (1 << (NECKS - 1)), a->neck);
	const double wd[2] = { heat ? r->hw : a->w, heat ? r->hw : nk };

	for (int k = 0; k < 2; k++) {
		double d = sg * (half + wd[k]);
		double at[2];

		if (run_fits(a, r->layer, along_x ? s->x + d : s->x,
			     along_x ? s->y : s->y + d, s->x, s->y, wd[k],
			     at)) {
			return 1;
		}
	}
	return 0;
}

// Marks the goals of the search: the rays into each target pad, the
// cells inside its tracks and vias, and the pours of the target.
static void goals(struct lat *a)
{
	struct pnr *p = a->p;
	const struct pcb *b = &p->b;
	size_t LC = a->W * a->H;

	for (size_t i = 0; i < p->nit; i++) {
		const struct pcb_item *t = &p->it[i];
		long c[4];

		if (t->net != a->net ||
		    (a->single ? i != a->target :
				 pnr_find(p, p->piece[i]) != a->target)) {
			continue;
		}
		if (t->kind == PCB_PAD) {
			struct pcb_spot s = pcb_spot_of(&p->cu, i);
			int ways = pad_ways(&s, a->w);

			// A pad heating a small part that its tracks join as
			// much as its other pad: no way more into it.
			if (heat_width(p, i, a->w) <= 0) {
				continue;
			}
			for (int d = 0; d < NDIR; d += 2) {
				long mx = um(s.x);
				long my = um(s.y);
				long len = out_len(&s, d, a->neck);
				struct ray r;

				if (!(ways & (d == 0 || d == 4 ? 1 : 2))) {
					continue;
				}
				for (size_t m = 0; m < a->L; m++) {
					if (t->layer >= 0 &&
					    t->layer != (int)m) {
						continue;
					}
					r.item = i;
					r.hw = heat_width(p, i, a->w);
					r.layer = (int)m;
					r.dir = d;
					if (d == 0 || d == 4) {
						long jj = lround(
							(double)(my - a->ay) /
							PITCH);

						r.fix = a->ay + (jj * PITCH);
						r.e = my - r.fix;
					} else {
						long ii = lround(
							(double)(mx - a->ax) /
							PITCH);

						r.fix = a->ax + (ii * PITCH);
						r.e = mx - r.fix;
					}
					a->ray = pcb_grow(a->ray, a->nray,
							  sizeof *a->ray);
					a->ray[a->nray++] = r;
					// The cells of the ray, from its least
					// length out to RAY.
					long st = len + labs(r.e);
					long o = d == 0 || d == 4 ? mx - a->ax :
								    my - a->ay;
					long sg = d == 0 || d == 2 ? 1 : -1;
					size_t prev = SIZE_MAX;
					// Whether no way ends on it.
					int dead = !ray_runs(a, &r, &s);
					// The first lattice point at st or
					// beyond, along the ray.
					long f = sg > 0 ? o + st : o - st;
					long l0 =
						sg > 0 ? (long)ceil((double)f /
								    PITCH) :
							 (long)floor((double)f /
								     PITCH);

					for (long t0 = 0;
					     t0 <= (long)(RAY / UM);
					     t0 += PITCH) {
						long along = (l0 * PITCH) +
							     (sg * t0);
						long px =
							d == 0 || d == 4 ?
								a->ax + along :
								r.fix;
						long py =
							d == 2 || d == 6 ?
								a->ay + along :
								r.fix;
						long ii =
							((px - a->ax) / PITCH) -
							a->i0;
						long jj =
							((py - a->ay) / PITCH) -
							a->j0;
						size_t k = 0;
						int free = 0;

						if (((px - a->ax) % PITCH) !=
							    0 ||
						    ((py - a->ay) % PITCH) !=
							    0) {
							continue;
						}
						// Off the window: no goal, but
						// the ray ends there as well at
						// copper of the target, which a
						// run in from past it would
						// follow to the pad.
						if (ii < 0 || jj < 0 ||
						    ii >= (long)a->W ||
						    jj >= (long)a->H) {
							if (on_target(a, i, px,
								      py, m)) {
								break;
							}
							prev = SIZE_MAX;
							continue;
						}
						k = (m * LC) +
						    ((size_t)jj * a->W) +
						    (size_t)ii;
						free = !blocked(a, m,
								k - (m * LC));
						// Not past other copper of the
						// piece the way leaves, nor of
						// the target, its run in over
						// it.
						if ((own_of(a, k) &
						     (OWN_TRACK | OWN_PIECE)) ||
						    on_target(a, i, px, py,
							      m) ||
						    (prev != SIZE_MAX &&
						     slot(a, k, prev,
							  (d + 4) % NDIR))) {
							break;
						}
						prev = k;
						cell_page(a, k)->goal[k % PG] =
							free ? 1 : 0;
						cell_page(a, k)->nofin[k % PG] =
							(uint8_t)dead;
					}
				}
			}
			continue;
		}
		// A track or via of the target: the cells inside it, not
		// within a track's width of a pad of the net.
		if (!cells_of(a, t->box[0], t->box[1], t->box[2], t->box[3],
			      c)) {
			continue;
		}
		for (long jj = c[1]; jj <= c[3]; jj++) {
			for (long ii = c[0]; ii <= c[2]; ii++) {
				double x = cx(a, (size_t)ii);
				double y = cy(a, (size_t)jj);
				const double pt[2] = { x, y };
				double at[2];
				double d = pcb_seg_dist(
					pt, (const double[2]){ t->ax, t->ay },
					(const double[2]){ t->bx, t->by }, at);
				int bad = 0;
				const double box[4] = { x - a->w - 1,
							y - a->w - 1,
							x + a->w + 1,
							y + a->w + 1 };
				size_t nq = 0;

				if (d > t->r - 0.002) {
					continue;
				}
				nq = query(p, &a->qy, box);
				for (size_t k = 0; k < nq && !bad; k++) {
					const struct pcb_item *o =
						&p->it[a->qy.got[k]];

					bad = o->kind == PCB_PAD &&
					      o->net == a->net &&
					      pcb_disk_gap(o, x, y, 0) <
						      a->w + 0.01;
				}
				for (size_t m = 0; !bad && m < a->L; m++) {
					size_t k = (m * LC) +
						   ((size_t)jj * a->W) +
						   (size_t)ii;

					if ((t->layer < 0 ||
					     t->layer == (int)m) &&
					    !blocked(a, m, k - (m * LC))) {
						cell_page(a, k)->goal[k % PG] =
							2;
					}
				}
			}
		}
	}
	// The pours of the target's net with a kept piece in the target,
	// for pour_goal.
	for (size_t r = 0; !a->single && r < b->npour; r++) {
		if (b->pour[r].net == a->net && pour_in_target(a, r)) {
			a->pours =
				pcb_grow(a->pours, a->npours, sizeof *a->pours);
			a->pours[a->npours++] = r;
		}
	}
}

// Whether a via at cell k stands in a kept piece of a pour of the
// target, its copper all on it.
// The row j of pour i of the search, worked out if not yet.
static const struct prow *pour_row(struct lat *a, size_t i, size_t j)
{
	struct pnr *p = a->p;
	struct prow *w = NULL;
	size_t o = a->pours[i];
	const struct pcb_area *ar = &p->cu.pours[o];
	const struct pg_set *s = &ar->cut;
	long yy = 0;

	if (!a->rows) {
		a->rows = pcb_alloc((a->npours * a->H + 1) * sizeof *a->rows);
	}
	w = &a->rows[(i * a->H) + j];
	if (w->done) {
		return w;
	}
	w->done = 1;
	yy = lround(cy(a, j) / PG_UNIT);
	for (size_t r = 0; r < s->n; r++) {
		const struct pg_ring *g = &s->r[r];

		if (g->box[1] > yy || g->box[3] < yy || !ar->kept[g->piece] ||
		    pour_root(p, o, g->piece) != a->target) {
			continue;
		}
		for (size_t e = 0; e < g->n; e++) {
			const struct pg_pt *u = &g->p[e];
			const struct pg_pt *v = &g->p[(e + 1) % g->n];

			if ((u->y > yy) == (v->y > yy)) {
				continue;
			}
			w->x = pcb_grow(w->x, w->n, sizeof *w->x);
			w->x[w->n++] =
				((double)u->x + (((double)(yy - u->y) /
						  (double)(v->y - u->y)) *
						 (double)(v->x - u->x))) *
				PG_UNIT;
		}
	}
	for (size_t m = 1; m < w->n; m++) {
		for (size_t k = m; k > 0 && w->x[k - 1] > w->x[k]; k--) {
			double t = w->x[k];

			w->x[k] = w->x[k - 1];
			w->x[k - 1] = t;
		}
	}
	return w;
}

// Whether x lies in row w by at least d.
static int in_row(const struct prow *w, double x, double d)
{
	for (size_t m = 0; m + 1 < w->n; m += 2) {
		if (x >= w->x[m] + d && x <= w->x[m + 1] - d) {
			return 1;
		}
	}
	return 0;
}

static int pour_goal(struct lat *a, size_t k)
{
	struct pnr *p = a->p;
	size_t i0 = k % a->W;
	size_t j0 = k / a->W;
	double x = cx(a, i0);
	double r = p->b.via_dia / 2;
	long dj = (long)ceil((r / UM) / PITCH);
	int got = 0;

	if (a->pour[k]) {
		return a->pour[k] == 2;
	}
	for (size_t i = 0; i < a->npours && !got; i++) {
		got = (long)j0 >= dj && (long)j0 + dj < (long)a->H &&
		      in_row(pour_row(a, i, j0), x, r) &&
		      in_row(pour_row(a, i, j0 - (size_t)dj), x, 0) &&
		      in_row(pour_row(a, i, j0 + (size_t)dj), x, 0);
	}
	got = got && via_fits(a, k);
	a->pour[k] = got ? 2 : 1;
	return got;
}

// The distance from each coarse cell, CS cells a side, to the nearest
// goal, in mm, octile; less a coarse cell's diagonal, so never more
// than the way.
#define CS 20

static void distances(struct lat *a)
{
	size_t LC = a->W * a->H;
	size_t W = (a->W / CS) + 1;
	size_t H = (a->H / CS) + 1;
	const float s = (float)(CS * PITCH * UM);
	const float d = (float)(CS * PITCH * UM * M_SQRT2);

	for (size_t k = 0; k < W * H; k++) {
		a->dt[k] = 1e30f;
	}
	for (size_t m = 0; m < a->L; m++) {
		for (size_t k = 0; k < LC; k++) {
			size_t n = (m * LC) + k;

			if (!made(a, n)) {
				k += PG - 1 - (n % PG); // Nor a goal.
				continue;
			}
			if (goal_of(a, n)) {
				a->dt[((k / a->W / CS) * W) + ((k % a->W) / CS)] =
					0;
			}
		}
	}
	for (size_t j = 0; j < H; j++) {
		for (size_t i = 0; i < W; i++) {
			float *v = &a->dt[(j * W) + i];

			if (i > 0) {
				*v = fminf(*v, v[-1] + s);
			}
			if (j > 0) {
				*v = fminf(*v, v[-(long)W] + s);
				if (i > 0) {
					*v = fminf(*v, v[-(long)W - 1] + d);
				}
				if (i + 1 < W) {
					*v = fminf(*v, v[-(long)W + 1] + d);
				}
			}
		}
	}
	for (size_t j = H; j-- > 0;) {
		for (size_t i = W; i-- > 0;) {
			float *v = &a->dt[(j * W) + i];

			if (i + 1 < W) {
				*v = fminf(*v, v[1] + s);
			}
			if (j + 1 < H) {
				*v = fminf(*v, v[W] + s);
				if (i + 1 < W) {
					*v = fminf(*v, v[W + 1] + d);
				}
				if (i > 0) {
					*v = fminf(*v, v[W - 1] + d);
				}
			}
		}
	}
	for (size_t k = 0; k < W * H; k++) {
		a->dt[k] = a->dt[k] > 1e29f ? 0 : fmaxf(a->dt[k] - d, 0);
	}
}

// The heuristic of cell k.
static float h_of(const struct lat *a, size_t k)
{
	size_t W = (a->W / CS) + 1;

	return a->dt[((k / a->W / CS) * W) + ((k % a->W) / CS)];
}

// The heuristic of the cell in column i, row j (h_of).
static float h_at(const struct lat *a, size_t i, size_t j)
{
	size_t W = (a->W / CS) + 1;

	return a->dt[((j / CS) * W) + (i / CS)];
}

// ---- The search

struct heap {
	struct node {
		float f;
		uint32_t s;
	} *v;
	size_t n, cap;
};

static void push(struct heap *h, float f, size_t s)
{
	size_t i = h->n++;

	if (h->n > h->cap) {
		h->cap = h->cap ? 2 * h->cap : 1024;
		h->v = realloc(h->v, h->cap * sizeof *h->v);
		if (!h->v) {
			pcb_die("pnr: out of memory");
		}
	}
	while (i > 0 && h->v[(i - 1) / 2].f > f) {
		h->v[i] = h->v[(i - 1) / 2];
		i = (i - 1) / 2;
	}
	h->v[i].f = f;
	h->v[i].s = (uint32_t)s;
}

static struct node pop(struct heap *h)
{
	struct node top = h->v[0];
	struct node last = h->v[--h->n];
	size_t i = 0;

	for (;;) {
		size_t c = (2 * i) + 1;

		if (c >= h->n) {
			break;
		}
		if (c + 1 < h->n && h->v[c + 1].f < h->v[c].f) {
			c++;
		}
		if (h->v[c].f >= last.f) {
			break;
		}
		h->v[i] = h->v[c];
		i = c;
	}
	if (h->n) {
		h->v[i] = last;
	}
	return top;
}

// A way found: its points (mm) and layers, a via where the layer
// changes; and how it ends: on a pad's middle through the ray, inside
// copper, or on a via into a pour.
struct way {
	double *xy;
	int *layer;
	double *wd; // Of each point, the width of the run that ends there.
	size_t n;
	int via_end;
};

// Mm rounded to 0.000001, as pnr writes it: equal there, equal here.
static double snap(double v)
{
	return (double)llround(v * 1e6) / 1e6;
}

// Whether the run from (ax, ay) to (bx, by), points as pnr writes them
// (snap), goes exactly along x or y or at 45 degrees: as far along x
// as along y to the 0.000001 mm written.
static int exactly_square(double ax, double ay, double bx, double by)
{
	long long dx = llabs(llround((bx - ax) * 1e6));
	long long dy = llabs(llround((by - ay) * 1e6));

	return dx == 0 || dy == 0 || dx == dy;
}

// The points of way w rounded (snap).
static void way_snap(struct way *w)
{
	for (size_t k = 0; k < 2 * w->n; k++) {
		w->xy[k] = snap(w->xy[k]);
	}
}

static void way_add(struct way *w, double x, double y, int l, double wd)
{
	x = snap(x);
	y = snap(y);
	if (w->n && w->xy[(2 * w->n) - 2] == x && w->xy[(2 * w->n) - 1] == y &&
	    w->layer[w->n - 1] == l) {
		return;
	}
	w->xy = pcb_grow(w->xy, (2 * w->n) + 1, sizeof *w->xy);
	w->layer = pcb_grow(w->layer, w->n, sizeof *w->layer);
	w->wd = pcb_grow(w->wd, w->n, sizeof *w->wd);
	w->xy[2 * w->n] = x;
	w->xy[(2 * w->n) + 1] = y;
	w->wd[w->n] = wd;
	w->layer[w->n++] = l;
}

static void way_free(struct way *w)
{
	free(w->xy);
	free(w->wd);
	free(w->layer);
	memset(w, 0, sizeof *w);
}

// The cost of a mm of track on layer l at cell k.
static double layer_cost(struct lat *a, size_t l, size_t k)
{
	double c = l == 0		   ? 1 :
		   l + 1 == a->p->b.nlayer ? BACK_COST :
					     INNER_COST;

	blocked(a, l, k);
	return blk_of(a, (l * a->W * a->H) + k) >= 3 ? c * PLANE_COST : c;
}

// Whether a run of the search's net and width from (ax, ay) to (bx, by)
// on layer l keeps every rule exactly; where not into at.
static int run_fits(struct lat *a, int l, double ax, double ay, double bx,
		    double by, double wd, double at[2])
{
	struct pcb_item s;

	memset(&s, 0, sizeof s);
	s.kind = PCB_SEG;
	s.net = a->net;
	s.layer = l;
	s.ax = ax;
	s.ay = ay;
	s.bx = bx;
	s.by = by;
	s.r = wd / 2;
	s.track = SIZE_MAX;
	pcb_item_box(&s);
	return fits(a->p, &a->qy, &s, SLACK, a->nohints, at);
}

// The ray of the search whose cells hold cell k of layer l, or nray: of
// rays along one line, that of the pad nearest.
static size_t ray_at(const struct lat *a, size_t k, int l)
{
	long x = a->ax + ((a->i0 + (long)(k % a->W)) * PITCH);
	long y = a->ay + ((a->j0 + (long)(k / a->W)) * PITCH);
	size_t best = a->nray;
	long near = 0;

	for (size_t i = 0; i < a->nray; i++) {
		const struct ray *r = &a->ray[i];
		struct pcb_spot s = pcb_spot_of(&a->p->cu, r->item);
		long mx = um(s.x);
		long my = um(s.y);
		long d = labs(x - mx) + labs(y - my);

		if (r->layer != l || (best < a->nray && d >= near)) {
			continue;
		}
		if ((r->dir == 0 && y == r->fix && x > mx) ||
		    (r->dir == 4 && y == r->fix && x < mx) ||
		    (r->dir == 2 && x == r->fix && y > my) ||
		    (r->dir == 6 && x == r->fix && y < my)) {
			best = i;
			near = d;
		}
	}
	return best;
}

static int way_fits(struct lat *a, const struct way *w, size_t from,
		    double at[2], int *l);

// The copper way w lays, as lay lays it: a segment for each run, a via
// where it changes layer and at its end if via_end, into *out (made);
// how many.
static size_t way_items(const struct pcb *b, int net, const struct way *w,
			struct pcb_item **out)
{
	struct pcb_item *it = pcb_alloc((w->n + 1) * sizeof *it);
	size_t n = 0;

	for (size_t i = 0; i < w->n; i++) {
		struct pcb_item *t = &it[n];
		int via = i + 1 < w->n ?
				  w->layer[i] != w->layer[i + 1] :
				  w->via_end &&
					  !(i > 0 &&
					    w->layer[i] != w->layer[i - 1]);

		memset(t, 0, sizeof *t);
		t->net = net;
		t->ax = w->xy[2 * i];
		t->ay = w->xy[(2 * i) + 1];
		t->track = SIZE_MAX;
		if (via) {
			t->kind = PCB_VIA;
			t->layer = -1;
			t->bx = t->ax;
			t->by = t->ay;
			t->r = b->via_dia / 2;
			t->drill = b->via_drill;
		} else if (i + 1 < w->n) {
			t->kind = PCB_SEG;
			t->layer = w->layer[i];
			t->bx = w->xy[(2 * i) + 2];
			t->by = w->xy[(2 * i) + 3];
			t->r = w->wd[i + 1] / 2;
		} else {
			continue;
		}
		pcb_item_box(t);
		n++;
	}
	*out = it;
	return n;
}

// Whether point pt lies in copper of x's net on the layers of items x
// and y: an item of the board but o, or of the n items of way copper wi
// but x and y.
static int own_covers(const struct pnr *p, struct query *qy,
		      const struct pcb_item *x, const struct pcb_item *y,
		      size_t o, const struct pcb_item *wi, size_t n,
		      const double pt[2])
{
	const double box[4] = { pt[0], pt[1], pt[0], pt[1] };
	size_t nq = query(p, qy, box);

	for (size_t k = 0; k < nq; k++) {
		const struct pcb_item *z = &p->it[qy->got[k]];

		if (qy->got[k] != o && z->net == x->net &&
		    pcb_same_layer(z, x) && pcb_same_layer(z, y) &&
		    pcb_disk_gap(z, pt[0], pt[1], 0) <= PCB_TOUCH) {
			return 1;
		}
	}
	for (size_t k = 0; k < n; k++) {
		const struct pcb_item *z = &wi[k];

		if (z != x && z != y && pcb_same_layer(z, x) &&
		    pcb_same_layer(z, y) &&
		    pcb_disk_gap(z, pt[0], pt[1], 0) <= PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether no copper way w of net lays comes nearer other copper of the
// net, on the board or of the way, than the net's rule clearance
// without touching it (pnr(1)), nor touches a track or via of it but
// soundly (pcb_sound), but where more copper of the net fills the gap
// at the points midway (the points between, of a touch), at both ends
// of a stretch they run side by side along; where it does into at, its
// layer into *l.
static int way_apart(const struct pnr *p, struct query *qy, int net,
		     const struct way *w, double at[2], int *l)
{
	double cl = p->b.net[net].clearance;
	struct pcb_item *wi = NULL;
	size_t n = way_items(&p->b, net, w, &wi);
	size_t *got = NULL;
	int ok = 1;

	for (size_t i = 0; i < n && ok; i++) {
		const struct pcb_item *x = &wi[i];
		const double c[4] = { x->box[0] - cl, x->box[1] - cl,
				      x->box[2] + cl, x->box[3] + cl };
		size_t nq = query(p, qy, c);
		double g = 0;
		double mid[2][2];

		got = pcb_grow(got, nq, sizeof *got);
		memcpy(got, qy->got, nq * sizeof *got);
		for (size_t k = 0; k < nq + n && ok; k++) {
			const struct pcb_item *y = k < nq ? &p->it[got[k]] :
							    &wi[k - nq];

			if ((k >= nq && k - nq <= i) || y->net != net ||
			    !pcb_same_layer(x, y)) {
				continue;
			}
			g = pcb_gap_mids(x, y, mid);
			if (g <= PCB_TOUCH &&
			    (y->kind == PCB_PAD || pcb_sound(*x, *y))) {
				continue;
			}
			if (g > PCB_TOUCH && g >= cl - PCB_TOUCH) {
				continue;
			}
			// A graze or a slot: filled at both ends of a stretch
			// they run side by side along (pcb_gap_mids).
			for (int e = 0; e < 2 && ok; e++) {
				const double *q = mid[e];

				if (!own_covers(p, qy, x, y,
						k < nq ? got[k] : SIZE_MAX, wi,
						n, q)) {
					ok = 0;
					at[0] = q[0];
					at[1] = q[1];
					*l = x->layer;
				}
			}
		}
	}
	free(got);
	free(wi);
	return ok;
}

// Puts an end of way w (its last point if last, else its first) on
// (x, y), entered along x if along_x, else along y: the lattice line
// the way runs on into that end is moved onto the end's, and the first
// corner off that line slid along its run to meet it.  The index of the
// point before the slid run (counted from the start), or -1 if the end
// cannot be so met.
static long align_end(struct way *w, int last, double x, double y, int along_x)
{
	size_t n = w->n;
	int c = along_x ? 1 : 0; // The coordinate fixed along the line.
	double v = along_x ? y : x;
	double line = 0;
	size_t j = 1;
	size_t at = 0;
	double sh[2];

#define IX(j) (last ? n - 1 - (j) : (j))
	if (n < 2) {
		return -1;
	}
	line = w->xy[(2 * IX(1)) + (size_t)c];
	w->xy[2 * IX(0)] = x;
	w->xy[(2 * IX(0)) + 1] = y;
	if (fabs(v - line) < 1e-9) {
		return last ? (long)n - 2 : 0;
	}
	while (j + 1 < n && w->xy[(2 * IX(j + 1)) + (size_t)c] == line) {
		j++;
	}
	if (fabs(v - line) <= (UM / 2) + 1e-9 &&
	    (j + 1 >= n || w->xy[(2 * IX(j)) + (size_t)(1 - c)] ==
				   w->xy[(2 * IX(j + 1)) + (size_t)(1 - c)])) {
		// Off by the rounding of the end to the um of the lattice, the
		// way straight on to its other end or turning square off the
		// line: the line moved onto it, the run off it still across
		// the line.  A run off it at 45 degrees is not moved so but
		// its corner slid along it, as below, to stay at 45 degrees.
		for (size_t i = 1; i <= j; i++) {
			w->xy[(2 * IX(i)) + (size_t)c] = v;
		}
		return last && j + 1 < n ? (long)IX(j + 1) : 0;
	}
	if (j + 1 >= n) {
		return -1; // Straight to the other end, off its line.
	}
	// The corner IX(j) slides along its run from IX(j + 1).
	at = IX(j);
	{
		const double *o = &w->xy[2 * IX(j + 1)];
		const double *q = &w->xy[2 * at];
		double t = (v - line) / (q[c] - o[c]);

		sh[0] = t * (q[0] - o[0]);
		sh[1] = t * (q[1] - o[1]);
	}
	{
		double qx = w->xy[2 * at];
		double qy = w->xy[(2 * at) + 1];

		for (size_t i = 1; i <= j; i++) {
			double *pt = &w->xy[2 * IX(i)];

			if (pt[0] == qx && pt[1] == qy) {
				pt[0] += sh[0];
				pt[1] += sh[1];
			} else {
				pt[c] = v;
			}
		}
	}
	return last ? (long)IX(j + 1) : 0;
#undef IX
}

// Whether way w has no run shorter than SHORT and no two runs meeting
// at an acute angle.
static int way_shape_ok(const struct way *w)
{
	size_t prev = SIZE_MAX; // The point before the last run, if any.
	size_t i = 0;

	while (i < w->n) {
		size_t j = i + 1;
		double ux = 0;
		double uy = 0;

		while (j < w->n && w->xy[2 * j] == w->xy[2 * i] &&
		       w->xy[(2 * j) + 1] == w->xy[(2 * i) + 1]) {
			j++;
		}
		if (j >= w->n) {
			break;
		}
		ux = w->xy[2 * j] - w->xy[2 * i];
		uy = w->xy[(2 * j) + 1] - w->xy[(2 * i) + 1];
		if (hypot(ux, uy) < SHORT - 1e-9) {
			return 0;
		}
		if (prev != SIZE_MAX &&
		    (ux * (w->xy[2 * i] - w->xy[2 * prev])) +
				    (uy * (w->xy[(2 * i) + 1] -
					   w->xy[(2 * prev) + 1])) <
			    -1e-9) {
			return 0;
		}
		prev = i;
		i = j;
	}
	return 1;
}

// Whether no run of way w wider than hw touches pad item i on its
// layer: a neck of width hw into the pad meets the way's wider copper
// only out of that pad.
static int wide_clear(const struct lat *a, const struct way *w, size_t i,
		      double hw)
{
	const struct pcb_item *x = &a->p->it[i];

	for (size_t j = 1; j < w->n; j++) {
		struct pcb_item s;
		double at[2];

		memset(&s, 0, sizeof s);
		s.kind = PCB_SEG;
		s.layer = w->layer[j];
		s.ax = w->xy[(2 * j) - 2];
		s.ay = w->xy[(2 * j) - 1];
		s.bx = w->xy[2 * j];
		s.by = w->xy[(2 * j) + 1];
		s.r = w->wd[j] / 2;
		if (w->layer[j] == w->layer[j - 1] && w->wd[j] > hw + 1e-9 &&
		    pcb_same_layer(&s, x) && pcb_gap(&s, x, at) <= PCB_TOUCH) {
			return 0;
		}
	}
	return 1;
}

// The length of runs i + 1 to j of way w out of the copper of pad item
// x, by steps of at most NECK_STEP, as pcbcheck measures a neck.
static double out_of_pad(const struct pcb_item *x, const struct way *w,
			 size_t i, size_t j)
{
	double len = 0;

	for (size_t k = i + 1; k <= j; k++) {
		const double *q = &w->xy[(2 * k) - 2];
		double l = hypot(q[2] - q[0], q[3] - q[1]);
		size_t m = (size_t)(l / NECK_STEP) + 1;

		for (size_t e = 0; e < m; e++) {
			double u = ((double)e + 0.5) / (double)m;

			if (pcb_disk_gap(x, q[0] + (u * (q[2] - q[0])),
					 q[1] + (u * (q[3] - q[1])),
					 0) > PCB_TOUCH) {
				len += l / (double)m;
			}
		}
	}
	return len;
}

// Whether each track way w lays narrower than its net's width is a
// neck (pcb(5), Widths): it starts in pad item src or ends in pad item
// dst (SIZE_MAX for none), its copper out of that pad no longer than
// rule neck.  Necks out of both ends that meet are one track.
static int necks_ok(const struct lat *a, const struct way *w, size_t src,
		    size_t dst)
{
	const struct pcb *b = &a->p->b;
	double least = b->net[a->net].minwidth;
	size_t i = 0;

	while (i + 1 < w->n) {
		size_t j = i;

		if (w->layer[i] != w->layer[i + 1]) {
			i++;
			continue;
		}
		while (j + 1 < w->n && w->layer[j + 1] == w->layer[i] &&
		       (j == i || w->wd[j + 1] == w->wd[i + 1])) {
			j++;
		}
		if (w->wd[i + 1] < least - 1e-9) {
			int ok = (i == 0 &&
				  out_of_pad(&a->p->it[src], w, i, j) <=
					  b->neck + NECK_STEP) ||
				 (j + 1 == w->n && dst != SIZE_MAX &&
				  out_of_pad(&a->p->it[dst], w, i, j) <=
					  b->neck + NECK_STEP);
			if (!ok) {
				return 0;
			}
		}
		i = j;
	}
	return 1;
}

// Ends way w, whose last run lies on a lattice line beside the middle
// of pad s (along x if along_x) by less than the shortest run at 45
// degrees, in to the middle at width wd: on along the line, a jog off
// it the other way, on along that line, and a jog onto the pad's line,
// each jog at 45 degrees, each run along a line no shorter than the
// shortest laid nor than the way's width, so that neither jog is one a
// way round would take.  Whether the runs fit, the pad entered
// straight past its edge by its width.
static int twin_jog(struct lat *a, struct way *w, const struct pcb_spot *s,
		    int along_x, double wd)
{
	size_t n = w->n;
	int l = w->layer[n - 1];
	double ww = w->wd[n - 1];
	double half = (along_x ? s->w : s->h) / 2;
	// The point the way ends at, along the line and across it.
	double qa = along_x ? w->xy[(2 * n) - 2] : w->xy[(2 * n) - 1];
	double qc = along_x ? w->xy[(2 * n) - 1] : w->xy[(2 * n) - 2];
	double ta = along_x ? s->x : s->y;
	double tc = along_x ? s->y : s->x;
	double u = ta > qa ? 1 : -1; // Toward the pad.
	double e = tc - qc;
	double sg = e > 0 ? 1 : -1;
	static const double off[] = { -1, 2 }; // The first jog, pitches.
	// The runs along the line: no jog between them (pcbcheck(1)).
	double run = fmax(SHORT, ww);
	// The point before, the run from which must go on toward the pad.
	double ba = along_x ? w->xy[(2 * n) - 4] : w->xy[(2 * n) - 3];
	double at[2];

	if (fabs(e) <= (UM / 2) + 1e-9 || fabs(e) > SHORT / M_SQRT2 ||
	    u * (qa - ba) <= 0) {
		return 0;
	}
	for (size_t k = 0; k < sizeof off / sizeof off[0]; k++) {
		double m1 = sg * off[k] * PITCH * UM;
		double m2 = e - m1;
		double pa[4];
		double pc[4];
		double last = 0;

		pa[0] = qa + (u * run);
		pc[0] = qc;
		pa[1] = pa[0] + (u * fabs(m1));
		pc[1] = qc + m1;
		pa[2] = pa[1] + (u * run);
		pc[2] = pc[1];
		pa[3] = pa[2] + (u * fabs(m2));
		pc[3] = tc;
		last = fabs(ta - pa[3]);
		if (fabs(m2) < (SHORT / M_SQRT2) - 1e-9 ||
		    u * (ta - pa[3]) < 0 || last - half < wd - 1e-9 ||
		    (wd < a->w - 1e-9 && last - half > a->p->b.neck)) {
			continue;
		}
		w->n = n;
		for (size_t i = 0; i < 4; i++) {
			way_add(w, along_x ? pa[i] : pc[i],
				along_x ? pc[i] : pa[i], l, ww);
		}
		way_add(w, s->x, s->y, l, wd);
		if (way_fits(a, w, n - 1, at, &l)) {
			return 1;
		}
		l = w->layer[n - 1];
	}
	w->n = n;
	return 0;
}

// Ends way w, which ends at a lattice point on ray r, in to the pad's
// middle at width wd: the way's line moved onto the pad's axis
// (align_end), else, where that leaves a run too short, two jogs
// (twin_jog).  Whether it may so end and the runs moved fit.
static int ray_line(struct lat *a, size_t r, double wd, struct way *w)
{
	const struct ray *y = &a->ray[r];
	struct pcb_spot s = pcb_spot_of(&a->p->cu, y->item);
	int along_x = y->dir == 0 || y->dir == 4;
	double half = (along_x ? s.w : s.h) / 2;
	double run = 0;
	long from = 0;
	double at[2];
	int l = w->layer[w->n - 1];
	size_t n = w->n;
	double *xy = pcb_alloc(2 * n * sizeof *xy);

	memcpy(xy, w->xy, 2 * n * sizeof *xy);
	way_add(w, s.x, s.y, l, wd);
	from = align_end(w, 1, s.x, s.y, along_x);
	if (from < 0 || !way_shape_ok(w)) {
		// Off the pad's line by less than the shortest run at 45
		// degrees, with no corner to slide so far: two jogs.
		w->n = n;
		memcpy(w->xy, xy, 2 * n * sizeof *xy);
		free(xy);
		return twin_jog(a, w, &s, along_x, wd);
	}
	free(xy);
	way_snap(w);
	run = along_x ? fabs(w->xy[(2 * w->n) - 4] - s.x) :
			fabs(w->xy[(2 * w->n) - 3] - s.y);
	if (run - half < wd - 1e-9) {
		return 0; // Straight past the pad's edge by its width.
	}
	if (wd < a->w - 1e-9 && run - half > a->p->b.neck) {
		return 0; // A neck no longer than rule neck.
	}
	return way_fits(a, w, (size_t)from, at, &l);
}

// The first n points of way w, a way of its own.
static struct way way_head(const struct way *w, size_t n)
{
	struct way t = { NULL, NULL, NULL, 0, 0 };

	t.xy = pcb_alloc((2 * n + 1) * sizeof *t.xy);
	t.layer = pcb_alloc((n + 1) * sizeof *t.layer);
	t.wd = pcb_alloc((n + 1) * sizeof *t.wd);
	memcpy(t.xy, w->xy, 2 * n * sizeof *t.xy);
	memcpy(t.layer, w->layer, n * sizeof *t.layer);
	memcpy(t.wd, w->wd, n * sizeof *t.wd);
	t.n = n;
	t.via_end = w->via_end;
	return t;
}

// Ends way w, which ends at a lattice point on ray r, in to the pad's
// middle at width wd, off the lattice: from one of its last corners
// on the ray's layer, the nearest first, a run at 45 degrees onto the
// pad's axis toward the pad, if it is off it, and a run along the axis
// in.  For a way that comes onto the ray heading away from the pad, or
// beside the axis by too little for two jogs.  Whether the runs fit.
static int cut_in(struct lat *a, size_t r, double wd, struct way *w)
{
	const struct ray *y = &a->ray[r];
	struct pcb_spot s = pcb_spot_of(&a->p->cu, y->item);
	int along_x = y->dir == 0 || y->dir == 4;
	double half = (along_x ? s.w : s.h) / 2;
	double sr = y->dir == 0 || y->dir == 2 ? 1 : -1; // Out of the pad.
	double ta = along_x ? s.x : s.y;
	double tc = along_x ? s.y : s.x;
	size_t n = w->n;
	int l = w->layer[n - 1];
	double ww = w->wd[n - 1];

	for (size_t k = n - 1; k-- > 1 && k + CUT_IN >= n - 1;) {
		double pa = along_x ? w->xy[2 * k] : w->xy[(2 * k) + 1];
		double pc = along_x ? w->xy[(2 * k) + 1] : w->xy[2 * k];
		double c = fabs(pc - tc);
		int jog = c > (UM / 2) + 1e-9;
		double qa = jog ? pa - (sr * c) : pa;
		double in = sr * (qa - ta) - half; // Past the pad's edge.
		double at[2];
		int m = l;
		struct way t = { NULL, NULL, NULL, 0, 0 };

		if (w->layer[k + 1] != l || w->layer[k] != l) {
			break;
		}
		if ((jog && c * M_SQRT2 < SHORT - 1e-9) || in < wd - 1e-9 ||
		    (wd < a->w - 1e-9 && in > a->p->b.neck)) {
			continue;
		}
		// The points past corner k given up.
		t = way_head(w, k + 1);
		if (jog) {
			way_add(&t, along_x ? qa : tc, along_x ? tc : qa, l,
				ww);
		}
		way_add(&t, s.x, s.y, l, wd);
		if (t.n == k + 2 + (size_t)jog && way_shape_ok(&t) &&
		    way_fits(a, &t, k, at, &m)) {
			way_free(w);
			*w = t;
			return 1;
		}
		way_free(&t);
	}
	return 0;
}

// Ends way w in to the pad of ray r (ray_line), else off the lattice
// (cut_in).
static int ray_end(struct lat *a, size_t r, double wd, struct way *w)
{
	struct way o = way_head(w, w->n);

	if (ray_line(a, r, wd, w)) {
		way_free(&o);
		return 1;
	}
	way_free(w);
	*w = o;
	a->cut = cut_in(a, r, wd, w);
	return a->cut;
}

// The cell of point (x, y) um of the lattice, or SIZE_MAX.
static size_t cell_at(const struct lat *a, long x, long y)
{
	long i = 0;
	long j = 0;

	if ((x - a->ax) % PITCH || (y - a->ay) % PITCH) {
		return SIZE_MAX;
	}
	i = ((x - a->ax) / PITCH) - a->i0;
	j = ((y - a->ay) / PITCH) - a->j0;
	if (i < 0 || j < 0 || i >= (long)a->W || j >= (long)a->H) {
		return SIZE_MAX;
	}
	return ((size_t)j * a->W) + (size_t)i;
}

// Whether layer m may hold a run at cell k: the layer hint's layer, or
// near an end.
static int layer_ok(const struct lat *a, size_t m, size_t k, double sx,
		    double sy)
{
	if (a->layer < 0 || (int)m == a->layer) {
		return 1;
	}
	return hypot(cx(a, k % a->W) - sx, cy(a, k / a->W) - sy) < NEAR_LAYER;
}

// Whether layer m may hold a run at the cell in column i, row j
// (layer_ok).
static int layer_ok_at(const struct lat *a, size_t m, size_t i, size_t j,
		       double sx, double sy)
{
	if (a->layer < 0 || (int)m == a->layer) {
		return 1;
	}
	return hypot(cx(a, i) - sx, cy(a, j) - sy) < NEAR_LAYER;
}

// Whether the cell in column i, row j lies in the corridor of the
// search (all do without).
static int in_lane_at(const struct lat *a, size_t i, size_t j)
{
	size_t W = (a->W / CS) + 1;

	return !a->lane || a->lane[((j / CS) * W) + (i / CS)];
}

// Of a large window, the corridor the fine search keeps to: a way on a
// lattice of coarse cells, CS cells a side, each free where its middle
// is, from the source's cell (x, y um, on layer l, -1 every one) to a
// cell holding a goal, grown by LANE coarse cells.  None (a->lane NULL)
// if the window is small or no coarse way is found.
static void corridor(struct lat *a, long x, long y, int l)
{
	size_t W = (a->W / CS) + 1;
	size_t H = (a->H / CS) + 1;
	size_t C = W * H;
	size_t LC = a->W * a->H;
	float *g = NULL;
	uint32_t *from = NULL;
	uint8_t *goal = NULL;
	struct heap h = { NULL, 0, 0 };
	size_t src = cell_at(a, x, y);
	size_t found = SIZE_MAX;

	free(a->lane);
	a->lane = NULL;
	if (a->nolane || a->W * a->H < CORRIDOR_MIN || src == SIZE_MAX) {
		return;
	}
	g = pcb_alloc((C * a->L + 1) * sizeof *g);
	from = pcb_alloc((C * a->L + 1) * sizeof *from);
	goal = pcb_alloc(C + 1);
	for (size_t m = 0; m < a->L; m++) {
		for (size_t k = 0; k < LC; k++) {
			size_t n = (m * LC) + k;

			if (!made(a, n)) {
				k += PG - 1 - (n % PG); // Nor a goal.
				continue;
			}
			if (goal_of(a, n)) {
				goal[((k / a->W / CS) * W) + ((k % a->W) / CS)] =
					1;
			}
		}
	}
	for (size_t k = 0; k < C * a->L; k++) {
		g[k] = INFINITY;
		from[k] = UINT32_MAX;
	}
	src = ((src / a->W / CS) * W) + ((src % a->W) / CS);
	for (size_t m = 0; m < a->L; m++) {
		if (l < 0 || (int)m == l) {
			g[(m * C) + src] = 0;
			push(&h, a->dt[src], (m * C) + src);
		}
	}
	while (h.n && found == SIZE_MAX) {
		struct node nd = pop(&h);
		size_t st = nd.s;
		size_t m = st / C;
		size_t c = st % C;
		size_t mid = 0;

		if (nd.f > g[st] + a->dt[c] + 1e-4f) {
			continue;
		}
		if (goal[c]) {
			found = st;
			break;
		}
		for (int d = 0; d < NDIR; d++) {
			long i = (long)(c % W) + DX[d];
			long j = (long)(c / W) + DY[d];
			size_t n = 0;
			size_t ci = 0;
			size_t cj = 0;
			float cost = 0;

			if (i < 0 || j < 0 || i >= (long)W || j >= (long)H) {
				continue;
			}
			n = ((size_t)j * W) + (size_t)i;
			ci = ((size_t)i * CS) + (CS / 2);
			cj = ((size_t)j * CS) + (CS / 2);
			ci = ci >= a->W ? a->W - 1 : ci;
			cj = cj >= a->H ? a->H - 1 : cj;
			if (!goal[n] && blocked(a, m, (cj * a->W) + ci)) {
				continue;
			}
			cost = g[st] +
			       (float)(((d & 1) ? M_SQRT2 : 1) * CS * PITCH *
				       UM * layer_cost(a, m, (cj * a->W) + ci));
			if (cost < g[(m * C) + n]) {
				g[(m * C) + n] = cost;
				from[(m * C) + n] = (uint32_t)st;
				push(&h, cost + a->dt[n], (m * C) + n);
			}
		}
		mid = ((((c / W) * CS) + (CS / 2) >= a->H ?
				a->H - 1 :
				((c / W) * CS) + (CS / 2)) *
		       a->W) +
		      (((c % W) * CS) + (CS / 2) >= a->W ?
			       a->W - 1 :
			       ((c % W) * CS) + (CS / 2));
		for (size_t q = 0; a->L > 1 && q < a->L; q++) {
			float cost = g[st] + (float)VIA_COST;

			if (q != m && cost < g[(q * C) + c] &&
			    via_fits(a, mid)) {
				g[(q * C) + c] = cost;
				from[(q * C) + c] = (uint32_t)st;
				push(&h, cost + a->dt[c], (q * C) + c);
			}
		}
	}
	free(h.v);
	if (found != SIZE_MAX) {
		a->lane = pcb_alloc(C + 1);
		for (size_t st = found; st != UINT32_MAX; st = from[st]) {
			size_t c = st % C;

			for (long j = (long)(c / W) - LANE;
			     j <= (long)(c / W) + LANE; j++) {
				for (long i = (long)(c % W) - LANE;
				     i <= (long)(c % W) + LANE; i++) {
					if (i >= 0 && j >= 0 && i < (long)W &&
					    j < (long)H) {
						a->lane[((size_t)j * W) +
							(size_t)i] = 1;
					}
				}
			}
		}
	}
	free(g);
	free(from);
	free(goal);
}

// The way from the source to state st of the search, its corners only,
// into w.
static void trace(const struct lat *a, size_t st, struct way *w)
{
	size_t LC = a->W * a->H;

	{
		long *px = NULL;
		int *pl = NULL;
		double *pw = NULL; // The width of the run on to the next.
		size_t n = 0;

		for (;;) {
			size_t m = st / LC;
			size_t k = st % LC;
			int how = how_of(a, st);
			long x = a->ax + ((a->i0 + (long)(k % a->W)) * PITCH);
			long y = a->ay + ((a->j0 + (long)(k / a->W)) * PITCH);

			px = pcb_grow(px, (2 * n) + 1, sizeof *px);
			pl = pcb_grow(pl, n, sizeof *pl);
			pw = pcb_grow(pw, n, sizeof *pw);
			px[2 * n] = x;
			px[(2 * n) + 1] = y;
			pw[n] = (how & HOW_STUB) ?
					a->stubw[((size_t)(how & 7) / 2 * a->L) +
						 m] :
					a->w;
			pl[n++] = (int)m;
			if (how & HOW_STUB) {
				px = pcb_grow(px, (2 * n) + 1, sizeof *px);
				pl = pcb_grow(pl, n, sizeof *pl);
				pw = pcb_grow(pw, n, sizeof *pw);
				px[2 * n] = a->ax;
				px[(2 * n) + 1] = a->ay;
				pw[n] = 0;
				pl[n++] = (int)m;
				break;
			}
			if (how >= HOW_VIA) {
				st = ((size_t)(how - HOW_VIA) * LC) + k;
			} else {
				long i = (long)(k % a->W) - DX[how];
				long j = (long)(k / a->W) - DY[how];

				st = (m * LC) + ((size_t)j * a->W) + (size_t)i;
			}
		}
		// Forward, keeping only the corners.
		for (size_t i = n; i-- > 0;) {
			int keep = i == 0 || i + 1 == n || pl[i] != pl[i - 1] ||
				   pl[i] != pl[i + 1] || pw[i] != pw[i - 1];

			if (!keep) {
				long ux = px[2 * i] - px[(2 * i) + 2];
				long uy = px[(2 * i) + 1] - px[(2 * i) + 3];
				long vx = px[(2 * i) - 2] - px[2 * i];
				long vy = px[(2 * i) - 1] - px[(2 * i) + 1];

				keep = (ux * vy) - (uy * vx) != 0;
			}
			if (keep) {
				way_add(w, (double)px[2 * i] * UM,
					(double)px[(2 * i) + 1] * UM, pl[i],
					pw[i]);
			}
		}
		free(px);
		free(pl);
		free(pw);
	}
}

// Makes w the way to state st of the search, in to the middle of ray
// r's pad at width wd if r is not SIZE_MAX, out of the middle of pad
// src; whether it keeps the rules of its shape and its ends fit.
static int finish(struct lat *a, size_t st, size_t r, double wd, size_t src,
		  struct way *w)
{
	struct pcb_spot s = pcb_spot_of(&a->p->cu, src);
	int along_x = 0;
	double run = 0;
	double at[2];
	int l = 0;

	trace(a, st, w);
	if (w->n < 2 || (r != SIZE_MAX && !ray_end(a, r, wd, w))) {
		return 0;
	}
	// A neck out of either pad, and the way's wider copper off it.
	if ((w->wd[1] < a->w - 1e-9 && !wide_clear(a, w, src, w->wd[1])) ||
	    (r != SIZE_MAX && wd < a->w - 1e-9 &&
	     !wide_clear(a, w, a->ray[r].item, wd)) ||
	    !necks_ok(a, w, src, r != SIZE_MAX ? a->ray[r].item : SIZE_MAX)) {
		return 0;
	}
	along_x = w->xy[1] == w->xy[3];
	if (align_end(w, 0, s.x, s.y, along_x) < 0) {
		return 0;
	}
	way_snap(w);
	run = along_x ? fabs(w->xy[2] - s.x) : fabs(w->xy[3] - s.y);
	if (run - ((along_x ? s.w : s.h) / 2) < w->wd[1] - 1e-5) {
		return 0; // Straight past the pad's edge by its width.
	}
	if (!way_shape_ok(w)) {
		return 0;
	}
	if (!way_apart(a->p, &a->qy, a->net, w, at, &l)) {
		// Ways failing at one point in turn: their way there.
		int same = a->nfault && l == a->fl &&
			   fabs(at[0] - a->fat[0]) < PITCH * UM / 2 &&
			   fabs(at[1] - a->fat[1]) < PITCH * UM / 2;

		a->nfault = same ? a->nfault + 1 : 1;
		a->fat[0] = at[0];
		a->fat[1] = at[1];
		a->fl = l;
		return 0;
	}
	return 1;
}

// The cell of the stub out of the source (a->ax, a->ay) along d, n um
// long, on layer m at width wd, if it may end there; else SIZE_MAX.
static size_t stub_at(struct lat *a, size_t m, int d, long n, double wd,
		      int via_out)
{
	size_t LC = a->W * a->H;
	long mx = a->ax;
	long my = a->ay;
	size_t k = cell_at(a, mx + (DX[d] * n), my + (DY[d] * n));
	double at[2];

	if (k != SIZE_MAX && !blocked(a, m, k) &&
	    !(own_of(a, (m * LC) + k) & OWN_PIECE) &&
	    (!via_out || via_fits(a, k)) && !run_slot(a, m, mx, my, d, n) &&
	    run_fits(a, (int)m, (double)mx * UM, (double)my * UM,
		     (double)(mx + (DX[d] * n)) * UM,
		     (double)(my + (DY[d] * n)) * UM, wd, at)) {
		return k;
	}
	return SIZE_MAX;
}

// Whether track of the net's width from the point of cell k on layer l
// touches the source pad: a neck out of it that ends there is followed
// by none on that layer (wide_clear).
static int stub_shut(const struct lat *a, size_t k, size_t l)
{
	const struct pcb_item *x = &a->p->it[a->src];
	struct pcb_item s;
	double at[2];

	memset(&s, 0, sizeof s);
	s.kind = PCB_SEG;
	s.layer = (int)l;
	s.ax = s.bx = cx(a, k % a->W);
	s.ay = s.by = cy(a, k / a->W);
	s.r = a->w / 2;
	return pcb_same_layer(&s, x) && pcb_gap(&s, x, at) <= PCB_TOUCH;
}

// Seeds h with the stub out of the source along d on layer m at width
// wd, n um long, at cell k, shut (HOW_SHUT) if no run may follow it on
// its layer.
static void seed(struct lat *a, struct heap *h, size_t m, int d, long n,
		 size_t k, int via_out, int shut)
{
	size_t LC = a->W * a->H;
	float g = 0;
	struct cpage *c = NULL;

	k += m * LC;
	g = (float)((double)n * UM * layer_cost(a, m, k % LC));
	c = cell_page(a, k);
	c->g[k % PG] = g;
	c->how[k % PG] = (uint8_t)(HOW_STUB | d | (via_out ? 16 : 0) |
				   (shut ? HOW_SHUT : 0));
	push(h, g + h_of(a, k % LC), k);
	a->nseed++;
}

// Seeds h with the stubs out of pad s, the source of the search, at
// their cells: their cost into g and their way into how.  A neck so
// short that track of the net's width after it would touch the pad is
// followed by a via only, and also by the shortest that is not so
// short, if one fits.
static void stubs(struct lat *a, const struct pcb_spot *sp, int via_out,
		  struct heap *h)
{
	struct pnr *p = a->p;
	struct pcb_spot s = *sp;
	// Of a pad heating a small part from a plane, a neck this wide.
	double hs = heat_width(p, a->src, a->w);
	int heat = hs < a->w - 1e-9;
	int ways = pad_ways(&s, heat ? hs : a->w);

	a->nseed = 0;
	// Joined as much as its other pad: no way more out of it.
	if (hs <= 0) {
		return;
	}
	for (int d = 0; d < NDIR; d += 2) {
		long len = stub_len(&s, d, a->w);

		if (!(ways & (d == 0 || d == 4 ? 1 : 2)) ||
		    (via_out > 1 && d != 2 * (via_out - 2))) {
			continue;
		}
		for (size_t m = 0; m < a->L; m++) {
			int ok = s.layer < 0 || s.layer == (int)m;
			size_t k = SIZE_MAX;
			double wd = a->w;
			long top = 0; // The longest the stub may be.
			int shut = 0;

			// At the width of the net, else a neck, as wide as
			// fits, no longer than rule neck; of a heating pad
			// a neck as wide as hs, out past the pad by more
			// than half the net's width, so that what follows at
			// the net's width keeps off the pad.
			for (int t = heat; t < NECKS && ok; t++) {
				long l0 = t ? stub_len(&s, d, wd) : len;
				long l1 =
					t ? out_len(&s, d, 0) +
							(long)(p->b.neck / UM) :
					    len;

				// A via of its own: the stub at the net's width
				// runs on until the via fits at its end.
				if (via_out && !t) {
					l1 += (long)(PNR_VIA_OUT / UM);
				}

				wd = heat ? hs :
				     t	  ? fmax(a->w / (1 << t), a->neck) :
					    a->w;
				if (t) {
					l0 = stub_len(&s, d, wd);
				}
				if (heat && !via_out) {
					l0 = (long)fmax(
						(double)l0,
						(double)stub_len(&s, d,
								 (a->w / 2) +
									 UM));
				}
				top = l1;
				for (long ln = l0; ln <= l1; ln += PITCH) {
					k = stub_at(a, m, d, ln, wd, via_out);
					if (k != SIZE_MAX) {
						len = ln;
						break;
					}
				}
				if (k != SIZE_MAX || heat ||
				    (t && wd <= a->neck)) {
					break;
				}
			}
			ok = ok && k != SIZE_MAX;
			if (!ok) {
				continue;
			}
			a->stubw[((size_t)d / 2 * a->L) + m] = wd;
			shut = wd < a->w - 1e-9 && !via_out &&
			       stub_shut(a, k, m);
			seed(a, h, m, d, len, k, via_out, shut);
			for (long ln = len + PITCH; shut && ln <= top;
			     ln += PITCH) {
				size_t e = stub_at(a, m, d, ln, wd, via_out);

				if (e != SIZE_MAX && !stub_shut(a, e, m)) {
					seed(a, h, m, d, ln, e, via_out, 0);
					break;
				}
			}
		}
	}
}

// The distance in mm from cell k to (x, y), octile.
static float cell_dist(const struct lat *a, size_t k, double x, double y)
{
	double dx = fabs(cx(a, k % a->W) - x);
	double dy = fabs(cy(a, k / a->W) - y);

	return (float)(fmax(dx, dy) + ((M_SQRT2 - 1) * fmin(dx, dy)));
}

static int own_bars(const struct lat *a, size_t st, size_t n);

// Whether the search may not step from state e to state c, which is
// next to it in direction d + 4 (d NDIR: a via), as it barred it.
static int live_bars(struct lat *a, size_t e, size_t c, int d)
{
	if (own_bars(a, e, c)) {
		return 1;
	}
	if (d == NDIR) {
		return 0;
	}
	(void)blocked(a, c / (a->W * a->H), c % (a->W * a->H));
	return band_of(a, c) && slot(a, e, c, (d + 4) % NDIR);
}

// The goal cells a way from pad s, the source, may reach: those whose
// cells joined by steps to a free neighbour on a layer and by vias, each
// on a layer the search may take there or a stub's, which hold every
// way's cells, take in a stub or more than LIVE_MOST cells; of cells
// a way within the bound may pass.  Each is worked out nearest the
// source first, to meet a stub soon.  The rest are marked in nofin.
static size_t goals_live(struct lat *a, const struct pcb_spot *s, int via_out)
{
	enum { NOW = 1, STUB, LIVE, DEAD };
	size_t LC = a->W * a->H;
	uint8_t *in = pcb_alloc(a->N + 1);
	struct heap st = { NULL, 0, 0 };
	size_t *got = NULL;
	size_t live = 0;
	struct heap h = { NULL, 0, 0 };

	stubs(a, s, via_out, &h);
	for (size_t q = 0; q < h.n; q++) {
		in[h.v[q].s] = STUB;
	}
	for (size_t z = 0; z < a->N; z++) {
		size_t ngot = 0;
		int ok = 0;

		if (!made(a, z)) {
			z |= PG - 1; // Nor a goal.
			continue;
		}
		if (nofin_of(a, z)) {
			continue; // A goal no way ends at.
		}
		if (!goal_of(a, z) || in[z] == LIVE || in[z] == DEAD) {
			live += goal_of(a, z) && in[z] == LIVE;
			continue;
		}
		ok = in[z] == STUB;
		st.n = 0;
		push(&st, 0, z);
		got = pcb_grow(got, ngot, sizeof *got);
		got[ngot++] = z;
		in[z] = NOW;
		while (st.n && !ok) {
			size_t c = pop(&st).s;
			size_t m = c / LC;
			size_t k = c % LC;
			long i = (long)(k % a->W);
			long j = (long)(k / a->W);

			for (int d = 0; d <= NDIR && !ok; d++) {
				for (size_t l = 0;
				     l < (d < NDIR ? 1 : a->L) && !ok; l++) {
					size_t e = 0;

					if (d < NDIR &&
					    (i + DX[d] < 0 || j + DY[d] < 0 ||
					     i + DX[d] >= (long)a->W ||
					     j + DY[d] >= (long)a->H)) {
						continue;
					}
					e = d < NDIR ?
						    (m * LC) +
							    ((size_t)(j +
								      DY[d]) *
							     a->W) +
							    (size_t)(i +
								     DX[d]) :
						    (l * LC) + k;
					if (in[e] == NOW || in[e] == DEAD ||
					    (d == NDIR &&
					     (l == m || !via_fits(a, k))) ||
					    blocked(a, e / LC, e % LC) ||
					    live_bars(a, e, c, d) ||
					    cell_dist(a, e % LC, s->x, s->y) +
							    h_of(a, e % LC) >
						    a->bound ||
					    (in[e] != STUB &&
					     !layer_ok(a, e / LC, e % LC, s->x,
						       s->y))) {
						continue;
					}
					if (in[e] == STUB || in[e] == LIVE ||
					    ngot >= LIVE_MOST) {
						ok = 1;
						break;
					}
					in[e] = NOW;
					push(&st,
					     cell_dist(a, e % LC, s->x, s->y),
					     e);
					got = pcb_grow(got, ngot, sizeof *got);
					got[ngot++] = e;
				}
			}
		}
		for (size_t q = 0; q < ngot; q++) {
			in[got[q]] = ok ? LIVE : DEAD;
		}
		// z; the goals after it among its cells count in turn.
		live += ok ? 1 : 0;
	}
	for (size_t z = 0; z < a->N; z++) {
		if (!made(a, z)) {
			z |= PG - 1; // Nor a goal.
			continue;
		}
		if (goal_of(a, z) && in[z] == DEAD) {
			cell_page(a, z)->nofin[z % PG] = 1;
		}
	}
	free(h.v);
	free(st.v);
	free(got);
	free(in);
	return live;
}

// ---- The bound from below

// Whether box c (x0 y0 x1 y1) lies inside the outline of pour o: its
// corners inside, no side of the outline meeting it.
static int box_in_pour(const struct pcb_pour *o, const double c[4])
{
	double at[2];

	for (int k = 0; k < 4; k++) {
		if (!pcb_in_poly(o->xy, o->n, c[(k & 1) ? 2 : 0],
				 c[(k & 2) ? 3 : 1])) {
			return 0;
		}
	}
	for (size_t e = 0; e < o->n; e++) {
		if (pcb_seg_box(&o->xy[2 * e], &o->xy[2 * ((e + 1) % o->n)], c,
				at) <= 0) {
			return 0;
		}
	}
	return 1;
}

// The x (mm) of column i of the lattice of the bound from below.
static double lb_x(const struct lat *a, long i)
{
	return (double)(a->ax + ((a->lbd->i0 + i) * PITCH)) * UM;
}

static double lb_y(const struct lat *a, long j)
{
	return (double)(a->ay + ((a->lbd->j0 + j) * PITCH)) * UM;
}

// Each coarse cell's bits of lbound free fit in half a byte.
typedef char lb_fits[LB_ALL <= 0xf && LB_ALL < LB_ON ? 1 : -1];

// The cells of entry u of lbound free v, as bits.
static unsigned lb_cells(const uint8_t *v, size_t u)
{
	return (v[u / 2] >> ((u % 2) * 4)) & 0xfU;
}

// Adds cells f, as bits, to entry u of lbound free v.
static void lb_add(uint8_t *v, size_t u, unsigned f)
{
	v[u / 2] = (uint8_t)(v[u / 2] | (f << ((u % 2) * 4)));
}

// Works out of coarse cell q of the bound from below the cells (bit e
// for cell e, row by row) a track of the search may pass on each layer,
// into lbd->free, and those a via of it may fit at, into lbd->k: all
// but where an item of another net's copper, or a hole, comes as near
// as cell_test, and fits for a via, find; the bits of the vias.
static unsigned lb_blocked(struct lat *a, size_t q)
{
	struct pnr *p = a->p;
	const struct pcb *b = &p->b;
	struct lbound *d = a->lbd;
	size_t lwh = d->lw * d->lh;
	long i0 = (long)((q % d->lw) * LB_Q);
	long j0 = (long)((q / d->lw) * LB_Q);
	long i1 = i0 + LB_Q - 1 < (long)d->W ? i0 + LB_Q - 1 : (long)d->W - 1;
	long j1 = j0 + LB_Q - 1 < (long)d->H ? j0 + LB_Q - 1 : (long)d->H - 1;
	double x = (lb_x(a, i0) + lb_x(a, i1)) / 2;
	double y = (lb_y(a, j0) + lb_y(a, j1)) / 2;
	// Every cell of it within rho of its middle.
	double rho =
		hypot(lb_x(a, i1) - lb_x(a, i0), lb_y(a, j1) - lb_y(a, j0)) / 2;
	double hw = a->w / 2;
	double vr = b->via_dia / 2;
	double r = p->cu.reach + fmax(hw, vr) + MARGIN + 0.01 + rho;
	const double c[4] = { x - r, y - r, x + r, y + r };
	unsigned long all = (1UL << a->L) - 1;
	// Of each cell, the layers blocked there.
	unsigned long bad[LB_Q * LB_Q] = { 0 };
	unsigned vias = 0; // The cells no via fits at.
	size_t n = 0;

	if (d->k[q]) {
		return d->k[q] & LB_ALL;
	}
	n = query(p, &a->qy, c);
	for (size_t k = 0; k < n; k++) {
		const struct pcb_item *o = &p->it[a->qy.got[k]];
		unsigned long on = o->layer < 0 ? all : 1UL << o->layer;
		double cl = 0;

		cl = clear_of(b, o->net, a->net, o->kind == PCB_PAD) + MARGIN;
		for (size_t e = 0; e < LB_Q * LB_Q; e++) {
			long ii = i0 + (long)(e % LB_Q);
			long jj = j0 + (long)(e / LB_Q);
			double px = lb_x(a, ii);
			double py = lb_y(a, jj);
			// From the middle of o's hole, if any, less its radius.
			double gh = hypot(px - ((o->ax + o->bx) / 2),
					  py - ((o->ay + o->by) / 2)) -
				    (o->drill / 2);
			double g = 0;

			if (ii > i1 || jj > j1) {
				continue; // Off the window.
			}
			// As fits, of any net: a via's hole near a hole.
			if (o->drill > 0 &&
			    gh - (b->via_drill / 2) <
				    fmin(b->viadrillgap, b->drillgap) +
					    MARGIN) {
				vias |= 1U << e;
			}
			if (o->net == a->net && a->net >= 0) {
				continue;
			}
			g = pt_dist(o, px, py);
			// As fits.
			vias |= g - vr < cl ? 1U << e : 0;
			// As cell_test.
			if ((bad[e] & on) == on) {
				continue;
			}
			if (g - hw < cl) {
				bad[e] |= on;
			}
			if (o->drill > 0 &&
			    gh - hw < pcb_hole_rule(b, o) + MARGIN) {
				bad[e] = all;
			}
		}
	}
	for (size_t m = 0; m < a->L; m++) {
		unsigned f = 0;

		for (size_t e = 0; e < LB_Q * LB_Q; e++) {
			long ii = i0 + (long)(e % LB_Q);
			long jj = j0 + (long)(e / LB_Q);

			f |= ii > i1 || jj > j1 || ((bad[e] >> m) & 1) ?
				     0 :
				     1U << e;
		}
		lb_add(d->free, (m * lwh) + q, f);
	}
	d->k[q] = (uint8_t)(LB_ON | (~vias & LB_ALL));
	return d->k[q] & LB_ALL;
}

// The cells of coarse cell q of the bound from below a track of the
// search may pass on layer m (lb_blocked), every one where m is poured
// (taken free of copper).
static unsigned lb_free(struct lat *a, size_t q, size_t m, const int *poured)
{
	const struct lbound *d = a->lbd;

	if (poured[m]) {
		return LB_ALL;
	}
	if (!d->k[q]) {
		(void)lb_blocked(a, q);
	}
	return lb_cells(d->free, (m * d->lw * d->lh) + q);
}

// The cells of column c of cells f, bits as lbd->free, bit r for row r.
static unsigned lb_col(unsigned f, int c)
{
	unsigned r = 0;

	for (int t = 0; t < LB_Q; t++) {
		r |= ((f >> ((t * LB_Q) + c)) & 1) << t;
	}
	return r;
}

// Whether a step of a way from a cell of fu to one of fv, bits of cells
// as lbd->free, the coarse cell of fv in direction dd of that of fu,
// may be taken: one of each next to each other.
static int lb_step(unsigned fu, unsigned fv, int dd)
{
	const unsigned row = (1U << LB_Q) - 1;
	unsigned u = 0;
	unsigned v = 0;

	if (DX[dd] && DY[dd]) { // Corner to corner.
		int ue = ((DY[dd] > 0 ? LB_Q - 1 : 0) * LB_Q) +
			 (DX[dd] > 0 ? LB_Q - 1 : 0);
		int ve = ((DY[dd] > 0 ? 0 : LB_Q - 1) * LB_Q) +
			 (DX[dd] > 0 ? 0 : LB_Q - 1);

		return ((fu >> ue) & (fv >> ve) & 1) != 0;
	}
	if (DX[dd]) { // Side by side, along columns.
		u = lb_col(fu, DX[dd] > 0 ? LB_Q - 1 : 0);
		v = lb_col(fv, DX[dd] > 0 ? 0 : LB_Q - 1);
	} else { // Along rows.
		u = (fu >> ((DY[dd] > 0 ? LB_Q - 1 : 0) * LB_Q)) & row;
		v = (fv >> ((DY[dd] > 0 ? 0 : LB_Q - 1) * LB_Q)) & row;
	}
	return ((u | (u << 1) | (u >> 1)) & v) != 0;
}

// Whether the two straight steps round a corner from coarse cell q of
// the bound from below on layer m to its neighbour in diagonal
// direction dd may be taken (lb_step), by either corner.
static int lb_round(struct lat *a, size_t q, size_t m, int dd,
		    const int *poured)
{
	const struct lbound *d = a->lbd;
	long lw = (long)d->lw;
	long i = (long)(q % d->lw);
	long j = (long)(q / d->lw);
	unsigned fu = lb_free(a, q, m, poured);
	unsigned fw = lb_free(a, (size_t)(((j + DY[dd]) * lw) + i + DX[dd]), m,
			      poured);
	// The corner along x, then that along y, and the directions to
	// them and from them on.
	const size_t c[2] = { (size_t)((j * lw) + i + DX[dd]),
			      (size_t)(((j + DY[dd]) * lw) + i) };
	const int dx = DX[dd] > 0 ? 0 : 4;
	const int dy = DY[dd] > 0 ? 2 : 6;

	for (int t = 0; t < 2; t++) {
		unsigned fc = lb_free(a, c[t], m, poured);

		if (lb_step(fu, fc, t ? dy : dx) &&
		    lb_step(fc, fw, t ? dx : dy)) {
			return 1;
		}
	}
	return 0;
}

// The least a way of the search on from the cell of state st can cost
// to a goal, as lower works it out.
static float lb_of(const struct lat *a, size_t st)
{
	const struct lbound *d = a->lbd;
	size_t LC = a->W * a->H;
	size_t k = st % LC;
	size_t i = (size_t)(a->i0 - d->i0) + (k % a->W);
	size_t j = (size_t)(a->j0 - d->j0) + (k / a->W);

	return d->lb[((st / LC) * d->lw * d->lh) + ((j / LB_Q) * d->lw) +
		     (i / LB_Q)];
}

// Whether no way from the source within the bound passes a coarse cell
// whose middle is ox, oy from it along x, y and which costs f on: one
// there runs at least as far as its cell, s a side.
static int lb_far(float f, double ox, double oy, double s, const struct lat *a)
{
	return f + fmax(ox, oy) + ((M_SQRT2 - 1) * fmin(ox, oy)) - (2 * s) >
	       a->bound + 0.01;
}

// A queue of buckets (lower): states s by key f, bucket by bucket of
// keys w wide from lo, those of a bucket in any order; one pushed below
// the bucket taken from goes into it.
struct bq {
	struct heap *b;
	size_t nb, cur, n;
	double lo, w;
};

static void bq_push(struct bq *q, float f, size_t s)
{
	double t = ((double)f - q->lo) / q->w;
	size_t i = t <= (double)q->cur	    ? q->cur :
		   t >= (double)(q->nb - 1) ? q->nb - 1 :
					      (size_t)t;
	struct heap *h = &q->b[i];

	if (h->n == h->cap) {
		h->cap = h->cap ? 2 * h->cap : 64;
		h->v = realloc(h->v, h->cap * sizeof *h->v);
		if (!h->v) {
			pcb_die("pnr: out of memory");
		}
	}
	h->v[h->n].f = f;
	h->v[h->n++].s = (uint32_t)s;
	q->n++;
}

static struct node bq_pop(struct bq *q)
{
	while (!q->b[q->cur].n) {
		// Done with: no state is pushed below the bucket taken from.
		free(q->b[q->cur].v);
		q->b[q->cur].v = NULL;
		q->b[q->cur].cap = 0;
		q->cur++;
	}
	q->n--;
	return q->b[q->cur].v[--q->b[q->cur].n];
}

// Works out the bound from below of the window of the search, a->lbd:
// the least a way from the source at (sx, sy) can cost on from each
// coarse cell (LB_Q cells a side) of the window and layer to a goal,
// INFINITY where no way within the bound passes.  From the coarse
// cells of the goals, by steps from coarse cell to coarse cell,
// straight or diagonal, at the least the layer costs, where a cell of
// the one a track may pass (lb_blocked) is next to one of the other, a
// diagonal step also where the two straight steps round a corner may
// be taken; and by vias at a cell a via may fit at and a track may pass
// on both layers.  The cells of the stubs, the n states of seeds, are
// taken free; goals where a track may not pass, or which no way reaches
// (nofin), left out.  A layer that a pour of another net covers in all
// of the window, while another layer has none, costs PLANE_COST times
// more and is taken as free of copper.  A run of a way on one layer may
// come out shorter on the coarse cells than on the lattice by up to a
// few cells: taken off the via that ends it, or off the goal.
static void lower(struct lat *a, double sx, double sy, const struct node *seeds,
		  size_t n)
{
	struct pnr *p = a->p;
	const struct pcb *b = &p->b;
	struct lbound *d = a->lbd;
	size_t lwh = 0;
	const double s = LB_Q * PITCH * UM;
	const double in = b->edge + (a->w / 2);
	// The part of the window a pour may cover, the rest by the edge.
	const double win[4] = { fmax(lb_x(a, 0), b->board[0] + in),
				fmax(lb_y(a, 0), b->board[1] + in),
				fmin(lb_x(a, (long)d->W - 1), b->board[2] - in),
				fmin(lb_y(a, (long)d->H - 1),
				     b->board[3] - in) };
	// Of each layer, the least a mm of track costs, how much shorter a
	// run on it may come out, whether a pour of another net covers win.
	double *cost = pcb_alloc((a->L + 1) * sizeof *cost);
	double *slack = pcb_alloc((a->L + 1) * sizeof *slack);
	int *poured = pcb_alloc((a->L + 1) * sizeof *poured);
	int bare = 0; // Whether a layer has no pour of another net in win.
	size_t LC = a->W * a->H;
	struct bq h = { NULL, 0, 0, 0, -VIA_COST - 1, 0.02 };
	// Of each column and row of coarse cells, how far its middle is
	// from the source along x and along y.
	double *ox = NULL;
	double *oy = NULL;

	d->lw = (d->W + LB_Q - 1) / LB_Q;
	d->lh = (d->H + LB_Q - 1) / LB_Q;
	lwh = d->lw * d->lh;
	if (!d->lb) {
		d->wait = LB_AFTER;
		d->lb = pcb_alloc((a->L * lwh + 1) * sizeof *d->lb);
		d->k = pcb_alloc(lwh + 1);
		d->free = pcb_alloc((a->L * lwh / 2) + 1);
	}
	d->on = 1;
	d->stale = 0;
	for (size_t t = 0; t < n; t++) {
		size_t k = seeds[t].s % LC;
		size_t i = k % a->W;
		size_t j = k / a->W;
		size_t q = ((j / LB_Q) * d->lw) + (i / LB_Q);

		(void)lb_blocked(a, q);
		lb_add(d->free, ((seeds[t].s / LC) * lwh) + q,
		       1U << (((j % LB_Q) * LB_Q) + (i % LB_Q)));
	}
	for (size_t m = 0; m < a->L; m++) {
		int any = 0;

		for (size_t r = 0; r < b->npour; r++) {
			const struct pcb_pour *o = &b->pour[r];

			if (o->net == a->net || o->layer != (int)m) {
				continue;
			}
			any |= o->box[0] <= win[2] && o->box[2] >= win[0] &&
			       o->box[1] <= win[3] && o->box[3] >= win[1];
			poured[m] |= win[0] < win[2] && win[1] < win[3] &&
				     box_in_pour(o, win);
		}
		bare |= !any;
	}
	for (size_t m = 0; m < a->L; m++) {
		double c = m == 0	      ? 1 :
			   m + 1 == b->nlayer ? BACK_COST :
						INNER_COST;

		poured[m] &= bare;
		cost[m] = poured[m] ? c * PLANE_COST : c;
		// Free of copper: off by the cells' offsets from their
		// middles only; else, round copper, by a few cells more.
		slack[m] = poured[m] ? (LB_Q - 1) * PITCH * UM * M_SQRT2 :
				       3 * M_SQRT2 * s;
		if (cost[m] * slack[m] > VIA_COST) {
			cost[m] = VIA_COST / slack[m];
		}
	}
	for (size_t u = 0; u < a->L * lwh; u++) {
		d->lb[u] = INFINITY;
	}
	ox = pcb_alloc((d->lw + 1) * sizeof *ox);
	oy = pcb_alloc((d->lh + 1) * sizeof *oy);
	for (size_t i = 0; i < d->lw; i++) {
		ox[i] = fabs(lb_x(a, (long)((i * LB_Q) + (LB_Q / 2))) - sx);
	}
	for (size_t j = 0; j < d->lh; j++) {
		oy[j] = fabs(lb_y(a, (long)((j * LB_Q) + (LB_Q / 2))) - sy);
	}
	h.nb = (size_t)((a->bound - h.lo) / h.w) + 2;
	h.b = pcb_alloc(h.nb * sizeof *h.b);
	for (size_t z = 0; z < a->N; z++) {
		size_t k = 0;
		size_t m = 0;
		size_t u = 0;
		float f = 0;
		unsigned e = 0;

		if (!made(a, z)) {
			z |= PG - 1; // Nor a goal.
			continue;
		}
		k = z % LC;
		m = z / LC;
		u = (m * lwh) + ((k / a->W / LB_Q) * d->lw) +
		    ((k % a->W) / LB_Q);
		f = (float)(-slack[m] * cost[m]);
		// Its cell, of the coarse cell, as bits of lbd->free.
		e = 1U << ((((k / a->W) % LB_Q) * LB_Q) + ((k % a->W) % LB_Q));

		// Not where no track may pass (but a stub's): no way comes.
		if (goal_of(a, z) && !nofin_of(a, z) && d->lb[u] > f &&
		    (lb_free(a, u % lwh, m, poured) & e)) {
			d->lb[u] = f;
			bq_push(&h, f, u);
		}
	}
	while (h.n) {
		struct node nd = bq_pop(&h);
		size_t u = nd.s;
		size_t m = u / lwh;
		size_t q = u % lwh;
		size_t i = q % d->lw;
		size_t j = q / d->lw;
		unsigned fu = 0;
		unsigned vs = 0;

		// Not on where no way from the source within the bound
		// passes: one there runs at least as far as its cell.
		if (nd.f > d->lb[u] || lb_far(d->lb[u], ox[i], oy[j], s, a)) {
			continue;
		}
		fu = lb_free(a, q, m, poured);
		for (int dd = 0; fu && dd < NDIR; dd++) {
			long ni = (long)i + DX[dd];
			long nj = (long)j + DY[dd];
			size_t v = 0;
			float f = 0;
			unsigned fv = 0;

			if (ni < 0 || nj < 0 || ni >= (long)d->lw ||
			    nj >= (long)d->lh) {
				continue;
			}
			v = (m * lwh) + ((size_t)nj * d->lw) + (size_t)ni;
			f = d->lb[u] +
			    (float)(((dd & 1) ? M_SQRT2 : 1) * s * cost[m]);
			if (!(f < d->lb[v])) {
				continue;
			}
			fv = lb_free(a, v % lwh, m, poured);
			if (!lb_step(fu, fv, dd) &&
			    !((dd & 1) && lb_round(a, q, m, dd, poured))) {
				continue;
			}
			d->lb[v] = f;
			if (!lb_far(f, ox[ni], oy[nj], s, a)) {
				bq_push(&h, f, v);
			}
		}
		vs = lb_blocked(a, q) & fu;
		for (size_t l = 0; vs && l < a->L; l++) {
			size_t v = (l * lwh) + q;
			// The run on layer l before the via ends there.
			float f = d->lb[u] +
				  (float)(VIA_COST - (slack[l] * cost[l]));

			if (l != m && f < d->lb[v] &&
			    (vs & lb_free(a, q, l, poured))) {
				d->lb[v] = f;
				bq_push(&h, f, v);
			}
		}
	}
	for (size_t t = 0; t < h.nb; t++) {
		free(h.b[t].v);
	}
	free(h.b);
	free(ox);
	free(oy);
	free(cost);
	free(slack);
	free(poured);
}

// Whether the bound from below takes the cell of state st free, as the
// cell of a stub (lower).
static int lb_seeded(const struct lat *a, size_t st)
{
	const struct lbound *d = a->lbd;
	size_t LC = a->W * a->H;
	size_t k = st % LC;
	size_t i = k % a->W;
	size_t j = k / a->W;
	size_t q = ((j / LB_Q) * d->lw) + (i / LB_Q);

	return (lb_cells(d->free, ((st / LC) * d->lw * d->lh) + q) >>
		(((j % LB_Q) * LB_Q) + (i % LB_Q))) &
	       1;
}

// Whether the search bounds from below (lower).
static int lb_use(const struct lat *a)
{
	return a->lbd->on && !a->npours;
}

// The least a way of the search out of the source costs by the bound
// from below: of its stubs, the n states of st.
static float lb_least(const struct lat *a, const struct node *st, size_t n)
{
	float f = INFINITY;

	for (size_t q = 0; q < n; q++) {
		f = fminf(f, g_of(a, st[q].s) + lb_of(a, st[q].s));
	}
	return f;
}

// Whether no way of the search out of the source within the bound
// reaches a goal of the window, by the bound from below: its stubs, the
// n states of st, each cost more on.
static int lb_shut(const struct lat *a, const struct node *st, size_t n)
{
	for (size_t q = 0; q < n; q++) {
		size_t z = st[q].s;

		if (g_of(a, z) + lb_of(a, z) <= a->bound + LB_EPS) {
			return 0;
		}
	}
	return 1;
}

// Whether the search may not go from state st to state n, which comes
// back onto the copper it leaves: a pad or via of the source's piece,
// or a track of it, but from copper of the piece, along it; or which
// runs over a pad of its net off the source's piece but at a goal: on
// past a pad of the target it joins (more copper than joins them), or
// over a pad of another piece, which it would leave as a way may not
// leave a pad (pcb_exit).
static int own_bars(const struct lat *a, size_t st, size_t n)
{
	int o = own_of(a, n);

	return (o & OWN_PIECE) ||
	       ((o & OWN_TRACK) &&
		!(own_of(a, st) & (OWN_PAD | OWN_TRACK | OWN_PIECE))) ||
	       ((o & OWN_OFF) && !goal_of(a, n));
}

// Searches the way from pad item src to the goals; whether found, into
// w; via_out as via_hinted gives it, -1 to search again without the
// corridor, -2 again blocked where way after way failed (a->fat).
// Each step taken counts against the budget.  Not inlined in try_join,
// its one caller: so its loop is compiled as its own, which runs a
// sixth faster than within try_join.
static int search(struct lat *a, size_t src, int via_out, struct way *w)
	__attribute__((noinline));
static int search(struct lat *a, size_t src, int via_out, struct way *w)
{
	struct pnr *p = a->p;
	struct pcb_spot s = pcb_spot_of(&p->cu, src);
	size_t LC = a->W * a->H;
	struct heap h = { NULL, 0, 0 };
	long mx = a->ax;
	long my = a->ay;
	size_t found = SIZE_MAX;
	long limit = a->N * 4 < 30000000 ? (long)(a->N * 4) + 100000 : 30000000;
	int all = 1; // Whether it took every step it could.
	long left = p->jleft;
	int border = 0; // Whether one from a cell on the border.
	// The first way found cut in to a pad (cut_in), its cell and cost:
	// taken where none ends otherwise sooner.
	struct way cw = { NULL, NULL, NULL, 0, 0 };
	size_t cst = SIZE_MAX;
	float cf = INFINITY;
	long pops = 0; // Its steps, until it bounds from below.
	struct node *seeds = NULL; // Its stubs.
	size_t nseeds = 0;

	for (size_t i = 0; i < a->nmade; i++) {
		page_clear(a->pg[a->made[i]]);
	}
	a->nfault = 0;
	stubs(a, &s, via_out, &h);
	nseeds = h.n;
	seeds = pcb_alloc((nseeds + 1) * sizeof *seeds);
	memcpy(seeds, h.v, nseeds * sizeof *seeds);
	// Worked out with other stubs: again.
	for (size_t t = 0; a->lbd->on && t < nseeds; t++) {
		if (!lb_seeded(a, seeds[t].s)) {
			a->lbd->on = 0;
		}
	}
	if (lb_use(a) && lb_shut(a, seeds, nseeds)) {
		a->lbd->dead = 1;
		h.n = 0;
		all = 0;
	} else {
		corridor(a, mx, my, s.layer);
	}
	while (h.n && found == SIZE_MAX) {
		struct node nd = pop(&h);
		size_t st = nd.s;
		size_t m = st / LC;
		size_t k = st - (m * LC);
		size_t cj = k / a->W;
		size_t ci = k - (cj * a->W);
		float hk = h_at(a, ci, cj);
		float gs = g_of(a, st); // The search writes no g of st on.
		int how = how_of(a, st);
		int dir = how < HOW_VIA			      ? how :
			  (how & HOW_STUB) && how != HOW_NONE ? (how & 7) :
								-1;
		int must_via = how != HOW_NONE && (how & HOW_STUB) &&
			       (how & 16);
		// A stub no run may follow on its layer (stubs).
		int shut = how != HOW_NONE && (how & HOW_STUB) &&
			   (how & HOW_SHUT);

		if (lb_use(a)) {
			hk = fmaxf(hk, lb_of(a, st));
		}
		if (nd.f > gs + hk + 1e-4f) {
			continue;
		}
		// Long: from here on bounded from below too (lower), and not on
		// from where no way within the bound can end.
		// Goals given up since: again, but after four times as many
		// steps as before where that raised it at the stubs by less
		// than a mm.
		if (!a->npours &&
		    ++pops > (a->lbd->on ? a->lbd->wait : LB_AFTER) &&
		    (!a->lbd->on || a->lbd->stale)) {
			int again = a->lbd->on;
			float was = again ? lb_least(a, seeds, nseeds) : 0;

			pops = 0;
			lower(a, s.x, s.y, seeds, nseeds);
			if (lb_shut(a, seeds, nseeds)) {
				a->lbd->dead = 1;
				all = 0;
				break; // No way within the bound.
			}
			if (again && lb_least(a, seeds, nseeds) < was + 1) {
				a->lbd->wait *= 4;
			}
		}
		if (lb_use(a) && gs + lb_of(a, st) > a->bound + LB_EPS) {
			continue;
		}
		if (nd.f >= cf) {
			break;
		}
		if (nd.f > a->bound) {
			all = 0;
			break; // No way within the bound.
		}
		if (++p->steps > p->budget || limit-- < 0 || --p->jleft < 0) {
			all = 0;
			break;
		}
		// Every goal tried and failed: none is left to find.
		if (!a->live && !a->npours) {
			all = 0;
			break;
		}
		border |= ci == 0 || cj == 0 || ci + 1 == a->W ||
			  cj + 1 == a->H;
		// Way after way failing at one point: blocked there, again
		// (try_join).
		if (a->nfault >= FAULTS) {
			break;
		}
		if (!must_via && goal_of(a, st) == 2) {
			if (finish(a, st, SIZE_MAX, 0, src, w)) {
				found = st;
				break;
			}
			way_free(w);
			cell_page(a, st)->goal[st % PG] = 0;
			a->live--;
			a->lbd->stale++;
		}
		if (!must_via && goal_of(a, st) == 1 && nofin_of(a, st)) {
			// Not live (goals_live).
			cell_page(a, st)->goal[st % PG] = 0;
		}
		if (!must_via && goal_of(a, st) == 1) {
			size_t r = ray_at(a, k, (int)m);
			int ok = 0;
			// Into a pad heating a small part from a plane, a
			// neck this wide.
			double hw = r < a->nray ? a->ray[r].hw : a->w;
			int heat = hw < a->w - 1e-9;

			for (int t = heat; r < a->nray && t < NECKS && !ok;
			     t++) {
				double fwd =
					heat ? hw :
					t    ? fmax(a->w / (1 << t), a->neck) :
					       a->w;

				way_free(w);
				a->cut = 0;
				ok = finish(a, st, r, fwd, src, w);
				if (ok && a->cut) {
					ok = 0;
					if (cst == SIZE_MAX) {
						cw = *w;
						cst = st;
						cf = gs + (float)CUT_COST;
						memset(w, 0, sizeof *w);
					}
				}
				if (heat || (t && fwd <= a->neck)) {
					break;
				}
			}
			if (ok) {
				found = st;
				break;
			}
			way_free(w);
			cell_page(a, st)->goal[st % PG] = 0;
			a->live--;
			a->lbd->stale++;
		}
		if (!must_via && pour_goal(a, k)) {
			if (finish(a, st, SIZE_MAX, 0, src, w)) {
				found = st;
				w->via_end = 1;
				break;
			}
			way_free(w);
		}
		for (int d = 0; d < NDIR && !must_via && !shut; d++) {
			long i = (long)ci + DX[d];
			long j = (long)cj + DY[d];
			size_t n = 0;
			size_t nk = 0;
			int turn = dir < 0 ? 0 : (d - dir + NDIR) % NDIR;
			float c = 0;

			turn = turn > 4 ? NDIR - turn : turn;
			if (turn > 2 || i < 0 || j < 0 || i >= (long)a->W ||
			    j >= (long)a->H) {
				continue; // No turn back, nor acute.
			}
			nk = ((size_t)j * a->W) + (size_t)i;
			n = (m * LC) + nk;
			// Nor back onto the copper it leaves, nor along a
			// slot beside copper of its net.
			if (!in_lane_at(a, (size_t)i, (size_t)j) ||
			    blocked(a, m, nk) || own_bars(a, st, n) ||
			    (band_of(a, n) && slot(a, st, n, d)) ||
			    !layer_ok_at(a, m, (size_t)i, (size_t)j, s.x,
					 s.y)) {
				continue;
			}
			c = gs + (float)((((d & 1) ? M_SQRT2 : 1) * PITCH * UM *
					  layer_cost(a, m, nk)) +
					 (turn == 1 ? BEND45 :
					  turn == 2 ? BEND90 :
						      0));
			if (c < g_of(a, n) &&
			    !(lb_use(a) &&
			      c + lb_of(a, n) > a->bound + LB_EPS)) {
				float hf = h_at(a, (size_t)i, (size_t)j);
				struct cpage *pg = cell_page(a, n);

				if (lb_use(a)) {
					hf = fmaxf(hf, lb_of(a, n));
				}
				pg->g[n % PG] = c;
				pg->how[n % PG] = (uint8_t)d;
				push(&h, c + hf, n);
			}
		}
		if (how != HOW_NONE && how >= HOW_VIA && how < HOW_STUB) {
			continue; // No via after a via.
		}
		// A via here, to each layer it would reach the cell of
		// sooner; whether it fits asked only then.
		for (size_t l = 0; a->L > 1 && l < a->L; l++) {
			size_t n = (l * LC) + k;
			float c = gs + (float)VIA_COST;
			struct cpage *pg = NULL;

			if (l == m || !(c < g_of(a, n)) ||
			    (lb_use(a) &&
			     c + lb_of(a, n) > a->bound + LB_EPS) ||
			    blocked(a, l, k) || own_bars(a, st, n) ||
			    !layer_ok_at(a, l, ci, cj, s.x, s.y) ||
			    (shut && stub_shut(a, k, l))) {
				continue;
			}
			if (!via_fits(a, k)) {
				break;
			}
			pg = cell_page(a, n);
			pg->g[n % PG] = c;
			pg->how[n % PG] = (uint8_t)(HOW_VIA + m);
			push(&h,
			     c + (lb_use(a) ?
					  fmaxf(h_at(a, ci, cj), lb_of(a, n)) :
					  hk),
			     n);
		}
	}
	free(h.v);
	free(seeds);
	if (found == SIZE_MAX && cst != SIZE_MAX) {
		way_free(w);
		*w = cw;
		found = cst;
	} else {
		way_free(&cw);
	}
	a->shut = found == SIZE_MAX && all && !border;
	a->took = left - p->jleft;
	if (found == SIZE_MAX && a->nfault >= FAULTS) {
		return -2;
	}
	if (found == SIZE_MAX && a->lbd->dead) {
		return 0; // With the corridor or without.
	}
	if (found == SIZE_MAX && a->lane) {
		// Not in the corridor: again, in the whole window.
		free(a->lane);
		a->lane = NULL;
		a->nolane = 1;
		return -1;
	}
	if (found == SIZE_MAX) {
		return 0;
	}
	return 1;
}

// Whether every run and via of way w keeps the rules exactly; the place
// of the first that does not into at, its layer into *l.
static int way_fits(struct lat *a, const struct way *w, size_t from,
		    double at[2], int *l)
{
	struct pnr *p = a->p;

	for (size_t i = from; i + 1 < w->n; i++) {
		double x0 = w->xy[2 * i];
		double y0 = w->xy[(2 * i) + 1];
		double x1 = w->xy[(2 * i) + 2];
		double y1 = w->xy[(2 * i) + 3];

		*l = w->layer[i];
		if (w->layer[i] != w->layer[i + 1]) {
			struct pcb_item v;

			memset(&v, 0, sizeof v);
			v.kind = PCB_VIA;
			v.net = a->net;
			v.layer = -1;
			v.ax = v.bx = x0;
			v.ay = v.by = y0;
			v.r = p->b.via_dia / 2;
			v.drill = p->b.via_drill;
			pcb_item_box(&v);
			*l = -1;
			if (!fits(p, &a->qy, &v, SLACK, a->nohints, at)) {
				at[0] = x0;
				at[1] = y0;
				return 0;
			}
			at[0] = x0;
			at[1] = y0;
			// Two vias of the way keep rule viadrillgap.
			for (size_t j = 0; j < i; j++) {
				if (w->layer[j] != w->layer[j + 1] &&
				    hypot(x0 - w->xy[2 * j],
					  y0 - w->xy[(2 * j) + 1]) <
					    p->b.via_drill + p->b.viadrillgap +
						    SLACK) {
					return 0;
				}
			}
			continue;
		}
		if (!run_fits(a, w->layer[i], x0, y0, x1, y1, w->wd[i + 1],
			      at)) {
			double on[2];

			(void)pcb_seg_dist(at, (const double[2]){ x0, y0 },
					   (const double[2]){ x1, y1 }, on);
			at[0] = on[0];
			at[1] = on[1];
			return 0;
		}
	}
	return 1;
}

// The first and last points of the track holding run j of way w (from
// point j - 1 to j), as lay lays it: the runs about it on its layer and
// as wide, into *f and *e.
static void track_of(const struct way *w, size_t j, size_t *f, size_t *e)
{
	int l = w->layer[j];
	double wd = w->wd[j];

	*f = j - 1;
	while (*f > 0 && w->layer[*f - 1] == l && w->layer[*f] == l &&
	       w->wd[*f] == wd) {
		(*f)--;
	}
	*e = j;
	while (*e + 1 < w->n && w->layer[*e + 1] == l && w->wd[*e + 1] == wd) {
		(*e)++;
	}
}

// Whether point (x, y) leaves each pad that the track holding run j of
// way w ends in (track_of) a stub of the track's width: no nearer the
// pad's edge, as pcbcheck tests it.
static int keeps_stubs(const struct lat *a, const struct way *w, size_t j,
		       double x, double y)
{
	size_t f = 0;
	size_t e = 0;

	track_of(w, j, &f, &e);
	for (int k = 0; k < 2; k++) {
		const double *q = &w->xy[2 * (k ? e : f)];
		size_t pd = 0;

		if (pcb_pad_at(&a->p->cu, a->net, w->layer[j], q[0], q[1],
			       &pd) &&
		    pcb_disk_gap(&a->p->cu.it[pd], x, y, 0) <
			    w->wd[j] - PCB_SQUARE) {
			return 0;
		}
	}
	return 1;
}

// Turns run u, along x or y or at 45 degrees but for the rounding of
// its ends, to lie so exactly, as long: the line it stands for, to be
// met further out.
static void octi(double u[2])
{
	double len = hypot(u[0], u[1]);
	double ax = fabs(u[0]);
	double ay = fabs(u[1]);
	double sx = u[0] < 0 ? -1 : 1;
	double sy = u[1] < 0 ? -1 : 1;

	if (ax < ay * (M_SQRT2 - 1)) {
		u[0] = 0;
		u[1] = sy * len;
	} else if (ay < ax * (M_SQRT2 - 1)) {
		u[0] = sx * len;
		u[1] = 0;
	} else {
		u[0] = sx * len / M_SQRT2;
		u[1] = sy * len / M_SQRT2;
	}
}

// Whether the run from (x0, y0) to (x1, y1) on layer l of the net of
// the search is no short run pcbcheck(1) notes: SHORT long or more, or
// in a pad of the net.
static int run_long(const struct lat *a, int l, double x0, double y0, double x1,
		    double y1)
{
	size_t at = 0;

	return hypot(x1 - x0, y1 - y0) >= SHORT - 1e-6 ||
	       (pcb_pad_at(&a->p->cu, a->net, l, x0, y0, &at) &&
		pcb_pad_at(&a->p->cu, a->net, l, x1, y1, &at));
}

// Whether run j of way w (from point j - 1 to j), between a run before
// and one after on one layer and as wide, is a jog, shorter than the
// width, with a way round it that fits, as pcbcheck tests it: the runs
// either side met at one corner, forward on both and keeping the stubs,
// else, those runs parallel, one straight run along x or y or at 45
// degrees from the start of the one before to the end of the one after,
// neither an end of the way, which keeps the line it ends on; no new run
// short (run_long).  If so, the way
// with that way round into c.
static int jog_round(struct lat *a, const struct way *w, size_t j,
		     struct way *c)
{
	const double *p = NULL; // Points j - 2 to j + 1.
	double u[2];
	double v[2];
	double m[2] = { 0, 0 };
	double at[2];
	double den = 0;
	double wd = 0;
	int l = 0;
	int meet = 0;

	if (j < 2 || j + 1 >= w->n) {
		return 0;
	}
	p = &w->xy[(2 * j) - 4];
	l = w->layer[j];
	wd = w->wd[j];
	if (w->layer[j - 2] != l || w->layer[j - 1] != l ||
	    w->layer[j + 1] != l || w->wd[j - 1] != wd || w->wd[j + 1] != wd ||
	    hypot(p[4] - p[2], p[5] - p[3]) >= wd - 1e-9) {
		return 0;
	}
	u[0] = p[2] - p[0];
	u[1] = p[3] - p[1];
	v[0] = p[6] - p[4];
	v[1] = p[7] - p[5];
	octi(u);
	octi(v);
	den = (u[0] * v[1]) - (u[1] * v[0]);
	meet = fabs(den) > PCB_SQUARE * hypot(u[0], u[1]) * hypot(v[0], v[1]);
	if (meet) {
		double s =
			(((p[4] - p[0]) * v[1]) - ((p[5] - p[1]) * v[0])) / den;
		double r =
			(((p[4] - p[0]) * u[1]) - ((p[5] - p[1]) * u[0])) / den;

		m[0] = p[0] + (s * u[0]);
		m[1] = p[1] + (s * u[1]);
		if (!(s > 0 && r < 1 && (u[0] * v[0]) + (u[1] * v[1]) >= 0 &&
		      run_long(a, l, p[0], p[1], m[0], m[1]) &&
		      run_long(a, l, m[0], m[1], p[6], p[7]) &&
		      keeps_stubs(a, w, j, m[0], m[1]) &&
		      run_fits(a, l, p[0], p[1], m[0], m[1], wd, at) &&
		      run_fits(a, l, m[0], m[1], p[6], p[7], wd, at))) {
			return 0;
		}
	} else if (j == 2 || j + 2 == w->n ||
		   !pcb_square_run(p[6] - p[0], p[7] - p[1]) ||
		   !run_long(a, l, p[0], p[1], p[6], p[7]) ||
		   !run_fits(a, l, p[0], p[1], p[6], p[7], wd, at)) {
		return 0;
	}
	memset(c, 0, sizeof *c);
	c->via_end = w->via_end;
	for (size_t k = 0; k < w->n; k++) {
		if (k == j - 1 && meet) {
			way_add(c, m[0], m[1], l, wd);
		} else if (k != j - 1 && k != j) {
			way_add(c, w->xy[2 * k], w->xy[(2 * k) + 1],
				w->layer[k], w->wd[k]);
		}
	}
	return 1;
}

// The jogs of way w with a way round that fits (jog_round).
static size_t jogs(struct lat *a, const struct way *w)
{
	size_t n = 0;

	for (size_t j = 2; j + 1 < w->n; j++) {
		struct way c;

		if (jog_round(a, w, j, &c)) {
			way_free(&c);
			n++;
		}
	}
	return n;
}

// Takes each jog of way w the way round it (jog_round), where that
// leaves no run shorter than SHORT nor an acute angle.
static void cut_jogs(struct lat *a, struct way *w)
{
	for (size_t j = 2; j + 1 < w->n; j++) {
		struct way c;

		if (!jog_round(a, w, j, &c)) {
			continue;
		}
		if (way_shape_ok(&c)) {
			way_free(w);
			*w = c;
			j = 1; // From the start again.
		} else {
			way_free(&c);
		}
	}
}

// Whether point c lies straight on along the run from q[0], q[1] to
// q[2], q[3].
static int straight_on(const double q[4], const double c[2])
{
	double ux = q[2] - q[0];
	double uy = q[3] - q[1];
	double vx = c[0] - q[2];
	double vy = c[1] - q[3];

	return fabs((ux * vy) - (uy * vx)) <=
		       PCB_SQUARE * hypot(ux, uy) * hypot(vx, vy) &&
	       (ux * vx) + (uy * vy) > 0;
}

// Way w with the corner at point i, of runs at right angles, cut by a
// run at 45 degrees of legs d, into c, if the cut keeps the stubs and
// fits, leaves no run shorter than SHORT nor an acute angle and makes no
// jog more (jogs); whether it did.
static int cut_corner(struct lat *a, const struct way *w, size_t i, double d,
		      int nojog, struct way *c)
{
	const double *q = &w->xy[(2 * i) - 2];
	int l = w->layer[i];
	double wd = w->wd[i];
	double la = hypot(q[2] - q[0], q[3] - q[1]);
	double lc = hypot(q[4] - q[2], q[5] - q[3]);
	double p[4];
	double at[2];

	if (d < (wd / M_SQRT2) - 1e-9 || d > fmin(la, lc) + 1e-9 ||
	    (la - d > 1e-9 && la - d < SHORT - 1e-9) ||
	    (lc - d > 1e-9 && lc - d < SHORT - 1e-9)) {
		return 0;
	}
	p[0] = q[2] - (d * (q[2] - q[0]) / la);
	p[1] = q[3] - (d * (q[3] - q[1]) / la);
	p[2] = q[2] + (d * (q[4] - q[2]) / lc);
	p[3] = q[3] + (d * (q[5] - q[3]) / lc);
	if (!keeps_stubs(a, w, i, p[0], p[1]) ||
	    !keeps_stubs(a, w, i, p[2], p[3]) ||
	    !run_fits(a, l, p[0], p[1], p[2], p[3], wd, at)) {
		return 0;
	}
	memset(c, 0, sizeof *c);
	c->via_end = w->via_end;
	for (size_t k = 0; k < w->n; k++) {
		if (k == i) {
			// A leg the whole run before: the cut goes on from
			// its start, straight on where the run before it ran
			// so.
			if (la - d <= 1e-9 && c->n >= 2 &&
			    c->layer[c->n - 2] == l && c->wd[c->n - 1] == wd &&
			    straight_on(&c->xy[(2 * c->n) - 4], p + 2)) {
				c->n--;
			} else {
				way_add(c, p[0], p[1], l, wd);
			}
			way_add(c, p[2], p[3], l, wd);
		} else {
			way_add(c, w->xy[2 * k], w->xy[(2 * k) + 1],
				w->layer[k], w->wd[k]);
		}
	}
	if (way_shape_ok(c) && (!nojog || jogs(a, c) <= jogs(a, w))) {
		return 1;
	}
	way_free(c);
	return 0;
}

// Where the lines of runs a-b and c-d meet, into m; whether they do.
static int meet(const double *a, const double *b, const double *c,
		const double *d, double m[2])
{
	double u[2] = { b[0] - a[0], b[1] - a[1] };
	double v[2] = { d[0] - c[0], d[1] - c[1] };
	double den = 0;
	double s = 0;

	octi(u);
	octi(v);
	den = (u[0] * v[1]) - (u[1] * v[0]);

	if (fabs(den) <= PCB_SQUARE * hypot(u[0], u[1]) * hypot(v[0], v[1])) {
		return 0;
	}
	s = (((c[0] - a[0]) * v[1]) - ((c[1] - a[1]) * v[0])) / den;
	m[0] = a[0] + (s * u[0]);
	m[1] = a[1] + (s * u[1]);
	return 1;
}

// Way w with the jog j (from point j - 1 to j) between two cuts at 45
// degrees of corners at right angles, the runs either side of the cuts
// at right angles to it, its corners at o1 and o2 (len apart) cut again
// by legs d1 and d2, into c; whether that fits and keeps the rules of
// the way's shape with fewer jogs (cut_corner).
static int recut_by(struct lat *a, const struct way *w, size_t j,
		    const double o1[2], const double o2[2], double d1,
		    double d2, struct way *c)
{
	const double *q = &w->xy[(2 * j) - 6]; // Points j - 3 to j + 2.
	int l = w->layer[j];
	double wd = w->wd[j];
	double len = hypot(o2[0] - o1[0], o2[1] - o1[1]);
	double la = hypot(o1[0] - q[0], o1[1] - q[1]);
	double lc = hypot(q[10] - o2[0], q[11] - o2[1]);
	double ux = (o2[0] - o1[0]) / len;
	double uy = (o2[1] - o1[1]) / len;
	double e[4][2];
	double at[2];

	if (d1 < (wd / M_SQRT2) - 1e-9 || d2 < (wd / M_SQRT2) - 1e-9 ||
	    len - d1 - d2 < wd - 1e-9 || la - d1 < SHORT - 1e-9 ||
	    lc - d2 < SHORT - 1e-9) {
		return 0;
	}
	e[0][0] = o1[0] - (d1 * (o1[0] - q[0]) / la);
	e[0][1] = o1[1] - (d1 * (o1[1] - q[1]) / la);
	e[1][0] = o1[0] + (d1 * ux);
	e[1][1] = o1[1] + (d1 * uy);
	e[2][0] = o2[0] - (d2 * ux);
	e[2][1] = o2[1] - (d2 * uy);
	e[3][0] = o2[0] + (d2 * (q[10] - o2[0]) / lc);
	e[3][1] = o2[1] + (d2 * (q[11] - o2[1]) / lc);
	if (!run_fits(a, l, q[0], q[1], e[0][0], e[0][1], wd, at) ||
	    !run_fits(a, l, e[3][0], e[3][1], q[10], q[11], wd, at)) {
		return 0;
	}
	for (int k = 0; k < 3; k++) {
		if (!run_fits(a, l, e[k][0], e[k][1], e[k + 1][0], e[k + 1][1],
			      wd, at)) {
			return 0;
		}
	}
	for (int k = 0; k < 4; k++) {
		if (!keeps_stubs(a, w, j, e[k][0], e[k][1])) {
			return 0;
		}
	}
	memset(c, 0, sizeof *c);
	c->via_end = w->via_end;
	for (size_t k = 0; k < w->n; k++) {
		if (k + 2 >= j && k <= j + 1) {
			way_add(c, e[k + 2 - j][0], e[k + 2 - j][1], l, wd);
		} else {
			way_add(c, w->xy[2 * k], w->xy[(2 * k) + 1],
				w->layer[k], w->wd[k]);
		}
	}
	if (way_shape_ok(c) && jogs(a, c) < jogs(a, w)) {
		return 1;
	}
	way_free(c);
	return 0;
}

// Way w with the jog j between two cuts at 45 degrees (recut_by) cut
// again so that the jog's run is the width: by legs as long as each
// other, else one cut as it was and the other shorter; whether it did,
// into c.
static int recut(struct lat *a, const struct way *w, size_t j, struct way *c)
{
	const double *q = NULL; // Points j - 3 to j + 2.
	double wd = 0;
	int l = 0;
	double o1[2];
	double o2[2];
	double len = 0;
	double d1 = 0;
	double d2 = 0;

	if (j < 3 || j + 2 >= w->n) {
		return 0;
	}
	q = &w->xy[(2 * j) - 6];
	l = w->layer[j];
	wd = w->wd[j];
	for (size_t k = j - 3; k <= j + 2; k++) {
		if (w->layer[k] != l || (k > j - 3 && w->wd[k] != wd)) {
			return 0;
		}
	}
	if (!meet(q, q + 2, q + 4, q + 6, o1) ||
	    !meet(q + 4, q + 6, q + 8, q + 10, o2)) {
		return 0;
	}
	len = hypot(o2[0] - o1[0], o2[1] - o1[1]);
	if (len <= 0 ||
	    fabs(((o2[0] - o1[0]) * (o1[0] - q[0])) +
		 ((o2[1] - o1[1]) * (o1[1] - q[1]))) >
		    PCB_SQUARE * len * hypot(o1[0] - q[0], o1[1] - q[1]) ||
	    fabs(((o2[0] - o1[0]) * (q[10] - o2[0])) +
		 ((o2[1] - o1[1]) * (q[11] - o2[1]))) >
		    PCB_SQUARE * len * hypot(q[10] - o2[0], q[11] - o2[1])) {
		return 0;
	}
	d1 = hypot(q[4] - o1[0], q[5] - o1[1]);
	d2 = hypot(o2[0] - q[6], o2[1] - q[7]);
	return recut_by(a, w, j, o1, o2, (len - wd) / 2, (len - wd) / 2, c) ||
	       recut_by(a, w, j, o1, o2, len - wd - d2, d2, c) ||
	       recut_by(a, w, j, o1, o2, d1, len - wd - d1, c);
}

// Cuts each corner of way w of two runs at right angles, on one layer
// and as wide, each run as long as the width to PCB_SQUARE (as
// pcbcheck finds a corner to cut), by a run at 45 degrees where it fits
// (cut_corner): its legs the width, else as near it as leaves no run
// shorter than SHORT, the whole of the shorter run at most.
static void cut_corners(struct lat *a, struct way *w)
{
	size_t tries = 4 * w->n;

	for (size_t i = 1; i + 1 < w->n && tries; i++) {
		const double *q = &w->xy[(2 * i) - 2];
		double wd = w->wd[i];
		double ux = q[2] - q[0];
		double uy = q[3] - q[1];
		double vx = q[4] - q[2];
		double vy = q[5] - q[3];
		double la = hypot(ux, uy);
		double lc = hypot(vx, vy);
		// The legs tried, in turn.
		const double leg[5] = { wd, fmin(la, lc), la - SHORT,
					lc - SHORT, fmax(la, lc) };
		struct way c = { NULL, NULL, NULL, 0, 0 };
		int done = 0;

		if (w->layer[i - 1] != w->layer[i] ||
		    w->layer[i + 1] != w->layer[i] || w->wd[i + 1] != wd ||
		    la < wd - PCB_SQUARE || lc < wd - PCB_SQUARE ||
		    fabs((ux * vx) + (uy * vy)) > PCB_SQUARE * la * lc) {
			continue;
		}
		for (int k = 0; k < 5 && !done; k++) {
			done = cut_corner(a, w, i, leg[k], 1, &c);
		}
		// Else the cut at legs the width, a jog by a cut before or
		// after it cut again (recut).
		if (!done && cut_corner(a, w, i, wd, 0, &c)) {
			for (size_t j = 2; j + 1 < c.n && !done; j++) {
				struct way r;

				if (jog_round(a, &c, j, &r)) {
					way_free(&r);
					done = recut(a, &c, j, &r);
					if (done) {
						way_free(&c);
						c = r;
					}
				}
			}
			if (!done) {
				way_free(&c);
			}
		}
		if (done) {
			way_free(w);
			*w = c;
			i = 0; // From the start again.
			tries--;
		}
	}
}

// How far along the run from a to b, of length len along unit u, a
// track item o lies on it: the farthest point of o's line on the run,
// from a, if o's line holds a and runs along the run; else 0.
static double along_on(const struct pcb_item *o, const double a[2],
		       const double u[2], double len)
{
	const double e[2][2] = { { o->ax, o->ay }, { o->bx, o->by } };
	double far = 0;
	double at[2];

	if (pcb_seg_dist(a, e[0], e[1], at) > PCB_TOUCH) {
		return 0;
	}
	for (int k = 0; k < 2; k++) {
		double dx = e[k][0] - a[0];
		double dy = e[k][1] - a[1];
		double t = (dx * u[0]) + (dy * u[1]);

		if (fabs((dx * u[1]) - (dy * u[0])) > PCB_TOUCH) {
			return 0; // Not along the run.
		}
		far = fmax(far, fmin(t, len));
	}
	return far;
}

// Takes off way w what lies before a run back over its source pad: a
// way that leaves the pad and comes back over it starts there, at the
// point of the last such run nearest the pad's middle, where that lies
// in the pad, the run on from it straight along an axis the pad may be
// left by there (pcb_exit_axes; not a diag pad) and as long as a stub, and what
// is left keeps the shape of a way.
static void trim_pad(const struct lat *a, struct way *w)
{
	const struct pnr *p = a->p;
	const struct pcb_item *x = &p->it[a->src];
	struct pcb_spot s = pcb_spot_of(&p->cu, a->src);
	const double mid[2] = { s.x, s.y };

	for (size_t i = w->n - 1; i-- > 1;) {
		const double *q = &w->xy[2 * i];
		double at[2];
		double wd = w->wd[i + 1];
		int d = 0;
		struct way c = { NULL, NULL, NULL, 0, 0 };

		if (w->layer[i] != w->layer[i + 1] ||
		    (x->layer >= 0 && x->layer != w->layer[i])) {
			continue;
		}
		(void)pcb_seg_dist(mid, q, q + 2, at);
		if (pcb_disk_gap(x, at[0], at[1], 0) > 0 ||
		    (fabs(q[2] - at[0]) > PCB_SQUARE &&
		     fabs(q[3] - at[1]) > PCB_SQUARE)) {
			continue;
		}
		d = fabs(q[3] - at[1]) <= PCB_SQUARE ? (q[2] > at[0] ? 0 : 4) :
		    q[3] > at[1]		     ? 2 :
						       6;
		// The run on as long as a stub: from the pad's middle along
		// the run, as pcb_exit measures it, not across too.
		if (s.diag ||
		    !(pcb_exit_axes(&s, wd, at) & (d == 0 || d == 4 ? 1 : 2)) ||
		    (d == 0 || d == 4 ? fabs(q[2] - s.x) : fabs(q[3] - s.y)) <
			    ((double)out_len(&s, d, wd) * UM) - PCB_SQUARE) {
			continue;
		}
		way_add(&c, at[0], at[1], w->layer[i], 0);
		for (size_t k = i + 1; k < w->n; k++) {
			way_add(&c, w->xy[2 * k], w->xy[(2 * k) + 1],
				w->layer[k], w->wd[k]);
		}
		c.via_end = w->via_end;
		if (way_shape_ok(&c)) {
			way_free(w);
			*w = c;
			return;
		}
		way_free(&c);
	}
}

// Takes off way w the runs from its start that lie on a track of the
// source's piece, on its layer and as wide: the way starts where it
// leaves that copper, but where that leaves a run under SHORT.
static void trim_own_runs(const struct lat *a, struct way *w)
{
	const struct pnr *p = a->p;

	while (w->n >= 2 && w->layer[0] == w->layer[1]) {
		const double *q = w->xy;
		double len = hypot(q[2] - q[0], q[3] - q[1]);
		double far = 0;
		double u[2];

		if (len < PCB_TOUCH) {
			break;
		}
		u[0] = (q[2] - q[0]) / len;
		u[1] = (q[3] - q[1]) / len;
		for (size_t i = 0; i < p->nit; i++) {
			const struct pcb_item *o = &p->it[i];

			if (o->kind == PCB_SEG && o->net == a->net &&
			    o->layer == w->layer[0] &&
			    2 * o->r >= w->wd[1] - 1e-9 &&
			    pnr_find(p, p->piece[i]) == a->srcroot) {
				far = fmax(far, along_on(o, q, u, len));
			}
		}
		if (far >= len - PCB_TOUCH) {
			// The run lies on it whole: the way starts at its end.
			memmove(w->xy, w->xy + 2,
				2 * (w->n - 1) * sizeof *w->xy);
			memmove(w->layer, w->layer + 1,
				(w->n - 1) * sizeof *w->layer);
			memmove(w->wd, w->wd + 1, (w->n - 1) * sizeof *w->wd);
			w->n--;
			continue;
		}
		// Not leaving a run under SHORT.
		if (far > PCB_TOUCH && len - far >= SHORT) {
			w->xy[0] = snap(q[0] + (far * u[0]));
			w->xy[1] = snap(q[1] + (far * u[1]));
		}
		break;
	}
}

// Whether the track or via that way w starts at point i, as lay lays
// it, joins copper of the source's piece (pcb_joins): a via where the
// way changes layer there, joining the piece but the source pad; else
// a track that starts on that copper (pcb_end_on, as pcbcheck tells an
// end on no copper) and joins it there.
static int track_joins(struct lat *a, const struct way *w, size_t i)
{
	struct pnr *p = a->p;
	int via = w->layer[i] != w->layer[i + 1];
	struct pcb_item t;

	memset(&t, 0, sizeof t);
	t.net = a->net;
	t.ax = w->xy[2 * i];
	t.ay = w->xy[(2 * i) + 1];
	t.track = SIZE_MAX;
	if (via) {
		t.kind = PCB_VIA;
		t.layer = -1;
		t.bx = t.ax;
		t.by = t.ay;
		t.r = p->b.via_dia / 2;
		t.drill = p->b.via_drill;
	} else {
		t.kind = PCB_SEG;
		t.layer = w->layer[i];
		t.bx = w->xy[(2 * i) + 2];
		t.by = w->xy[(2 * i) + 3];
		t.r = w->wd[i + 1] / 2;
	}
	pcb_item_box(&t);
	size_t nq = query(p, &a->qy, t.box);

	for (size_t k = 0; k < nq; k++) {
		size_t o = a->qy.got[k];
		const struct pcb_item *x = &p->it[o];

		if ((via ? o != a->src : pcb_end_on(x, &t, t.ax, t.ay)) &&
		    pnr_find(p, p->piece[o]) == a->srcroot &&
		    pcb_joins(&t, x)) {
			return 1;
		}
	}
	return 0;
}

// The last point i past the start of way w where a track or via of it
// starts that joins copper of the source's piece (track_joins): a via,
// or a track of another width than the one before it; else 0.
static size_t own_start(struct lat *a, const struct way *w)
{
	for (size_t i = w->n ? w->n - 1 : 0; i-- > 0;) {
		int via = w->layer[i] != w->layer[i + 1];

		// A track starts past the way's start where its width changes.
		if ((via || (i > 0 && w->layer[i - 1] == w->layer[i] &&
			     w->wd[i] != w->wd[i + 1])) &&
		    track_joins(a, w, i)) {
			return i;
		}
	}
	return 0;
}

// Takes off way w what lies before its last track or via that joins
// copper of the source's piece (own_start), a via of the piece, say,
// that its own overlaps, or the source pad that a track of another
// width than the one before it starts on: the way starts there, the
// net joined there without what lay before it.
static void trim_own_start(struct lat *a, struct way *w)
{
	size_t i = own_start(a, w);

	if (i > 0) {
		memmove(w->xy, w->xy + (2 * i), 2 * (w->n - i) * sizeof *w->xy);
		memmove(w->layer, w->layer + i, (w->n - i) * sizeof *w->layer);
		memmove(w->wd, w->wd + i, (w->n - i) * sizeof *w->wd);
		w->n -= i;
		w->wd[0] = 0;
	}
}

// Adds to the n points pt (parts f along run q) the point a part t
// along it, or an end of track item o where that lies on it.
static void run_point(const struct pcb_item *o, const double *q, double t,
		      double *f, double *pt, size_t *n)
{
	double x = q[0] + (t * (q[2] - q[0]));
	double y = q[1] + (t * (q[3] - q[1]));

	if (hypot(x - o->ax, y - o->ay) <= 1e-9) {
		x = o->ax;
		y = o->ay;
	} else if (hypot(x - o->bx, y - o->by) <= 1e-9) {
		x = o->bx;
		y = o->by;
	}
	f[*n] = t;
	pt[2 * *n] = x;
	pt[(2 * *n) + 1] = y;
	(*n)++;
}

// The last point along run q (q[0..1] to q[2..3]) where it comes
// nearest the middle line of track item o, if there the run lies on
// o's copper by INSIDE: whether, its part along the run into *f, the
// point into at.  The distance is convex along the run, its least at
// an end of the run, where it crosses o's line, or level with an end
// of o (over a span where they run side by side, the far end of that):
// the point is found among those exactly, an end of o where it lies
// on the run.
static int run_last_on(const struct pcb_item *o, const double *q, double *f,
		       double at[2])
{
	const double e[4] = { o->ax, o->ay, o->bx, o->by };
	double ux = q[2] - q[0];
	double uy = q[3] - q[1];
	double vx = o->bx - o->ax;
	double vy = o->by - o->ay;
	double uu = (ux * ux) + (uy * uy);
	double den = (ux * vy) - (uy * vx);
	double cf[5];
	double cp[10];
	double off[5];
	double least = HUGE_VAL;
	size_t n = 0;
	int got = 0;

	run_point(o, q, 0, cf, cp, &n);
	run_point(o, q, 1, cf, cp, &n);
	for (int k = 0; k < 2; k++) {
		double t = (((e[2 * k] - q[0]) * ux) +
			    ((e[(2 * k) + 1] - q[1]) * uy)) /
			   uu;

		if (t > 0 && t < 1) {
			run_point(o, q, t, cf, cp, &n);
		}
	}
	if (fabs(den) > PCB_SQUARE * sqrt(uu) * hypot(vx, vy)) {
		double wx = o->ax - q[0];
		double wy = o->ay - q[1];
		double s = ((wx * vy) - (wy * vx)) / den;
		double t = ((wx * uy) - (wy * ux)) / den;

		if (s > 0 && s < 1 && t >= 0 && t <= 1) {
			run_point(o, q, s, cf, cp, &n);
		}
	}
	for (size_t k = 0; k < n; k++) {
		double d[2];

		off[k] = pcb_seg_dist(&cp[2 * k],
				      (const double[2]){ o->ax, o->ay },
				      (const double[2]){ o->bx, o->by }, d);
		least = fmin(least, off[k]);
	}
	if (least > o->r - INSIDE) {
		return 0;
	}
	for (size_t k = 0; k < n; k++) {
		if (off[k] <= least + 1e-9 && (!got || cf[k] > *f)) {
			*f = cf[k];
			at[0] = cp[2 * k];
			at[1] = cp[(2 * k) + 1];
			got = 1;
		}
	}
	return got;
}

// Takes off way w what lies before the last point where a run of it
// on a track of the source's piece, on its layer, comes nearest that
// track's middle line (run_last_on): where it crosses the track, or
// runs along it, beside it, overlapping its copper, to where it leaves
// it.  The way starts there, the track of its start joining that
// copper there (track_joins), and the net is joined without what lay
// before; but where that start would leave a run under SHORT or a way
// of another shape (way_shape_ok), the way is left as it was.
static void trim_own_over(struct lat *a, struct way *w)
{
	struct pnr *p = a->p;

	for (size_t i = w->n ? w->n - 1 : 0; i-- > 0;) {
		const double *q = &w->xy[2 * i];
		long long d[2];
		double len = 0;
		double best = -1;
		double at[2] = { 0, 0 };
		size_t nq = 0;
		struct way c = { NULL, NULL, NULL, 0, 0 };

		if (w->layer[i] != w->layer[i + 1]) {
			continue;
		}
		len = hypot(q[2] - q[0], q[3] - q[1]);
		if (len < PCB_TOUCH) {
			continue;
		}
		nq = query(p, &a->qy,
			   (const double[4]){
				   fmin(q[0], q[2]), fmin(q[1], q[3]),
				   fmax(q[0], q[2]), fmax(q[1], q[3]) });
		for (size_t k = 0; k < nq; k++) {
			size_t o = a->qy.got[k];
			const struct pcb_item *x = &p->it[o];
			double f = 0;
			double pt[2];

			if (x->kind == PCB_SEG && x->net == a->net &&
			    x->layer == w->layer[i] &&
			    pnr_find(p, p->piece[o]) == a->srcroot &&
			    run_last_on(x, q, &f, pt) && f > best) {
				best = f;
				at[0] = pt[0];
				at[1] = pt[1];
			}
		}
		if (best < 0) {
			continue;
		}
		if (i == 0 && best * len < PCB_TOUCH) {
			return; // It starts there already.
		}
		// To the 0.000001 mm written, along the run as it goes.
		d[0] = llround((at[0] - q[0]) * 1e6);
		d[1] = llround((at[1] - q[1]) * 1e6);
		if (llabs(d[0]) != llabs(d[1]) && d[0] != 0 && d[1] != 0) {
			return; // Not along an axis or at 45 degrees.
		}
		way_add(&c, snap(q[0] + ((double)d[0] / 1e6)),
			snap(q[1] + ((double)d[1] / 1e6)), w->layer[i], 0);
		for (size_t k = i + 1; k < w->n; k++) {
			way_add(&c, w->xy[2 * k], w->xy[(2 * k) + 1],
				w->layer[k], w->wd[k]);
		}
		c.via_end = w->via_end;
		if (c.n >= 2 && way_shape_ok(&c) && track_joins(a, &c, 0)) {
			way_free(w);
			*w = c;
		} else {
			way_free(&c);
		}
		return;
	}
}

// Whether a pad of the net of a's connection on layer l holds point
// (x, y) (pcb_pad_holds), as pcbcheck finds a neck's pad (pcb_pad_at).
static int net_pad_holds(struct lat *a, int l, double x, double y)
{
	const struct pnr *p = a->p;
	size_t n = query(p, &a->qy, (const double[4]){ x, y, x, y });

	for (size_t k = 0; k < n; k++) {
		if (pcb_pad_holds(&p->it[a->qy.got[k]], a->net, l, x, y)) {
			return 1;
		}
	}
	return 0;
}

// trim_own_start, trim_own_runs, then trim_own_over, but where that
// leaves the way starting in a run narrower than its width, a neck that
// would no longer start in a pad of its net (net_pad_holds; the source
// pad or another its piece's copper reaches): then way w is left as it
// was.
static void trim_own(struct lat *a, struct way *w)
{
	struct way c = *w;

	c.xy = pcb_alloc((2 * w->n + 1) * sizeof *c.xy);
	c.layer = pcb_alloc((w->n + 1) * sizeof *c.layer);
	c.wd = pcb_alloc((w->n + 1) * sizeof *c.wd);
	memcpy(c.xy, w->xy, 2 * w->n * sizeof *c.xy);
	memcpy(c.layer, w->layer, w->n * sizeof *c.layer);
	memcpy(c.wd, w->wd, w->n * sizeof *c.wd);
	trim_own_start(a, w);
	trim_own_runs(a, w);
	trim_own_over(a, w);
	if (w->n >= 2 && w->wd[1] < a->w - 1e-9 &&
	    (w->n != c.n || w->xy[0] != c.xy[0] || w->xy[1] != c.xy[1]) &&
	    !net_pad_holds(a, w->layer[0], w->xy[0], w->xy[1])) {
		way_free(w);
		*w = c;
		return;
	}
	way_free(&c);
}

// Whether each track that way w of net n lays (lay), split where its
// layer or width changes, is a bridge (pcb_bridge) or leaves the pads
// it ends in as it may (pcb_exit): along an axis of each and straight
// past its edge by its width before it turns; where one does not, the
// point told into at and its layer into *l.
static int way_exits(const struct pnr *p, const struct way *w, int n,
		     double at[2], int *l)
{
	size_t i = 0;

	while (i + 1 < w->n) {
		size_t j = i;
		struct pcb_track t;

		if (w->layer[i] != w->layer[i + 1]) {
			i++;
			continue;
		}
		while (j + 1 < w->n && w->layer[j + 1] == w->layer[i] &&
		       (j == i || w->wd[j + 1] == w->wd[i + 1])) {
			j++;
		}
		memset(&t, 0, sizeof t);
		t.net = n;
		t.layer = w->layer[i];
		t.w = w->wd[i + 1];
		t.xy = &w->xy[2 * i];
		t.n = j - i + 1;
		for (int e = 0; e < 2 && !pcb_bridge(&p->cu, &t); e++) {
			size_t pad = 0;
			size_t cross = 0;
			double d[2];

			if (pcb_exit(&p->cu, &t, e, &pad, &cross, at, d) !=
			    PCB_EXIT_OK) {
				*l = t.layer;
				return 0;
			}
		}
		i = j;
	}
	return 1;
}

// Does final pass k to way w (trim_pad, trim_own, cut_jogs,
// cut_corners), but where the way kept its copper apart from its net's
// (way_apart), or left its pads as it may (way_exits), and the pass
// would not.
static void polish(struct lat *a, struct way *w, int k)
{
	struct way c = *w;
	double at[2];
	int l = 0;
	int apart = way_apart(a->p, &a->qy, a->net, w, at, &l);
	int exits = way_exits(a->p, w, a->net, at, &l);

	c.xy = pcb_alloc((2 * w->n + 1) * sizeof *c.xy);
	c.layer = pcb_alloc((w->n + 1) * sizeof *c.layer);
	c.wd = pcb_alloc((w->n + 1) * sizeof *c.wd);
	memcpy(c.xy, w->xy, 2 * w->n * sizeof *c.xy);
	memcpy(c.layer, w->layer, w->n * sizeof *c.layer);
	memcpy(c.wd, w->wd, w->n * sizeof *c.wd);
	if (k == 0) {
		trim_pad(a, w);
	} else if (k == 1) {
		trim_own(a, w);
	} else if (k == 2) {
		cut_jogs(a, w);
	} else {
		cut_corners(a, w);
	}
	if ((apart && !way_apart(a->p, &a->qy, a->net, w, at, &l)) ||
	    (exits && !way_exits(a->p, w, a->net, at, &l))) {
		way_free(w);
		*w = c;
		return;
	}
	way_free(&c);
}

// Whether way w comes back over its source pad once off it, which
// trim_pad could not start it at: the way out to where it turns back
// a stub that its way off the pad is not; the point where it first
// left the pad into at, its layer into *l.
static int back_over(const struct lat *a, const struct way *w, double at[2],
		     int *l)
{
	const struct pcb_item *x = &a->p->it[a->src];
	size_t off = 0;

	for (size_t k = 1; k < w->n; k++) {
		int in = (x->layer < 0 || x->layer == w->layer[k]) &&
			 pcb_disk_gap(x, w->xy[2 * k], w->xy[(2 * k) + 1], 0) <=
				 0;

		if (!in && !off) {
			off = k;
		} else if (in && off) {
			at[0] = w->xy[2 * off];
			at[1] = w->xy[(2 * off) + 1];
			*l = w->layer[off];
			return 1;
		}
	}
	return 0;
}

// Whether way w still has a track or via past its start that joins
// copper of the source's piece (own_start), which trim_own could not
// start it at, the way so trimmed breaking a rule: what lies before it
// adds nothing to the net.  Its point into at, its layer into *l (-1
// for a via).
static int own_after(struct lat *a, const struct way *w, double at[2], int *l)
{
	size_t i = own_start(a, w);

	if (i == 0) {
		return 0;
	}
	at[0] = w->xy[2 * i];
	at[1] = w->xy[(2 * i) + 1];
	*l = w->layer[i] != w->layer[i + 1] ? -1 : w->layer[i];
	return 1;
}

// Lays way w of net n: its tracks and vias into the board and
// its items into piece.
static void lay(struct pnr *p, const struct way *w, int n, size_t piece)
{
	struct pcb *b = &p->b;
	size_t i = 0;
	size_t id = p->nway++;

	p->wpad = pcb_grow((void *)p->wpad, id, sizeof *p->wpad);
	p->whint = pcb_grow(p->whint, id, sizeof *p->whint);
	p->whint[id] = p->hintnow;
	p->wdecap = pcb_grow(p->wdecap, id, sizeof *p->wdecap);
	p->wdecap[id] = (uint8_t)(p->decapnow != 0);
	for (int e = 0; e < 2; e++) {
		size_t k = e ? w->n - 1 : 0;
		size_t at = 0;

		p->wpad[id][e].part = SIZE_MAX;
		if (w->n && pcb_pad_at(&p->cu, n, w->layer[k], w->xy[2 * k],
				       w->xy[(2 * k) + 1], &at)) {
			p->wpad[id][e].part = p->cu.it[at].part;
			p->wpad[id][e].pad = p->cu.it[at].pad;
		}
	}

	while (i + 1 < w->n) {
		size_t j = i;

		if (w->layer[i] != w->layer[i + 1]) {
			struct pcb_via v;

			memset(&v, 0, sizeof v);
			v.net = n;
			v.line = ++p->lines;
			v.x = w->xy[2 * i];
			v.y = w->xy[(2 * i) + 1];
			v.dia = b->via_dia;
			v.drill = b->via_drill;
			p->vway = pcb_grow(p->vway, b->nvia - p->nvia0,
					   sizeof *p->vway);
			p->vway[b->nvia - p->nvia0] = id;
			b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
			b->via[b->nvia++] = v;
			add_item(p, pcb_via_item(b, b->nvia - 1), piece);
			p->dr = pcb_grow(p->dr, p->ndr, sizeof *p->dr);
			p->dr[p->ndr].x = v.x;
			p->dr[p->ndr].y = v.y;
			p->dr[p->ndr].d = v.drill;
			p->dr[p->ndr].via = (long)b->nvia - 1;
			drill_bin(p, p->ndr++);
			i++;
			continue;
		}
		while (j + 1 < w->n && w->layer[j + 1] == w->layer[i] &&
		       (j == i || w->wd[j + 1] == w->wd[i + 1])) {
			j++;
		}
		if (j > i) {
			struct pcb_track t;

			memset(&t, 0, sizeof t);
			t.net = n;
			t.layer = w->layer[i];
			t.line = ++p->lines;
			t.w = w->wd[i + 1];
			t.n = j - i + 1;
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			for (size_t k = 0; k < t.n; k++) {
				t.xy[2 * k] = w->xy[2 * (i + k)];
				t.xy[(2 * k) + 1] = w->xy[(2 * (i + k)) + 1];
			}
			p->tway = pcb_grow(p->tway, b->ntrack - p->ntrack0,
					   sizeof *p->tway);
			p->tway[b->ntrack - p->ntrack0] = id;
			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = t;
			for (size_t k = 1; k < t.n; k++) {
				add_item(p, pcb_seg_item(b, b->ntrack - 1, k),
					 piece);
			}
		}
		i = j;
	}
	if (w->via_end &&
	    !(w->n >= 2 && w->layer[w->n - 1] != w->layer[w->n - 2])) {
		struct pcb_via v;

		memset(&v, 0, sizeof v);
		v.net = n;
		v.line = ++p->lines;
		v.x = w->xy[(2 * w->n) - 2];
		v.y = w->xy[(2 * w->n) - 1];
		v.dia = b->via_dia;
		v.drill = b->via_drill;
		p->vway =
			pcb_grow(p->vway, b->nvia - p->nvia0, sizeof *p->vway);
		p->vway[b->nvia - p->nvia0] = id;
		b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
		b->via[b->nvia++] = v;
		add_item(p, pcb_via_item(b, b->nvia - 1), piece);
		p->dr = pcb_grow(p->dr, p->ndr, sizeof *p->dr);
		p->dr[p->ndr].x = v.x;
		p->dr[p->ndr].y = v.y;
		p->dr[p->ndr].d = v.drill;
		p->dr[p->ndr].via = (long)b->nvia - 1;
		drill_bin(p, p->ndr++);
	}
}

static void lat_free(struct lat *a)
{
	for (size_t i = 0; i < a->nmade; i++) {
		free(a->pg[a->made[i]]);
	}
	free(a->pg);
	free(a->made);
	free(a->pour);
	free(a->via);
	free(a->dt);
	free(a->ray);
	free(a->stubw);
	free(a->lane);
	for (size_t i = 0; a->rows && i < a->npours * a->H; i++) {
		free(a->rows[i].x);
	}
	free(a->rows);
	free(a->pours);
	free_query(&a->qy);
}

// The nearest point of the target to (x, y), into t: (x, y) itself
// over a plane of the target.
static void nearest(const struct pnr *p, size_t target, int single, int n,
		    double x, double y, double t[2])
{
	double best = HUGE_VAL;

	t[0] = x;
	t[1] = y;
	if (!single && pnr_plane_at(p, n, x, y) == target) {
		return;
	}
	for (size_t i = 0; i < p->nit; i++) {
		const struct pcb_item *o = &p->it[i];
		double at[2];
		double d = 0;

		if (o->net != n ||
		    (single ? i != target :
			      pnr_find(p, p->piece[i]) != target)) {
			continue;
		}
		d = pcb_seg_dist((const double[2]){ x, y },
				 (const double[2]){ o->ax, o->ay },
				 (const double[2]){ o->bx, o->by }, at);
		if (d < best) {
			best = d;
			t[0] = at[0];
			t[1] = at[1];
		}
	}
}

// Whether a via hint gives pad item i a via of its own, not yet laid:
// 0 not, 1 out of the pad any way, 2 + WAY out of it that way.
static int via_hinted(const struct pnr *p, size_t i)
{
	size_t k = pnr_via_hint(p, i);

	return k == SIZE_MAX || pnr_via_own(p, i) ? 0 : 2 + p->h[k].way;
}

// Hashes the n bytes v into h (FNV-1a).
static uint64_t hash(uint64_t h, const void *v, size_t n)
{
	const unsigned char *c = v;

	for (size_t i = 0; i < n; i++) {
		h = (h ^ c[i]) * 1099511628211u;
	}
	return h;
}

// A hash of a join of pad src to the target as a connection alone: its
// net, layer, width and pad, the target pad if single, whether hints
// count and tracks may cross planes.
static uint64_t conn_key(const struct pnr *p, const struct pnr_conn *c,
			 size_t src, size_t target, int single, int nohints)
{
	uint64_t h = 14695981039346656037u;
	const int f[5] = { c->net, c->layer, single, nohints, p->planes };

	h = hash(h, f, sizeof f);
	h = hash(h, &c->width, sizeof c->width);
	h = hash(h, &src, sizeof src);
	if (single) {
		h = hash(h, &target, sizeof target);
	}
	return h;
}

// A hash of what try_join reads of a join of pad src to the target: the
// connection (conn_key), the parts placed, the copper and which of it
// is of the source's piece and which of the target's.  The copper is
// summed, a hash of each track, via and item, whatever the order pnr
// laid it in.
static uint64_t join_key(const struct pnr *p, const struct pnr_conn *c,
			 size_t src, size_t target, int single, int nohints)
{
	const struct pcb *b = &p->b;
	const uint64_t h0 = 14695981039346656037u;
	uint64_t h = conn_key(p, c, src, target, single, nohints);
	uint64_t sum = 0;
	size_t sr = pnr_find(p, p->piece[src]);

	for (size_t i = 0; i < b->npart; i++) {
		const struct pcb_part *q = &b->part[i];
		const int g[3] = { q->placed, q->rot, q->bottom };

		h = hash(h, g, sizeof g);
		h = hash(h, &q->x, sizeof q->x);
		h = hash(h, &q->y, sizeof q->y);
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const int g[2] = { t->net, t->layer };
		uint64_t e = hash(h0, g, sizeof g);

		e = hash(e, &t->w, sizeof t->w);
		sum += hash(e, t->xy, 2 * t->n * sizeof *t->xy);
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double g[4] = { v->x, v->y, v->dia, v->drill };

		sum += hash(hash(h0, &v->net, sizeof v->net), g, sizeof g);
	}
	for (size_t i = 0; i < p->nit; i++) {
		const struct pcb_item *o = &p->it[i];
		size_t r = pnr_find(p, p->piece[i]);
		const int g[3] = { o->kind, o->layer,
				   r == sr     ? 1 :
				   r == target ? 2 :
						 0 };
		const double x[5] = { o->ax, o->ay, o->bx, o->by, o->r };

		if (g[2]) {
			sum += hash(hash(h0, g, sizeof g), x, sizeof x);
		}
	}
	return hash(h, &sum, sizeof sum);
}

// Whether box b (x0 y0 x1 y1) meets the square of side 2 * r round
// point q.
static int near_point(const double b[4], const double q[2], double r)
{
	return b[0] <= q[0] + r && b[2] >= q[0] - r && b[1] <= q[1] + r &&
	       b[3] >= q[1] - r;
}

// A hash of points a and e and of the copper of net n near (NEAR_ENDS)
// either: the tracks and vias of the net that come so near, summed.
static uint64_t ends_key(const struct pnr *p, int n, const double a[2],
			 const double e[2])
{
	const struct pcb *b = &p->b;
	const uint64_t h0 = 14695981039346656037u;
	uint64_t sum = 0;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		double tb[4] = { HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL };

		if (t->net != n) {
			continue;
		}
		for (size_t k = 0; k < t->n; k++) {
			tb[0] = fmin(tb[0], t->xy[2 * k] - (t->w / 2));
			tb[1] = fmin(tb[1], t->xy[(2 * k) + 1] - (t->w / 2));
			tb[2] = fmax(tb[2], t->xy[2 * k] + (t->w / 2));
			tb[3] = fmax(tb[3], t->xy[(2 * k) + 1] + (t->w / 2));
		}
		if (near_point(tb, a, NEAR_ENDS) ||
		    near_point(tb, e, NEAR_ENDS)) {
			uint64_t h = hash(h0, &t->layer, sizeof t->layer);

			h = hash(h, &t->w, sizeof t->w);
			sum += hash(h, t->xy, 2 * t->n * sizeof *t->xy);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double g[4] = { v->x, v->y, v->dia, v->drill };
		const double vb[4] = { v->x - (v->dia / 2), v->y - (v->dia / 2),
				       v->x + (v->dia / 2),
				       v->y + (v->dia / 2) };

		if (v->net == n && (near_point(vb, a, NEAR_ENDS) ||
				    near_point(vb, e, NEAR_ENDS))) {
			sum += hash(h0, g, sizeof g);
		}
	}
	sum = hash(hash(sum, a, 2 * sizeof *a), e, 2 * sizeof *e);
	return sum;
}

// Blocks the cells of the search within 0.1 mm of point at, on layer l
// (every layer, and vias there too, if l < 0).
static void block_at(struct lat *a, const double at[2], int l)
{
	size_t LC = a->W * a->H;
	long cc[4];

	if (!cells_of(a, at[0] - 0.1, at[1] - 0.1, at[0] + 0.1, at[1] + 0.1,
		      cc)) {
		return;
	}
	for (size_t m = 0; m < a->L; m++) {
		if (l >= 0 && (int)m != l) {
			continue;
		}
		for (long jj = cc[1]; jj <= cc[3]; jj++) {
			for (long ii = cc[0]; ii <= cc[2]; ii++) {
				size_t q = ((size_t)jj * a->W) + (size_t)ii;
				size_t n = (m * LC) + q;

				cell_page(a, n)->blk[n % PG] = 2;
				if (l < 0) {
					a->via[q] = 2;
				}
			}
		}
	}
}

// Tries to join pad src to the target (a piece's root, or with single a
// pad item) in windows of growing size; whether it did.  A join tried
// and failed on the same board is not tried again: it fails as before.
static int try_join(struct pnr *p, const struct pnr_conn *c, size_t src,
		    size_t target, int single, int nohints, size_t piece)
{
	const struct pcb *b = &p->b;
	static const double grow[] = { 2, 6, 20, 1e9 };
	struct pcb_spot s = pcb_spot_of(&p->cu, src);
	double t[2];
	int via_out = nohints ? 0 : via_hinted(p, src);
	int seeded = 0;
	double bound = 0;
	double most = 0; // The widest window a way within the bound needs.
	uint64_t key = 0;
	double within = 0;
	int capped = 0;
	uint64_t ck = conn_key(p, c, src, target, single, nohints);
	// The connection to this target, for the fails.
	uint64_t fk = hash(ck, &target, sizeof target);
	uint64_t ek = 0;

	key = join_key(p, c, src, target, single, nohints);
	for (size_t k = 0; k < p->ntried; k++) {
		const struct pnr_tried *y = &p->tried[k];

		// A join that ran out of steps is not tried again.
		if (y->capped ? y->key == ck : y->key == key) {
			p->within = fmax(p->within, y->within);
			p->capped |= y->capped;
			return 0;
		}
	}
	p->jleft = PNR_JOIN_STEPS;
	nearest(p, target, single, c->net, s.x, s.y, t);
	ek = ends_key(p, c->net, (const double[2]){ s.x, s.y }, t);
	// A join that failed FAILS times waits for its net's copper near
	// its ends to change.
	for (size_t k = 0; k < p->nfails; k++) {
		const struct pnr_fail *y = &p->fails[k];

		if (y->key == fk && y->n >= FAILS && y->ends == ek) {
			p->within = fmax(p->within, y->within);
			return 0;
		}
	}
	bound = (DETOUR * hypot(s.x - t[0], s.y - t[1])) + DETOUR_ADD;
	most = ((bound - hypot(s.x - t[0], s.y - t[1])) / 2) + 1;
	for (size_t gi = 0; gi < sizeof grow / sizeof grow[0]; gi++) {
		struct lat a;
		double gw = fmin(grow[gi], most);
		double x0 = fmax(fmin(s.x, t[0]) - gw, b->board[0]);
		double y0 = fmax(fmin(s.y, t[1]) - gw, b->board[1]);
		double x1 = fmin(fmax(s.x, t[0]) + gw, b->board[2]);
		double y1 = fmin(fmax(s.y, t[1]) + gw, b->board[3]);
		int ok = 0;
		int shut = 0; // Whether shut in (search) with nothing blocked.
		long took = 0; // The steps of its last search.
		int marked = 0; // Whether cells were blocked where ways failed.
		int whole = x0 <= b->board[0] && y0 <= b->board[1] &&
			    x1 >= b->board[2] && y1 >= b->board[3];
		struct lbound lbd; // Of the window.

		memset(&a, 0, sizeof a);
		a.p = p;
		a.net = c->net;
		a.layer = nohints ? -1 : c->layer;
		a.nohints = nohints;
		a.w = c->width;
		a.neck = fmin(c->width, b->net[c->net].neckmin);
		a.src = src;
		a.stubw = pcb_alloc((4 * b->nlayer + 1) * sizeof *a.stubw);
		a.ax = um(s.x);
		a.ay = um(s.y);
		a.i0 = (long)floor(((x0 / UM) - (double)a.ax) / PITCH);
		a.j0 = (long)floor(((y0 / UM) - (double)a.ay) / PITCH);
		a.W = (size_t)((long)ceil(((x1 / UM) - (double)a.ax) / PITCH) -
			       a.i0 + 1);
		a.H = (size_t)((long)ceil(((y1 / UM) - (double)a.ay) / PITCH) -
			       a.j0 + 1);
		a.L = b->nlayer;
		a.N = a.W * a.H * a.L;
		a.target = target;
		a.single = single;
		a.bound = bound;
		a.pg = pcb_alloc((((a.N + PG - 1) / PG) + 1) * sizeof *a.pg);
		page_clear(&a.none);
		for (size_t i = 0; i < (a.N + PG - 1) / PG; i++) {
			a.pg[i] = &a.none;
		}
		a.srcroot = pnr_find(p, p->piece[src]);
		a.pour = pcb_alloc((a.W * a.H) + 1);
		a.via = pcb_alloc((a.W * a.H) + 1);
		a.dt = pcb_alloc((((a.W / CS) + 2) * ((a.H / CS) + 2)) *
				 sizeof *a.dt);
		memset(&lbd, 0, sizeof lbd);
		lbd.i0 = a.i0;
		lbd.j0 = a.j0;
		lbd.W = a.W;
		lbd.H = a.H;
		a.lbd = &lbd;
		goals(&a);
		distances(&a);
		// With pours the search ends only when it runs out.
		for (size_t z = 0; a.npours && z < a.N; z++) {
			if (!made(&a, z)) {
				z |= PG - 1; // Nor a goal.
				continue;
			}
			a.live += goal_of(&a, z) != 0;
		}
		if (!a.npours) {
			a.live = goals_live(&a, &s, via_out);
			seeded |= a.nseed != 0;
		}
		for (int k = 0; k < TRIES && !ok && p->jleft >= 0; k++) {
			struct way w = { NULL, NULL, NULL, 0, 0 };
			int r = search(&a, src, via_out, &w);
			double at[2];
			int l = 0;

			seeded |= a.nseed != 0;

			took = a.took;
			if (r == 0) {
				shut = a.shut && !marked;
				way_free(&w);
				break;
			}
			if (r == -2) {
				marked = 1;
				block_at(&a, a.fat, a.fl);
			}
			if (r < 0) {
				way_free(&w);
				continue;
			}
			if (way_fits(&a, &w, 0, at, &l)) {
				for (int pass = 0; pass < 4; pass++) {
					polish(&a, &w, pass);
				}
				ok = !back_over(&a, &w, at, &l) &&
				     !own_after(&a, &w, at, &l) &&
				     way_apart(p, &a.qy, c->net, &w, at, &l) &&
				     way_exits(p, &w, c->net, at, &l);
				if (ok) {
					lay(p, &w, c->net, piece);
				}
			}
			if (!ok) {
				// Blocked where it failed, and again.
				marked = 1;
				block_at(&a, at, l);
			}
			way_free(&w);
		}
		lat_free(&a);
		free(lbd.lb);
		free(lbd.k);
		free(lbd.free);
		if (ok) {
			return 1;
		}
		if (p->jleft < 0 ||
		    (!shut && gw < most && !whole && p->jleft < took)) {
			// Out of steps, or short of those the last search took,
			// which one in a wider window takes again before it
			// comes further: tried no further, nor again.
			capped = 1;
			key = ck;
			p->capped = 1;
			break;
		}
		// Every cell the search could come to was in the window: a
		// wider one holds no more, so the join fails as in the widest.
		if (shut) {
			gw = most;
			whole = fmin(s.x, t[0]) - gw <= b->board[0] &&
				fmin(s.y, t[1]) - gw <= b->board[1] &&
				fmax(s.x, t[0]) + gw >= b->board[2] &&
				fmax(s.y, t[1]) + gw >= b->board[3];
		}
		if (gw >= most && !whole) {
			p->within = fmax(p->within, bound);
			within = bound;
		}
		if (gw >= most || whole) {
			break;
		}
	}
	if (via_out && !seeded) {
		p->h[pnr_via_hint(p, src)].noroom = 1;
	}
	// Failed within the budget, not for want of it: so again.
	if (p->steps <= p->budget) {
		p->tried = pcb_grow(p->tried, p->ntried, sizeof *p->tried);
		p->tried[p->ntried].key = key;
		p->tried[p->ntried].capped = capped;
		p->tried[p->ntried++].within = within;
	}
	if (!capped) {
		size_t k = 0;

		while (k < p->nfails && p->fails[k].key != fk) {
			k++;
		}
		if (k == p->nfails) {
			p->fails =
				pcb_grow(p->fails, p->nfails, sizeof *p->fails);
			p->fails[p->nfails++].key = fk;
		}
		p->fails[k].n++;
		p->fails[k].ends = ek;
		p->fails[k].within = within;
	}
	return 0;
}

// The pad of piece a of net n but pad x nearest the copper of piece c,
// or SIZE_MAX.
static size_t pad_near(const struct pnr *p, int n, size_t a, size_t c, size_t x)
{
	double best = HUGE_VAL;
	size_t got = SIZE_MAX;

	for (size_t i = 0; i < p->nit; i++) {
		if (i == x || p->it[i].net != n || p->it[i].kind != PCB_PAD ||
		    pnr_find(p, p->piece[i]) != a) {
			continue;
		}
		for (size_t j = 0; j < p->nit; j++) {
			double d = 0;

			if (p->it[j].net != n ||
			    pnr_find(p, p->piece[j]) != c) {
				continue;
			}
			d = item_dist(&p->it[i], &p->it[j]);
			if (d < best) {
				best = d;
				got = i;
			}
		}
	}
	return got;
}

// Joins a decoupling capacitor's pad to its pin by a track from the
// middle of the one to the middle of the other, no longer than its
// most: straight, else by a run along x or y and one at 45 degrees,
// else at a right angle, leaving each pad as it may (way_exits);
// whether it did.
static int decap_join(struct pnr *p, const struct pnr_conn *c, size_t piece)
{
	const struct pcb_item *x = &p->it[c->from];
	const struct pcb_item *y = &p->it[c->to];
	struct pcb_spot sa = pcb_spot_of(&p->cu, c->from);
	struct pcb_spot sc = pcb_spot_of(&p->cu, c->to);
	double ax = sa.x;
	double ay = sa.y;
	double tx = sc.x;
	double ty = sc.y;
	double dx = tx - ax;
	double dy = ty - ay;
	double ux = dx < 0 ? -1 : 1;
	double uy = dy < 0 ? -1 : 1;
	double d = fmin(fabs(dx), fabs(dy));
	// Corners of the ways tried, in turn; the first none, for straight.
	const double mid[5][2] = {
		{ 0, 0 },
		{ tx - (ux * d), ty - (uy * d) },
		{ ax + (ux * d), ay + (uy * d) },
		{ tx, ay },
		{ ax, ty },
	};
	int l = x->layer >= 0 ? x->layer : y->layer >= 0 ? y->layer : 0;
	struct query qy = { NULL, 0, NULL, 0, 0 };
	int ok = 0;

	// Not into a pad heating a small part, whose way is a neck (try_join).
	if ((x->layer >= 0 && y->layer >= 0 && x->layer != y->layer) ||
	    hypot(dx, dy) > c->most ||
	    heat_width(p, c->from, c->width) < c->width - 1e-9 ||
	    heat_width(p, c->to, c->width) < c->width - 1e-9) {
		return 0;
	}
	for (int k = 0; k < 5 && !ok; k++) {
		struct way w = { NULL, NULL, NULL, 0, 0 };
		double len = 0;

		way_add(&w, ax, ay, l, 0);
		if (k) {
			way_add(&w, mid[k][0], mid[k][1], l, c->width);
		}
		way_add(&w, tx, ty, l, c->width);
		ok = 1;
		for (size_t i = 0; i + 1 < w.n && ok; i++) {
			struct pcb_item t;
			double at[2];

			memset(&t, 0, sizeof t);
			t.kind = PCB_SEG;
			t.net = c->net;
			t.layer = l;
			t.ax = w.xy[2 * i];
			t.ay = w.xy[(2 * i) + 1];
			t.bx = w.xy[(2 * i) + 2];
			t.by = w.xy[(2 * i) + 3];
			t.r = c->width / 2;
			t.track = SIZE_MAX;
			pcb_item_box(&t);
			len += hypot(t.bx - t.ax, t.by - t.ay);
			ok = pcb_square_run(t.bx - t.ax, t.by - t.ay) &&
			     hypot(t.bx - t.ax, t.by - t.ay) >= SHORT - 1e-9 &&
			     fits(p, &qy, &t, SLACK, 0, at);
		}
		ok = ok && len <= c->most && w.n >= 2 &&
		     way_exits(p, &w, c->net, (double[2]){ 0, 0 },
			       (int[1]){ 0 }) &&
		     way_apart(p, &qy, c->net, &w, (double[2]){ 0, 0 },
			       (int[1]){ 0 });
		if (ok) {
			lay(p, &w, c->net, piece);
		}
		way_free(&w);
	}
	free_query(&qy);
	return ok;
}

// Whether straight run g of track t, middle to middle of pads i and j,
// joins them as the search cannot: a bridge (pcb_bridge), or leaving
// each pad as it may (pcb_exit) across a gap too short for a stub out
// of the one and the least run into the other, a width each and the
// lattice's rounding; either touching no other copper of its net, which
// a shorter way would join.
static int straight_ok(struct pnr *p, struct query *qy,
		       const struct pcb_item *g, const struct pcb_track *t,
		       size_t i, size_t j)
{
	const struct pcb_spot s[2] = { pcb_spot_of(&p->cu, i),
				       pcb_spot_of(&p->cu, j) };
	int alx = fabs(t->xy[3] - t->xy[1]) < PCB_SQUARE;
	double gap = fabs(alx ? t->xy[2] - t->xy[0] : t->xy[3] - t->xy[1]) -
		     ((alx ? s[0].w + s[1].w : s[0].h + s[1].h) / 2);
	size_t pad = 0;
	size_t cross = 0;
	double at[2];
	double d[2];
	size_t n = 0;
	double sg = 0;
	struct pcb_item e;

	if (!pcb_bridge(&p->cu, t) &&
	    (s[0].diag || s[1].diag || gap < PCB_SQUARE ||
	     gap >= (2 * t->w) + (PITCH * UM) ||
	     pcb_exit(&p->cu, t, 0, &pad, &cross, at, d) != PCB_EXIT_OK ||
	     pad != i ||
	     pcb_exit(&p->cu, t, 1, &pad, &cross, at, d) != PCB_EXIT_OK ||
	     pad != j)) {
		return 0;
	}
	// Of the run, the line across the gap, pad edge to pad edge:
	// copper of the net in the pads (a track into the target's middle)
	// does not count.
	sg = alx ? (t->xy[2] > t->xy[0] ? 1 : -1) :
		   (t->xy[3] > t->xy[1] ? 1 : -1);
	memset(&e, 0, sizeof e);
	e.kind = PCB_SEG;
	e.net = g->net;
	e.layer = g->layer;
	e.ax = t->xy[0] + (alx ? sg * s[0].w / 2 : 0);
	e.ay = t->xy[1] + (alx ? 0 : sg * s[0].h / 2);
	e.bx = t->xy[2] - (alx ? sg * s[1].w / 2 : 0);
	e.by = t->xy[3] - (alx ? 0 : sg * s[1].h / 2);
	pcb_item_box(&e);
	n = query(p, qy, g->box);
	for (size_t k = 0; k < n; k++) {
		size_t o = qy->got[k];

		if (o != i && o != j && p->it[o].net == g->net &&
		    pcb_same_layer(&p->it[o], g) &&
		    pcb_gap(&p->it[o], &e, at) <= PCB_TOUCH) {
			return 0;
		}
	}
	return 1;
}

// Joins a pad of piece ra to one of the target (piece rc, or with to
// not SIZE_MAX that pad) facing it along x or y by one straight run,
// middle to middle, where it joins them as the search cannot
// (straight_ok) and it fits: the shortest of them; whether it did.
static int straight_join(struct pnr *p, const struct pnr_conn *c, size_t ra,
			 size_t rc, int nohints)
{
	struct query qy = { NULL, 0, NULL, 0, 0 };
	struct way best = { NULL, NULL, NULL, 0, 0 };
	double most = HUGE_VAL;

	for (size_t i = 0; i < p->nit; i++) {
		const struct pcb_item *x = &p->it[i];
		struct pcb_spot sa;

		if (x->kind != PCB_PAD || x->net != c->net ||
		    pnr_find(p, p->piece[i]) != ra ||
		    (!nohints && via_hinted(p, i)) ||
		    heat_width(p, i, c->width) < c->width - 1e-9) {
			continue;
		}
		sa = pcb_spot_of(&p->cu, i);
		for (size_t j = 0; j < p->nit; j++) {
			const struct pcb_item *y = &p->it[j];
			int l = x->layer >= 0 ? x->layer : y->layer;
			struct pcb_spot sc;
			struct pcb_track t;
			struct pcb_item g;
			double xy[4];
			double at[2];
			double len = 0;
			struct way run = { NULL, NULL, NULL, 0, 0 };

			if (y->kind != PCB_PAD || y->net != c->net ||
			    (c->to != SIZE_MAX ?
				     j != c->to :
				     pnr_find(p, p->piece[j]) != rc) ||
			    (x->layer >= 0 && y->layer >= 0 &&
			     x->layer != y->layer) ||
			    (!nohints && c->layer >= 0 && l >= 0 &&
			     l != c->layer) ||
			    (!nohints && via_hinted(p, j)) ||
			    heat_width(p, j, c->width) < c->width - 1e-9) {
				continue;
			}
			sc = pcb_spot_of(&p->cu, j);
			l = l >= 0		      ? l :
			    !nohints && c->layer >= 0 ? c->layer :
							0;
			xy[0] = snap(sa.x);
			xy[1] = snap(sa.y);
			xy[2] = snap(sc.x);
			xy[3] = snap(sc.y);
			len = hypot(xy[2] - xy[0], xy[3] - xy[1]);
			memset(&t, 0, sizeof t);
			t.net = c->net;
			t.layer = l;
			t.w = c->width;
			t.xy = xy;
			t.n = 2;
			if (len >= most ||
			    (fabs(xy[2] - xy[0]) >= PCB_SQUARE &&
			     fabs(xy[3] - xy[1]) >= PCB_SQUARE)) {
				continue;
			}
			memset(&g, 0, sizeof g);
			g.kind = PCB_SEG;
			g.net = c->net;
			g.layer = l;
			g.ax = xy[0];
			g.ay = xy[1];
			g.bx = xy[2];
			g.by = xy[3];
			g.r = c->width / 2;
			g.track = SIZE_MAX;
			pcb_item_box(&g);
			if (!straight_ok(p, &qy, &g, &t, i, j) ||
			    !fits(p, &qy, &g, SLACK, nohints, at)) {
				continue;
			}
			way_add(&run, xy[0], xy[1], l, 0);
			way_add(&run, xy[2], xy[3], l, c->width);
			if (!way_apart(p, &qy, c->net, &run, at, &l)) {
				way_free(&run);
				continue;
			}
			way_free(&best);
			best = run;
			memset(&run, 0, sizeof run);
			most = len;
		}
	}
	free_query(&qy);
	if (best.n == 2) {
		lay(p, &best, c->net, ra);
	}
	way_free(&best);
	return most < HUGE_VAL;
}

// Whether a plane of piece r lies under pad item i.
static int plane_under(const struct pnr *p, size_t i, size_t r)
{
	struct pcb_spot s = pcb_spot_of(&p->cu, i);

	return pnr_plane_at(p, p->it[i].net, s.x, s.y) == r;
}

// Makes connection c (pnr_route); whether it did.
static int route_conn(struct pnr *p, const struct pnr_conn *c, int nohints)
{
	size_t ra = pnr_find(p, p->piece[c->from]);
	size_t rc = c->to != SIZE_MAX ? pnr_find(p, p->piece[c->to]) :
					pnr_find(p, c->c);
	size_t other = SIZE_MAX;
	size_t next = SIZE_MAX;

	if (ra == rc) {
		return 1;
	}
	if (c->decap && decap_join(p, c, ra)) {
		p->up[rc] = ra;
		return 1;
	}
	if (straight_join(p, c, ra, rc, nohints)) {
		p->up[rc] = ra;
		return 1;
	}
	if (c->to != SIZE_MAX) {
		if (try_join(p, c, c->from, c->to, 1, nohints, ra) ||
		    try_join(p, c, c->to, c->from, 1, nohints, ra)) {
			p->up[rc] = ra;
			return 1;
		}
		return 0;
	}
	if (try_join(p, c, c->from, rc, 0, nohints, ra)) {
		p->up[rc] = ra;
		return 1;
	}
	// Not into a pad of a via of its own, which the way would miss,
	// nor of one over a plane of the target, a via's way to it.
	other = (nohints || !via_hinted(p, c->from)) &&
				!plane_under(p, c->from, rc) ?
			pad_near(p, c->net, rc, ra, SIZE_MAX) :
			SIZE_MAX;
	if (other != SIZE_MAX && try_join(p, c, other, ra, 0, nohints, rc)) {
		p->up[ra] = rc;
		return 1;
	}
	// Each of those pads walled in by copper of other nets: from the
	// next nearest pad of either piece.
	next = pad_near(p, c->net, ra, rc, c->from);
	if (next != SIZE_MAX && try_join(p, c, next, rc, 0, nohints, ra)) {
		p->up[rc] = ra;
		return 1;
	}
	next = other != SIZE_MAX ? pad_near(p, c->net, rc, ra, other) :
				   SIZE_MAX;
	if (next != SIZE_MAX && try_join(p, c, next, ra, 0, nohints, rc)) {
		p->up[ra] = rc;
		return 1;
	}
	return 0;
}

// The hint line that shapes connection c's way: its width or layer
// hint's, else a via hint's of a pad of it; 0 for none.
static int conn_hint(const struct pnr *p, const struct pnr_conn *c, int nohints)
{
	size_t k = SIZE_MAX;

	if (nohints) {
		return 0;
	}
	if (c->hintline) {
		return c->hintline;
	}
	k = pnr_via_hint(p, c->from);
	if (k == SIZE_MAX && c->to != SIZE_MAX) {
		k = pnr_via_hint(p, c->to);
	}
	return k == SIZE_MAX ? 0 : p->h[k].line;
}

// Joins the pieces of the items of net n from item i0 on to those of
// the other copper of the net they touch.
static void join_touched(struct pnr *p, int n, size_t i0)
{
	struct query qy = { NULL, 0, NULL, 0, 0 };

	for (size_t i = i0; i < p->nit; i++) {
		const struct pcb_item *t = &p->it[i];
		size_t nq = query(p, &qy, t->box);

		for (size_t k = 0; k < nq; k++) {
			size_t o = qy.got[k];
			size_t ri = pnr_find(p, p->piece[i]);
			size_t ro = pnr_find(p, p->piece[o]);

			if (p->it[o].net == n && ri != ro &&
			    pcb_joins(t, &p->it[o])) {
				p->up[ro] = ri;
			}
		}
	}
	free_query(&qy);
}

int pnr_route(struct pnr *p, const struct pnr_conn *c, int nohints)
{
	int ok = 0;
	size_t i0 = p->nit;

	p->hintnow = conn_hint(p, c, nohints);
	p->decapnow = c->decap;
	p->within = 0;
	p->capped = 0;
	ok = route_conn(p, c, nohints);
	if (ok) {
		join_touched(p, c->net, i0);
	}
	p->hintnow = 0;
	p->decapnow = 0;
	return ok;
}

// Track i with the corner at point k cut at 45 degrees, legs its
// width, as pcbcheck would cut it (pcb_cut_noted), if the cut keeps
// the rules (fits); whether it did.
static int cut_noted(struct pnr *p, struct query *qy, size_t i, size_t k)
{
	struct pcb_track *t = &p->b.track_[i];
	const double *a = &t->xy[(2 * k) - 2];
	double la = hypot(a[2] - a[0], a[3] - a[1]);
	double lc = hypot(a[4] - a[2], a[5] - a[3]);
	int keep[2] = { la - t->w >= PCB_SQUARE, lc - t->w >= PCB_SQUARE };
	struct pcb_item s;
	double at[2];
	double c[4];
	double *xy = NULL;
	size_t n = 0;

	pcb_cut_ends(a, t->w, c);
	memset(&s, 0, sizeof s);
	s.kind = PCB_SEG;
	s.net = t->net;
	s.layer = t->layer;
	s.ax = snap(c[0]);
	s.ay = snap(c[1]);
	s.bx = snap(c[2]);
	s.by = snap(c[3]);
	// The run laid in place of the corner, from the point before where
	// the cut takes a leg whole, goes at 45 degrees as written.
	if (!exactly_square(keep[0] ? s.ax : a[0], keep[0] ? s.ay : a[1],
			    keep[1] ? s.bx : a[4], keep[1] ? s.by : a[5])) {
		return 0;
	}
	s.r = t->w / 2;
	s.track = SIZE_MAX;
	pcb_item_box(&s);
	if (!fits(p, qy, &s, SLACK, 0, at)) {
		return 0;
	}
	xy = pcb_alloc(2 * (t->n + 1) * sizeof *xy);
	for (size_t m = 0; m < t->n; m++) {
		if (m != k) {
			xy[2 * n] = t->xy[2 * m];
			xy[(2 * n++) + 1] = t->xy[(2 * m) + 1];
			continue;
		}
		// A leg the whole run: the cut starts (ends) where it does.
		if (keep[0]) {
			xy[2 * n] = s.ax;
			xy[(2 * n++) + 1] = s.ay;
		}
		if (keep[1]) {
			xy[2 * n] = s.bx;
			xy[(2 * n++) + 1] = s.by;
		}
	}
	free(t->xy);
	t->xy = xy;
	t->n = n;
	return 1;
}

// Whether the run from (ax, ay) to (bx, by) of track t keeps the rules
// (fits), into at where not.
static int track_run_fits(struct pnr *p, struct query *qy,
			  const struct pcb_track *t, double ax, double ay,
			  double bx, double by)
{
	struct pcb_item s;
	double at[2];

	memset(&s, 0, sizeof s);
	s.kind = PCB_SEG;
	s.net = t->net;
	s.layer = t->layer;
	s.ax = ax;
	s.ay = ay;
	s.bx = bx;
	s.by = by;
	s.r = t->w / 2;
	s.track = (size_t)(t - p->b.track_);
	pcb_item_box(&s);
	return fits(p, qy, &s, SLACK, 0, at);
}

// Whether the n points xy of track t keep the shape pcbcheck notes
// none of but a jog or a right angle (pcb(5), Shape): no run under
// PCB_SHORT_RUN and no acute turn, but in a pad or on a via of its net.
static int points_ok(const struct pnr *p, const struct pcb_track *t,
		     const double *xy, size_t n)
{
	for (size_t j = 1; j < n; j++) {
		const double *a = &xy[(2 * j) - 2];

		if (hypot(a[2] - a[0], a[3] - a[1]) < PCB_SHORT_RUN - 1e-6 &&
		    !(pcb_in_pad_or_via(&p->cu, t, a[0], a[1]) &&
		      pcb_in_pad_or_via(&p->cu, t, a[2], a[3]))) {
			return 0;
		}
		if (j + 1 < n) {
			double ux = a[2] - a[0];
			double uy = a[3] - a[1];
			double vx = a[4] - a[2];
			double vy = a[5] - a[3];

			if ((ux * vx) + (uy * vy) < -PCB_SQUARE *
							    hypot(ux, uy) *
							    hypot(vx, vy) &&
			    !pcb_in_pad_or_via(&p->cu, t, a[2], a[3])) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether track t with the n points xy leaves the pads it ends in as
// it may (pcb_exit) where it did.
static int exits_kept(const struct pnr *p, const struct pcb_track *t,
		      double *xy, size_t n)
{
	struct pcb_track u = *t;

	u.xy = xy;
	u.n = n;
	for (int e = 0; e < 2; e++) {
		size_t pad = 0;
		size_t cross = 0;
		double at[2];
		double d[2];

		if (pcb_exit(&p->cu, &u, e, &pad, &cross, at, d) !=
			    PCB_EXIT_OK &&
		    pcb_exit(&p->cu, t, e, &pad, &cross, at, d) ==
			    PCB_EXIT_OK) {
			return 0;
		}
	}
	return 1;
}

// Track i with the jog of run j taken the way round pcbcheck finds
// (pcb_jog_noted: kind, 1 by corner m, 2 straight), if its runs keep
// the rules (fits); a run that then goes back along the line of the
// run before it is cut back to where that run started, and the track
// left keeps the shape (points_ok); whether it did.
static int round_noted(struct pnr *p, struct query *qy, size_t i, size_t j,
		       int kind, const double m[2])
{
	struct pcb_track *t = &p->b.track_[i];
	const double *a = &t->xy[(2 * j) - 4]; // Points j - 2 to j + 1.
	double *xy = NULL;
	size_t n = 0;
	int again = 1;

	// The runs laid in place of the jog go along x or y or at 45
	// degrees as written.
	if (kind == 1 ? !exactly_square(a[0], a[1], snap(m[0]), snap(m[1])) ||
				!exactly_square(snap(m[0]), snap(m[1]), a[6],
						a[7]) :
			!exactly_square(a[0], a[1], a[6], a[7])) {
		return 0;
	}
	if (kind == 1 ? !track_run_fits(p, qy, t, a[0], a[1], snap(m[0]),
					snap(m[1])) ||
				!track_run_fits(p, qy, t, snap(m[0]),
						snap(m[1]), a[6], a[7]) :
			!track_run_fits(p, qy, t, a[0], a[1], a[6], a[7])) {
		return 0;
	}
	xy = pcb_alloc(2 * (t->n + 1) * sizeof *xy);
	for (size_t k = 0; k < t->n; k++) {
		if (k == j - 1 && kind == 1) {
			xy[2 * n] = snap(m[0]);
			xy[(2 * n++) + 1] = snap(m[1]);
		} else if (k != j - 1 && k != j) {
			xy[2 * n] = t->xy[2 * k];
			xy[(2 * n++) + 1] = t->xy[(2 * k) + 1];
		}
	}
	// A run back along the line of the run before it, which lies on
	// that run or on itself.
	while (again) {
		again = 0;
		for (size_t k = 1; k + 1 < n && !again; k++) {
			const double *c = &xy[(2 * k) - 2];
			double ux = c[2] - c[0];
			double uy = c[3] - c[1];
			double vx = c[4] - c[2];
			double vy = c[5] - c[3];

			if (fabs((ux * vy) - (uy * vx)) <=
				    PCB_SQUARE * hypot(ux, uy) *
					    hypot(vx, vy) &&
			    (ux * vx) + (uy * vy) <= 0) {
				memmove(&xy[2 * k], &xy[(2 * k) + 2],
					2 * (n - k - 1) * sizeof *xy);
				n--;
				again = 1;
			}
		}
	}
	if (n < 2 || !points_ok(p, t, xy, n) || !exits_kept(p, t, xy, n)) {
		free(xy);
		return 0;
	}
	free(t->xy);
	t->xy = xy;
	t->n = n;
	return 1;
}

void pnr_mend_noted(struct pnr *p)
{
	struct pcb *b = &p->b;
	struct query qy = { NULL, 0, NULL, 0, 0 };
	size_t most = 1; // Each mend takes one of the notes there were.
	int mended = 1;

	for (size_t i = p->ntrack0; i < b->ntrack; i++) {
		most += 2 * b->track_[i].n;
	}
	while (mended && most--) {
		mended = 0;
		pnr_begin(p);
		for (size_t i = p->ntrack0; i < b->ntrack && !mended; i++) {
			for (size_t k = 1; k < b->track_[i].n && !mended; k++) {
				double m[2];
				int kind = pcb_jog_noted(&p->cu, i, k, m);

				mended = (kind &&
					  round_noted(p, &qy, i, k, kind, m)) ||
					 (k + 1 < b->track_[i].n &&
					  pcb_cut_noted(&p->cu, i, k) &&
					  cut_noted(p, &qy, i, k));
			}
		}
		free_query(&qy);
	}
}

// ---- Placing

// Whether an overlap statement lets the courtyards of q and o overlap.
static int overlap_ok(const struct pcb *b, size_t q, size_t o)
{
	for (size_t i = 0; i < b->noverlap; i++) {
		const struct pcb_overlap *v = &b->overlap[i];

		if ((v->a == q && v->c == o) || (v->a == o && v->c == q)) {
			return 1;
		}
	}
	return 0;
}

// The box of part q's courtyard and of the keep-outs of its holes.
static void reach_box(const struct pcb *b, const struct pcb_part *q,
		      double c[4])
{
	pcb_court(q, c);
	for (size_t m = 0; m < q->fp->npad + q->fp->nnpth; m++) {
		struct pcb_disk d;

		if (m < q->fp->npad ?
			    pcb_keepout(b, q, m, &d) :
			    pcb_npth_keepout(q, m - q->fp->npad, &d)) {
			c[0] = fmin(c[0], d.x - d.r);
			c[1] = fmin(c[1], d.y - d.r);
			c[2] = fmax(c[2], d.x + d.r);
			c[3] = fmax(c[3], d.y + d.r);
		}
		if (m < q->fp->npad && q->fp->pad[m].far) {
			struct pcb_spot s;
			double t[4];

			pcb_spot(b, q, m, &s);
			pcb_spot_box(&s, t);
			c[0] = fmin(c[0], t[0]);
			c[1] = fmin(c[1], t[1]);
			c[2] = fmax(c[2], t[2]);
			c[3] = fmax(c[3], t[3]);
		}
	}
}

// The cell of the grid of reach along x (y if along_y) that coordinate
// v falls in, clamped to the grid.
static size_t reach_cell(const struct pnr *p, double v, int along_y)
{
	double f = floor((v - p->b.board[along_y]) / REACH_CELL);
	size_t n = along_y ? p->rh : p->rw;

	return f < 0 ? 0 : f >= (double)n ? n - 1 : (size_t)f;
}

// The cells of the grid of reach that box c meets, clamped to the grid,
// into r: x0, y0, x1, y1.
static void reach_cells(const struct pnr *p, const double c[4], size_t r[4])
{
	r[0] = reach_cell(p, c[0], 0);
	r[1] = reach_cell(p, c[1], 1);
	r[2] = reach_cell(p, c[2], 0);
	r[3] = reach_cell(p, c[3], 1);
}

void pnr_reach(struct pnr *p, size_t q)
{
	const struct pcb *b = &p->b;
	size_t nc = 0;

	free((void *)p->reach);
	p->reach = pcb_alloc((b->npart + 1) * sizeof *p->reach);
	for (size_t o = 0; o < b->npart; o++) {
		if (o != q && b->part[o].placed) {
			reach_box(b, &b->part[o], p->reach[o]);
		}
	}
	reach_free(p);
	p->rw = (size_t)fmax((b->board[2] - b->board[0]) / REACH_CELL, 0) + 1;
	p->rh = (size_t)fmax((b->board[3] - b->board[1]) / REACH_CELL, 0) + 1;
	nc = p->rw * p->rh;
	p->rstart = pcb_alloc((nc + 2) * sizeof *p->rstart);
	// Counted into the cell after each, summed, then filled.
	for (int pass = 0; pass < 2; pass++) {
		for (size_t o = 0; o < b->npart; o++) {
			size_t r[4];

			if (o == q || !b->part[o].placed) {
				continue;
			}
			reach_cells(p, p->reach[o], r);
			for (size_t y = r[1]; y <= r[3]; y++) {
				for (size_t x = r[0]; x <= r[2]; x++) {
					size_t k = (y * p->rw) + x;

					if (pass) {
						p->rlist[p->rstart[k + 1]++] =
							o;
					} else {
						p->rstart[k + 2]++;
					}
				}
			}
		}
		if (!pass) {
			for (size_t k = 2; k < nc + 2; k++) {
				p->rstart[k] += p->rstart[k - 1];
			}
			p->rlist = pcb_alloc((p->rstart[nc + 1] + 1) *
					     sizeof *p->rlist);
		}
	}
	p->rgot = pcb_alloc((b->npart + 1) * sizeof *p->rgot);
	p->rstamp = pcb_alloc((b->npart + 1) * sizeof *p->rstamp);
	p->rmark = 0;
}

// The parts of reach whose cells box c meets, each once, into p->rgot;
// their number returned.
static size_t reach_near(struct pnr *p, const double c[4])
{
	size_t r[4];
	size_t n = 0;

	if (++p->rmark == 0) {
		memset(p->rstamp, 0, p->b.npart * sizeof *p->rstamp);
		p->rmark = 1;
	}
	reach_cells(p, c, r);
	for (size_t y = r[1]; y <= r[3]; y++) {
		for (size_t x = r[0]; x <= r[2]; x++) {
			size_t k = (y * p->rw) + x;

			for (size_t i = p->rstart[k]; i < p->rstart[k + 1];
			     i++) {
				size_t o = p->rlist[i];

				if (p->rstamp[o] != p->rmark) {
					p->rstamp[o] = p->rmark;
					p->rgot[n++] = o;
				}
			}
		}
	}
	return n;
}

// The gap a pad of net n keeps from a pad of another part, of net m:
// room for a track of any other net between them, so that neither
// part's placement walls in a pin of the other.
static double lane(const struct pcb *b, int n, int m)
{
	return clear_of(b, n, -1, 1) + b->track + clear_of(b, m, -1, 1);
}

// Whether pad k of part q, as placed, x, lies nearer track segment or
// via o of its net, on a layer of it, than the net's clearance without
// touching it, with no other copper of the net (among the n items of
// query qy, or another pad of q) filling the gap at either end of a
// stretch they run side by side along (pcb_gap_mids).
static int pad_near_own(const struct pnr *p, const struct query *qy, size_t n,
			size_t q, size_t k, const struct pcb_item *x,
			const struct pcb_item *o)
{
	const struct pcb *b = &p->b;
	double cl = b->net[x->net].clearance;
	double at[2][2];
	double g = pcb_gap_mids(x, o, at);

	if (g <= PCB_TOUCH || g >= cl - PCB_TOUCH) {
		return 0;
	}
	for (int e = 0; e < 2; e++) {
		int filled = 0;

		for (size_t i = 0; i < n && !filled; i++) {
			const struct pcb_item *z = &p->it[qy->got[i]];

			filled = z != o &&
				 !(z->kind == PCB_PAD && z->part == q) &&
				 z->net == x->net && pcb_same_layer(z, x) &&
				 pcb_same_layer(z, o) &&
				 pcb_disk_gap(z, at[e][0], at[e][1], 0) <=
					 PCB_TOUCH;
		}
		for (size_t m = 0; m < b->part[q].fp->npad && !filled; m++) {
			struct pcb_item z;

			if (m == k) {
				continue;
			}
			z = pcb_pad_item(b, q, m);
			filled = z.net == x->net && pcb_same_layer(&z, x) &&
				 pcb_same_layer(&z, o) &&
				 pcb_disk_gap(&z, at[e][0], at[e][1], 0) <=
					 PCB_TOUCH;
		}
		if (!filled) {
			return 1;
		}
	}
	return 0;
}

// Whether pad item x, of a part as placed, keeps track segment or via o
// of its net as pcbcheck would: o touches it soundly, not by a graze
// (pcb_sound), if at all; o, a via, keeps rule viagap from it
// (pcb_via_near_soldered); each end of o's track that lies in x leaves
// it as it may (pcb_exit_from).
static int pad_keeps_own(const struct pnr *p, const struct pcb_item *x,
			 const struct pcb_item *o)
{
	const struct pcb *b = &p->b;
	double at[2];
	double g = pcb_gap(o, x, at);
	const struct pcb_track *t = NULL;

	if (g <= PCB_TOUCH && !pcb_sound(*o, *x)) {
		return 0;
	}
	if (o->kind == PCB_VIA) {
		return !pcb_via_near_soldered(b, o, x, g, 0);
	}
	if (o->kind != PCB_SEG || g > PCB_TOUCH || o->track >= b->ntrack) {
		return 1;
	}
	t = &b->track_[o->track];
	for (int e = 0; e < 2; e++) {
		const double *end = e ? &t->xy[(2 * t->n) - 2] : t->xy;
		size_t cross = 0;
		double d[2];

		if (pcb_pad_holds(x, t->net, t->layer, end[0], end[1]) &&
		    pcb_exit_from(&p->cu, t, e, x, &cross, at, d) !=
			    PCB_EXIT_OK) {
			return 0;
		}
	}
	return 1;
}

int pnr_part_fits(struct pnr *p, size_t q)
{
	const struct pcb *b = &p->b;
	const struct pcb_part *pt = &b->part[q];
	struct query qy = { NULL, 0, NULL, 0, 0 };
	int ok = 1;
	double cq[4];
	double rq[4];
	size_t np = b->npart;
	const size_t *near = NULL;
	double cg = 0; // Rule conngap, where pt may keep it.

	pcb_court(pt, cq);
	reach_box(b, pt, rq);
	cg = pcb_th_connector(pt) || pcb_smt(pt) ? fmax(b->conngap, 0) : 0;
	for (size_t i = 0; !pt->overedge && i < pcb_ncourt(pt); i++) {
		struct fp_court c = pcb_court_piece(pt, i);
		const double s[4] = { c.v[0], c.v[1], c.v[0], c.v[1] };
		if (c.round ? pcb_edge_near(b, 0, s, c.v[2], 1e-6) :
			      pcb_edge_near(b, 1 + c.diag, c.v, 0, 1e-6)) {
			return 0;
		}
	}
	// Of reach, only the parts of the cells rq meets, grown by more
	// than the 2e-6 below and by rule conngap where it may hold, can
	// meet it.
	if (p->reach && p->rstart) {
		const double e = 1e-3 + cg;
		const double g[4] = { rq[0] - e, rq[1] - e, rq[2] + e,
				      rq[3] + e };

		np = reach_near(p, g);
		near = p->rgot;
	}
	for (size_t z = 0; z < np; z++) {
		size_t o = near ? near[z] : z;
		const struct pcb_part *r = &b->part[o];
		double cr[4];
		double at[2];
		// Of a through-hole connector and a part mounted on its
		// surface, their courtyards rule conngap apart (pcb(5)).
		double e = 0;

		if (o == q || !r->placed) {
			continue;
		}
		e = cg > 0 && pcb_conngap_pair(b, q, o) ? cg : 0;
		// Parts whose courtyards and keep-outs are apart clear.
		if (p->reach && (p->reach[o][0] > rq[2] + e + 2e-6 ||
				 p->reach[o][2] < rq[0] - e - 2e-6 ||
				 p->reach[o][1] > rq[3] + e + 2e-6 ||
				 p->reach[o][3] < rq[1] - e - 2e-6)) {
			continue;
		}
		pcb_court(r, cr);
		// Courtyards whose boxes are apart do not meet.
		if (r->bottom == pt->bottom && cr[0] <= cq[2] + e + 2e-6 &&
		    cr[2] >= cq[0] - e - 2e-6 && cr[1] <= cq[3] + e + 2e-6 &&
		    cr[3] >= cq[1] - e - 2e-6 &&
		    ((!overlap_ok(b, q, o) && pcb_courts_meet(pt, r, 1e-6)) ||
		     (e > 0 && pcb_courts_gap(pt, r, at) < e - 1e-6))) {
			return 0;
		}
		for (int k = 0; k < 2; k++) {
			const struct pcb_part *h = k ? pt : r;
			const struct pcb_part *x = k ? r : pt;

			for (size_t m = 0; m < h->fp->npad; m++) {
				struct pcb_disk d;

				if ((pcb_keepout(b, h, m, &d) &&
				     !x->fp->nocourt &&
				     pcb_court_dist(x, d.x, d.y) < d.r) ||
				    (h->fp->pad[m].far &&
				     pcb_far_meets(b, h, m, x, 1e-6))) {
					return 0;
				}
			}
			for (size_t m = 0; m < h->fp->nnpth; m++) {
				struct pcb_disk d;

				if (pcb_npth_keepout(h, m, &d) &&
				    !x->fp->nocourt &&
				    pcb_court_dist(x, d.x, d.y) < d.r) {
					return 0;
				}
			}
		}
	}
	for (size_t k = 0; ok && k < pt->fp->npad; k++) {
		struct pcb_item x = pcb_pad_item(b, q, k);
		// Room for a lane: two clearances and a track.
		double reach = (2 * p->cu.reach) + b->track + 1;
		double c[4];
		size_t n = 0;
		double at[2];

		pcb_item_box(&x);
		c[0] = x.box[0] - reach;
		c[1] = x.box[1] - reach;
		c[2] = x.box[2] + reach;
		c[3] = x.box[3] + reach;
		if (pcb_edge_near(b, x.rect ? 1 + x.diag : 0,
				  (const double[4]){ x.ax, x.ay, x.bx, x.by },
				  x.r, b->edge)) {
			ok = 0;
			break;
		}
		n = query(p, &qy, c);
		for (size_t i = 0; ok && i < n; i++) {
			const struct pcb_item *o = &p->it[qy.got[i]];

			if (o->kind == PCB_PAD && o->part == q) {
				continue;
			}
			if (pcb_same_layer(o, &x) && o->kind != PCB_PAD &&
			    o->net == x.net && x.net >= 0 &&
			    (pad_near_own(p, &qy, n, q, k, &x, o) ||
			     !pad_keeps_own(p, &x, o))) {
				ok = 0;
			}
			if (pcb_same_layer(o, &x) &&
			    !(o->net == x.net && x.net >= 0) &&
			    (pcb_gap(o, &x, at) <
				     (o->kind == PCB_PAD ?
					      lane(b, o->net, x.net) :
					      clear_of(b, o->net, x.net, 1)) ||
			     !pcb_holes_keep(b, o, &x, 0))) {
				ok = 0;
			}
			if (ok && o->kind == PCB_PAD) {
				for (int side = 0; side < 2 && ok; side++) {
					struct pcb_end e = { o->part, o->pad };
					struct pcb_end f = { q, k };
					double box[4];
					struct pcb_item oa;
					struct pcb_item ob;

					if (!pcb_opening(b, e, side, box) ||
					    !pcb_opening(b, f, side, box)) {
						continue;
					}
					oa = pcb_opening_item(b, o);
					ob = pcb_opening_item(b, &x);
					ok = pcb_gap(&oa, &ob, at) >=
						     b->maskweb ||
					     (o->net == x.net && x.net >= 0);
				}
			}
		}
		if (ok && x.drill > 0) {
			struct pcb_spot s;
			double d = 0;
			size_t ne = 0;

			pcb_spot(b, pt, k, &s);
			d = (s.drill / 2) + b->drillgap + BIN_SLACK;
			ne = bins_near(p, &p->drbin, p->ndr,
				       (const double[4]){ s.x - d, s.y - d,
							  s.x + d, s.y + d });
			for (size_t ei = 0; ok && ei < ne; ei++) {
				const struct pcb_drill *e =
					&p->dr[p->drbin.got[ei]];

				ok = hypot(e->x - s.x, e->y - s.y) -
					     (e->d / 2) - (s.drill / 2) >=
				     b->drillgap;
			}
		}
	}
	free_query(&qy);
	return ok;
}
