// SPDX-License-Identifier: GPL-3.0-only
// pgon.c -- Unions, cuts and common parts of plane polygons
// Copyright (c) 2026 Stanford Research Systems, Inc.

// See pgon.h.  An operation takes the edges of both sets and cuts them
// where they cross or touch, until no two cross: a crossing is rounded
// to the nearest unit, and then each edge that passes through the unit
// square of a rounded crossing or of a corner (the square half open, as
// rounding takes points to it) is cut through it (snap rounding), so
// rounding leaves no crossing behind; the pieces are tried again, which
// finds none.  The edges two sets share join.  Each edge then knows how
// often each set winds round the side above it (or, of an upright edge,
// its right), by a ray from its middle across the edges it passes; that
// tells which side of it is inside the result, and so whether it bounds
// it and which way.  The edges that bound it join into rings, at each
// corner turning onto the next edge round the inside; a ring that comes
// back to a corner it passed splits there.  A ring counterclockwise is
// an outline, clockwise a hole, which belongs to the least outline
// round it.  All of it is exact in the units but the rounded points,
// each within a unit of where it was.  Its limits: the pairs of edges
// are tried by a sweep in x in bands of y and the rays in columns, so
// many long edges side by side, all in one band or column, are slow;
// should the cutting not come to an end, it stops after ROUNDS rounds,
// leaving what still crosses; the result has no least width: a neck of
// it may be a unit wide.

#include "pgon.h"
#include "util.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define FULL_TURN (2 * PI)
#define HALF_TURN PI
#define QUARTER_TURN (PI / 2)
#define FINE 5.0 // How far a chord of an offset stands off its arc, in units.
enum {
	MIN_DISK = 8, // The least chords of a circle.
	ROUNDS = 16, // How often the edges are cut, at most.
	CYCLE = 4, // The most rounds the cutting is seen to go round in.
	EDGES_PER_COLUMN = 4, // About as many edges a column of the rays.
	MAX_COLUMNS = 4096,
	MAX_RAY_COLUMNS = 1 << 18,
	SPANNED = 4, // About as many columns of the rays an edge spans.
	EDGES_PER_BAND = 32, // About as many edges a band of the sweep.
	MAX_BANDS = 1024
};

// An edge from a to b, a before b (in x, then y), and how many times
// each of the two sets runs along it from a to b, less from b to a.
struct edge {
	struct pg_pt a, b;
	int c[2];
	int fresh; // Made by the last round of cuts: to be tried again.
};

struct edges {
	struct edge *e;
	size_t n, cap;
};

static int64_t unit(double v)
{
	return (int64_t)llround(v / PG_UNIT);
}

static inline int pt_less(struct pg_pt p, struct pg_pt q)
{
	return p.x < q.x || (p.x == q.x && p.y < q.y);
}

static inline int pt_eq(struct pg_pt p, struct pg_pt q)
{
	return p.x == q.x && p.y == q.y;
}

static inline int pt_cmp(struct pg_pt p, struct pg_pt q)
{
	return pt_less(p, q) ? -1 : pt_less(q, p);
}

// A hash of point p, for the tables of open addressing.
static inline size_t pt_hash(struct pg_pt p)
{
	uint64_t v = (((uint64_t)p.x * 0x9e3779b97f4a7c15U) ^ (uint64_t)p.y) *
		     0xff51afd7ed558ccdU;

	return (size_t)(v ^ (v >> 32));
}

// The sign of the turn from a to b to p: 1 left, -1 right, 0 in line.
static inline int orient(struct pg_pt a, struct pg_pt b, struct pg_pt p)
{
	int64_t d = ((b.x - a.x) * (p.y - a.y)) - ((b.y - a.y) * (p.x - a.x));

	return (d > 0) - (d < 0);
}

static inline int64_t cross(struct pg_pt u, struct pg_pt v)
{
	return (u.x * v.y) - (u.y * v.x);
}

static inline struct pg_pt sub(struct pg_pt p, struct pg_pt q)
{
	struct pg_pt d = { p.x - q.x, p.y - q.y };

	return d;
}

// Defines NAME, a stable sort of the n things of type T at a, by
// BEFORE(p, q), whether *p goes before *q: runs of SORT_RUN sorted by
// insertion, then merged.  The order is the one qsort gives (a stable
// merge sort in the C library here); BEFORE is inlined, which is the
// point of it.
#define SORT_RUN 8
#define STABLE_SORT(NAME, T, BEFORE)                                           \
	static void NAME(T *a, size_t n)                                       \
	{                                                                      \
		T *from = a;                                                   \
		T *to = NULL;                                                  \
		T *room = NULL;                                                \
                                                                               \
		for (size_t lo = 0; lo < n; lo += SORT_RUN) {                  \
			size_t hi = lo + SORT_RUN < n ? lo + SORT_RUN : n;     \
                                                                               \
			for (size_t i = lo + 1; i < hi; i++) {                 \
				T t = a[i];                                    \
				size_t j = i;                                  \
                                                                               \
				for (; j > lo && BEFORE(&t, &a[j - 1]); j--) { \
					a[j] = a[j - 1];                       \
				}                                              \
				a[j] = t;                                      \
			}                                                      \
		}                                                              \
		if (n <= SORT_RUN) {                                           \
			return;                                                \
		}                                                              \
		room = xmalloc(n * sizeof *room);                              \
		to = room;                                                     \
		for (size_t w = SORT_RUN; w < n; w *= 2) {                     \
			T *t = from;                                           \
                                                                               \
			for (size_t lo = 0; lo < n; lo += 2 * w) {             \
				size_t mid = lo + w < n ? lo + w : n;          \
				size_t hi = mid + w < n ? mid + w : n;         \
				size_t i = lo;                                 \
				size_t j = mid;                                \
				size_t k = lo;                                 \
                                                                               \
				while (i < mid && j < hi) {                    \
					to[k++] = BEFORE(&from[j], &from[i]) ? \
							  from[j++] :          \
							  from[i++];           \
				}                                              \
				while (i < mid) {                              \
					to[k++] = from[i++];                   \
				}                                              \
				while (j < hi) {                               \
					to[k++] = from[j++];                   \
				}                                              \
			}                                                      \
			from = to;                                             \
			to = t;                                                \
		}                                                              \
		if (from != a) {                                               \
			memcpy(a, from, n * sizeof *a);                        \
		}                                                              \
		free(room);                                                    \
	}

void pg_free(struct pg_set *s)
{
	for (size_t i = 0; i < s->n; i++) {
		free(s->r[i].p);
	}
	free(s->r);
	s->r = NULL;
	s->n = s->npiece = 0;
}

static void ring_box(struct pg_ring *r)
{
	r->box[0] = r->box[2] = r->p[0].x;
	r->box[1] = r->box[3] = r->p[0].y;
	for (size_t i = 1; i < r->n; i++) {
		r->box[0] = r->p[i].x < r->box[0] ? r->p[i].x : r->box[0];
		r->box[1] = r->p[i].y < r->box[1] ? r->p[i].y : r->box[1];
		r->box[2] = r->p[i].x > r->box[2] ? r->p[i].x : r->box[2];
		r->box[3] = r->p[i].y > r->box[3] ? r->p[i].y : r->box[3];
	}
}

// Twice the area of the n points p, counterclockwise positive.
static long double ring_area(const struct pg_pt *p, size_t n)
{
	long double a = 0;

	for (size_t i = 1; i + 1 < n; i++) {
		a += (long double)cross(sub(p[i], p[0]), sub(p[i + 1], p[0]));
	}
	return a;
}

// Adds the ring of the n points p to s, its repeated points once; a ring
// of fewer than three points is none.  The points are s's then.
static void add_ring(struct pg_set *s, struct pg_pt *p, size_t n)
{
	size_t m = 0;

	for (size_t i = 0; i < n; i++) {
		if (!m || !pt_eq(p[i], p[m - 1])) {
			p[m++] = p[i];
		}
	}
	while (m > 1 && pt_eq(p[0], p[m - 1])) {
		m--;
	}
	if (m < 3) {
		free(p);
		return;
	}
	s->r = xrealloc(s->r, (s->n + 1) * sizeof *s->r);
	s->r[s->n].p = p;
	s->r[s->n].n = m;
	s->r[s->n].hole = 0;
	s->r[s->n].piece = 0;
	ring_box(&s->r[s->n]);
	s->n++;
}

void pg_poly(struct pg_set *s, const double *xy, size_t n)
{
	struct pg_pt *p = xmalloc((n + 1) * sizeof *p);

	for (size_t i = 0; i < n; i++) {
		p[i].x = unit(xy[2 * i]);
		p[i].y = unit(xy[(2 * i) + 1]);
	}
	if (ring_area(p, n) < 0) {
		for (size_t i = 0; i < n / 2; i++) {
			struct pg_pt t = p[i];

			p[i] = p[n - 1 - i];
			p[n - 1 - i] = t;
		}
	}
	add_ring(s, p, n);
}

// The chords of an arc of radius r through angle a: how many, so each
// stands off it by PG_CHORD at most.
static size_t chords(double r, double a)
{
	double most = 2 * acos(r / (r + PG_CHORD));
	double k = ceil((a / most) - 1e-9);

	return k < 1 ? 1 : (size_t)k;
}

// Takes into p (at *n) the arc of radius r about (x, y) from angle a0
// through a, counterclockwise, outside it: its two ends on it and the
// corners of the chords' tangents between.
static void arc(struct pg_pt *p, size_t *n, const double c[2], double r,
		double a0, double a)
{
	size_t k = chords(r, a);
	double d = a / (double)k;
	double out = r / cos(d / 2);

	p[(*n)++] = (struct pg_pt){ unit(c[0] + (r * cos(a0))),
				    unit(c[1] + (r * sin(a0))) };
	for (size_t i = 0; i < k; i++) {
		double t = a0 + (((double)i + 0.5) * d);

		p[(*n)++] = (struct pg_pt){ unit(c[0] + (out * cos(t))),
					    unit(c[1] + (out * sin(t))) };
	}
	p[(*n)++] = (struct pg_pt){ unit(c[0] + (r * cos(a0 + a))),
				    unit(c[1] + (r * sin(a0 + a))) };
}

void pg_disk(struct pg_set *s, double x, double y, double r)
{
	size_t k = chords(r, FULL_TURN);
	struct pg_pt *p = NULL;
	double out = 0;

	if (r <= 0) {
		return;
	}
	k = k < MIN_DISK ? MIN_DISK : k;
	out = r / cos(PI / (double)k);
	p = xmalloc((k + 1) * sizeof *p);
	for (size_t i = 0; i < k; i++) {
		double t = ((double)i + 0.5) * FULL_TURN / (double)k;

		p[i].x = unit(x + (out * cos(t)));
		p[i].y = unit(y + (out * sin(t)));
	}
	add_ring(s, p, k);
}

void pg_stadium(struct pg_set *s, const double xy[4], double r)
{
	double dx = xy[2] - xy[0];
	double dy = xy[3] - xy[1];
	double t = atan2(dy, dx);
	size_t k = chords(r, HALF_TURN);
	struct pg_pt *p = NULL;
	size_t n = 0;

	if (r <= 0) {
		return;
	}
	if (hypot(dx, dy) < PG_UNIT) {
		pg_disk(s, xy[0], xy[1], r);
		return;
	}
	p = xmalloc((2 * (k + 2)) * sizeof *p);
	arc(p, &n, &xy[2], r, t - QUARTER_TURN, HALF_TURN);
	arc(p, &n, xy, r, t + QUARTER_TURN, HALF_TURN);
	add_ring(s, p, n);
}

void pg_box(struct pg_set *s, const double c[4], double r)
{
	const double at[4][2] = {
		{ c[2], c[1] }, { c[2], c[3] }, { c[0], c[3] }, { c[0], c[1] }
	};
	size_t k = chords(r, QUARTER_TURN);
	struct pg_pt *p = NULL;
	size_t n = 0;

	if (c[2] < c[0] || c[3] < c[1] ||
	    (r <= 0 && (c[2] <= c[0] || c[3] <= c[1]))) {
		return;
	}
	p = xmalloc(4 * (k + 2) * sizeof *p);
	for (int i = 0; i < 4; i++) {
		if (r > 0) {
			arc(p, &n, at[i], r, ((i - 1) * QUARTER_TURN),
			    QUARTER_TURN);
		} else {
			p[n++] = (struct pg_pt){ unit(at[i][0]),
						 unit(at[i][1]) };
		}
	}
	add_ring(s, p, n);
}

void pg_box_diag(struct pg_set *s, const double c[4], double r)
{
	const double k[4][2] = {
		{ c[2], c[1] }, { c[2], c[3] }, { c[0], c[3] }, { c[0], c[1] }
	};
	double mx = (c[0] + c[2]) / 2;
	double my = (c[1] + c[3]) / 2;
	double h = sqrt(0.5);
	size_t n = 0;
	struct pg_pt *p = NULL;

	if (c[2] < c[0] || c[3] < c[1] ||
	    (r <= 0 && (c[2] <= c[0] || c[3] <= c[1]))) {
		return;
	}
	p = xmalloc(4 * (chords(r, QUARTER_TURN) + 2) * sizeof *p);
	for (int i = 0; i < 4; i++) {
		double dx = k[i][0] - mx;
		double dy = k[i][1] - my;
		const double at[2] = { mx + (h * (dx - dy)),
				       my + (h * (dx + dy)) };

		if (r > 0) {
			arc(p, &n, at, r,
			    ((i - 1) * QUARTER_TURN) + (QUARTER_TURN / 2),
			    QUARTER_TURN);
		} else {
			p[n++] = (struct pg_pt){ unit(at[0]), unit(at[1]) };
		}
	}
	add_ring(s, p, n);
}

void pg_add(struct pg_set *s, const struct pg_set *o)
{
	for (size_t i = 0; i < o->n; i++) {
		struct pg_pt *p = xmalloc((o->r[i].n + 1) * sizeof *p);

		memcpy(p, o->r[i].p, o->r[i].n * sizeof *p);
		add_ring(s, p, o->r[i].n);
	}
}

// The chords of an arc of radius r (mm) through angle a, of an offset:
// how many, so each stands off it by FINE at most.
static size_t fine_chords(double r, double a)
{
	double most = 2 * acos(r / (r + (FINE * PG_UNIT)));
	double k = ceil((a / most) - 1e-9);

	return k < 1 ? 1 : (size_t)k;
}

// The point c + d u, in units, of c in units and d u in mm.
static struct pg_pt off_pt(struct pg_pt c, double ux, double uy, double d)
{
	struct pg_pt p = { c.x + unit(d * ux), c.y + unit(d * uy) };

	return p;
}

// Takes into s the raw offset of the n points p, a ring with its inside
// on the left (taken backwards for back), by r mm to its right, not
// clean: each edge moved out by r, joined at a corner that turns left
// by an arc round it, chords outside it, and at one that turns right
// where the two meet, or, of edges too short for that, through the
// corner itself.  The points of positive winding of all the rings so
// made of a set's rings are those within r of it (or, of its rings
// backwards and a ring round it all, of what lies outside it).
static void offset_ring(struct pg_set *s, const struct pg_pt *p, size_t n,
			double r, int back)
{
	double(*t)[3] = xmalloc((n + 1) * sizeof *t);
	struct pg_pt *q = NULL;
	size_t m = 0;
	size_t cap = 2 * n;

	// Each edge's direction and length, in mm.
	for (size_t i = 0; i < n; i++) {
		struct pg_pt u = p[back ? n - 1 - i : i];
		struct pg_pt v = p[back ? (2 * n - 2 - i) % n : (i + 1) % n];
		double dx = (double)(v.x - u.x) * PG_UNIT;
		double dy = (double)(v.y - u.y) * PG_UNIT;
		double len = hypot(dx, dy);

		t[i][0] = dx / len;
		t[i][1] = dy / len;
		t[i][2] = len;
	}
	q = xmalloc((cap + 1) * sizeof *q);
	for (size_t i = 0; i < n; i++) {
		struct pg_pt v = p[back ? n - 1 - i : i];
		const double *a = t[(i + n - 1) % n];
		const double *b = t[i];
		double c = (a[0] * b[1]) - (a[1] * b[0]);
		double d = (a[0] * b[0]) + (a[1] * b[1]);
		double turn = c != 0 ? atan2(c, d) : d > 0 ? 0 : HALF_TURN;
		size_t k = turn > 0 ? fine_chords(r, turn) : 3;

		if (m + k > cap) {
			cap = 2 * (m + k);
			q = xrealloc(q, (cap + 1) * sizeof *q);
		}
		if (c == 0 && d > 0) {
			q[m++] = off_pt(v, b[1], -b[0], r);
		} else if (turn > 0) {
			// Outward the corner is an arc from the normal of a
			// to that of b: the corners of its chords' tangents.
			double step = turn / (double)k;
			double out = r / cos(step / 2);
			double a0 = atan2(-a[0], a[1]);

			for (size_t j = 0; j < k; j++) {
				double w = a0 + (((double)j + 0.5) * step);

				q[m++] = off_pt(v, cos(w), sin(w), out);
			}
		} else {
			double h = tan(-turn / 2) * r;

			if (h <= a[2] / 2 && h <= b[2] / 2) {
				double nx = a[1] + b[1];
				double ny = -a[0] - b[0];

				q[m++] = off_pt(v, nx, ny, r / (1 + d));
			} else {
				q[m++] = off_pt(v, a[1], -a[0], r);
				q[m++] = v;
				q[m++] = off_pt(v, b[1], -b[0], r);
			}
		}
	}
	free(t);
	add_ring(s, q, m);
}

// The raw offsets of the rings of o by r, as offset_ring, into s.
static void offset_rings(struct pg_set *s, const struct pg_set *o, double r,
			 int back)
{
	for (size_t i = 0; i < o->n; i++) {
		offset_ring(s, o->r[i].p, o->r[i].n, r, back);
	}
}

// The box of the rings of s in units, grown by g units, as a ring
// counterclockwise into t.
static void box_ring(struct pg_set *t, const struct pg_set *s, int64_t g)
{
	int64_t c[4] = { INT64_MAX, INT64_MAX, INT64_MIN, INT64_MIN };
	struct pg_pt *p = xmalloc(5 * sizeof *p);

	for (size_t i = 0; i < s->n; i++) {
		const int64_t *k = s->r[i].box;

		c[0] = k[0] < c[0] ? k[0] : c[0];
		c[1] = k[1] < c[1] ? k[1] : c[1];
		c[2] = k[2] > c[2] ? k[2] : c[2];
		c[3] = k[3] > c[3] ? k[3] : c[3];
	}
	p[0] = (struct pg_pt){ c[0] - g, c[1] - g };
	p[1] = (struct pg_pt){ c[2] + g, c[1] - g };
	p[2] = (struct pg_pt){ c[2] + g, c[3] + g };
	p[3] = (struct pg_pt){ c[0] - g, c[3] + g };
	add_ring(t, p, 4);
}

struct pg_set pg_open(const struct pg_set *s, double r)
{
	struct pg_set none = { NULL, 0, 0 };
	struct pg_set box = { NULL, 0, 0 };
	struct pg_set out = { NULL, 0, 0 };
	struct pg_set core;
	struct pg_set grown = { NULL, 0, 0 };

	if (r <= 0 || !s->n) {
		return pg_op(s, &none, PG_UNION);
	}
	// The centres of the disks inside s: its box less what lies within
	// r of the outside of s, the inside of a ring round it all and of
	// the rings of s backwards.
	box_ring(&box, s, 0);
	box_ring(&out, s, unit(4 * r) + 4);
	offset_rings(&out, s, r, 1);
	core = pg_op(&box, &out, PG_DIFF);
	pg_free(&out);
	pg_free(&box);
	offset_rings(&grown, &core, r, 0);
	pg_free(&core);
	out = pg_op(&grown, s, PG_COMMON);
	pg_free(&grown);
	return out;
}

struct pg_set pg_grow(const struct pg_set *s, double r)
{
	struct pg_set none = { NULL, 0, 0 };
	struct pg_set raw = { NULL, 0, 0 };
	struct pg_set out;

	if (r <= 0) {
		return pg_op(s, &none, PG_UNION);
	}
	offset_rings(&raw, s, r, 0);
	out = pg_op(&raw, &none, PG_UNION);
	pg_free(&raw);
	return out;
}

// Whether each of the points p[i], i from a to b (not b), after a, is
// within d units of the line through p[a] and p[b] and between them.
static int all_near(const struct pg_pt *p, size_t n, size_t a, size_t b,
		    double d)
{
	struct pg_pt u = p[a % n];
	struct pg_pt w = sub(p[b % n], u);
	long double len = ((long double)w.x * w.x) + ((long double)w.y * w.y);

	for (size_t i = a + 1; i < b; i++) {
		struct pg_pt e = sub(p[i % n], u);
		long double t =
			((long double)e.x * w.x) + ((long double)e.y * w.y);
		long double h = (long double)cross(w, e);

		if (t < 0 || t > len || h * h > (long double)d * d * len) {
			return 0;
		}
	}
	return 1;
}

void pg_straighten(struct pg_set *s, double d)
{
	for (size_t i = 0; i < s->n; i++) {
		struct pg_ring *g = &s->r[i];
		struct pg_pt *q = xmalloc((g->n + 1) * sizeof *q);
		size_t m = 0;

		// From the first corner on, each next one as far round as
		// keeps all those it passes within d of the edge.
		for (size_t a = 0; a < g->n;) {
			size_t b = a + 1;

			q[m++] = g->p[a];
			while (b < g->n && all_near(g->p, g->n, a, b + 1, d)) {
				b++;
			}
			a = b;
		}
		if (m >= 3) {
			memcpy(g->p, q, m * sizeof *q);
			g->n = m;
			ring_box(g);
		}
		free(q);
	}
}

static void push(struct edges *es, struct pg_pt p, struct pg_pt q,
		 const int c[2])
{
	struct edge e;

	if (pt_eq(p, q)) {
		return;
	}
	e.a = pt_less(p, q) ? p : q;
	e.b = pt_less(p, q) ? q : p;
	e.c[0] = pt_less(p, q) ? c[0] : -c[0];
	e.c[1] = pt_less(p, q) ? c[1] : -c[1];
	e.fresh = 1;
	if (es->n == es->cap) {
		es->cap = es->cap ? 2 * es->cap : 64;
		es->e = xrealloc(es->e, es->cap * sizeof *es->e);
	}
	es->e[es->n++] = e;
}

static void take(struct edges *es, const struct pg_set *s, int k)
{
	const int c[2] = { k == 0, k == 1 };

	for (size_t i = 0; i < s->n; i++) {
		const struct pg_ring *r = &s->r[i];

		for (size_t j = 0; j < r->n; j++) {
			push(es, r->p[j], r->p[(j + 1) % r->n], c);
		}
	}
}

// A point where edge e is to be cut.
struct cut {
	size_t e;
	struct pg_pt p;
};

struct cuts {
	struct cut *c;
	size_t n, cap;
	int rounded; // Whether a crossing was rounded.
};

static void add_cut(struct cuts *cs, size_t e, struct pg_pt p)
{
	if (cs->n == cs->cap) {
		cs->cap = cs->cap ? 2 * cs->cap : 64;
		cs->c = xrealloc(cs->c, cs->cap * sizeof *cs->c);
	}
	cs->c[cs->n].e = e;
	cs->c[cs->n].p = p;
	cs->n++;
}

// Whether p, in line with edge e, lies inside it, not at an end.
static inline int within(const struct edge *e, struct pg_pt p)
{
	return pt_less(e->a, p) && pt_less(p, e->b);
}

// The whole number at or below v, as floorl gives it, for v within
// the range of the units: truncated, then one less below zero.
static inline int64_t floor_of(long double v)
{
	int64_t i = (int64_t)v;

	return (long double)i > v ? i - 1 : i;
}

// A whole number of 128 bits, hi times 2^64 plus lo.
struct wide {
	int64_t hi;
	uint64_t lo;
};

// The product of a and b, each less than 2^63 in size.
static struct wide wide_mul(int64_t a, int64_t b)
{
	int neg = (a < 0) != (b < 0);
	uint64_t x = a < 0 ? -(uint64_t)a : (uint64_t)a;
	uint64_t y = b < 0 ? -(uint64_t)b : (uint64_t)b;
	uint64_t x0 = x & 0xffffffffu;
	uint64_t x1 = x >> 32;
	uint64_t y0 = y & 0xffffffffu;
	uint64_t y1 = y >> 32;
	uint64_t p00 = x0 * y0;
	uint64_t p01 = x0 * y1;
	uint64_t p10 = x1 * y0;
	uint64_t mid = (p00 >> 32) + (p01 & 0xffffffffu) + (p10 & 0xffffffffu);
	uint64_t lo = (p00 & 0xffffffffu) | (mid << 32);
	uint64_t hi = (x1 * y1) + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
	struct wide w = { 0, lo };

	if (neg) {
		hi = ~hi + (lo == 0);
		w.lo = ~lo + 1;
	}
	w.hi = (int64_t)hi;
	return w;
}

// a plus b.
static struct wide wide_add(struct wide a, struct wide b)
{
	struct wide w = { 0, a.lo + b.lo };

	w.hi = (int64_t)((uint64_t)a.hi + (uint64_t)b.hi + (w.lo < a.lo));
	return w;
}

// Whether a is less than b.
static int wide_less(struct wide a, struct wide b)
{
	return a.hi != b.hi ? a.hi < b.hi : a.lo < b.lo;
}

// num d / den rounded, a half up, exactly: the whole number q with
// 2 den q no more than 2 num d + den and 2 den (q + 1) more, den above
// nought, found from near, a guess at it within one.
static int64_t rounded(int64_t num, int64_t d, int64_t den, int64_t near)
{
	struct wide twice = wide_add(wide_mul(2 * num, d), wide_mul(den, 1));

	while (wide_less(twice, wide_mul(2 * den, near))) {
		near--;
	}
	while (!wide_less(twice, wide_mul(2 * den, near + 1))) {
		near++;
	}
	return near;
}

// The cuts edges i and j make in each other: at their crossing, rounded,
// or where an end of one lies on the other.
static void meet(struct cuts *cs, const struct edges *es, size_t i, size_t j)
{
	const struct edge *e = &es->e[i];
	const struct edge *f = &es->e[j];
	int o1 = 0;
	int o2 = 0;
	int o3 = 0;
	int o4 = 0;

	// Of two edges from one point, the other end of one off the
	// other's line, neither crosses the other nor has an end on it:
	// many, of the pieces that the cuts before leave.
	if (pt_eq(e->a, f->a) || pt_eq(e->b, f->b)) {
		if (orient(e->a, e->b, pt_eq(e->a, f->a) ? f->b : f->a)) {
			return;
		}
	} else if (pt_eq(e->a, f->b) || pt_eq(e->b, f->a)) {
		if (orient(e->a, e->b, pt_eq(e->a, f->b) ? f->a : f->b)) {
			return;
		}
	}
	o1 = orient(e->a, e->b, f->a);
	o2 = orient(e->a, e->b, f->b);
	// Of two edges one wholly on one side of the other's line, neither
	// crosses the other nor has an end on it.
	if (o1 * o2 > 0) {
		return;
	}
	o3 = orient(f->a, f->b, e->a);
	o4 = orient(f->a, f->b, e->b);
	if (o3 * o4 > 0) {
		return;
	}
	if (o1 * o2 < 0 && o3 * o4 < 0) {
		struct pg_pt d = sub(e->b, e->a);
		struct pg_pt g = sub(f->b, f->a);
		int64_t num = cross(sub(f->a, e->a), g);
		int64_t den = cross(d, g);
		long double t = 0;
		struct pg_pt x = { 0, 0 };

		if (den < 0) {
			num = -num;
			den = -den;
		}
		t = (long double)num / (long double)den;
		// From the end of e, so the crossing moves with the edges.
		x.x = e->a.x +
		      rounded(num, d.x, den, floor_of((t * d.x) + 0.5L));
		x.y = e->a.y +
		      rounded(num, d.y, den, floor_of((t * d.y) + 0.5L));

		if (!pt_eq(x, e->a) && !pt_eq(x, e->b)) {
			add_cut(cs, i, x);
		}
		cs->rounded = 1;
		if (!pt_eq(x, f->a) && !pt_eq(x, f->b)) {
			add_cut(cs, j, x);
		}
		return;
	}
	if (o1 == 0 && within(e, f->a)) {
		add_cut(cs, i, f->a);
	}
	if (o2 == 0 && within(e, f->b)) {
		add_cut(cs, i, f->b);
	}
	if (o3 == 0 && within(f, e->a)) {
		add_cut(cs, j, e->a);
	}
	if (o4 == 0 && within(f, e->b)) {
		add_cut(cs, j, e->b);
	}
}

static inline int64_t y_lo(const struct edge *e)
{
	return e->a.y < e->b.y ? e->a.y : e->b.y;
}

static inline int64_t y_hi(const struct edge *e)
{
	return e->a.y < e->b.y ? e->b.y : e->a.y;
}

// An edge as the sweep of find_cuts holds it: its ends in x and y, its
// index and whether it is fresh.
struct span {
	int64_t ax, bx, lo, hi;
	size_t i;
	int fresh;
};

// The indices of the edges of es by the x of their left ends, then by
// index: a radix sort of that x less the least, a byte at a time from
// the lowest, each pass keeping the order of the last.
static size_t *by_left(const struct edges *es)
{
	size_t n = es->n;
	uint64_t *key = xmalloc((2 * n + 1) * sizeof *key);
	size_t *o = xmalloc((2 * n + 1) * sizeof *o);
	uint64_t *k2 = key + n;
	size_t *o2 = o + n;
	int64_t lo = n ? es->e[0].a.x : 0;
	uint64_t most = 0;

	for (size_t i = 1; i < n; i++) {
		lo = es->e[i].a.x < lo ? es->e[i].a.x : lo;
	}
	for (size_t i = 0; i < n; i++) {
		key[i] = (uint64_t)(es->e[i].a.x - lo);
		most |= key[i];
		o[i] = i;
	}
	for (unsigned s = 0; s < 64 && most >> s; s += 8) {
		size_t c[257] = { 0 };
		uint64_t *kt = NULL;
		size_t *ot = NULL;

		for (size_t i = 0; i < n; i++) {
			c[((key[i] >> s) & 255) + 1]++;
		}
		for (size_t d = 0; d < 256; d++) {
			c[d + 1] += c[d];
		}
		for (size_t i = 0; i < n; i++) {
			size_t at = c[(key[i] >> s) & 255]++;

			k2[at] = key[i];
			o2[at] = o[i];
		}
		kt = key;
		key = k2;
		k2 = kt;
		ot = o;
		o = o2;
		o2 = ot;
	}
	if (o > o2) {
		memcpy(o2, o, n * sizeof *o);
		o = o2;
		key = k2;
	}
	free(key);
	return o;
}

// Tries edge e of the sweep with each of the n edges live that it
// meets, one of the two fresh, in the band of least y base; drops
// those that end before it starts, keeping the order of the rest, and
// returns how many are left.
static size_t sweep(struct cuts *cs, const struct edges *es, struct span *live,
		    size_t n, struct span e, int64_t base)
{
	size_t m = 0;

	// The edges still live kept without a branch, which the data
	// would mispredict.
	for (size_t l = 0; l < n; l++) {
		const struct span f = live[l];
		int64_t y0 = e.lo > f.lo ? e.lo : f.lo;
		int on = f.bx >= e.ax;

		live[m] = f;
		m += (size_t)on;
		if (on && (e.fresh || f.fresh) && y0 <= e.hi && y0 <= f.hi &&
		    y0 >= base) {
			meet(cs, es, f.i, e.i);
		}
	}
	return m;
}

// The cuts of every two edges whose boxes meet, one of them fresh: in
// bands across y, each swept in x, a pair tried in the band where the
// lower of their low ends lies.  The edges go into the bands in the
// order of their left ends, then of index, which each band is swept in.
static void find_cuts(const struct edges *es, struct cuts *cs)
{
	size_t nb = (es->n / EDGES_PER_BAND) + 1;
	int64_t lo = 0;
	int64_t hi = 0;
	int64_t tall = 1;
	size_t *at = NULL;
	size_t *fill = NULL;
	size_t *fresh = NULL;
	size_t *band = xmalloc((2 * es->n + 1) * sizeof *band);
	size_t *order = NULL;
	struct span *sp = NULL;
	struct span *live = xmalloc((es->n + 1) * sizeof *live);
	struct span *lfresh = xmalloc((es->n + 1) * sizeof *lfresh);

	nb = nb > MAX_BANDS ? MAX_BANDS : nb;
	for (size_t i = 0; i < es->n; i++) {
		lo = i == 0 || y_lo(&es->e[i]) < lo ? y_lo(&es->e[i]) : lo;
		hi = i == 0 || y_hi(&es->e[i]) > hi ? y_hi(&es->e[i]) : hi;
	}
	tall = ((hi - lo) / (int64_t)nb) + 1;
	at = xcalloc(nb + 1, sizeof *at);
	// The first and last band of each edge.
	for (size_t i = 0; i < es->n; i++) {
		band[2 * i] = (size_t)((y_lo(&es->e[i]) - lo) / tall);
		band[(2 * i) + 1] = (size_t)((y_hi(&es->e[i]) - lo) / tall);
		for (size_t b = band[2 * i]; b <= band[(2 * i) + 1]; b++) {
			at[b + 1]++;
		}
	}
	for (size_t b = 0; b < nb; b++) {
		at[b + 1] += at[b];
	}
	sp = xmalloc((at[nb] + 1) * sizeof *sp);
	fill = xcalloc(nb + 1, sizeof *fill);
	fresh = xcalloc(nb + 1, sizeof *fresh);
	order = by_left(es);
	for (size_t k = 0; k < es->n; k++) {
		size_t i = order[k];
		const struct edge *e = &es->e[i];
		const struct span one = { e->a.x,  e->b.x, y_lo(e),
					  y_hi(e), i,	   e->fresh };

		for (size_t b = band[2 * i]; b <= band[(2 * i) + 1]; b++) {
			sp[at[b] + fill[b]++] = one;
			fresh[b] += (size_t)(one.fresh != 0);
		}
	}
	free(fill);
	free(order);
	free(band);
	for (size_t b = 0; b < nb; b++) {
		const struct span *in = &sp[at[b]];
		size_t n = at[b + 1] - at[b];
		size_t nlive = 0;
		size_t nfresh = 0;
		// The least y of the band: a pair whose lower low end lies
		// below it is tried in a band before.
		int64_t base = lo + ((int64_t)b * tall);

		// A band of no fresh edge tries no pair.
		if (!fresh[b]) {
			continue;
		}
		for (size_t k = 0; k < n; k++) {
			const struct span e = in[k];

			// A fresh edge is tried with all the live ones; one not
			// fresh only with the fresh, kept apart for it where
			// the band holds edges not fresh.
			if (e.fresh) {
				nlive = sweep(cs, es, live, nlive, e, base);
			} else {
				nfresh = sweep(cs, es, lfresh, nfresh, e, base);
			}
			live[nlive++] = e;
			if (e.fresh && fresh[b] < n) {
				lfresh[nfresh++] = e;
			}
		}
	}
	free(at);
	free(fresh);
	free(sp);
	free(live);
	free(lfresh);
}

// The cuts of cs by edge, of the n edges, keeping their order (a
// counting sort): those of edge i from at[i] to at[i + 1].
static size_t *cuts_by_edge(struct cuts *cs, size_t n)
{
	size_t *at = xcalloc(n + 2, sizeof *at);
	struct cut *c = xmalloc((cs->n + 1) * sizeof *c);

	for (size_t k = 0; k < cs->n; k++) {
		at[cs->c[k].e + 2]++;
	}
	for (size_t i = 0; i < n; i++) {
		at[i + 2] += at[i + 1];
	}
	for (size_t k = 0; k < cs->n; k++) {
		c[at[cs->c[k].e + 1]++] = cs->c[k];
	}
	free(cs->c);
	cs->c = c;
	return at;
}

// Sorts the n cuts c of edge e by how far along it, keeping the order
// of those as far (by insertion: they are few).
static void sort_along(struct cut *c, size_t n, const struct edge *e)
{
	struct pg_pt d = sub(e->b, e->a);

	for (size_t i = 1; i < n; i++) {
		struct cut t = c[i];
		struct pg_pt u = sub(t.p, e->a);
		int64_t s = (u.x * d.x) + (u.y * d.y);
		size_t j = i;

		for (; j > 0; j--) {
			struct pg_pt v = sub(c[j - 1].p, e->a);

			if ((v.x * d.x) + (v.y * d.y) <= s) {
				break;
			}
			c[j] = c[j - 1];
		}
		c[j] = t;
	}
}

static int pt_before(const struct pg_pt *p, const struct pg_pt *q)
{
	return pt_less(*p, *q);
}

STABLE_SORT(sort_pts, struct pg_pt, pt_before)

// Keeps the first of each point among the n points h, in their order,
// by a table of open addressing; returns how many are left.
static size_t distinct_pts(struct pg_pt *h, size_t n)
{
	size_t size = 16;
	size_t *slot = NULL;
	size_t m = 0;

	while (size < 2 * n) {
		size *= 2;
	}
	slot = xmalloc(size * sizeof *slot);
	for (size_t k = 0; k < size; k++) {
		slot[k] = (size_t)-1;
	}
	for (size_t i = 0; i < n; i++) {
		struct pg_pt p = h[i];
		uint64_t v = (((uint64_t)p.x * 0x9e3779b97f4a7c15u) ^
			      (uint64_t)p.y) *
			     0xff51afd7ed558ccdu;
		size_t k = (size_t)(v ^ (v >> 32)) & (size - 1);

		while (slot[k] != (size_t)-1 && !pt_eq(h[slot[k]], p)) {
			k = (k + 1) & (size - 1);
		}
		if (slot[k] == (size_t)-1) {
			h[m] = p;
			slot[k] = m++;
		}
	}
	free(slot);
	return m;
}

// A bound on how far along an edge, num / den of it (den above
// nought), and whether the bound itself is left out.
struct along {
	int64_t num, den;
	int open;
};

// The sign of bound p less bound q.
static inline int64_t along_cmp(struct along p, struct along q)
{
	int64_t l = p.num * q.den;
	int64_t r = q.num * p.den;

	return (l > r) - (l < r);
}

// Narrows [lo, hi] along an edge to where v + t d, t from 0 to 1, is
// no less than -1 and less than 1: one axis of the square.  Returns 0
// where no t has it.
static inline int clip(struct along *lo, struct along *hi, int64_t v, int64_t d)
{
	// Where v + t d comes to -1 (kept) and to 1 (left out), in the
	// order t meets them.
	struct along in = { -1 - v, d, 0 };
	struct along out = { 1 - v, d, 1 };

	if (d == 0) {
		return v >= -1 && v < 1;
	}
	if (d < 0) {
		in = (struct along){ v - 1, -d, 1 };
		out = (struct along){ v + 1, -d, 0 };
	}
	if (along_cmp(in, *lo) > 0 || (along_cmp(in, *lo) == 0 && in.open)) {
		*lo = in;
	}
	if (along_cmp(out, *hi) < 0 || (along_cmp(out, *hi) == 0 && out.open)) {
		*hi = out;
	}
	return 1;
}

// Whether edge e passes through the unit square of h, not at an end:
// the points from h less a half up to (not at) h and a half, in x and
// in y, the square that rounding takes them to.  A hot square so
// half open, each point of the plane is in one; an edge through a
// corner of four passes through one of them there, not all four,
// which would put its cuts there in no order along it.  First the
// line of e by the closed square: of 2 h, doubled, its corners lie 1
// off in x and y, so its turn from e (as orient) is that of 2 h, 4 t,
// less or more 2 dx and 2 dy, t the turn of h: the corners straddle
// e, or one lies on it, when 4 |t| is no more than 2 |dx| + 2 |dy|.
// Then e by the half-open square, exactly: the stretch of it, doubled
// about 2 h, that lies in it in x and in y.
static inline int near_pixel(const struct edge *e, struct pg_pt h)
{
	int64_t dx = e->b.x - e->a.x;
	int64_t dy = e->b.y - e->a.y;
	int64_t t = 0;
	struct along lo = { 0, 1, 0 };
	struct along hi = { 1, 1, 0 };
	int64_t c = 0;

	if (pt_eq(h, e->a) || pt_eq(h, e->b) || h.x < e->a.x || h.x > e->b.x ||
	    h.y < y_lo(e) || h.y > y_hi(e)) {
		return 0;
	}
	t = (dx * (h.y - e->a.y)) - (dy * (h.x - e->a.x));
	if (2 * (t < 0 ? -t : t) > dx + (dy < 0 ? -dy : dy)) {
		return 0;
	}
	if (!clip(&lo, &hi, 2 * (e->a.x - h.x), 2 * dx) ||
	    !clip(&lo, &hi, 2 * (e->a.y - h.y), 2 * dy)) {
		return 0;
	}
	c = along_cmp(lo, hi);
	return c < 0 || (c == 0 && !lo.open && !hi.open);
}

// The cell of the snap grid of point p, its column times side and its
// row.
static inline int64_t snap_cell(struct pg_pt p, const int64_t box[4],
				int64_t wide, int64_t tall, int64_t side)
{
	return (((p.x - box[0]) / wide) * side) + ((p.y - box[1]) / tall);
}

// The n points h by the cells of the snap grid into cell, those of
// cell c from at[c] to at[c + 1] in order of x, then y.
static void snap_cells(const struct pg_pt *h, size_t n, const int64_t box[4],
		       int64_t wide, int64_t tall, int64_t side, size_t *at,
		       struct pg_pt *cell)
{
	size_t *fill = xcalloc((size_t)(side * side) + 1, sizeof *fill);

	for (size_t i = 0; i < n; i++) {
		at[snap_cell(h[i], box, wide, tall, side) + 1]++;
	}
	for (int64_t c = 0; c < side * side; c++) {
		at[c + 1] += at[c];
	}
	for (size_t i = 0; i < n; i++) {
		int64_t c = snap_cell(h[i], box, wide, tall, side);

		cell[at[c] + fill[c]++] = h[i];
	}
	for (int64_t c = 0; c < side * side; c++) {
		sort_pts(&cell[at[c]], at[c + 1] - at[c]);
	}
	free(fill);
}

// Snap rounding: cuts each edge through every hot point it passes
// within half a unit of, the ends of the edges and the cuts so far, so
// no edge is left crossing another near a rounded point.  The points are
// found in a grid of cells, each edge looking in the cells of each
// column it spans that its stretch there reaches.  With last, where the
// round before snapped too, an edge not fresh, which no hot point of
// that round cut, is tried only with the cuts so far: the other points
// were all hot then (the ends of the edges are those of that round's
// edges and its cuts), and the cuts each edge gets come as they would
// from all.
static void snap(const struct edges *es, struct cuts *cs, int last)
{
	size_t n = 0;
	struct pg_pt *h = xmalloc(((2 * es->n) + cs->n + 1) * sizeof *h);
	int64_t box[4];
	int64_t side = 1;
	int64_t wide = 1;
	int64_t tall = 1;
	size_t *at = NULL;
	struct pg_pt *cell = NULL;
	size_t *cut_at = NULL;
	struct pg_pt *cut_cell = NULL;

	for (size_t i = 0; i < es->n; i++) {
		h[n++] = es->e[i].a;
		h[n++] = es->e[i].b;
	}
	for (size_t i = 0; i < cs->n; i++) {
		h[n++] = cs->c[i].p;
	}
	n = distinct_pts(h, n);
	box[0] = box[2] = h[0].x;
	box[1] = box[3] = h[0].y;
	for (size_t i = 1; i < n; i++) {
		box[0] = h[i].x < box[0] ? h[i].x : box[0];
		box[1] = h[i].y < box[1] ? h[i].y : box[1];
		box[2] = h[i].x > box[2] ? h[i].x : box[2];
		box[3] = h[i].y > box[3] ? h[i].y : box[3];
	}
	while (side * side < (int64_t)n && side < MAX_COLUMNS) {
		side++;
	}
	wide = ((box[2] - box[0]) / side) + 1;
	tall = ((box[3] - box[1]) / side) + 1;
	at = xcalloc((size_t)(side * side) + 1, sizeof *at);
	cell = xmalloc((n + 1) * sizeof *cell);
	snap_cells(h, n, box, wide, tall, side, at, cell);
	if (last) {
		size_t m = 0;

		for (size_t i = 0; i < cs->n; i++) {
			h[m++] = cs->c[i].p;
		}
		m = distinct_pts(h, m);
		cut_at = xcalloc((size_t)(side * side) + 1, sizeof *cut_at);
		cut_cell = xmalloc((m + 1) * sizeof *cut_cell);
		snap_cells(h, m, box, wide, tall, side, cut_at, cut_cell);
	}
	for (size_t i = 0, ne = es->n; i < ne; i++) {
		const struct edge *e = &es->e[i];
		int64_t c0 = (e->a.x - box[0]) / wide;
		int64_t c1 = (e->b.x - box[0]) / wide;
		const size_t *pat = last && !e->fresh ? cut_at : at;
		const struct pg_pt *pts = last && !e->fresh ? cut_cell : cell;

		for (int64_t cx = c0; cx <= c1; cx++) {
			// The stretch of e in this column, a unit more.
			double x0 = (double)(box[0] + (cx * wide)) - 1;
			double x1 = x0 + (double)wide + 2;
			double y0 = (double)y_lo(e) - 1;
			double y1 = (double)y_hi(e) + 1;
			int64_t r0 = 0;
			int64_t r1 = 0;

			if (e->b.x > e->a.x) {
				double k = (double)(e->b.y - e->a.y) /
					   (double)(e->b.x - e->a.x);
				double ya = (double)e->a.y +
					    (k * (fmax(x0, (double)e->a.x) -
						  (double)e->a.x));
				double yb = (double)e->a.y +
					    (k * (fmin(x1, (double)e->b.x) -
						  (double)e->a.x));

				y0 = fmax(y0, fmin(ya, yb) - 1);
				y1 = fmin(y1, fmax(ya, yb) + 1);
			}
			r0 = ((int64_t)floor(y0) - box[1]) / tall;
			r1 = ((int64_t)ceil(y1) - box[1]) / tall;
			r0 = r0 < 0 ? 0 : r0;
			r1 = r1 >= side ? side - 1 : r1;
			for (int64_t cy = r0; cy <= r1; cy++) {
				int64_t c = (cx * side) + cy;

				size_t k = pat[c];
				size_t hi = pat[c + 1];

				// From the first point of the cell (by x) at
				// the left end of e, to the last at its right.
				while (k < hi) {
					size_t mid = k + ((hi - k) / 2);

					if (pts[mid].x < e->a.x) {
						k = mid + 1;
					} else {
						hi = mid;
					}
				}
				for (; k < pat[c + 1] && pts[k].x <= e->b.x;
				     k++) {
					if (near_pixel(e, pts[k])) {
						add_cut(cs, i, pts[k]);
					}
				}
			}
		}
	}
	free(h);
	free(at);
	free(cell);
	free(cut_at);
	free(cut_cell);
}

// A hash of the ends and freshness of edge e.
static uint64_t twin_hash(const struct edge *e)
{
	const uint64_t v[5] = { (uint64_t)e->a.x, (uint64_t)e->a.y,
				(uint64_t)e->b.x, (uint64_t)e->b.y,
				(uint64_t)e->fresh };
	uint64_t h = 0x9e3779b97f4a7c15u;

	for (int k = 0; k < 5; k++) {
		h = (h ^ v[k]) * 0xff51afd7ed558ccdu;
		h ^= h >> 32;
	}
	return h;
}

// Takes each edge that runs between the same two points as one before
// it, as fresh, into that one: the sets that run along it added, kept
// even when they come to none.  The two would be cut alike, and their
// pieces joined at the end (join_same), so this changes nothing but
// the work: overlapping stadiums make many such twins, which else
// multiply round by round.  The edges left keep their order.  The
// first of each is found by a table of open addressing.
static void join_twins(struct edges *es)
{
	size_t size = 16;
	size_t *slot = NULL;
	size_t m = 0;

	if (es->n < 2) {
		return;
	}
	while (size < 2 * es->n) {
		size *= 2;
	}
	slot = xmalloc(size * sizeof *slot);
	for (size_t k = 0; k < size; k++) {
		slot[k] = (size_t)-1;
	}
	for (size_t i = 0; i < es->n; i++) {
		const struct edge e = es->e[i];
		size_t k = (size_t)twin_hash(&e) & (size - 1);

		for (; slot[k] != (size_t)-1; k = (k + 1) & (size - 1)) {
			struct edge *f = &es->e[slot[k]];

			if (pt_eq(f->a, e.a) && pt_eq(f->b, e.b) &&
			    f->fresh == e.fresh) {
				f->c[0] += e.c[0];
				f->c[1] += e.c[1];
				break;
			}
		}
		if (slot[k] == (size_t)-1) {
			// The first of its kind: it moves down to m, no
			// further than it stood, so the table still finds it.
			es->e[m] = e;
			slot[k] = m++;
		}
	}
	es->n = m;
	free(slot);
}

// Whether the n edges e and f are the same, in order.
static int same_edges(const struct edge *e, const struct edge *f, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (!pt_eq(e[i].a, f[i].a) || !pt_eq(e[i].b, f[i].b) ||
		    e[i].c[0] != f[i].c[0] || e[i].c[1] != f[i].c[1] ||
		    e[i].fresh != f[i].fresh) {
			return 0;
		}
	}
	return 1;
}

// Cuts the edges of es until no two cross: whether it came to that.  A
// round is a function of the edges alone, so where one gives back the
// edges of a round CYCLE or fewer before, the rounds go round from
// there: they stop where all of them would have left the edges.
static int cut_all(struct edges *es)
{
	// The edges as the last rounds left them, the last first.
	struct edges was[CYCLE];
	size_t nwas = 0;
	int plain = 0;
	int snapped = 0; // Whether the round before snapped.

	for (int round = 0; round < ROUNDS; round++) {
		struct cuts cs = { NULL, 0, 0, 0 };
		struct edges out = { NULL, 0, 0 };
		size_t *at = NULL;
		size_t back = 0;

		find_cuts(es, &cs);
		if (cs.rounded) {
			snap(es, &cs, snapped);
		}
		snapped = cs.rounded;
		if (!cs.n) {
			plain = 1;
			break;
		}
		at = cuts_by_edge(&cs, es->n);
		for (size_t i = 0; i < es->n; i++) {
			const struct edge *e = &es->e[i];
			struct pg_pt from = e->a;
			size_t k0 = at[i];
			size_t k = at[i + 1];

			sort_along(&cs.c[k0], k - k0, e);
			for (size_t j = k0; j < k; j++) {
				push(&out, from, cs.c[j].p, e->c);
				from = cs.c[j].p;
			}
			push(&out, from, e->b, e->c);
			out.e[out.n - 1].fresh = k > k0;
		}
		free(at);
		free(cs.c);
		if (nwas == CYCLE) {
			free(was[CYCLE - 1].e);
			nwas--;
		}
		memmove(&was[1], &was[0], nwas * sizeof *was);
		was[0] = *es;
		nwas++;
		*es = out;
		join_twins(es);
		// The edges after round + 1 rounds as those after back
		// fewer: from there they go round in turns of back, so
		// ROUNDS rounds leave those left rounds into a turn.
		for (back = 1; back <= nwas; back++) {
			if (es->n == was[back - 1].n &&
			    same_edges(es->e, was[back - 1].e, es->n)) {
				break;
			}
		}
		if (back <= nwas) {
			size_t left = (size_t)(ROUNDS - (round + 1)) % back;

			if (left) {
				struct edges t = was[back - 1 - left];

				was[back - 1 - left] = *es;
				*es = t;
			}
			break;
		}
	}
	for (size_t i = 0; i < nwas; i++) {
		free(was[i].e);
	}
	return plain;
}

static int ends_before(const struct edge *e, const struct edge *f)
{
	int c = pt_cmp(e->a, f->a);

	return c ? c < 0 : pt_less(e->b, f->b);
}

STABLE_SORT(sort_ends, struct edge, ends_before)

// Joins the edges that run between the same two points, and drops those
// no set runs along at all.
static void join_same(struct edges *es)
{
	size_t m = 0;

	// Of two empty sets there is no edge, and no array to sort.
	if (!es->n) {
		return;
	}
	sort_ends(es->e, es->n);
	for (size_t i = 0; i < es->n; i++) {
		if (m && pt_eq(es->e[m - 1].a, es->e[i].a) &&
		    pt_eq(es->e[m - 1].b, es->e[i].b)) {
			es->e[m - 1].c[0] += es->e[i].c[0];
			es->e[m - 1].c[1] += es->e[i].c[1];
		} else {
			es->e[m++] = es->e[i];
		}
	}
	es->n = 0;
	for (size_t i = 0; i < m; i++) {
		if (es->e[i].c[0] || es->e[i].c[1]) {
			es->e[es->n++] = es->e[i];
		}
	}
}

// An edge as a ray from a point meets it, in units doubled: its ends,
// the one of less x first, and what it adds to the windings of the sets
// round a point below it; for the rays right from the middles of the
// upright edges, the same with x and y swapped (which turns a side
// left of an edge going up into a side below one going right).
struct ray_edge {
	struct pg_pt a, b;
	int w[2];
	size_t i;
};

// The edges in columns along one axis (x for k 0, y for 1): column c
// holds those that span part of it, from at[c] to at[c + 1] in re.
struct columns {
	int64_t lo, wide;
	size_t n;
	size_t *at;
	struct ray_edge *re;
};

static int64_t lo_of(const struct edge *e, int k)
{
	if (k == 0) {
		return e->a.x;
	}
	return e->a.y < e->b.y ? e->a.y : e->b.y;
}

static int64_t hi_of(const struct edge *e, int k)
{
	if (k == 0) {
		return e->b.x;
	}
	return e->a.y < e->b.y ? e->b.y : e->a.y;
}

// Half of v, rounded down.
static inline int64_t half_down(int64_t v)
{
	return v >= 0 ? v / 2 : -((1 - v) / 2);
}

static inline size_t column(const struct columns *cl, int64_t v)
{
	int64_t c = (v - cl->lo) / cl->wide;

	if (c < 0) {
		return 0;
	}
	return (size_t)c >= cl->n ? cl->n - 1 : (size_t)c;
}

// Edge i of es as the rays along axis k meet it.
static struct ray_edge ray_of(const struct edges *es, size_t i, int k)
{
	const struct edge *e = &es->e[i];
	int up = e->a.y < e->b.y;
	struct pg_pt lo = up ? e->a : e->b;
	struct pg_pt hi = up ? e->b : e->a;
	struct ray_edge r;

	r.i = i;
	if (k == 0) {
		r.a = (struct pg_pt){ 2 * e->a.x, 2 * e->a.y };
		r.b = (struct pg_pt){ 2 * e->b.x, 2 * e->b.y };
		r.w[0] = -e->c[0];
		r.w[1] = -e->c[1];
	} else {
		r.a = (struct pg_pt){ 2 * lo.y, 2 * lo.x };
		r.b = (struct pg_pt){ 2 * hi.y, 2 * hi.x };
		r.w[0] = up ? e->c[0] : -e->c[0];
		r.w[1] = up ? e->c[1] : -e->c[1];
	}
	return r;
}

// The middle of edge i of es, in units doubled, x and y swapped for k 1.
static struct pg_pt ray_from(const struct edges *es, size_t i, int k)
{
	const struct edge *e = &es->e[i];
	struct pg_pt m = { e->a.x + e->b.x, e->a.y + e->b.y };

	return k == 0 ? m : (struct pg_pt){ m.y, m.x };
}

// The columns of the edges that span some of axis k, each the units
// from its low end up to (not at) its high end.
static struct columns make_columns(const struct edges *es, int k)
{
	struct columns cl = { 0, 1, 1, NULL, NULL };
	int64_t hi = 0;
	size_t total = 0;
	// The units the edges span, all together.
	double spans = 0;
	double most = 0;

	for (size_t i = 0; i < es->n; i++) {
		int64_t l = lo_of(&es->e[i], k);
		int64_t h = hi_of(&es->e[i], k);

		cl.lo = i == 0 || l < cl.lo ? l : cl.lo;
		hi = i == 0 || h > hi ? h : hi;
		spans += (double)(h - l);
	}
	// About EDGES_PER_COLUMN edges a column, of the columns they
	// span no more than SPANNED a column each.
	most = spans > 0 ? (double)SPANNED * (double)es->n *
				   (double)(hi - cl.lo + 1) / spans :
			   (double)MAX_RAY_COLUMNS;
	cl.n = (es->n / EDGES_PER_COLUMN) + 1;
	cl.n = cl.n > MAX_RAY_COLUMNS ? MAX_RAY_COLUMNS : cl.n;
	cl.n = (double)cl.n > most ? (size_t)most + 1 : cl.n;
	cl.wide = ((hi - cl.lo) / (int64_t)cl.n) + 1;
	cl.at = xcalloc(cl.n + 1, sizeof *cl.at);
	for (int pass = 0; pass < 2; pass++) {
		size_t *fill = pass ? xcalloc(cl.n + 1, sizeof *fill) : NULL;

		for (size_t i = 0; i < es->n; i++) {
			const struct edge *e = &es->e[i];
			struct ray_edge r;

			if (lo_of(e, k) == hi_of(e, k)) {
				continue;
			}
			r = ray_of(es, i, k);
			for (size_t c = column(&cl, lo_of(e, k)),
				    c1 = column(&cl, hi_of(e, k) - 1);
			     c <= c1; c++) {
				if (pass) {
					cl.re[cl.at[c] + fill[c]++] = r;
				} else {
					cl.at[c + 1]++;
				}
			}
		}
		if (!pass) {
			for (size_t c = 0; c < cl.n; c++) {
				cl.at[c + 1] += cl.at[c];
			}
			total = cl.at[cl.n];
			cl.re = xmalloc((total + 1) * sizeof *cl.re);
		}
		free(fill);
	}
	return cl;
}

static void free_columns(struct columns *cl)
{
	free(cl->at);
	free(cl->re);
}

// How often each set winds round the side above edge i (its left), of
// an edge not upright, by the edges across the ray up from its middle;
// of an upright edge, the side right of it, by the ray right; into
// w[i], for each edge i of axis k (not upright for k 0, upright for 1),
// those of a column of cl together.
static void winds(const struct edges *es, const struct columns *cl, int k,
		  int (*w)[2])
{
	size_t *at = xcalloc(cl->n + 1, sizeof *at);
	size_t *fill = xcalloc(cl->n + 1, sizeof *fill);
	size_t *q = xmalloc((es->n + 1) * sizeof *q);

	for (int pass = 0; pass < 2; pass++) {
		for (size_t i = 0; i < es->n; i++) {
			size_t c = 0;

			if ((es->e[i].a.x != es->e[i].b.x) != (k == 0)) {
				continue;
			}
			c = column(cl, half_down(ray_from(es, i, k).x));
			if (pass) {
				q[at[c] + fill[c]++] = i;
			} else {
				at[c + 1]++;
			}
		}
		for (size_t c = 0; !pass && c < cl->n; c++) {
			at[c + 1] += at[c];
		}
	}
	for (size_t c = 0; c < cl->n; c++) {
		const struct ray_edge *re = &cl->re[cl->at[c]];
		size_t nre = cl->at[c + 1] - cl->at[c];

		for (size_t j = at[c]; j < at[c + 1]; j++) {
			size_t i = q[j];
			struct pg_pt m = ray_from(es, i, k);
			int s[2] = { 0, 0 };

			// Without branches, which the data would mispredict:
			// each edge across the ray and above its start.
			for (size_t l = 0; l < nre; l++) {
				const struct ray_edge *f = &re[l];
				int64_t d =
					((f->b.x - f->a.x) * (m.y - f->a.y)) -
					((f->b.y - f->a.y) * (m.x - f->a.x));
				int on = (int)(f->i != i) *
					 (int)(f->a.x <= m.x) *
					 (int)(m.x < f->b.x) * (int)(d < 0);

				s[0] += on * f->w[0];
				s[1] += on * f->w[1];
			}
			w[i][0] = s[0];
			w[i][1] = s[1];
		}
	}
	free(at);
	free(fill);
	free(q);
}

static int inside(int op, const int w[2])
{
	int a = w[0] != 0;
	int b = w[1] != 0;

	if (op == PG_UNION) {
		return a || b;
	}
	return op == PG_DIFF ? a && !b : a && b;
}

// An edge of the result, the inside on its left.
struct arrow {
	struct pg_pt from, to;
};

// An arrow and how many came before it.
struct karrow {
	struct arrow a;
	size_t k;
};

// Whether arrow p comes before arrow q by where it starts, then by how
// many came before it.
static int back_before(const struct karrow *p, const struct karrow *q)
{
	return pt_less(p->a.from, q->a.from) ||
	       (pt_eq(p->a.from, q->a.from) && p->k < q->k);
}

STABLE_SORT(sort_back, struct karrow, back_before)

// A ray rays_left casts: from m (as ray_from gives it) of edge i, and
// what it counts into l.
struct ray {
	struct pg_pt m;
	size_t i;
	int *l;
};

static int ray_before(const struct ray *p, const struct ray *q)
{
	return p->m.x < q->m.x;
}

STABLE_SORT(sort_rays, struct ray, ray_before)

// How often each set winds round the side left of edge e[k] of es, for
// each of the n edges e, into l[k] (above one not upright), by the
// edges across the ray up from its middle, or of an upright edge right
// from it and then across it, as winds counts them: all the rays along
// an axis together, each edge counted into those whose start lies in
// its span.
static void rays_left(const struct edges *es, const size_t *e, size_t n,
		      int (*l)[2])
{
	struct ray *ry = xmalloc((n + 1) * sizeof *ry);

	for (int k = 0; k < 2; k++) {
		size_t nr = 0;

		for (size_t j = 0; j < n; j++) {
			const struct edge *g = &es->e[e[j]];

			if ((g->a.x == g->b.x) == k) {
				ry[nr++] = (struct ray){ ray_from(es, e[j], k),
							 e[j], l[j] };
				l[j][0] = k ? g->c[0] : 0;
				l[j][1] = k ? g->c[1] : 0;
			}
		}
		if (!nr) {
			continue;
		}
		sort_rays(ry, nr);
		for (size_t j = 0; j < es->n; j++) {
			struct ray_edge f;
			size_t lo = 0;
			size_t hi = nr;

			if (lo_of(&es->e[j], k) == hi_of(&es->e[j], k)) {
				continue;
			}
			f = ray_of(es, j, k);
			// The first ray from f.a.x on.
			while (lo < hi) {
				size_t mid = lo + ((hi - lo) / 2);

				if (ry[mid].m.x < f.a.x) {
					lo = mid + 1;
				} else {
					hi = mid;
				}
			}
			for (; lo < nr && ry[lo].m.x < f.b.x; lo++) {
				if (ry[lo].i != j &&
				    orient(f.a, f.b, ry[lo].m) < 0) {
					ry[lo].l[0] += f.w[0];
					ry[lo].l[1] += f.w[1];
				}
			}
		}
	}
	free(ry);
}

// A side of an edge as it leaves an end: of edge i from a, dart 2 i,
// or from b, dart 2 i + 1, going the way dir.
struct dart {
	struct pg_pt dir;
	size_t id;
};

// Whether way u comes before way v counterclockwise from that of +x,
// which is first.
static int way_before(struct pg_pt u, struct pg_pt v)
{
	int hu = u.y < 0 || (u.y == 0 && u.x < 0);
	int hv = v.y < 0 || (v.y == 0 && v.x < 0);

	return hu != hv ? hu < hv : cross(u, v) > 0;
}

// The darts of the edges of es into d, those of each point together,
// counterclockwise from +x (by a table of open addressing, then by
// insertion), the darts of point g from (*at)[g] to (*at)[g + 1];
// returns how many points, or 0 where two darts of a point go one way
// (edges along each other).
static size_t darts_round(const struct edges *es, struct dart *d, size_t **at)
{
	size_t nd = 2 * es->n;
	size_t size = 16;
	size_t *slot = NULL;
	size_t *group = xmalloc((nd + 1) * sizeof *group);
	struct pg_pt *pt = xmalloc((nd + 1) * sizeof *pt);
	size_t *fill = NULL;
	size_t ng = 0;
	int ok = 1;

	while (size < 2 * nd) {
		size *= 2;
	}
	slot = xmalloc(size * sizeof *slot);
	for (size_t k = 0; k < size; k++) {
		slot[k] = (size_t)-1;
	}
	for (size_t j = 0; j < nd; j++) {
		const struct edge *e = &es->e[j / 2];
		struct pg_pt p = j % 2 ? e->b : e->a;
		uint64_t v = (((uint64_t)p.x * 0x9e3779b97f4a7c15U) ^
			      (uint64_t)p.y) *
			     0xff51afd7ed558ccdU;
		size_t k = (size_t)(v ^ (v >> 32)) & (size - 1);

		while (slot[k] != (size_t)-1 && !pt_eq(pt[slot[k]], p)) {
			k = (k + 1) & (size - 1);
		}
		if (slot[k] == (size_t)-1) {
			pt[ng] = p;
			slot[k] = ng++;
		}
		group[j] = slot[k];
	}
	*at = xcalloc(ng + 2, sizeof **at);
	fill = xcalloc(ng + 1, sizeof *fill);
	for (size_t j = 0; j < nd; j++) {
		(*at)[group[j] + 1]++;
	}
	for (size_t g = 0; g < ng; g++) {
		(*at)[g + 1] += (*at)[g];
	}
	for (size_t j = 0; j < nd; j++) {
		const struct edge *e = &es->e[j / 2];
		struct dart t = { j % 2 ? sub(e->a, e->b) : sub(e->b, e->a),
				  j };

		d[(*at)[group[j]] + fill[group[j]]++] = t;
	}
	for (size_t g = 0; ok && g < ng; g++) {
		for (size_t q = (*at)[g] + 1; q < (*at)[g + 1]; q++) {
			struct dart t = d[q];
			size_t r = q;

			for (; r > (*at)[g] && way_before(t.dir, d[r - 1].dir);
			     r--) {
				d[r] = d[r - 1];
			}
			d[r] = t;
		}
		for (size_t q = (*at)[g] + 1; ok && q < (*at)[g + 1]; q++) {
			ok = way_before(d[q - 1].dir, d[q].dir);
		}
	}
	free(slot);
	free(group);
	free(pt);
	free(fill);
	return ok ? ng : 0;
}

// How often each set winds round the side left of each edge of es,
// into l, where no two edges cross or meet but at their ends: each
// face of them, between two darts from a point turning counterclockwise
// one to the next, the first's left and the next one's right, and the
// two sides of an edge differing by the sets that run along it.  One
// ray (rays_left) gives one side of an edge of each piece of the
// drawing that hangs together, and the rest follow round its points,
// first from none and then from what the ray gives.  Returns 0, and
// nothing sure in l, where two ways would give a side apart, which no
// such drawing does.
static int face_winds(const struct edges *es, int (*l)[2])
{
	size_t nd = 2 * es->n;
	struct dart *d = xmalloc((nd + 1) * sizeof *d);
	size_t *at = NULL;
	size_t ng = darts_round(es, d, &at);
	// Of each dart in the order round the points, the one at the
	// other end of its edge, the next round its point, and what the
	// sets that run along its edge add crossing it from its left.
	size_t *pos = xmalloc((nd + 1) * sizeof *pos);
	size_t *other = xmalloc((nd + 1) * sizeof *other);
	size_t *next = xmalloc((nd + 1) * sizeof *next);
	int(*dc)[2] = xmalloc((nd + 1) * sizeof *dc);
	size_t *stack = xmalloc((nd + 1) * sizeof *stack);
	int(*w)[2] = xmalloc((nd + 1) * sizeof *w);
	// The piece of the drawing of each dart, (size_t)-1 for none yet.
	size_t *piece = xmalloc((nd + 1) * sizeof *piece);
	// Of each piece the edge its ray starts from, and what it gives.
	size_t *seed = xmalloc((es->n + 1) * sizeof *seed);
	int(*sw)[2] = NULL;
	size_t seeds = 0;
	int ok = ng > 0 || !nd;

	for (size_t g = 0; ok && g < ng; g++) {
		for (size_t q = at[g]; q < at[g + 1]; q++) {
			const int *c = es->e[d[q].id / 2].c;
			int sign = d[q].id % 2 ? -1 : 1;

			pos[d[q].id] = q;
			next[q] = q + 1 < at[g + 1] ? q + 1 : at[g];
			dc[q][0] = sign * c[0];
			dc[q][1] = sign * c[1];
			piece[q] = (size_t)-1;
		}
	}
	for (size_t q = 0; ok && q < nd; q++) {
		other[q] = pos[d[q].id ^ 1];
	}
	for (size_t i = 0; ok && i < es->n; i++) {
		size_t f = pos[2 * i];
		size_t n = 0;

		if (piece[f] != (size_t)-1) {
			continue;
		}
		w[f][0] = w[f][1] = 0;
		piece[f] = seeds;
		seed[seeds++] = i;
		stack[n++] = f;
		while (ok && n) {
			size_t p = stack[--n];
			// The other side of p's edge, and the dart after p.
			const size_t to[2] = { other[p], next[p] };

			for (int k = 0; ok && k < 2; k++) {
				size_t t = to[k];
				int v[2];

				v[0] = k ? w[p][0] + dc[t][0] :
					   w[p][0] - dc[p][0];
				v[1] = k ? w[p][1] + dc[t][1] :
					   w[p][1] - dc[p][1];
				if (piece[t] != (size_t)-1) {
					ok = w[t][0] == v[0] && w[t][1] == v[1];
				} else {
					w[t][0] = v[0];
					w[t][1] = v[1];
					piece[t] = piece[p];
					stack[n++] = t;
				}
			}
		}
	}
	if (ok) {
		sw = xmalloc((seeds + 1) * sizeof *sw);
		rays_left(es, seed, seeds, sw);
	}
	for (size_t i = 0; ok && i < es->n; i++) {
		size_t q = pos[2 * i];

		l[i][0] = w[q][0] + sw[piece[q]][0];
		l[i][1] = w[q][1] + sw[piece[q]][1];
	}
	free(d);
	free(at);
	free(pos);
	free(other);
	free(next);
	free((void *)dc);
	free(stack);
	free((void *)w);
	free(piece);
	free(seed);
	free((void *)sw);
	return ok;
}

// The edges of es that bound the result of op, the inside on the left;
// of edges cut till none cross (plain), the windings by face_winds,
// else by the rays.
static struct arrow *bounds(const struct edges *es, int op, int plain,
			    size_t *n)
{
	struct arrow *ar = xmalloc((es->n + 1) * sizeof *ar);
	int(*w)[2] = xmalloc((es->n + 1) * sizeof *w);
	struct karrow *fw = xmalloc((es->n + 1) * sizeof *fw);
	struct karrow *bw = xmalloc((es->n + 1) * sizeof *bw);
	size_t nf = 0;
	size_t nb = 0;
	size_t fi = 0;
	size_t bi = 0;

	if (!plain || !face_winds(es, w)) {
		struct columns cx = make_columns(es, 0);
		struct columns cy = make_columns(es, 1);

		winds(es, &cx, 0, w);
		winds(es, &cy, 1, w);
		free_columns(&cx);
		free_columns(&cy);
		// Of an upright edge the side right of it, then across it.
		for (size_t i = 0; i < es->n; i++) {
			if (es->e[i].a.x == es->e[i].b.x) {
				w[i][0] += es->e[i].c[0];
				w[i][1] += es->e[i].c[1];
			}
		}
	}
	for (size_t i = 0; i < es->n; i++) {
		const struct edge *e = &es->e[i];
		const int l[2] = { w[i][0], w[i][1] };
		const int r[2] = { l[0] - e->c[0], l[1] - e->c[1] };

		if (inside(op, l) && !inside(op, r)) {
			fw[nf] = (struct karrow){ { e->a, e->b }, nf + nb };
			nf++;
		} else if (inside(op, r) && !inside(op, l)) {
			bw[nb] = (struct karrow){ { e->b, e->a }, nf + nb };
			nb++;
		}
	}
	// Those along their edges come by their ends, as the edges do; those
	// back sorted alike, and the two merged, in the order a sort of all
	// by where they start gives.
	sort_back(bw, nb);
	*n = 0;
	while (fi < nf || bi < nb) {
		ar[(*n)++] =
			bi == nb || (fi < nf && back_before(&fw[fi], &bw[bi])) ?
				fw[fi++].a :
				bw[bi++].a;
	}
	free((void *)w);
	free(fw);
	free(bw);
	return ar;
}

// Whether v turns less far counterclockwise from r than u does, in
// [0, 2 pi).
static int half(struct pg_pt r, struct pg_pt v)
{
	int64_t c = cross(r, v);

	return !(c > 0 || (c == 0 && (r.x * v.x) + (r.y * v.y) > 0));
}

static int ccw_less(struct pg_pt r, struct pg_pt u, struct pg_pt v)
{
	int hu = half(r, u);
	int hv = half(r, v);

	return hu != hv ? hu < hv : cross(u, v) > 0;
}

// Of each of the n edges ar (sorted by from) the first edge from where
// it goes, or n for none, by a table of open addressing of the first
// edge from each point.
static size_t *firsts_from(const struct arrow *ar, size_t n)
{
	size_t size = 16;
	size_t *slot = NULL;
	size_t *first = xmalloc((n + 1) * sizeof *first);

	while (size < 2 * n) {
		size *= 2;
	}
	slot = xmalloc(size * sizeof *slot);
	for (size_t k = 0; k < size; k++) {
		slot[k] = (size_t)-1;
	}
	for (size_t j = 0; j < n; j++) {
		size_t k = 0;

		if (j && pt_eq(ar[j].from, ar[j - 1].from)) {
			continue;
		}
		k = pt_hash(ar[j].from) & (size - 1);
		while (slot[k] != (size_t)-1) {
			k = (k + 1) & (size - 1);
		}
		slot[k] = j;
	}
	for (size_t j = 0; j < n; j++) {
		size_t k = pt_hash(ar[j].to) & (size - 1);

		while (slot[k] != (size_t)-1 &&
		       !pt_eq(ar[slot[k]].from, ar[j].to)) {
			k = (k + 1) & (size - 1);
		}
		first[j] = slot[k] == (size_t)-1 ? n : slot[k];
	}
	free(slot);
	return first;
}

// The points where two or more rings meet, or a ring meets itself: of
// the n points knot, sorted, whether p is one.
struct knots {
	struct pg_pt *p;
	size_t n;
};

static int is_knot(const struct knots *k, struct pg_pt p)
{
	size_t lo = 0;
	size_t hi = k->n;

	while (lo < hi) {
		size_t mid = lo + ((hi - lo) / 2);

		if (pt_less(k->p[mid], p)) {
			lo = mid + 1;
		} else {
			hi = mid;
		}
	}
	return lo < k->n && pt_eq(k->p[lo], p);
}

// Keeps one of each run of equal points of the n sorted points p;
// returns how many are left.
static size_t distinct_sorted(struct pg_pt *p, size_t n)
{
	size_t m = 1;

	for (size_t i = 1; i < n; i++) {
		if (!pt_eq(p[i], p[m - 1])) {
			p[m++] = p[i];
		}
	}
	return m;
}

// Drops the corners of the n points p where the ring runs straight on,
// but for the knots k: another pass there keeps its corner, which an
// edge straight through it would then pass on.
static size_t straighten(struct pg_pt *p, size_t n, const struct knots *k)
{
	int again = 1;

	while (again && n >= 3) {
		size_t m = 0;

		again = 0;
		for (size_t i = 0; i < n; i++) {
			struct pg_pt a = m ? p[m - 1] : p[n - 1];
			struct pg_pt c = p[(i + 1) % n];

			if (orient(a, p[i], c) == 0 && !is_knot(k, p[i])) {
				again = 1;
			} else {
				p[m++] = p[i];
			}
		}
		n = m;
	}
	return n;
}

// Takes ring p of n points (room for them) into s as rings that pass no
// point twice, each loop between two passes its own ring.
static void add_loops(struct pg_set *s, struct pg_pt *p, size_t n,
		      const struct knots *k)
{
	for (size_t i = 1; i < n; i++) {
		for (size_t j = 0; j < i; j++) {
			if (pt_eq(p[i], p[j])) {
				struct pg_pt *loop =
					xmalloc((i - j + 1) * sizeof *loop);

				memcpy(loop, &p[j], (i - j) * sizeof *loop);
				add_loops(s, loop, i - j, k);
				memmove(&p[j], &p[i], (n - i) * sizeof *p);
				add_loops(s, p, n - (i - j), k);
				return;
			}
		}
	}
	add_ring(s, p, straighten(p, n, k));
}

// Whether the n points p pass a point twice.
static int repeats(const struct pg_pt *p, size_t n)
{
	struct pg_pt *q = xmalloc((n + 1) * sizeof *q);
	int twice = 0;

	memcpy(q, p, n * sizeof *q);
	sort_pts(q, n);
	for (size_t i = 1; !twice && i < n; i++) {
		twice = pt_eq(q[i], q[i - 1]);
	}
	free(q);
	return twice;
}

// The rings the edges ar make, each turning at a corner onto the next
// edge round the inside.
static void link(struct pg_set *s, const struct arrow *ar, size_t n)
{
	char *used = xcalloc(n + 1, 1);
	struct pg_pt *p = xmalloc((n + 1) * sizeof *p);
	size_t *first = firsts_from(ar, n);
	struct knots k = { xmalloc((n + 1) * sizeof *k.p), 0 };

	// A point two arrows leave is passed twice.
	for (size_t j = 0; j < n; j++) {
		if (first[j] + 1 < n &&
		    pt_eq(ar[first[j] + 1].from, ar[j].to) &&
		    (!k.n || !pt_eq(k.p[k.n - 1], ar[j].to))) {
			k.p[k.n++] = ar[j].to;
		}
	}
	sort_pts(k.p, k.n);
	k.n = k.n ? distinct_sorted(k.p, k.n) : 0;

	for (size_t i0 = 0; i0 < n; i0++) {
		size_t cur = i0;
		size_t m = 0;

		if (used[i0]) {
			continue;
		}
		used[i0] = 1;
		for (;;) {
			struct pg_pt back = sub(ar[cur].from, ar[cur].to);
			size_t best = n;

			p[m++] = ar[cur].from;
			for (size_t j = first[cur];
			     j < n && pt_eq(ar[j].from, ar[cur].to); j++) {
				if ((!used[j] || j == i0) &&
				    (best == n ||
				     ccw_less(back,
					      sub(ar[best].to, ar[best].from),
					      sub(ar[j].to, ar[j].from)))) {
					best = j;
				}
			}
			if (best == n || best == i0) {
				break;
			}
			used[best] = 1;
			cur = best;
		}
		m = straighten(p, m, &k);
		if (m >= 3) {
			struct pg_pt *q = xmalloc((m + 1) * sizeof *q);

			memcpy(q, p, m * sizeof *q);
			if (repeats(q, m)) {
				add_loops(s, q, m, &k);
			} else {
				add_ring(s, q, m);
			}
		}
	}
	free(used);
	free(p);
	free(first);
	free(k.p);
}

// Whether the point m, in units doubled, is inside ring r (the even-odd
// rule), of a point on none of its edges.
static int ring_holds(const struct pg_ring *r, struct pg_pt m)
{
	int in = 0;

	if (m.x < 2 * r->box[0] || m.x > 2 * r->box[2] || m.y < 2 * r->box[1] ||
	    m.y > 2 * r->box[3]) {
		return 0;
	}
	for (size_t i = 0; i < r->n; i++) {
		struct pg_pt a = { 2 * r->p[i].x, 2 * r->p[i].y };
		struct pg_pt b = { 2 * r->p[(i + 1) % r->n].x,
				   2 * r->p[(i + 1) % r->n].y };

		if ((a.y > m.y) != (b.y > m.y)) {
			int o = orient(a, b, m);

			if (b.y > a.y ? o > 0 : o < 0) {
				in = !in;
			}
		}
	}
	return in;
}

static const struct pg_set *sort_set;

static int by_place(const void *p, const void *q)
{
	const struct pg_ring *a = &sort_set->r[*(const size_t *)p];
	const struct pg_ring *b = &sort_set->r[*(const size_t *)q];

	if (a->box[1] != b->box[1]) {
		return (a->box[1] > b->box[1]) - (a->box[1] < b->box[1]);
	}
	return (a->box[0] > b->box[0]) - (a->box[0] < b->box[0]);
}

// The outlines of a set in a grid of cells over the boxes of its rings,
// each in every cell its box covers, but one that covers more than
// GRID_COVER cells, which is in all of them (big).
#define GRID_COVER 64
struct box_grid {
	int64_t x0, y0, wide, tall;
	size_t side;
	size_t *at, *id;
	size_t *big;
	size_t nbig;
};

static size_t grid_col(const struct box_grid *g, int64_t v, int64_t lo,
		       int64_t step)
{
	int64_t c = (v - lo) / step;

	return c < 0 ? 0 : (size_t)c >= g->side ? g->side - 1 : (size_t)c;
}

static struct box_grid outline_grid(const struct pg_set *s)
{
	struct box_grid g = { 0, 0, 1, 1, 1, NULL, NULL, NULL, 0 };
	int64_t x1 = 0;
	int64_t y1 = 0;
	size_t nout = 0;
	size_t *fill = NULL;

	for (size_t i = 0; i < s->n; i++) {
		const int64_t *b = s->r[i].box;

		g.x0 = i == 0 || b[0] < g.x0 ? b[0] : g.x0;
		g.y0 = i == 0 || b[1] < g.y0 ? b[1] : g.y0;
		x1 = i == 0 || b[2] > x1 ? b[2] : x1;
		y1 = i == 0 || b[3] > y1 ? b[3] : y1;
		nout += !s->r[i].hole;
	}
	while (g.side * g.side < nout && g.side < MAX_COLUMNS) {
		g.side++;
	}
	g.wide = ((x1 - g.x0) / (int64_t)g.side) + 1;
	g.tall = ((y1 - g.y0) / (int64_t)g.side) + 1;
	g.at = xcalloc((g.side * g.side) + 1, sizeof *g.at);
	g.big = xmalloc((nout + 1) * sizeof *g.big);
	for (int pass = 0; pass < 2; pass++) {
		for (size_t i = 0; i < s->n; i++) {
			const int64_t *b = s->r[i].box;
			size_t c0 = grid_col(&g, b[0], g.x0, g.wide);
			size_t c1 = grid_col(&g, b[2], g.x0, g.wide);
			size_t r0 = grid_col(&g, b[1], g.y0, g.tall);
			size_t r1 = grid_col(&g, b[3], g.y0, g.tall);

			if (s->r[i].hole) {
				continue;
			}
			if ((c1 - c0 + 1) * (r1 - r0 + 1) > GRID_COVER) {
				if (pass) {
					g.big[g.nbig++] = i;
				}
				continue;
			}
			for (size_t cx = c0; cx <= c1; cx++) {
				for (size_t cy = r0; cy <= r1; cy++) {
					size_t c = (cx * g.side) + cy;

					if (pass) {
						g.id[g.at[c] + fill[c]++] = i;
					} else {
						g.at[c + 1]++;
					}
				}
			}
		}
		if (!pass) {
			for (size_t c = 0; c < g.side * g.side; c++) {
				g.at[c + 1] += g.at[c];
			}
			g.id = xmalloc((g.at[g.side * g.side] + 1) *
				       sizeof *g.id);
			fill = xcalloc((g.side * g.side) + 1, sizeof *fill);
		}
	}
	free(fill);
	return g;
}

// Of the clean set s, the least outline (by area) round the point m
// (in units doubled), of those grid g holds, or s->n for none.
static size_t owner_of(const struct pg_set *s, const struct box_grid *g,
		       const long double *area, struct pg_pt m)
{
	size_t c = (grid_col(g, half_down(m.x), g->x0, g->wide) * g->side) +
		   grid_col(g, half_down(m.y), g->y0, g->tall);
	size_t best = s->n;

	for (size_t k = g->at[c]; k < g->at[c + 1] + g->nbig; k++) {
		size_t j = k < g->at[c + 1] ? g->id[k] :
					      g->big[k - g->at[c + 1]];

		if ((best == s->n || area[j] < area[best] ||
		     (j < best && area[j] == area[best])) &&
		    ring_holds(&s->r[j], m)) {
			best = j;
		}
	}
	return best;
}

// Orders the rings of s as pieces: each outline, from the lowest, and
// after it the holes it holds, each in the least outline round it.  The
// outlines round a hole are found in a grid of their boxes.
static void pieces(struct pg_set *s)
{
	size_t n = s->n;
	size_t *order = xmalloc((n + 1) * sizeof *order);
	size_t *owner = xmalloc((n + 1) * sizeof *owner);
	long double *area = xmalloc((n + 1) * sizeof *area);
	struct pg_ring *r = xmalloc((n + 1) * sizeof *r);
	// The holes of each outline, in order, from first[o] on by next.
	size_t *first = xmalloc((n + 1) * sizeof *first);
	size_t *last = xmalloc((n + 1) * sizeof *last);
	size_t *next = xmalloc((n + 1) * sizeof *next);
	struct box_grid g;
	size_t m = 0;

	for (size_t i = 0; i < n; i++) {
		order[i] = i;
		area[i] = ring_area(s->r[i].p, s->r[i].n);
		s->r[i].hole = area[i] < 0;
		owner[i] = n;
		first[i] = last[i] = next[i] = n;
	}
	sort_set = s;
	qsort(order, n, sizeof *order, by_place);
	g = outline_grid(s);
	for (size_t i = 0; i < n; i++) {
		const struct pg_ring *h = &s->r[i];
		struct pg_pt mid = { h->p[0].x + h->p[1].x,
				     h->p[0].y + h->p[1].y };

		if (h->hole) {
			owner[i] = owner_of(s, &g, area, mid);
		}
	}
	for (size_t l = 0; l < n; l++) {
		size_t h = order[l];
		size_t o = owner[h];

		if (!s->r[h].hole || o == n) {
			continue;
		}
		if (first[o] == n) {
			first[o] = h;
		} else {
			next[last[o]] = h;
		}
		last[o] = h;
	}
	s->npiece = 0;
	for (size_t k = 0; k < n; k++) {
		size_t o = order[k];

		if (s->r[o].hole) {
			continue;
		}
		r[m] = s->r[o];
		r[m++].piece = s->npiece;
		for (size_t h = first[o]; h != n; h = next[h]) {
			r[m] = s->r[h];
			r[m++].piece = s->npiece;
		}
		s->npiece++;
	}
	for (size_t i = 0; i < n; i++) {
		if (s->r[i].hole && owner[i] == n) {
			free(s->r[i].p);
		}
	}
	free(s->r);
	s->r = r;
	s->n = m;
	free(order);
	free(owner);
	free(area);
	free(first);
	free(last);
	free(next);
	free(g.at);
	free(g.id);
	free(g.big);
}

// A copy of the set s, its rings and points, moved by o.
static struct pg_set copied(const struct pg_set *s, struct pg_pt o)
{
	struct pg_set c = { NULL, s->n, s->npiece };

	c.r = xmalloc((s->n + 1) * sizeof *c.r);
	for (size_t i = 0; i < s->n; i++) {
		struct pg_ring *g = &c.r[i];

		*g = s->r[i];
		g->p = xmalloc((g->n + 1) * sizeof *g->p);
		for (size_t k = 0; k < g->n; k++) {
			g->p[k].x = s->r[i].p[k].x + o.x;
			g->p[k].y = s->r[i].p[k].y + o.y;
		}
		g->box[0] += o.x;
		g->box[1] += o.y;
		g->box[2] += o.x;
		g->box[3] += o.y;
	}
	return c;
}

// The least x and the least y of the points of a and b.
static struct pg_pt least_xy(const struct pg_set *a, const struct pg_set *b)
{
	struct pg_pt o = { 0, 0 };
	int first = 1;

	for (int z = 0; z < 2; z++) {
		const struct pg_set *s = z ? b : a;

		for (size_t i = 0; i < s->n; i++) {
			for (size_t k = 0; k < s->r[i].n; k++) {
				struct pg_pt q = s->r[i].p[k];

				o.x = first || q.x < o.x ? q.x : o.x;
				o.y = first || q.y < o.y ? q.y : o.y;
				first = 0;
			}
		}
	}
	return o;
}

// A hash of the points of the rings of s less o, ring by ring, onto h.
static uint64_t set_hash(uint64_t h, const struct pg_set *s, struct pg_pt o)
{
	h = (h ^ s->n) * 0x100000001b3u;
	for (size_t i = 0; i < s->n; i++) {
		h = (h ^ s->r[i].n) * 0x100000001b3u;
		for (size_t k = 0; k < s->r[i].n; k++) {
			h = (h ^ pt_hash(sub(s->r[i].p[k], o))) *
			    0x100000001b3u;
		}
	}
	return h;
}

// Whether the rings of s less o have the points of those of t, in order.
static int same_rings(const struct pg_set *s, struct pg_pt o,
		      const struct pg_set *t)
{
	if (s->n != t->n) {
		return 0;
	}
	for (size_t i = 0; i < s->n; i++) {
		if (s->r[i].n != t->r[i].n) {
			return 0;
		}
		for (size_t k = 0; k < s->r[i].n; k++) {
			if (!pt_eq(sub(s->r[i].p[k], o), t->r[i].p[k])) {
				return 0;
			}
		}
	}
	return 1;
}

// An operation done, its sets and what it gave, moved to put the least
// x and the least y of the points of the sets at nought.
struct done {
	uint64_t h;
	int op;
	struct pg_set a, b, s;
};

// The operations done so far, up to MEMO_POINTS points in all, found by
// a table of open addressing on their hash.  The result of an operation
// is a function of the points of its rings alone (take reads nothing
// else), and moves with them (nothing in it reckons from nought: the
// crossings are rounded by rounded), so one done again, or the same
// moved, gives what it gave before, moved alike: the runs of stadiums
// round the pads of a footprint placed many times, say.
#define MEMO_POINTS 4000000
static struct {
	struct done *d;
	size_t n, size, points;
	size_t *slot;
} memo;

static const struct done *memo_find(uint64_t h, const struct pg_set *a,
				    const struct pg_set *b, int op,
				    struct pg_pt o)
{
	if (!memo.size) {
		return NULL;
	}
	for (size_t k = h & (memo.size - 1); memo.slot[k] != (size_t)-1;
	     k = (k + 1) & (memo.size - 1)) {
		const struct done *d = &memo.d[memo.slot[k]];

		if (d->h == h && d->op == op && same_rings(a, o, &d->a) &&
		    same_rings(b, o, &d->b)) {
			return d;
		}
	}
	return NULL;
}

static size_t set_points(const struct pg_set *s)
{
	size_t n = 0;

	for (size_t i = 0; i < s->n; i++) {
		n += s->r[i].n;
	}
	return n;
}

static void memo_keep(uint64_t h, const struct pg_set *a,
		      const struct pg_set *b, int op, const struct pg_set *s,
		      struct pg_pt o)
{
	size_t points = set_points(a) + set_points(b) + set_points(s);
	const struct pg_pt back = { -o.x, -o.y };

	if (memo.points + points > MEMO_POINTS) {
		return;
	}
	if (2 * (memo.n + 1) > memo.size) {
		size_t size = memo.size ? 2 * memo.size : 256;

		free(memo.slot);
		memo.slot = xmalloc(size * sizeof *memo.slot);
		for (size_t k = 0; k < size; k++) {
			memo.slot[k] = (size_t)-1;
		}
		memo.size = size;
		memo.d = xrealloc(memo.d, size * sizeof *memo.d);
		for (size_t i = 0; i < memo.n; i++) {
			size_t k = memo.d[i].h & (size - 1);

			while (memo.slot[k] != (size_t)-1) {
				k = (k + 1) & (size - 1);
			}
			memo.slot[k] = i;
		}
	}
	memo.d[memo.n] = (struct done){ h, op, copied(a, back), copied(b, back),
					copied(s, back) };
	{
		size_t k = h & (memo.size - 1);

		while (memo.slot[k] != (size_t)-1) {
			k = (k + 1) & (memo.size - 1);
		}
		memo.slot[k] = memo.n++;
	}
	memo.points += points;
}

struct pg_set pg_op(const struct pg_set *a, const struct pg_set *b, int op)
{
	struct edges es = { NULL, 0, 0 };
	struct pg_set s = { NULL, 0, 0 };
	struct arrow *ar = NULL;
	size_t n = 0;
	int plain = 0;
	struct pg_pt o = least_xy(a, b);
	uint64_t h = set_hash(
		set_hash(0xcbf29ce484222325u ^ (uint64_t)op, a, o), b, o);
	const struct done *d = memo_find(h, a, b, op, o);

	if (d) {
		return copied(&d->s, o);
	}
	take(&es, a, 0);
	take(&es, b, 1);
	plain = cut_all(&es);
	join_same(&es);
	ar = bounds(&es, op, plain, &n);
	link(&s, ar, n);
	free(ar);
	free(es.e);
	pieces(&s);
	memo_keep(h, a, b, op, &s, o);
	return s;
}

static struct pg_pt doubled(double x, double y)
{
	struct pg_pt m = { (int64_t)llround(2 * x / PG_UNIT),
			   (int64_t)llround(2 * y / PG_UNIT) };

	return m;
}

long pg_piece_at(const struct pg_set *s, double x, double y)
{
	struct pg_pt m = doubled(x, y);
	size_t i = 0;

	while (i < s->n) {
		size_t j = i + 1;
		int in = ring_holds(&s->r[i], m);

		for (; j < s->n && s->r[j].hole; j++) {
			in = in && !ring_holds(&s->r[j], m);
		}
		if (in) {
			return (long)s->r[i].piece;
		}
		i = j;
	}
	return -1;
}

int pg_in_ring(const struct pg_ring *r, double x, double y)
{
	return ring_holds(r, doubled(x, y));
}

double *pg_ring_xy(const struct pg_ring *r)
{
	double *xy = xmalloc((2 * (r->n + 1)) * sizeof *xy);

	for (size_t i = 0; i <= r->n; i++) {
		xy[2 * i] = (double)r->p[i % r->n].x * PG_UNIT;
		xy[(2 * i) + 1] = (double)r->p[i % r->n].y * PG_UNIT;
	}
	return xy;
}
