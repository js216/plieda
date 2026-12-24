// SPDX-License-Identifier: GPL-3.0-only
// pgcmp.c -- pg_op checked against the exact sets, and two runs compared
// Copyright (c) 2026 Stanford Research Systems, Inc.

// pgcmp [-s SEED] [-n COUNT] [-c CASE] [-o FILE]
//	makes COUNT random cases (default 300) from SEED (default 1): two
//	sets each of disks, stadiums, boxes or polygons, overlapping,
//	touching, along each other or nearly in line, degenerate (corners
//	twice, spikes, all in a line), or of what an operation gave
//	before; and of each the union, the difference and the common part
//	by pg_op.  Each result is checked: clean (no two of its edges
//	cross or meet but at their ends, each piece an outline,
//	counterclockwise, then its holes, clockwise, inside it); each
//	point of its boundary within TOL of an edge of the two sets; and
//	each point of the exact boundary within TOL of its boundary, but
//	where only a part of the one or the other narrower than TOL lies
//	between.  Prints each failure, a line each, "case N (kind K) OP:
//	what", then the most distance seen, in units (and with the slivers
//	between); with -o writes each result into FILE; with -c writes the
//	two sets of case CASE and its results on stdout, as -o does.
// pgcmp -r FILE [-t] [-o FILE]
//	the same of the cases of FILE, each two sets as -o writes them, the
//	operation that of the first, but that a case of more than 20000
//	edges is only checked clean; with -t tells the processor time of
//	each instead, "case N OP: E edges, R rings, T s".
// pgcmp -d A B
//	reads two files that -o wrote, from the same cases, and tells each
//	result whose boundaries lie more than TOL apart, or whose pieces
//	differ in number, rings narrower than TOL (twice their area over
//	their length) left out, then the most distance seen.
//
// TOL is 10 units (1 um).  Exit status 1 on a failure, 2 on a fault.

#include "pgon.h"
#include "util.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define TOL 10.0 // Units.
#define FAR 1000.0 // How far a point is looked from, in units.
#define CELL_MIN 16.0 // The least side of a cell of the grids, in units.
#define OFF 0.3 // How far off an edge its sides are tried, in units.
#define NEAR_MAX 20000 // The most edges of a case of -r checked for TOL.

static const char *const op_name[] = { "union", "diff", "common" };
static int failed;
static int kind; // Of the case: as shapes takes it, 6 of results.
static double most; // The most distance seen.
static double most_any; // Of the exact boundary, slivers between too.

static uint64_t rng = 1;

static uint64_t next(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	return rng;
}

// A number from lo up to hi.
static double uniform(double lo, double hi)
{
	return lo + ((hi - lo) * (double)(next() >> 11) / 9007199254740992.0);
}

static int dice(int n)
{
	return (int)(next() % (uint64_t)n);
}

// A segment, in units.
struct seg {
	double ax, ay, bx, by;
};

// The segments of the rings of a set.
static struct seg *segs_of(const struct pg_set *s, size_t *n)
{
	struct seg *g = NULL;
	size_t cap = 0;

	*n = 0;
	for (size_t i = 0; i < s->n; i++) {
		const struct pg_ring *r = &s->r[i];

		for (size_t k = 0; k < r->n; k++) {
			struct pg_pt a = r->p[k];
			struct pg_pt b = r->p[(k + 1) % r->n];
			struct seg e = { (double)a.x, (double)a.y, (double)b.x,
					 (double)b.y };

			PUSH(g, *n, cap, e);
		}
	}
	return g;
}

// The segments in a grid of cells, about one for each, those of cell c
// from at[c] to at[c + 1] in id, each in every cell its stretch passes.
struct grid {
	double x0, y0, side;
	size_t w, h;
	size_t *at, *id;
	const struct seg *g;
	size_t n;
};

static size_t cell_x(const struct grid *gr, double x)
{
	double c = floor((x - gr->x0) / gr->side);

	return c < 0 ? 0 : c >= (double)gr->w ? gr->w - 1 : (size_t)c;
}

static size_t cell_y(const struct grid *gr, double y)
{
	double c = floor((y - gr->y0) / gr->side);

	return c < 0 ? 0 : c >= (double)gr->h ? gr->h - 1 : (size_t)c;
}

// Calls back each cell segment i passes: into at (count) or id (fill).
static void cells_of(struct grid *gr, size_t i, size_t *fill)
{
	const struct seg *e = &gr->g[i];
	double lx = fmin(e->ax, e->bx);
	double hx = fmax(e->ax, e->bx);
	size_t c0 = cell_x(gr, lx);
	size_t c1 = cell_x(gr, hx);

	for (size_t cx = c0; cx <= c1; cx++) {
		double x0 = fmax(lx, gr->x0 + ((double)cx * gr->side));
		double x1 = fmin(hx, gr->x0 + ((double)(cx + 1) * gr->side));
		double y0 = fmin(e->ay, e->by);
		double y1 = fmax(e->ay, e->by);

		if (hx > lx) {
			double k = (e->by - e->ay) / (e->bx - e->ax);
			double ya = e->ay + (k * (x0 - e->ax));
			double yb = e->ay + (k * (x1 - e->ax));

			y0 = fmin(ya, yb) - 1;
			y1 = fmax(ya, yb) + 1;
		}
		for (size_t cy = cell_y(gr, y0), r1 = cell_y(gr, y1); cy <= r1;
		     cy++) {
			size_t c = (cx * gr->h) + cy;

			if (fill) {
				gr->id[gr->at[c] + fill[c]++] = i;
			} else {
				gr->at[c + 1]++;
			}
		}
	}
}

static struct grid grid_of(const struct seg *g, size_t n)
{
	struct grid gr = { 0, 0, CELL_MIN, 1, 1, NULL, NULL, g, n };
	double x1 = 0;
	double y1 = 0;
	size_t *fill = NULL;

	for (size_t i = 0; i < n; i++) {
		double lx = fmin(g[i].ax, g[i].bx);
		double ly = fmin(g[i].ay, g[i].by);
		double hx = fmax(g[i].ax, g[i].bx);
		double hy = fmax(g[i].ay, g[i].by);

		gr.x0 = i == 0 || lx < gr.x0 ? lx : gr.x0;
		gr.y0 = i == 0 || ly < gr.y0 ? ly : gr.y0;
		x1 = i == 0 || hx > x1 ? hx : x1;
		y1 = i == 0 || hy > y1 ? hy : y1;
	}
	// About a cell for each segment.
	gr.side = fmax(CELL_MIN, sqrt((x1 - gr.x0 + 1) * (y1 - gr.y0 + 1) /
				      (double)(n + 1)));
	gr.w = (size_t)((x1 - gr.x0) / gr.side) + 1;
	gr.h = (size_t)((y1 - gr.y0) / gr.side) + 1;
	gr.at = xcalloc((gr.w * gr.h) + 1, sizeof *gr.at);
	for (size_t i = 0; i < n; i++) {
		cells_of(&gr, i, NULL);
	}
	for (size_t c = 0; c < gr.w * gr.h; c++) {
		gr.at[c + 1] += gr.at[c];
	}
	gr.id = xmalloc((gr.at[gr.w * gr.h] + 1) * sizeof *gr.id);
	fill = xcalloc((gr.w * gr.h) + 1, sizeof *fill);
	for (size_t i = 0; i < n; i++) {
		cells_of(&gr, i, fill);
	}
	free(fill);
	return gr;
}

static void grid_free(struct grid *gr)
{
	free(gr->at);
	free(gr->id);
}

// The point of segment e nearest (x, y), into q; returns its distance.
static double nearest_on(const struct seg *e, double x, double y, double q[2])
{
	double dx = e->bx - e->ax;
	double dy = e->by - e->ay;
	double len = (dx * dx) + (dy * dy);
	double t = len > 0 ? (((x - e->ax) * dx) + ((y - e->ay) * dy)) / len :
			     0;

	t = t < 0 ? 0 : t > 1 ? 1 : t;
	q[0] = e->ax + (t * dx);
	q[1] = e->ay + (t * dy);
	return hypot(x - q[0], y - q[1]);
}

// The distance from (x, y) to the nearest segment of gr, or reach if
// none is nearer.
static double dist_to(const struct grid *gr, double x, double y, double reach)
{
	double d = reach;

	for (size_t cx = cell_x(gr, x - reach), c1 = cell_x(gr, x + reach);
	     cx <= c1; cx++) {
		for (size_t cy = cell_y(gr, y - reach),
			    r1 = cell_y(gr, y + reach);
		     cy <= r1; cy++) {
			size_t c = (cx * gr->h) + cy;

			for (size_t k = gr->at[c]; k < gr->at[c + 1]; k++) {
				double q[2];
				double e =
					nearest_on(&gr->g[gr->id[k]], x, y, q);

				d = e < d ? e : d;
			}
		}
	}
	return d;
}

// The edges of a set in strips across y, for winding numbers, those of
// each strip the one reaching farthest right first.
struct strips {
	double y0, tall;
	size_t n;
	size_t *at, *id;
	struct seg *g;
	size_t ng;
};

static size_t strip(const struct strips *st, double y)
{
	double c = floor((y - st->y0) / st->tall);

	return c < 0 ? 0 : c >= (double)st->n ? st->n - 1 : (size_t)c;
}

static const struct seg *sort_segs;

// Of two segments by index, the one reaching farther right first.
static int by_right(const void *p, const void *q)
{
	const struct seg *a = &sort_segs[*(const size_t *)p];
	const struct seg *b = &sort_segs[*(const size_t *)q];
	double u = fmax(a->ax, a->bx);
	double v = fmax(b->ax, b->bx);

	return (u < v) - (u > v);
}

static struct strips strips_of(const struct pg_set *s)
{
	struct strips st = { 0, 1, 1, NULL, NULL, NULL, 0 };
	double y1 = 0;
	size_t *fill = NULL;

	st.g = segs_of(s, &st.ng);
	for (size_t i = 0; i < st.ng; i++) {
		double lo = fmin(st.g[i].ay, st.g[i].by);
		double hi = fmax(st.g[i].ay, st.g[i].by);

		st.y0 = i == 0 || lo < st.y0 ? lo : st.y0;
		y1 = i == 0 || hi > y1 ? hi : y1;
	}
	st.n = st.ng + 1;
	st.tall = ((y1 - st.y0) / (double)st.n) + 1;
	st.at = xcalloc(st.n + 1, sizeof *st.at);
	for (int pass = 0; pass < 2; pass++) {
		for (size_t i = 0; i < st.ng; i++) {
			size_t a = strip(&st, fmin(st.g[i].ay, st.g[i].by));
			size_t b = strip(&st, fmax(st.g[i].ay, st.g[i].by));

			for (size_t k = a; k <= b; k++) {
				if (pass) {
					st.id[st.at[k] + fill[k]++] = i;
				} else {
					st.at[k + 1]++;
				}
			}
		}
		if (!pass) {
			for (size_t k = 0; k < st.n; k++) {
				st.at[k + 1] += st.at[k];
			}
			st.id = xmalloc((st.at[st.n] + 1) * sizeof *st.id);
			fill = xcalloc(st.n + 1, sizeof *fill);
		}
	}
	free(fill);
	sort_segs = st.g;
	for (size_t k = 0; k < st.n; k++) {
		qsort(&st.id[st.at[k]], st.at[k + 1] - st.at[k], sizeof *st.id,
		      by_right);
	}
	return st;
}

static void strips_free(struct strips *st)
{
	free(st->at);
	free(st->id);
	free(st->g);
}

// How often the rings of st wind round (x, y).
static int wind(const struct strips *st, double x, double y)
{
	int w = 0;

	if (!st->ng) {
		return 0;
	}
	for (size_t k = st->at[strip(st, y)]; k < st->at[strip(st, y) + 1];
	     k++) {
		const struct seg *e = &st->g[st->id[k]];

		// The rest lie left of (x, y): the ray right meets none.
		if (fmax(e->ax, e->bx) < x) {
			break;
		}
		if ((e->ay > y) != (e->by > y)) {
			long double c = ((long double)(e->bx - e->ax) *
					 (long double)(y - e->ay)) -
					((long double)(e->by - e->ay) *
					 (long double)(x - e->ax));

			if (e->by > e->ay && c > 0) {
				w++;
			} else if (e->by < e->ay && c < 0) {
				w--;
			}
		}
	}
	return w;
}

// The exact result of op on a and b at (x, y): whether inside.
static int exact(const struct strips *a, const struct strips *b, int op,
		 double x, double y)
{
	int u = wind(a, x, y) != 0;
	int v = wind(b, x, y) != 0;

	return op == PG_UNION ? u || v : op == PG_DIFF ? u && !v : u && v;
}

// Whether the exact result differs on the two sides of segment e at
// its point q.
static int flips(const struct strips *a, const struct strips *b, int op,
		 const struct seg *e, const double q[2])
{
	double dx = e->bx - e->ax;
	double dy = e->by - e->ay;
	double len = hypot(dx, dy);
	double nx = -dy / len * OFF;
	double ny = dx / len * OFF;

	if (len == 0) {
		return 0;
	}
	return exact(a, b, op, q[0] + nx, q[1] + ny) !=
	       exact(a, b, op, q[0] - nx, q[1] - ny);
}

static void fail_at(int c, int op, const char *what, double d, double x,
		    double y)
{
	printf("case %d (kind %d) %s: %s %.1f, at %.0f %.0f\n", c, kind,
	       op_name[op], what, d, x, y);
	failed = 1;
}

static void fail(int c, int op, const char *what, double d)
{
	printf("case %d (kind %d) %s: %s %.1f\n", c, kind, op_name[op], what,
	       d);
	failed = 1;
}

static int orient(struct pg_pt a, struct pg_pt b, struct pg_pt p)
{
	int64_t d = ((b.x - a.x) * (p.y - a.y)) - ((b.y - a.y) * (p.x - a.x));

	return (d > 0) - (d < 0);
}

static int pt_eq(struct pg_pt p, struct pg_pt q)
{
	return p.x == q.x && p.y == q.y;
}

// Whether p, on the line of segment a b, lies inside it.
static int between(struct pg_pt a, struct pg_pt b, struct pg_pt p)
{
	int64_t lx = a.x < b.x ? a.x : b.x;
	int64_t hx = a.x < b.x ? b.x : a.x;
	int64_t ly = a.y < b.y ? a.y : b.y;
	int64_t hy = a.y < b.y ? b.y : a.y;

	return !pt_eq(p, a) && !pt_eq(p, b) && p.x >= lx && p.x <= hx &&
	       p.y >= ly && p.y <= hy;
}

// Whether two edges cross or meet but at their ends.
static int bad_pair(struct pg_pt a, struct pg_pt b, struct pg_pt c,
		    struct pg_pt d)
{
	int o1 = orient(a, b, c);
	int o2 = orient(a, b, d);
	int o3 = orient(c, d, a);
	int o4 = orient(c, d, b);

	if (o1 * o2 < 0 && o3 * o4 < 0) {
		return 1;
	}
	return (o1 == 0 && between(a, b, c)) || (o2 == 0 && between(a, b, d)) ||
	       (o3 == 0 && between(c, d, a)) || (o4 == 0 && between(c, d, b));
}

static long double area(const struct pg_ring *r)
{
	long double s = 0;

	for (size_t k = 0; k < r->n; k++) {
		struct pg_pt a = r->p[k];
		struct pg_pt b = r->p[(k + 1) % r->n];

		s += ((long double)a.x * (long double)b.y) -
		     ((long double)b.x * (long double)a.y);
	}
	return s / 2;
}

// Whether hole h lies inside outline o: the middle of its first edge,
// which in a clean set lies on no edge of o, inside o (even-odd), in
// units doubled, exactly.
static int hole_in(const struct pg_ring *o, const struct pg_ring *h)
{
	struct pg_pt m = { h->p[0].x + h->p[1].x, h->p[0].y + h->p[1].y };
	int in = 0;

	for (size_t k = 0; k < o->n; k++) {
		struct pg_pt a = { 2 * o->p[k].x, 2 * o->p[k].y };
		struct pg_pt b = { 2 * o->p[(k + 1) % o->n].x,
				   2 * o->p[(k + 1) % o->n].y };

		if ((a.y > m.y) != (b.y > m.y)) {
			int64_t c = ((b.x - a.x) * (m.y - a.y)) -
				    ((b.y - a.y) * (m.x - a.x));

			if ((b.y > a.y) == (c > 0)) {
				in = !in;
			}
		}
	}
	return in;
}

// Checks that s is clean.
static void check_clean(const struct pg_set *s, int c, int op)
{
	size_t n = 0;
	struct seg *g = segs_of(s, &n);
	struct pg_pt *from = xmalloc((n + 1) * sizeof *from);
	struct pg_pt *to = xmalloc((n + 1) * sizeof *to);
	struct grid gr = grid_of(g, n);
	size_t k = 0;
	size_t piece = 0;

	for (size_t i = 0; i < s->n; i++) {
		const struct pg_ring *r = &s->r[i];
		int first = i == 0 || r->piece != s->r[i - 1].piece;

		if (r->n < 3) {
			fail(c, op, "ring of under 3 points", (double)r->n);
		}
		if (first && (r->hole || area(r) <= 0)) {
			fail(c, op, "piece not first an outline", (double)i);
		}
		if (!first && (!r->hole || area(r) >= 0)) {
			fail(c, op, "hole not clockwise", (double)i);
		}
		if (!first && !hole_in(&s->r[piece], r)) {
			fail(c, op, "hole outside its outline", (double)i);
		}
		if (first) {
			piece = i;
		}
		for (size_t j = 0; j < r->n; j++) {
			from[k] = r->p[j];
			to[k++] = r->p[(j + 1) % r->n];
		}
	}
	for (size_t ce = 0; ce < gr.w * gr.h; ce++) {
		for (size_t p = gr.at[ce]; p < gr.at[ce + 1]; p++) {
			for (size_t q = p + 1; q < gr.at[ce + 1]; q++) {
				size_t i = gr.id[p];
				size_t j = gr.id[q];

				if (bad_pair(from[i], to[i], from[j], to[j])) {
					fail(c, op, "edges cross at",
					     (double)from[i].x);
					goto done;
				}
			}
		}
	}
done:
	grid_free(&gr);
	free(g);
	free(from);
	free(to);
}

static void seen(double d)
{
	most = d > most ? d : most;
}

// Whether the exact result and s differ at a point farther than deep
// from every edge of a and b, on the line from q by (nx, ny), a unit
// long, up to 3 TOL each way: a part of the exact result, or of s, wider
// than 2 deep that the other lacks.
static int differs(const struct strips *a, const struct strips *b,
		   const struct strips *s, int op, const struct grid *edges,
		   const double q[2], double nx, double ny, double deep)
{
	for (double t = -3 * TOL; t <= 3 * TOL; t += 1) {
		double x = q[0] + (t * nx);
		double y = q[1] + (t * ny);

		if (exact(a, b, op, x, y) != (wind(s, x, y) != 0) &&
		    dist_to(edges, x, y, deep) >= deep) {
			return 1;
		}
	}
	return 0;
}

// Checks the boundary of s against the exact one of op on a and b: each
// point of the boundary of s within TOL of an edge of a or b; each of
// the exact boundary within TOL of that of s, but where only a part of
// the result under TOL wide, of s or of the exact one, lies between
// (the most distance seen leaves out those).
static void check_near(const struct pg_set *a, const struct pg_set *b,
		       const struct pg_set *s, int c, int op)
{
	struct strips sa = strips_of(a);
	struct strips sb = strips_of(b);
	struct strips ss = strips_of(s);
	size_t nr = 0;
	size_t ni = 0;
	struct seg *rg = segs_of(s, &nr);
	struct seg *ig = NULL;
	struct grid rgr;
	struct grid igr;
	double worst = 0;
	double wx = 0;
	double wy = 0;
	size_t cap = 0;

	for (size_t i = 0; i < sa.ng; i++) {
		PUSH(ig, ni, cap, sa.g[i]);
	}
	for (size_t i = 0; i < sb.ng; i++) {
		PUSH(ig, ni, cap, sb.g[i]);
	}
	rgr = grid_of(rg, nr);
	igr = grid_of(ig, ni);
	for (size_t i = 0; i < ni; i++) {
		const struct seg *e = &ig[i];
		double len = hypot(e->bx - e->ax, e->by - e->ay);
		size_t m = (size_t)ceil(len);

		for (size_t k = 0; k < m; k++) {
			double t = ((double)k + 0.5) / (double)m;
			double q[2] = { e->ax + (t * (e->bx - e->ax)),
					e->ay + (t * (e->by - e->ay)) };
			double d = nr ? dist_to(&rgr, q[0], q[1], 2) : FAR;

			if (d <= 1 || !flips(&sa, &sb, op, e, q)) {
				continue;
			}
			d = nr ? dist_to(&rgr, q[0], q[1], FAR) : FAR;
			most_any = d > most_any ? d : most_any;
			// A sliver narrower than d less a unit or two lies
			// between, or the boundary of s is that far off.
			if (d > worst &&
			    (d <= 2 || differs(&sa, &sb, &ss, op, &igr, q,
					       -(e->by - e->ay) / len,
					       (e->bx - e->ax) / len,
					       fmin(TOL / 2, (d / 2) - 1)))) {
				worst = d;
				wx = q[0];
				wy = q[1];
			}
		}
	}
	if (worst > TOL) {
		fail_at(c, op, "exact boundary far from the result's", worst,
			wx, wy);
	}
	seen(worst);
	worst = 0;
	for (size_t i = 0; i < nr; i++) {
		const struct seg *e = &rg[i];
		size_t m = (size_t)ceil(hypot(e->bx - e->ax, e->by - e->ay));

		for (size_t k = 0; k <= m; k++) {
			double t = m ? (double)k / (double)m : 0;
			double x = e->ax + (t * (e->bx - e->ax));
			double y = e->ay + (t * (e->by - e->ay));
			double d = dist_to(&igr, x, y, 2);

			if (d >= 2) {
				d = dist_to(&igr, x, y, FAR);
			}
			if (d > worst) {
				worst = d;
				wx = x;
				wy = y;
			}
		}
	}
	if (worst > TOL) {
		fail_at(c, op, "result boundary far from the edges", worst, wx,
			wy);
	}
	seen(worst);
	grid_free(&rgr);
	grid_free(&igr);
	free(rg);
	free(ig);
	strips_free(&sa);
	strips_free(&sb);
	strips_free(&ss);
}

// x on a grid of 0.05 mm, below it.
static double on_grid(double x)
{
	return floor(x / 0.05) * 0.05;
}

// A random set of kind k into s, of about n shapes about (x, y) mm.
static void shapes(struct pg_set *s, int k, int n, double x, double y)
{
	for (int i = 0; i < n; i++) {
		double cx = x + uniform(0, 1);
		double cy = y + uniform(0, 1);

		switch (k) {
		case 0: { // Disks, some on one center or touching.
			double r = uniform(0.02, 0.4);

			pg_disk(s, cx, cy, r);
			if (dice(4) == 0) {
				pg_disk(s, cx, cy, r * uniform(0.3, 1));
			}
			if (dice(4) == 0) {
				double a = uniform(0, 6.28);
				double r2 = uniform(0.02, 0.3);

				pg_disk(s, cx + ((r + r2) * cos(a)),
					cy + ((r + r2) * sin(a)), r2);
			}
			break;
		}
		case 1: { // Stadiums in chains, often square or diagonal.
			double xy[4] = { cx, cy, 0, 0 };
			double w = uniform(0.01, 0.1);

			for (int j = 0; j < 4; j++) {
				int way = dice(3);
				double l = uniform(0.05, 0.4);

				xy[2] = xy[0] + (way == 1 ? 0 : l);
				xy[3] = xy[1] + (way == 0 ? 0 : l);
				pg_stadium(s, xy, w);
				xy[0] = xy[2];
				xy[1] = xy[3];
			}
			break;
		}
		case 2: { // Boxes on a coarse grid: sharing edges, corners.
			double g = 0.05;
			double x0 = floor(cx / g) * g;
			double y0 = floor(cy / g) * g;
			double x1 = x0 + (g * (1 + dice(6)));
			double y1 = y0 + (g * (1 + dice(6)));
			const double xy[8] = { x0, y0, x1, y0, x1, y1, x0, y1 };

			pg_poly(s, xy, 4);
			break;
		}
		case 3: { // Polygons, maybe crossing themselves.
			double xy[24];
			int m = 3 + dice(10);
			double g = dice(2) ? 0.05 : 1e-4;

			for (int j = 0; j < m; j++) {
				xy[2 * j] =
					floor((cx + uniform(-0.4, 0.4)) / g) *
					g;
				xy[(2 * j) + 1] =
					floor((cy + uniform(-0.4, 0.4)) / g) *
					g;
			}
			pg_poly(s, xy, (size_t)m);
			break;
		}
		case 4: { // Slivers: a corner a unit or so off the line.
			double l = uniform(0.1, 1);
			double a = uniform(0, 6.28);
			double off = (1 + dice(3)) * 1e-4;
			double t = uniform(0.2, 0.8);
			const double xy[6] = {
				cx,
				cy,
				cx + (l * cos(a)),
				cy + (l * sin(a)),
				cx + (t * l * cos(a)) - (off * sin(a)),
				cy + (t * l * sin(a)) + (off * cos(a))
			};

			pg_poly(s, xy, 3);
			break;
		}
		case 7: { // Degenerate: corners again, spikes, in a line.
			double xy[16];
			int m = 2 + dice(7);

			for (int j = 0; j < m; j++) {
				if (j && dice(3) == 0) {
					xy[2 * j] = xy[(2 * j) - 2];
					xy[(2 * j) + 1] = xy[(2 * j) - 1];
					continue;
				}
				xy[2 * j] = on_grid(cx + uniform(-0.3, 0.3));
				xy[(2 * j) + 1] =
					dice(4) == 0 ?
						cy :
						on_grid(cy +
							uniform(-0.3, 0.3));
			}
			if (dice(3) == 0 && m >= 3) {
				// A spike: back the way it came.
				xy[(2 * m) - 2] = xy[(2 * m) - 6];
				xy[(2 * m) - 1] = xy[(2 * m) - 5];
			}
			pg_poly(s, xy, (size_t)m);
			if (dice(3) == 0) {
				pg_poly(s, xy, (size_t)m);
			}
			break;
		}
		default: { // Boxes grown round, and turned.
			const double c[4] = { cx, cy, cx + uniform(0, 0.3),
					      cy + uniform(0, 0.3) };
			double r = uniform(0.005, 0.1);

			if (dice(2)) {
				pg_box(s, c, r);
			} else {
				pg_box_diag(s, c, r);
			}
			break;
		}
		}
	}
}

static void write_set(FILE *f, const struct pg_set *s, int c, int op)
{
	fprintf(f, "case %d %d %zu %zu\n", c, op, s->n, s->npiece);
	for (size_t i = 0; i < s->n; i++) {
		fprintf(f, "%zu", s->r[i].n);
		for (size_t k = 0; k < s->r[i].n; k++) {
			fprintf(f, " %lld %lld", (long long)s->r[i].p[k].x,
				(long long)s->r[i].p[k].y);
		}
		fputc('\n', f);
	}
}

static int read_set(FILE *f, struct pg_set *s, int *c, int *op)
{
	size_t n = 0;

	memset(s, 0, sizeof *s);
	if (fscanf(f, " case %d %d %zu %zu", c, op, &n, &s->npiece) != 4) {
		return 0;
	}
	s->r = xcalloc(n + 1, sizeof *s->r);
	for (size_t i = 0; i < n; i++) {
		struct pg_ring *r = &s->r[i];

		if (fscanf(f, "%zu", &r->n) != 1 || r->n > 100000000) {
			die("pgcmp: bad file");
		}
		r->p = xmalloc((r->n + 1) * sizeof *r->p);
		for (size_t k = 0; k < r->n; k++) {
			long long x = 0;
			long long y = 0;

			if (fscanf(f, "%lld %lld", &x, &y) != 2) {
				die("pgcmp: bad file");
			}
			r->p[k].x = x;
			r->p[k].y = y;
			r->box[0] = k == 0 || x < r->box[0] ? x : r->box[0];
			r->box[1] = k == 0 || y < r->box[1] ? y : r->box[1];
			r->box[2] = k == 0 || x > r->box[2] ? x : r->box[2];
			r->box[3] = k == 0 || y > r->box[3] ? y : r->box[3];
		}
		s->n++;
	}
	return 1;
}

// The most distance of a point of the boundary of s from that of t.
static double one_way(const struct pg_set *s, const struct pg_set *t)
{
	size_t ns = 0;
	size_t nt = 0;
	struct seg *gs = segs_of(s, &ns);
	struct seg *gt = segs_of(t, &nt);
	struct grid gr = grid_of(gt, nt);
	double worst = 0;

	for (size_t i = 0; i < ns; i++) {
		const struct seg *e = &gs[i];
		size_t m = (size_t)ceil(hypot(e->bx - e->ax, e->by - e->ay));

		for (size_t k = 0; k <= m; k++) {
			double u = m ? (double)k / (double)m : 0;
			double px = e->ax + (u * (e->bx - e->ax));
			double py = e->ay + (u * (e->by - e->ay));
			double d = nt ? dist_to(&gr, px, py, 2) : FAR;

			if (d >= 2 && nt) {
				d = dist_to(&gr, px, py, FAR);
			}

			worst = d > worst ? d : worst;
		}
	}
	grid_free(&gr);
	free(gs);
	free(gt);
	return worst;
}

// Drops the rings of s narrower than TOL, by twice their area over
// their length, and counts the outlines left as its pieces.
static void thick(struct pg_set *s)
{
	size_t m = 0;

	s->npiece = 0;
	for (size_t i = 0; i < s->n; i++) {
		struct pg_ring *r = &s->r[i];
		long double len = 0;
		long double a = area(r);

		for (size_t k = 0; k < r->n; k++) {
			struct pg_pt p = r->p[k];
			struct pg_pt q = r->p[(k + 1) % r->n];

			len += hypotl((long double)(q.x - p.x),
				      (long double)(q.y - p.y));
		}
		if (2 * fabsl(a) < TOL * len) {
			free(r->p);
			continue;
		}
		s->npiece += a > 0;
		s->r[m++] = *r;
	}
	s->n = m;
}

static int compare(const char *pa, const char *pb)
{
	FILE *fa = fopen(pa, "r");
	FILE *fb = fopen(pb, "r");
	struct pg_set a;
	struct pg_set b;
	int ca = 0;
	int cb = 0;
	int oa = 0;
	int ob = 0;

	if (!fa || !fb) {
		die("pgcmp: cannot read %s", fa ? pb : pa);
	}
	while (read_set(fa, &a, &ca, &oa)) {
		double d = 0;

		if (!read_set(fb, &b, &cb, &ob) || ca != cb || oa != ob) {
			die("pgcmp: %s and %s are not of the same cases", pa,
			    pb);
		}
		d = fmax(one_way(&a, &b), one_way(&b, &a));
		most_any = d > most_any ? d : most_any;
		thick(&a);
		thick(&b);
		d = fmax(one_way(&a, &b), one_way(&b, &a));
		seen(d);
		if (d > TOL) {
			fail(ca, oa, "boundaries apart by", d);
		}
		if (a.npiece != b.npiece) {
			printf("case %d %s: pieces %zu and %zu\n", ca,
			       op_name[oa], a.npiece, b.npiece);
			failed = 1;
		}
		pg_free(&a);
		pg_free(&b);
	}
	fclose(fa);
	fclose(fb);
	printf("most distance %.2f units (%.2f with slivers)\n", most,
	       most_any);
	return failed;
}

// The cases of file path, each two sets as -o writes them, the first
// with the operation: each done and checked, into out if not NULL; with
// timed, the processor time of each told instead of checking it.
static void run_file(const char *path, FILE *out, int timed)
{
	FILE *f = fopen(path, "r");
	struct pg_set a;
	struct pg_set b;
	int c = 0;
	int op = 0;
	int cb = 0;
	int ob = 0;

	if (!f) {
		die("pgcmp: cannot read %s", path);
	}
	while (read_set(f, &a, &c, &op)) {
		clock_t t0 = clock();
		struct pg_set s;
		size_t n = 0;

		if (!read_set(f, &b, &cb, &ob) || op < PG_UNION ||
		    op > PG_COMMON) {
			die("pgcmp: %s: a case without its second set", path);
		}
		kind = -1;
		s = pg_op(&a, &b, op);
		for (size_t i = 0; i < a.n; i++) {
			n += a.r[i].n;
		}
		for (size_t i = 0; i < b.n; i++) {
			n += b.r[i].n;
		}
		if (timed) {
			printf("case %d %s: %zu edges, %zu rings, %.3f s\n", c,
			       op_name[op], n, s.n,
			       (double)(clock() - t0) / CLOCKS_PER_SEC);
		} else {
			check_clean(&s, c, op);
			if (n <= NEAR_MAX) {
				check_near(&a, &b, &s, c, op);
			}
		}
		if (out) {
			write_set(out, &s, c, op);
		}
		pg_free(&s);
		pg_free(&a);
		pg_free(&b);
	}
	fclose(f);
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pgcmp [-s SEED] [-n COUNT] [-c CASE] [-o FILE] [-r FILE "
		"[-t]] | -d A B";
	int count = 300;
	int show = -1;
	int timed = 0;
	const char *from = NULL;
	FILE *out = NULL;

	if (argc == 4 && !strcmp(argv[1], "-d")) {
		return compare(argv[2], argv[3]);
	}
	for (int i = 1; i < argc; i++) {
		if (i + 1 < argc && !strcmp(argv[i], "-s")) {
			rng = strtoull(argv[++i], NULL, 10) * 2654435761u + 1;
		} else if (i + 1 < argc && !strcmp(argv[i], "-n")) {
			count = atoi(argv[++i]);
		} else if (i + 1 < argc && !strcmp(argv[i], "-r")) {
			from = argv[++i];
		} else if (!strcmp(argv[i], "-t")) {
			timed = 1;
		} else if (i + 1 < argc && !strcmp(argv[i], "-c")) {
			show = atoi(argv[++i]);
		} else if (i + 1 < argc && !strcmp(argv[i], "-o")) {
			out = fopen(argv[++i], "w");
			if (!out) {
				die("pgcmp: cannot write %s", argv[i]);
			}
		} else {
			die("%s", usage);
		}
	}
	if (from) {
		run_file(from, out, timed);
		count = 0;
	}
	for (int c = 0; c < count; c++) {
		struct pg_set a = { NULL, 0, 0 };
		struct pg_set b = { NULL, 0, 0 };
		int k = dice(8);
		double x = dice(4) ? 0 : uniform(-1e4, 1e4);
		double y = dice(4) ? 0 : uniform(-1e4, 1e4);

		kind = k;
		if (k == 6) {
			// Of what operations gave: clean sets.
			struct pg_set p = { NULL, 0, 0 };
			struct pg_set q = { NULL, 0, 0 };

			shapes(&p, dice(6), 2 + dice(6), x, y);
			shapes(&q, dice(6), 2 + dice(6), x, y);
			a = pg_op(&p, &q, dice(3));
			pg_free(&q);
			shapes(&q, dice(6), 2 + dice(6), x, y);
			b = pg_op(&q, &p, dice(3));
			pg_free(&p);
			pg_free(&q);
		} else {
			shapes(&a, k, 1 + dice(8), x, y);
			shapes(&b, dice(2) ? k : dice(6), 1 + dice(8), x, y);
		}
		if (c == show) {
			write_set(stdout, &a, c, 0);
			write_set(stdout, &b, c, 0);
		}
		for (int op = PG_UNION; op <= PG_COMMON; op++) {
			struct pg_set s = pg_op(&a, &b, op);

			check_clean(&s, c, op);
			check_near(&a, &b, &s, c, op);
			if (out) {
				write_set(out, &s, c, op);
			}
			if (c == show) {
				write_set(stdout, &s, c, op);
			}
			pg_free(&s);
		}
		pg_free(&a);
		pg_free(&b);
	}
	if (out && fclose(out)) {
		die("pgcmp: cannot write");
	}
	printf("most distance %.2f units (%.2f with slivers)\n", most,
	       most_any);
	return failed;
}
