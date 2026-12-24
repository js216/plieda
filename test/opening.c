// SPDX-License-Identifier: GPL-3.0-only
// opening.c -- pg_open and pg_grow against a union of fine stadiums
// Copyright (c) 2026 Stanford Research Systems, Inc.

// opening [N [SEED]]
//
// Makes N random sets (default 20) of disks, boxes, stadiums and
// polygons less some holes, and of each the opening by a disk of a
// random radius and the set grown by one, both by pg_open and pg_grow
// and by unions of stadiums whose arcs stand off them by a unit at
// most: the opening the core (the set less the stadiums along its
// edges) with the stadiums along the core's edges, within the set; the
// grown set the set with the stadiums along its edges.  Tells each set
// where the result strays more than TOL units outside its union, or
// its union inside it: for the opening, the union of a disk SLACK
// larger (where a neck of the set is just twice the radius wide, a
// little off in the radius takes much more or less), a line each,
//	set K: OP r R: result outside|inside by D units at X Y
// Exit status 1 if any is told, 0 if none.

#include "pgon.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define PI 3.14159265358979323846
#define TOL 10.0 // The most a result may stray from its union, in units.
#define REF_CHORD 1e-4 // How far a chord of a stadium stands off, mm.
#define SLACK 0.5e-3 // How much larger a disk may take as much, in mm.
#define RUN 8 // The stadiums joined first.
#define CELL 256 // A cell of the grid of edges, in units.
#define FAR 1e9 // Farther than any distance, in units.

static unsigned long long seed = 1;

// A random number in [0, 1).
static double rnd(void)
{
	seed = (seed * 6364136223846793005ULL) + 1442695040888963407ULL;
	return (double)(seed >> 11) / 9007199254740992.0;
}

static double rnd_in(double lo, double hi)
{
	return lo + ((hi - lo) * rnd());
}

// Takes into p (at *n) the arc of radius r about c from angle a0
// through a, outside it, its chords standing off it by REF_CHORD.
static void arc(double *p, size_t *n, const double c[2], double r, double a0,
		double a)
{
	double most = 2 * acos(r / (r + REF_CHORD));
	size_t k = (size_t)ceil(a / most);
	double d = 0;
	double out = 0;

	k = k < 1 ? 1 : k;
	d = a / (double)k;
	out = r / cos(d / 2);
	p[2 * *n] = c[0] + (r * cos(a0));
	p[(2 * *n) + 1] = c[1] + (r * sin(a0));
	(*n)++;
	for (size_t i = 0; i < k; i++) {
		double t = a0 + (((double)i + 0.5) * d);

		p[2 * *n] = c[0] + (out * cos(t));
		p[(2 * *n) + 1] = c[1] + (out * sin(t));
		(*n)++;
	}
	p[2 * *n] = c[0] + (r * cos(a0 + a));
	p[(2 * *n) + 1] = c[1] + (r * sin(a0 + a));
	(*n)++;
}

// Adds to s the stadium of radius r along xy (x0 y0 x1 y1), fine.
static void stadium(struct pg_set *s, const double xy[4], double r)
{
	static double p[2 * 4096];
	double t = atan2(xy[3] - xy[1], xy[2] - xy[0]);
	size_t n = 0;

	arc(p, &n, &xy[2], r, t - (PI / 2), PI);
	arc(p, &n, xy, r, t + (PI / 2), PI);
	pg_poly(s, p, n);
}

// The union of the stadiums of radius r along the edges of s: those of
// each run of RUN edges of a ring joined first, as fewer cross so.
static struct pg_set stadiums(const struct pg_set *s, double r)
{
	struct pg_set none = { NULL, 0, 0 };
	struct pg_set runs = { NULL, 0, 0 };
	struct pg_set out;

	for (size_t i = 0; i < s->n; i++) {
		const struct pg_ring *g = &s->r[i];

		for (size_t j = 0; j < g->n; j += RUN) {
			struct pg_set st = { NULL, 0, 0 };
			struct pg_set run;

			for (size_t k = j; k < g->n && k < j + RUN; k++) {
				struct pg_pt u = g->p[k];
				struct pg_pt v = g->p[(k + 1) % g->n];
				const double xy[4] = { (double)u.x * PG_UNIT,
						       (double)u.y * PG_UNIT,
						       (double)v.x * PG_UNIT,
						       (double)v.y * PG_UNIT };

				stadium(&st, xy, r);
			}
			run = pg_op(&st, &none, PG_UNION);
			pg_add(&runs, &run);
			pg_free(&run);
			pg_free(&st);
		}
	}
	out = pg_op(&runs, &none, PG_UNION);
	pg_free(&runs);
	return out;
}

static struct pg_set ref_grow(const struct pg_set *s, double r)
{
	struct pg_set band = stadiums(s, r);
	struct pg_set out = pg_op(&band, s, PG_UNION);

	pg_free(&band);
	return out;
}

static struct pg_set ref_open(const struct pg_set *s, double r)
{
	struct pg_set band = stadiums(s, r);
	struct pg_set core = pg_op(s, &band, PG_DIFF);
	struct pg_set grown = ref_grow(&core, r);
	struct pg_set out = pg_op(&grown, s, PG_COMMON);

	pg_free(&band);
	pg_free(&core);
	pg_free(&grown);
	return out;
}

// The edges of a set in cells of a grid, for the distance to them.
struct grid {
	int64_t x0, y0;
	long nx, ny;
	size_t *start, *idx;
	struct pg_pt (*e)[2];
};

static void grid_make(struct grid *g, const struct pg_set *b)
{
	int64_t x1 = 0;
	int64_t y1 = 0;
	size_t ne = 0;
	size_t *at = NULL;

	g->x0 = g->y0 = 0;
	for (size_t i = 0; i < b->n; i++) {
		const int64_t *k = b->r[i].box;

		g->x0 = !i || k[0] < g->x0 ? k[0] : g->x0;
		g->y0 = !i || k[1] < g->y0 ? k[1] : g->y0;
		x1 = !i || k[2] > x1 ? k[2] : x1;
		y1 = !i || k[3] > y1 ? k[3] : y1;
		ne += b->r[i].n;
	}
	g->nx = (long)((x1 - g->x0) / CELL) + 1;
	g->ny = (long)((y1 - g->y0) / CELL) + 1;
	g->e = malloc((ne + 1) * sizeof *g->e);
	g->start = calloc((size_t)(g->nx * g->ny) + 1, sizeof *g->start);
	at = calloc((size_t)(g->nx * g->ny) + 1, sizeof *at);
	ne = 0;
	for (size_t i = 0; i < b->n; i++) {
		for (size_t j = 0; j < b->r[i].n; j++) {
			g->e[ne][0] = b->r[i].p[j];
			g->e[ne][1] = b->r[i].p[(j + 1) % b->r[i].n];
			ne++;
		}
	}
	g->idx = NULL;
	for (int pass = 0; pass < 2; pass++) {
		size_t sum = 0;

		for (long c = 0; pass && c < g->nx * g->ny; c++) {
			g->start[c] = sum;
			sum += at[c];
			at[c] = g->start[c];
		}
		g->start[g->nx * g->ny] = sum;
		if (pass) {
			g->idx = malloc((sum + 1) * sizeof *g->idx);
		}
		for (size_t k = 0; k < ne; k++) {
			struct pg_pt u = g->e[k][0];
			struct pg_pt v = g->e[k][1];
			long x0 = (long)(((u.x < v.x ? u.x : v.x) - g->x0) /
					 CELL);
			long x1c = (long)(((u.x > v.x ? u.x : v.x) - g->x0) /
					  CELL);
			long y0 = (long)(((u.y < v.y ? u.y : v.y) - g->y0) /
					 CELL);
			long y1c = (long)(((u.y > v.y ? u.y : v.y) - g->y0) /
					  CELL);

			for (long y = y0; y <= y1c; y++) {
				for (long x = x0; x <= x1c; x++) {
					size_t *c = &at[(y * g->nx) + x];

					if (pass) {
						g->idx[*c] = k;
					}
					(*c)++;
				}
			}
		}
	}
	free(at);
}

static void grid_free(struct grid *g)
{
	free(g->start);
	free(g->idx);
	free(g->e);
}

// The distance from (px, py) to segment u v, in units.
static double seg_dist(double px, double py, struct pg_pt u, struct pg_pt v)
{
	double dx = (double)(v.x - u.x);
	double dy = (double)(v.y - u.y);
	double ex = px - (double)u.x;
	double ey = py - (double)u.y;
	double l = (dx * dx) + (dy * dy);
	double t = l > 0 ? ((ex * dx) + (ey * dy)) / l : 0;

	t = t < 0 ? 0 : t > 1 ? 1 : t;
	return hypot(ex - (t * dx), ey - (t * dy));
}

// The distance from (px, py) to the edges of g, in units.
static double grid_dist(const struct grid *g, double px, double py)
{
	double best = FAR;
	long cx = (long)floor((px - (double)g->x0) / CELL);
	long cy = (long)floor((py - (double)g->y0) / CELL);

	for (long ring = 0;
	     ring < g->nx + g->ny + 2 && (double)(ring - 1) * CELL <= best;
	     ring++) {
		for (long y = cy - ring; y <= cy + ring; y++) {
			for (long x = cx - ring; x <= cx + ring; x++) {
				long c = (y * g->nx) + x;

				if ((labs(y - cy) != ring &&
				     labs(x - cx) != ring) ||
				    x < 0 || y < 0 || x >= g->nx ||
				    y >= g->ny) {
					continue;
				}
				for (size_t i = g->start[c];
				     i < g->start[c + 1]; i++) {
					const struct pg_pt *e = g->e[g->idx[i]];
					double d = seg_dist(px, py, e[0], e[1]);

					best = d < best ? d : best;
				}
			}
		}
	}
	return best;
}

// How far a strays outside b, in units, at most: the edges of a less b
// each a unit at a time; the place into at.
static double strays(const struct pg_set *a, const struct pg_set *b,
		     double at[2])
{
	struct pg_set d = pg_op(a, b, PG_DIFF);
	struct grid g;
	double most = 0;

	if (!d.n) {
		return 0;
	}
	if (!b->n) {
		pg_free(&d);
		return FAR;
	}
	grid_make(&g, b);
	for (size_t i = 0; i < d.n; i++) {
		const struct pg_ring *r = &d.r[i];

		for (size_t j = 0; j < r->n; j++) {
			struct pg_pt u = r->p[j];
			struct pg_pt v = r->p[(j + 1) % r->n];
			double dx = (double)(v.x - u.x);
			double dy = (double)(v.y - u.y);
			long k = (long)ceil(hypot(dx, dy));

			for (long s = 0; s < k; s++) {
				double t = (double)s / (double)k;
				double px = (double)u.x + (t * dx);
				double py = (double)u.y + (t * dy);
				double e = grid_dist(&g, px, py);

				if (e > most) {
					most = e;
					at[0] = px;
					at[1] = py;
				}
			}
		}
	}
	grid_free(&g);
	pg_free(&d);
	return most;
}

// A random polygon of n corners round (x, y), at most r from it.
static void star(struct pg_set *s, double x, double y, double r, int n)
{
	double p[2 * 16];

	for (int i = 0; i < n; i++) {
		double a = (2 * PI * i / n) + rnd_in(0, PI / n);
		double d = rnd_in(0.2, 1) * r;

		p[2 * i] = x + (d * cos(a));
		p[(2 * i) + 1] = y + (d * sin(a));
	}
	pg_poly(s, p, (size_t)n);
}

// Adds to s a random shape near the middle.
static void shape(struct pg_set *s, double size)
{
	double x = rnd_in(-1, 1);
	double y = rnd_in(-1, 1);
	double w = rnd_in(0.05, size);
	double h = rnd_in(0.05, size);
	int k = (int)(rnd() * 4);

	if (k == 0) {
		pg_disk(s, x, y, w / 2);
	} else if (k == 1) {
		const double c[4] = { x, y, x + w, y + h };

		pg_box(s, c, rnd() < 0.5 ? 0 : rnd_in(0.01, 0.2));
	} else if (k == 2) {
		const double xy[4] = { x, y, x + rnd_in(-1, 1),
				       y + rnd_in(-1, 1) };

		pg_stadium(s, xy, w / 4);
	} else {
		star(s, x, y, size, 3 + (int)(rnd() * 12));
	}
}

static int told;

// Tells where got strays more than TOL outside want, or the least of
// it, in less, strays outside got.
static void check(int k, const char *op, double r, const struct pg_set *got,
		  const struct pg_set *want, const struct pg_set *less)
{
	double at[2] = { 0, 0 };
	double d = strays(got, want, at);

	if (d > TOL) {
		printf("set %d: %s r %g: result outside by %.1f units at "
		       "%.0f %.0f\n",
		       k, op, r, d, at[0], at[1]);
		told = 1;
	}
	d = strays(less, got, at);
	if (d > TOL) {
		printf("set %d: %s r %g: result inside by %.1f units at "
		       "%.0f %.0f\n",
		       k, op, r, d, at[0], at[1]);
		told = 1;
	}
}

int main(int argc, char **argv)
{
	int n = argc > 1 ? atoi(argv[1]) : 20;

	seed = argc > 2 ? strtoull(argv[2], NULL, 10) : 1;
	for (int k = 0; k < n; k++) {
		struct pg_set none = { NULL, 0, 0 };
		struct pg_set add = { NULL, 0, 0 };
		struct pg_set holes = { NULL, 0, 0 };
		struct pg_set less;
		struct pg_set all;
		struct pg_set s;
		int na = 1 + (int)(rnd() * 6);
		int nl = (int)(rnd() * 6);
		double r = rnd_in(0.02, 0.3);
		struct pg_set got;
		struct pg_set want;

		for (int i = 0; i < na; i++) {
			shape(&add, 1.5);
		}
		for (int i = 0; i < nl; i++) {
			shape(&holes, 0.6);
		}
		all = pg_op(&add, &none, PG_UNION);
		s = pg_op(&all, &holes, PG_DIFF);
		got = pg_open(&s, r);
		want = ref_open(&s, r);
		less = ref_open(&s, r + SLACK);
		check(k, "open", r, &got, &want, &less);
		pg_free(&got);
		pg_free(&want);
		pg_free(&less);
		got = pg_grow(&s, r);
		want = ref_grow(&s, r);
		check(k, "grow", r, &got, &want, &want);
		pg_free(&got);
		pg_free(&want);
		pg_free(&add);
		pg_free(&holes);
		pg_free(&all);
		pg_free(&s);
	}
	return told;
}
