// SPDX-License-Identifier: GPL-3.0-only
// vecras.c -- Vec files drawn on a grid: compared, and their copper joined
// Copyright (c) 2026 Stanford Research Systems, Inc.

// vecras cmp [-r RES] [-t TOL] [-h W] a.vec b.vec
//	draws each file's dark (less its clear) on a grid of RES mm and
//	tells the ink of each that lies more than TOL mm from any ink of
//	the other, the other's clear shrunk by TOL (so that an edge of
//	clear a little off leaves no sliver of ink unmatched), as pieces:
//	their area, and the largest one's place;
//	exit status 1 if any does, 2 on a fault.  -h draws a line of width
//	0 (an outline) W wide.
// vecras net [-r RES] board.nl dir
//	reads the copper layers pcbvec(1) wrote into dir (top.vec, in1.vec,
//	..., bottom.vec, and drill.vec) and writes on stdout a netlist(5)
//	of what the copper joins: the part records of board.nl, then a net
//	record for each piece of copper (joined through the drills) with
//	the pins whose pads' middles it holds, named after the net of
//	board.nl most of its pins are on (global if that is), a piece more
//	of that name named NAME~N.  netdiff(1) of it with board.nl tells
//	where the copper differs from the netlist.
//
// Polygons fill by the nonzero rule; a line of width 0 (but with -h)
// and what a gray record marks draw nothing; texts are drawn in the
// stroke font; paper blocks (the notes of a fab drawing) are skipped.

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stroke.h"

#define LINE 1000000

static void die(const char *msg, const char *arg)
{
	fprintf(stderr, "vecras: %s%s%s\n", msg, arg ? ": " : "",
		arg ? arg : "");
	exit(2);
}

static void *grow(void *p, size_t n)
{
	void *q = realloc(p, n ? n : 1);
	if (!q) {
		die("out of memory", NULL);
	}
	return q;
}

// A shape of a file: a disk, a stroke, a polygon, or the strokes of a
// text, dark or clear.
enum { DISK, STROKE, POLY };

struct shape {
	int kind, clear;
	double w; // the width of a stroke, the radius of a disk
	double *pt; // x y pairs
	size_t n; // points
	double box[4];
};

struct file {
	struct shape *s;
	size_t n, cap;
	double box[4];
};

static void boxadd(double *b, double x, double y, double r)
{
	if (x - r < b[0]) {
		b[0] = x - r;
	}
	if (y - r < b[1]) {
		b[1] = y - r;
	}
	if (x + r > b[2]) {
		b[2] = x + r;
	}
	if (y + r > b[3]) {
		b[3] = y + r;
	}
}

static struct shape *add(struct file *f, int kind, int clear, double w)
{
	if (f->n == f->cap) {
		f->cap = f->cap ? 2 * f->cap : 256;
		f->s = grow(f->s, f->cap * sizeof *f->s);
	}
	struct shape *s = &f->s[f->n++];
	s->kind = kind;
	s->clear = clear;
	s->w = w;
	s->pt = NULL;
	s->n = 0;
	s->box[0] = s->box[1] = INFINITY;
	s->box[2] = s->box[3] = -INFINITY;
	return s;
}

static void addpt(struct shape *s, double x, double y)
{
	s->pt = grow(s->pt, (s->n + 1) * 2 * sizeof *s->pt);
	s->pt[2 * s->n] = x;
	s->pt[2 * s->n + 1] = y;
	s->n++;
	boxadd(s->box, x, y, s->kind == POLY ? 0 : s->w);
}

// The numbers of the rest of a record into a shape's points.
static void numbers(struct shape *s, const char *r)
{
	char *end;
	for (;;) {
		double x = strtod(r, &end);
		if (end == r) {
			break;
		}
		r = end;
		double y = strtod(r, &end);
		if (end == r) {
			die("odd number of coordinates", NULL);
		}
		r = end;
		addpt(s, x, y);
	}
}

static void text(struct file *f, int clear, const char *r)
{
	double size, a, x, y;
	int align, used = 0;
	if (sscanf(r, "%lf %lf %d %lf %lf %n", &size, &a, &align, &x, &y,
		   &used) < 5 ||
	    !used) {
		return;
	}
	const char *t = r + used;
	double mirror = size < 0 ? -1 : 1;
	size = fabs(size);
	double *sg = NULL;
	size_t n = stroke_text(t, size, &sg);
	double shift = -stroke_width(t, size) * align / 2;
	double c = cos(a * M_PI / 180), sn = sin(a * M_PI / 180);
	for (size_t k = 0; k < n; k++) {
		struct shape *s = add(f, STROKE, clear, STROKE_PEN * size / 2);
		for (size_t e = 0; e < 2; e++) {
			double u = mirror * (sg[4 * k + 2 * e] + shift);
			double v = sg[4 * k + 2 * e + 1];
			addpt(s, x + u * c - v * sn, y + u * sn + v * c);
		}
	}
	free(sg);
}

// The width a line of width 0 is drawn: none, but with -h.
static double hairline;

static void readvec(const char *path, struct file *f)
{
	FILE *in = fopen(path, "r");
	if (!in) {
		die(strerror(errno), path);
	}
	char *buf = grow(NULL, LINE);
	int clear = 0, gray = 0, paper = 0;
	memset(f, 0, sizeof *f);
	f->box[0] = f->box[1] = INFINITY;
	f->box[2] = f->box[3] = -INFINITY;
	while (fgets(buf, LINE, in)) {
		buf[strcspn(buf, "\r\n")] = 0;
		char w[16];
		int used = 0;
		if (sscanf(buf, "%15s %n", w, &used) < 1) {
			continue;
		}
		const char *r = buf + used;
		if (!strcmp(w, "paper")) {
			double h;
			paper = sscanf(r, "%lf", &h) == 1;
		} else if (paper) {
			continue;
		} else if (!strcmp(w, "dark")) {
			clear = 0;
		} else if (!strcmp(w, "clear")) {
			clear = 1;
		} else if (!strcmp(w, "gray")) {
			gray = 1;
		} else if (!strcmp(w, "ink")) {
			gray = 0;
		} else if (gray) {
			continue;
		} else if (!strcmp(w, "disk")) {
			double x, y, rad;
			if (sscanf(r, "%lf %lf %lf", &x, &y, &rad) == 3) {
				struct shape *s = add(f, DISK, clear, rad);
				addpt(s, x, y);
			}
		} else if (!strcmp(w, "line")) {
			char *end;
			double wd = strtod(r, &end);
			if (end != r && wd <= 0) {
				wd = hairline;
			}
			if (end != r && wd > 0) {
				numbers(add(f, STROKE, clear, wd / 2), end);
			}
		} else if (!strcmp(w, "poly")) {
			numbers(add(f, POLY, clear, 0), r);
		} else if (!strcmp(w, "text")) {
			text(f, clear, r);
		}
	}
	free(buf);
	fclose(in);
	for (size_t i = 0; i < f->n; i++) {
		if (!f->s[i].clear) {
			boxadd(f->box, f->s[i].box[0], f->s[i].box[1], 0);
			boxadd(f->box, f->s[i].box[2], f->s[i].box[3], 0);
		}
	}
}

// A grid of pixels, RES mm each, from (x0, y0).
struct grid {
	double x0, y0, res;
	int w, h;
	unsigned char *p;
};

static void grid_init(struct grid *g, const double *box, double res)
{
	g->res = res;
	g->x0 = floor(box[0] / res) * res - 4 * res;
	g->y0 = floor(box[1] / res) * res - 4 * res;
	g->w = (int)ceil((box[2] - g->x0) / res) + 8;
	g->h = (int)ceil((box[3] - g->y0) / res) + 8;
	if ((double)g->w * g->h > 4e8) {
		die("too many pixels", NULL);
	}
	g->p = calloc((size_t)g->w * (size_t)g->h, 1);
	if (!g->p) {
		die("out of memory", NULL);
	}
}

static void span(const struct grid *g, int row, double xa, double xb, int v)
{
	// The pixels whose middles lie in [xa, xb].
	int a = (int)ceil((xa - g->x0) / g->res - 0.5);
	int b = (int)floor((xb - g->x0) / g->res - 0.5);
	if (a < 0) {
		a = 0;
	}
	if (b >= g->w) {
		b = g->w - 1;
	}
	if (a <= b) {
		memset(g->p + (size_t)row * (size_t)g->w + a, v,
		       (size_t)(b - a + 1));
	}
}

static int cmpd(const void *a, const void *b)
{
	double x = *(const double *)a, y = *(const double *)b;
	return (x > y) - (x < y);
}

// Where the row at height y crosses the line from (px, py) to (qx, qy),
// widening [*lo, *hi] to it.
static void cross(double y, double px, double py, double qx, double qy,
		  double *lo, double *hi)
{
	if ((py <= y && qy > y) || (qy <= y && py > y)) {
		double x = px + (y - py) / (qy - py) * (qx - px);
		*lo = fmin(*lo, x);
		*hi = fmax(*hi, x);
	}
}

// The span of the row at height y in the disk of radius r about (x, y0),
// widening [*lo, *hi] to it.
static void round_span(double y, double x, double y0, double r, double *lo,
		       double *hi)
{
	double dy = y - y0;
	if (fabs(dy) <= r) {
		double dx = sqrt(r * r - dy * dy);
		*lo = fmin(*lo, x - dx);
		*hi = fmax(*hi, x + dx);
	}
}

// The span of the row at height y in the stroke of half width r from
// point a to point b, round at its ends, widening [*lo, *hi] to it.
static void capsule(double y, const double *a, const double *b, double r,
		    double *lo, double *hi)
{
	round_span(y, a[0], a[1], r, lo, hi);
	round_span(y, b[0], b[1], r, lo, hi);
	double dx = b[0] - a[0], dy = b[1] - a[1];
	double len = sqrt(dx * dx + dy * dy);
	if (len > 0) {
		double nx = -dy / len * r, ny = dx / len * r;
		const double q[8] = { a[0] + nx, a[1] + ny, b[0] + nx,
				      b[1] + ny, b[0] - nx, b[1] - ny,
				      a[0] - nx, a[1] - ny };
		for (int k = 0; k < 4; k++) {
			cross(y, q[2 * k], q[2 * k + 1], q[(2 * k + 2) % 8],
			      q[(2 * k + 3) % 8], lo, hi);
		}
	}
}

// The spans of the row at height y in polygon s, by the nonzero rule.
static void poly_row(const struct grid *g, int row, double y,
		     const struct shape *s)
{
	static double *xs;
	static size_t cap;
	size_t nx = 0;
	if (cap < s->n) {
		cap = s->n;
		xs = grow(xs, cap * 2 * sizeof *xs);
	}
	for (size_t i = 0; i < s->n; i++) {
		size_t j = (i + 1) % s->n;
		double lo = INFINITY, hi = -INFINITY;
		double py = s->pt[2 * i + 1], qy = s->pt[2 * j + 1];
		cross(y, s->pt[2 * i], py, s->pt[2 * j], qy, &lo, &hi);
		if (lo <= hi) {
			xs[2 * nx] = lo;
			xs[2 * nx + 1] = qy > py ? 1 : -1;
			nx++;
		}
	}
	qsort(xs, nx, 2 * sizeof *xs, cmpd);
	int wind = 0;
	for (size_t i = 0; i + 1 < nx; i++) {
		wind += (int)xs[2 * i + 1];
		if (wind) {
			span(g, row, xs[2 * i], xs[2 * i + 2], !s->clear);
		}
	}
}

static void paint(const struct grid *g, const struct shape *s)
{
	int v = !s->clear;
	int r0 = (int)floor((s->box[1] - g->y0) / g->res - 0.5);
	int r1 = (int)ceil((s->box[3] - g->y0) / g->res - 0.5);
	if (r0 < 0) {
		r0 = 0;
	}
	if (r1 >= g->h) {
		r1 = g->h - 1;
	}
	for (int row = r0; row <= r1; row++) {
		double y = g->y0 + (row + 0.5) * g->res;
		if (s->kind == POLY) {
			poly_row(g, row, y, s);
			continue;
		}
		if (s->kind == DISK) {
			double lo = INFINITY, hi = -INFINITY;
			round_span(y, s->pt[0], s->pt[1], s->w, &lo, &hi);
			if (lo <= hi) {
				span(g, row, lo, hi, v);
			}
			continue;
		}
		// A stroke: each segment a capsule, a lone point a disk.
		for (size_t i = 0; i < s->n; i++) {
			size_t j = i + 1 < s->n ? i + 1 : i;
			double lo = INFINITY, hi = -INFINITY;
			capsule(y, &s->pt[2 * i], &s->pt[2 * j], s->w, &lo,
				&hi);
			if (lo <= hi) {
				span(g, row, lo, hi, v);
			}
			if (j == i || j + 1 == s->n) {
				break;
			}
		}
	}
}

static void draw(const struct grid *g, const struct file *f)
{
	for (size_t i = 0; i < f->n; i++) {
		paint(g, &f->s[i]);
	}
}

// o[i] |= p[i] for i in [0, n), 8 bytes at a time.
static void or_into(unsigned char *o, const unsigned char *p, size_t n)
{
	size_t i = 0;
	for (; i + 8 <= n; i += 8) {
		uint64_t u, v;
		memcpy(&u, o + i, 8);
		memcpy(&v, p + i, 8);
		u |= v;
		memcpy(o + i, &u, 8);
	}
	for (; i < n; i++) {
		o[i] |= p[i];
	}
}

// Grows the ink of a grid by k pixels each way (a square), into d: each
// row ored with itself shifted by up to k pixels, then with the rows up
// to k above and below, going through memory in order.
static unsigned char *dilate(const struct grid *g, int k)
{
	size_t w = (size_t)g->w, h = (size_t)g->h, u = (size_t)k;
	unsigned char *t = calloc(w * h, 1), *d = calloc(w * h, 1);
	if (!t || !d) {
		die("out of memory", NULL);
	}
	for (size_t y = 0; y < h; y++) {
		const unsigned char *p = g->p + y * w;
		unsigned char *o = t + y * w;
		memcpy(o, p, w);
		for (size_t s = 1; s <= u && s < w; s++) {
			or_into(o, p + s, w - s);
			or_into(o + s, p, w - s);
		}
	}
	for (size_t y = 0; y < h; y++) {
		size_t y0 = y < u ? 0 : y - u, y1 = y + u < h ? y + u : h - 1;
		for (size_t r = y0; r <= y1; r++) {
			or_into(d + y * w, t + r * w, w);
		}
	}
	free(t);
	return d;
}

// Takes from the ink of g what the clear in m (a grid like g), shrunk
// by k pixels, covers, and empties m.
static void unclear(const struct grid *g, const struct grid *m, int k)
{
	size_t n = (size_t)g->w * (size_t)g->h;
	for (size_t i = 0; i < n; i++) {
		m->p[i] = !m->p[i];
	}
	// What is k pixels or more inside the clear: not near what is not.
	unsigned char *d = dilate(m, k);
	for (size_t i = 0; i < n; i++) {
		if (!d[i]) {
			g->p[i] = 0;
		}
		m->p[i] = 0;
	}
	free(d);
}

// Draws file f as draw does, but each run of its clear shrunk by k
// pixels.
static void draw_shrunk(const struct grid *g, const struct file *f, int k)
{
	struct grid m = *g;
	int pending = 0;
	m.p = calloc((size_t)g->w * (size_t)g->h, 1);
	if (!m.p) {
		die("out of memory", NULL);
	}
	for (size_t i = 0; i < f->n; i++) {
		struct shape t = f->s[i];
		if (!t.clear) {
			if (pending) {
				unclear(g, &m, k);
				pending = 0;
			}
			paint(g, &t);
			continue;
		}
		t.clear = 0;
		paint(&m, &t);
		pending = 1;
	}
	if (pending) {
		unclear(g, &m, k);
	}
	free(m.p);
}

// The ink of a not within the grown ink of b, in pieces (joined 4
// ways): their number and area, and the largest's area and box.
struct diff {
	long n, pieces, most;
	double box[4];
};

static struct diff outside(const struct grid *a, const unsigned char *b)
{
	size_t w = (size_t)a->w, h = (size_t)a->h;
	unsigned char *m = calloc(w * h, 1);
	size_t *stack = NULL, cap = 0;
	struct diff r = { 0, 0, 0, { 0, 0, 0, 0 } };
	if (!m) {
		die("out of memory", NULL);
	}
	for (size_t i = 0; i < w * h; i++) {
		m[i] = a->p[i] && !b[i];
	}
	for (size_t i = 0; i < w * h; i++) {
		if (!m[i]) {
			continue;
		}
		long n = 0;
		double box[4] = { INFINITY, INFINITY, -INFINITY, -INFINITY };
		size_t top = 0;
		m[i] = 0;
		if (!cap) {
			cap = 1024;
			stack = grow(NULL, cap * sizeof *stack);
		}
		stack[top++] = i;
		while (top) {
			size_t j = stack[--top], x = j % w, y = j / w;
			n++;
			boxadd(box, a->x0 + ((double)x + 0.5) * a->res,
			       a->y0 + ((double)y + 0.5) * a->res, 0);
			const size_t next[4] = { x > 0 ? j - 1 : j,
						 x + 1 < w ? j + 1 : j,
						 y > 0 ? j - w : j,
						 y + 1 < h ? j + w : j };
			for (int k = 0; k < 4; k++) {
				if (m[next[k]]) {
					m[next[k]] = 0;
					if (top == cap) {
						cap *= 2;
						stack = grow(
							stack,
							cap * sizeof *stack);
					}
					stack[top++] = next[k];
				}
			}
		}
		r.n += n;
		r.pieces++;
		if (n > r.most) {
			r.most = n;
			memcpy(r.box, box, sizeof box);
		}
	}
	free(stack);
	free(m);
	return r;
}

static int cmp(int argc, char **argv, double res, double tol)
{
	if (argc != 2) {
		die("usage: vecras cmp [-r RES] [-t TOL] [-h W] a.vec b.vec",
		    NULL);
	}
	struct file f[2];
	readvec(argv[0], &f[0]);
	readvec(argv[1], &f[1]);
	double box[4] = { INFINITY, INFINITY, -INFINITY, -INFINITY };
	for (int i = 0; i < 2; i++) {
		if (f[i].box[0] <= f[i].box[2]) {
			boxadd(box, f[i].box[0], f[i].box[1], 0);
			boxadd(box, f[i].box[2], f[i].box[3], 0);
		}
	}
	if (box[0] > box[2]) {
		return 0;
	}
	int k = (int)ceil(tol / res);
	int bad = 0, clear[2] = { 0, 0 };
	for (int i = 0; i < 2; i++) {
		for (size_t j = 0; j < f[i].n; j++) {
			clear[i] |= f[i].s[j].clear;
		}
	}
	// Each file drawn plain once, kept while it is needed; drawn with
	// its clear shrunk too where it has any.
	struct grid g[2];
	g[0].p = g[1].p = NULL;
	for (int i = 0; i < 2; i++) {
		int o = 1 - i;
		unsigned char *d;
		if (clear[o]) {
			struct grid s;
			grid_init(&s, box, res);
			draw_shrunk(&s, &f[o], k);
			d = dilate(&s, k);
			free(s.p);
		} else {
			if (!g[o].p) {
				grid_init(&g[o], box, res);
				draw(&g[o], &f[o]);
			}
			d = dilate(&g[o], k);
		}
		if (!g[i].p) {
			grid_init(&g[i], box, res);
			draw(&g[i], &f[i]);
		}
		struct diff r = outside(&g[i], d);
		if (r.n) {
			printf("%s: %.4f mm2 of ink in %ld pieces more than %g mm "
			       "from any of %s, the largest %.4f mm2 within %.3f "
			       "%.3f %.3f %.3f\n",
			       argv[i], (double)r.n * res * res, r.pieces, tol,
			       argv[1 - i], (double)r.most * res * res,
			       r.box[0], r.box[1], r.box[2], r.box[3]);
			bad = 1;
		}
		free(d);
		if (i == 0 && clear[0]) {
			free(g[0].p);
			g[0].p = NULL;
		}
	}
	free(g[0].p);
	free(g[1].p);
	return bad;
}

// The pieces of copper: each run of ink of a row a node, joined with
// the runs it touches (8 ways) in the row below, and through drills.
struct run {
	int row, a, b;
};

static int *up;

static int find(int x)
{
	while (up[x] != x) {
		x = up[x] = up[up[x]];
	}
	return x;
}

static void join(int a, int b)
{
	a = find(a);
	b = find(b);
	if (a != b) {
		up[a < b ? b : a] = a < b ? a : b;
	}
}

struct layer {
	struct grid g;
	struct run *r;
	int n, first;
	int *row; // the first run of each row, and one past the last
};

static int nruns;

static void runs(struct layer *l)
{
	const struct grid *g = &l->g;
	l->row = grow(NULL, (size_t)(g->h + 1) * sizeof *l->row);
	l->r = NULL;
	l->n = 0;
	size_t cap = 0;
	for (int y = 0; y < g->h; y++) {
		l->row[y] = l->n;
		const unsigned char *p = g->p + (size_t)y * (size_t)g->w;
		for (int x = 0; x < g->w;) {
			if (!p[x]) {
				x++;
				continue;
			}
			int a = x;
			while (x < g->w && p[x]) {
				x++;
			}
			if ((size_t)l->n == cap) {
				cap = cap ? 2 * cap : 1024;
				l->r = grow(l->r, cap * sizeof *l->r);
			}
			l->r[l->n].row = y;
			l->r[l->n].a = a;
			l->r[l->n].b = x - 1;
			l->n++;
		}
	}
	l->row[g->h] = l->n;
	l->first = nruns;
	nruns += l->n;
}

static void joinruns(struct layer *l)
{
	for (int y = 0; y + 1 < l->g.h; y++) {
		int i = l->row[y], j = l->row[y + 1];
		while (i < l->row[y + 1] && j < l->row[y + 2]) {
			const struct run *p = &l->r[i], *q = &l->r[j];
			if (p->b + 1 >= q->a && q->b + 1 >= p->a) {
				join(l->first + i, l->first + j);
			}
			if (p->b < q->b) {
				i++;
			} else {
				j++;
			}
		}
	}
}

// The node of the run holding the pixel at (x, y) mm, else -1.
static int at(const struct layer *l, double x, double y)
{
	int px = (int)floor((x - l->g.x0) / l->g.res);
	int py = (int)floor((y - l->g.y0) / l->g.res);
	if (px < 0 || py < 0 || px >= l->g.w || py >= l->g.h) {
		return -1;
	}
	for (int i = l->row[py]; i < l->row[py + 1]; i++) {
		if (l->r[i].a <= px && px <= l->r[i].b) {
			return l->first + i;
		}
	}
	return -1;
}

// The pins of the netlist with their nets, and those the copper holds.
struct pin {
	char name[64];
	char net[128];
	int global;
	int node;
};

static struct pin *pins;
static int npins;

static struct pin *pin(const char *name)
{
	for (int i = 0; i < npins; i++) {
		if (!strcmp(pins[i].name, name)) {
			return &pins[i];
		}
	}
	pins = grow(pins, (size_t)(npins + 1) * sizeof *pins);
	struct pin *p = &pins[npins++];
	memset(p, 0, sizeof *p);
	snprintf(p->name, sizeof p->name, "%s", name);
	p->node = -1;
	return p;
}

static int net(int argc, char **argv, double res)
{
	if (argc != 2) {
		die("usage: vecras net [-r RES] board.nl dir", NULL);
	}
	FILE *nl = fopen(argv[0], "r");
	if (!nl) {
		die(strerror(errno), argv[0]);
	}
	char *buf = grow(NULL, LINE);
	char *parts = NULL;
	size_t plen = 0;
	while (fgets(buf, LINE, nl)) {
		if (!strncmp(buf, "part ", 5)) {
			size_t n = strlen(buf);
			parts = grow(parts, plen + n + 1);
			memcpy(parts + plen, buf, n + 1);
			plen += n;
		} else if (!strncmp(buf, "net ", 4)) {
			char name[128], w[128];
			int used, global = 0;
			const char *r = buf + 4;
			if (sscanf(r, "%127s %n", name, &used) < 1) {
				continue;
			}
			r += used;
			while (sscanf(r, "%127s %n", w, &used) == 1) {
				r += used;
				if (!strcmp(w, "global")) {
					global = 1;
				} else if (!strcmp(w, "class")) {
					sscanf(r, "%*s %n", &used), r += used;
				} else {
					struct pin *p = pin(w);
					snprintf(p->net, sizeof p->net, "%s",
						 name);
					p->global = global;
				}
			}
		}
	}
	fclose(nl);

	// The copper layers, top first, and the drills.
	static const char *const names[] = { "top", "in1", "in2", "in3",
					     "in4", "in5", "in6", "bottom" };
	struct layer l[8];
	struct file f[8];
	int nl_ = 0;
	const char *lname[8];
	char path[4096];
	double box[4] = { INFINITY, INFINITY, -INFINITY, -INFINITY };
	for (int i = 0; i < 8; i++) {
		snprintf(path, sizeof path, "%s/%s.vec", argv[1], names[i]);
		FILE *t = fopen(path, "r");
		if (!t) {
			continue;
		}
		fclose(t);
		lname[nl_] = names[i];
		readvec(path, &f[nl_]);
		if (f[nl_].box[0] <= f[nl_].box[2]) {
			boxadd(box, f[nl_].box[0], f[nl_].box[1], 0);
			boxadd(box, f[nl_].box[2], f[nl_].box[3], 0);
		}
		nl_++;
	}
	if (!nl_) {
		die("no copper layers", argv[1]);
	}
	if (box[0] > box[2]) {
		box[0] = box[1] = box[2] = box[3] = 0;
	}
	for (int i = 0; i < nl_; i++) {
		grid_init(&l[i].g, box, res);
		draw(&l[i].g, &f[i]);
		runs(&l[i]);
	}
	up = grow(NULL, (size_t)(nruns ? nruns : 1) * sizeof *up);
	for (int i = 0; i < nruns; i++) {
		up[i] = i;
	}
	for (int i = 0; i < nl_; i++) {
		joinruns(&l[i]);
	}
	struct file d;
	snprintf(path, sizeof path, "%s/drill.vec", argv[1]);
	readvec(path, &d);
	for (size_t i = 0; i < d.n; i++) {
		if (d.s[i].kind != DISK || d.s[i].clear) {
			continue;
		}
		int first = -1;
		for (int k = 0; k < nl_; k++) {
			int n = at(&l[k], d.s[i].pt[0], d.s[i].pt[1]);
			if (n < 0) {
				continue;
			}
			if (first < 0) {
				first = n;
			} else {
				join(first, n);
			}
		}
	}

	// The pins: their pads' middles, on each layer they are drawn on.
	for (int k = 0; k < nl_; k++) {
		snprintf(path, sizeof path, "%s/%s.vec", argv[1], lname[k]);
		FILE *t = fopen(path, "r");
		if (!t) {
			die(strerror(errno), path);
		}
		while (fgets(buf, LINE, t)) {
			char name[64];
			double x, y;
			if (sscanf(buf, "pin %63s %lf %lf", name, &x, &y) !=
			    3) {
				continue;
			}
			struct pin *p = pin(name);
			int n = at(&l[k], x, y);
			if (n < 0) {
				continue;
			}
			if (p->node < 0) {
				p->node = n;
			} else {
				join(p->node, n);
			}
		}
		fclose(t);
	}

	// Each piece named after the net most of its pins are on.
	fputs("# the copper's netlist, by vecras\n", stdout);
	if (parts) {
		fputs(parts, stdout);
	}
	int *done = calloc((size_t)npins, sizeof *done);
	const char **used = NULL;
	int nused = 0;
	if (!done) {
		die("out of memory", NULL);
	}
	for (int i = 0; i < npins; i++) {
		if (done[i] || pins[i].node < 0) {
			continue;
		}
		int root = find(pins[i].node);
		// The net most of its pins are on.
		const char *best = "";
		int bestn = 0, global = 0;
		for (int j = i; j < npins; j++) {
			if (pins[j].node < 0 || find(pins[j].node) != root ||
			    !*pins[j].net) {
				continue;
			}
			int c = 0;
			for (int k = i; k < npins; k++) {
				if (pins[k].node >= 0 &&
				    find(pins[k].node) == root &&
				    !strcmp(pins[k].net, pins[j].net)) {
					c++;
				}
			}
			if (c > bestn) {
				bestn = c;
				best = pins[j].net;
				global = pins[j].global;
			}
		}
		char name[160];
		snprintf(name, sizeof name, "%s", *best ? best : "copper");
		int dup = 0;
		for (int k = 0; k < nused; k++) {
			if (!strcmp(used[k], best)) {
				dup++;
			}
		}
		used = grow(used, (size_t)(nused + 1) * sizeof *used);
		used[nused++] = best;
		if (dup || !*best) {
			snprintf(name, sizeof name, "%s~%d",
				 *best ? best : "copper", nused);
			global = 0;
		}
		printf("net %s%s", name, global ? " global" : "");
		for (int j = i; j < npins; j++) {
			if (pins[j].node >= 0 && find(pins[j].node) == root) {
				printf(" %s", pins[j].name);
				done[j] = 1;
			}
		}
		putchar('\n');
	}
	free(done);
	free(used);
	free(buf);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc < 2) {
		die("usage: vecras cmp|net ...", NULL);
	}
	const char *mode = argv[1];
	double res = 0.01, tol = -1;
	argc -= 2;
	argv += 2;
	while (argc > 1 && argv[0][0] == '-') {
		if (!strcmp(argv[0], "-r")) {
			res = strtod(argv[1], NULL);
		} else if (!strcmp(argv[0], "-t")) {
			tol = strtod(argv[1], NULL);
		} else if (!strcmp(argv[0], "-h")) {
			hairline = strtod(argv[1], NULL);
		} else {
			die("unknown option", argv[0]);
		}
		argc -= 2;
		argv += 2;
	}
	if (res <= 0) {
		die("bad resolution", NULL);
	}
	if (tol < 0) {
		tol = 2 * res;
	}
	if (!strcmp(mode, "cmp")) {
		return cmp(argc, argv, res, tol);
	}
	if (!strcmp(mode, "net")) {
		return net(argc, argv, res);
	}
	die("usage: vecras cmp|net ...", NULL);
	return 2;
}
