// SPDX-License-Identifier: GPL-3.0-only
// vecgl.c -- Vector files on the GPU
// Copyright (c) 2026 Stanford Research Systems, Inc.

// See vecgl.h.
#define GL_GLEXT_PROTOTYPES

#include "vecgl.h"
#include "stroke.h"
#include "util.h"
#include <GL/gl.h>
#include <GL/glext.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define FAR 1e300 // Past any box: where one to grow starts.
// The half widths, in pixels, of a hairline and of the rim of a polygon.
#define HAIR (-0.75)
#define RIM (-0.5)
#define FAULT_RING 6.0 // A fault's ring, its radius, its line and the
#define FAULT_LW 1.0 // capitals of its text, in the file's units,
#define FAULT_PT 3.0
#define FAULT_SIDES 32 // and the sides of the ring.

enum {
	HALF_TURN = 180, // Degrees.
	// The room first made, for the floats of the points and the corners
	// of the segments, and for the numbers of a record.
	ROOM = 65536,
	XY_ROOM = 1024,
	TRI_FLOATS = 6, // A triangle's points, two floats each.
	// A segment's corners, and the floats of a corner: of both ends in
	// one buffer; in the other of the half width, the corner and the
	// glyph's origin, then (from SEG_TEXT) of the text's point and advance.
	SEG_CORNERS = 6,
	SEG_ENDS = 4,
	SEG_HC = 8,
	SEG_TEXT = 4,
	SEG_KEPT = 5, // A segment kept off the GPU: its ends, its half width.
	SEG_READ = SEG_ENDS + SEG_HC, // The floats of one its corners read,
	SEG_TEXELS = SEG_READ / 4, // as texels of four.
	GL_READS = 31, // The GL of a buffer as texture (10 major + minor),
	SEG_UNIT = 1, // the texture unit it is read from.
	TEXT_FIELDS = 5, // The numbers before the text of a text record.
	LINE_LEN = 256, // Room for a line looked at for the layer.
	SPANS_LEAST = 64, // The spans of a batch first made room for.
	// A chunk's primitives, the most, and the share of its file's box
	// across that it may span (unless one primitive spans more).
	CHUNK_MOST = 256,
	CHUNK_SHARE = 32,
	CULL_PAD = 4 // The pixels round a chunk it may still color.
};

// Whether s starts with pre.
static int starts(const char *s, const char *pre)
{
	return !strncmp(s, pre, strlen(pre));
}

// The names of the parts and of the nets, and the class of each net
// (NULL for none).

static void *more(void *p, size_t n)
{
	p = p ? realloc(p, n) : malloc(n);
	if (!p) {
		(void)fprintf(stderr, "out of memory\n");
		exit(2);
	}
	return p;
}

// A copy of s.
static char *copy(const char *s)
{
	size_t n = strlen(s) + 1;
	char *c = more(NULL, n);

	memcpy(c, s, n);
	return c;
}

int vg_part(struct vg *vg, const char *s)
{
	for (size_t i = 0; i < vg->nparts; i++) {
		if (!strcmp(vg->parts[i], s)) {
			return (int)i;
		}
	}
	vg->parts = (char **)more((void *)vg->parts,
				  (vg->nparts + 1) * sizeof *vg->parts);
	vg->parts[vg->nparts] = copy(s);
	return (int)vg->nparts++;
}

const char *vg_part_name(struct vg *vg, int i)
{
	return i >= 0 && (size_t)i < vg->nparts ? vg->parts[i] : "";
}

int vg_net(struct vg *vg, const char *s)
{
	for (size_t i = 0; i < vg->nnets; i++) {
		if (!strcmp(vg->nets[i], s)) {
			return (int)i;
		}
	}
	vg->nets = (char **)more((void *)vg->nets,
				 (vg->nnets + 1) * sizeof *vg->nets);
	vg->classes = (char **)more((void *)vg->classes,
				    (vg->nnets + 1) * sizeof *vg->classes);
	vg->nets[vg->nnets] = copy(s);
	vg->classes[vg->nnets] = NULL; // None until a net record gives one.
	return (int)vg->nnets++;
}

const char *vg_net_name(struct vg *vg, int i)
{
	return i >= 0 && (size_t)i < vg->nnets ? vg->nets[i] : "";
}

int vg_net_record(struct vg *vg, char *s)
{
	char *c = s + strcspn(s, " ");
	int i = 0;

	if (*c) {
		*c++ = 0;
	}
	i = vg_net(vg, s);
	if (starts(c, "class ") && c[strlen("class ")] && !vg->classes[i]) {
		c += strlen("class ");
		c[strcspn(c, " ")] = 0;
		vg->classes[i] = copy(c);
	}
	return i;
}

const char *vg_net_class(struct vg *vg, int i)
{
	return i >= 0 && (size_t)i < vg->nnets ? vg->classes[i] : NULL;
}

static void point(struct vg *vg, const double *p)
{
	if (vg->npt + 2 > vg->capt) {
		vg->capt = vg->capt ? 2 * vg->capt : ROOM;
		vg->pt = more(vg->pt, vg->capt * sizeof *vg->pt);
	}
	vg->pt[vg->npt++] = (float)p[0];
	vg->pt[vg->npt++] = (float)p[1];
	for (int i = 0; i < 4; i++) {
		vg->rb[i] = i < 2 ? fmin(vg->rb[i], p[i % 2]) :
				    fmax(vg->rb[i], p[i % 2]);
	}
}

static void segment(struct vg *vg, const double *a, const double *b, double hw)
{
	if (vg->nsv + SEG_CORNERS > vg->capsv) {
		vg->capsv = vg->capsv ? 2 * vg->capsv : ROOM;
		vg->sv = more(vg->sv, vg->capsv * SEG_ENDS * sizeof *vg->sv);
		vg->hc = more(vg->hc, vg->capsv * SEG_HC * sizeof *vg->hc);
	}
	for (int c = 0; c < SEG_CORNERS; c++) {
		const float ends[SEG_ENDS] = { (float)a[0], (float)a[1],
					       (float)b[0], (float)b[1] };
		const float hc[SEG_HC] = {
			(float)hw,	     (float)c,
			(float)vg->glyph[0], (float)vg->glyph[1],
			(float)vg->glyph[2], (float)vg->glyph[3],
			(float)vg->glyph[4], (float)vg->glyph[5]
		};

		memcpy(vg->sv + (vg->nsv * SEG_ENDS), ends, sizeof ends);
		memcpy(vg->hc + (vg->nsv * SEG_HC), hc, sizeof hc);
		vg->nsv++;
	}
	// A half width below 0 is in pixels, not in the units of the box.
	for (int i = 0; i < 2; i++) {
		vg->rb[i] = fmin(vg->rb[i], fmin(a[i], b[i]) - fmax(hw, 0));
		vg->rb[i + 2] =
			fmax(vg->rb[i + 2], fmax(a[i], b[i]) + fmax(hw, 0));
	}
}

#define cross(a, b, c)                           \
	(((b)[0] - (a)[0]) * ((c)[1] - (a)[1]) - \
	 ((b)[1] - (a)[1]) * ((c)[0] - (a)[0]))

#define same(a, b) ((a)[0] == (b)[0] && (a)[1] == (b)[1])

// Whether corner b of the ring of points v (m of p) is an ear: it turns
// as the polygon does (the sign of area) and its triangle holds no
// corner that turns back, but on a point of its own (a flattened curve
// comes back to a point it had).
static int ear(const double *p, const int *v, int m, int b, double area)
{
	const double *pa = &p[2 * (size_t)v[(b + m - 1) % m]];
	const double *pb = &p[2 * (size_t)v[b]];
	const double *pc = &p[2 * (size_t)v[(b + 1) % m]];

	if (!(cross(pa, pb, pc) * area > 0)) {
		return 0;
	}
	for (int k = 0; k < m; k++) {
		const double *q = &p[2 * (size_t)v[k]];

		if (same(q, pa) || same(q, pb) || same(q, pc) ||
		    cross(&p[2 * (size_t)v[(k + m - 1) % m]], q,
			  &p[2 * (size_t)v[(k + 1) % m]]) *
				    area >
			    0) {
			continue;
		}
		if (cross(pa, pb, q) * area >= 0 &&
		    cross(pb, pc, q) * area >= 0 &&
		    cross(pc, pa, q) * area >= 0) {
			return 0;
		}
	}
	return 1;
}

// Cuts a polygon into triangles by its ears: a point the same as the
// one before it dropped, a corner on a line (or a spike) cut with no
// triangle. Where no corner is an ear (a ring that crosses itself) the
// smallest corner that turns as the polygon does goes, else the first.
static void polygon(struct vg *vg, const double *p, int n)
{
	int *v = more(NULL, (size_t)n * sizeof *v);
	int m = 0;
	double area = 0;

	for (int i = 0; i < n; i++) {
		area += cross(p, &p[2 * (size_t)i],
			      &p[2 * (size_t)((i + 1) % n)]);
		if (!m || !same(&p[2 * (size_t)i], &p[2 * (size_t)v[m - 1]])) {
			v[m++] = i;
		}
	}
	if (m > 1 && same(&p[0], &p[2 * (size_t)v[m - 1]])) {
		m--;
	}
	while (m > 3) {
		int cut = 0;
		int least = 0;
		double small = -1;

		for (int i = 0; i < m && m > 3;) {
			const double *a = &p[2 * (size_t)v[(i + m - 1) % m]];
			const double *b = &p[2 * (size_t)v[i]];
			const double *c = &p[2 * (size_t)v[(i + 1) % m]];
			double turn = cross(a, b, c) * area;

			if (turn == 0 || ear(p, v, m, i, area)) {
				if (turn != 0) {
					point(vg, a);
					point(vg, b);
					point(vg, c);
				}
				memmove(&v[i], &v[i + 1],
					(size_t)(m - i - 1) * sizeof *v);
				m--;
				cut = 1;
				continue;
			}
			if (turn > 0 && (small < 0 || turn < small)) {
				least = i;
				small = turn;
			}
			i++;
		}
		if (!cut) {
			point(vg, &p[2 * (size_t)v[(least + m - 1) % m]]);
			point(vg, &p[2 * (size_t)v[least]]);
			point(vg, &p[2 * (size_t)v[(least + 1) % m]]);
			memmove(&v[least], &v[least + 1],
				(size_t)(m - least - 1) * sizeof *v);
			m--;
		}
	}
	for (int i = 0; m == 3 && i < 3; i++) {
		point(vg, &p[2 * (size_t)v[i]]);
	}
	free(v);
}

// Ends the open run if the state has changed, and opens one of it.
static void run(struct vg *vg)
{
	if (vg->state.dark == vg->cur.dark && vg->state.zone == vg->cur.zone &&
	    vg->state.edge == vg->cur.edge && vg->state.via == vg->cur.via &&
	    vg->state.part == vg->cur.part && vg->state.net == vg->cur.net &&
	    vg->state.text == vg->cur.text &&
	    vg->state.frame == vg->cur.frame &&
	    vg->state.gray == vg->cur.gray &&
	    vg->state.covered == vg->cur.covered &&
	    vg->state.piece == vg->cur.piece &&
	    vg->state.fault == vg->cur.fault) {
		return;
	}
	vg->cur.count = (int)(vg->npt / 2) - vg->cur.first;
	vg->cur.scount = (int)vg->nsv - vg->cur.sfirst;
	if (vg->cur.count || vg->cur.scount) {
		vg->file->run =
			more(vg->file->run,
			     (vg->file->nrun + 1) * sizeof *vg->file->run);
		vg->file->run[vg->file->nrun++] = vg->cur;
	}
	vg->cur = vg->state;
	vg->cur.first = (int)(vg->npt / 2);
	vg->cur.sfirst = (int)vg->nsv;
}

// Takes the record just drawn into the elements of its part: a text is
// one by itself; on a sheet (a file with a page) the drawings one after
// another are one, the body; on a board each record is one, but lines
// one after another (an outline), and a hairline is a ring by itself.
static void element(struct vg *vg, char kind)
{
	int ring = kind == 'l' && vg->rec_ring && !vg->sheet;
	int join = vg->state.part >= 0 && kind != 't' && !ring &&
		   (vg->sheet || kind == 'l');
	struct vg_elem *e =
		vg->open_elem >= 0 ? &vg->file->elem[vg->open_elem] : NULL;
	size_t now = vg->nsv / SEG_CORNERS;

	if (vg->state.part >= 0 && vg->rb[2] >= vg->rb[0] && vg->state.dark) {
		if (join && e && e->part == vg->state.part) {
			for (int i = 0; i < 4; i++) {
				e->b[i] = i < 2 ? fmin(e->b[i], vg->rb[i]) :
						  fmax(e->b[i], vg->rb[i]);
			}
			e->s1 = now;
		} else {
			struct vg_elem *n = NULL;

			vg->file->elem = more(vg->file->elem,
					      (vg->file->nelem + 1) *
						      sizeof *vg->file->elem);
			n = &vg->file->elem[vg->file->nelem];
			*n = vg->read;
			if (kind != 't') {
				n->size = 0;
			}
			memset(&n->on, 0, sizeof n->on);
			n->piece = vg->state.piece;
			n->part = vg->state.part;
			memcpy(n->b, vg->rb, sizeof vg->rb);
			n->s0 = vg->rec_seg;
			n->s1 = now;
			n->ring = ring;
			vg->open_elem = join ? (long)vg->file->nelem : -1;
			vg->file->nelem++;
		}
	}
	for (int i = 0; i < 4; i++) {
		vg->file->box[i] = i < 2 ? fmin(vg->file->box[i], vg->rb[i]) :
					   fmax(vg->file->box[i], vg->rb[i]);
		vg->rb[i] = i < 2 ? FAR : -FAR;
	}
}

// The segments of a text in the stroke font, its size the capital
// height, pen of it wide: of a negative size, mirrored left for right
// about its point before it turns; each with the glyph it is of.
static void strokes(struct vg *vg, const char *s, double size, double pen,
		    const double *at, double angle, int align)
{
	double along = size < 0 ? -1 : 1; // -1 mirrored.
	double c = cos(angle * PI / HALF_TURN);
	double sn = sin(angle * PI / HALF_TURN);
	double step = NAN; // From a glyph to the next.
	double w = NAN;
	double x = NAN;
	double y = NAN;
	double *sg = NULL;
	size_t n = 0;

	size = fabs(size);
	n = stroke_text(s, size, &sg);
	w = stroke_width(s, size);
	step = STROKE_ADVANCE * size / STROKE_HEIGHT;
	vg->glyph[2] = at[0];
	vg->glyph[3] = at[1];
	vg->glyph[4] = along * c * step;
	vg->glyph[5] = along * sn * step;
	x = at[0] - along * c * w * align / 2;
	y = at[1] - along * sn * w * align / 2;
	for (size_t k = 0; k < n; k++) {
		double a[2];
		double b[2];
		double ax = along * sg[4 * k];
		double bx = along * sg[(4 * k) + 2];
		double gx = along * floor(sg[4 * k] / step) * step;

		vg->glyph[0] = x + gx * c;
		vg->glyph[1] = y + gx * sn;
		a[0] = x + ax * c - sg[(4 * k) + 1] * sn;
		a[1] = y + ax * sn + sg[(4 * k) + 1] * c;
		b[0] = x + bx * c - sg[(4 * k) + 3] * sn;
		b[1] = y + bx * sn + sg[(4 * k) + 3] * c;
		segment(vg, a, b, pen * size / 2);
	}
	free(sg);
}

// A text record, in the pen of the stroke font: its text all after the
// one blank past its numbers, blanks it begins with kept (a search's
// lit text keeps each character in its place by them).
static void text(struct vg *vg, const char *line)
{
	double size = NAN;
	double angle = NAN;
	double at[2] = { NAN, NAN };
	const char *r = line;
	int align = 0;
	int n = 0;

	if (scan(&r, "text %lf %lf %d %lf %lf%n", &size, &angle, &align, &at[0],
		 &at[1], &n) != TEXT_FIELDS ||
	    !n || line[n] != ' ') {
		return;
	}
	n++;
	run(vg);
	vg->read.size = fabs(size);
	vg->read.angle = angle;
	vg->read.x = at[0];
	vg->read.y = at[1];
	vg->read.just = align;
	vg->read.w = stroke_width(line + n, fabs(size));
	strokes(vg, line + n, size, STROKE_PEN, at, angle, align);
}

static void upload(unsigned *buf, const float *p, size_t n)
{
	glGenBuffers(1, buf);
	glBindBuffer(GL_ARRAY_BUFFER, *buf);
	glBufferData(GL_ARRAY_BUFFER, (long)(n * 4), p, GL_STATIC_DRAW);
}

// Uploads the segments just read for their corners to read, each once:
// its ends, then its half width and glyph, then its text's point and
// advance (the first corner's); and the places of the corners in their
// segments, as many as f's.
static void upload_read(struct vg *vg, struct vg_file *f)
{
	size_t n = vg->nsv / SEG_CORNERS;
	float *v = more(NULL, (n * SEG_READ + 1) * sizeof *v);

	for (size_t k = 0; k < n; k++) {
		memcpy(v + (k * SEG_READ),
		       vg->sv + (k * SEG_CORNERS * SEG_ENDS),
		       SEG_ENDS * sizeof *v);
		memcpy(v + (k * SEG_READ) + SEG_ENDS,
		       vg->hc + (k * SEG_CORNERS * SEG_HC), SEG_HC * sizeof *v);
	}
	upload(&f->pbuf, v, n * SEG_READ);
	free(v);
	glGenTextures(1, &f->ptex);
	glBindTexture(GL_TEXTURE_BUFFER, f->ptex);
	glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, f->pbuf);
	glBindTexture(GL_TEXTURE_BUFFER, 0);
	if (vg->nsv > vg->nplace) {
		unsigned char *c = more(NULL, vg->nsv);

		for (size_t i = 0; i < vg->nsv; i++) {
			c[i] = (unsigned char)(i % SEG_CORNERS);
		}
		glDeleteBuffers(1, &vg->place);
		glGenBuffers(1, &vg->place);
		glBindBuffer(GL_ARRAY_BUFFER, vg->place);
		glBufferData(GL_ARRAY_BUFFER, (long)vg->nsv, c, GL_STATIC_DRAW);
		free(c);
		vg->nplace = vg->nsv;
	}
}

void vg_free(struct vg *vg, struct vg_file *f)
{
	if (f->buf || f->sbuf || f->pbuf) {
		glDeleteBuffers(1, &f->buf);
		glDeleteBuffers(1, &f->sbuf);
		glDeleteBuffers(1, &f->hbuf);
		glDeleteBuffers(1, &f->pbuf);
		glDeleteTextures(1, &f->ptex);
	}
	free(f->run);
	free(f->elem);
	free(f->chunk);
	free(f->tri);
	free(f->seg);
	for (size_t i = 0; i < f->nabout; i++) {
		free(f->ref[i]);
		free(f->about[i]);
	}
	free((void *)f->ref);
	free((void *)f->about);
	for (size_t i = 0; i < f->nfree; i++) {
		free(f->free_fault[i]);
	}
	free((void *)f->free_fault);
	free(f->untested);
	free(f->place);
	for (size_t i = 0; i < f->nsource; i++) {
		free(f->source[i].src);
		free(f->source[i].text);
	}
	free(f->source);
	memset(f, 0, sizeof *f);
	// No longer one of the files that name parts.
	for (size_t i = 0; i < vg->nfiles; i++) {
		if (vg->files[i] == f) {
			vg->files[i--] = vg->files[--vg->nfiles];
		}
	}
}

// Starts reading f: no runs, the state of a file's start.
static void start_file(struct vg *vg, struct vg_file *f)
{
	memset(f, 0, sizeof *f);
	vg->file = f;
	vg->sheet = 0;
	vg->npt = vg->nsv = 0;
	vg->open_elem = -1;
	memset(&vg->state, 0, sizeof vg->state);
	vg->state.dark = 1;
	vg->state.part = -1;
	vg->state.net = -1;
	vg->state.piece = -1;
	vg->cur = vg->state;
	memset(&vg->read, 0, sizeof vg->read);
	vg->read.source = -1;
	for (int i = 0; i < 4; i++) {
		f->box[i] = vg->rb[i] = i < 2 ? FAR : -FAR;
	}
}

// Room in the file read for what it says of part p.
static void about_room(struct vg *vg, int p)
{
	struct vg_file *f = vg->file;
	size_t n = (size_t)p + 1;

	if (n <= f->nabout) {
		return;
	}
	f->ref = (char **)more((void *)f->ref, n * sizeof *f->ref);
	f->about = (char **)more((void *)f->about, n * sizeof *f->about);
	for (size_t i = f->nabout; i < n; i++) {
		f->ref[i] = f->about[i] = NULL;
	}
	f->nabout = n;
}

// The index of the part of a part record, s the text after "part ":
// NAME [REF], the name keying the part, its designator kept; cuts s at
// its name.
static int part_record(struct vg *vg, char *s)
{
	char *r = s + strcspn(s, " ");
	int p = 0;

	if (*r) {
		*r++ = 0;
	}
	r[strcspn(r, " ")] = 0;
	p = vg_part(vg, s);
	about_room(vg, p);
	if (*r && !vg->file->ref[p]) {
		vg->file->ref[p] = copy(r);
	}
	return p;
}

// A field record, s the text after "field ": NAME KEY TEXT, the line
// KEY TEXT added to the part's.
static void field_record(struct vg *vg, char *s)
{
	char *t = s + strcspn(s, " ");
	char **a = NULL;
	size_t n = 0;
	size_t m = 0;
	int p = 0;

	if (!*t || !t[1]) {
		return;
	}
	*t++ = 0;
	p = vg_part(vg, s);
	about_room(vg, p);
	a = &vg->file->about[p];
	n = *a ? strlen(*a) : 0;
	m = strlen(t);
	*a = more(*a, n + m + 2);
	if (n) {
		(*a)[n++] = '\n';
	}
	memcpy(*a + n, t, m + 1);
}

void vg_about(const struct vg *vg, int part, const char **ref,
	      const char **fields)
{
	*ref = *fields = NULL;
	for (size_t i = 0; part >= 0 && i < vg->nfiles; i++) {
		const struct vg_file *f = vg->files[i];

		if ((size_t)part >= f->nabout) {
			continue;
		}
		if (!*ref) {
			*ref = f->ref[part];
		}
		if (!*fields) {
			*fields = f->about[part];
		}
	}
}

int vg_untested(const struct vg *vg, int part)
{
	static const char key[] = "untested ";
	const char *ref = NULL;
	const char *fields = NULL;

	vg_about(vg, part, &ref, &fields);
	for (const char *a = fields; a && *a; a += strcspn(a, "\n")) {
		a += *a == '\n';
		if (!strncmp(a, key, sizeof key - 1)) {
			return 1;
		}
	}
	return 0;
}

// A fault record: of a place, a ring there and its text by it; of
// none, its text kept for the viewer to tell.  A warning record is
// drawn alike, of its own state, and not counted.
static void fault_record(struct vg *vg, char *line)
{
	struct vg_file *f = vg->file;
	double at[2] = { NAN, NAN };
	const char *r = line;
	int warning = line[0] == 'w';
	int n = 0;

	if (!warning) {
		f->nfault++;
	}
	if (!warning && starts(line, "fault - - ")) {
		f->free_fault = more((void *)f->free_fault,
				     (f->nfree + 1) * sizeof *f->free_fault);
		f->free_fault[f->nfree++] =
			xstrdup(line + strlen("fault - - "));
		return;
	}
	if (scan(&r, warning ? "warning %lf %lf %n" : "fault %lf %lf %n",
		 &at[0], &at[1], &n) != 2 ||
	    !n) {
		return;
	}
	vg->state.fault = warning ? VG_WARNING : VG_FAULT;
	run(vg);
	for (int k = 0; k < FAULT_SIDES; k++) {
		double a = 2 * PI * k / FAULT_SIDES;
		double b = 2 * PI * (k + 1) / FAULT_SIDES;
		const double p[2] = { at[0] + (FAULT_RING * cos(a)),
				      at[1] + (FAULT_RING * sin(a)) };
		const double q[2] = { at[0] + (FAULT_RING * cos(b)),
				      at[1] + (FAULT_RING * sin(b)) };

		segment(vg, p, q, FAULT_LW / 2);
	}
	at[0] += FAULT_RING + 1;
	at[1] -= FAULT_PT / 2;
	strokes(vg, line + n, FAULT_PT, STROKE_PEN, at, 0, 0);
	vg->state.fault = 0;
}

// A part record of a sheet opens a place of the part, not yet said; the
// end of a part ends it.
static void open_place(struct vg *vg)
{
	struct vg_file *f = vg->file;

	vg->read.label = 0;
	vg->read.source = -1;
	vg->state.piece = -1;
	if (!vg->sheet || vg->state.part < 0) {
		return;
	}
	f->place = more(f->place, (f->nplace + 1) * sizeof *f->place);
	memset(&f->place[f->nplace], 0, sizeof *f->place);
	f->place[f->nplace].part = vg->state.part;
	vg->state.piece = (int)f->nplace++;
}

// What a board draws next is of a statement, or the designator of the
// part open, src its FILE:LINE, where it stands not yet said.
static struct vg_source *open_source(struct vg *vg, const char *src)
{
	struct vg_file *f = vg->file;
	struct vg_source *s = NULL;

	f->source = more(f->source, (f->nsource + 1) * sizeof *f->source);
	s = &f->source[f->nsource];
	memset(s, 0, sizeof *s);
	s->part = vg->state.part;
	s->place = -1;
	s->src = xstrdup(src);
	vg->state.piece = (int)f->nsource++;
	return s;
}

// A label record of a place of a part on a sheet: the text records after
// it, to the next or the end of the part, are the label.
static void label_record(struct vg *vg, const char *line)
{
	static const char *const justs[] = { "left", "middle", "right" };
	struct vg_file *f = vg->file;
	struct vg_source *s = NULL;
	char kind[4];
	char just[8];
	double x = 0;
	double y = 0;
	int n = 0;
	int j = 0;

	if (!vg->sheet || vg->state.part < 0 || vg->state.piece < 0 ||
	    sscanf(line, "label %3s %lf %lf %7s %n", kind, &x, &y, just, &n) !=
		    4 ||
	    !n || !line[n] || (strcmp(kind, "ref") && strcmp(kind, "val"))) {
		return;
	}
	while (j < 3 && strcmp(just, justs[j]) != 0) {
		j++;
	}
	if (j == 3) {
		return;
	}
	f->source = more(f->source, (f->nsource + 1) * sizeof *f->source);
	s = &f->source[f->nsource];
	memset(s, 0, sizeof *s);
	s->part = vg->state.part;
	s->place = vg->state.piece;
	s->val = kind[0] == 'v';
	s->just = j;
	s->x = x;
	s->y = y;
	s->src = xstrdup(line + n);
	vg->read.source = (int)f->nsource++;
}

// The records of the statements and designators of a board, and of the
// statements of a sheet: a source record opens a statement or with none
// after it ends it; a words record says where its text stands; a ref
// record of a board where the designator does.
static void source_record(struct vg *vg, const char *line)
{
	struct vg_source *s = NULL;
	double x = 0;
	double y = 0;
	int rot = 0;
	int n = 0;

	if (starts(line, "ref ")) {
		if (!vg->sheet && vg->state.part >= 0 &&
		    sscanf(line, "ref %lf %lf %d%n", &x, &y, &rot, &n) == 3 &&
		    line[n] == ' ') {
			s = open_source(vg, line + n + 1);
		}
	} else if (vg->state.part >= 0) {
		return;
	} else if (starts(line, "source ")) {
		(void)open_source(vg, line + strlen("source "));
	} else if (!strcmp(line, "source")) {
		vg->state.piece = -1;
	} else if (vg->state.piece >= 0 &&
		   sscanf(line, "words %lf %lf %d%n", &x, &y, &rot, &n) == 3 &&
		   line[n] == ' ') {
		s = &vg->file->source[vg->state.piece];
		free(s->text);
		s->text = xstrdup(line + n + 1);
	}
	if (s) {
		s->x = x;
		s->y = y;
		s->rot = rot;
	}
}

// Of a place of a part open: its box (a name record), where the source
// has it (a place record), and the end of a pin (a pin record).
static void place_record(struct vg *vg, const char *line)
{
	struct vg_place_rec *p = NULL;

	if (vg->state.piece < 0) {
		return;
	}
	p = &vg->file->place[vg->state.piece];
	if (starts(line, "name ")) {
		(void)sscanf(line, "name %*s %lf %lf %lf %lf", &p->box[0],
			     &p->box[1], &p->box[2], &p->box[3]);
	} else if (starts(line, "pin ")) {
		(void)sscanf(line, "pin %*s %lf %lf", &vg->read.pin[0],
			     &vg->read.pin[1]);
	} else if (sscanf(line, "place %63s %lf %lf %d %d %4s %31s", p->ref,
			  &p->x, &p->y, &p->rot, &p->mirror, p->sides,
			  p->unit) >= 6) {
		p->said = 1;
		vg->read.label = 1;
	}
}

// A record that sets the state (or a text, drawn as it is read).
static void state_record(struct vg *vg, char *line)
{
	char kind = line[0];

	if (starts(line, "layer ")) {
		vg->file->side = starts(line, "layer F.") ? 1 :
				 starts(line, "layer B.") ? -1 :
							    0;
	} else if (starts(line, "source") || starts(line, "words ") ||
		   starts(line, "ref ")) {
		source_record(vg, line);
	} else if (starts(line, "page ")) {
		vg->sheet = 1;
		vg->state.frame = 1;
		(void)sscanf(line, "page %*s %*s %d", &vg->file->page);
	} else if (!strcmp(line, "dark") || !strcmp(line, "clear")) {
		vg->state.dark = kind == 'd';
	} else if (!strcmp(line, "gray") || !strcmp(line, "ink")) {
		vg->state.gray = kind == 'g';
	} else if (!strcmp(line, "covered") || !strcmp(line, "open")) {
		vg->state.covered = kind == 'c';
	} else if (starts(line, "zone ") || !strcmp(line, "end")) {
		vg->state.zone = kind == 'z';
	} else if (starts(line, "part")) {
		vg->state.part =
			line[4] ? part_record(vg, line + strlen("part ")) : -1;
		vg->state.frame = 0;
		vg->open_elem = -1;
		open_place(vg);
	} else if (starts(line, "label ")) {
		label_record(vg, line);
	} else if (starts(line, "name ") || starts(line, "pin ") ||
		   starts(line, "place ")) {
		place_record(vg, line);
	} else if (starts(line, "field ")) {
		field_record(vg, line + strlen("field "));
	} else if (starts(line, "net") && (!line[3] || line[3] == ' ')) {
		vg->state.net = line[3] ? vg_net_record(vg, line + 4) : -1;
		vg->state.frame = 0;
	} else if (starts(line, "fault ") || starts(line, "warning ")) {
		fault_record(vg, line);
	} else if (starts(line, "untested ") && !vg->file->untested) {
		vg->file->untested = xstrdup(line + strlen("untested "));
	} else if (starts(line, "text ")) {
		vg->state.text = 1;
		vg->rec_seg = vg->nsv / SEG_CORNERS;
		vg->rec_ring = 0;
		text(vg, line);
		vg->state.text = 0;
		element(vg, 't');
		if (!vg->sheet && vg->state.part >= 0) {
			vg->state.piece = -1; // The designator is drawn.
		}
	}
}

// The numbers of s into *xy, with room for *cap; returns their number.
static int numbers(const char *s, double **xy, size_t *cap)
{
	char *end = NULL;
	double v = NAN;
	int n = 0;

	while ((v = strtod(s, &end)), end != s) {
		if ((size_t)n + 1 > *cap) {
			*cap = *cap ? 2 * *cap : XY_ROOM;
			*xy = more(*xy, *cap * sizeof **xy);
		}
		(*xy)[n++] = v;
		s = end;
	}
	return n;
}

// A polygon of n numbers: its triangles, a rim of a pixel along its edge
// (for the edge the smoothness of a stroke; the box stays the
// polygon's), and a zone's outline, for drawing the zones as outlines.
static void poly_record(struct vg *vg, const double *xy, int n)
{
	double keep[4];

	polygon(vg, xy, n / 2);
	memcpy(keep, vg->rb, sizeof keep);
	for (int k = 0; k < n; k += 2) {
		segment(vg, &xy[k], &xy[(k + 2) % n], RIM);
	}
	memcpy(vg->rb, keep, sizeof keep);
	vg->state.edge = vg->state.zone && vg->state.dark;
	run(vg);
	for (int k = 0; vg->state.edge && k < n; k += 2) {
		segment(vg, &xy[k], &xy[(k + 2) % n], HAIR);
	}
	vg->state.edge = 0;
}

// A disk, line or poly record, with room *xy for its numbers.
static void drawing(struct vg *vg, const char *line, double via, double **xy,
		    size_t *cap)
{
	char kind = line[0];
	char *s = NULL;
	double w = 0;
	int n = 0;

	w = kind == 'l' ? strtod(line + 4, &s) : 0;
	n = numbers(kind == 'l' ? s : line + 4, xy, cap);
	vg->state.via = kind == 'd' && n == 3 && (*xy)[2] <= via;
	run(vg);
	vg->rec_seg = vg->nsv / SEG_CORNERS;
	vg->rec_ring = !(w > 0) || vg->hair;
	if (kind == 'd' && n == 3) {
		segment(vg, *xy, *xy, (*xy)[2]);
	} else if (kind == 'l') {
		for (int k = 2; k + 1 < n || k == 2; k += 2) {
			segment(vg, &(*xy)[k - 2], &(*xy)[k < n ? k : 0],
				w > 0 && !vg->hair ? w / 2 : HAIR);
		}
	} else if (n / 2 >= 3) {
		poly_record(vg, *xy, n);
	}
	element(vg, kind);
}

// Keeps the triangles and the segments of f off the GPU too, a segment
// by the ends and the half width of its first corner.
// The chunk of f open, its box grown by the box b and its reach by px;
// a new one, of the kind seg, from the corner first, if none is open
// (of the run, whose chunks are from c0), it is of the other kind or
// holds CHUNK_MOST, or it would grow past most across.  The corners, n
// of them, are added to it.
static void chunk_add(struct vg_file *f, size_t c0, int seg, int first, int n,
		      const float b[4], float px, double most)
{
	struct vg_chunk *c = f->nchunk > c0 ? &f->chunk[f->nchunk - 1] : NULL;
	int open = c && c->seg == seg && c->first + c->count == first &&
		   c->count < CHUNK_MOST * n;

	if (open && fmax(c->b[2], b[2]) - fmin(c->b[0], b[0]) <= most &&
	    fmax(c->b[3], b[3]) - fmin(c->b[1], b[1]) <= most) {
		for (int i = 0; i < 2; i++) {
			c->b[i] = fminf(c->b[i], b[i]);
			c->b[i + 2] = fmaxf(c->b[i + 2], b[i + 2]);
		}
		c->px = fmaxf(c->px, px);
		c->count += n;
		return;
	}
	f->chunk = more(f->chunk, (f->nchunk + 1) * sizeof *f->chunk);
	c = &f->chunk[f->nchunk++];
	c->first = first;
	c->count = n;
	c->seg = seg;
	memcpy(c->b, b, sizeof c->b);
	c->px = px;
}

// The chunks of the runs of f, from its points as read: each run's
// triangles, then its segments, in runs of CHUNK_MOST at most, each
// within a share of the file's box across (CHUNK_SHARE).
static void chunks(struct vg_file *f)
{
	double most = fmax(f->box[2] - f->box[0], f->box[3] - f->box[1]) /
		      CHUNK_SHARE;

	for (size_t i = 0; i < f->nrun; i++) {
		struct vg_run *r = &f->run[i];

		r->c0 = (int)f->nchunk;
		for (int k = r->first; k < r->first + r->count; k += 3) {
			const float *p = f->tri + (2 * (size_t)k);
			float b[4] = { p[0], p[1], p[0], p[1] };

			for (int j = 1; j < 3; j++) {
				b[0] = fminf(b[0], p[2 * j]);
				b[1] = fminf(b[1], p[(2 * j) + 1]);
				b[2] = fmaxf(b[2], p[2 * j]);
				b[3] = fmaxf(b[3], p[(2 * j) + 1]);
			}
			chunk_add(f, (size_t)r->c0, 0, k, 3, b, 0, most);
		}
		for (int k = r->sfirst; k < r->sfirst + r->scount;
		     k += SEG_CORNERS) {
			const float *q =
				f->seg + ((size_t)(k / SEG_CORNERS) * SEG_KEPT);
			float hw = q[SEG_ENDS] > 0 ? q[SEG_ENDS] : 0;
			float b[4] = { fminf(q[0], q[2]) - hw,
				       fminf(q[1], q[3]) - hw,
				       fmaxf(q[0], q[2]) + hw,
				       fmaxf(q[1], q[3]) + hw };

			chunk_add(f, (size_t)r->c0, 1, k, SEG_CORNERS, b,
				  q[SEG_ENDS] < 0 ? -q[SEG_ENDS] : 0, most);
		}
		r->c1 = (int)f->nchunk;
	}
}

static void keep(struct vg *vg, struct vg_file *f)
{
	f->tri = more(NULL, (vg->npt + 1) * sizeof *f->tri);
	if (vg->npt) { // None, and there is no room yet to copy from.
		memcpy(f->tri, vg->pt, vg->npt * sizeof *f->tri);
	}
	f->seg = more(NULL, (f->nseg * SEG_KEPT + 1) * sizeof *f->seg);
	for (size_t k = 0; k < f->nseg; k++) {
		size_t c = k * SEG_CORNERS;

		memcpy(f->seg + (k * SEG_KEPT), vg->sv + (c * SEG_ENDS),
		       SEG_ENDS * sizeof *f->seg);
		f->seg[(k * SEG_KEPT) + SEG_ENDS] = vg->hc[c * SEG_HC];
	}
}

// Counts line, a record, if vec(5) does not know it, keeping the word
// of the first: a newer writer's, which a reader passes over.
static void unknown(struct vg *vg, const char *line)
{
	static const char *const word[] = {
		"layer",  "dark",    "clear",	 "gray",   "ink",   "disk",
		"line",	  "poly",    "text",	 "page",   "name",  "zone",
		"end",	  "part",    "field",	 "net",	   "pin",   "flag",
		"wire",	  "path",    "note",	 "layout", "about", "fault",
		"source", "warning", "untested", "paper",  "place", "words",
		"ref",	  "label",   "covered",	 "open"
	};
	size_t n = strcspn(line, " ");
	size_t i = 0;

	if (!n || line[0] == '#') {
		return;
	}
	while (i < sizeof word / sizeof *word &&
	       (strlen(word[i]) != n || strncmp(line, word[i], n) != 0)) {
		i++;
	}
	if (i < sizeof word / sizeof *word) {
		return;
	}
	if (!vg->unknown++) {
		n = n < VG_WORD_LEN - 1 ? n : VG_WORD_LEN - 1;
		for (i = 0; i < n; i++) {
			unsigned char c = (unsigned char)line[i];

			vg->unknown_word[i] = c > ' ' && c < 0x7f ? (char)c :
								    '?';
		}
		vg->unknown_word[n] = 0;
	}
}

void vg_unknown(struct vg *vg, const char *path)
{
	if (vg->unknown) {
		(void)fprintf(stderr,
			      "%s: %zu record%s not known, passed over "
			      "(the first: %s)\n",
			      path, vg->unknown, vg->unknown == 1 ? "" : "s",
			      vg->unknown_word);
	}
	vg->unknown = 0;
}

void vg_load_stream(struct vg *vg, struct vg_file *f, FILE *in, double via)
{
	char *line = NULL;
	size_t cap = 0;
	size_t capxy = 0;
	double *xy = NULL;

	start_file(vg, f);
	while (get_line(&line, &cap, in) > 0) {
		line[strcspn(line, "\n")] = 0;
		unknown(vg, line);
		state_record(vg, line);
		if (starts(line, "disk ") || starts(line, "line ") ||
		    starts(line, "poly ")) {
			drawing(vg, line, via, &xy, &capxy);
		}
	}
	vg->state.part = -2; // No run is of this state: the open one ends.
	run(vg);
	upload(&f->buf, vg->pt, vg->npt);
	if (vg->sh[1].prog && vg->nsv / SEG_CORNERS <= vg->most_read) {
		upload_read(vg, f);
	} else {
		upload(&f->sbuf, vg->sv, vg->nsv * SEG_ENDS);
		upload(&f->hbuf, vg->hc, vg->nsv * SEG_HC);
	}
	f->ntri = vg->npt / TRI_FLOATS;
	f->nseg = vg->nsv / SEG_CORNERS;
	keep(vg, f);
	chunks(f);
	if ((f->nelem || f->nabout || f->nsource) && vg->nfiles < VG_FILES) {
		vg->files[vg->nfiles++] = f; // It names parts or statements.
	}
	free(line);
	free(xy);
}

void vg_layer(const char *path, char *name, size_t size)
{
	FILE *in = fopen(path, "r");

	*name = 0;
	if (in) {
		vg_layer_stream(in, name, size);
		(void)fclose(in);
	}
}

void vg_layer_stream(FILE *in, char *name, size_t size)
{
	char buf[LINE_LEN];

	*name = 0;
	while (in && fgets(buf, sizeof buf, in)) {
		if (starts(buf, "layer ")) {
			const char *s = buf + strlen("layer ");
			size_t n = strcspn(s, " \n");

			n = n < size ? n : size - 1;
			memcpy(name, s, n);
			name[n] = 0;
			break;
		}
		if (starts(buf, "disk ") || starts(buf, "line ") ||
		    starts(buf, "poly ") || starts(buf, "text ")) {
			break; // A drawing: the layer comes before.
		}
	}
}

// The shader of the segments: the vertex places a corner of the quad a
// pixel past the half width (at least half a pixel); the fragment takes
// its coverage from its distance to the segment, its place (p) the
// vertex's pixels interpolated, not gl_FragCoord, which a framebuffer
// of its own counts from the other edge on some drivers, fainter for a line
// thinner than a pixel (unless vg_solid); a half width below 0 is in
// pixels, the same at every zoom: a hairline.  Fitted to the pixels
// (fit; vecgl.h), a line (1) takes a whole width and ends on the grid of
// the pixels, their middles for an odd width; a text (2) takes the wider
// pen a quarter of a pixel later, so as not to look bold, and its point
// goes to that grid, each glyph a whole advance from it, and in the
// glyph the columns of the font, narrowed to leave a pixel before the
// next glyph, and its rows go to whole pixels (font: the advance, the
// first column and the columns' span, in steps of the font's grid),
// turned as its part is (spin, the cosine and the sine).  A
// column midway between two pixels goes to the outer, the middle column
// to the left (col), whatever the rounding of the numbers.
// Its inputs, each corner's own (vs_own) or, read by the corner from
// its segment's, the k-th, its place in it its own (vs_read).
static const char *const vs_own = "#version 120\n"
				  "attribute vec4 seg, hc, txt;\n"
				  "float corner;\n"
				  "void fetch() {\n"
				  "  corner = hc.y;\n"
				  "}\n";
static const char *const vs_read =
	"#version 120\n"
	"#extension GL_EXT_gpu_shader4 : require\n"
	"attribute float place;\n"
	"uniform samplerBuffer segs;\n"
	"vec4 seg, hc, txt;\n"
	"float corner;\n"
	"void fetch() {\n"
	"  int k = gl_VertexID / 6;\n"
	"  seg = texelFetchBuffer(segs, 3 * k);\n"
	"  hc = texelFetchBuffer(segs, 3 * k + 1);\n"
	"  txt = texelFetchBuffer(segs, 3 * k + 2);\n"
	"  corner = place;\n"
	"}\n";
static const char *const vs =
	"uniform vec2 view;\n"
	"uniform vec3 font;\n"
	"uniform vec2 spin;\n"
	"uniform float zoom, solid, fit;\n"
	"varying vec2 a, b, p;\n"
	"varying float hw, fade;\n"
	"float col(float t, float m) {\n"
	"  return floor(t + (t > m ? 0.51 : 0.49));\n"
	"}\n"
	"void main() {\n"
	"  fetch();\n"
	"  vec4 A = gl_ModelViewProjectionMatrix * vec4(seg.xy, 0.0, 1.0);\n"
	"  vec4 B = gl_ModelViewProjectionMatrix * vec4(seg.zw, 0.0, 1.0);\n"
	"  a = (A.xy * 0.5 + 0.5) * view;\n"
	"  b = (B.xy * 0.5 + 0.5) * view;\n"
	"  float w = hc.x < 0.0 ? -2.0 * hc.x : 2.0 * hc.x * zoom, l, e;\n"
	"  float adv = floor(length(txt.zw) * zoom + 0.5);\n"
	"  fade = max(min(w, 1.0), solid);\n"
	"  if (fit > 1.5 ? adv >= 4.0 : fit > 0.5 && hc.x > 0.0) {\n"
	"    if (a != b) w = max(floor(w + (fit > 1.5 ? 0.25 : 0.5)), 1.0);\n"
	"    float h = a != b ? 0.5 * mod(w, 2.0) : 0.5;\n"
	"    if (fit > 1.5) {\n"
	"      float u = length(txt.zw) * zoom / font.x;\n"
	"      float sp = min(floor(font.z * u + 0.5), adv - w - 1.0);\n"
	"      float s = sp / (font.z * u), m = 0.5 * sp + 0.25;\n"
	"      vec2 d = normalize(txt.zw), n = vec2(-d.y, d.x);\n"
	"      vec2 D = vec2(spin.x * d.x - spin.y * d.y, spin.y * d.x + spin.x * d.y);\n"
	"      vec2 N = vec2(-D.y, D.x);\n"
	"      vec2 la = (seg.xy - hc.zw) * zoom, lb = (seg.zw - hc.zw) * zoom;\n"
	"      vec4 O = gl_ModelViewProjectionMatrix * vec4(txt.xy, 0.0, 1.0);\n"
	"      vec2 o = floor((O.xy * 0.5 + 0.5) * view - h + 0.5) + h;\n"
	"      o += D * floor(dot(hc.zw - txt.xy, txt.zw) / dot(txt.zw, txt.zw) * adv + 0.49);\n"
	"      a = o + D * col((dot(la, d) - font.y * u) * s, m) + N * floor(dot(la, n) + 0.5);\n"
	"      b = o + D * col((dot(lb, d) - font.y * u) * s, m) + N * floor(dot(lb, n) + 0.5);\n"
	"    } else {\n"
	"      a = floor(a - h + 0.5) + h;\n"
	"      b = floor(b - h + 0.5) + h;\n"
	"    }\n"
	"  }\n"
	"  l = length(b - a);\n"
	"  hw = max(w, 1.0) * 0.5;\n"
	"  e = hw + 1.0;\n"
	"  vec2 u = l > 0.0 ? (b - a) / l : vec2(1.0, 0.0), n = vec2(-u.y, u.x);\n"
	"  int c = int(corner + 0.5);\n"
	"  vec2 q = (c == 0 || c == 3 || c == 5) ? a - u * e : b + u * e;\n"
	"  q += (c == 0 || c == 1 || c == 3) ? -n * e : n * e;\n"
	"  p = q;\n"
	"  gl_Position = vec4(q / view * 2.0 - 1.0, A.z, 1.0);\n"
	"  gl_FrontColor = gl_Color;\n"
	"}\n";
static const char *const fs =
	"#version 120\n"
	"uniform float brighter;\n"
	"varying vec2 a, b, p;\n"
	"varying float hw, fade;\n"
	"void main() {\n"
	"  vec2 d = b - a;\n"
	"  float l = dot(d, d);\n"
	"  float t = l > 0.0 ? clamp(dot(p - a, d) / l, 0.0, 1.0) : 0.0;\n"
	"  float r = length(p - a - t * d);\n"
	"  float c = clamp(hw + 0.5 - r, 0.0, 1.0);\n"
	"  if (c <= 0.0) discard;\n"
	"  float a = gl_Color.a * c * fade;\n"
	"  gl_FragColor = brighter > 0.0 ? vec4(gl_Color.rgb * a, a) :\n"
	"                                  vec4(gl_Color.rgb, a);\n"
	"}\n";

// Whether the shader of kind from n sources src compiles, attached to
// prog if so.
static int shader(unsigned prog, GLenum kind, int n, const char *const *src)
{
	GLuint sh = glCreateShader(kind);
	GLint ok = 0;

	glShaderSource(sh, n, src, NULL);
	glCompileShader(sh);
	glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
	if (ok) {
		glAttachShader(prog, sh);
	}
	glDeleteShader(sh);
	return ok;
}

// Draws n spans of corners of segments, each count[i] from first[i]:
// of file f, as the viewer draws (its text fitted as text); or with no
// file those just made in the room of a file being read, in pixels, a
// text over the drawing, fitted and whole.
static void segment_spans(struct vg *vg, const struct vg_file *f,
			  const int *first, const int *count, int n, int text)
{
	size_t stride = SEG_HC * sizeof(float);
	uintptr_t hc = f ? 0 : (uintptr_t)vg->hc;
	int read = f && f->ptex;
	const struct vg_shader *sh = &vg->sh[read];

	glUseProgram(sh->prog);
	glUniform2f(sh->u_view, (float)vg->w, (float)vg->h);
	glUniform1f(sh->u_zoom, f ? (float)vg->zoom : 1);
	glUniform1f(sh->u_solid, f ? (float)vg->solid : 1);
	glUniform1f(sh->u_brighter, f ? (float)vg->brighter : 0);
	glUniform2f(sh->u_spin, (float)((1 - (vg->spin & 1)) * (1 - vg->spin)),
		    (float)((vg->spin & 1) * (2 - vg->spin)));
	glUniform1f(sh->u_fit, f ? (float)(vg->fit * (1 + text)) : 2);
	if (f && vg->brighter) {
		glBlendEquation(GL_MAX);
	}
	if (read) { // The places of the corners, at the attribute 0.
		glActiveTexture(GL_TEXTURE0 + SEG_UNIT);
		glBindTexture(GL_TEXTURE_BUFFER, f->ptex);
		glActiveTexture(GL_TEXTURE0);
		glEnableVertexAttribArray(0);
		glBindBuffer(GL_ARRAY_BUFFER, vg->place);
		glVertexAttribPointer(0, 1, GL_UNSIGNED_BYTE, GL_FALSE, 0,
				      NULL);
		glMultiDrawArrays(GL_TRIANGLES, first, count, n);
		glDisableVertexAttribArray(0);
		glActiveTexture(GL_TEXTURE0 + SEG_UNIT);
		glBindTexture(GL_TEXTURE_BUFFER, 0);
		glActiveTexture(GL_TEXTURE0);
		glBlendEquation(GL_FUNC_ADD);
		glUseProgram(0);
		return;
	}
	glEnableVertexAttribArray((GLuint)sh->a_seg);
	glEnableVertexAttribArray((GLuint)sh->a_hc);
	glEnableVertexAttribArray((GLuint)sh->a_txt);
	glBindBuffer(GL_ARRAY_BUFFER, f ? f->sbuf : 0);
	glVertexAttribPointer((GLuint)sh->a_seg, SEG_ENDS, GL_FLOAT, GL_FALSE,
			      0, f ? NULL : vg->sv);
	glBindBuffer(GL_ARRAY_BUFFER, f ? f->hbuf : 0);
	glVertexAttribPointer((GLuint)sh->a_hc, 4, GL_FLOAT, GL_FALSE,
			      (GLsizei)stride, (const void *)hc);
	glVertexAttribPointer((GLuint)sh->a_txt, 4, GL_FLOAT, GL_FALSE,
			      (GLsizei)stride,
			      (const void *)(hc + (SEG_TEXT * sizeof(float))));
	if (f) {
		glMultiDrawArrays(GL_TRIANGLES, first, count, n);
	} else {
		// From arrays of the client, one span, by itself: Mesa's gallium
		// (nouveau) copies a wrong range of them for glMultiDrawArrays
		// and reads past their end.
		glDrawArrays(GL_TRIANGLES, first[0], count[0]);
	}
	glBlendEquation(GL_FUNC_ADD);
	glDisableVertexAttribArray((GLuint)sh->a_seg);
	glDisableVertexAttribArray((GLuint)sh->a_hc);
	glDisableVertexAttribArray((GLuint)sh->a_txt);
	glUseProgram(0);
}

// Draws count corners of segments from the first, as segment_spans.
static void segments(struct vg *vg, const struct vg_file *f, int first,
		     int count, int text)
{
	segment_spans(vg, f, &first, &count, 1, text);
}

// Quarter turns counterclockwise of the offset (x, y), q of them.
static void quarters(int q, double x, double y, double r[2])
{
	for (q &= 3; q; q--) {
		double t = x;

		x = -y;
		y = t;
	}
	r[0] = x;
	r[1] = y;
}

void vg_turned(const struct vg_turn *on, const double p[2], double r[2])
{
	quarters(on->q, p[0] - on->o[0], p[1] - on->o[1], r);
	r[0] += on->t[0];
	r[1] += on->t[1];
}

void vg_unturned(const struct vg_turn *on, const double p[2], double r[2])
{
	quarters(-on->q, p[0] - on->t[0], p[1] - on->t[1], r);
	r[0] += on->o[0];
	r[1] += on->o[1];
}

int vg_turns(const struct vg_turn *on)
{
	return on->q || on->o[0] != on->t[0] || on->o[1] != on->t[1];
}

// The n points p from how they were shown to how they show by on.
static void turn_points(float *p, size_t n, const struct vg_turn *was,
			const struct vg_turn *on)
{
	for (size_t i = 0; i < n; i++) {
		double a[2] = { p[2 * i], p[(2 * i) + 1] };

		vg_unturned(was, a, a);
		vg_turned(on, a, a);
		p[2 * i] = (float)a[0];
		p[(2 * i) + 1] = (float)a[1];
	}
}

// The segments of f kept off the GPU from s0 to s1, the same.
static void turn_segs(struct vg_file *f, size_t s0, size_t s1,
		      const struct vg_turn *was, const struct vg_turn *on)
{
	for (size_t k = s0; k < s1; k++) {
		turn_points(f->seg + (k * SEG_KEPT), 2, was, on);
	}
}

// The box b turned by fn.
static void turn_box(double b[4], const struct vg_turn *on,
		     void (*fn)(const struct vg_turn *, const double *,
				double *))
{
	double p[2];
	double q[2];

	fn(on, b, p);
	fn(on, b + 2, q);
	for (int i = 0; i < 2; i++) {
		b[i] = fmin(p[i], q[i]);
		b[i + 2] = fmax(p[i], q[i]);
	}
}

int vg_same_turn(const struct vg_turn *a, const struct vg_turn *b)
{
	return a->q == b->q && same(a->o, b->o) && same(a->t, b->t);
}

void vg_turn_part(const struct vg *vg, struct vg_file *f, int part, int piece,
		  const struct vg_turn *on)
{
	int own = piece >= 0 && (size_t)piece < f->nsource &&
		  f->source[piece].part == part && f->source[piece].place < 0;
	int lone = 0;

	if (own) {
		f->source[piece].on = *on;
	} else if (piece >= 0 && (size_t)piece < f->nplace &&
		   f->place[piece].part == part) {
		f->place[piece].on = *on;
	}
	for (size_t i = 0; i < f->nrun; i++) {
		struct vg_run *r = &f->run[i];

		if (r->part != part || r->piece != piece ||
		    vg_same_turn(&r->on, on)) {
			continue;
		}
		// A text's segments are its element's, but of no part.
		if (!r->text || part < 0) {
			turn_points(f->tri + (2 * (size_t)r->first),
				    (size_t)r->count, &r->on, on);
			turn_segs(f, (size_t)r->sfirst / SEG_CORNERS,
				  (size_t)(r->sfirst + r->scount) / SEG_CORNERS,
				  &r->on, on);
		}
		r->on = *on;
	}
	for (size_t i = 0; i < f->nelem; i++) {
		struct vg_elem *e = &f->elem[i];
		struct vg_turn to = *on;

		if (e->part != part || e->piece != piece) {
			continue;
		}
		turn_box(e->b, &e->on, vg_unturned);
		if (e->source >= 0 && vg_turns(&f->source[e->source].on)) {
			to = f->source[e->source].on; // Its own move.
			lone = 1;
		} else if (e->size > 0 && on->q && !own &&
			   (!vg->viewer->text_turn ||
			    !vg->viewer->text_turn(f, e, on, &to))) {
			to.q = 0; // Upright, its middle turned.
			to.o[0] = (e->b[0] + e->b[2]) / 2;
			to.o[1] = (e->b[1] + e->b[3]) / 2;
			vg_turned(on, to.o, to.t);
		}
		if (e->size > 0) {
			turn_segs(f, e->s0, e->s1, &e->on, &to);
		}
		turn_box(e->b, &to, vg_turned);
		e->on = to;
	}
	for (size_t i = 0; i < f->nrun; i++) {
		struct vg_run *r = &f->run[i];

		if (r->part == part && r->piece == piece && r->text) {
			r->lone = lone;
		}
	}
}

void vg_label_shift(const struct vg_file *f, int k, double d[2])
{
	double a[4] = { FAR, FAR, -FAR, -FAR };
	double b[4] = { FAR, FAR, -FAR, -FAR };

	d[0] = d[1] = 0;
	for (size_t i = 0; i < f->nelem; i++) {
		const struct vg_elem *e = &f->elem[i];
		double u[4];

		if (e->source != k) {
			continue;
		}
		memcpy(u, e->b, sizeof u);
		turn_box(u, &e->on, vg_unturned);
		for (int j = 0; j < 2; j++) {
			a[j] = fmin(a[j], u[j]);
			a[j + 2] = fmax(a[j + 2], u[j + 2]);
			b[j] = fmin(b[j], e->b[j]);
			b[j + 2] = fmax(b[j + 2], e->b[j + 2]);
		}
	}
	if (b[2] >= b[0]) {
		d[0] = ((b[0] + b[2]) - (a[0] + a[2])) / 2;
		d[1] = ((b[1] + b[3]) - (a[1] + a[3])) / 2;
	}
}

// Draws of f the triangles from first, count of their corners, and the
// segments from sfirst, scount of theirs, as on shows them.
static void draw_at(struct vg *vg, const struct vg_file *f,
		    const struct vg_run *r, int sfirst, int scount,
		    const struct vg_turn *on)
{
	if (on) {
		glMatrixMode(GL_MODELVIEW);
		glPushMatrix();
		glTranslated(on->t[0], on->t[1], 0);
		glRotated(90.0 * on->q, 0, 0, 1);
		glTranslated(-on->o[0], -on->o[1], 0);
		vg->spin = on->q & 3;
	}
	if (r->count) {
		glBindBuffer(GL_ARRAY_BUFFER, f->buf);
		glVertexPointer(2, GL_FLOAT, 0, NULL);
		glDrawArrays(GL_TRIANGLES, r->first, r->count);
	}
	if (scount) {
		segments(vg, f, sfirst, scount, r->text);
	}
	if (on) {
		vg->spin = 0;
		glPopMatrix();
		glMatrixMode(GL_PROJECTION);
	}
}

// Draws the runs of f from r0 to r1 that want takes and a move shows
// elsewhere, there, each text of a run by itself.
static void draw_moved(struct vg *vg, const struct vg_file *f, size_t r0,
		       size_t r1,
		       int (*want)(const struct vg *vg, const struct vg_run *),
		       void (*each)(struct vg *vg, const struct vg_run *))
{
	for (size_t i = r0; i < r1; i++) {
		const struct vg_run *r = &f->run[i];

		if ((!vg_turns(&r->on) && !r->lone) || !want(vg, r)) {
			continue;
		}
		each(vg, r);
		if (!r->text || r->part < 0) { // Else by its elements.
			draw_at(vg, f, r, r->sfirst, r->scount, &r->on);
			continue;
		}
		for (size_t k = 0; k < f->nelem; k++) {
			const struct vg_elem *e = &f->elem[k];
			int s = (int)e->s0 * SEG_CORNERS;

			if (e->size > 0 && s >= r->sfirst &&
			    s < r->sfirst + r->scount) {
				draw_at(vg, f, r, s,
					(int)(e->s1 - e->s0) * SEG_CORNERS,
					&e->on);
			}
		}
	}
}

// Runs drawn as one: alike in polarity and (fitted) in text, colored
// alike; the first of them, whether any, whether it is dimmed, and
// their color.  Their triangles and segments are vg's tris and segs.
struct batch {
	struct vg_run r;
	int any, dim;
	double ink[4];
};

// Adds to sp the span of count corners from first: the last grown if
// it ends there.
static void span_add(struct vg_spans *sp, int first, int count)
{
	if (!count) {
		return;
	}
	if (sp->n && sp->first[sp->n - 1] + sp->count[sp->n - 1] == first) {
		sp->count[sp->n - 1] += count;
		return;
	}
	if (sp->n == sp->cap) {
		sp->cap = sp->cap ? 2 * sp->cap : SPANS_LEAST;
		sp->first = more(sp->first, sp->cap * sizeof *sp->first);
		sp->count = more(sp->count, sp->cap * sizeof *sp->count);
	}
	sp->first[sp->n] = first;
	sp->count[sp->n] = count;
	sp->n++;
}

// Draws the runs of b, if any, in their color: their triangles, then
// their segments, each kind in the order of the runs.
static void batch_draw(struct vg *vg, const struct vg_file *f, struct batch *b)
{
	if (b->any) {
		glColor4dv(b->ink);
		if (vg->tris.n) {
			glBindBuffer(GL_ARRAY_BUFFER, f->buf);
			glVertexPointer(2, GL_FLOAT, 0, NULL);
			glMultiDrawArrays(GL_TRIANGLES, vg->tris.first,
					  vg->tris.count, (int)vg->tris.n);
		}
		if (vg->segs.n) {
			segment_spans(vg, f, vg->segs.first, vg->segs.count,
				      (int)vg->segs.n, b->r.text);
		}
	}
	b->any = 0;
	vg->tris.n = vg->segs.n = 0;
}

// Whether run r is drawn as the runs of b are but for color: alike in
// polarity, in being dimmed, and in text where text is fitted.
static int batch_goes_on(const struct vg *vg, const struct batch *b,
			 const struct vg_run *r, int dim)
{
	return b->any && r->dark == b->r.dark && dim == b->dim &&
	       (!vg->fit || r->text == b->r.text);
}

// The box of what the view shows, as the file has it (the inverse of
// the projection and the model view over the viewport), into b, and
// the size of a pixel in it into *px; whether there is one.
static int view_box(double b[4], double *px)
{
	double p[16];
	double m[16];
	double t[16];
	GLint vp[4];
	double det = 0;

	glGetDoublev(GL_PROJECTION_MATRIX, p);
	glGetDoublev(GL_MODELVIEW_MATRIX, m);
	glGetIntegerv(GL_VIEWPORT, vp);
	for (int c = 0; c < 4; c++) {
		for (int r = 0; r < 4; r++) {
			t[(c * 4) + r] = 0;
			for (int k = 0; k < 4; k++) {
				t[(c * 4) + r] +=
					p[(k * 4) + r] * m[(c * 4) + k];
			}
		}
	}
	// Flat and affine in x and y: x' = t0 x + t4 y + t12, and so y'.
	det = (t[0] * t[5]) - (t[4] * t[1]);
	if (t[3] != 0 || t[7] != 0 || t[15] != 1 || det == 0 || vp[2] <= 0 ||
	    vp[3] <= 0) {
		return 0;
	}
	b[0] = b[1] = FAR;
	b[2] = b[3] = -FAR;
	for (int k = 0; k < 4; k++) {
		double nx = (k & 1) ? 1 : -1;
		double ny = (k & 2) ? 1 : -1;
		double dx = nx - t[12];
		double dy = ny - t[13];
		double x = ((t[5] * dx) - (t[4] * dy)) / det;
		double y = ((t[0] * dy) - (t[1] * dx)) / det;

		b[0] = fmin(b[0], x);
		b[1] = fmin(b[1], y);
		b[2] = fmax(b[2], x);
		b[3] = fmax(b[3], y);
	}
	// A pixel: 2 / the viewport across in the projection's units.
	*px = fmax(hypot(t[5], t[1]) * 2 / vp[2],
		   hypot(t[4], t[0]) * 2 / vp[3]) /
	      fabs(det);
	return 1;
}

// Whether chunk c may color the view b, of pixels px across.
static int chunk_shows(const struct vg_chunk *c, const double b[4], double px)
{
	double m = (c->px + CULL_PAD) * px;

	return c->b[0] - m <= b[2] && c->b[2] + m >= b[0] &&
	       c->b[1] - m <= b[3] && c->b[3] + m >= b[1];
}

// Adds what run r of f draws to the spans of the batch: of the chunks
// that may show in the view b (pixels px across) if cull.
static void run_spans(struct vg *vg, const struct vg_file *f,
		      const struct vg_run *r, int cull, const double b[4],
		      double px)
{
	if (!cull) {
		span_add(&vg->tris, r->first, r->count);
		span_add(&vg->segs, r->sfirst, r->scount);
		return;
	}
	for (int k = r->c0; k < r->c1; k++) {
		const struct vg_chunk *c = &f->chunk[k];

		if (chunk_shows(c, b, px)) {
			span_add(c->seg ? &vg->segs : &vg->tris, c->first,
				 c->count);
		}
	}
}

void vg_draw_runs(struct vg *vg, const struct vg_file *f, size_t r0, size_t r1,
		  int (*want)(const struct vg *vg, const struct vg_run *),
		  void (*each)(struct vg *vg, const struct vg_run *))
{
	// With the stencil what is drawn first stays on top, else the last.
	int first = glIsEnabled(GL_STENCIL_TEST);
	struct batch b;
	double view[4];
	double px = 0;
	int cull = view_box(view, &px);

	b.any = 0;
	vg->tris.n = vg->segs.n = 0;
	r1 = r1 < f->nrun ? r1 : f->nrun;
	if (first) {
		draw_moved(vg, f, r0, r1, want, each);
	}
	for (size_t i = r0; i < r1; i++) {
		const struct vg_run *r = &f->run[i];
		int dim = 0;

		if (!want(vg, r)) {
			continue;
		}
		dim = vg_turns(&r->on) || r->lone;
		// What each sets but the color is of the run's polarity: the
		// runs before drawn first if this one differs.
		if (!batch_goes_on(vg, &b, r, dim)) {
			batch_draw(vg, f, &b);
		}
		vg->dim = dim;
		each(vg, r);
		vg->dim = 0;
		if (!b.any || memcmp(b.ink, vg->ink, sizeof b.ink)) {
			batch_draw(vg, f, &b);
			b.r = *r;
			b.dim = dim;
			memcpy(b.ink, vg->ink, sizeof b.ink);
			b.any = 1;
		}
		// A text fitted moves to the pixels: drawn whole.
		run_spans(vg, f, r, cull && !(vg->fit && r->text), view, px);
	}
	batch_draw(vg, f, &b);
	if (!first) {
		draw_moved(vg, f, r0, r1, want, each);
	}
}

void vg_draw(struct vg *vg, const struct vg_file *f,
	     int (*want)(const struct vg *vg, const struct vg_run *),
	     void (*each)(struct vg *vg, const struct vg_run *))
{
	vg_draw_runs(vg, f, 0, f->nrun, want, each);
}

void vg_stroke(struct vg *vg, double x, double y, const char *s)
{
	const double at[2] = { x, y };

	vg->nsv = 0; // The room of a file being read: none is now.
	strokes(vg, s, VG_CAP, VG_PEN, at, 0, 0);
	segments(vg, NULL, 0, (int)vg->nsv, 1);
}

#define NEAR 1e12 // The score of a box the point is only near, a unit away.

// The score of the point (x, y) against the ring e of f, as vg_pick
// scores a box: inside its outline the area it holds, near its outline
// by the distance, -1 if neither; 0 if the ring is not closed, or e is
// none, which is scored by its box.
static double ring_score(const struct vg_file *f, const struct vg_elem *e,
			 double x, double y, double tol)
{
	const float *a = f->seg + (e->s0 * SEG_KEPT);
	const float *z;
	double d = FAR;
	double held = 0;
	int in = 0;

	if (!e->ring || e->s1 <= e->s0 + 1) {
		return 0;
	}
	z = f->seg + ((e->s1 - 1) * SEG_KEPT);
	if (a[0] != z[2] || a[1] != z[3]) {
		return 0;
	}
	for (size_t k = e->s0; k < e->s1; k++) {
		const float *g = f->seg + (k * SEG_KEPT);
		double x0 = g[0];
		double y0 = g[1];
		double ux = g[2] - x0;
		double uy = g[3] - y0;
		double len = (ux * ux) + (uy * uy);
		double t = len > 0 ? (((x - x0) * ux) + ((y - y0) * uy)) / len :
				     0;

		t = fmin(fmax(t, 0), 1);
		d = fmin(d, hypot(x - x0 - (t * ux), y - y0 - (t * uy)));
		held += (x0 * g[3]) - (g[2] * y0);
		if ((y0 > y) != (g[3] > y) && x < x0 + (ux * (y - y0) / uy)) {
			in = !in;
		}
	}
	if (in) {
		return fmax(fabs(held) / 2, DBL_MIN);
	}
	return d <= tol ? NEAR * (1 + d) : -1;
}

void vg_pick(const struct vg_file *f, double x, double y, double tol,
	     const unsigned char *of, int *best, double *area)
{
	for (size_t i = 0; i < f->nelem; i++) {
		const double *b = f->elem[i].b;
		double dx = fmax(fmax(b[0] - x, x - b[2]), 0);
		double dy = fmax(fmax(b[1] - y, y - b[3]), 0);
		double ring = ring_score(f, &f->elem[i], x, y, tol);
		// A box the point is in, the smallest first, comes before one
		// it is only near, the nearest first; a ring is in by its
		// outline.
		double a = NAN;

		if (ring > 0) {
			a = ring;
		} else if (dx > 0 || dy > 0) {
			a = NEAR * (1 + sqrt((dx * dx) + (dy * dy)));
		} else {
			a = (b[2] - b[0]) * (b[3] - b[1]);
		}
		if ((!of || of[f->elem[i].part]) && ring >= 0 &&
		    x >= b[0] - tol && x <= b[2] + tol && y >= b[1] - tol &&
		    y <= b[3] + tol && a < *area) {
			*area = a;
			*best = f->elem[i].part;
		}
	}
}

void vg_part_box(struct vg *vg, int part, double b[4])
{
	b[0] = b[1] = FAR;
	b[2] = b[3] = -FAR;
	for (size_t i = 0; part >= 0 && i < vg->nfiles; i++) {
		for (size_t k = 0; k < vg->files[i]->nelem; k++) {
			for (int j = 0;
			     vg->files[i]->elem[k].part == part && j < 4; j++) {
				double e = vg->files[i]->elem[k].b[j];

				b[j] = j < 2 ? fmin(b[j], e) : fmax(b[j], e);
			}
		}
	}
}

// Whether GL offers the extension name.
static int gl_has(const char *name)
{
	const char *e = (const char *)glGetString(GL_EXTENSIONS);
	size_t n = strlen(name);

	for (const char *p = e; p && (p = strstr(p, name)) != NULL; p += n) {
		if ((p == e || p[-1] == ' ') && (p[n] == ' ' || !p[n])) {
			return 1;
		}
	}
	return 0;
}

// Whether GL has buffers as textures (from GL_READS) and the shaders'
// integers, for corners to read their segments.
static int gl_reads(void)
{
	const char *v = (const char *)glGetString(GL_VERSION);
	int major = 0;
	int minor = 0;

	return v && sscanf(v, "%d.%d", &major, &minor) == 2 &&
	       (major * 10) + minor >= GL_READS && gl_has("GL_EXT_gpu_shader4");
}

// Makes the shader sh of the segments with inputs head, its attribute
// first at 0 (compatibility GL draws only with the attribute 0 on), 0 if
// GL has none such.
static void make_shader(struct vg_shader *sh, const char *head,
			const char *first)
{
	const char *const src[] = { head, vs };
	GLint ok = 0;

	sh->prog = glCreateProgram();
	glBindAttribLocation(sh->prog, 0, first);
	if (!shader(sh->prog, GL_VERTEX_SHADER, 2, src) ||
	    !shader(sh->prog, GL_FRAGMENT_SHADER, 1, &fs)) {
		glDeleteProgram(sh->prog);
		sh->prog = 0;
		return;
	}
	glLinkProgram(sh->prog);
	glGetProgramiv(sh->prog, GL_LINK_STATUS, &ok);
	if (!ok) {
		glDeleteProgram(sh->prog);
		sh->prog = 0;
		return;
	}
	sh->u_view = glGetUniformLocation(sh->prog, "view");
	sh->u_zoom = glGetUniformLocation(sh->prog, "zoom");
	sh->u_solid = glGetUniformLocation(sh->prog, "solid");
	sh->u_brighter = glGetUniformLocation(sh->prog, "brighter");
	sh->u_spin = glGetUniformLocation(sh->prog, "spin");
	sh->u_fit = glGetUniformLocation(sh->prog, "fit");
	sh->a_seg = glGetAttribLocation(sh->prog, "seg");
	sh->a_hc = glGetAttribLocation(sh->prog, "hc");
	sh->a_txt = glGetAttribLocation(sh->prog, "txt");
	glUseProgram(sh->prog);
	glUniform3f(glGetUniformLocation(sh->prog, "font"), STROKE_ADVANCE,
		    (float)(2 - 2 * STROKE_NARROW), (float)(4 * STROKE_NARROW));
	glUniform1i(glGetUniformLocation(sh->prog, "segs"), SEG_UNIT);
	glUseProgram(0);
}

void vg_init(struct vg *vg)
{
	GLint most = 0;

	make_shader(&vg->sh[0], vs_own, "seg");
	if (!vg->sh[0].prog) {
		(void)fprintf(stderr, "a shader does not compile\n");
		exit(2);
	}
	if (gl_reads()) {
		make_shader(&vg->sh[1], vs_read, "place");
		glGetIntegerv(GL_MAX_TEXTURE_BUFFER_SIZE, &most);
		vg->most_read = (size_t)most / SEG_TEXELS;
	}
}

// Whether a run is of what a part draws, its labels aside: dark, of a
// part, not a text.
static int drawn(const struct vg_run *r)
{
	return r->dark && r->part >= 0 && !r->text;
}

// Grows box b by the point (x, y), r round it.
static void grow(double b[4], double x, double y, double r)
{
	b[0] = fmin(b[0], x - r);
	b[1] = fmin(b[1], y - r);
	b[2] = fmax(b[2], x + r);
	b[3] = fmax(b[3], y + r);
}

// Grows box b by what run r of f draws.
static void grow_run(const struct vg_file *f, const struct vg_run *r,
		     double b[4])
{
	for (int k = 0; k < r->count; k++) {
		const float *p = f->tri + (2 * (size_t)(r->first + k));

		grow(b, p[0], p[1], 0);
	}
	for (int k = 0; k < r->scount / SEG_CORNERS; k++) {
		const float *g =
			f->seg +
			((size_t)(r->sfirst / SEG_CORNERS + k) * SEG_KEPT);
		double hw = fmax(g[SEG_ENDS], 0);

		grow(b, g[0], g[1], hw);
		grow(b, g[2], g[3], hw);
	}
}

void vg_drawn_boxes(const struct vg_file *f, double (*box)[4])
{
	for (size_t i = 0; i < f->nrun; i++) {
		const struct vg_run *r = &f->run[i];

		if (drawn(r)) {
			grow_run(f, r, box[r->part]);
		}
	}
}

void vg_net_box(const struct vg_file *f, int n, double b[4])
{
	for (size_t i = 0; i < f->nrun; i++) {
		if (f->run[i].dark && f->run[i].net == n) {
			grow_run(f, &f->run[i], b);
		}
	}
}

void vg_source_box(const struct vg_file *f, int k, double b[4])
{
	for (size_t i = 0; f->source[k].place >= 0 && i < f->nelem; i++) {
		if (f->elem[i].source == k) {
			const double *e = f->elem[i].b;

			grow(b, e[0], e[1], 0);
			grow(b, e[2], e[3], 0);
		}
	}
	for (size_t i = 0; f->source[k].place < 0 && i < f->nrun; i++) {
		if (f->run[i].piece == k &&
		    f->run[i].part == f->source[k].part) {
			grow_run(f, &f->run[i], b);
		}
	}
}

// The distance of the point p from box b, 0 inside it.
static double box_dist(const double p[2], const double b[4])
{
	double dx = fmax(fmax(b[0] - p[0], p[0] - b[2]), 0);
	double dy = fmax(fmax(b[1] - p[1], p[1] - b[3]), 0);

	return hypot(dx, dy);
}

double vg_seg_dist(const double p[2], const double a[2], const double c[2])
{
	double dx = c[0] - a[0];
	double dy = c[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	double u = l > 0 ? (((p[0] - a[0]) * dx) + ((p[1] - a[1]) * dy)) / l :
			   0;

	u = fmin(fmax(u, 0), 1);
	return hypot(p[0] - a[0] - (u * dx), p[1] - a[1] - (u * dy));
}

double vg_source_dist(const struct vg_file *f, int k, const double p[2])
{
	double d = FAR;

	for (size_t i = 0; f->source[k].place >= 0 && i < f->nelem; i++) {
		const struct vg_elem *e = &f->elem[i];

		for (size_t j = e->s0; e->source == k && j < e->s1; j++) {
			const float *g = f->seg + (j * SEG_KEPT);
			const double a[2] = { g[0], g[1] };
			const double c[2] = { g[2], g[3] };

			d = fmin(d, vg_seg_dist(p, a, c) - g[SEG_ENDS]);
		}
	}
	for (size_t i = 0; f->source[k].place < 0 && i < f->nrun; i++) {
		const struct vg_run *r = &f->run[i];

		for (int j = 0; r->piece == k && r->part == f->source[k].part &&
				j < r->scount / SEG_CORNERS;
		     j++) {
			const float *g =
				f->seg +
				((size_t)(r->sfirst / SEG_CORNERS + j) *
				 SEG_KEPT);
			const double a[2] = { g[0], g[1] };
			const double c[2] = { g[2], g[3] };

			d = fmin(d, vg_seg_dist(p, a, c) - g[SEG_ENDS]);
		}
	}
	return fmax(d, 0);
}

// Whether the segment from a to c crosses the line x = v (axis 0) or
// y = v (axis 1) within [lo, hi] of the other axis.
static int crosses(const double a[2], const double c[2], int axis, double v,
		   double lo, double hi)
{
	int o = 1 - axis;
	double t = NAN;
	double w = NAN;

	if ((a[axis] - v) * (c[axis] - v) > 0 || a[axis] == c[axis]) {
		return 0;
	}
	t = (v - a[axis]) / (c[axis] - a[axis]);
	w = a[o] + (t * (c[o] - a[o]));
	return w >= lo && w <= hi;
}

// The distance of the segment from a to c from box b, 0 if they meet.
static double seg_box_dist(const double a[2], const double c[2],
			   const double b[4])
{
	const double corner[4][2] = {
		{ b[0], b[1] }, { b[2], b[1] }, { b[2], b[3] }, { b[0], b[3] }
	};
	double d = fmin(box_dist(a, b), box_dist(c, b));

	if (d <= 0 || crosses(a, c, 0, b[0], b[1], b[3]) ||
	    crosses(a, c, 0, b[2], b[1], b[3]) ||
	    crosses(a, c, 1, b[1], b[0], b[2]) ||
	    crosses(a, c, 1, b[3], b[0], b[2])) {
		return 0;
	}
	for (int i = 0; i < 4; i++) {
		d = fmin(d, vg_seg_dist(corner[i], a, c));
	}
	return d;
}

// Whether the triangle of the points t meets box b: an edge meets it,
// or the box lies inside the triangle.
static int tri_meets(const float *t, const double b[4])
{
	const double m[2] = { (b[0] + b[2]) / 2, (b[1] + b[3]) / 2 };
	double side[3];

	for (int i = 0; i < 3; i++) {
		const double a[2] = { t[2 * i], t[(2 * i) + 1] };
		const double c[2] = { t[(2 * ((i + 1) % 3))],
				      t[(2 * ((i + 1) % 3)) + 1] };

		if (seg_box_dist(a, c, b) <= 0) {
			return 1;
		}
		side[i] = cross(a, c, m);
	}
	return (side[0] > 0 && side[1] > 0 && side[2] > 0) ||
	       (side[0] < 0 && side[1] < 0 && side[2] < 0);
}

// Whether run r of f meets box b, a width in pixels px units a pixel.
static int run_meets(const struct vg_file *f, const struct vg_run *r,
		     const double b[4], double px)
{
	for (int k = 0; k + 2 < r->count; k += 3) {
		if (tri_meets(f->tri + (2 * (size_t)(r->first + k)), b)) {
			return 1;
		}
	}
	for (int k = 0; k < r->scount / SEG_CORNERS; k++) {
		const float *g =
			f->seg +
			((size_t)(r->sfirst / SEG_CORNERS + k) * SEG_KEPT);
		const double a[2] = { g[0], g[1] };
		const double c[2] = { g[2], g[3] };
		double hw = g[SEG_ENDS] < 0 ? -g[SEG_ENDS] * px : g[SEG_ENDS];

		if (seg_box_dist(a, c, b) <= hw) {
			return 1;
		}
	}
	return 0;
}

int vg_seg_in(const double a[2], const double c[2], double hw,
	      const double b[4], int cross)
{
	if (cross) {
		return seg_box_dist(a, c, b) <= hw;
	}
	return fmin(a[0], c[0]) - hw >= b[0] && fmin(a[1], c[1]) - hw >= b[1] &&
	       fmax(a[0], c[0]) + hw <= b[2] && fmax(a[1], c[1]) + hw <= b[3];
}

long vg_seg_near(const double *xy, size_t n, const double p[2], double tie)
{
	long best = -1;
	double bd = FAR;

	for (size_t k = 0; k + 1 < n; k++) {
		double d = vg_seg_dist(p, &xy[2 * k], &xy[(2 * k) + 2]);

		if (d < bd - tie) {
			best = (long)k;
			bd = d;
		}
	}
	return best;
}

int vg_box_in(const double o[4], const double b[4], int cross)
{
	if (cross) {
		return o[0] <= b[2] && o[2] >= b[0] && o[1] <= b[3] &&
		       o[3] >= b[1];
	}
	return o[0] >= b[0] && o[1] >= b[1] && o[2] <= b[2] && o[3] <= b[3];
}

void vg_touching(const struct vg_file *f, const double b[4], double px,
		 unsigned char *hit)
{
	for (size_t i = 0; i < f->nrun; i++) {
		const struct vg_run *r = &f->run[i];

		if (drawn(r) && !hit[r->part] && run_meets(f, r, b, px)) {
			hit[r->part] = 1;
		}
	}
}
