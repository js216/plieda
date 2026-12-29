// SPDX-License-Identifier: GPL-3.0-only
// vgview.c -- The viewer round vectors on the GPU
// Copyright (c) 2026 Stanford Research Systems, Inc.

// See vecgl.h: the window, the view, the mouse, the common keys and
// commands, the selection and the stdin of cross-probing, which
// schview and pcbview share.

#define GL_GLEXT_PROTOTYPES

#include "vecgl.h"
#include "stroke.h"
#include "util.h"
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#include <GL/glxext.h>
#include <X11/X.h>
#include <X11/Xatom.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/extensions/Xinerama.h>
#include <X11/keysym.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/poll.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define VG_FILL 0.95 // The share of the window fit gives the box.
// The sRGB curve: the knee, the slope below it, the offset and scale
// and the power above it.
#define SRGB_KNEE 0.04045
#define SRGB_SLOPE 12.92
#define SRGB_OFF 0.055
#define SRGB_SCALE 1.055
#define SRGB_POWER 2.4
#define HELP_SHADE 0.6F // The opacity of the ground of the help.
#define HELP_LEAD (VG_CAP * 5 / 3) // A capital and two thirds apart.
#define FIT_SLACK 1e-9 // What fit adds to a box of no size.
#define WHEEL_ZOOM 1.25 // The zoom of a step of the wheel.
#define PICK_PIXELS 3.0 // How near a click picks, in pixels.
#define CENTER_PIXELS 1.0 // A selection this near the middle is centered.
#define CENTER_ZOOM 2.0 // The zoom of c, in; of C, out.
#define FIT_MARGIN 0.25 // The margin of F a side, a share of the box.
#define BAND_SHADE 0.15F // The opacity of the inside of a box dragged.
#define PAUSE_MS 120 // A drag still this long gets its drawing anew.
#define WATCH_MS 1000 // Files that failed to read are looked at so often.
#define PIXEL_MIDDLE 0.5 // The middle of a pixel, from its corner.
#define FAR 1e300 // Past any box: where one to grow starts.
#define MM_PER_MIL 0.0254 // The units of the ruler, in mm.
#define MM_PER_INCH 25.4
#define PT_PER_INCH 72.0 // A sheet's units.
#define HALF_TURN 180.0 // Degrees.
#define PI 3.14159265358979323846
#define DIM 0.35 // What is left of a color at the old place of a move.
#define INFO_LIT_R 0.2 // The color a line of the part's box is lit in,
#define INFO_LIT_G 0.35 // copied,
#define INFO_LIT_B 0.7
#define INFO_LIT_MS 600 // and how long.
enum {
	VG_WIDTH = 1000, // The first size of the window.
	VG_HEIGHT = 700,
	PAD_X = 8, // The margin of text in a box, left of it,
	PAD_Y = 6, // and above its capitals.
	CLASS_LEN = 64, // Room for the name and class of the window.
	COLOR_BITS = 8, // The bits of a color, of depth and of stencil.
	DEPTH_BITS = 24,
	STENCIL_BITS = 8,
	ATTR_SRGB = 17, // The places in the attributes of the visual of
	ATTR_SAMPLE_BUFFERS = 19, // sRGB, the sample buffers and the samples.
	ATTR_SAMPLES = 21,
	PROP_LONGS = 32, // The format of a property of longs.
	BUTTON_SELECT = 1, // A drag of it selects a box, of the others pans,
	BUTTON_RULER = 2, // of this one measures if the viewer's ruler is.
	BUTTON_PAN_LAST = 3,
	BUTTON_WHEEL_UP = 4,
	BUTTON_WHEEL_DOWN = 5,
	BAND_DASH = 4, // The pixels of a dash of a crossing box, and its
	BAND_PATTERN = 0x0F0F, // pattern, a dash and a gap.
	COMMANDS_LEN = 4096, // Room for the commands not yet read.
	COUNT_LEN = 32, // Room for the count of the parts selected.
	X_ERRORS = 10, // The X errors told, the most; then one line more.
	X_ERROR_LEN = 256, // Room for the text of one.
	ALT_STACK = 65536, // The stack of a signal's handler.
	TEXT_NUMS = 5, // The numbers of a text record before its text.
	UTF8_TOP = 0xC0, // The top bits of a byte of UTF-8, and those of
	UTF8_ON = 0x80, // a byte that goes on a character.
	UNICODE_KEY = 0x1000000, // The keysym of code point 0, of X.
	UNICODE_END = 0x10FFFF, // The last code point,
	NBSP = 0xA0, // the first past ASCII and its controls, as a keysym
	LATIN1_END = 0xFF, // of Latin-1 too, to the last of Latin-1;
	GREEK_MU = 0x3BC, // small mu, and capital omega;
	GREEK_OMEGA = 0x3A9,
	UTF8_TWO = 0x80, // the first of UTF-8 of two bytes, of three,
	UTF8_THREE = 0x800,
	UTF8_FOUR = 0x10000, // and of four;
	UTF8_MOST = 4, // the most bytes;
	UTF8_BITS = 6, // the bits a byte going on a character holds,
	UTF8_LOW = 0x3F, // as a mask;
	UTF8_FULL = 0xFF, // a byte of ones.
	RULER_TICK = 6, // The pixels of a tick of the ruler from its line,
	RULER_GAP = 16, // and of its numbers from the pointer.
	RULER_LINES = 4, // The lines of its numbers, and room for each.
	RULER_LEN = 64,
	RULER_UNDER = 3 // The width of the black under its line.
};

// The time, in ms, from a time of no meaning.
static long long now_ms(void)
{
	struct timespec t;

	if (clock_gettime(CLOCK_MONOTONIC, &t) != 0) {
		return 0;
	}
	return ((long long)t.tv_sec * 1000) + (t.tv_nsec / 1000000);
}

void vg_setup(struct vg *vg, void *user)
{
	memset(vg, 0, sizeof *vg);
	vg->zoom = 1;
	vg->fill = VG_FILL;
	vg->w = VG_WIDTH;
	vg->h = VG_HEIGHT;
	vg->sel = -1;
	vg->found = -1;
	vg->fresh = 1;
	vg->redraw = 1;
	vg->user = user;
	vg->note_next = 1;
	vg->note_hover = -1;
	vg->info_lit = -1;
	vg->ptr_x = vg->ptr_y = -1;
}

int vg_selected(const struct vg *vg, int part)
{
	return part >= 0 && (size_t)part < vg->nchosen && vg->chosen[part];
}

// Takes the part into the selection (on) or out of it; sel becomes the
// first part selected.
static void choose(struct vg *vg, int part, int on)
{
	size_t p = (size_t)part;

	if (part < 0) {
		return;
	}
	if (p >= vg->nchosen) {
		unsigned char *c = realloc(vg->chosen, p + 1);

		if (!c) {
			(void)fprintf(stderr, "%s: out of memory\n",
				      vg->viewer->name);
			exit(2);
		}
		memset(c + vg->nchosen, 0, p + 1 - vg->nchosen);
		vg->chosen = c;
		vg->nchosen = p + 1;
	}
	if (on && !vg->chosen[p]) {
		vg->nsel++;
	} else if (!on && vg->chosen[p]) {
		vg->nsel--;
	}
	vg->chosen[p] = (unsigned char)(on != 0);
	vg->sel = -1;
	for (size_t i = 0; vg->sel < 0 && i < vg->nchosen; i++) {
		vg->sel = vg->chosen[i] ? (int)i : -1;
	}
}

void vg_select(struct vg *vg, int part)
{
	if (vg->chosen) {
		memset(vg->chosen, 0, vg->nchosen);
	}
	vg->nsel = 0;
	vg->sel = -1;
	vg_items_clear(vg);
	choose(vg, part, 1);
}

long vg_item_find(const struct vg *vg, int kind, long a, long b)
{
	for (size_t i = 0; i < vg->nitem; i++) {
		if (vg->item[i].kind == kind && vg->item[i].a == a &&
		    vg->item[i].b == b) {
			return (long)i;
		}
	}
	return -1;
}

void vg_item_add(struct vg *vg, int kind, long a, long b, const char *name,
		 const char *line, void *own)
{
	struct vg_item *it = NULL;

	vg->item = xrealloc(vg->item, (vg->nitem + 1) * sizeof *vg->item);
	it = &vg->item[vg->nitem++];
	it->kind = kind;
	it->a = a;
	it->b = b;
	it->name = xstrdup(name);
	it->line = xstrdup(line);
	it->own = own;
}

// Frees item it, what the viewer keeps of it too.
static void item_free(struct vg *vg, struct vg_item *it)
{
	if (vg->viewer->item_free) {
		vg->viewer->item_free(vg, it);
	}
	free(it->name);
	free(it->line);
}

void vg_item_drop(struct vg *vg, size_t i)
{
	if (i >= vg->nitem) {
		return;
	}
	item_free(vg, &vg->item[i]);
	memmove(&vg->item[i], &vg->item[i + 1],
		(vg->nitem - i - 1) * sizeof *vg->item);
	vg->nitem--;
}

void vg_items_clear(struct vg *vg)
{
	while (vg->nitem) {
		vg_item_drop(vg, vg->nitem - 1);
	}
}

int vg_alone(const struct vg *vg)
{
	return !vg->nsel && vg->nitem == 1;
}

void vg_say(struct vg *vg, const char *fmt, ...)
{
	va_list ap;
	int n = 0;

	va_start(ap, fmt);
	if (!vg->quiet) {
		va_list aq;

		va_copy(aq, ap);
		(void)vprintf(fmt, aq);
		va_end(aq);
	}
	n = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	if (vg->nsaying + (size_t)n + 1 > vg->capsaying) {
		vg->capsaying = (2 * vg->capsaying) + (size_t)n + 1;
		vg->saying = xrealloc(vg->saying, vg->capsaying);
	}
	va_start(ap, fmt);
	(void)vsnprintf(vg->saying + vg->nsaying, (size_t)n + 1, fmt, ap);
	va_end(ap);
	vg->nsaying += (size_t)n;
}

void vg_report_part(struct vg *vg)
{
	vg_say(vg, "select %s\n", vg_part_name(vg, vg->sel));
}

// Prints the selection for the other viewer: a part alone as "select
// NAME", an item of the viewer's alone as a click on it says it (tell);
// else "select", then "add NAME" for each part, then each item as a
// click says it, its net as "add net NAME".  With nothing selected,
// "select" on stdout alone, the file saying none.
static void report(struct vg *vg)
{
	if (vg->nsel == 1 && !vg->nitem) {
		vg_report_part(vg);
		return;
	}
	if (vg_alone(vg) && vg->viewer->tell) {
		vg->viewer->tell(vg, &vg->item[0]);
		return;
	}
	if (!vg->nsel && !vg->nitem) {
		if (!vg->quiet) {
			(void)printf("select\n");
		}
		return;
	}
	vg_say(vg, "select\n");
	for (size_t i = 0; i < vg->nchosen; i++) {
		if (vg->chosen[i]) {
			vg_say(vg, "add %s\n", vg_part_name(vg, (int)i));
		}
	}
	vg->many = 1;
	for (size_t i = 0; vg->viewer->tell && i < vg->nitem; i++) {
		vg->viewer->tell(vg, &vg->item[i]);
	}
	vg->many = 0;
}

void vg_report_net(struct vg *vg, const char *name)
{
	if (*name) {
		vg_say(vg, "%snet %s\n", vg->many ? "add " : "", name);
	}
}

int vg_net_find(const struct vg *vg, const char *s)
{
	for (size_t i = 0; i < vg->nnets; i++) {
		if (!strcmp(vg->nets[i], s)) {
			return (int)i;
		}
	}
	return -1;
}

static double linear(double c)
{
	return c <= SRGB_KNEE ? c / SRGB_SLOPE :
				pow((c + SRGB_OFF) / SRGB_SCALE, SRGB_POWER);
}

void vg_color(struct vg *vg, const double c[3], double a)
{
	double d[3] = { c[0], c[1], c[2] };
	// Linear only where the framebuffer turns it back to sRGB: the
	// overlay is drawn with that off, and takes c as it is.  (Asked of
	// vg, not of GL: this is called between glBegin and glEnd too.)
	int lin = vg->lin;

	// Toward the ground: white in a light view.
	for (int i = 0; vg->dim && i < 3; i++) {
		d[i] = (c[i] * DIM) + (vg->light ? 1 - DIM : 0);
	}
	for (int i = 0; i < 3; i++) {
		vg->ink[i] = lin ? linear(d[i]) : d[i];
	}
	vg->ink[3] = a;
	glColor4dv(vg->ink);
}

void vg_box_ground(const struct vg *vg, double a)
{
	glColor4d(vg->light, vg->light, vg->light, a);
}

void vg_box_text(const struct vg *vg)
{
	glColor3d(!vg->light, !vg->light, !vg->light);
}

void vg_corner(struct vg *vg, const char *s)
{
	char *t = xstrdup(s);
	double w = 0;
	size_t n = 1;
	double h = 0;
	char *e = t;

	for (char *c = t; *c; c++) {
		if (*c == '\n') {
			*c = 0;
			n++;
		}
	}
	for (size_t i = 0; i < n; i++, e += strlen(e) + 1) {
		w = fmax(w, stroke_width(e, VG_CAP) + (2 * PAD_X));
	}
	// Room for the descenders of the last line, a third of the
	// capitals, and a margin.
	h = ((double)(n - 1) * HELP_LEAD) + (VG_CAP * 4 / 3) + (2 * PAD_Y);
	vg_box_ground(vg, 1);
	glRectd(vg->w - w, vg->h, vg->w, vg->h - h);
	vg_box_text(vg);
	e = t;
	for (size_t i = 0; i < n; i++, e += strlen(e) + 1) {
		vg_stroke(vg, vg->w - w + PAD_X,
			  vg->h - PAD_Y - VG_CAP - ((double)i * HELP_LEAD), e);
	}
	free(t);
}

// The first line of the box of part p: its designator (its name, if
// none) and its value, two spaces apart, if any, in a new string; the
// designator's length into *nref.
static char *part_head(struct vg *vg, int p, size_t *nref)
{
	const char *ref = NULL;
	const char *about = NULL;
	const char *value = "";
	int nv = 0;
	size_t k = 0;
	size_t len = 0;
	char *t = NULL;

	vg_about(vg, p, &ref, &about);
	ref = ref ? ref : vg_part_name(vg, p);
	for (const char *a = about; a && *a; a += k + (a[k] == '\n')) {
		k = strcspn(a, "\n");
		if (!strncmp(a, "value ", strlen("value "))) {
			value = a + strlen("value ");
			nv = (int)(k - strlen("value "));
		}
	}
	*nref = strlen(ref);
	len = *nref + (size_t)nv + sizeof "  ";
	t = xrealloc(NULL, len);
	(void)snprintf(t, len, "%s%s%.*s", ref, nv ? "  " : "", nv, value);
	return t;
}

// The lines of the box of the part selected alone, as its files say
// (vg_about): its designator and value, its name if other, then its
// other fields, "KEY TEXT" each; each ending in a 0, n of them, in a
// new string; NULL with no such part.  The designator's length into
// *nref, and whether the name has a line.
static char *info_lines(struct vg *vg, size_t *n, size_t *nref, int *named)
{
	const char *ref = NULL;
	const char *about = NULL;
	const char *name = vg_part_name(vg, vg->sel);
	char *head = NULL;
	char *t = NULL;
	char *e = NULL;
	size_t len = 0;
	size_t k = 0;

	vg_about(vg, vg->sel, &ref, &about);
	if (!ref && !about) {
		return NULL;
	}
	head = part_head(vg, vg->sel, nref);
	*n = 1;
	len = strlen(head) + strlen(name) + (about ? strlen(about) : 0) +
	      sizeof "\n\n";
	t = xrealloc(NULL, len);
	e = t + snprintf(t, len, "%s", head) + 1;
	free(head);
	*named = strcmp(name, ref ? ref : name) != 0;
	if (*named) {
		e += snprintf(e, len - (size_t)(e - t), "%s", name) + 1;
		(*n)++;
	}
	for (const char *a = about; a && *a; a += k + (a[k] == '\n')) {
		k = strcspn(a, "\n");
		if (strncmp(a, "value ", strlen("value ")) != 0 &&
		    !(vg->untested_off &&
		      !strncmp(a, "untested ", strlen("untested ")))) {
			memcpy(e, a, k);
			e[k] = 0;
			e += k + 1;
			(*n)++;
		}
	}
	return t;
}

// What a line of the list of the selection is of (list_lines): part p
// as p, item i of the viewer's as -2 - i, the count LIST_COUNT, the
// line of the rest LIST_MORE.
#define LIST_COUNT (-1L)
#define LIST_MORE LONG_MIN
#define LIST_COLS 16 // The characters of a line of it, at least.

static double advance(void);

// Adds line s, cut to cols characters with ... for the rest, to the
// lines t (*len long), of what into of at line *n.
static void list_put(char **t, size_t *len, long **of, size_t *n, const char *s,
		     size_t cols, long what)
{
	size_t k = strlen(s) + 1;
	int cut = k - 1 > cols;

	k = cut ? cols + 1 : k;
	*t = xrealloc(*t, *len + k);
	memcpy(*t + *len, s, k);
	if (cut) {
		memcpy(*t + *len + cols - 3, "...", 4);
	}
	*len += k;
	*of = xrealloc(*of, (*n + 1) * sizeof **of);
	(*of)[(*n)++] = what;
}

// The lines of the list of a selection of more than one: its count,
// then a line a part (its designator and value, as the first line of
// its box), then a line an item of the viewer's (its line), as many as
// the window holds, the last then saying how many more, each as wide
// as half the window at most (cut, with ...); each ending in a 0, n of
// them, in a new string, and what each is of into *of (a new array);
// NULL with one or none selected.
static char *list_lines(struct vg *vg, size_t *n, long **of)
{
	size_t total = vg->nsel + vg->nitem;
	size_t room = (size_t)fmax(2, floor((vg->h - (2 * PAD_Y)) / HELP_LEAD));
	size_t shown = total + 1 <= room ? total : room - 2;
	size_t cols = (size_t)fmax(
		LIST_COLS, floor(((vg->w / 2.0) - (2 * PAD_X)) / advance()));
	size_t len = 0;
	size_t done = 0;
	char *t = NULL;
	char c[COUNT_LEN];

	if (total < 2) {
		return NULL;
	}
	*n = 0;
	*of = NULL;
	// It fits: a number and a word.
	(void)snprintf(c, sizeof c, "%zu %s", total,
		       vg->nitem ? "selected" : "parts");
	list_put(&t, &len, of, n, c, cols, LIST_COUNT);
	for (size_t p = 0; p < vg->nchosen && done < shown; p++) {
		size_t nref = 0;
		char *h = NULL;

		if (!vg->chosen[p]) {
			continue;
		}
		h = part_head(vg, (int)p, &nref);
		list_put(&t, &len, of, n, h, cols, (long)p);
		free(h);
		done++;
	}
	for (size_t i = 0; i < vg->nitem && done < shown; i++, done++) {
		list_put(&t, &len, of, n, vg->item[i].line, cols, -2 - (long)i);
	}
	if (done < total) {
		(void)snprintf(c, sizeof c, "... %zu more", total - done);
		list_put(&t, &len, of, n, c, cols, LIST_MORE);
	}
	return t;
}

// The lines of the box in the upper right corner (part_info): of the
// part selected alone (info_lines; *of NULL), or the list of a
// selection of more than one (list_lines); NULL for neither.  Their
// number and the width of the box into *n and *w.
static char *box_lines(struct vg *vg, size_t *n, double *w, size_t *nref,
		       int *named, long **of)
{
	char *t = NULL;
	const char *e = NULL;

	*of = NULL;
	*named = 0;
	*nref = 0;
	if (vg->nsel == 1 && !vg->nitem) {
		t = info_lines(vg, n, nref, named);
	} else {
		t = list_lines(vg, n, of);
	}
	*w = 0;
	e = t;
	for (size_t i = 0; t && i < *n; i++, e += strlen(e) + 1) {
		*w = fmax(*w, stroke_width(e, VG_CAP) + (2 * PAD_X));
	}
	return t;
}

// The part selected alone in a box in the upper right corner, lines as
// the help's apart, or the list of a selection of more than one
// (box_lines); the line copied lately (info_lit) lit.
static void part_info(struct vg *vg)
{
	size_t n = 0;
	size_t nref = 0;
	int named = 0;
	double w = 0;
	double h = 0;
	long *of = NULL;
	char *t = box_lines(vg, &n, &w, &nref, &named, &of);
	const char *e = t;
	int list = of != NULL; // A list of the selection, not a part's box.

	free(of);
	if (!t) {
		return;
	}
	h = ((double)n * HELP_LEAD) + (2 * PAD_Y);
	vg_box_ground(vg, 1);
	glRectd(vg->w - w, vg->h, vg->w, vg->h - h);
	if (vg->info_lit >= 0 && (size_t)vg->info_lit < n) {
		double y = vg->h - PAD_Y - VG_CAP - (vg->info_lit * HELP_LEAD);

		glColor3d(INFO_LIT_R, INFO_LIT_G, INFO_LIT_B);
		glRectd(vg->w - w, y - (VG_CAP / 3) - 2, vg->w, y + VG_CAP + 2);
	}
	for (size_t i = 0; i < n; i++, e += strlen(e) + 1) {
		const double *ink = vg->light ? vg->viewer->untested_ink_light :
						vg->viewer->untested_ink;

		if (ink && !list &&
		    !strncmp(e, "untested ", strlen("untested "))) {
			vg_color(vg, ink, 1);
		} else {
			vg_box_text(vg);
		}
		vg_stroke(vg, vg->w - w + PAD_X,
			  vg->h - PAD_Y - VG_CAP - ((double)i * HELP_LEAD), e);
	}
	free(t);
}

// Draws text in the stroke font in a box in the lower right
// corner of the window (a search).
static void lower_corner(struct vg *vg, const char *s)
{
	double w = stroke_width(s, VG_CAP) + (2 * PAD_X);
	double h = (VG_CAP * 4 / 3) + (2 * PAD_Y);

	vg_box_ground(vg, 1);
	glRectd(vg->w - w, 0, vg->w, h);
	vg_box_text(vg);
	vg_stroke(vg, vg->w - w + PAD_X, h - PAD_Y - VG_CAP, s);
}

// The state of the files shown, as stat tells it, hashed: what a write,
// a move or a removal of one changes.
static unsigned long long files_state(const struct vg *vg)
{
	unsigned long long h = 14695981039346656037ULL; // FNV-1a
	struct stat st;

	for (size_t i = 0; i < vg->npaths; i++) {
		unsigned long long v[8] = { 0 };

		if (stat(vg->paths[i], &st) != 0) {
			v[0] = (unsigned long long)errno + 1;
		} else {
			v[1] = (unsigned long long)st.st_dev;
			v[2] = (unsigned long long)st.st_ino;
			v[3] = (unsigned long long)st.st_size;
			v[4] = (unsigned long long)st.st_mtim.tv_sec;
			v[5] = (unsigned long long)st.st_mtim.tv_nsec;
			v[6] = (unsigned long long)st.st_ctim.tv_nsec;
			v[7] = (unsigned long long)st.st_mode;
		}
		for (size_t k = 0; k < sizeof v / sizeof *v; k++) {
			h = (h ^ v[k]) * 1099511628211ULL;
		}
	}
	return h;
}

void vg_trouble(struct vg *vg, const char *path, const char *why)
{
	(void)snprintf(vg->trouble, sizeof vg->trouble, "%s: %s", path, why);
	(void)fprintf(stderr, "%s\n", vg->trouble);
	vg->trouble_path = path;
	vg->stale = vg->seen = files_state(vg);
}

int vg_snapshot(struct vg *vg, const char *path, FILE **in, char **buf)
{
	FILE *f = fopen(path, "rb");
	size_t n = 0;
	size_t cap = 0;
	const char *why = NULL;

	*in = NULL;
	*buf = NULL;
	if (!f) {
		why = strerror(errno);
	}
	while (f && !why) {
		size_t got;

		if (n + BUFSIZ + 1 > cap) {
			char *b = NULL;

			cap = 2 * (n + BUFSIZ + 1);
			b = realloc(*buf, cap);
			if (!b) {
				why = "out of memory";
				break;
			}
			*buf = b;
		}
		got = fread(*buf + n, 1, BUFSIZ, f);
		n += got;
		if (!got) {
			why = ferror(f) ? strerror(errno) : NULL;
			break;
		}
	}
	if (f) {
		(void)fclose(f);
	}
	if (!why && !n) {
		why = "empty";
	}
	if (!why && (*buf)[n - 1] != '\n') {
		why = "ends mid-line, being written?";
	}
	if (!why) {
		*in = fmemopen(*buf, n, "r");
		why = *in ? NULL : strerror(errno);
	}
	if (why) {
		if (vg->waiting) {
			(void)snprintf(vg->trouble, sizeof vg->trouble,
				       "waiting for %s (%s)", path, why);
		} else {
			(void)snprintf(vg->trouble, sizeof vg->trouble,
				       "%s: cannot reload (%s); shown as last "
				       "read",
				       path, why);
		}
		(void)fprintf(stderr, "%s\n", vg->trouble);
		vg->trouble_path = path;
		vg->stale = vg->seen = files_state(vg);
		free(*buf);
		*buf = NULL;
		return 0;
	}
	return 1;
}

// Titles window w by path as given (WM_NAME and _NET_WM_NAME), or with
// dir by its directory, a slash at the end (./ for none).
static void vg_title(Display *dp, Window w, const char *path, int dir)
{
	char *t = NULL;
	const char *name = path;
	size_t n = strlen(name);

	if (dir) {
		const char *slash = strrchr(name, '/');

		n = slash ? (size_t)(slash - name) + 1 : 0;
	}
	t = malloc(n + 3);
	if (t) {
		if (dir && !n) {
			memcpy(t, "./", sizeof "./");
		} else {
			memcpy(t, name, n);
			t[n] = 0;
		}
		XStoreName(dp, w, t);
		XChangeProperty(dp, w, XInternAtom(dp, "_NET_WM_NAME", False),
				XInternAtom(dp, "UTF8_STRING", False),
				COLOR_BITS, PropModeReplace,
				(const unsigned char *)t, (int)strlen(t));
	}
	free(t);
}

// Writes the frame just drawn to the shot asked for, as PPM, and asks
// for none more: the frame at the lower left of the buffers of the
// picture if off (shot_buffers), else of the window.
static void take_shot(struct vg *vg, int off)
{
	FILE *f = fopen(vg->shot, "wb");
	size_t row = (size_t)vg->w * 3;
	unsigned char *px = malloc(row * (size_t)vg->h);
	int bad = !f || !px;

	if (off) {
		// The samples resolved as make_picture does.
		glDisable(GL_FRAMEBUFFER_SRGB);
		glBindFramebuffer(GL_READ_FRAMEBUFFER, vg->rfbo);
		glBindFramebuffer(GL_DRAW_FRAMEBUFFER, vg->fbo);
		glBlitFramebuffer(0, 0, vg->w, vg->h, 0, 0, vg->w, vg->h,
				  GL_COLOR_BUFFER_BIT, GL_NEAREST);
		glBindFramebuffer(GL_READ_FRAMEBUFFER, vg->fbo);
	}
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	if (px) {
		glReadPixels(0, 0, vg->w, vg->h, GL_RGB, GL_UNSIGNED_BYTE, px);
	}
	if (off) {
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		vg->scene_ok = 0; // The picture's buffers hold the shot.
	}
	if (f && px) {
		bad = fprintf(f, "P6\n%d %d\n255\n", vg->w, vg->h) < 0;
		for (int y = vg->h - 1; y >= 0; y--) {
			bad = bad ||
			      fwrite(px + ((size_t)y * row), 1, row, f) != row;
		}
	}
	if (f && fclose(f)) {
		bad = 1;
	}
	if (bad) {
		(void)fprintf(stderr, "%s: cannot write\n", vg->shot);
	}
	free(px);
	*vg->shot = 0;
}

// The way of the drawing's x along the window's: -1 seen from behind.
static double across(const struct vg *vg)
{
	return vg->flip ? -1 : 1;
}

// The offset (dx, dy) of the drawing as the window shows it, y up, in
// the drawing's units: mirrored with flip, then turned.
static void seen(const struct vg *vg, double dx, double dy, double v[2])
{
	double x = across(vg) * dx;
	double y = dy;

	for (int t = 0; t < (vg->turn & 3); t++) {
		double s = x;

		x = -y;
		y = s;
	}
	v[0] = x;
	v[1] = y;
}

// The offset of the drawing the window shows as (sx, sy), y up.
static void unseen(const struct vg *vg, double sx, double sy, double d[2])
{
	for (int t = 0; t < (vg->turn & 3); t++) {
		double s = sx;

		sx = sy;
		sy = -s;
	}
	d[0] = across(vg) * sx;
	d[1] = sy;
}

// The projection of the view on a window w by h pixels.
static void view_matrix(const struct vg *vg, int w, int h)
{
	double ex[2];
	double ey[2];
	double kx = 2 * vg->zoom / w;
	double ky = 2 * vg->zoom / h;
	double m[16] = { 0 };

	if (!vg->turn) { // As glOrtho rounds it, so as not turned it is as was.
		glLoadIdentity();
		glOrtho(vg->x - (across(vg) * w / (2 * vg->zoom)),
			vg->x + (across(vg) * w / (2 * vg->zoom)),
			vg->y - (h / (2 * vg->zoom)),
			vg->y + (h / (2 * vg->zoom)), -1, 1);
		return;
	}
	seen(vg, 1, 0, ex);
	seen(vg, 0, 1, ey);
	m[0] = ex[0] * kx;
	m[1] = ex[1] * ky;
	m[4] = ey[0] * kx;
	m[5] = ey[1] * ky;
	m[10] = -1;
	m[12] = -((m[0] * vg->x) + (m[4] * vg->y));
	m[13] = -((m[1] * vg->x) + (m[5] * vg->y));
	m[15] = 1;
	glLoadMatrixd(m);
}

// Whether a left drag selects by crossing: it goes from right to left.
// One straight up or down is a window, as one to the right.
static int crossing(const struct vg *vg, int px)
{
	return px < vg->ax;
}

// The box of a left drag under way, from the middle of the pixel of the
// press to that of the pointer: a window outlined whole over a shade of
// blue, a crossing dashed over a shade of green.
static void band(struct vg *vg)
{
	double x0 = vg->ax + PIXEL_MIDDLE;
	double y0 = vg->h - vg->ay - PIXEL_MIDDLE;
	double x1 = vg->lx + PIXEL_MIDDLE;
	double y1 = vg->h - vg->ly - PIXEL_MIDDLE;
	int cross = crossing(vg, vg->lx);

	if (vg->down != BUTTON_SELECT || !vg->moved) {
		return;
	}
	glColor4f(0, cross ? 1 : 0, cross ? 0 : 1, BAND_SHADE);
	glRectd(x0, y0, x1, y1);
	vg_box_text(vg);
	if (cross) {
		glEnable(GL_LINE_STIPPLE);
		glLineStipple(BAND_DASH, BAND_PATTERN);
	}
	glBegin(GL_LINE_LOOP);
	glVertex2d(x0, y0);
	glVertex2d(x1, y0);
	glVertex2d(x1, y1);
	glVertex2d(x0, y1);
	glEnd();
	glDisable(GL_LINE_STIPPLE);
}

// Whether the drag under way measures.
static int measuring(const struct vg *vg)
{
	return vg->down == BUTTON_RULER && vg->viewer->ruler;
}

// The ruler from the pixel of the press to (px, py), as the drawing is
// seen (x mirrored from below): dx, dy and the length in the drawing's
// units, and the angle in degrees counterclockwise from x.
static void measure(const struct vg *vg, int px, int py, double m[4])
{
	unseen(vg, (px - vg->ax) / vg->zoom, (vg->ay - py) / vg->zoom, m);
	m[0] *= across(vg);
	m[2] = hypot(m[0], m[1]);
	m[3] = atan2(m[1], m[0]) * HALF_TURN / PI;
}

// The line of the ruler and its ticks across its ends, white over
// black, in pixels from (x0, y0) to (x1, y1).
static void ruler_line(double x0, double y0, double x1, double y1)
{
	double d = hypot(x1 - x0, y1 - y0);
	double nx = -(y1 - y0) / d * RULER_TICK;
	double ny = (x1 - x0) / d * RULER_TICK;

	for (int k = 0; k < 2; k++) {
		glLineWidth(k ? 1 : RULER_UNDER);
		glColor3f((float)k, (float)k, (float)k);
		glBegin(GL_LINES);
		glVertex2d(x0, y0);
		glVertex2d(x1, y1);
		glVertex2d(x0 - nx, y0 - ny);
		glVertex2d(x0 + nx, y0 + ny);
		glVertex2d(x1 - nx, y1 - ny);
		glVertex2d(x1 + nx, y1 + ny);
		glEnd();
	}
	glLineWidth(1);
}

// The ruler of a middle drag under way, over the picture unmoved: its
// line from the middle of the pixel of the press to that of the
// pointer, and dx, dy, r in mm, mil and inches (a board) or in points,
// mm and inches (a sheet) and theta in degrees in a black box beyond
// the pointer, away from the line, in the window.
static void ruler(struct vg *vg)
{
	static const char *const name[] = { "dx", "dy", "r" };
	double x0 = vg->ax + PIXEL_MIDDLE;
	double y0 = vg->h - vg->ay - PIXEL_MIDDLE;
	double x1 = vg->lx + PIXEL_MIDDLE;
	double y1 = vg->h - vg->ly - PIXEL_MIDDLE;
	char t[RULER_LINES][RULER_LEN];
	double m[4];
	double w = 0;
	double h = (RULER_LINES * HELP_LEAD) + (2 * PAD_Y);
	double left = 0;
	double top = 0;

	if (!measuring(vg) || (vg->lx == vg->ax && vg->ly == vg->ay)) {
		return;
	}
	ruler_line(x0, y0, x1, y1);
	measure(vg, vg->lx, vg->ly, m);
	// Each fits: a name and three numbers.
	for (int k = 0; k < RULER_LINES - 1; k++) {
		if (vg->viewer->ruler == VG_RULER_PT) {
			(void)snprintf(t[k], sizeof t[k],
				       "%-5s %8.2f pt %8.3f mm %8.4f in",
				       name[k], m[k],
				       m[k] * MM_PER_INCH / PT_PER_INCH,
				       m[k] / PT_PER_INCH);
		} else {
			(void)snprintf(t[k], sizeof t[k],
				       "%-5s %8.3f mm %8.1f mil %8.4f in",
				       name[k], m[k], m[k] / MM_PER_MIL,
				       m[k] / MM_PER_INCH);
		}
	}
	(void)snprintf(t[RULER_LINES - 1], sizeof t[RULER_LINES - 1],
		       "theta %8.1f deg", m[3]);
	for (int k = 0; k < RULER_LINES; k++) {
		w = fmax(w, stroke_width(t[k], VG_CAP) + (2 * PAD_X));
	}
	left = vg->lx >= vg->ax ? x1 + RULER_GAP : x1 - RULER_GAP - w;
	top = vg->ly <= vg->ay ? y1 + RULER_GAP + h : y1 - RULER_GAP;
	left = fmax(0, fmin(left, vg->w - w));
	top = fmin(vg->h - vg->top, fmax(top, h));
	glColor3f(0, 0, 0);
	glRectd(left, top, left + w, top - h);
	glColor3f(1, 1, 1);
	for (int k = 0; k < RULER_LINES; k++) {
		vg_stroke(vg, left + PAD_X,
			  top - PAD_Y - VG_CAP - (k * HELP_LEAD), t[k]);
	}
}

// A middle drag let go at (px, py) away from the press: the ruler
// printed, "ruler X0 Y0 X1 Y1 DX DY R THETA", its ends in the
// drawing's coordinates, the rest as ruler shows them.
static void print_ruler(const struct vg *vg, int px, int py)
{
	struct vg_point a = vg_point_at(vg, vg->ax, vg->ay);
	struct vg_point b = vg_point_at(vg, px, py);
	double m[4];

	if (px == vg->ax && py == vg->ay) {
		return;
	}
	measure(vg, px, py, m);
	printf("ruler %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.1f\n", a.x, a.y, b.x,
	       b.y, m[0], m[1], m[2], m[3]);
}

// The dark runs of a file.
static int dark_run(const struct vg *vg, const struct vg_run *r)
{
	(void)vg;
	return r->dark;
}

// The color of the text found, lime (#80FF00), apart from the colors
// of the selection; in a light view green (#00A000).
static void find_ink(struct vg *vg, const struct vg_run *r)
{
	static const double lime[3] = { 0.5, 1, 0 };
	static const double green[3] = { 0, 0xa0 / 255.0, 0 };

	(void)r;
	vg_color(vg, vg->light ? green : lime, 1);
}

// A frame: the viewer's drawing in linear light, multisampled, over its
// ground; its overlay and the help as they are; the picture asked for.
// The picture, moved by (sx, sy) pixels, over the window cleared.
static void moved_picture(struct vg *vg, int sx, int sy)
{
	sx -= vg->mx;
	sy -= vg->my;
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glOrtho(0, vg->w, 0, vg->h, -1, 1);
	glDisable(GL_BLEND);
	glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glEnable(GL_TEXTURE_2D);
	glBindTexture(GL_TEXTURE_2D, vg->tex);
	glColor3f(1, 1, 1);
	// From its lower left in the texture, round its edges.
	double u = (double)vg->ox / vg->tw;
	double v = (double)vg->oy / vg->th;

	glBegin(GL_QUADS);
	glTexCoord2d(u, v);
	glVertex2i(sx, sy);
	glTexCoord2d(u + 1, v);
	glVertex2i(sx + vg->tw, sy);
	glTexCoord2d(u + 1, v + 1);
	glVertex2i(sx + vg->tw, sy + vg->th);
	glTexCoord2d(u, v + 1);
	glVertex2i(sx, sy + vg->th);
	glEnd();
	glBindTexture(GL_TEXTURE_2D, 0);
	glDisable(GL_TEXTURE_2D);
	glEnable(GL_BLEND);
	glPopMatrix();
}

// Sizes the buffers of the picture to tw by th.
static void size_picture(struct vg *vg, int tw, int th)
{
	GLint samples = 0;

	glGetIntegerv(GL_SAMPLES, &samples);
	glBindTexture(GL_TEXTURE_2D, vg->tex);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
	glTexImage2D(GL_TEXTURE_2D, 0, vg->srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8,
		     tw, th, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
	glBindTexture(GL_TEXTURE_2D, 0);
	glBindFramebuffer(GL_FRAMEBUFFER, vg->fbo);
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
			       GL_TEXTURE_2D, vg->tex, 0);
	glBindRenderbuffer(GL_RENDERBUFFER, vg->rcol);
	glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples,
					 vg->srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8,
					 tw, th);
	glBindRenderbuffer(GL_RENDERBUFFER, vg->rdep);
	glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples,
					 GL_DEPTH24_STENCIL8, tw, th);
	glBindRenderbuffer(GL_RENDERBUFFER, 0);
	glBindFramebuffer(GL_FRAMEBUFFER, vg->rfbo);
	glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
				  GL_RENDERBUFFER, vg->rcol);
	glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
				  GL_RENDERBUFFER, vg->rdep);
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	vg->tw = tw;
	vg->th = th;
}

// The margins of the picture for the window as it is: a quarter of it
// on each side, as far as the buffers may grow.
static void picture_margins(const struct vg *vg, int *mx, int *my)
{
	GLint most = 0;

	glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &most);
	*mx = vg->w / 4;
	*my = vg->h / 4;
	if (vg->w + (2 * *mx) > most) {
		*mx = most > vg->w ? (most - vg->w) / 2 : 0;
	}
	if (vg->h + (2 * *my) > most) {
		*my = most > vg->h ? (most - vg->h) / 2 : 0;
	}
}

// Whether the buffers of the picture are of the window as it is.
static int picture_fits(const struct vg *vg)
{
	int mx = 0;
	int my = 0;

	picture_margins(vg, &mx, &my);
	return vg->fbo && vg->mx == mx && vg->my == my &&
	       vg->tw == vg->w + (2 * mx) && vg->th == vg->h + (2 * my);
}

// Makes the buffers of the picture once and sizes them to the window
// with its margins, the one size a pan and a shot both draw in, so
// neither has them made anew for the other; returns whether there
// are.  Buffers sized anew are cleared, so they are in the memory of
// the GPU before a drag needs them.
static int picture_ready(struct vg *vg)
{
	if (picture_fits(vg)) {
		return 1;
	}
	picture_margins(vg, &vg->mx, &vg->my);
	if (!vg->fbo) {
		glGenFramebuffers(1, &vg->fbo);
		glGenFramebuffers(1, &vg->rfbo);
		glGenTextures(1, &vg->tex);
		glGenRenderbuffers(1, &vg->rcol);
		glGenRenderbuffers(1, &vg->rdep);
	}
	if (!vg->fbo || !vg->rfbo || !vg->tex || !vg->rcol || !vg->rdep) {
		return 0;
	}
	size_picture(vg, vg->w + (2 * vg->mx), vg->h + (2 * vg->my));
	vg->scene_ok = 0;
	glViewport(0, 0, vg->tw, vg->th);
	glBindFramebuffer(GL_FRAMEBUFFER, vg->rfbo);
	if (glCheckFramebufferStatus(GL_FRAMEBUFFER) ==
	    GL_FRAMEBUFFER_COMPLETE) {
		glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT |
			GL_DEPTH_BUFFER_BIT);
	}
	glBindFramebuffer(GL_FRAMEBUFFER, vg->fbo);
	if (glCheckFramebufferStatus(GL_FRAMEBUFFER) ==
	    GL_FRAMEBUFFER_COMPLETE) {
		glClear(GL_COLOR_BUFFER_BIT);
	}
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glViewport(0, 0, vg->w, vg->h);
	glFlush();
	return 1;
}

// Draws the picture at the view now: the drawing of the window and its
// margins (picture_margins), so a pan uncovers drawing, not blank.
// Returns whether it could.
static int make_picture(struct vg *vg)
{
	int w = vg->w;
	int h = vg->h;

	if (!picture_ready(vg)) {
		return 0;
	}
	glBindFramebuffer(GL_FRAMEBUFFER, vg->rfbo);
	if (glCheckFramebufferStatus(GL_FRAMEBUFFER) !=
	    GL_FRAMEBUFFER_COMPLETE) {
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		return 0;
	}
	glViewport(0, 0, vg->tw, vg->th);
	glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT |
		GL_DEPTH_BUFFER_BIT);
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	view_matrix(vg, vg->tw, vg->th);
	vg->w = vg->tw;
	vg->h = vg->th;
	vg->viewer->draw(vg);
	vg->w = w;
	vg->h = h;
	glPopMatrix();
	// The samples resolved as the window's are when it is shown (sRGB
	// off by then): averaged as stored, not in linear light, else
	// every soft edge comes out brighter while a button is down.
	glDisable(GL_FRAMEBUFFER_SRGB);
	glBindFramebuffer(GL_READ_FRAMEBUFFER, vg->rfbo);
	glBindFramebuffer(GL_DRAW_FRAMEBUFFER, vg->fbo);
	glBlitFramebuffer(0, 0, vg->tw, vg->th, 0, 0, vg->tw, vg->th,
			  GL_COLOR_BUFFER_BIT, GL_NEAREST);
	if (vg->srgb) {
		glEnable(GL_FRAMEBUFFER_SRGB);
	}
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glViewport(0, 0, w, h);
	vg->cx = vg->x;
	vg->cy = vg->y;
	vg->ox = vg->oy = 0;
	vg->scene_ok = 1;
	return 1;
}

// Draws into the picture its pixels from (qx, qy), w by h of them, at
// the view of the picture: in the buffers where the picture's lower
// left is (ox, oy), that rectangle cut where it wraps round their
// edges, each piece by itself.  The framebuffer of the picture's
// samples is bound.
static void picture_part(struct vg *vg, int qx, int qy, int w, int h)
{
	int tx = (vg->ox + qx) % vg->tw;
	int ty = (vg->oy + qy) % vg->th;
	double d[2];
	double x = vg->x;
	double y = vg->y;
	int ww = vg->w;
	int wh = vg->h;

	if (w <= 0 || h <= 0) {
		return;
	}
	if (tx + w > vg->tw) {
		picture_part(vg, qx, qy, vg->tw - tx, h);
		picture_part(vg, qx + vg->tw - tx, qy, w - (vg->tw - tx), h);
		return;
	}
	if (ty + h > vg->th) {
		picture_part(vg, qx, qy, w, vg->th - ty);
		picture_part(vg, qx, qy + vg->th - ty, w, h - (vg->th - ty));
		return;
	}
	// The view of the piece: its middle, as the picture's view has it.
	unseen(vg, (qx + (w / 2.0) - (vg->tw / 2.0)) / vg->zoom,
	       (qy + (h / 2.0) - (vg->th / 2.0)) / vg->zoom, d);
	vg->x = vg->cx + d[0];
	vg->y = vg->cy + d[1];
	vg->w = w;
	vg->h = h;
	glEnable(GL_SCISSOR_TEST);
	glScissor(tx, ty, w, h);
	glViewport(tx, ty, w, h);
	glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT |
		GL_DEPTH_BUFFER_BIT);
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	view_matrix(vg, w, h);
	vg->viewer->draw(vg);
	glPopMatrix();
	vg->x = x;
	vg->y = y;
	vg->w = ww;
	vg->h = wh;
	// Its samples resolved as make_picture resolves them.
	glDisable(GL_FRAMEBUFFER_SRGB);
	glBindFramebuffer(GL_DRAW_FRAMEBUFFER, vg->fbo);
	glBlitFramebuffer(tx, ty, tx + w, ty + h, tx, ty, tx + w, ty + h,
			  GL_COLOR_BUFFER_BIT, GL_NEAREST);
	glBindFramebuffer(GL_FRAMEBUFFER, vg->rfbo);
	if (vg->srgb) {
		glEnable(GL_FRAMEBUFFER_SRGB);
	}
	glDisable(GL_SCISSOR_TEST);
}

// The picture moved by (sx, sy) pixels, as shown, made the picture at
// the view so moved: what it holds still kept, where it is in its
// buffers moved, and only what the move uncovers drawn.  Returns
// whether it could; else the picture is to be made anew.
static int shift_picture(struct vg *vg, int sx, int sy)
{
	double d[2];

	if (abs(sx) >= vg->tw || abs(sy) >= vg->th || !picture_fits(vg)) {
		return 0;
	}
	glBindFramebuffer(GL_FRAMEBUFFER, vg->rfbo);
	if (glCheckFramebufferStatus(GL_FRAMEBUFFER) !=
	    GL_FRAMEBUFFER_COMPLETE) {
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		return 0;
	}
	// Its middle where the pixels moved put it; its pixel q is the one
	// at q - (sx, sy) before.
	unseen(vg, sx / vg->zoom, sy / vg->zoom, d);
	vg->cx -= d[0];
	vg->cy -= d[1];
	vg->ox = (((vg->ox - sx) % vg->tw) + vg->tw) % vg->tw;
	vg->oy = (((vg->oy - sy) % vg->th) + vg->th) % vg->th;
	// The columns uncovered, whole, and the rows uncovered beside them.
	int c0 = sx > 0 ? 0 : vg->tw + sx;
	int r0 = sy > 0 ? 0 : vg->th + sy;
	int keep0 = sx > 0 ? sx : 0;

	picture_part(vg, c0, 0, abs(sx), vg->th);
	picture_part(vg, keep0, r0, vg->tw - abs(sx), abs(sy));
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glViewport(0, 0, vg->w, vg->h);
	return 1;
}

// The viewer's drawing.  Once a drag moves it is drawn as a picture
// larger than the window, and a frame of the drag shows the picture
// moved with the view, so a pan or a box grows at the speed of the
// window, not of the drawing; when a pan passes its margin the picture
// is moved and what that uncovers drawn (shift_picture); it is made
// anew when the drag pauses (vg_loop) and when it ends.
// A button held still shows the drawing as it was.
// The picture is sRGB as the window is, so its samples are resolved as
// the window's are and come back as they were.
static void draw_scene(struct vg *vg)
{
	double v[2];
	int sx = 0;
	int sy = 0;

	seen(vg, vg->cx - vg->x, vg->cy - vg->y, v);
	sx = (int)lround(v[0] * vg->zoom);
	sy = (int)lround(v[1] * vg->zoom);

	// A shot is of the drawing: the picture's buffers hold it.
	if (*vg->shot) {
		vg->viewer->draw(vg);
		return;
	}
	if (vg->down && vg->moved && vg->scene_ok &&
	    (abs(sx) > vg->mx || abs(sy) > vg->my)) {
		vg->scene_ok = shift_picture(vg, sx, sy);
		sx = sy = 0;
	}
	if (vg->down && vg->moved && !vg->scene_ok) {
		vg->scene_ok = make_picture(vg);
		sx = sy = 0;
	}
	if (!vg->down || !vg->moved || !vg->scene_ok) {
		vg->viewer->draw(vg);
		vg->scene_ok = 0;
		return;
	}
	moved_picture(vg, sx, sy);
}

// Whether the picture shown is of a view moved since: the drawing is
// due when the drag pauses.
static int picture_moved(const struct vg *vg)
{
	return vg->down && vg->scene_ok && (vg->cx != vg->x || vg->cy != vg->y);
}

// The notes (o): remarks of the user's, each at a point of a page or a
// side (the viewer's where), kept in the file of the notes by records
// only ever appended, a line each, read back at the start:
//
//	note ID add|edit|delete TIME WHERE at X Y [sel|under ...] [text "..."]
//
// a note added, its text edited, or deleted (that with ID, TIME, WHERE
// and the point alone).  Shown as markers: the pointer over one shows
// its text, a click on one opens its box again.

struct vg_note {
	long id;
	char where[VG_FIND_LEN];
	double x, y;
	char *text, *sel; // Its SEL, NULL for none.
};

enum {
	NOTE_STAMP = 32, // Room for a time, as 2026-12-14T22:10:00Z,
	NOTE_OP = 8, // and for add, edit or delete.
	NOTE_PAD = 4, // The margin of the number of a marker,
	NOTE_TAIL = 7, // and its tail, from its point up.
	NOTE_GAP = 6, // The gap between the parts of the box.
	NOTE_COLS = 40, // The characters of a line of a note, the most,
	NOTE_LEAST = 8, // and the least, whatever the window,
	NOTE_ROWS = (VG_NOTE_LEN / NOTE_LEAST) + 1, // and its lines.
	DEL = 0x7F, // The character of no print past the printable ones.
	CHAR_BITS = 8, // The format of a property of characters.
	NOTE_MODE = 0644, // The mode of the file of the notes, made.
	TYPING_PID_LEN = 32, // Room for ".typing." and a PID.
	WAIT_MS = 200, // How often -w looks at the markers,
	DECIMAL_BASE = 10 // and the base of a marker's PID.
};

// The color of a marker, and of one under the pointer, as shown (the
// overlay is not in linear light).
static const double note_ink[3] = { 1, 0.75, 0.1 };
static const double note_lit[3] = { 1, 0.95, 0.5 };
static const double note_sel_ink[3] = { 0.2, 0.35, 0.7 }; // Text selected.
#define NOTE_SHARE 0.6 // The share of the window a note's line takes, the most.

// The index of the note of id, -1 for none.
static long note_index(const struct vg *vg, long id)
{
	for (size_t i = 0; i < vg->nnotes; i++) {
		if (vg->notes[i].id == id) {
			return (long)i;
		}
	}
	return -1;
}

// The text quoted from q (past its opening quote), \" and \\ as " and
// \, into a new string; NULL if no quote closes it.
static char *unquote(const char *q)
{
	char *t = xmalloc(strlen(q) + 1);
	size_t n = 0;

	for (; *q && *q != '"'; q++) {
		if (*q == '\\' && q[1]) {
			q++;
		}
		t[n++] = *q;
	}
	if (*q != '"') {
		free(t);
		return NULL;
	}
	t[n] = 0;
	return t;
}

// A record of the file of the notes into nt and its op (add, edit or
// delete); whether it is one.  A delete needs its id alone ("note ID
// delete", as another program may write it), the rest of it passed
// over.  The text is the last text field: a quote within it is
// escaped, so none inside looks like its start.
static int note_parse(const char *line, struct vg_note *nt, char op[NOTE_OP])
{
	const char *w = NULL;
	const char *at = NULL;
	const char *t = NULL;
	char *e = NULL;
	char *f = NULL;
	int n = 0;

	memset(nt, 0, sizeof *nt);
	if (sscanf(line, "note %ld %7s%n", &nt->id, op, &n) < 2 || !n ||
	    (strcmp(op, "add") && strcmp(op, "edit") && strcmp(op, "delete")) ||
	    !isspace((unsigned char)line[n])) {
		return 0;
	}
	if (!strcmp(op, "delete")) {
		return 1;
	}
	n = 0;
	if (sscanf(line, "note %*s %*s %*s%n", &n) != 0 || !n) {
		return 0;
	}
	w = line + n;
	at = strstr(w, " at ");
	if (!at || (size_t)(at - w) >= sizeof nt->where) {
		return 0;
	}
	w += *w == ' ' && w < at;
	memcpy(nt->where, w, (size_t)(at - w));
	nt->where[at - w] = 0;
	nt->x = strtod(at + strlen(" at "), &e);
	nt->y = strtod(e, &f);
	if (e == at + strlen(" at ") || f == e) {
		return 0;
	}
	for (const char *s = strstr(f, " text \""); s;
	     s = strstr(s + 1, " text \"")) {
		t = s;
	}
	nt->text = t ? unquote(t + strlen(" text \"")) : NULL;
	while (t && f < t && *f == ' ') {
		f++;
	}
	if (nt->text && f < t) {
		nt->sel = xmalloc((size_t)(t - f) + 1);
		memcpy(nt->sel, f, (size_t)(t - f));
		nt->sel[t - f] = 0;
	}
	return nt->text != NULL;
}

// A record read applied to the notes: a note added or edited (nt's
// text taken), or deleted.
static void note_apply(struct vg *vg, struct vg_note *nt, const char *op)
{
	long i = note_index(vg, nt->id);

	if (!strcmp(op, "delete")) {
		if (i >= 0) {
			free(vg->notes[i].text);
			free(vg->notes[i].sel);
			vg->nnotes--;
			memmove(vg->notes + i, vg->notes + i + 1,
				(vg->nnotes - (size_t)i) * sizeof *vg->notes);
		}
		free(nt->text);
		free(nt->sel);
		return;
	}
	if (i < 0) {
		vg->notes = xrealloc(vg->notes,
				     (vg->nnotes + 1) * sizeof *vg->notes);
		vg->notes[vg->nnotes++] = *nt;
	} else {
		free(vg->notes[i].text);
		free(vg->notes[i].sel);
		vg->notes[i] = *nt;
	}
}

// The record in the n bytes of a line of the file of the notes: from
// its first "note ", what comes before it (NULs of a block a crash
// left unwritten, any other junk) passed over; NULL for none.
static const char *record_in(const char *line, size_t n)
{
	for (size_t i = 0; i + strlen("note ") <= n; i++) {
		if (!memcmp(line + i, "note ", strlen("note "))) {
			return line + i;
		}
	}
	return NULL;
}

// A line of the file of the notes that is no record, the n bytes of
// line (the note_line-th): told on stderr, FILE:LINE, once a line; a
// line of blanks alone passed over.
static void note_junk(struct vg *vg, const char *line, size_t n)
{
	size_t i = 0;

	while (i < n && (!line[i] || isspace((unsigned char)line[i]))) {
		i++;
	}
	if (i == n || vg->note_line <= vg->note_told) {
		return;
	}
	vg->note_told = vg->note_line;
	(void)fprintf(stderr, "%s:%ld: not a note record, passed over\n",
		      vg->note_path, vg->note_line);
}

// The notes all forgotten.
static void notes_clear(struct vg *vg)
{
	for (size_t i = 0; i < vg->nnotes; i++) {
		free(vg->notes[i].text);
		free(vg->notes[i].sel);
	}
	vg->nnotes = 0;
}

// Follows the file of the notes: the lines added to it since it was
// last read applied, whole lines alone; with scratch, or the file
// another (replaced), shorter (cut) or changed but not longer, the
// notes made anew from it all; the file gone that was there, none.  A
// file never there leaves the notes as they are (kept in the window
// alone).  The next id goes past every id read.  Lines not records are
// passed over.  Whether the notes may have changed.
static int notes_follow(struct vg *vg, int scratch)
{
	struct stat st;
	FILE *f = NULL;
	char *line = NULL;
	size_t cap = 0;
	long n = 0;
	int changed = 0;

	if (!*vg->note_path) {
		return 0;
	}
	f = fopen(vg->note_path, "r");
	if (!f || fstat(fileno(f), &st) != 0) {
		changed = vg->note_seen;
		if (changed) {
			notes_clear(vg);
		}
		vg->note_seen = 0;
		vg->note_off = 0;
		vg->note_line = 0;
		if (f) {
			(void)fclose(f);
		}
		return changed;
	}
	if (scratch || !vg->note_seen ||
	    (unsigned long long)st.st_dev != vg->note_dev ||
	    (unsigned long long)st.st_ino != vg->note_ino ||
	    (long long)st.st_size < vg->note_off ||
	    ((long long)st.st_size == vg->note_off &&
	     ((long long)st.st_mtim.tv_sec != vg->note_mtime[0] ||
	      (long long)st.st_mtim.tv_nsec != vg->note_mtime[1]))) {
		notes_clear(vg);
		vg->note_off = 0;
		vg->note_line = 0;
		changed = 1;
	} else if ((long long)st.st_size == vg->note_off ||
		   fseeko(f, (off_t)vg->note_off, SEEK_SET) != 0) {
		(void)fclose(f);
		return 0;
	}
	while ((n = get_line(&line, &cap, f)) > 0 && line[n - 1] == '\n') {
		struct vg_note nt;
		char op[NOTE_OP];
		const char *r = record_in(line, (size_t)n);

		vg->note_off += n;
		vg->note_line++;
		if (!r || !note_parse(r, &nt, op)) {
			note_junk(vg, line, (size_t)n);
			continue;
		}
		if (nt.id >= vg->note_next) {
			vg->note_next = nt.id + 1;
		}
		note_apply(vg, &nt, op);
		changed = 1;
	}
	free(line);
	// As it is once read: a line added since is read next time.
	if (fstat(fileno(f), &st) == 0) {
		vg->note_seen = 1;
		vg->note_dev = (unsigned long long)st.st_dev;
		vg->note_ino = (unsigned long long)st.st_ino;
		vg->note_mtime[0] = (long long)st.st_mtim.tv_sec;
		vg->note_mtime[1] = (long long)st.st_mtim.tv_nsec;
	}
	(void)fclose(f);
	return changed;
}

// The next line of *sel, a note's SEL (its lines joined by " ; ", the
// first after its first word), k long, *sel left for the next; NULL for
// none.
static const char *sel_next(const char **sel, size_t *k)
{
	const char *s = *sel ? strchr(*sel, ' ') : NULL;
	const char *e = NULL;

	if (!s) {
		*sel = NULL;
		return NULL;
	}
	e = strstr(++s, " ; ");
	*k = e ? (size_t)(e - s) : strlen(s);
	*sel = e ? e + 2 : NULL; // At the blank before the next.
	return s;
}

// -l: the notes open, as the file of the notes leaves them, on stdout
// a line each, "note ID WHERE at X Y text \"TEXT\"" in the order they
// were added, the moves of a note of moves before its text; then the
// viewer ends.
static void notes_list(struct vg *vg)
{
	int places = vg->viewer->places;

	for (size_t i = 0; i < vg->nnotes; i++) {
		const struct vg_note *nt = &vg->notes[i];
		const char *sel = nt->sel;
		const char *sep = " ";
		size_t k = 0;

		(void)printf("note %ld %s%sat %.*f %.*f", nt->id, nt->where,
			     *nt->where ? " " : "", places, nt->x, places,
			     nt->y);
		for (const char *l = sel_next(&sel, &k); l;
		     l = sel_next(&sel, &k)) {
			if (!strncmp(l, "move ", strlen("move "))) {
				(void)printf("%s%.*s", sep, (int)k, l);
				sep = " ; ";
			}
		}
		(void)printf(" text \"");
		for (const char *c = nt->text; *c; c++) {
			(void)printf("%s%c",
				     *c == '"' || *c == '\\' ? "\\" : "", *c);
		}
		(void)printf("\"\n");
	}
	exit(fflush(stdout) == 0 ? 0 : 2);
}

// A line being made: its text, length and room.
struct line {
	char *s;
	size_t n, cap;
};

// Adds to l, as printf.
static void line_put(struct line *l, const char *fmt, ...)
{
	va_list ap;
	int n = 0;

	va_start(ap, fmt);
	n = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	if (l->n + (size_t)n + 1 > l->cap) {
		l->cap = (2 * l->cap) + (size_t)n + 1;
		l->s = xrealloc(l->s, l->cap);
	}
	va_start(ap, fmt);
	(void)vsnprintf(l->s + l->n, (size_t)n + 1, fmt, ap);
	va_end(ap);
	l->n += (size_t)n;
}

// Appends the record of op (add, edit, delete) of note nt to the file
// of the notes, with sel (what the note says of the selection) and the
// text but of a delete: a whole line in one write, so a reader sees
// the line whole or none of it.  A file that cannot be written is told
// once; the notes are kept all the same.
static void note_write(struct vg *vg, const struct vg_note *nt, const char *op,
		       const char *sel)
{
	char stamp[NOTE_STAMP];
	time_t now = time(NULL);
	struct tm tm;
	struct line l = { NULL, 0, 0 };
	int places = vg->viewer->places;
	int fd = -1;
	ssize_t r = -1;
	int e = 0;

	if (!*vg->note_path) {
		return;
	}
	if (!gmtime_r(&now, &tm) ||
	    !strftime(stamp, sizeof stamp, "%Y-%m-%dT%H:%M:%SZ", &tm)) {
		(void)strcpy(stamp, "?");
	}
	line_put(&l, "note %ld %s %s%s%s at %.*f %.*f", nt->id, op, stamp,
		 *nt->where ? " " : "", nt->where, places, nt->x, places,
		 nt->y);
	if (strcmp(op, "delete") != 0) {
		line_put(&l, " %s text \"", sel);
		for (const char *c = nt->text; *c; c++) {
			line_put(&l, "%s%c",
				 *c == '"' || *c == '\\' ? "\\" : "", *c);
		}
		line_put(&l, "\"");
	}
	line_put(&l, "\n");
	fd = open(vg->note_path, O_WRONLY | O_APPEND | O_CREAT, NOTE_MODE);
	r = fd >= 0 ? write(fd, l.s, l.n) : -1;
	// On the disk before it is told done, so a crash leaves it whole.
	if (r >= 0 && fsync(fd) != 0) {
		r = -1;
	}
	e = errno;
	if (fd >= 0 && close(fd) != 0 && r >= 0) {
		r = -1;
		e = errno;
	}
	if ((r < 0 || (size_t)r != l.n) && !vg->note_warned) {
		(void)fprintf(stderr,
			      "%s: cannot write %s (%s); the notes are kept "
			      "in the window alone\n",
			      vg->viewer->name, vg->note_path,
			      r < 0 ? strerror(e) : "a short write");
		vg->note_warned = 1;
	}
	free(l.s);
}

// What a click at pixel (px, py) would select, as it says it (a group
// of parts, the viewer's own, a part), said to nothing: a new string,
// "" for nothing.
static char *under_text(struct vg *vg, int px, int py)
{
	size_t was = vg->nsaying;
	int quiet = vg->quiet;
	unsigned char *in = NULL;
	int group = 0;
	char *t = NULL;

	vg->quiet = 1;
	if (vg->viewer->group_at) {
		in = xcalloc(vg->nparts + 1, 1);
		group = vg->viewer->group_at(vg, px, py, in);
	}
	if (group) {
		vg_say(vg, "select\n");
		for (size_t p = 0; p < vg->nparts; p++) {
			if (in[p]) {
				vg_say(vg, "add %s\n",
				       vg_part_name(vg, (int)p));
			}
		}
	} else if (!vg->viewer->under || !vg->viewer->under(vg, px, py)) {
		struct vg_point w = vg_point_at(vg, px, py);
		int part =
			vg->viewer->pick(vg, w.x, w.y, PICK_PIXELS / vg->zoom);

		if (part >= 0) {
			vg_say(vg, "select %s\n", vg_part_name(vg, part));
		}
	}
	free(in);
	t = xmalloc(vg->nsaying - was + 1);
	if (vg->nsaying > was) {
		memcpy(t, vg->saying + was, vg->nsaying - was);
	}
	t[vg->nsaying - was] = 0;
	vg->nsaying = was;
	vg->quiet = quiet;
	return t;
}

// What a note says of the selection: "sel" and the lines of the file
// of the selection, with any selected; else "under" and what a click
// at pixel (px, py) would select; the lines joined by " ; ", "none"
// for none.  A new string.
static char *note_sel(struct vg *vg, int px, int py)
{
	int sel = vg->told && *vg->told;
	char *t = sel ? xstrdup(vg->told) : under_text(vg, px, py);
	struct line l = { NULL, 0, 0 };
	size_t k = 0;

	line_put(&l, "%s", sel ? "sel" : "under");
	for (const char *s = t; *s; s += k + (s[k] == '\n')) {
		k = strcspn(s, "\n");
		line_put(&l, "%s%.*s", s == t ? " " : " ; ", (int)k, s);
	}
	if (!*t) {
		line_put(&l, " none");
	}
	free(t);
	return l.s;
}

// The pixel of the window (y down) of point (x, y) of the drawing.
static void pixel_of(const struct vg *vg, double x, double y, double *px,
		     double *py)
{
	double v[2];

	seen(vg, x - vg->x, y - vg->y, v);
	*px = (vg->w / 2) + (v[0] * vg->zoom);
	*py = (vg->h / 2) - (v[1] * vg->zoom);
}

// What the viewer shows, as the notes name it (where), into s.
static void where_now(struct vg *vg, char s[VG_FIND_LEN])
{
	*s = 0;
	if (vg->viewer->where) {
		vg->viewer->where(vg, s, VG_FIND_LEN);
	}
}

// The box of the marker of note i, in pixels of the frame (y up): its
// left, bottom, right and top, its tail below it to the point.
static void marker_box(const struct vg *vg, size_t i, double b[4])
{
	char id[COUNT_LEN];
	double px = 0;
	double py = 0;

	(void)snprintf(id, sizeof id, "%ld", vg->notes[i].id);
	pixel_of(vg, vg->notes[i].x, vg->notes[i].y, &px, &py);
	b[0] = px;
	b[1] = vg->h - py + NOTE_TAIL;
	b[2] = b[0] + stroke_width(id, VG_CAP) + (2 * NOTE_PAD);
	b[3] = b[1] + VG_CAP + (2 * NOTE_PAD);
}

// The note whose marker (its box, not its tail, so its point is still
// clicked through) is under pixel (px, py) of the window, of
// those shown, the last; -1 for none.
static long note_at(struct vg *vg, int px, int py)
{
	char where[VG_FIND_LEN];
	long at = -1;
	double b[4];
	double y = vg->h - py;

	where_now(vg, where);
	for (size_t i = 0; px >= 0 && i < vg->nnotes; i++) {
		marker_box(vg, i, b);
		if (!strcmp(vg->notes[i].where, where) && px >= b[0] &&
		    px <= b[2] && y >= b[1] && y <= b[3]) {
			at = (long)i;
		}
	}
	return at;
}

// Whether a line of sel, a note's SEL (its lines joined by " ; ", the
// first after its first word), is word and name.
static int sel_line(const char *sel, const char *word, const char *name)
{
	size_t nw = strlen(word);
	size_t nn = strlen(name);
	size_t k = 0;

	for (const char *s = sel_next(&sel, &k); s; s = sel_next(&sel, &k)) {
		if (k == nw + 1 + nn && !strncmp(s, word, nw) && s[nw] == ' ' &&
		    !strncmp(s + nw + 1, name, nn)) {
			return 1;
		}
	}
	return 0;
}

const char *vg_note_sel(const struct vg *vg)
{
	if (vg->note_hover >= 0 && (size_t)vg->note_hover < vg->nnotes) {
		return vg->notes[vg->note_hover].sel;
	}
	return NULL;
}

int vg_note_says(const struct vg *vg, const char *word, const char *name)
{
	const char *sel = vg_note_sel(vg);

	return sel && sel_line(sel, word, name);
}

int vg_note_names(struct vg *vg, int part, int net)
{
	const char *sel = vg_note_sel(vg);

	if (!sel) {
		return 0;
	}
	if (part >= 0) {
		const char *name = vg_part_name(vg, part);

		return sel_line(sel, "select", name) ||
		       sel_line(sel, "add", name);
	}
	if (net >= 0) {
		const char *name = vg_net_name(vg, net);

		return sel_line(sel, "net", name) ||
		       sel_line(sel, "add net", name);
	}
	return 0;
}

// The marker of a box open: NOTES.typing.PID beside the file of the
// notes, holding the viewer's PID, while the box is open (for -w);
// its path, and whether it is there, for every way the viewer ends.
static char typing_path[VG_SHOT_LEN + TYPING_PID_LEN];
static volatile sig_atomic_t typing_made;

static void typing_drop(void)
{
	if (typing_made) {
		typing_made = 0;
		(void)unlink(typing_path);
	}
}

// The marker made, as a box opens; one that cannot be made told once.
static void typing_make(const struct vg *vg)
{
	static int warned;
	char pid[TYPING_PID_LEN];
	int n = snprintf(pid, sizeof pid, "%ld\n", (long)getpid());
	int r = snprintf(typing_path, sizeof typing_path, "%s.typing.%ld",
			 vg->note_path, (long)getpid());
	int fd = -1;
	const char *why = "too long a path";

	if (!*vg->note_path || typing_made) {
		return;
	}
	if (r > 0 && (size_t)r < sizeof typing_path) {
		fd = open(typing_path, O_WRONLY | O_CREAT | O_TRUNC, NOTE_MODE);
		why = NULL;
	}
	if (fd >= 0) {
		typing_made = 1;
		if (write(fd, pid, (size_t)n) != n) {
			why = strerror(errno);
		}
		if (close(fd) != 0 && !why) {
			why = strerror(errno);
		}
	} else if (!why) {
		why = strerror(errno);
	}
	if (why && !warned) {
		(void)fprintf(stderr,
			      "%s: cannot write %s (%s); -w does not see the "
			      "box\n",
			      vg->viewer->name, typing_path, why);
		warned = 1;
	}
}

// The box asked at the pixel of want: of the note whose marker is
// there, else a new note at the point there; what it says of the
// selection as the selection is now.
static void note_open(struct vg *vg)
{
	long i = note_at(vg, vg->want_x, vg->want_y);
	struct vg_point w = vg_point_at(vg, vg->want_x, vg->want_y);
	double px = vg->want_x;
	double py = vg->want_y;

	vg->note_want = 0;
	vg->noting = 1;
	typing_make(vg);
	vg->note_edit = i >= 0 ? vg->notes[i].id : 0;
	if (i >= 0) {
		const struct vg_note *nt = &vg->notes[i];

		(void)snprintf(vg->note_where, sizeof vg->note_where, "%s",
			       nt->where);
		vg->note_x = nt->x;
		vg->note_y = nt->y;
		(void)snprintf(vg->note_text, sizeof vg->note_text, "%s",
			       nt->text);
		vg->note_cur = vg->note_mark = strlen(vg->note_text);
		pixel_of(vg, nt->x, nt->y, &px, &py);
		vg->note_goal = -1;
	} else {
		where_now(vg, vg->note_where);
		vg->note_x = w.x;
		vg->note_y = w.y;
		*vg->note_text = 0;
		vg->note_cur = vg->note_mark = 0;
		vg->note_goal = -1;
	}
	free(vg->note_sel);
	vg->note_sel = note_sel(vg, (int)lround(px), (int)lround(py));
}

static void note_close(struct vg *vg)
{
	typing_drop();
	vg->noting = 0;
	vg->note_drag = 0;
	free(vg->note_sel);
	vg->note_sel = NULL;
}

// The file of the notes followed (notes_follow): a frame due if they
// changed; the box of a note deleted meanwhile closed, unwritten.
static void notes_replay(struct vg *vg, int scratch)
{
	if (!notes_follow(vg, scratch)) {
		return;
	}
	vg->redraw = 1;
	if (vg->noting && vg->note_edit && note_index(vg, vg->note_edit) < 0) {
		note_close(vg);
	}
}

// The file of the notes looked at each WATCH_MS, for what others
// write to it.
static void notes_watch(struct vg *vg)
{
	struct timespec t;
	long long now = 0;

	if (!*vg->note_path || clock_gettime(CLOCK_MONOTONIC, &t) != 0) {
		return;
	}
	now = ((long long)t.tv_sec * 1000) + (t.tv_nsec / 1000000);
	if (now - vg->note_watched >= WATCH_MS) {
		vg->note_watched = now;
		notes_replay(vg, 0);
	}
}

// The moves of parts (m), and of a board's text statements and
// designators: the parts and texts selected, or what is under the
// pointer, follow it, and a click leaves a note of where they go, its
// SEL "sel", they as a selection's lines, and a line each:
//
//	move NAME REF WHERE from X Y rot R to X Y rot R by DX DY
//	move text FILE:LINE WHERE from X Y rot R to X Y rot R by DX DY "TEXT"
//	move ref FILE:LINE WHERE from X Y rot R to X Y rot R by DX DY NAME REF
//
// WHERE a sheet's "page N [unit UNIT] [mirror]" or a board's "top" or
// "bottom", the rest in the source's own units and degrees, a ", \ or ;
// of TEXT after a \ (so it holds no " ; "), FILE:LINE - for a designator
// no ref statement places.  While the note is open and the source has
// the thing at the first place, it is drawn at the second
// (vg_turn_part), its old place dimmed.
enum {
	MOVE_NAME = 256, // Room for the name of a part, for a text and
	MOVE_REF = 64, // its FILE:LINE; for a designator and a unit.
	MOVE_UNIT = 32,
	MOVE_DEG = 90, // A quarter turn, in degrees.
	MOVE_LINES = 12, // The places moved that get a line, the most.
	MOVE_LEN = 200 // Room for what is said of a move under way.
};
#define MOVE_TOL 1e-4 // Places this near are one, in the source's units.
#define MOVE_ROUND 1e4 // A place is kept to so many parts of a unit.
static const char move_words[] =
	"move to the new place, exact or approximate as fits, and rewire "
	"or reroute to suit";

struct move {
	char name[MOVE_NAME], ref[MOVE_REF], unit[MOVE_UNIT];
	// Of a text statement, or a designator (text ""): its FILE:LINE, or
	// "-"; of a part "".
	char text[MOVE_NAME], src[MOVE_NAME];
	int page, side, mirror; // Side 1 the top, -1 the bottom, of a board.
	int val, just; // A label of a sheet: its val, else ref; its alignment.
	double from[2], to[2];
	int rot, to_rot;
};

// A place of a part shown moved or carried: the part, its file and
// place there (a board's: NULL and -1), or of a text (-1) or a designator
// its file and its index there (vg_source), its move, and where it was
// seen as the move under way began.
struct vg_moved {
	int part, piece;
	struct vg_file *f;
	struct move m;
	double seen[2];
	int seen_rot;
	int upright; // Not turned by r: a designator its part takes along.
};

// The line t of a SEL into m; whether it is the move of a text, a
// designator or a label.
static int move_text(const char *t, struct move *m)
{
	static const char head[][sizeof "move text "] = { "move text ",
							  "move ref ",
							  "move val " };
	int ref = !strncmp(t, head[1], strlen(head[1])) ? 1 :
		  !strncmp(t, head[2], strlen(head[2])) ? 2 :
							  0;
	const char *s = t + strlen(head[ref]);
	const char *top = strstr(t, " top from ");
	const char *f = strstr(t, " bottom from ");
	const char *pg = strstr(t, " page ");
	const char *fr = NULL; // The from of f.
	size_t k = 0;
	int n = 0;

	m->side = top && (!f || top < f) ? 1 : -1;
	f = m->side > 0 ? top : f;
	if (pg && (!f || pg < f) &&
	    sscanf(pg, " page %d from%n", &m->page, &n) == 1 && n &&
	    pg[n] == ' ') {
		m->side = 0; // A sheet's.
		f = pg;
	}
	n = 0;
	fr = f ? strstr(f, "from ") : NULL;
	if (strncmp(t, head[ref], strlen(head[ref])) != 0 || !fr || f <= s ||
	    (size_t)(f - s) >= sizeof m->src ||
	    sscanf(fr, "from %lf %lf rot %d to %lf %lf rot %d by %*f %*f %n",
		   &m->from[0], &m->from[1], &m->rot, &m->to[0], &m->to[1],
		   &m->to_rot, &n) != 6 ||
	    !n || (m->to_rot - m->rot) % MOVE_DEG != 0) {
		return 0;
	}
	memcpy(m->src, s, (size_t)(f - s));
	f = fr + n;
	m->val = ref == 2;
	if (ref) {
		static const char *const justs[] = { "left", "middle",
						     "right" };
		char just[8] = "";

		n = sscanf(f, "%255s %63s %7s", m->name, m->ref, just);
		while (m->just < 3 && strcmp(just, justs[m->just]) != 0) {
			m->just++;
		}
		if (m->side) {
			m->just = 0;
			return n == 2 && !m->val;
		}
		return n == 3 && m->just < 3;
	}
	if (*f++ != '"') {
		return 0;
	}
	for (; *f && *f != '"'; f++) {
		f += *f == '\\' && f[1];
		if (k + 1 >= sizeof m->text) {
			return 0;
		}
		m->text[k++] = *f;
	}
	return k && *f == '"' && !f[1];
}

// The line s of a SEL into m; whether it is a move.
static int move_parse(const char *s, size_t k, struct move *m)
{
	char t[(3 * MOVE_NAME) + MOVE_LEN]; // A text may double.
	char *u = NULL;
	const char *f = NULL;
	char w[MOVE_REF];
	int n = 0;

	memset(m, 0, sizeof *m);
	(void)snprintf(t, sizeof t, "%.*s", (int)k, s);
	if (k < sizeof t && move_text(t, m)) {
		return 1;
	}
	memset(m, 0, sizeof *m);
	if (k >= sizeof t ||
	    sscanf(t, "move %255s %63s %63s %n", m->name, m->ref, w, &n) != 3 ||
	    !n) {
		return 0;
	}
	m->side = !strcmp(w, "top") ? 1 : !strcmp(w, "bottom") ? -1 : 0;
	u = t + n;
	f = strstr(u, "from ");
	if (!f || (!m->side && (strcmp(w, "page") != 0 ||
				sscanf(u, "%d", &m->page) != 1))) {
		return 0;
	}
	u = strstr(u, "unit ");
	if (u && u < f) {
		(void)sscanf(u, "unit %31s", m->unit);
	}
	u = strstr(t + n, "mirror ");
	m->mirror = u && u < f;
	return sscanf(f, "from %lf %lf rot %d to %lf %lf rot %d", &m->from[0],
		      &m->from[1], &m->rot, &m->to[0], &m->to[1],
		      &m->to_rot) == 6 &&
	       m->rot % (MOVE_DEG / 2) == 0 &&
	       (m->to_rot - m->rot) % MOVE_DEG == 0;
}

// The next move of *sel (sel_next) into m; 0 for none.
static int move_next(const char **sel, struct move *m)
{
	size_t k = 0;

	for (const char *s = sel_next(sel, &k); s; s = sel_next(sel, &k)) {
		if (move_parse(s, k, m)) {
			return 1;
		}
	}
	return 0;
}

static int has_moves(const struct vg_note *nt)
{
	const char *sel = nt->sel;
	struct move m;

	return move_next(&sel, &m);
}

// Adds a blank and v to l as a source says it, with no zeros it needs
// not.
static void put_number(struct line *l, double v)
{
	char t[MOVE_REF];
	size_t n = 0;

	(void)snprintf(t, sizeof t, "%.4f", round(v * MOVE_ROUND) / MOVE_ROUND);
	n = strlen(t);
	while (t[n - 1] == '0') {
		t[--n] = 0;
	}
	if (t[n - 1] == '.') {
		t[--n] = 0;
	}
	line_put(l, " %s", strcmp(t, "-0") != 0 ? t : "0");
}

static void put_move(struct line *l, const struct move *m)
{
	if (*m->src) {
		line_put(l, "move %s %s ",
			 *m->text ? "text" :
			 m->val	  ? "val" :
				    "ref",
			 m->src);
	} else {
		line_put(l, "move %s %s ", m->name, m->ref);
	}
	if (m->side) {
		line_put(l, "%s from", m->side > 0 ? "top" : "bottom");
	} else {
		line_put(l, "page %d%s%s%s from", m->page,
			 *m->unit ? " unit " : "", m->unit,
			 m->mirror ? " mirror" : "");
	}
	put_number(l, m->from[0]);
	put_number(l, m->from[1]);
	line_put(l, " rot %d to", m->rot);
	put_number(l, m->to[0]);
	put_number(l, m->to[1]);
	line_put(l, " rot %d by", m->to_rot);
	put_number(l, m->to[0] - m->from[0]);
	put_number(l, m->to[1] - m->from[1]);
	if (*m->text) {
		line_put(l, " \"");
		for (const char *c = m->text; *c; c++) {
			line_put(l, strchr("\"\\;", *c) ? "\\%c" : "%c", *c);
		}
		line_put(l, "\"");
	} else if (*m->src) {
		line_put(l, " %s %s", m->name, m->ref);
	}
	if (*m->src && !*m->text && !m->side) {
		line_put(l, " %s",
			 m->just == 1 ? "middle" :
			 m->just == 2 ? "right" :
					"left");
	}
}

// The SEL of a note of the n moves m: their parts, each once, and their
// texts, as a selection says them, then they.
static char *moves_sel(const struct move *m, size_t n)
{
	struct line l = { NULL, 0, 0 };
	int many = 0;

	for (size_t i = 1; i < n; i++) {
		many |= *m[i].text || strcmp(m[i].name, m[0].name) != 0;
	}
	line_put(&l, "sel%s", many || !*m[0].text ? " select" : "");
	for (size_t i = 0; i < n; i++) {
		size_t j = 0;

		while (strcmp(m[j].name, m[i].name) != 0) {
			j++;
		}
		if (j == i && !*m[i].text) {
			line_put(&l, "%s %s", many ? " ; add" : "", m[i].name);
		}
	}
	for (size_t i = 0; i < n; i++) {
		if (*m[i].text && !m[i].side) {
			line_put(&l, "%s text %s %s", many ? " ;" : "",
				 m[i].src, m[i].text);
		} else if (*m[i].text) {
			line_put(&l, "%s silk %c.Silkscreen %s",
				 many ? " ;" : "", m[i].side > 0 ? 'F' : 'B',
				 m[i].src);
		}
	}
	for (size_t i = 0; i < n; i++) {
		line_put(&l, " ; ");
		put_move(&l, &m[i]);
	}
	return l.s;
}

// Deletes note i, its record written.
static void note_drop(struct vg *vg, size_t i)
{
	note_write(vg, &vg->notes[i], "delete", NULL);
	free(vg->notes[i].text);
	free(vg->notes[i].sel);
	vg->nnotes--;
	memmove(vg->notes + i, vg->notes + i + 1,
		(vg->nnotes - i) * sizeof *vg->notes);
}

// Adds a note at (x, y) of the place where, of text and sel, both its
// own from here on, its record written.
static void note_add(struct vg *vg, const char *where, double x, double y,
		     char *text, char *sel)
{
	struct vg_note nt;

	memset(&nt, 0, sizeof nt);
	nt.id = vg->note_next++;
	(void)snprintf(nt.where, sizeof nt.where, "%s", where);
	nt.x = x;
	nt.y = y;
	nt.text = text;
	nt.sel = sel;
	vg->notes = xrealloc(vg->notes, (vg->nnotes + 1) * sizeof *vg->notes);
	vg->notes[vg->nnotes++] = nt;
	note_write(vg, &nt, "add", sel);
}

// The box's Delete: its note deleted and its record written; of a new
// one, the box closed.
static void note_delete(struct vg *vg)
{
	long i = vg->note_edit ? note_index(vg, vg->note_edit) : -1;

	if (i >= 0) {
		note_drop(vg, (size_t)i);
	}
	note_close(vg);
}

// The box's OK: a new note added, a note's text changed, each with its
// record written; a note emptied deleted; a new one empty, or a note
// unchanged, nothing.
static void note_ok(struct vg *vg)
{
	long i = vg->note_edit ? note_index(vg, vg->note_edit) : -1;

	if (!*vg->note_text) {
		note_delete(vg);
		return;
	}
	if (i >= 0 && strcmp(vg->notes[i].text, vg->note_text) != 0) {
		free(vg->notes[i].text);
		vg->notes[i].text = xstrdup(vg->note_text);
		if (!has_moves(&vg->notes[i])) { // Moves stay as they are.
			free(vg->notes[i].sel);
			vg->notes[i].sel = xstrdup(vg->note_sel);
		}
		note_write(vg, &vg->notes[i], "edit", vg->notes[i].sel);
	} else if (i < 0) {
		notes_replay(vg, 0); // Past the ids written by any other.
		note_add(vg, vg->note_where, vg->note_x, vg->note_y,
			 xstrdup(vg->note_text), xstrdup(vg->note_sel));
	}
	note_close(vg);
}

// The X selections: PRIMARY (what is selected, pasted by the middle
// button) and CLIPBOARD (Ctrl-C, Ctrl-V), each with the text the
// viewer holds while it owns it (clip), answered to any client that
// asks, as UTF8_STRING or STRING; and what is pasted, asked for into
// a property of the window and read when it comes.

static Atom a_clipboard, a_utf8, a_targets, a_paste, a_incr;

// The atoms, once the display is open.
static void clip_atoms(Display *d)
{
	a_clipboard = XInternAtom(d, "CLIPBOARD", False);
	a_utf8 = XInternAtom(d, "UTF8_STRING", False);
	a_targets = XInternAtom(d, "TARGETS", False);
	a_paste = XInternAtom(d, "VG_PASTE", False);
	a_incr = XInternAtom(d, "INCR", False);
}

// The index of the text kept for selection sel (0 PRIMARY, 1
// CLIPBOARD).
static int clip_of(Atom sel)
{
	return sel == a_clipboard;
}

// Makes the n bytes of s the text of selection sel, the window its
// owner.
static void clip_own(struct vg *vg, Atom sel, const char *s, size_t n)
{
	int i = clip_of(sel);

	free(vg->clip[i]);
	vg->clip[i] = xmalloc(n + 1);
	memcpy(vg->clip[i], s, n);
	vg->clip[i][n] = 0;
	XSetSelectionOwner(vg->dpy, sel, vg->win, vg->xtime);
}

// Another client asks for a selection the window owns: its text, or
// the targets it is given as; else none.
static void clip_request(struct vg *vg, const XSelectionRequestEvent *r)
{
	XEvent re;
	Atom prop = r->property != None ? r->property : r->target;
	const char *t = r->selection == XA_PRIMARY ||
					r->selection == a_clipboard ?
				vg->clip[clip_of(r->selection)] :
				NULL;

	memset(&re, 0, sizeof re);
	re.xselection.type = SelectionNotify;
	re.xselection.requestor = r->requestor;
	re.xselection.selection = r->selection;
	re.xselection.target = r->target;
	re.xselection.time = r->time;
	re.xselection.property = None;
	if (t && r->target == a_targets) {
		Atom list[3] = { a_targets, a_utf8, XA_STRING };

		XChangeProperty(vg->dpy, r->requestor, prop, XA_ATOM,
				PROP_LONGS, PropModeReplace,
				(const unsigned char *)list, 3);
		re.xselection.property = prop;
	} else if (t && (r->target == a_utf8 || r->target == XA_STRING)) {
		XChangeProperty(vg->dpy, r->requestor, prop, r->target,
				CHAR_BITS, PropModeReplace,
				(const unsigned char *)t, (int)strlen(t));
		re.xselection.property = prop;
	}
	(void)XSendEvent(vg->dpy, r->requestor, False, 0, &re);
}

// A selection the window owned taken by another: its text dropped.
static void clip_clear(struct vg *vg, Atom sel)
{
	int i = clip_of(sel);

	free(vg->clip[i]);
	vg->clip[i] = NULL;
}

// Asks for selection sel as text (UTF8_STRING, then STRING if that
// fails), to paste into the box once it comes.
static void clip_ask(struct vg *vg, Atom sel, Atom as)
{
	XConvertSelection(vg->dpy, sel, as, a_paste, vg->win, vg->xtime);
}

static void note_insert(struct vg *vg, const char *s, size_t n);

// What was asked for has come (or not): pasted into the box, if open.
static void clip_came(struct vg *vg, const XSelectionEvent *e)
{
	Atom type = None;
	int format = 0;
	unsigned long n = 0;
	unsigned long left = 0;
	unsigned char *data = NULL;

	if (e->property == None) {
		if (e->target == a_utf8) {
			clip_ask(vg, e->selection, XA_STRING);
		}
		return;
	}
	if (XGetWindowProperty(vg->dpy, vg->win, a_paste, 0,
			       VG_NOTE_LEN / 4 + 1, True, AnyPropertyType,
			       &type, &format, &n, &left, &data) != Success) {
		return;
	}
	if (vg->noting && type != a_incr && format == CHAR_BITS && data) {
		note_insert(vg, (const char *)data, (size_t)n);
	}
	if (data) {
		XFree(data);
	}
}

// The advance of a character of the stroke font, in pixels.
static double advance(void)
{
	return stroke_width("xx", VG_CAP) - stroke_width("x", VG_CAP);
}

// The characters of t from byte a to byte b, as a number of advances.
static double cols_to(const char *t, size_t a, size_t b)
{
	return (double)stroke_count(t + a, b - a);
}

// Whether a word is a word of capitals alone ("MFG", "PN").
static int capitals(const char *s, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (!isupper((unsigned char)s[i])) {
			return 0;
		}
	}
	return n > 0;
}

// The text of a field line "KEY TEXT" past its key: the first word, and
// a word of capitals after a key of capitals but the last ("MFG PN").
static const char *field_text(const char *s)
{
	size_t k = strcspn(s, " ");
	size_t m = 0;

	while (s[k] == ' ' && capitals(s, k) &&
	       capitals(s + k + 1, m = strcspn(s + k + 1, " ")) &&
	       s[k + 1 + m] == ' ') {
		k += 1 + m;
	}
	return s[k] ? s + k + 1 : s + k;
}

// What a click at x pixels into the first line e of a part's box (its
// designator nref long) copies: the designator, or past it the value;
// e cut to it, into a string of e.
static const char *head_value(char *e, size_t nref, double x)
{
	if (x > stroke_width(e, VG_CAP) - stroke_width(e + nref, VG_CAP) +
			    advance() &&
	    e[nref]) {
		return e + nref + strspn(e + nref, " ");
	}
	e[nref] = 0;
	return e;
}

// What a click on the count of the list of the selection copies: the
// designator of each part and the name of each item of the viewer's,
// a line each, in a new string.
static char *list_all(struct vg *vg)
{
	size_t len = 1;
	char *t = xrealloc(NULL, len);

	*t = 0;
	for (size_t p = 0; p < vg->nchosen + vg->nitem; p++) {
		size_t nref = 0;
		char *h = NULL;
		const char *v = NULL;

		if (p < vg->nchosen && !vg->chosen[p]) {
			continue;
		}
		if (p < vg->nchosen) {
			h = part_head(vg, (int)p, &nref);
			h[nref] = 0;
			v = h;
		} else {
			v = vg->item[p - vg->nchosen].name;
		}
		t = xrealloc(t, len + strlen(v) + 1);
		(void)snprintf(t + len - 1, strlen(v) + 2, "%s\n", v);
		len += strlen(v) + 1;
		free(h);
	}
	if (len > 1) {
		t[len - 2] = 0; // No end after the last.
	}
	return t;
}

// A click at pixel (px, py) of the window on the box of the part
// (part_info): the value of the line there, the designator or the
// value of the first, the name, or a field's text; on the list of a
// selection of more than one, a part's designator or value, an item's
// name (vg_item), or on the count those of all, a line each; copied to
// PRIMARY and CLIPBOARD, the line lit a while; whether it was on the
// box.
static int info_click(struct vg *vg, int px, int py)
{
	size_t n = 0;
	size_t nref = 0;
	int named = 0;
	double w = 0;
	long *of = NULL;
	char *t = box_lines(vg, &n, &w, &nref, &named, &of);
	char *e = t;
	char *all = NULL;
	const char *v = NULL;
	size_t i = 0;
	int k = (int)floor((py - PAD_Y + (VG_CAP / 3)) / HELP_LEAD);
	double x = px - (vg->w - w) - PAD_X;

	if (!t || px < vg->w - w ||
	    py > ((double)n * HELP_LEAD) + (2 * PAD_Y)) {
		free(t);
		free(of);
		return 0;
	}
	k = k < 0 ? 0 : (size_t)k >= n ? (int)n - 1 : k;
	for (i = 0; i < (size_t)k; i++) {
		e += strlen(e) + 1;
	}
	if (of && of[k] == LIST_COUNT) {
		v = all = list_all(vg);
	} else if (of && of[k] >= 0) {
		free(part_head(vg, (int)of[k], &nref));
		v = head_value(e, nref, x);
	} else if (of && of[k] != LIST_MORE) {
		v = vg->item[-2 - of[k]].name;
	} else if (!of && !k) {
		v = head_value(e, nref, x);
	} else if (!of) {
		v = k == 1 && named ? e : field_text(e);
	}
	if (v) {
		clip_own(vg, XA_PRIMARY, v, strlen(v));
		clip_own(vg, a_clipboard, v, strlen(v));
		vg->info_lit = k;
		vg->info_until = now_ms() + INFO_LIT_MS;
	}
	free(all);
	free(t);
	free(of);
	return 1;
}

// The editing of a note's text in its box: a cursor (note_cur) and a
// mark, the text between them selected; the text wrapped to lines of
// at most NOTE_COLS characters, or fewer as the window is narrow, at a
// space where one is.

// The characters of a line of a note, as the window allows.
static size_t note_cols(const struct vg *vg)
{
	size_t n = (size_t)fmax(0, floor(vg->w * NOTE_SHARE / advance()));

	return n > NOTE_COLS ? NOTE_COLS : n < NOTE_LEAST ? NOTE_LEAST : n;
}

// The lines of text t, at most n characters each (a character of
// UTF-8 one, stroke_char): line k from byte at[k] to end[k], the space
// it breaks at not in it; their number, at least one, at most
// NOTE_ROWS (the last then as long as is left).
static int wrap_text(const char *t, size_t n, size_t *at, size_t *end)
{
	size_t len = strlen(t);
	size_t s = 0;

	for (int k = 0;; k++) {
		size_t cut = s + stroke_bytes(t + s, n, len - s);
		size_t sp = cut;

		at[k] = s;
		if (cut >= len || k == NOTE_ROWS - 1) {
			end[k] = len;
			return k + 1;
		}
		while (sp > s && t[sp] != ' ') {
			sp = stroke_back(t, sp);
		}
		end[k] = sp > s ? sp : cut;
		s = sp > s ? sp + 1 : cut;
	}
}

// The line of index c of the lines wrapped (nl of them).
static int line_of(const size_t *at, int nl, size_t c)
{
	int k = 0;

	while (k + 1 < nl && at[k + 1] <= c) {
		k++;
	}
	return k;
}

// The text selected, from *a to *b (empty if they meet).
static void note_range(const struct vg *vg, size_t *a, size_t *b)
{
	*a = vg->note_cur < vg->note_mark ? vg->note_cur : vg->note_mark;
	*b = vg->note_cur < vg->note_mark ? vg->note_mark : vg->note_cur;
}

// The text selected taken out, the cursor where it was.
static void note_erase(struct vg *vg)
{
	size_t a = 0;
	size_t b = 0;

	note_range(vg, &a, &b);
	memmove(vg->note_text + a, vg->note_text + b,
		strlen(vg->note_text + b) + 1);
	vg->note_cur = vg->note_mark = a;
}

// The n bytes of s typed or pasted at the cursor over the text
// selected: a line's end, a tab or any control as a space, a character
// of UTF-8 (a byte from 0xC0 up and the bytes going on it) as it is,
// another byte not ASCII as ?, as many whole characters as there is
// room for.
static void note_insert(struct vg *vg, const char *s, size_t n)
{
	size_t len = 0;
	size_t room = 0;
	size_t k = 0;
	char *in = xmalloc(n + 1);

	for (size_t i = 0; i < n; i++) {
		unsigned char c = (unsigned char)s[i];
		size_t l = 1;

		while (i + l < n &&
		       ((unsigned char)s[i + l] & UTF8_TOP) == UTF8_ON) {
			l++;
		}
		if (c >= UTF8_TOP && l > 1) {
			memcpy(in + k, s + i, l);
			k += l;
			i += l - 1;
			continue;
		}
		if (c >= UTF8_ON && c < UTF8_TOP) {
			continue; // A byte going on no character.
		}
		in[k++] = c >= UTF8_TOP	      ? '?' :
			  c < ' ' || c == DEL ? ' ' :
						(char)c;
	}
	in[k] = 0;
	note_erase(vg);
	len = strlen(vg->note_text);
	room = sizeof vg->note_text - 1 - len;
	k = stroke_bytes(in, k, room);
	memmove(vg->note_text + vg->note_cur + k, vg->note_text + vg->note_cur,
		len - vg->note_cur + 1);
	memcpy(vg->note_text + vg->note_cur, in, k);
	vg->note_cur += k;
	vg->note_mark = vg->note_cur;
	free(in);
}

// The text selected owned as PRIMARY, if any.
static void note_primary(struct vg *vg)
{
	size_t a = 0;
	size_t b = 0;

	note_range(vg, &a, &b);
	if (b > a) {
		clip_own(vg, XA_PRIMARY, vg->note_text + a, b - a);
	}
}

// The index a word jump from c moves to in text t (len long): back to
// the start of the word before c, or on to the end of the word after
// it, a word being characters other than spaces.
static size_t note_word(const char *t, size_t len, size_t c, int back)
{
	if (back) {
		while (c && t[c - 1] == ' ') {
			c--;
		}
		while (c && t[c - 1] != ' ') {
			c--;
		}
		return c;
	}
	while (c < len && t[c] == ' ') {
		c++;
	}
	while (c < len && t[c] != ' ') {
		c++;
	}
	return c;
}

// The index the cursor moves to by key k (Left, Right, Home or End)
// with Ctrl (ctrl) or Alt (alt) held, from a selection a to b (not
// collapsing it if shift): a character, with Ctrl or Alt a word; Home
// and End the start and end of the cursor's line, with Ctrl of the text.
static size_t note_move(const struct vg *vg, KeySym k, int ctrl, int alt,
			int shift)
{
	const char *t = vg->note_text;
	size_t len = strlen(t);
	size_t c = vg->note_cur;
	size_t a = 0;
	size_t b = 0;

	note_range(vg, &a, &b);
	if ((k == XK_Home || k == XK_End) && ctrl) {
		return k == XK_Home ? 0 : len;
	}
	if (k == XK_Home || k == XK_End) {
		size_t at[NOTE_ROWS];
		size_t end[NOTE_ROWS];
		int nl = wrap_text(t, note_cols(vg), at, end);
		int line = line_of(at, nl, c);

		return k == XK_Home ? at[line] : end[line];
	}
	if (ctrl || alt) {
		return note_word(t, len, c, k == XK_Left);
	}
	if (!shift && b > a) {
		return k == XK_Left ? a : b;
	}
	return k == XK_Left ? stroke_back(t, c) : c + stroke_char(t + c);
}

// The UTF-8 of the character past ASCII key k types, into u (room for
// UTF8_MOST and a 0): of a keysym of Latin-1 or of Unicode, mu or
// capital omega; its length, 0 for none.
static size_t typed_utf8(KeySym k, char *u)
{
	unsigned long c = k == XK_Greek_mu	       ? GREEK_MU :
			  k == XK_Greek_OMEGA	       ? GREEK_OMEGA :
			  k > UNICODE_KEY	       ? k - UNICODE_KEY :
			  k >= NBSP && k <= LATIN1_END ? k :
							 0;
	size_t n = c < UTF8_TWO	  ? 1 :
		   c < UTF8_THREE ? 2 :
		   c < UTF8_FOUR  ? 3 :
				    4;

	if (c < NBSP || c > UNICODE_END) {
		return 0;
	}
	// The lead byte n ones over the top bits, each other byte six more.
	for (size_t i = n - 1; i > 0; i--, c >>= UTF8_BITS) {
		u[i] = (char)(UTF8_ON | (c & UTF8_LOW));
	}
	u[0] = (char)(((UTF8_FULL << (UTF8_BITS + 2 - n)) & UTF8_FULL) | c);
	u[n] = 0;
	return n;
}

// The index Up (up) or Down moves the cursor to: on the line before or
// after, at the column of the goal (the cursor's own, unless it is
// where the last Up or Down left it), or the nearest that line has;
// from the first or last line, the start or end of the text.  The goal
// is kept for the next.
static size_t note_line_move(struct vg *vg, int up)
{
	const char *t = vg->note_text;
	size_t at[NOTE_ROWS];
	size_t end[NOTE_ROWS];
	int nl = wrap_text(t, note_cols(vg), at, end);
	int line = line_of(at, nl, vg->note_cur);
	size_t col = 0;
	size_t most = 0;

	if (vg->note_goal < 0 || vg->note_goal_at != vg->note_cur) {
		vg->note_goal = (long)(vg->note_cur - at[line]);
	}
	line += up ? -1 : 1;
	if (line < 0 || line >= nl) {
		return line < 0 ? 0 : strlen(t);
	}
	col = (size_t)vg->note_goal;
	most = end[line] - at[line];
	// A line broken mid-word ends where the next starts: its end is
	// shown on the next line, so its last character is its nearest.
	if (line + 1 < nl && end[line] == at[line + 1] && most) {
		most--;
	}
	return at[line] + (col < most ? col : most);
}

// A key while the box is open, with the modifiers of state: Enter OK,
// Esc closes it; Left and Right move the cursor a character, with Ctrl
// or Alt a word; Up and Down a line, keeping the column, from the first
// or last line to the start or end of the text; Home and End to the
// start and end of its line, with Ctrl of the text (each with Shift
// selecting); BackSpace and Delete
// take out the text selected, or the character before or after the
// cursor; Ctrl-A selects all, Ctrl-C copies, Ctrl-X cuts, Ctrl-V
// pastes; a printable character is typed over the text selected.
static void note_key(struct vg *vg, KeySym k, unsigned state)
{
	char u[UTF8_MOST + 1];
	size_t len = strlen(vg->note_text);
	size_t a = 0;
	size_t b = 0;
	int shift = (state & (unsigned)ShiftMask) != 0;
	int ctrl = (state & (unsigned)ControlMask) != 0;
	int alt = (state & (unsigned)Mod1Mask) != 0;

	note_range(vg, &a, &b);
	k = k == XK_KP_Left   ? XK_Left :
	    k == XK_KP_Right  ? XK_Right :
	    k == XK_KP_Up     ? XK_Up :
	    k == XK_KP_Down   ? XK_Down :
	    k == XK_KP_Home   ? XK_Home :
	    k == XK_KP_End    ? XK_End :
	    k == XK_KP_Delete ? XK_Delete :
				k;
	if (k == XK_Escape) {
		note_close(vg);
	} else if (k == XK_Return || k == XK_KP_Enter) {
		note_ok(vg);
	} else if (ctrl && (k == XK_a || k == XK_A)) {
		vg->note_mark = 0;
		vg->note_cur = len;
		note_primary(vg);
	} else if (ctrl && (k == XK_c || k == XK_C || k == XK_x || k == XK_X)) {
		if (b > a) {
			clip_own(vg, a_clipboard, vg->note_text + a, b - a);
		}
		if (b > a && (k == XK_x || k == XK_X)) {
			note_erase(vg);
		}
	} else if (ctrl && (k == XK_v || k == XK_V)) {
		clip_ask(vg, a_clipboard, a_utf8);
	} else if (k == XK_Up || k == XK_Down) {
		vg->note_cur = note_line_move(vg, k == XK_Up);
		vg->note_goal_at = vg->note_cur;
		if (!shift) {
			vg->note_mark = vg->note_cur;
		}
		note_primary(vg);
		return;
	} else if (k == XK_Left || k == XK_Right || k == XK_Home ||
		   k == XK_End) {
		vg->note_cur = note_move(vg, k, ctrl, alt, shift);
		if (!shift) {
			vg->note_mark = vg->note_cur;
		}
		note_primary(vg);
	} else if ((k == XK_BackSpace || k == XK_Delete) && b > a) {
		note_erase(vg);
	} else if (k == XK_BackSpace && a) {
		vg->note_mark = stroke_back(vg->note_text, a);
		note_erase(vg);
	} else if (k == XK_Delete && a < len) {
		vg->note_mark = a + stroke_char(vg->note_text + a);
		note_erase(vg);
	} else if (!ctrl && k >= XK_space && k <= XK_asciitilde) {
		char c = (char)k;

		note_insert(vg, &c, 1);
	} else if (!ctrl && typed_utf8(k, u)) {
		note_insert(vg, u, strlen(u));
	}
	// Any key but Up, Down and a modifier ends their column.
	if (!IsModifierKey(k)) {
		vg->note_goal = -1;
	}
}

// The box open, in pixels of the frame (y up): b its whole, the field
// of the text (its lines as wrap makes them, nl of them, from at and
// end), and the buttons OK and Delete (left, bottom, right, top each);
// below and right of its point, within the window, growing down with
// the lines.
struct note_box {
	double b[4], field[4], ok[4], del[4];
	size_t at[NOTE_ROWS], end[NOTE_ROWS];
	int nl;
};

static double row_h(void)
{
	return VG_CAP * 4 / 3 + (2 * PAD_Y);
}

static void note_box(const struct vg *vg, struct note_box *nb)
{
	double px = 0;
	double py = 0;
	double h = row_h();
	double ok = stroke_width("OK", VG_CAP) + (2 * PAD_X);
	double del = stroke_width("Delete", VG_CAP) + (2 * PAD_X);
	double w = 0;
	double fh = 0;
	double left = 0;
	double top = 0;
	size_t cols = note_cols(vg);

	nb->nl = wrap_text(vg->note_text, cols, nb->at, nb->end);
	w = fmax(ok + del + NOTE_GAP,
		 ((double)cols * advance()) + (2 * PAD_X) + VG_CAP);
	fh = (nb->nl * HELP_LEAD) + (2 * PAD_Y);
	pixel_of(vg, vg->note_x, vg->note_y, &px, &py);
	left = fmax(0, fmin(px + NOTE_GAP, vg->w - w - (2 * NOTE_GAP)));
	top = vg->h - py - NOTE_GAP;
	top = fmin(vg->h - vg->top, fmax(top, (2 * h) + fh + (4 * NOTE_GAP)));
	nb->b[0] = left;
	nb->b[2] = left + w + (2 * NOTE_GAP);
	nb->b[3] = top;
	nb->b[1] = top - (2 * h) - fh - (4 * NOTE_GAP);
	nb->field[0] = left + NOTE_GAP;
	nb->field[2] = nb->b[2] - NOTE_GAP;
	nb->field[3] = top - NOTE_GAP - h;
	nb->field[1] = nb->field[3] - fh - NOTE_GAP;
	nb->del[2] = nb->field[2];
	nb->del[0] = nb->del[2] - del;
	nb->del[3] = nb->field[1] - NOTE_GAP;
	nb->del[1] = nb->b[1] + NOTE_GAP;
	nb->ok[2] = nb->del[0] - NOTE_GAP;
	nb->ok[0] = nb->ok[2] - ok;
	nb->ok[1] = nb->del[1];
	nb->ok[3] = nb->del[3];
}

// The baseline of line k of the field.
static double line_y(const struct note_box *nb, int k)
{
	return nb->field[3] - PAD_Y - VG_CAP - (k * HELP_LEAD);
}

// The index of text t nearest pixel (x, y) of the frame in the field.
static size_t note_index_at(const struct note_box *nb, const char *t, double x,
			    double y)
{
	int k = (int)floor((nb->field[3] - PAD_Y - y) / HELP_LEAD);
	double c = 0;

	k = k < 0 ? 0 : k >= nb->nl ? nb->nl - 1 : k;
	c = floor(((x - nb->field[0] - PAD_X) / advance()) + PIXEL_MIDDLE);
	c = fmax(0, c);
	return nb->at[k] +
	       stroke_bytes(t + nb->at[k], (size_t)c, nb->end[k] - nb->at[k]);
}

// Whether pixel (x, y) of the frame is in box b.
static int in_box(const double b[4], double x, double y)
{
	return x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3];
}

// The outline of box b.
static void outline(const double b[4])
{
	glBegin(GL_LINE_LOOP);
	glVertex2d(b[0] + PIXEL_MIDDLE, b[1] + PIXEL_MIDDLE);
	glVertex2d(b[2] - PIXEL_MIDDLE, b[1] + PIXEL_MIDDLE);
	glVertex2d(b[2] - PIXEL_MIDDLE, b[3] - PIXEL_MIDDLE);
	glVertex2d(b[0] + PIXEL_MIDDLE, b[3] - PIXEL_MIDDLE);
	glEnd();
}

// A mouse event while the box is open; whether it was the box's.  The
// left button: on OK or Delete, that; in the field, the cursor there
// (with Shift, the selection grown to it), and a drag selects; else
// nothing.  The middle button in the box pastes PRIMARY there.
static int note_mouse(struct vg *vg, const XEvent *e)
{
	struct note_box nb;
	double x = e->xbutton.x;
	double y = vg->h - e->xbutton.y;
	unsigned b = e->xbutton.button;

	note_box(vg, &nb);
	if (e->type == ButtonPress && b == BUTTON_SELECT) {
		if (in_box(nb.ok, x, y)) {
			note_ok(vg);
		} else if (in_box(nb.del, x, y)) {
			note_delete(vg);
		} else if (in_box(nb.field, x, y)) {
			vg->note_cur = note_index_at(&nb, vg->note_text, x, y);
			if (!(e->xbutton.state & (unsigned)ShiftMask)) {
				vg->note_mark = vg->note_cur;
			}
			vg->note_drag = 1;
		}
		return 1;
	}
	if (e->type == ButtonPress && b == BUTTON_RULER && in_box(nb.b, x, y)) {
		vg->note_cur = vg->note_mark =
			in_box(nb.field, x, y) ?
				note_index_at(&nb, vg->note_text, x, y) :
				vg->note_cur;
		clip_ask(vg, XA_PRIMARY, a_utf8);
		return 1;
	}
	if (e->type == MotionNotify && vg->note_drag) {
		x = e->xmotion.x;
		y = vg->h - e->xmotion.y;
		vg->note_cur = note_index_at(&nb, vg->note_text, x, y);
		return 1;
	}
	if (e->type == ButtonRelease && b == BUTTON_SELECT && vg->note_drag) {
		vg->note_drag = 0;
		note_primary(vg);
		return 1;
	}
	return 0;
}

// The lines of text t, wrapped as nb's are, from pixel (x, y) of the
// frame down, a line HELP_LEAD below the last.
static void wrapped(struct vg *vg, const char *t, const size_t *at,
		    const size_t *end, int nl, double x, double y)
{
	char line[VG_NOTE_LEN];

	for (int k = 0; k < nl; k++) {
		(void)snprintf(line, sizeof line, "%.*s", (int)(end[k] - at[k]),
			       t + at[k]);
		vg_stroke(vg, x, y - (k * HELP_LEAD), line);
	}
}

// The box open: its title, the field with the text, wrapped, the text
// selected lit and the cursor, and the buttons.
static void note_box_draw(struct vg *vg)
{
	struct note_box nb;
	char title[COUNT_LEN];
	double adv = advance();
	double x0 = 0;
	size_t a = 0;
	size_t b = 0;
	int k = 0;

	note_box(vg, &nb);
	x0 = nb.field[0] + PAD_X;
	if (vg->note_edit) {
		(void)snprintf(title, sizeof title, "note %ld", vg->note_edit);
	} else {
		(void)snprintf(title, sizeof title, "new note");
	}
	vg_box_ground(vg, 1);
	glRectd(nb.b[0], nb.b[1], nb.b[2], nb.b[3]);
	glColor3dv(note_ink);
	outline(nb.b);
	vg_stroke(vg, nb.b[0] + NOTE_GAP + PAD_X,
		  nb.b[3] - NOTE_GAP - PAD_Y - VG_CAP, title);
	// The text selected, on each line it is on.
	note_range(vg, &a, &b);
	glColor3dv(note_sel_ink);
	for (k = 0; b > a && k < nb.nl; k++) {
		size_t s = a > nb.at[k] ? a : nb.at[k];
		size_t t = b < nb.end[k] ? b : nb.end[k];

		if (t > s) {
			glRectd(x0 +
					(cols_to(vg->note_text, nb.at[k], s) *
					 adv) -
					1,
				line_y(&nb, k) - (VG_CAP / 3),
				x0 +
					(cols_to(vg->note_text, nb.at[k], t) *
					 adv) -
					1,
				line_y(&nb, k) + VG_CAP + 2);
		}
	}
	vg_box_text(vg);
	outline(nb.field);
	outline(nb.ok);
	outline(nb.del);
	wrapped(vg, vg->note_text, nb.at, nb.end, nb.nl, x0, line_y(&nb, 0));
	vg_stroke(vg, nb.ok[0] + PAD_X, nb.ok[1] + PAD_Y + (VG_CAP / 3), "OK");
	vg_stroke(vg, nb.del[0] + PAD_X, nb.del[1] + PAD_Y + (VG_CAP / 3),
		  "Delete");
	// The cursor, before the character it is at.
	k = line_of(nb.at, nb.nl, vg->note_cur);
	glBegin(GL_LINES);
	glVertex2d(x0 + (cols_to(vg->note_text, nb.at[k], vg->note_cur) * adv) -
			   1,
		   line_y(&nb, k) - (VG_CAP / 3));
	glVertex2d(x0 + (cols_to(vg->note_text, nb.at[k], vg->note_cur) * adv) -
			   1,
		   line_y(&nb, k) + VG_CAP + 2);
	glEnd();
}

// The text of note i, over its marker in a box, wrapped as in its box.
static void note_show(struct vg *vg, size_t i, const double mb[4])
{
	size_t at[NOTE_ROWS];
	size_t end[NOTE_ROWS];
	char head[COUNT_LEN];
	const char *t = vg->notes[i].text;
	int nl = wrap_text(t, note_cols(vg), at, end);
	double w = 0;
	double left = 0;
	double bottom = 0;
	double h = 0;

	(void)snprintf(head, sizeof head, "note %ld", vg->notes[i].id);
	w = stroke_width(head, VG_CAP);
	for (int k = 0; k < nl; k++) {
		w = fmax(w, cols_to(t, at[k], end[k]) * advance());
	}
	w += 2 * PAD_X;
	h = ((nl + 1) * HELP_LEAD) + (2 * PAD_Y);
	left = fmax(0, fmin(mb[0], vg->w - w));
	bottom = mb[3] + NOTE_GAP;
	if (bottom + h > vg->h - vg->top) {
		bottom = mb[1] - NOTE_TAIL - NOTE_GAP - h;
	}
	vg_box_ground(vg, 1);
	glRectd(left, bottom, left + w, bottom + h);
	glColor3dv(note_ink);
	outline((const double[4]){ left, bottom, left + w, bottom + h });
	vg_stroke(vg, left + PAD_X, bottom + h - PAD_Y - VG_CAP, head);
	vg_box_text(vg);
	wrapped(vg, t, at, end, nl, left + PAD_X,
		bottom + h - PAD_Y - VG_CAP - HELP_LEAD);
}

// The markers of the notes of the page or side shown, each a box with
// its id over a tail down to its point; the text of the one under the
// pointer, or the box open.
static void notes_draw(struct vg *vg)
{
	char where[VG_FIND_LEN];
	long hover = vg->down || vg->noting || vg->ncarry ?
			     -1 :
			     note_at(vg, vg->ptr_x, vg->ptr_y);
	double b[4];

	where_now(vg, where);
	for (size_t i = 0; i < vg->nnotes; i++) {
		char id[COUNT_LEN];

		if (strcmp(vg->notes[i].where, where) != 0) {
			continue;
		}
		marker_box(vg, i, b);
		(void)snprintf(id, sizeof id, "%ld", vg->notes[i].id);
		glColor3dv((long)i == hover ? note_lit : note_ink);
		glRectd(b[0], b[1], b[2], b[3]);
		glBegin(GL_TRIANGLES);
		glVertex2d(b[0], b[1] - NOTE_TAIL);
		glVertex2d(b[0], b[1]);
		glVertex2d(b[0] + NOTE_TAIL, b[1]);
		glEnd();
		glColor3d(0, 0, 0);
		outline(b);
		vg_stroke(vg, b[0] + NOTE_PAD, b[1] + NOTE_PAD, id);
	}
	vg->note_hover = hover;
	if (hover >= 0) {
		marker_box(vg, (size_t)hover, b);
		note_show(vg, (size_t)hover, b);
	}
	if (vg->noting) {
		note_box_draw(vg);
	}
}

// Where the source has the part: each place of it on a sheet, its place
// on a board (its side, at and rot fields), as a move to itself; n of
// them, a new array.
static struct vg_moved *places_of(const struct vg *vg, int part, size_t *n)
{
	struct vg_moved *a = NULL;
	struct vg_moved p;
	const char *ref = NULL;
	const char *fields = NULL;
	int at = 0;

	*n = 0;
	memset(&p, 0, sizeof p);
	p.part = part;
	(void)snprintf(p.m.name, sizeof p.m.name, "%s", vg->parts[part]);
	for (size_t i = 0; i < vg->nfiles; i++) {
		for (size_t k = 0; k < vg->files[i]->nplace; k++) {
			const struct vg_place_rec *r = &vg->files[i]->place[k];

			if (r->part != part || !r->said) {
				continue;
			}
			p.f = vg->files[i];
			p.piece = (int)k;
			memcpy(p.m.ref, r->ref, sizeof p.m.ref);
			memcpy(p.m.unit, r->unit, sizeof p.m.unit);
			p.m.page = p.f->page;
			p.m.mirror = r->mirror;
			p.m.from[0] = p.m.to[0] = r->x;
			p.m.from[1] = p.m.to[1] = r->y;
			p.m.rot = p.m.to_rot = r->rot;
			a = xrealloc(a, (*n + 1) * sizeof *a);
			a[(*n)++] = p;
		}
	}
	if (*n) {
		return a;
	}
	vg_about(vg, part, &ref, &fields);
	p.piece = -1;
	(void)snprintf(p.m.ref, sizeof p.m.ref, "%s", ref ? ref : "-");
	for (const char *f = fields; f && *f; f += strcspn(f, "\n")) {
		f += *f == '\n';
		if (!strncmp(f, "side ", strlen("side "))) {
			p.m.side = f[strlen("side ")] == 'b' ? -1 : 1;
		}
		(void)sscanf(f, "rot %d", &p.m.rot);
		at |= sscanf(f, "at %lf %lf", &p.m.from[0], &p.m.from[1]) == 2;
	}
	if (!at || !p.m.side) {
		return NULL;
	}
	memcpy(p.m.to, p.m.from, sizeof p.m.to);
	p.m.to_rot = p.m.rot;
	a = xrealloc(NULL, sizeof *a);
	a[(*n)++] = p;
	return a;
}

// Where the source has text statement or designator k of f, as places_of.
static struct vg_moved text_place(const struct vg *vg, struct vg_file *f,
				  size_t k)
{
	const struct vg_source *s = &f->source[k];
	const char *ref = NULL;
	const char *fields = NULL;
	struct vg_moved p;

	memset(&p, 0, sizeof p);
	p.part = s->part;
	p.piece = (int)k;
	p.f = f;
	if (s->part >= 0) {
		vg_about(vg, s->part, &ref, &fields);
		(void)snprintf(p.m.name, sizeof p.m.name, "%s",
			       vg->parts[s->part]);
		(void)snprintf(p.m.ref, sizeof p.m.ref, "%s", ref ? ref : "-");
	}
	(void)snprintf(p.m.text, sizeof p.m.text, "%s", s->text ? s->text : "");
	(void)snprintf(p.m.src, sizeof p.m.src, "%s", s->src);
	p.m.side = f->side;
	p.m.page = f->page;
	p.m.val = s->val;
	p.m.just = s->just;
	p.upright = !f->side; // A sheet's text or label does not turn.
	p.m.from[0] = p.m.to[0] = s->x;
	p.m.from[1] = p.m.to[1] = s->y;
	p.m.rot = p.m.to_rot = s->rot;
	return p;
}

// The places in the source of the text of move m, whichever it is of
// those of its words on its side, or of its designator, n of them, a new
// array.
static struct vg_moved *texts_of(const struct vg *vg, const struct move *m,
				 size_t *n)
{
	struct vg_moved *a = NULL;

	*n = 0;
	for (size_t i = 0; i < vg->nfiles; i++) {
		struct vg_file *f = vg->files[i];

		for (size_t k = 0;
		     f->side == m->side && f->page == m->page && k < f->nsource;
		     k++) {
			const struct vg_source *s = &f->source[k];

			if (s->part >= 0 ?
				    !*m->text && s->val == m->val &&
					    !strcmp(vg->parts[s->part],
						    m->name) :
				    s->text && !strcmp(s->text, m->text)) {
				a = xrealloc(a, (*n + 1) * sizeof *a);
				a[(*n)++] = text_place(vg, f, k);
			}
		}
	}
	return a;
}

// Whether the source has the place p as the move m takes it from.
static int still_at(const struct move *p, const struct move *m)
{
	return p->page == m->page && p->side == m->side && p->val == m->val &&
	       p->just == m->just && p->mirror == m->mirror &&
	       !strcmp(p->unit, m->unit) && !strcmp(p->text, m->text) &&
	       p->rot == m->rot && fabs(p->from[0] - m->from[0]) < MOVE_TOL &&
	       fabs(p->from[1] - m->from[1]) < MOVE_TOL;
}

static int stays(const struct move *m)
{
	return m->rot == m->to_rot && fabs(m->to[0] - m->from[0]) < MOVE_TOL &&
	       fabs(m->to[1] - m->from[1]) < MOVE_TOL;
}

// The turn of the drawing that shows the move m.
static struct vg_turn turn_of(const struct vg *vg, const struct move *m)
{
	double u = vg->viewer->move_unit;
	struct vg_turn on = { ((m->to_rot - m->rot) / MOVE_DEG) & 3,
			      { m->from[0] * u, m->from[1] * u },
			      { m->to[0] * u, m->to[1] * u } };

	return on;
}

// The place p shown by on, in the files it is in.
static void show_at(const struct vg *vg, const struct vg_moved *p,
		    const struct vg_turn *on)
{
	struct vg_source *s = p->f && *p->m.src ? &p->f->source[p->piece] :
						  NULL;

	if (s && s->place >= 0) { // A label, its place shown anew.
		s->on = *on;
		vg_turn_part(vg, p->f, p->part, s->place,
			     &p->f->place[s->place].on);
		return;
	}
	for (size_t i = 0; i < vg->nfiles; i++) {
		if (!p->f || vg->files[i] == p->f) {
			vg_turn_part(vg, vg->files[i], p->part, p->piece, on);
		}
	}
}

// The place p among those of a, n of them; -1 for none.
static long moved_find(const struct vg_moved *a, size_t n,
		       const struct vg_moved *p)
{
	for (size_t i = 0; i < n; i++) {
		if (a[i].part == p->part && a[i].f == p->f &&
		    a[i].piece == p->piece && !*a[i].m.src == !*p->m.src) {
			return (long)i;
		}
	}
	return -1;
}

// Every part where the file has it.
static void moves_clear(struct vg *vg)
{
	static const struct vg_turn none;

	for (size_t i = 0; i < vg->nmoved; i++) {
		show_at(vg, &vg->moved_as[i], &none);
	}
	vg->nmoved = 0;
}

// The place among a, n of them, of part p itself, not of its designator
// or a label; NULL if it is not moved.
static const struct vg_moved *part_moved(const struct vg_moved *a, size_t n,
					 int p)
{
	for (size_t i = 0; i < n; i++) {
		if (a[i].part == p && !*a[i].m.src && !stays(&a[i].m)) {
			return &a[i];
		}
	}
	return NULL;
}

// Shows the designators no move places where the moves of their parts
// take them: their middles turned with the part, they as they were.
static void refs_follow(struct vg *vg)
{
	for (size_t i = 0; i < vg->nfiles; i++) {
		struct vg_file *f = vg->files[i];

		for (size_t k = 0; k < f->nsource; k++) {
			const struct vg_source *s = &f->source[k];
			struct vg_turn to = { 0, { 0, 0 }, { 0, 0 } };
			const struct vg_moved *p = NULL;
			struct vg_moved own;

			if (s->part < 0 || s->place >= 0) {
				continue; // A label follows by vg_turn_part.
			}
			memset(&own, 0, sizeof own);
			own.part = s->part;
			own.piece = (int)k;
			own.f = f;
			(void)snprintf(own.m.src, sizeof own.m.src, "%s",
				       s->src);
			if (moved_find(vg->moved_as, vg->nmoved, &own) >= 0) {
				continue;
			}
			p = part_moved(vg->moved_as, vg->nmoved, s->part);
			if (p) {
				struct vg_turn on = turn_of(vg, &p->m);

				to.o[0] = s->x;
				to.o[1] = s->y;
				vg_turned(&on, to.o, to.t);
			}
			if (!vg_same_turn(&to, &s->on)) {
				vg_turn_part(vg, f, s->part, (int)k, &to);
			}
		}
	}
}

// Shows the parts where the open notes move them from where the source
// has them, a later note over an earlier, and where the move under way
// carries them.
static void moves_show(struct vg *vg)
{
	static const struct vg_turn none;
	struct vg_moved *a = NULL;
	size_t n = 0;

	for (size_t i = 0; i < vg->nnotes + 1; i++) {
		const char *sel = i < vg->nnotes ? vg->notes[i].sel : NULL;
		struct move m;

		while (move_next(&sel, &m)) {
			size_t np = 0;
			struct vg_moved *p = *m.src ? texts_of(vg, &m, &np) :
						      NULL;

			for (size_t k = 0; !*m.src && !p && k < vg->nparts;
			     k++) {
				if (!strcmp(vg->parts[k], m.name)) {
					p = places_of(vg, (int)k, &np);
				}
			}
			for (size_t k = 0; k < np; k++) {
				long at = moved_find(a, n, &p[k]);

				if (!still_at(&p[k].m, &m)) {
					continue;
				}
				p[k].m = m;
				a = xrealloc(a, (n + 1) * sizeof *a);
				a[at >= 0 ? (size_t)at : n++] = p[k];
			}
			free(p);
		}
	}
	for (size_t i = 0; i < vg->ncarry; i++) {
		long at = moved_find(a, n, &vg->carry[i]);

		a = xrealloc(a, (n + 1) * sizeof *a);
		a[at >= 0 ? (size_t)at : n++] = vg->carry[i];
	}
	for (size_t i = 0; i < vg->nmoved; i++) {
		if (moved_find(a, n, &vg->moved_as[i]) < 0) {
			show_at(vg, &vg->moved_as[i], &none);
		}
	}
	for (size_t i = 0; i < n; i++) {
		struct vg_turn on = turn_of(vg, &a[i].m);

		show_at(vg, &a[i], &on);
	}
	free(vg->moved_as);
	vg->moved_as = a;
	vg->nmoved = n;
	refs_follow(vg);
}

// The move under way ended with nothing done.
static void carry_end(struct vg *vg)
{
	free(vg->carry);
	vg->carry = NULL;
	vg->ncarry = 0;
	moves_show(vg);
}

// The page the viewer shows, 0 of one of none.
static long page_now(struct vg *vg)
{
	return vg->viewer->page ? vg->viewer->page(vg, -1) : 0;
}

// The point under the pointer in the source's units, on the step of a
// move, into p.
static void carry_point(const struct vg *vg, double p[2])
{
	struct vg_point w = vg_point_at(vg, vg->ptr_x, vg->ptr_y);
	double u = vg->viewer->move_unit;
	double st = vg->viewer->move_step;

	p[0] = round(w.x / u / st) * st;
	p[1] = round(w.y / u / st) * st;
}

// The parts carried follow the pointer, in the window and no button
// down: each where it was seen, turned about the point it was taken by,
// that point at the pointer.
static void carry_follow(struct vg *vg)
{
	if (!vg->ncarry) {
		return;
	}
	if (!vg->down && vg->ptr_x >= 0) {
		carry_point(vg, vg->carry_p);
	}
	for (size_t i = 0; i < vg->ncarry; i++) {
		struct vg_moved *c = &vg->carry[i];
		struct vg_turn on = { vg->carry_q,
				      { vg->carry_a[0], vg->carry_a[1] },
				      { vg->carry_p[0], vg->carry_p[1] } };

		vg_turned(&on, c->seen, c->m.to);
		for (int k = 0; k < 2; k++) {
			c->m.to[k] =
				round(c->m.to[k] * MOVE_ROUND) / MOVE_ROUND;
		}
		c->m.to_rot = c->seen_rot;
		if (!c->upright) {
			c->m.to_rot += MOVE_DEG * vg->carry_q;
			c->m.to_rot %= 4 * MOVE_DEG;
		}
	}
}

// Takes the place p along, from where it is seen.
static void carry_add(struct vg *vg, struct vg_moved p)
{
	long at = moved_find(vg->moved_as, vg->nmoved, &p);

	if (moved_find(vg->carry, vg->ncarry, &p) >= 0) {
		return;
	}
	if (*p.m.src && p.f->source[p.piece].place >= 0) { // A label.
		double u = vg->viewer->move_unit;
		double d[2];

		vg_label_shift(p.f, p.piece, d);
		p.m.to[0] = p.m.from[0] + (d[0] / u);
		p.m.to[1] = p.m.from[1] + (d[1] / u);
	} else if (*p.m.src) { // It may follow its part.
		const struct vg_turn *on = &p.f->source[p.piece].on;
		double u = vg->viewer->move_unit;
		double a[2] = { p.m.from[0] * u, p.m.from[1] * u };

		vg_turned(on, a, p.m.to);
		p.m.to[0] /= u;
		p.m.to[1] /= u;
		p.m.to_rot = (p.m.rot + (MOVE_DEG * on->q)) % (4 * MOVE_DEG);
	} else if (at >= 0) {
		p.m = vg->moved_as[at].m;
	}
	memcpy(p.seen, p.m.to, sizeof p.seen);
	p.seen_rot = p.m.to_rot;
	vg->carry = xrealloc(vg->carry, (vg->ncarry + 1) * sizeof *vg->carry);
	vg->carry[vg->ncarry++] = p;
}

// Takes text statement or designator k of f along; why it cannot go,
// NULL if it does.
static const char *carry_text(struct vg *vg, struct vg_file *f, int k)
{
	const struct vg_source *s = &f->source[k];

	if ((s->text && strlen(s->text) >= MOVE_NAME) ||
	    strlen(s->src) >= MOVE_NAME) {
		return "the text is too long to move";
	}
	carry_add(vg, text_place(vg, f, (size_t)k));
	return NULL;
}

// Whether the point w is in the box of something a part draws on the
// side, its courtyard shown or not, texts aside.
static int on_part(struct vg *vg, struct vg_point w, int side)
{
	for (size_t i = 0; i < vg->nfiles; i++) {
		const struct vg_file *f = vg->files[i];
		int shown = vg->viewer->shows(vg, f);

		for (size_t k = 0; f->side == side && k < f->nelem; k++) {
			const struct vg_elem *e = &f->elem[k];

			if ((shown || e->ring) && !(e->size > 0) &&
			    w.x >= e->b[0] && w.x <= e->b[2] &&
			    w.y >= e->b[1] && w.y <= e->b[3]) {
				return 1;
			}
		}
	}
	return 0;
}

// The text statement, designator or label shown under the point w, its
// file into *f, -1 for none: the one with a stroke nearest within tol,
// or with box set one whose box holds w, a text statement only with no
// part there; on the side up first.
static int text_under(struct vg *vg, struct vg_point w, double tol, int box,
		      struct vg_file **f)
{
	const double p[2] = { w.x, w.y };
	double best = tol;
	int at = -1;

	for (int up = 1; at < 0 && up >= 0; up--) {
		for (size_t i = 0; i < vg->nfiles; i++) {
			struct vg_file *g = vg->files[i];
			int busy = 0; // A part there, with box.

			if (!g->nsource || !vg->viewer->shows(vg, g) ||
			    (vg->viewer->first ? vg->viewer->first(vg, g) :
						 1) != up) {
				continue;
			}
			busy = box && on_part(vg, w, g->side);
			for (size_t k = 0; k < g->nsource; k++) {
				double b[4] = { FAR, FAR, -FAR, -FAR };
				double d = 0;

				if ((!g->source[k].text &&
				     g->source[k].part < 0) ||
				    (busy && g->source[k].part < 0)) {
					continue; // A silk statement, a field,
						// a text on a part.
				}
				vg_source_box(g, (int)k, b);
				d = box ? (w.x >= b[0] && w.x <= b[2] &&
							   w.y >= b[1] &&
							   w.y <= b[3] ?
						   0 :
						   FAR) :
					  vg_source_dist(g, (int)k, p);
				if (d <= best) {
					best = d;
					at = (int)k;
					*f = g;
				}
			}
		}
	}
	return at;
}

// Takes part p along: its places on the page shown, from where they are
// seen, with its designator if a move has it apart; how many of them.
static size_t carry_take(struct vg *vg, int p)
{
	size_t n = 0;
	size_t had = vg->ncarry;
	struct vg_moved *a = places_of(vg, p, &n);

	for (size_t i = 0; i < n; i++) {
		if (a[i].f && vg->viewer->shows &&
		    !vg->viewer->shows(vg, a[i].f)) {
			vg->carry_stay = 1;
			continue;
		}
		carry_add(vg, a[i]);
	}
	for (size_t i = 0; i < vg->nmoved; i++) {
		const struct vg_moved *t = &vg->moved_as[i];
		const struct vg_source *s =
			t->f && *t->m.src ? &t->f->source[t->piece] : NULL;
		int with = 0; // Its place taken along.

		for (size_t k = 0; s && k < n; k++) {
			with |= !a[k].f ||
				(a[k].f == t->f && a[k].piece == s->place &&
				 vg->viewer->shows(vg, t->f));
		}
		if (t->part == p && with) {
			struct vg_moved r =
				text_place(vg, t->f, (size_t)t->piece);

			r.upright = 1;
			carry_add(vg, r);
		}
	}
	free(a);
	return vg->ncarry - had;
}

// With no part or text selected, what is under the pointer taken along:
// a text, designator or label by its strokes, or by its box (a text
// with no part there), else the part; why none goes, NULL if one does.
// Items selected none of which moves are said with nothing here.
static const char *carry_here(struct vg *vg)
{
	const struct vg_viewer *v = vg->viewer;
	struct vg_point w = vg_point_at(vg, vg->ptr_x, vg->ptr_y);
	double tol = PICK_PIXELS / vg->zoom;
	struct vg_file *f = NULL;
	int k = text_under(vg, w, tol, 0, &f);
	int part = -1;

	k = k < 0 ? text_under(vg, w, tol, 1, &f) : k;
	if (k >= 0) {
		return carry_text(vg, f, k);
	}
	part = v->pick(vg, w.x, w.y, tol);
	if (part < 0) {
		return !v->text_of ? "no part here to move" :
		       vg->nitem ? "no part or text selected or here to move" :
				   "no part or text here to move";
	}
	return carry_take(vg, part) ?
		       NULL :
		       "the drawing does not say where the part stands";
}

// m: the parts and texts selected, or with none the one under the
// pointer, taken along by it; what stands in the way said.
static void carry_start(struct vg *vg)
{
	const char *why = "the drawing does not say where the part stands";
	int chose = vg->nsel > 0;

	vg->carry_q = 0;
	vg->carry_stay = 0;
	if (!*vg->note_path) {
		why = "no file of notes: nothing moves";
	} else {
		for (size_t p = 0; p < vg->nchosen; p++) {
			if (vg->chosen[p]) {
				(void)carry_take(vg, (int)p);
			}
		}
		for (size_t i = 0; vg->viewer->text_of && i < vg->nitem; i++) {
			struct vg_file *f = NULL;
			int k = vg->viewer->text_of(vg, &vg->item[i], &f);
			const char *no = k < 0 ? NULL : carry_text(vg, f, k);

			chose |= k >= 0;
			why = no ? no : why;
		}
		why = chose ? why : carry_here(vg);
	}
	if (!vg->ncarry) {
		(void)snprintf(vg->said, sizeof vg->said, "%s",
			       vg->carry_stay ?
				       "no part selected is on this page" :
				       why);
		return;
	}
	carry_point(vg, vg->carry_a);
	memcpy(vg->carry_p, vg->carry_a, sizeof vg->carry_p);
	vg->carry_page = page_now(vg);
}

// r while parts are carried: a quarter turn counterclockwise as seen,
// about the pointer (where the point they are taken by is).
static void carry_turn(struct vg *vg)
{
	vg->carry_q = (vg->carry_q + (vg->flip ? 3 : 1)) & 3;
}

// Whether the place of move m, of the part and unit, of the designator
// or of the text, is one carried: a text is known by its place in the source, or if no
// other there has its words, by them.
static int carried(const struct vg *vg, const struct move *m)
{
	size_t n = 0;

	if (*m->text) {
		free(texts_of(vg, m, &n));
	}
	for (size_t i = 0; i < vg->ncarry; i++) {
		const struct move *c = &vg->carry[i].m;

		if (*m->text || *c->text) {
			if (still_at(c, m) ||
			    (n == 1 && c->side == m->side &&
			     c->page == m->page && !strcmp(c->text, m->text))) {
				return 1;
			}
		} else if (!*m->src == !*c->src && c->val == m->val &&
			   !strcmp(vg->carry[i].m.name, m->name) &&
			   !strcmp(vg->carry[i].m.unit, m->unit) &&
			   (m->side || !*m->src || still_at(c, m))) {
			return 1;
		}
	}
	return 0;
}

// The note that takes the moves carried: the first here all of whose
// moves are of places carried; -1 for none.
static long carry_note(const struct vg *vg, const char *where)
{
	for (size_t i = 0; i < vg->nnotes; i++) {
		const char *sel = vg->notes[i].sel;
		struct move m;
		int all = !strcmp(vg->notes[i].where, where) &&
			  has_moves(&vg->notes[i]);

		while (all && move_next(&sel, &m)) {
			all = carried(vg, &m);
		}
		if (all) {
			return (long)i;
		}
	}
	return -1;
}

// Takes the moves of the places carried out of every note but that of
// id, so no two notes place one part: a note left with none is deleted,
// or with words of its own stays as a remark.
static void carry_out(struct vg *vg, long id)
{
	for (size_t i = vg->nnotes; i-- > 0;) {
		struct vg_note *nt = &vg->notes[i];
		const char *sel = nt->sel;
		struct move *left = NULL;
		struct move m;
		size_t n = 0;
		size_t had = 0;

		for (; nt->id != id && move_next(&sel, &m); had++) {
			if (!carried(vg, &m)) {
				left = xrealloc(left, (n + 1) * sizeof *left);
				left[n++] = m;
			}
		}
		if (n == had) {
			free(left);
			continue;
		}
		if (!n && !strcmp(nt->text, move_words)) {
			note_drop(vg, i);
			continue;
		}
		if (n) {
			free(nt->sel);
			nt->sel = moves_sel(left, n);
		} else { // The parts it was of, its moves cut off.
			*strstr(nt->sel, " ; move ") = 0;
		}
		note_write(vg, nt, "edit", nt->sel);
		free(left);
	}
}

// A click while parts are carried: they are left there, in the note of
// their moves (carry_note) or a new one; those back where the source
// has them in none.
static void carry_place(struct vg *vg)
{
	struct vg_point w = vg_point_at(vg, vg->ptr_x, vg->ptr_y);
	struct move *m = xmalloc(vg->ncarry * sizeof *m);
	char where[VG_FIND_LEN];
	size_t n = 0;
	int same = 1; // As they were seen.

	carry_follow(vg);
	notes_replay(vg, 0); // Past the ids written by any other.
	for (size_t k = 0; k < vg->ncarry; k++) {
		const struct vg_moved *c = &vg->carry[k];
		struct move was = c->m;

		memcpy(was.from, c->seen, sizeof was.from);
		was.rot = c->seen_rot;
		same &= stays(&was);
		// A designator left where the source has it, its part moved.
		if (!stays(&c->m) ||
		    (c->f && c->part >= 0 && *c->m.src &&
		     part_moved(vg->moved_as, vg->nmoved, c->part))) {
			m[n++] = c->m;
		}
	}
	if (!same) {
		long i = -1;

		where_now(vg, where);
		i = n ? carry_note(vg, where) : -1;
		carry_out(vg, i >= 0 ? vg->notes[i].id : 0);
		i = n ? carry_note(vg, where) : -1;
		if (i >= 0) {
			struct vg_note *nt = &vg->notes[i];

			free(nt->sel);
			nt->sel = moves_sel(m, n);
			nt->x = w.x;
			nt->y = w.y;
			note_write(vg, nt, "edit", nt->sel);
		} else if (n) {
			note_add(vg, where, w.x, w.y, xstrdup(move_words),
				 moves_sel(m, n));
		}
	}
	free(m);
	carry_end(vg);
}

// An event while parts are carried: the pointer and r, a left click
// that places them, Esc or m that gives them up; a key that takes the
// window for something else (a note, a search, a reload) gives them up
// first.  Whether nothing else is to be done with it.
static int carry_event(struct vg *vg, const XEvent *e, KeySym k)
{
	if (e->type == ButtonRelease && vg->down) {
		vg->ptr_x = e->xbutton.x;
		vg->ptr_y = e->xbutton.y;
	} else if (e->type == ButtonPress && !vg->down &&
		   e->xbutton.button == BUTTON_SELECT) {
		vg->ptr_x = e->xbutton.x;
		vg->ptr_y = e->xbutton.y;
		carry_place(vg);
		return 1;
	} else if (e->type == MotionNotify && !vg->down) {
		vg->ptr_x = e->xmotion.x;
		vg->ptr_y = e->xmotion.y;
		return 1;
	} else if (k == XK_r) {
		carry_turn(vg);
		return 1;
	} else if (k == XK_Escape || k == XK_m) {
		carry_end(vg);
		return 1;
	} else if (k == XK_o || k == XK_slash || k == XK_n || k == XK_N ||
		   k == XK_F5) {
		carry_end(vg);
	}
	return 0;
}

// What is said of the move under way, in the lower right corner.
static void carry_say(struct vg *vg)
{
	struct line l = { NULL, 0, 0 };

	if (vg->ncarry == 1) {
		const struct move *m = &vg->carry[0].m;

		line_put(&l, "moving %s", *m->text ? m->text : m->ref);
	} else {
		line_put(&l, "moving %zu", vg->ncarry);
	}
	line_put(&l, " by");
	put_number(&l, vg->carry_p[0] - vg->carry_a[0]);
	put_number(&l, vg->carry_p[1] - vg->carry_a[1]);
	line_put(&l, ", turned %d%s; click: place, r: turn, Esc: give up",
		 MOVE_DEG * vg->carry_q,
		 vg->carry_stay ? "; units on other pages stay" : "");
	lower_corner(vg, l.s);
	free(l.s);
}

// The marks of the places moved: round the new, its labels aside, a
// dashed box, from the old a line to it unless they are many.
static void moves_mark(struct vg *vg)
{
	glColor3dv(note_ink);
	glEnable(GL_LINE_STIPPLE);
	glLineStipple(BAND_DASH, BAND_PATTERN);
	for (size_t i = 0; i < vg->nmoved; i++) {
		const struct vg_moved *c = &vg->moved_as[i];
		struct vg_turn on = turn_of(vg, &c->m);
		double b[4] = { FAR, FAR, -FAR, -FAR };
		double p[4];
		double mid[2];
		double old[2];

		if (stays(&c->m) || (c->f && vg->viewer->shows &&
				     !vg->viewer->shows(vg, c->f))) {
			continue;
		}
		for (size_t k = 0; k < vg->nfiles; k++) {
			const struct vg_file *f = vg->files[k];

			for (size_t j = 0;
			     !*c->m.src && (!c->f || c->f == f) && j < f->nelem;
			     j++) {
				const struct vg_elem *e = &f->elem[j];

				if (e->part != c->part ||
				    e->piece != c->piece || e->size > 0) {
					continue;
				}
				b[0] = fmin(b[0], e->b[0]);
				b[1] = fmin(b[1], e->b[1]);
				b[2] = fmax(b[2], e->b[2]);
				b[3] = fmax(b[3], e->b[3]);
			}
		}
		if (*c->m.src) {
			vg_source_box(c->f, c->piece, b);
		}
		if (b[2] < b[0]) {
			continue;
		}
		mid[0] = (b[0] + b[2]) / 2;
		mid[1] = (b[1] + b[3]) / 2;
		vg_unturned(&on, mid, old);
		if (vg->nmoved <= MOVE_LINES) {
			glBegin(GL_LINES);
			pixel_of(vg, old[0], old[1], &p[0], &p[1]);
			pixel_of(vg, mid[0], mid[1], &p[2], &p[3]);
			glVertex2d(p[0], vg->h - p[1]);
			glVertex2d(p[2], vg->h - p[3]);
			glEnd();
		}
		pixel_of(vg, b[0], b[1], &p[0], &p[1]);
		pixel_of(vg, b[2], b[3], &p[2], &p[3]);
		outline((const double[4]){ fmin(p[0], p[2]) - NOTE_PAD,
					   vg->h - fmax(p[1], p[3]) - NOTE_PAD,
					   fmax(p[0], p[2]) + NOTE_PAD,
					   vg->h - fmin(p[1], p[3]) +
						   NOTE_PAD });
	}
	glDisable(GL_LINE_STIPPLE);
}

static void draw_frame(struct vg *vg)
{
	// The help's lines, as the note of schview: a capital and two thirds
	// apart, in a box of margins 8 wide, at the lower left; one too tall
	// for the window stands under the pixels the viewer keeps at the top,
	// cut at the bottom.
	double w = 0;
	double lh = HELP_LEAD;
	double top = 0;
	size_t n = 0;
	static const double white[3] = { 1, 1, 1 };
	const double *bg = vg->light ? white : vg->viewer->bg;

	if (vg->srgb) {
		glEnable(GL_FRAMEBUFFER_SRGB);
	}
	vg->lin = vg->srgb;
	glViewport(0, 0, vg->w, vg->h);
	glClearColor((float)(vg->srgb ? linear(bg[0]) : bg[0]),
		     (float)(vg->srgb ? linear(bg[1]) : bg[1]),
		     (float)(vg->srgb ? linear(bg[2]) : bg[2]), 1);
	glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT |
		GL_DEPTH_BUFFER_BIT);
	carry_follow(vg);
	moves_show(vg);
	glMatrixMode(GL_PROJECTION);
	view_matrix(vg, vg->w, vg->h);
	// The note under the pointer, for the drawing (vg_note_names).
	vg->note_hover = vg->down || vg->noting || vg->ncarry ?
				 -1 :
				 note_at(vg, vg->ptr_x, vg->ptr_y);
	draw_scene(vg);
	// The page turned (by a key, a selection): the move is given up.
	if (vg->ncarry && page_now(vg) != vg->carry_page) {
		carry_end(vg);
		vg->redraw = 1;
	}
	if (vg->searching && vg->find_file.nrun) {
		vg_draw(vg, &vg->find_file, dark_run, find_ink);
	}
	glDisable(GL_FRAMEBUFFER_SRGB);
	vg->lin = 0;
	glLoadIdentity();
	glOrtho(0, vg->w, 0, vg->h, -1, 1);
	if (vg->viewer->overlay) {
		vg->viewer->overlay(vg);
	}
	moves_mark(vg);
	band(vg);
	ruler(vg);
	part_info(vg);
	if (vg->loading) {
		vg_corner(vg, "Loading...");
	}
	if (*vg->trouble) {
		double tw = stroke_width(vg->trouble, VG_CAP) + (2 * PAD_X);
		double th = (VG_CAP * 4 / 3) + (2 * PAD_Y);

		vg_box_ground(vg, 1);
		glRectd(0, 0, tw, th);
		glColor3d(1, 0, 0);
		vg_stroke(vg, PAD_X, th - PAD_Y - VG_CAP, vg->trouble);
	}
	if (vg->searching) {
		// It fits: what is typed and two numbers.
		if (vg->found >= 0) {
			char t[VG_FIND_LEN + COUNT_LEN];

			(void)snprintf(t, sizeof t, "/%s  %ld of %zu", vg->find,
				       vg->found + 1, vg->nmatch);
			lower_corner(vg, t);
		} else {
			lower_corner(vg, *vg->said ? vg->said : "/");
		}
	} else if (vg->ncarry) {
		carry_say(vg);
	} else if (*vg->said) {
		lower_corner(vg, vg->said);
	}
	for (; vg->help && vg->viewer->help[n]; n++) {
		w = fmax(w, stroke_width(vg->viewer->help[n], VG_CAP));
	}
	top = fmin(((double)n * lh) + (2 * PAD_Y), vg->h - vg->top);
	vg_box_ground(vg, HELP_SHADE);
	if (vg->help) {
		glRectd(0, top, w + (2 * PAD_X),
			top - ((double)n * lh) - (2 * PAD_Y));
	}
	vg_box_text(vg);
	for (size_t k = 0; k < n; k++) {
		vg_stroke(vg, PAD_X, top - PAD_Y - VG_CAP - ((double)k * lh),
			  vg->viewer->help[k]);
	}
	notes_draw(vg);
}

// Binds the buffers of the picture to draw a shot in, as the window
// would show it, at their lower left (draw_frame's viewport); returns
// whether it could.
static int shot_buffers(struct vg *vg)
{
	if (!picture_ready(vg)) {
		return 0;
	}
	glBindFramebuffer(GL_FRAMEBUFFER, vg->rfbo);
	if (glCheckFramebufferStatus(GL_FRAMEBUFFER) !=
	    GL_FRAMEBUFFER_COMPLETE) {
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		return 0;
	}
	return 1;
}

// A frame in the window.  A shot asked for is drawn apart first, in
// buffers of its own, so it is the frame whatever the window is let
// show: on a tag not shown, off the screen, covered.
static void frame(struct vg *vg)
{
	if (*vg->shot) {
		int off = shot_buffers(vg);

		draw_frame(vg);
		take_shot(vg, off);
		if (!off) {
			glXSwapBuffers(vg->dpy, vg->win);
			return;
		}
	}
	draw_frame(vg);
	glXSwapBuffers(vg->dpy, vg->win);
}

// The name of the viewer, for what ends it, and the message of the
// window manager closing the window.
static const char *who = "vgview";
static Atom wm_delete;

// Writes s to stderr, as a signal's handler may.
static void say(const char *s)
{
	ssize_t r = write(STDERR_FILENO, s, strlen(s));

	(void)r;
}

// A signal that would end the viewer with no word: says which, then
// ends it as the signal does (a core, if it dumps one).
static void ended(int sig)
{
	static const struct {
		int sig;
		const char *name;
	} t[] = {
		{ SIGHUP, "SIGHUP" },
		{ SIGINT, "SIGINT" },
		{ SIGQUIT, "SIGQUIT" },
		{ SIGILL, "SIGILL, a check of the program failed" },
		{ SIGTRAP, "SIGTRAP" },
		{ SIGABRT, "SIGABRT" },
		{ SIGBUS, "SIGBUS" },
		{ SIGFPE, "SIGFPE" },
		{ SIGSEGV, "SIGSEGV" },
		{ SIGUSR1, "SIGUSR1" },
		{ SIGUSR2, "SIGUSR2" },
		{ SIGALRM, "SIGALRM" },
		{ SIGTERM, "SIGTERM" },
		{ SIGXCPU, "SIGXCPU" },
		{ SIGXFSZ, "SIGXFSZ" },
		{ SIGVTALRM, "SIGVTALRM" },
		{ SIGPROF, "SIGPROF" },
		{ SIGSYS, "SIGSYS" },
		{ SIGPOLL, "SIGPOLL" },
	};
	size_t i = 0;

	typing_drop(); // A box's marker goes with the viewer.
	while (i < sizeof t / sizeof *t - 1 && t[i].sig != sig) {
		i++;
	}
	say(who);
	say(": ended by ");
	say(t[i].sig == sig ? t[i].name : "a signal");
	say("\n");
	(void)raise(sig); // Its own action again, SA_RESETHAND.
}

// Every signal whose action ends the viewer says so first; a write to
// a pipe gone (the other viewer's) fails instead of ending it.
static void catch_signals(void)
{
	static const int sig[] = { SIGHUP,  SIGINT,  SIGQUIT, SIGILL,
				   SIGTRAP, SIGABRT, SIGBUS,  SIGFPE,
				   SIGSEGV, SIGUSR1, SIGUSR2, SIGALRM,
				   SIGTERM, SIGXCPU, SIGXFSZ, SIGVTALRM,
				   SIGPROF, SIGSYS,  SIGPOLL };
	static char alt[ALT_STACK];
	stack_t st;
	struct sigaction sa;

	memset(&st, 0, sizeof st);
	st.ss_sp = alt;
	st.ss_size = sizeof alt;
	(void)sigaltstack(&st, NULL); // A stack overflow still says so.
	memset(&sa, 0, sizeof sa);
	(void)sigemptyset(&sa.sa_mask);
	sa.sa_handler = ended;
	sa.sa_flags = (int)(SA_RESETHAND | SA_ONSTACK);
	for (size_t i = 0; i < sizeof sig / sizeof *sig; i++) {
		struct sigaction was;

		// One ignored when the viewer started (nohup) stays so.
		if (!sigaction(sig[i], NULL, &was) &&
		    was.sa_handler != SIG_IGN) {
			(void)sigaction(sig[i], &sa, NULL);
		}
	}
	(void)signal(SIGPIPE, SIG_IGN);
}

// An error of a request to X: told, the first few, and carried on.
static int x_error(Display *d, XErrorEvent *e)
{
	static int told;

	if (told < X_ERRORS) {
		char t[X_ERROR_LEN];

		XGetErrorText(d, e->error_code, t, sizeof t);
		(void)fprintf(stderr,
			      "%s: X error, carried on: %s (request %d.%d)\n",
			      who, t, e->request_code, e->minor_code);
	} else if (told == X_ERRORS) {
		(void)fprintf(stderr, "%s: more X errors, not told\n", who);
	}
	if (told <= X_ERRORS) {
		told++;
	}
	return 0;
}

// The connection to X lost: nothing more can be shown.
static int x_lost(Display *d)
{
	int e = errno;

	(void)fprintf(stderr, "%s: lost the X display %s (%s)\n", who,
		      DisplayString(d),
		      e && e != EAGAIN ? strerror(e) : "connection closed");
	exit(2);
}

// The path of a file of the viewer's into p of size n: given, "" for
// "-"; with none given, path and ext.  Whether it fits.
static int beside(char *p, size_t n, const char *given, const char *path,
		  const char *ext)
{
	int r = snprintf(p, n, "%s%s", given ? given : path, given ? "" : ext);

	if (given && !strcmp(given, "-")) {
		*p = 0;
	}
	return r >= 0 && (size_t)r < n;
}

// -w NOTES: returns once no viewer has a note's box open on the file
// of the notes NOTES, a marker (NOTES.typing.PID) of a process gone
// counted as none; looks each WAIT_MS.  Ends the program, 0, or 2 if
// the directory cannot be read.
static void typing_wait(const char *notes)
{
	const char *slash = strrchr(notes, '/');
	const char *base = slash ? slash + 1 : notes;
	char dir[VG_SHOT_LEN];
	char pre[VG_SHOT_LEN];
	size_t npre = 0;

	if (!slash) {
		(void)snprintf(dir, sizeof dir, ".");
	} else if ((size_t)(slash - notes) >= sizeof dir ||
		   strlen(base) + strlen(".typing.") >= sizeof pre) {
		(void)fprintf(stderr, "%s: too long a path\n", who);
		exit(2);
	} else {
		(void)snprintf(dir, sizeof dir, "%.*s",
			       slash == notes ? 1 : (int)(slash - notes),
			       notes);
	}
	(void)snprintf(pre, sizeof pre, "%s.typing.", base);
	npre = strlen(pre);
	for (;;) {
		DIR *d = opendir(dir);
		const struct dirent *e = NULL;
		int busy = 0;
		const struct timespec pause = { 0, WAIT_MS * 1000000L };

		if (!d && errno == ENOENT) {
			exit(0); // No directory, no box.
		}
		if (!d) {
			(void)fprintf(stderr, "%s: %s: %s\n", who, dir,
				      strerror(errno));
			exit(2);
		}
		while (!busy && (e = readdir(d)) != NULL) {
			const char *n = e->d_name;
			char *end = NULL;
			long pid = 0;

			if (strncmp(n, pre, npre) != 0 ||
			    !isdigit((unsigned char)n[npre])) {
				continue;
			}
			errno = 0;
			pid = strtol(n + npre, &end, DECIMAL_BASE);
			if (errno || *end || pid <= 0 || (pid_t)pid != pid) {
				continue;
			}
			busy = kill((pid_t)pid, 0) == 0 || errno != ESRCH;
		}
		(void)closedir(d);
		if (!busy) {
			exit(0);
		}
		(void)nanosleep(&pause, NULL);
	}
}

int vg_start(struct vg *vg, int argc, char **argv, const struct vg_viewer *v)
{
	// Four samples and linear light, or none; then without linear light.
	// Each sample costs about a pixel more.
	int attr[] = { GLX_DRAWABLE_TYPE,
		       GLX_WINDOW_BIT,
		       GLX_RENDER_TYPE,
		       GLX_RGBA_BIT,
		       GLX_DOUBLEBUFFER,
		       True,
		       GLX_RED_SIZE,
		       COLOR_BITS,
		       GLX_GREEN_SIZE,
		       COLOR_BITS,
		       GLX_BLUE_SIZE,
		       COLOR_BITS,
		       GLX_DEPTH_SIZE,
		       DEPTH_BITS,
		       GLX_STENCIL_SIZE,
		       STENCIL_BITS,
		       GLX_FRAMEBUFFER_SRGB_CAPABLE_ARB,
		       True,
		       GLX_SAMPLE_BUFFERS,
		       1,
		       GLX_SAMPLES,
		       4,
		       None };
	char name[CLASS_LEN];
	char cls[CLASS_LEN];
	XClassHint hint = { name, cls };
	XSetWindowAttributes wa;
	XVisualInfo *vi = NULL;
	GLXFBConfig *fc = NULL;
	GLXContext ctx = NULL;
	int n = 0;
	long pid = 0;
	int a = 1; // The first file argument.
	const char *sel = NULL;
	const char *notes = NULL;
	const char *res = NULL; // The instance name, if given.
	int list = 0;
	const char *first = NULL; // The first file.

	vg->viewer = v;
	who = v->name;
	if (argc == 3 && !strcmp(argv[1], "-w")) {
		typing_wait(argv[2]);
	}
	catch_signals();
	(void)atexit(typing_drop);
	(void)XSetErrorHandler(x_error);
	(void)XSetIOErrorHandler(x_lost);
	// The options before the files: -s FILE, -n FILE, -name NAME, -l.
	while (a < argc) {
		if (!strcmp(argv[a], "-l")) {
			list = 1;
			a++;
		} else if (a + 1 < argc && !strcmp(argv[a], "-s")) {
			sel = argv[a + 1];
			a += 2;
		} else if (a + 1 < argc && !strcmp(argv[a], "-n")) {
			notes = argv[a + 1];
			a += 2;
		} else if (a + 1 < argc && !strcmp(argv[a], "-name")) {
			res = argv[a + 1];
			a += 2;
		} else {
			break;
		}
	}
	// -l lists the notes of -n FILE with no file of a drawing.
	first = a < argc ? argv[a] : list ? notes : NULL;
	if (!first || *first == '-') {
		(void)fprintf(stderr,
			      "usage: %s [-s FILE] [-n FILE] [-name NAME] [-l] "
			      "FILE.vec...\n"
			      "       %s -w NOTES\n",
			      v->name, v->name);
		exit(2);
	}
	// The files of the selection and of the notes: as given, - for
	// none; else beside the first file.
	if (!beside(vg->sel_path, sizeof vg->sel_path, sel, first, ".sel") ||
	    !beside(vg->note_path, sizeof vg->note_path, notes, first,
		    ".notes")) {
		(void)fprintf(stderr, "%s: too long a path\n", v->name);
		exit(2);
	}
	(void)notes_follow(vg, 1);
	if (list) {
		notes_list(vg);
	}
	vg->dpy = XOpenDisplay(NULL);
	if (!vg->dpy) {
		(void)fprintf(stderr, "%s: no display\n", v->name);
		exit(2);
	}
	// Four samples a pixel, or none: more cost every frame and every
	// resize far more than they smooth.
	for (vg->srgb = 1; !fc && vg->srgb >= 0; vg->srgb--) {
		for (int s = 4; !fc && s >= 0; s -= 4) {
			attr[ATTR_SRGB] = vg->srgb;
			attr[ATTR_SAMPLE_BUFFERS] = !!s;
			attr[ATTR_SAMPLES] = s;
			fc = glXChooseFBConfig(vg->dpy, DefaultScreen(vg->dpy),
					       attr, &n);
			fc = n > 0 ? fc : NULL;
		}
	}
	vg->srgb++;
	vi = fc ? glXGetVisualFromFBConfig(vg->dpy, fc[0]) : NULL;
	if (!vi) {
		(void)fprintf(stderr, "%s: no OpenGL visual\n", v->name);
		exit(2);
	}
	memset(&wa, 0, sizeof wa);
	wa.colormap = XCreateColormap(vg->dpy, DefaultRootWindow(vg->dpy),
				      vi->visual, AllocNone);
	wa.event_mask = ExposureMask | StructureNotifyMask | KeyPressMask |
			ButtonPressMask | ButtonReleaseMask |
			PointerMotionMask | LeaveWindowMask;
	vg->win = XCreateWindow(vg->dpy, DefaultRootWindow(vg->dpy), 0, 0,
				(unsigned)vg->w, (unsigned)vg->h, 0, vi->depth,
				InputOutput, vi->visual,
				CWColormap | CWEventMask, &wa);
	(void)snprintf(name, sizeof name, "%s", res ? res : v->name);
	(void)snprintf(cls, sizeof cls, "%c%s", v->name[0] - 'a' + 'A',
		       v->name + 1);
	XSetClassHint(vg->dpy, vg->win, &hint);
	vg_title(vg->dpy, vg->win, argv[a], v->dir_title);
	// The process, by which window placers know the window.
	pid = (long)getpid();
	XChangeProperty(vg->dpy, vg->win,
			XInternAtom(vg->dpy, "_NET_WM_PID", False), XA_CARDINAL,
			PROP_LONGS, PropModeReplace,
			(const unsigned char *)&pid, 1);
	wm_delete = XInternAtom(vg->dpy, "WM_DELETE_WINDOW", False);
	clip_atoms(vg->dpy);
	(void)XSetWMProtocols(vg->dpy, vg->win, &wm_delete, 1);
	ctx = glXCreateNewContext(vg->dpy, fc[0], GLX_RGBA_TYPE, NULL, True);
	if (!ctx || !glXMakeCurrent(vg->dpy, vg->win, ctx)) {
		(void)fprintf(stderr, "%s: no OpenGL context\n", v->name);
		exit(2);
	}
	XFree(vi);
	XFree((void *)fc);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glEnableClientState(GL_VERTEX_ARRAY);
	vg_init(vg);
	return a;
}

// Fits the view to box b.
static void fit_to(struct vg *vg, const double b[4])
{
	int odd = vg->turn & 1;

	vg->x = (b[0] + b[2]) / 2;
	vg->y = (b[1] + b[3]) / 2;
	vg->zoom = fmin(vg->w / (b[odd ? 3 : 2] - b[odd] + FIT_SLACK),
			vg->h / (b[odd ? 2 : 3] - b[!odd] + FIT_SLACK)) *
		   vg->fill;
}

static void fit(struct vg *vg)
{
	fit_to(vg, vg->fit_box);
}

// A pixel of the window, from the middle.
struct pixel {
	int x, y;
};

// The pixel (px, py) of the window from its middle.
static struct pixel from_middle(const struct vg *vg, int px, int py)
{
	int cx = vg->w / 2;
	int cy = vg->h / 2;
	struct pixel p = { px - cx, py - cy };

	return p;
}

struct vg_point vg_point_at(const struct vg *vg, int px, int py)
{
	struct pixel p = from_middle(vg, px, py);
	double d[2];
	struct vg_point w;

	unseen(vg, p.x / vg->zoom, -p.y / vg->zoom, d);
	w.x = vg->x + d[0];
	w.y = vg->y + d[1];
	return w;
}

// Zooms n steps of the wheel about the pixel p from the middle.
static void wheel(struct vg *vg, struct pixel p, int n)
{
	double d[2];
	double x = 0;
	double y = 0;

	unseen(vg, p.x / vg->zoom, -p.y / vg->zoom, d);
	x = vg->x + d[0];
	y = vg->y + d[1];
	vg->zoom *= pow(WHEEL_ZOOM, n);
	unseen(vg, p.x / vg->zoom, -p.y / vg->zoom, d);
	vg->x = x - d[0];
	vg->y = y - d[1];
	vg->fresh = 0;
}

static void drag(struct vg *vg, int dx, int dy)
{
	double d[2];

	unseen(vg, dx / vg->zoom, -dy / vg->zoom, d);
	vg->x -= d[0];
	vg->y -= d[1];
	vg->fresh = vg->fresh && !dx && !dy;
}

// The monitor of the root point (x, y), as left, top, right, bottom:
// the screen's, without Xinerama.
static void monitor(struct vg *vg, int x, int y, int m[4])
{
	XineramaScreenInfo *s = NULL;
	int n = 0;

	m[0] = m[1] = 0;
	m[2] = DisplayWidth(vg->dpy, DefaultScreen(vg->dpy));
	m[3] = DisplayHeight(vg->dpy, DefaultScreen(vg->dpy));
	if (XineramaIsActive(vg->dpy)) {
		s = XineramaQueryScreens(vg->dpy, &n);
	}
	for (int i = 0; i < n; i++) {
		if (x >= s[i].x_org && x < s[i].x_org + s[i].width &&
		    y >= s[i].y_org && y < s[i].y_org + s[i].height) {
			m[0] = s[i].x_org;
			m[1] = s[i].y_org;
			m[2] = s[i].x_org + s[i].width;
			m[3] = s[i].y_org + s[i].height;
		}
	}
	XFree(s);
}

// The pointer of a drag at an edge of monitor m goes round to the other
// edge; the last point (lx, ly) of the drag moves with it, and the
// motion queued before it is dropped, so the view goes on without a
// jump.
static void wrap(struct vg *vg, const XMotionEvent *e, const int m[4], int *lx,
		 int *ly)
{
	int x = e->x_root;
	int y = e->y_root;
	XEvent q;

	if (x <= m[0]) {
		x = m[2] - 2;
	} else if (x >= m[2] - 1) {
		x = m[0] + 1;
	}
	if (y <= m[1]) {
		y = m[3] - 2;
	} else if (y >= m[3] - 1) {
		y = m[1] + 1;
	}
	if (x == e->x_root && y == e->y_root) {
		return;
	}
	XWarpPointer(vg->dpy, None, DefaultRootWindow(vg->dpy), 0, 0, 0, 0, x,
		     y);
	XSync(vg->dpy, False);
	while (XCheckTypedWindowEvent(vg->dpy, vg->win, MotionNotify, &q)) {
	}
	*lx += x - e->x_root;
	*ly += y - e->y_root;
}

// A click on a mark of a group (group_at): its parts selected, or with
// Shift or Ctrl added, and printed as a box prints them; whether it was
// on one.
static int group_click(struct vg *vg, int px, int py)
{
	unsigned char *in = NULL;
	int on = 0;

	if (!vg->viewer->group_at) {
		return 0;
	}
	in = xrealloc(NULL, vg->nparts + 1);
	memset(in, 0, vg->nparts + 1);
	on = vg->viewer->group_at(vg, px, py, in);
	if (on && !vg->add && !vg->flip_sel) {
		vg_select(vg, -1);
	}
	for (size_t p = 0; on && p < vg->nparts; p++) {
		if (in[p]) {
			choose(vg, (int)p, 1);
		}
	}
	if (on) {
		report(vg);
	}
	free(in);
	return on;
}

// A click with Ctrl on the viewer's own item, taken in or out (toggle),
// the selection said if it changed and the viewer has not said it;
// whether it was not on a part.
static int toggled(struct vg *vg, int px, int py)
{
	size_t was = vg->nitem;
	int r = vg->viewer->toggle ? vg->viewer->toggle(vg, px, py) : 0;

	if (r == 1 && vg->nitem != was) {
		report(vg);
	}
	return r != 0;
}

// A click with Shift on the viewer's own (add_click), the selection
// said if its items changed; whether it was not on a part.
static int added(struct vg *vg, int px, int py)
{
	size_t was = vg->nitem;

	if (!vg->viewer->add_click || !vg->viewer->add_click(vg, px, py)) {
		return 0;
	}
	if (vg->nitem != was) {
		report(vg);
	}
	return 1;
}

// A click: on a mark of a group, its parts (group_click); the viewer's
// own (its bar), or the part there alone, or clear; with Ctrl, the
// viewer's own item (toggle) or the part there in or out of the
// selection, the rest kept; with Shift, the viewer's own item
// (add_click) or the part there in or out of the selection.
static void click(struct vg *vg, int px, int py)
{
	struct vg_point w = vg_point_at(vg, px, py);

	// On the box of the part, a value copied.
	if (info_click(vg, px, py)) {
		return;
	}
	// On a note's marker, its box.
	if (*vg->note_path && note_at(vg, px, py) >= 0) {
		vg->note_want = 1;
		vg->want_x = px;
		vg->want_y = py;
		return;
	}
	if (group_click(vg, px, py)) {
		return;
	}
	if (vg->flip_sel && toggled(vg, px, py)) {
		return;
	}
	if (!vg->flip_sel && vg->add && added(vg, px, py)) {
		return;
	}
	if (vg->add || vg->flip_sel) {
		int part =
			vg->viewer->pick(vg, w.x, w.y, PICK_PIXELS / vg->zoom);

		if (part >= 0) {
			choose(vg, part, !vg_selected(vg, part));
			report(vg);
		}
	} else if (!vg->viewer->click || !vg->viewer->click(vg, px, py)) {
		vg_select(vg, vg->viewer->pick(vg, w.x, w.y,
					       PICK_PIXELS / vg->zoom));
		if (vg->sel >= 0) {
			report(vg);
		}
	}
}

// Whether box a lies wholly inside box b.
static int inside(const double a[4], const double b[4])
{
	return a[0] >= b[0] && a[1] >= b[1] && a[2] <= b[2] && a[3] <= b[3];
}

// The parts a box b selects, into in, a flag a part: in a window those
// whose drawing in the files shown (of those, with first, the ones the
// viewer's first takes) lies wholly inside it, in a crossing those of
// which any touches it; their labels aside.  Returns whether any.
static int box_parts(struct vg *vg, const double b[4], int cross, int first,
		     unsigned char *in)
{
	int any = 0;

	double(*box)[4] = malloc((vg->nparts + 1) * sizeof *box);

	if (!box) {
		(void)fprintf(stderr, "%s: out of memory\n", vg->viewer->name);
		exit(2);
	}
	for (size_t p = 0; p < vg->nparts; p++) {
		box[p][0] = box[p][1] = FAR;
		box[p][2] = box[p][3] = -FAR;
	}
	for (size_t i = 0; i < vg->nfiles; i++) {
		const struct vg_file *f = vg->files[i];

		if ((vg->viewer->shows && !vg->viewer->shows(vg, f)) ||
		    (first && !vg->viewer->first(vg, f))) {
			continue;
		}
		if (cross) {
			vg_touching(f, b, 1 / vg->zoom, in);
		} else {
			vg_drawn_boxes(f, box);
		}
	}
	for (size_t p = 0; p < vg->nparts; p++) {
		if (!cross) {
			in[p] = box[p][2] >= box[p][0] && inside(box[p], b);
		}
		if (in[p]) {
			any = 1;
		}
	}
	free((void *)box);
	return any;
}

// A left drag let go at (px, py): the parts its box selects, or with
// none the viewer's items of one kind it holds (box), are selected,
// added to those selected with Shift, or with Ctrl each taken in or
// out; with Shift, both the parts and the items if the viewer's box is
// mixed (box_mixed).
static void select_box(struct vg *vg, int px, int py)
{
	struct vg_point a = vg_point_at(vg, vg->ax, vg->ay);
	struct vg_point c = vg_point_at(vg, px, py);
	double b[4] = { fmin(a.x, c.x), fmin(a.y, c.y), fmax(a.x, c.x),
			fmax(a.y, c.y) };
	unsigned char *in = calloc(vg->nparts + 1, 1);
	int any = 0;

	if (!in) {
		(void)fprintf(stderr, "%s: out of memory\n", vg->viewer->name);
		exit(2);
	}
	// The files the viewer takes first, if any part is there; else all.
	if (!vg->viewer->first || !box_parts(vg, b, crossing(vg, px), 1, in)) {
		memset(in, 0, vg->nparts + 1);
		(void)box_parts(vg, b, crossing(vg, px), 0, in);
	}
	if (!vg->add && !vg->flip_sel) {
		vg_select(vg, -1);
	}
	for (size_t p = 0; p < vg->nparts; p++) {
		if (in[p]) {
			choose(vg, (int)p,
			       !vg->flip_sel || !vg_selected(vg, (int)p));
			any = 1;
		}
	}
	free(in);
	if (vg->viewer->box &&
	    (!any || (vg->viewer->box_mixed && vg->add && !vg->flip_sel))) {
		vg->viewer->box(vg, b, crossing(vg, px), vg->flip_sel);
	}
	report(vg);
}

void vg_fit(struct vg *vg, const double box[4])
{
	memcpy(vg->fit_box, box, sizeof vg->fit_box);
	fit(vg);
}

void vg_box(struct vg *vg, const double box[4])
{
	memcpy(vg->fit_box, box, sizeof vg->fit_box);
}

// Whether the point (x, y) of the drawing is within a pixel of the
// middle of the window.
static int centered(const struct vg *vg, double x, double y)
{
	return fabs(x - vg->x) * vg->zoom <= CENTER_PIXELS &&
	       fabs(y - vg->y) * vg->zoom <= CENTER_PIXELS;
}

// The box of the parts selected and of the viewer's own items
// (own_box); empty for none.
static void chosen_box(struct vg *vg, double b[4])
{
	b[0] = b[1] = FAR;
	b[2] = b[3] = -FAR;
	for (size_t i = 0; i < vg->nchosen; i++) {
		double o[4];

		if (!vg->chosen[i]) {
			continue;
		}
		vg_part_box(vg, (int)i, o);
		for (int j = 0; o[2] >= o[0] && j < 4; j++) {
			b[j] = j < 2 ? fmin(b[j], o[j]) : fmax(b[j], o[j]);
		}
	}
	if (vg->nitem && vg->viewer->own_box) {
		vg->viewer->own_box(vg, b);
	}
}

// F: turns to the selection as c does and fits the view to its box,
// grown by a margin (fit_least), within the box Space fits; with
// nothing selected, nothing.
static void fit_selection(struct vg *vg)
{
	const double *a = vg->fit_box;
	double b[4];
	double mx = 0;
	double my = 0;

	if (vg->viewer->seek) {
		vg->viewer->seek(vg);
	}
	chosen_box(vg, b);
	if (b[2] < b[0]) {
		return;
	}
	mx = fmax((b[2] - b[0]) * FIT_MARGIN, vg->viewer->fit_least);
	my = fmax((b[3] - b[1]) * FIT_MARGIN, vg->viewer->fit_least);
	b[0] = fmax(b[0] - mx, a[0]);
	b[1] = fmax(b[1] - my, a[1]);
	b[2] = fmin(b[2] + mx, a[2]);
	b[3] = fmin(b[3] + my, a[3]);
	if (b[2] >= b[0] && b[3] >= b[1]) {
		fit_to(vg, b);
		vg->fresh = 0;
	}
}

// A search: the designator of each part (NULL for none), and the text
// records of the parts and the nets, each with its part and its net (-1
// none) and the page it is on (from 0).
struct vg_search {
	char **ref;
	size_t nref;
	char **text;
	int *of, *net_of;
	long *page;
	size_t ntext;
};

// Where the index reads: the part and the net open, the page, and
// whether a page record was read.
struct index_at {
	int part, net;
	long page;
	int paged;
};

// The index of the part of the name, -1 for none (none added).
static int part_find(const struct vg *vg, const char *s)
{
	for (size_t i = 0; i < vg->nparts; i++) {
		if (!strcmp(vg->parts[i], s)) {
			return (int)i;
		}
	}
	return -1;
}

// The search's index emptied.
static void search_free(struct vg_search *s)
{
	for (size_t i = 0; i < s->nref; i++) {
		free(s->ref[i]);
	}
	for (size_t i = 0; i < s->ntext; i++) {
		free(s->text[i]);
	}
	free((void *)s->ref);
	free((void *)s->text);
	free(s->of);
	free(s->net_of);
	free(s->page);
	memset(s, 0, sizeof *s);
}

// Keeps text record line of the part or the net open, on its page.
static void index_text(struct vg_search *s, const char *line,
		       const struct index_at *at)
{
	size_t n = s->ntext + 1;

	s->text = (char **)xrealloc((void *)s->text, n * sizeof *s->text);
	s->of = xrealloc(s->of, n * sizeof *s->of);
	s->net_of = xrealloc(s->net_of, n * sizeof *s->net_of);
	s->page = xrealloc(s->page, n * sizeof *s->page);
	s->text[s->ntext] = xstrdup(line);
	s->of[s->ntext] = at->part;
	s->net_of[s->ntext] = at->net;
	s->page[s->ntext++] = at->page;
}

// A record of a file read for the index: a part record (part NAME
// [REF]) opens or closes a part, its designator kept; a net record a
// net; a page record a page (those before the first are of the first);
// a text record of a part or a net is kept.
static void index_record(struct vg *vg, char *line, struct index_at *at)
{
	struct vg_search *s = vg->search;
	int *part = &at->part;

	if (!strncmp(line, "page ", strlen("page "))) {
		at->page += at->paged > 0;
		at->paged = 1;
	} else if (!strncmp(line, "net", strlen("net")) &&
		   (!line[strlen("net")] || line[strlen("net")] == ' ')) {
		char *name = line + strlen("net");

		at->net = -1;
		if (*name) {
			name++;
			name[strcspn(name, " ")] = 0;
			at->net = vg_net_find(vg, name);
		}
	} else if (!strncmp(line, "part", strlen("part")) &&
		   (!line[strlen("part")] || line[strlen("part")] == ' ')) {
		char *name = line + strlen("part");
		char *ref = NULL;

		*part = -1;
		if (!*name) {
			return;
		}
		name++;
		ref = strchr(name, ' ');
		if (ref) {
			*ref++ = 0;
			ref[strcspn(ref, " ")] = 0;
		}
		*part = part_find(vg, name);
		if (*part >= 0 && ref && *ref && !s->ref[*part]) {
			s->ref[*part] = xstrdup(ref);
		}
	} else if ((*part >= 0 || at->net >= 0) &&
		   !strncmp(line, "text ", strlen("text "))) {
		index_text(s, line, at);
	}
}

// Reads the part and text records of the viewer's files into the
// search's index, anew.
static void search_index(struct vg *vg)
{
	char *line = NULL;
	size_t cap = 0;

	if (!vg->search) {
		vg->search = xrealloc(NULL, sizeof *vg->search);
		memset(vg->search, 0, sizeof *vg->search);
	}
	search_free(vg->search);
	vg->search->nref = vg->nparts;
	vg->search->ref = (char **)xrealloc(
		NULL, (vg->nparts + 1) * sizeof *vg->search->ref);
	memset((void *)vg->search->ref, 0,
	       (vg->nparts + 1) * sizeof *vg->search->ref);
	for (size_t i = 0; i < vg->npaths; i++) {
		FILE *in = fopen(vg->paths[i], "r");
		struct index_at at = { -1, -1, 0, 0 };

		while (in && get_line(&line, &cap, in) > 0) {
			line[strcspn(line, "\n")] = 0;
			index_record(vg, line, &at);
		}
		if (in) {
			(void)fclose(in);
		}
	}
	free(line);
}

// Whether c and d are alike for a search: case aside, a dot a slash.
static int alike(char c, char d)
{
	int a = c == '/' ? '.' : tolower((unsigned char)c);
	int e = d == '/' ? '.' : tolower((unsigned char)d);

	return a == e;
}

// Where q is in s (alike); NULL for none, or for q empty.
static const char *find_in(const char *s, const char *q)
{
	for (; *q && *s; s++) {
		size_t i = 0;

		while (q[i] && s[i] && alike(s[i], q[i])) {
			i++;
		}
		if (!q[i]) {
			return s;
		}
	}
	return NULL;
}

// Whether c parts the components of a name.
static int dot(char c)
{
	return c == '.' || c == '/';
}

// How well name s holds what is typed, q (as plicad's view ranks it): 1 the whole
// name, 2 a whole component, 3 the start of a component, 4 anywhere; 0
// not at all.
static int name_rank(const struct vg *vg, const char *s)
{
	const char *q = vg->find;
	size_t n = strlen(q);
	int best = 0;

	for (const char *m = s; (m = find_in(m, q)) != NULL; m++) {
		int start = m == s || dot(m[-1]);
		int end = !m[n] || dot(m[n]);
		int r = 4;

		if (start && end) {
			r = m == s && !m[n] ? 1 : 2;
		} else if (start) {
			r = 3;
		}
		best = !best || r < best ? r : best;
	}
	return best;
}

// How well the fields of part p (its value, symbol, footprint and those
// of the source; not where it is) hold what is typed: 5 if one does
// anywhere, case aside, else 0; *len the length of that field.
static int field_rank(const struct vg *vg, int p, size_t *len)
{
	static const char *const where[] = { "page", "side", "rot", "at" };
	const char *ref = NULL;
	const char *a = NULL;

	vg_about(vg, p, &ref, &a);
	for (size_t k = 0; a && *a; a += k + (a[k] == '\n')) {
		size_t w = strcspn(a, " \n");
		size_t i = 0;
		char t[VG_FIELD_LEN];

		k = strcspn(a, "\n");
		while (i < sizeof where / sizeof *where &&
		       (strlen(where[i]) != w ||
			strncmp(a, where[i], w) != 0)) {
			i++;
		}
		if (i < sizeof where / sizeof *where || w >= k) {
			continue;
		}
		(void)snprintf(t, sizeof t, "%.*s", (int)(k - w - 1),
			       a + w + 1);
		if (find_in(t, vg->find)) {
			*len = strlen(t);
			return 5;
		}
	}
	return 0;
}

// A match of a search: a part or a net (net), its index, its rank and
// the length of what it matched.
struct hit {
	int net, i, rank;
	size_t len;
};

// The better rank first, then a part before a net, then the shorter,
// then the one read first.
static int hit_order(const void *x, const void *y)
{
	const struct hit *a = x;
	const struct hit *b = y;

	if (a->rank != b->rank) {
		return a->rank - b->rank;
	}
	if (a->net != b->net) {
		return a->net - b->net;
	}
	if (a->len != b->len) {
		return a->len < b->len ? -1 : 1;
	}
	return a->i - b->i;
}

// The text of text record t, past its numbers; NULL for none.
static const char *text_of(const char *t)
{
	const char *r = t;
	double d = 0;
	int j = 0;
	int n = 0;

	if (scan(&r, "text %lf %lf %d %lf %lf %n", &d, &d, &j, &d, &d, &n) !=
		    TEXT_NUMS ||
	    !n) {
		return NULL;
	}
	return t + n;
}

// Ranks net n for the search into t: by its name, or better by a text
// of its (a flag's, a label's).
static void net_hit(const struct vg *vg, int n, struct hit *t)
{
	const struct vg_search *s = vg->search;

	*t = (struct hit){ 1, n, name_rank(vg, vg->nets[n]),
			   strlen(vg->nets[n]) };
	for (size_t i = 0; i < s->ntext; i++) {
		const char *b = s->net_of[i] == n ? text_of(s->text[i]) : NULL;
		int r = b ? name_rank(vg, b) : 0;

		if (r && (!t->rank || r < t->rank)) {
			t->rank = r;
			t->len = strlen(b);
		}
	}
}

// The matches of what is typed, parts and nets, in a fixed order: a
// part whose designator it is (R107) first, then by how well a name
// holds it (name_rank), a designator ranked as a name of one component,
// a net by its name or a text of its, then a part by a field of its
// (field_rank); a rank as good a part first, then the shorter of what
// matched, then the one read first.
static void search_match(struct vg *vg)
{
	const struct vg_search *s = vg->search;
	struct hit *h =
		xrealloc(NULL, (vg->nparts + vg->nnets + 1) * sizeof *h);
	size_t n = 0;

	for (size_t p = 0; p < vg->nparts; p++) {
		const char *ref = p < s->nref ? s->ref[p] : NULL;
		int by_ref = ref ? name_rank(vg, ref) : 0;
		struct hit t = { 0, (int)p, name_rank(vg, vg->parts[p]),
				 strlen(vg->parts[p]) };

		// The designator whole ranks before any name (0 after 1),
		// a part of it as the like part of a name.
		if (by_ref == 1) {
			by_ref = -1;
		}
		if (by_ref && (!t.rank || by_ref < t.rank)) {
			t.rank = by_ref;
			t.len = strlen(ref);
		}
		if (!t.rank) { // After every name: a value, an mpn, ...
			t.rank = field_rank(vg, (int)p, &t.len);
		}
		if (t.rank) {
			h[n++] = t;
		}
	}
	for (size_t k = 0; k < vg->nnets; k++) {
		net_hit(vg, (int)k, &h[n]);
		n += h[n].rank != 0;
	}
	qsort(h, n, sizeof *h, hit_order);
	vg->match = xrealloc(vg->match, (n + 1) * sizeof *vg->match);
	for (size_t i = 0; i < n; i++) {
		vg->match[i] = h[i].net ? -1 - h[i].i : h[i].i;
	}
	vg->nmatch = n;
	free(h);
}

// Writes text record t with the characters of what is typed alone, the
// others spaces (a character of several bytes one), so each stays in
// its place; nothing if it holds none.
static void lit_text(FILE *out, const struct vg *vg, const char *t)
{
	const char *q = vg->find;
	const char *body = text_of(t);
	char *mask = NULL;
	size_t len = 0;
	size_t ql = strlen(q);
	int n = body ? (int)(body - t) : 0;

	if (!body || !find_in(body, q)) {
		return;
	}
	len = strlen(body);
	mask = xrealloc(NULL, len + 1);
	memset(mask, 0, len + 1);
	for (const char *m = body; (m = find_in(m, q)) != NULL; m++) {
		memset(mask + (m - body), 1, ql);
	}
	(void)fprintf(out, "%.*s", n, t);
	for (size_t i = 0; i < len;) {
		size_t l = 1;

		while (i + l < len &&
		       ((unsigned char)body[i + l] & (unsigned)UTF8_TOP) ==
			       (unsigned)UTF8_ON) {
			l++;
		}
		if (mask[i]) {
			(void)fprintf(out, "%.*s", (int)l, body + i);
		} else {
			(void)fputc(' ', out);
		}
		i += l;
	}
	(void)fputc('\n', out);
	free(mask);
}

// The texts of the part or the net found on the page shown, lit where
// they hold what is typed, into find_file.
static void search_light(struct vg *vg)
{
	const struct vg_search *s = vg->search;
	FILE *out = NULL;
	long pg = vg->viewer->page ? vg->viewer->page(vg, -1) : -1;
	int m = vg->found >= 0 ? vg->match[vg->found] : 0;

	vg_free(vg, &vg->find_file);
	if (vg->found < 0) {
		return;
	}
	out = tmpfile();
	if (!out) {
		return;
	}
	// An error of a write shows as the file is read back.
	for (size_t i = 0; i < s->ntext; i++) {
		if ((m >= 0 ? s->of[i] == m : s->net_of[i] == -1 - m) &&
		    (pg < 0 || s->page[i] == pg)) {
			lit_text(out, vg, s->text[i]);
		}
	}
	if (stream_rewind(out)) {
		vg_load_stream(vg, &vg->find_file, out, -1);
	}
	(void)fclose(out);
}

struct vg_place vg_here(struct vg *vg)
{
	struct vg_place p = { vg->viewer->page ? vg->viewer->page(vg, -1) : -1,
			      vg->x, vg->y, vg->zoom };

	return p;
}

void vg_jumped(struct vg *vg, struct vg_place from)
{
	struct vg_place now = vg_here(vg);

	if (from.page == now.page && from.x == now.x && from.y == now.y &&
	    from.zoom == now.zoom) {
		return;
	}
	if (vg->nback == VG_BACK) {
		memmove(vg->back, vg->back + 1,
			(VG_BACK - 1) * sizeof *vg->back);
		vg->nback--;
	}
	vg->back[vg->nback++] = from;
}

// Alt+BackSpace: back to the place before the last jump, its page and
// its view.
static void go_back(struct vg *vg)
{
	struct vg_place p;

	if (!vg->nback) {
		return;
	}
	p = vg->back[--vg->nback];
	if (vg->viewer->page && p.page >= 0) {
		(void)vg->viewer->page(vg, p.page);
	}
	vg->x = p.x;
	vg->y = p.y;
	vg->zoom = p.zoom;
	vg->fresh = 0;
}

// The view to the parts selected: their page (the viewer's seek), and
// their box centered, at the zoom as it is.
static void jump(struct vg *vg)
{
	double b[4];

	if (vg->viewer->seek) {
		vg->viewer->seek(vg);
	}
	chosen_box(vg, b);
	if (b[2] >= b[0]) {
		vg->x = (b[0] + b[2]) / 2;
		vg->y = (b[1] + b[3]) / 2;
		vg->fresh = 0;
	}
}

// The name of the net of the one item the viewer has selected, NULL for
// none.
static const char *own_net(struct vg *vg)
{
	return vg_alone(vg) && vg->viewer->net_of ? vg->viewer->net_of(vg) :
						    NULL;
}

// Match k of the search found, selected as a click or net NAME selects
// it, printed (unless it is already the selection alone), and
// centered.  The viewer's items selected before the search are kept
// aside, the first time, for Esc.
static void pick_match(struct vg *vg, long k)
{
	int m = vg->match[k];
	const char *was = own_net(vg);
	const char *name = m < 0 ? vg_net_name(vg, -1 - m) : NULL;
	int same = m >= 0 ? vg->nsel == 1 && vg->sel == m && !vg->nitem :
			    was && !strcmp(was, name);

	vg->found = k;
	if (vg->searching && !vg->was_items) {
		vg->was_item = vg->item;
		vg->nwas_item = vg->nitem;
		vg->item = NULL;
		vg->nitem = 0;
		vg->was_items = 1;
	}
	vg_select(vg, m >= 0 ? m : -1);
	if (name && vg->viewer->net) {
		vg->viewer->net(vg, name);
	}
	if (!same && name) {
		vg_report_net(vg, name);
	} else if (!same) {
		report(vg);
	}
	jump(vg);
}

// What is typed changed: its best match picked (pick_match), its text
// lit; none picked if none matches.
static void search_update(struct vg *vg)
{
	search_match(vg);
	vg->found = -1;
	*vg->said = 0;
	if (!vg->nmatch) {
		(void)snprintf(vg->said, sizeof vg->said, "no part matches %s",
			       vg->find);
	}
	if (vg->nmatch) {
		pick_match(vg, 0);
	}
	search_light(vg);
}

// The viewer's items kept aside by a search (pick_match) freed.
static void was_free(struct vg *vg)
{
	for (size_t i = 0; i < vg->nwas_item; i++) {
		item_free(vg, &vg->was_item[i]);
	}
	free(vg->was_item);
	vg->was_item = NULL;
	vg->nwas_item = 0;
	vg->was_items = 0;
}

// /: a search begins, the selection and the view kept for Esc.
static void search_start(struct vg *vg)
{
	was_free(vg);
	vg->before = xrealloc(vg->before, vg->nchosen + 1);
	if (vg->nchosen) {
		memcpy(vg->before, vg->chosen, vg->nchosen);
	}
	vg->nbefore = vg->nchosen;
	vg->was[0] = vg->x;
	vg->was[1] = vg->y;
	vg->was[2] = vg->zoom;
	vg->was_page = vg->viewer->page ? vg->viewer->page(vg, -1) : 0;
	vg->searching = 1;
	*vg->find = 0;
	*vg->said = 0;
	vg->nmatch = 0;
	vg->found = -1;
	search_index(vg);
}

// Esc: the search cancelled, the selection and the view as before it,
// the selection printed again so the other viewer follows back.
static void search_cancel(struct vg *vg)
{
	vg->searching = 0;
	*vg->said = 0;
	vg_free(vg, &vg->find_file);
	if (vg->was_items) {
		vg_select(vg, -1);
		vg->item = vg->was_item;
		vg->nitem = vg->nwas_item;
		vg->was_item = NULL;
		vg->nwas_item = 0;
		vg->was_items = 0;
	}
	if (vg->chosen) {
		memset(vg->chosen, 0, vg->nchosen);
	}
	vg->nsel = 0;
	vg->sel = -1;
	for (size_t i = 0; i < vg->nbefore; i++) {
		if (vg->before[i]) {
			choose(vg, (int)i, 1);
		}
	}
	if (vg->viewer->page) {
		(void)vg->viewer->page(vg, vg->was_page);
	}
	vg->x = vg->was[0];
	vg->y = vg->was[1];
	vg->zoom = vg->was[2];
	report(vg);
}

// A key while a search is typed: a character added, BackSpace one
// taken off, Enter the part found kept, Esc the search cancelled.
static void search_key(struct vg *vg, KeySym k)
{
	size_t n = strlen(vg->find);

	if (k == XK_Escape) {
		search_cancel(vg);
	} else if (k == XK_Return || k == XK_KP_Enter) {
		struct vg_place from = { vg->was_page, vg->was[0], vg->was[1],
					 vg->was[2] };

		vg->searching = 0;
		vg_free(vg, &vg->find_file);
		was_free(vg);
		vg_jumped(vg, from);
		if (!vg->nmatch && n) { // Said till the next key or click.
			(void)snprintf(vg->said, sizeof vg->said,
				       "no part matches %s", vg->find);
		}
	} else if (k == XK_BackSpace && n) {
		vg->find[n - 1] = 0;
		search_update(vg);
	} else if (k >= XK_space && k <= XK_asciitilde &&
		   n + 1 < sizeof vg->find) {
		vg->find[n] = (char)k;
		vg->find[n + 1] = 0;
		search_update(vg);
	}
}

// n (on) and N (back): the next or the previous match of the last
// search, round, picked (pick_match).
static void search_again(struct vg *vg, int on)
{
	long n = (long)vg->nmatch;
	struct vg_place from = vg_here(vg);

	if (!n) {
		if (*vg->find) {
			(void)snprintf(vg->said, sizeof vg->said,
				       "no part matches %s", vg->find);
		}
		return;
	}
	if (vg->found < 0) {
		pick_match(vg, 0);
	} else {
		pick_match(vg, (vg->found + (on ? 1 : n - 1)) % n);
	}
	vg_jumped(vg, from);
}

// c (in 1) and C (in 0): turns to where the parts selected are, or with
// none the viewer's own selection, a net (the viewer's seek), and
// centers the box of them (chosen_box); if it is centered already, or
// nothing is selected, zooms in two times (out for C) about the middle
// of the window.
static void center(struct vg *vg, int in)
{
	double b[4];

	if (vg->viewer->seek) {
		vg->viewer->seek(vg);
	}
	chosen_box(vg, b);
	if (b[2] >= b[0] &&
	    !centered(vg, (b[0] + b[2]) / 2, (b[1] + b[3]) / 2)) {
		vg->x = (b[0] + b[2]) / 2;
		vg->y = (b[1] + b[3]) / 2;
	} else {
		vg->zoom *= in ? CENTER_ZOOM : 1 / CENTER_ZOOM;
	}
	vg->fresh = 0;
}

// Reads the files anew (F5, reload); once one that could not be read
// is read, says so.  While a note's box is open, held till it closes
// (vg_loop).
static void reload(struct vg *vg)
{
	if (vg->noting) {
		vg->reload_held = 1;
		return;
	}
	vg->reload_held = 0;
	int was = *vg->trouble != 0;

	carry_end(vg);
	moves_clear(vg);
	vg_select(vg, -1);
	vg->viewer->reload(vg);
	notes_replay(vg, 1);
	if (was && !*vg->trouble) {
		(void)fprintf(stderr, "%s: read\n", vg->trouble_path);
	}
	if (vg->waiting && !*vg->trouble) {
		vg->waiting = 0;
		if (vg->fresh) { // The first drawing, unless the viewer set it.
			fit(vg);
		}
	}
}

// While files failed to read, looks at them each WATCH_MS; once they
// have changed since and are the same two looks running (a write
// done), reads them anew.
static void watch(struct vg *vg)
{
	struct timespec t;
	long long now = 0;
	unsigned long long h = 0;

	if (!*vg->trouble || !vg->viewer->reload ||
	    clock_gettime(CLOCK_MONOTONIC, &t) != 0) {
		return;
	}
	now = ((long long)t.tv_sec * 1000) + (t.tv_nsec / 1000000);
	if (now - vg->watched < WATCH_MS) {
		return;
	}
	vg->watched = now;
	h = files_state(vg);
	if (h != vg->stale && h == vg->seen) {
		// Failing again, it takes the files' state as stale.
		reload(vg);
		vg->redraw = 1;
		vg->scene_ok = 0;
		return;
	}
	vg->seen = h;
}

// The index of the part of the name s that a file read names; -1 for
// none, which selects nothing.
static int known_part(const struct vg *vg, const char *s)
{
	for (size_t i = 0; i < vg->nparts; i++) {
		if (!strcmp(vg->parts[i], s)) {
			return (int)i;
		}
	}
	return -1;
}

// A command of stdin: of the other viewer, or of a script.  What it
// selects is not printed, so two viewers do not echo each other.
// select and net NAME clear the selection first; add NAME and add net
// NAME add to it.
static void command(struct vg *vg, const char *s)
{
	if (!strcmp(s, "select")) {
		vg_select(vg, -1);
	} else if (!strncmp(s, "select ", strlen("select "))) {
		vg_select(vg, known_part(vg, s + strlen("select ")));
	} else if (!strncmp(s, "net ", strlen("net "))) {
		struct vg_place from = vg_here(vg);

		vg_select(vg, -1);
		if (vg->viewer->net) {
			vg->viewer->net(vg, s + strlen("net "));
		}
		vg_jumped(vg, from);
	} else if (!strncmp(s, "add net ", strlen("add net "))) {
		if (vg->viewer->net) {
			vg->viewer->net(vg, s + strlen("add net "));
		}
	} else if (!strncmp(s, "add ", strlen("add ")) &&
		   strncmp(s, "add via ", strlen("add via ")) != 0) {
		choose(vg, known_part(vg, s + strlen("add ")), 1);
	} else if (!strcmp(s, "center")) {
		center(vg, 1);
	} else if (!strncmp(s, "shot ", strlen("shot "))) {
		// Drawn now, as all before it has left it; a path too long
		// for the shot is none.
		int n = snprintf(vg->shot, sizeof vg->shot, "%s",
				 s + strlen("shot "));

		if (n < 0 || (size_t)n >= sizeof vg->shot) {
			(void)fprintf(stderr, "%s: too long a path\n",
				      s + strlen("shot "));
			*vg->shot = 0;
		}
		frame(vg);
	} else if (!strcmp(s, "fit")) {
		fit(vg);
	} else if (!strcmp(s, "fit sheet")) {
		fit_to(vg, vg->has_sheet ? vg->sheet_box : vg->fit_box);
	} else if (!strcmp(s, "reload") && vg->viewer->reload) {
		reload(vg);
	} else if (vg->viewer->command) {
		vg->viewer->command(vg, s);
	}
}

// The key of a key press as typed, Shift and all; a digit of the keypad
// as a digit, Num Lock or not.
static KeySym key_of(XEvent *e)
{
	KeySym k = 0;
	KeySym kp = 0;
	char ch = 0;

	(void)XLookupString(&e->xkey, &ch, 1, &k, NULL);
	kp = XLookupKeysym(&e->xkey, 1);
	return kp >= XK_KP_1 && kp <= XK_KP_9 ? kp - XK_KP_1 + XK_1 : k;
}

// A drag goes on to the pointer of e: the left button's box grows, the
// ruler stretches; another button pans the view, the pointer going
// round its monitor.
static void drag_to(struct vg *vg, const XMotionEvent *e)
{
	int pan = vg->down != BUTTON_SELECT && !measuring(vg);

	vg->moved = vg->moved || e->x != vg->lx || e->y != vg->ly;
	if (pan) {
		drag(vg, e->x - vg->lx, e->y - vg->ly);
	}
	vg->lx = e->x;
	vg->ly = e->y;
	if (pan) {
		wrap(vg, e, vg->mon, &vg->lx, &vg->ly);
	}
}

// A press of a button but the wheel: a drag begins, Shift adding.
static void press(struct vg *vg, const XButtonEvent *e)
{
	vg->down = (int)e->button;
	vg->moved = 0;
	vg->lx = vg->ax = e->x;
	vg->ly = vg->ay = e->y;
	vg->add = (e->state & (unsigned)ShiftMask) != 0;
	vg->flip_sel = (e->state & (unsigned)ControlMask) != 0;
	monitor(vg, e->x_root, e->y_root, vg->mon);
}

// A mouse event: the wheel, a drag (of the left button a box, of the
// middle the ruler if the viewer's, of the others the view), a click,
// or a move; returns 0 for another event.
// asked is whether a frame is asked by an earlier event of the batch.
static int mouse(struct vg *vg, XEvent *e, int asked)
{
	unsigned b = e->xbutton.button;

	if (vg->noting && note_mouse(vg, e)) {
		vg->redraw = 1;
	} else if (e->type == ButtonPress &&
		   (b == BUTTON_WHEEL_UP || b == BUTTON_WHEEL_DOWN)) {
		wheel(vg, from_middle(vg, e->xbutton.x, e->xbutton.y),
		      b == BUTTON_WHEEL_UP ? 1 : -1);
	} else if (e->type == ButtonPress && !vg->down &&
		   b <= BUTTON_PAN_LAST) {
		press(vg, &e->xbutton);
	} else if (e->type == MotionNotify && vg->down) {
		drag_to(vg, &e->xmotion);
	} else if (e->type == ButtonRelease && vg->down == (int)b) {
		if (measuring(vg)) {
			print_ruler(vg, e->xbutton.x, e->xbutton.y);
		}
		vg->down = 0;
		if (b == BUTTON_SELECT && !vg->moved) {
			click(vg, e->xbutton.x, e->xbutton.y);
		} else if (b == BUTTON_SELECT) {
			select_box(vg, e->xbutton.x, e->xbutton.y);
		}
	} else if (e->type == MotionNotify || e->type == LeaveNotify) {
		int left = e->type == LeaveNotify;

		vg->redraw = (vg->viewer->move &&
			      vg->viewer->move(vg, left ? -1 : e->xmotion.x,
					       left ? -1 : e->xmotion.y)) ||
			     asked;
		// A note's marker the pointer comes to or leaves.
		vg->ptr_x = left ? -1 : e->xmotion.x;
		vg->ptr_y = left ? -1 : e->xmotion.y;
		if (!vg->noting &&
		    note_at(vg, vg->ptr_x, vg->ptr_y) != vg->note_hover) {
			vg->redraw = 1;
		}
	} else {
		return 0;
	}
	return 1;
}

// A key of the viewer round the drawing, or else the viewer's own; of
// a search while one is typed.
static void common_key(struct vg *vg, KeySym k)
{
	if (vg->searching) {
		search_key(vg, k);
		return;
	}
	if (vg->noting) {
		return; // The box's keys are its own (event).
	}
	if (k == XK_q) {
		(void)fprintf(stderr, "%s: quit (q)\n", who);
		exit(0);
	} else if (k == XK_F5 && vg->viewer->reload) {
		// Told before the reading, which takes a while.
		vg->loading = 1;
		frame(vg);
		vg->loading = 0;
		reload(vg);
	} else if (k == XK_Escape) {
		vg_select(vg, -1);
		vg->help = 0;
		if (vg->viewer->key) {
			vg->viewer->key(vg, k);
		}
	} else if (k == XK_space) {
		fit(vg);
	} else if (k == XK_slash) {
		search_start(vg);
	} else if (k == XK_n || k == XK_N) {
		search_again(vg, k == XK_n);
	} else if (k == XK_F) {
		fit_selection(vg);
	} else if (k == XK_c || k == XK_C) {
		center(vg, k == XK_c);
	} else if (k == XK_question) {
		vg->help = !vg->help;
	} else if (k && vg->viewer->key) {
		vg->viewer->key(vg, k);
	}
}

// The pixel of the window nearest the pointer at key press e.
static void key_at(const struct vg *vg, const XEvent *e, int *x, int *y)
{
	*x = e->xkey.x < 0 ? 0 : e->xkey.x >= vg->w ? vg->w - 1 : e->xkey.x;
	*y = e->xkey.y < 0 ? 0 : e->xkey.y >= vg->h ? vg->h - 1 : e->xkey.y;
}

static void event(struct vg *vg, XEvent *e)
{
	KeySym k = e->type == KeyPress ? key_of(e) : 0;
	int asked =
		vg->redraw; // A frame asked by an earlier event of the batch.

	// What a search that found nothing said lasts till the next key
	// or click.
	if (e->type == KeyPress || e->type == ButtonPress) {
		*vg->said = 0;
	}

	if (e->type == KeyPress || e->type == ButtonPress ||
	    e->type == ButtonRelease) {
		vg->xtime = e->type == KeyPress ? e->xkey.time :
						  e->xbutton.time;
	}
	vg->redraw = 1;
	// But the motion of a drag, any event may change the drawing.
	if (e->type != MotionNotify || !vg->down) {
		vg->scene_ok = 0;
	}
	if (e->type == ClientMessage &&
	    (Atom)e->xclient.data.l[0] == wm_delete) {
		(void)fprintf(stderr, "%s: window closed\n", who);
		exit(0);
	}
	if (vg->ncarry && carry_event(vg, e, k)) {
		return;
	}
	if (e->type == SelectionRequest) {
		clip_request(vg, &e->xselectionrequest);
	} else if (e->type == SelectionClear) {
		clip_clear(vg, e->xselectionclear.selection);
	} else if (e->type == SelectionNotify) {
		clip_came(vg, &e->xselection);
	} else if (e->type == KeyPress && vg->noting && !vg->searching) {
		note_key(vg, k, e->xkey.state);
	} else if (e->type == ConfigureNotify) {
		vg->w = e->xconfigure.width;
		vg->h = e->xconfigure.height;
		if (vg->fresh) {
			fit(vg);
		}
	} else if (k == XK_BackSpace && !vg->searching &&
		   (e->xkey.state & (unsigned)Mod1Mask)) {
		go_back(vg);
	} else if (k == XK_o && !vg->searching && !vg->noting &&
		   *vg->note_path) {
		// A note's box at the pointer, in the window.
		vg->note_want = 1;
		key_at(vg, e, &vg->want_x, &vg->want_y);
	} else if (k == XK_m && !vg->searching && !vg->noting && !vg->down &&
		   vg->viewer->move_unit > 0) {
		key_at(vg, e, &vg->ptr_x, &vg->ptr_y);
		carry_start(vg);
	} else if (k == XK_space && vg->has_sheet && !vg->searching &&
		   (e->xkey.state & (unsigned)ShiftMask)) {
		fit_to(vg, vg->sheet_box);
	} else if (!mouse(vg, e, asked)) {
		common_key(vg, k);
	}
}

// What the file of the selection says, the time aside: the place
// shown (where), then the selection as told, or "none".
static char *sel_text(struct vg *vg)
{
	char where[VG_FIND_LEN] = "";
	size_t nw = 0;
	const char *t = vg->told && *vg->told ? vg->told : "none\n";
	char *s = NULL;

	if (vg->viewer->where) {
		vg->viewer->where(vg, where, sizeof where - 1);
		nw = strlen(where);
		where[nw++] = '\n';
		where[nw] = 0;
	}
	s = xrealloc(NULL, nw + strlen(t) + 1);
	memcpy(s, where, nw);
	memcpy(s + nw, t, strlen(t) + 1);
	return s;
}

// Writes text, after a line of the time, to the file of the selection:
// to a file beside it, then renamed to it, so a reader sees one or the
// other whole.  Whether it was written.
static int sel_write(const struct vg *vg, const char *text)
{
	enum { STAMP = 32, MODE = 0644 };
	char tmp[VG_SHOT_LEN + 8];
	char stamp[STAMP];
	time_t now = time(NULL);
	struct tm tm;
	FILE *f = NULL;
	int fd = -1;
	int bad = 0;

	(void)snprintf(tmp, sizeof tmp, "%s.XXXXXX", vg->sel_path);
	fd = mkstemp(tmp);
	if (fd < 0) {
		return 0;
	}
	f = fdopen(fd, "w");
	if (!f) {
		int e = errno;

		(void)close(fd);
		(void)unlink(tmp);
		errno = e;
		return 0;
	}
	if (!gmtime_r(&now, &tm) ||
	    !strftime(stamp, sizeof stamp, "%Y-%m-%dT%H:%M:%SZ", &tm)) {
		(void)strcpy(stamp, "?");
	}
	bad = fchmod(fd, MODE) != 0;
	bad |= fprintf(f, "time %s\n%s", stamp, text) < 0;
	bad |= fclose(f) != 0;
	if (bad || rename(tmp, vg->sel_path) != 0) {
		int e = errno;

		(void)unlink(tmp);
		errno = e;
		return 0;
	}
	return 1;
}

// The selection the file tells of, as a text: the parts selected, by
// index, then the viewer's items, by kind, numbers and name.
static char *sel_key(struct vg *vg)
{
	enum { NUMS = 3 * ((3 * sizeof(long)) + 2) }; // Room for three.
	size_t n = (vg->nsel * ((3 * sizeof(size_t)) + 1)) + 2;
	char *k = NULL;
	size_t at = 0;

	for (size_t i = 0; i < vg->nitem; i++) {
		n += NUMS + strlen(vg->item[i].name) + 1;
	}
	k = xrealloc(NULL, n);
	*k = 0;
	for (size_t i = 0; i < vg->nchosen; i++) {
		if (vg->chosen[i]) {
			at += (size_t)snprintf(k + at, n - at, "%zu ", i);
		}
	}
	at += (size_t)snprintf(k + at, n - at, "\n");
	for (size_t i = 0; i < vg->nitem; i++) {
		const struct vg_item *it = &vg->item[i];

		at += (size_t)snprintf(k + at, n - at, "%d %ld %ld %s\n",
				       it->kind, it->a, it->b, it->name);
	}
	return k;
}

// After the events and the commands of a pass of the loop: what they
// said of the selection, or with nothing said but the selection
// changed (a command, Esc, a click on nothing), the selection said
// anew quietly (for a note too); the file, if any, written if it says
// other than it did.
static void sel_keep(struct vg *vg)
{
	char *key = NULL;
	char *text = NULL;

	key = sel_key(vg);
	if (!vg->nsaying && (!vg->told_key || strcmp(key, vg->told_key))) {
		vg->quiet = 1;
		report(vg);
		vg->quiet = 0;
	}
	if (vg->nsaying || !vg->told_key || strcmp(key, vg->told_key)) {
		free(vg->told);
		vg->told = xrealloc(NULL, vg->nsaying + 1);
		if (vg->nsaying) {
			memcpy(vg->told, vg->saying, vg->nsaying);
		}
		vg->told[vg->nsaying] = 0;
		vg->nsaying = 0;
		free(vg->told_key);
		vg->told_key = key;
	} else {
		free(key);
	}
	if (!*vg->sel_path) {
		return;
	}
	text = sel_text(vg);
	if (vg->kept && !strcmp(text, vg->kept)) {
		free(text);
		return;
	}
	if (!sel_write(vg, text) && !vg->sel_warned) {
		(void)fprintf(stderr,
			      "%s: cannot write %s (%s); the selection is "
			      "not kept\n",
			      who, vg->sel_path, strerror(errno));
		vg->sel_warned = 1;
	}
	free(vg->kept);
	vg->kept = text;
}

void vg_loop(struct vg *vg, const double box[4])
{
	char buf[COMMANDS_LEN];
	size_t have = 0;
	int in = 0;
	int out_gone = 0;
	int moving = 0;
	int unfit = 0;

	memcpy(vg->fit_box, box, sizeof vg->fit_box);
	if (vg->fresh) { // Unless the viewer set the view.
		fit(vg);
	}
	XMapWindow(vg->dpy, vg->win);
	if (setvbuf(stdout, NULL, _IOLBF, 0) != 0) {
		(void)fprintf(stderr, "%s: stdout not line by line\n",
			      vg->viewer->name);
	}
	for (;;) {
		struct pollfd fd[2] = { { ConnectionNumber(vg->dpy), POLLIN,
					  0 },
					{ in, POLLIN, 0 } };
		ssize_t r = 0;
		char *nl = NULL;

		while (XPending(vg->dpy)) {
			XEvent e;

			XNextEvent(vg->dpy, &e);
			event(vg, &e);
		}
		sel_keep(vg);
		if (vg->reload_held && !vg->noting) {
			reload(vg);
			vg->scene_ok = 0;
			vg->redraw = 1;
		}
		if (vg->note_want) {
			note_open(vg);
			vg->redraw = 1;
		}
		if (vg->redraw) {
			vg->redraw = 0;
			frame(vg);
			continue;
		}
		if (!out_gone && ferror(stdout)) {
			(void)fprintf(stderr,
				      "%s: stdout failed; nothing more to it\n",
				      who);
			out_gone = 1;
		}
		moving = picture_moved(vg);
		// The picture's buffers are made for the window once it has
		// been still a moment, not at the first drag, which would wait
		// for them.
		unfit = !vg->down && !picture_fits(vg);
		r = poll(fd, 2,
			 vg->info_lit >= 0		? INFO_LIT_MS / 4 :
			 moving || unfit		? PAUSE_MS :
			 *vg->trouble || *vg->note_path ? WATCH_MS :
							  -1);
		if (r < 0 && errno == EINTR) {
			continue;
		}
		if (r < 0) {
			(void)fprintf(stderr, "%s: poll: %s\n", who,
				      strerror(errno));
			exit(2);
		}
		watch(vg);
		notes_watch(vg);
		// A line of the part's box lit long enough.
		if (vg->info_lit >= 0 && now_ms() >= vg->info_until) {
			vg->info_lit = -1;
			vg->redraw = 1;
		}
		if (!r) {
			if (unfit) {
				(void)picture_ready(vg);
			}
			if (moving) {
				// A drag paused: the drawing anew.
				vg->scene_ok = 0;
				vg->redraw = 1;
			}
			continue;
		}
		// The input of the window first: a command (a picture) sees
		// all that came before it.
		if (((unsigned)fd[0].revents & (unsigned)POLLIN) ||
		    !((unsigned)fd[1].revents &
		      ((unsigned)POLLIN | (unsigned)POLLHUP))) {
			continue;
		}
		// The commands: whole lines, read as they come.
		r = read(in, buf + have, sizeof buf - 1 - have);
		if (r < 0 && errno == EINTR) {
			continue;
		}
		if (r <= 0) {
			in = -1;
			continue;
		}
		have += (size_t)r;
		buf[have] = 0;
		while ((nl = strchr(buf, '\n')) != NULL) {
			*nl = 0;
			command(vg, buf);
			vg->redraw = 1;
			vg->scene_ok = 0;
			have -= (size_t)(nl + 1 - buf);
			memmove(buf, nl + 1, have + 1);
		}
		have = have == sizeof buf - 1 ? 0 : have; // Too long a line.
	}
}

void vg_view_path(struct vg *vg)
{
	const char *n = vg->note_path;
	size_t len = strlen(n);
	size_t ext = strlen(".notes");

	if (len >= ext && !strcmp(n + len - ext, ".notes")) {
		len -= ext;
	}
	if (!*n || len + sizeof ".view" > sizeof vg->view_path) {
		*vg->view_path = 0;
		return;
	}
	(void)snprintf(vg->view_path, sizeof vg->view_path, "%.*s.view",
		       (int)len, n);
}

void vg_view_write(struct vg *vg, char *t)
{
	enum { MODE = 0644 };
	char tmp[VG_SHOT_LEN + 8];
	FILE *f = NULL;
	int fd = -1;
	int bad = 0;

	if (!*vg->view_path || (vg->view_kept && !strcmp(t, vg->view_kept))) {
		free(t);
		return;
	}
	(void)snprintf(tmp, sizeof tmp, "%s.XXXXXX", vg->view_path);
	fd = mkstemp(tmp);
	f = fd < 0 ? NULL : fdopen(fd, "w");
	bad = !f || fchmod(fd, MODE) != 0;
	bad |= f && fputs(t, f) < 0;
	bad |= f && fclose(f) != 0;
	if (fd >= 0 && !f) {
		(void)close(fd);
	}
	if (bad || rename(tmp, vg->view_path) != 0) {
		int e = errno;

		if (fd >= 0) {
			(void)unlink(tmp);
		}
		if (!vg->view_warned) {
			(void)fprintf(stderr,
				      "%s: cannot write %s (%s); the view "
				      "is not kept\n",
				      vg->viewer->name, vg->view_path,
				      strerror(e));
		}
		vg->view_warned = 1;
		free(t);
		return;
	}
	free(vg->view_kept);
	vg->view_kept = t;
}
