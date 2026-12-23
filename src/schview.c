// SPDX-License-Identifier: GPL-3.0-only
// schview.c -- Show a schematic sheet in a window
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: schview [-s FILE] [-n FILE] [-p BOARD.pcb] SHEET.vec
//
// Shows the pages of a schematic as vec(5), from schdraw, one at a time
// (each starts at its page record; PgDn and PgUp turn them, g and a page
// number and Enter goes to it, a click on a sheet port's circle or name
// goes to the first other page it lists, on a number of its list to
// that page), in an X11 window by OpenGL,
// on black, its text and its frame khaki, the rest a whiter gray,
// its lines and characters fitted to the pixels (vecgl.h).  It opens fitted to the sheet, as Space
// fits it; the wheel zooms round the pointer, the right button drags
// the view, the left button a box that selects, the middle button a
// ruler (vecgl.h): dx, dy, length in points, mm and inches and angle,
// shown while it is held and printed when let go.  A
// click within 3 pixels of the box of an element of a part
// (its symbol's body, a text of it) selects the part, of the smallest
// such element, and prints "select NAME" on stdout; a click on none
// clears the selection here alone, and prints nothing.  A click on a
// wire, a dot, a pin's end or a name of a net out of any part, or on a
// global's symbol or name, selects the net, drawn light cyan with its flags, its name in
// the upper right corner, after its class and a colon if it has one
// (power:outputs.ch1.gain.vp), and prints "net NAME" on stdout, then
// "pins PIN..." of its wires (vec(5) wire records), and the nearest
// wire of the net, yellow, by its statement, ends and path: "wire
// FILE:LINE TEXT", "ends END END" and "path X Y ..."; and the straight
// segment of that path nearest the click, amber: "segment K X0
// Y0 X1 Y1", K counted from 1.  A click on a
// text of a source bracket (vec(5): a text statement, a field
// of the title block) out of parts and nets selects it alone, yellow,
// and prints "text FILE:LINE TEXT"; on a label of a part (vec(5) label
// record) before the part, the label alone, yellow, printing "select
// NAME" and "label ref|val FILE:LINE NAME REF".  A click with Ctrl or
// Shift takes what a click there selects (a part, a net, a text, a
// label) in or out of the
// selection, the rest kept, and a box takes the parts it holds, or with
// none the nets of the wires and flags it holds, or with none the texts; a
// selection of more than one prints
// "select", "add NAME" of each part, then the lines of each net and
// text, a net's "net NAME" as "add net NAME" (vecgl.h).  A note is a khaki box with an N, a layout note one with an L; the pointer
// over it opens it: its text shows, wrapped, at the upper left, and its
// badge and its group's parts are lit magenta, the parts outside it its
// notes speak of (about) orange.  The texts over the
// drawing and the help are in the stroke font, at one size whatever
// the zoom.  The selected part is drawn in light cyan, and its page
// shows when it is newly selected; c turns to its page and centers it
// (centered, or none selected: zooms in two times), C as c but zooms
// out, F5 reads the file again (Loading... in the upper right
// meanwhile), i turns a light view on and off (dark on white, as on
// paper: color), ? shows or hides a help of the keys, and q quits.  The
// window's title is the path of the file as given.  Commands come on stdin, one a line:
// "select NAME", "select", "net NAME" (the net selected, on the page
// shown if it has it, else on the first that has it), "add NAME", "add
// net NAME" (added to the selection), "center" (c),
// "shot FILE" (the next frame as a picture), and "page next", "page
// prev" and "page N".  So two
// viewers cross-probe through two FIFOs, each one's stdout the other's
// stdin.  The selection is kept in SHEET.vec.sel, or FILE (- none), as
// vecgl.h says: "page N" of the page shown, then its lines.  The notes
// (o) are kept in SHEET.vec.notes, or -n FILE (- none), at a point of
// a page ("page N"); the pointer over one's marker lights the parts,
// nets and texts it was made on magenta.  With -p, the parts no part statement of
// the board places (board no aside) are drawn azure while u marks what
// is untested, over its amber.  What u leaves is kept beside the notes,
// .notes made .view, written as it changes and read at the start.

#include "schsrc.h"
#include "stroke.h"
#include "util.h"
#include "vecgl.h"
#include <GL/gl.h>
#include <X11/X.h>
#include <X11/keysym.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	DECIMAL = 10, // The base of decimal numbers.
	SPAN_LEN = 64, // Room for the text of a span, the name of a flag's
	FLAG_NET_LEN = 128, // net, a note's group and a flag's kind.
	GROUP_LEN = 512,
	KIND_LEN = 16,
	SPANS = 32, // The spans of a flag, the most.
	LINE_LEN = 4096, // Room for a line of a page.
	SRC_LEN = 512, // Room for FILE:LINE of a source bracket.
	RECORD_NUMS = 8, // Room for the numbers of a record,
	WIRE_FIELDS = 5, // and those of a wire read: its width, two points.
	WRAP = 60, // A note's text wraps at a space at about WRAP
	WRAP_LEAST = 20, // characters, no fewer than WRAP_LEAST.
	NOTE_LINES = 16, // The lines of a note's text shown, the most, and
	NOTE_LINE_LEN = (4 * WRAP) + 1, // room for one (4 bytes a character).
	NOTE_SLACK =
		24, // A line of a note is narrower than the window by this.
	PAD_X = 8, // The margin of text in a box, left of it,
	PAD_Y = 6, // and above its capitals.
	GO_LEN = 64, // Room for the page number typed,
	STAMP_LEN = 64 // and for the stamp of faults.
};
#define LEAD (VG_CAP * 5 / 3) // The lines of text a capital and 2/3 apart.
#define FAR 1e300 // Past any box.
#define PI 3.14159265358979323846
// The box of a span's text, below and above its baseline, as a share of
// its size.
#define BELOW 0.25
#define ABOVE 0.75
#define PIN_TOL 1e-3 // A wire's end this near a pin's meets it.
#define TYPING_GRAY 0.8 // The page number typed.
#define MARK_GRAY 0.5 // A mark over the drawing (gray, vec(5)).
#define FIT_LEAST 36.0 // The least margin of F, in points (half an inch).

// Khaki (#BBBB99) for the text, the frame and the notes; magenta
// (#FF80FF) for the note open and its group; orange (#FFB060) for the
// parts outside the group its notes speak of.
static const double khaki[3] = { 0xbb / 255.0, 0xbb / 255.0, 0x99 / 255.0 };
static const double magenta[3] = { 1, 0x80 / 255.0, 1 };
static const double orange[3] = { 1, 0xb0 / 255.0, 0x60 / 255.0 };
// Yellow (#FFE040) for the wire clicked, over its net's light cyan, and
// amber (#FFB000) for the segment of it clicked.
static const double yellow[3] = { 1, 0xe0 / 255.0, 0x40 / 255.0 };
static const double amber[3] = { 1, 0xb0 / 255.0, 0 };
// In a light view: the text and the frame black as the rest, the notes
// a dark khaki (#77775A), the note open purple (#B000B0), the parts it
// speaks of dark orange (#D06000), the wire clicked red (#E00000), its
// segment clicked dark red (#900000), over its net's blue (#0050E0).
static const double dark_khaki[3] = { 0x77 / 255.0, 0x77 / 255.0,
				      0x5a / 255.0 };
static const double purple[3] = { 0xb0 / 255.0, 0, 0xb0 / 255.0 };
static const double dark_orange[3] = { 0xd0 / 255.0, 0x60 / 255.0, 0 };
static const double red[3] = { 0xe0 / 255.0, 0, 0 };
static const double dark_red[3] = { 0x90 / 255.0, 0, 0 };
// A warning ring amber, dark amber (#A06000) in a light view.
static const double dark_amber[3] = { 0xa0 / 255.0, 0x60 / 255.0, 0 };
static const double blue[3] = { 0, 0x50 / 255.0, 0xe0 / 255.0 };
// A part the board does not place azure (#40A0FF), teal (#00808C) in a
// light view.
static const double azure[3] = { 0x40 / 255.0, 0xa0 / 255.0, 1 };
static const double teal[3] = { 0, 0x80 / 255.0, 0x8c / 255.0 };

static const char *const help[] = {
	"right drag      move",
	"middle drag     measure: dx, dy, r, theta in pt; print them",
	"wheel           zoom",
	"click           select a part, print its name; on none, clear",
	"left drag right select the parts wholly inside (labels aside), else nets",
	"left drag left  select the parts it touches (labels aside), else nets",
	"Shift click     add what a click selects, or take it out",
	"Shift drag      add the parts of the box",
	"click a field   of the part's box: copy its value (clipboard)",
	"click a wire    select it and its net, print them (a name, pin, flag too)",
	"click a text    select a text or title field, print its line",
	"space           fit all",
	"PgDn PgUp       next, previous page",
	"g N Enter       go to page N",
	"click a port    its next page; a number of its list, that page",
	"click N or L    select its parts and those it speaks of; Shift adds",
	"F5              read the file again",
	"i               light view (dark on white), on and off",
	"u               untested (amber), unplaced (blue) marked, on and off",
	"Esc             deselect the parts and the net, hide this help",
	"c               center the parts selected; centered: zoom in",
	"C               center the parts selected; centered: zoom out",
	"F               fit the view to the selection",
	"Alt+BackSpace   back to the page and view before the last jump",
	"/ text Enter    find a part or a net by name or text; Esc: back",
	"n N             the next, the previous part found",
	"m               move the parts, texts selected, else what is here",
	"m, r Esc click  while moving: turn 90 degrees; give up; place",
	"o               a note here, for the notes file; on a note, it again",
	"?               this help, on and off",
	"q               quit",
	NULL,
};

// A span of the text of a flag: its text and box.
struct span {
	char t[SPAN_LEN];
	double b[4];
};

// The flags of the pages (vec(5) flag NET X Y port|global|label): the
// name of its net, the end of its pin, whether a port of the sheet, the
// size of its text (0 with none), the box of its symbol (empty for a port
// and for one that draws none), and its text's spans (a port's name, then each piece
// of its list of pages), by page.
struct flag {
	char net[FLAG_NET_LEN];
	double x, y, size, body[4];
	int port, nspan;
	struct span span[SPANS];
	size_t page;
};

// What a click selects a net by: a wire, a dot, a pin's end or a text
// of the net (a name on its wire), of the net (vg_net), by page; a
// pin's end is a point, a dot a disk, a text its box a to b (r -1).
struct hit {
	double a[2], b[2], r;
	int net;
	size_t page;
};

// The wires of the joins of the nets (vec(5) wire FILE:LINE END END
// TEXT, then path X Y ...), by page: the net, where the statement is
// and its text, the two ends, the points of the path (n of them) and
// the width of the net's lines.
struct wire {
	size_t page;
	int net;
	char *where, *text, *end[2];
	double *xy, w;
	size_t n;
};

// The texts of the source (vec(5) a text record in a source bracket:
// a text statement, a field of the title block), by page: FILE:LINE
// of the statement, the record, and its box; and the labels of the parts
// (a label record and the text records after it), label LABEL_REF or
// LABEL_VAL, its part (vg_part) and its records, a line each.
enum { LABEL_REF = 1, LABEL_VAL };
struct item {
	size_t page;
	char *src, *rec;
	double b[4];
	int label, part;
};

// The notes (vec(5) note X Y GROUP TEXT, and layout X Y GROUP TEXT of
// a layout note): the middle of the box, its group (- outside any), its
// text and page, and whether it is a layout note.
struct note {
	double x, y;
	char group[GROUP_LEN], *text;
	size_t page;
	int layout;
};

// A part outside a group that the group's notes speak of (vec(5) about
// GROUP PART...): the group and the part's full name.
struct about {
	char *group, *part;
};

// The kinds of the items of the selection: a net (a the net, b 0, its
// wire in its own), a text of the source (a its index, b 0).
enum { ITEM_NET, ITEM_TEXT };

// What the viewer keeps of an item: the wire of a net (-1 none) and the
// straight segment of its path clicked (from point seg to the next, -1
// none), the drawing of the wire or the text, yellow, and of the
// segment, amber (NULL none).
struct own {
	long wire, seg;
	struct vg_file *f, *sf;
};

// The sheet shown: the viewer; its file; the pages, each read from its
// page record to the next, the one shown, its number (that of its page
// record, or else its place), and a page number being typed after g;
// the flags; what a click selects a net by; the wires; the texts of the
// source; the notes, the boxes of each page drawn as a file of their
// own, the note under the pointer (-1 none), the pixel of the pointer
// last moved to (-1 -1 none), and the badge of the note under the
// pointer (of note badge_of), made anew when it changes; the part
// selected that the page was last turned to.
struct schv {
	struct vg vg;
	const char *path;
	struct vg_file **pages;
	int *numbers;
	size_t npages, now;
	int typing;
	struct flag *flags;
	size_t nflags;
	struct hit *hits;
	size_t nhits;
	struct wire *wires;
	size_t nwires;
	struct item *items;
	size_t nitems;
	struct note *notes;
	size_t nnotes;
	struct about *abouts;
	size_t nabouts;
	struct vg_file **note_files;
	long hover;
	int px, py;
	struct vg_file *open_file;
	long badge_of;
	// The texts of the page lit that the note of o under the pointer
	// names (NULL none), of the page lit_page and that note's SEL.
	struct vg_file *lit;
	size_t lit_page;
	char *lit_sel;
	int shown;
	// The board of -p (NULL none), whether it was read, and the names
	// its part statements place: one after the other in names (each
	// ended by a 0, nnames bytes in all), and placed pointing into
	// names, sorted.
	const char *board;
	int board_read;
	char *names;
	size_t nnames;
	const char **placed;
	size_t nplaced;
};

// Whether part k is of the group of note i (-1 none): its name the
// group, or the group and a dot before the rest.
static int in_group(struct schv *sv, long i, int k)
{
	const char *g = NULL;
	const char *name = NULL;
	size_t n = 0;

	if (i < 0 || k < 0) {
		return 0;
	}
	g = sv->notes[i].group;
	name = vg_part_name(&sv->vg, k);
	n = strlen(g);
	return strcmp(g, "-") != 0 && !strncmp(name, g, n) &&
	       (!name[n] || name[n] == '.');
}

// Whether part k is one that the group of note i (-1 none) speaks of,
// outside it.
static int about_of(struct schv *sv, long i, int k)
{
	const char *name = NULL;

	if (i < 0 || k < 0) {
		return 0;
	}
	name = vg_part_name(&sv->vg, k);
	for (size_t j = 0; j < sv->nabouts; j++) {
		if (!strcmp(sv->abouts[j].group, sv->notes[i].group) &&
		    !strcmp(sv->abouts[j].part, name)) {
			return 1;
		}
	}
	return 0;
}

// The note under the pointer's group, and the parts it speaks of.
static int in_hover_group(struct schv *sv, int k)
{
	return in_group(sv, sv->hover, k);
}

static int about_hover(struct schv *sv, int k)
{
	return about_of(sv, sv->hover, k);
}

static int by_name(const void *a, const void *b)
{
	return strcmp(*(const char *const *)a, *(const char *const *)b);
}

// Whether part k is one the board of -p does not place: a part of the
// sheet (of a designator), not of board no, that no part statement of
// the board names.
static int unplaced(struct schv *sv, int k)
{
	const char *ref = NULL;
	const char *fields = NULL;
	const char *name = NULL;

	if (!sv->board_read || k < 0) {
		return 0;
	}
	vg_about(&sv->vg, k, &ref, &fields);
	for (const char *a = fields; a && *a; a += strcspn(a, "\n")) {
		a += *a == '\n';
		if (!strncmp(a, "board no", strlen("board no")) &&
		    (!a[strlen("board no")] || a[strlen("board no")] == '\n')) {
			return 0;
		}
	}
	name = vg_part_name(&sv->vg, k);
	return ref && !bsearch(&name, sv->placed, sv->nplaced,
			       sizeof *sv->placed, by_name);
}

// The parts of the group of the note under the pointer magenta
// (#FF80FF), and those a note of o under the pointer names, those it
// speaks of outside it orange (#FFB060); else the
// text and the frame khaki, the rest of the drawing a whiter gray
// (#D4D4D0), light cyan (#A0FFFF) for the part or the net selected (its
// wires, dots and flags), azure for a part the board does not place
// while untested parts are marked, amber as a warning for a part of something
// untested (its field untested) and for the frame of an untested sheet,
// a mark over the drawing (gray, vec(5))
// mid-gray (#808080), or black for what clears.  In a light view, as on
// paper (vecps(1)): the drawing, its text and frame black, what clears
// white, and purple, dark orange, blue and teal for magenta, orange,
// cyan and azure.
static void color(struct vg *vg, const struct vg_run *r)
{
	struct schv *sv = vg->user;

	static const double gray[3] = { 0xd4 / 255.0, 0xd4 / 255.0,
					0xd0 / 255.0 };
	static const double cyan[3] = { 0xa0 / 255.0, 1, 1 };
	static const double black[3] = { 0, 0, 0 };
	static const double white[3] = { 1, 1, 1 };
	static const double mid_gray[3] = { MARK_GRAY, MARK_GRAY, MARK_GRAY };
	int lt = sv->vg.light;
	const double *c = lt ? black : gray;

	if (!r->dark) {
		c = lt ? white : black;
	} else if (in_hover_group(sv, r->part) ||
		   vg_note_names(vg, r->part, r->net)) {
		c = lt ? purple : magenta;
	} else if (about_hover(sv, r->part)) {
		c = lt ? dark_orange : orange;
	} else if (vg_selected(&sv->vg, r->part) ||
		   (r->net >= 0 &&
		    vg_item_find(vg, ITEM_NET, r->net, 0) >= 0)) {
		c = lt ? blue : cyan;
	} else if (r->fault == VG_FAULT) {
		c = red;
	} else if (!vg->untested_off && unplaced(sv, r->part)) {
		c = lt ? teal : azure;
	} else if (r->fault == VG_WARNING ||
		   (!vg->untested_off &&
		    ((r->part >= 0 && vg_untested(vg, r->part)) ||
		     (r->frame && sv->pages[sv->now]->untested)))) {
		c = lt ? dark_amber : amber;
	} else if (r->gray) {
		c = mid_gray;
	} else if ((r->text || r->frame) && !lt) {
		c = khaki;
	}
	vg_color(&sv->vg, c, 1);
}

static int all(const struct vg *vg, const struct vg_run *r)
{
	(void)vg;
	return r->part >= -1;
}

// The page holding part k, or now.
static size_t page_of(const struct schv *sv, int k)
{
	for (size_t p = 0; k >= 0 && p < sv->npages; p++) {
		for (size_t e = 0; e < sv->pages[p]->nelem; e++) {
			if (sv->pages[p]->elem[e].part == k) {
				return p;
			}
		}
	}
	return sv->now;
}

// The page after the one shown, or before it (none before the first).
static size_t next_page(const struct schv *sv, int forward)
{
	if (forward) {
		return sv->now + 1;
	}
	return sv->now ? sv->now - 1 : sv->now;
}

static long note_at(struct schv *sv, int px, int py);

static void turn(struct schv *sv, size_t p)
{
	if (p < sv->npages && p != sv->now) {
		sv->now = p;
		vg_fit(&sv->vg, sv->pages[sv->now]->box);
		// The note open was of the page left: the one under the
		// pointer now, if any.
		sv->hover = note_at(sv, sv->px, sv->py);
	}
}

static int page_has(const struct schv *sv, size_t p, int n);
static size_t net_page(const struct schv *sv, int n);

// Before c, C or center: the page of the parts selected (of the first
// of them, in the order of the file), or with none of the first item
// selected (a net's, net_page, or a text's), at the zoom as it was.
static void seek(struct vg *vg)
{
	struct schv *sv = vg->user;
	double z = sv->vg.zoom;
	const struct vg_item *it = sv->vg.nitem ? &sv->vg.item[0] : NULL;
	size_t p = sv->vg.sel >= 0 || !it ? page_of(sv, sv->vg.sel) :
		   it->kind == ITEM_NET	  ? net_page(sv, (int)it->a) :
					    sv->items[it->a].page;

	if (p != sv->now) {
		turn(sv, p);
		sv->vg.zoom = z;
		sv->hover = note_at(sv, sv->px, sv->py);
	}
}

static void note_color(struct vg *vg, const struct vg_run *r)
{
	struct schv *sv = vg->user;

	(void)r;
	vg_color(&sv->vg, sv->vg.light ? dark_khaki : khaki, 1);
}

// The badge of the note open, magenta as the parts it lights.
static void open_color(struct vg *vg, const struct vg_run *r)
{
	struct schv *sv = vg->user;

	(void)r;
	vg_color(&sv->vg, sv->vg.light ? purple : magenta, 1);
}

static void badge(FILE *out, const struct note *nt);

// Says what failed and, if e, the error.
static void failed(const char *what, int e)
{
	(void)fprintf(stderr, "schview: %s%s%s%s\n", what, e ? " (" : "",
		      e ? strerror(e) : "", e ? ")" : "");
}

// Ends schview as failed says.  As a macro, the exit is visible in
// every caller and to the analyzer.
#define fail(what, e) (failed((what), (e)), exit(2))

// Takes a temporary file written back to its start, or exits if a write
// failed.
static void rewind_text(FILE *f)
{
	if (!stream_rewind(f)) {
		fail("cannot write a temporary file", errno);
	}
}

// p grown to n bytes, or an exit.
static void *grow(void *p, size_t n)
{
	void *q = realloc(p, n);

	if (!q) {
		fail("out of memory", 0);
	}
	return q;
}

static void open_badge(struct schv *sv)
{
	struct vg_file *f = sv->open_file;
	FILE *out = NULL;

	if (sv->hover != sv->badge_of || !f) {
		if (f) {
			vg_free(&sv->vg, f);
			free(f);
			f = sv->open_file = NULL;
		}
		sv->badge_of = sv->hover;
		if (sv->hover < 0) {
			return;
		}
		out = tmpfile();
		if (!out) {
			fail("cannot make a temporary file", errno);
		}
		badge(out, &sv->notes[sv->hover]);
		rewind_text(out);
		f = calloc(1, sizeof *f);
		if (!f) {
			fail("out of memory", 0);
		}
		vg_load_stream(&sv->vg, f, out, 0);
		(void)fclose(out);
		sv->open_file = f;
	}
	if (sv->hover >= 0) {
		vg_draw(&sv->vg, f, all, open_color);
	}
}

static void wire_color(struct vg *vg, const struct vg_run *r)
{
	struct schv *sv = vg->user;

	(void)r;
	vg_color(&sv->vg, sv->vg.light ? red : yellow, 1);
}

static void seg_color(struct vg *vg, const struct vg_run *r)
{
	struct schv *sv = vg->user;

	(void)r;
	vg_color(&sv->vg, sv->vg.light ? dark_red : amber, 1);
}

// A drawing of records, from a temporary file, for an item selected.
static struct vg_file *drawn(struct schv *sv, FILE *out)
{
	struct vg_file *f = NULL;

	rewind_text(out);
	f = calloc(1, sizeof *f);
	if (!f) {
		fail("out of memory", 0);
	}
	vg_load_stream(&sv->vg, f, out, 0);
	(void)fclose(out);
	return f;
}

// The drawing of wire wr, as its line, from point k0 of its path to
// point k1 (k1 past it).
static struct vg_file *wire_drawn(struct schv *sv, const struct wire *wr,
				  size_t k0, size_t k1)
{
	FILE *out = tmpfile();

	if (!out) {
		fail("cannot make a temporary file", errno);
	}
	// An error of a write shows as the file is read back.
	(void)fprintf(out, "line %.3f", wr->w);
	for (size_t k = k0; k < k1; k++) {
		(void)fprintf(out, " %.3f %.3f", wr->xy[2 * k],
			      wr->xy[(2 * k) + 1]);
	}
	(void)fprintf(out, "\n");
	return drawn(sv, out);
}

// The drawing of text i of the source, as its record.
static struct vg_file *text_drawn(struct schv *sv, size_t i)
{
	FILE *out = tmpfile();

	if (!out) {
		fail("cannot make a temporary file", errno);
	}
	// An error of a write shows as the file is read back.
	(void)fprintf(out, "%s\n", sv->items[i].rec);
	return drawn(sv, out);
}

static int text_of(struct vg *vg, const struct vg_item *it, struct vg_file **f);

// The wires and the texts selected, yellow over their nets, on their
// pages, a text or a label where a move of its own shows it.
static void draw_items(struct schv *sv)
{
	static const struct vg_turn unmoved;

	for (size_t i = 0; i < sv->vg.nitem; i++) {
		const struct vg_item *it = &sv->vg.item[i];
		const struct own *o = it->own;
		size_t page = it->kind == ITEM_TEXT ? sv->items[it->a].page :
			      o->wire >= 0	    ? sv->wires[o->wire].page :
						      sv->npages;
		struct vg_file *f = NULL;
		int k = text_of(&sv->vg, it, &f);

		if (k >= 0 && o->f) {
			const struct vg_turn *on = &f->source[k].on;

			vg_turn_part(&sv->vg, o->f, -1, -1,
				     vg_turns(on) ? on : &unmoved);
		}
		if (o->f && page == sv->now) {
			vg_draw(&sv->vg, o->f, all, wire_color);
		}
		if (o->sf && page == sv->now) {
			vg_draw(&sv->vg, o->sf, all, seg_color);
		}
	}
}

static const char *rec_text(const char *r);

// The texts lit dropped, to be made anew.
static void lit_drop(struct schv *sv)
{
	if (sv->lit) {
		vg_free(&sv->vg, sv->lit);
		free(sv->lit);
		sv->lit = NULL;
	}
	free(sv->lit_sel);
	sv->lit_sel = NULL;
}

// The texts of the page shown that the note of o under the pointer
// names (its text FILE:LINE TEXT lines), magenta as its parts and nets.
static void draw_lit(struct schv *sv)
{
	const char *sel = vg_note_sel(&sv->vg);
	FILE *out = NULL;
	int any = 0;

	if (sv->lit_sel && sel && !strcmp(sv->lit_sel, sel) &&
	    sv->lit_page == sv->now) {
		if (sv->lit) {
			vg_draw(&sv->vg, sv->lit, all, open_color);
		}
		return;
	}
	lit_drop(sv);
	if (!sel) {
		return;
	}
	sv->lit_sel = xstrdup(sel);
	sv->lit_page = sv->now;
	out = tmpfile();
	if (!out) {
		fail("cannot make a temporary file", errno);
	}
	for (size_t i = 0; i < sv->nitems; i++) {
		const struct item *t = &sv->items[i];
		const char *text = rec_text(t->rec);
		size_t size = strlen(t->src) + strlen(text) + 2;
		char *name = NULL;

		if (t->page != sv->now || t->label) {
			continue;
		}
		name = malloc(size);
		if (!name) {
			fail("out of memory", 0);
		}
		(void)snprintf(name, size, "%s %s", t->src, text);
		if (vg_note_says(&sv->vg, "text", name)) {
			// An error of a write shows as the file is read back.
			(void)fprintf(out, "%s\n", t->rec);
			any = 1;
		}
		free(name);
	}
	if (!any) {
		(void)fclose(out);
		return;
	}
	sv->lit = drawn(sv, out);
	vg_draw(&sv->vg, sv->lit, all, open_color);
}

static void draw(struct vg *vg)
{
	struct schv *sv = vg->user;

	// A part newly selected, from outside or here, shows its page; the
	// pages turn freely after.
	if (sv->vg.sel != sv->shown) {
		sv->shown = sv->vg.sel;
		turn(sv, page_of(sv, sv->vg.sel));
	}
	vg_draw(&sv->vg, sv->pages[sv->now], all, color);
	if (sv->note_files[sv->now]) {
		vg_draw(&sv->vg, sv->note_files[sv->now], all, note_color);
	}
	draw_items(sv);
	draw_lit(sv);
	open_badge(sv);
}

// The text of the note open, in the stroke font in a box at the
// upper left of the window, under the bar, wrapped at about 60
// characters and inside the window.
static void note_text(struct schv *sv, const char *t)
{
	char line[NOTE_LINES][NOTE_LINE_LEN];
	int n = 0;
	double w = 0;
	double lh = LEAD;
	double room = sv->vg.w - NOTE_SLACK;
	double y = NAN;

	while (*t && n < NOTE_LINES) {
		size_t len = strlen(t);
		size_t cut = len;
		char *sp = NULL;

		// In bytes, of whole characters of UTF-8.
		if (stroke_count(t, len) > WRAP) {
			size_t wrap = stroke_bytes(t, WRAP, len);
			size_t least = stroke_bytes(t, WRAP_LEAST, len);

			cut = wrap;
			while (cut > least && t[cut] != ' ') {
				cut = stroke_back(t, cut);
			}
			if (t[cut] != ' ') {
				cut = wrap;
			}
		}
		// It fits: cut is WRAP at most.
		(void)snprintf(line[n], sizeof line[n], "%.*s", (int)cut, t);
		// Shorter, at a space, while wider than the window.
		while (stroke_width(line[n], VG_CAP) > room &&
		       (sp = strrchr(line[n], ' '))) {
			*sp = 0;
		}
		cut = strlen(line[n]);
		w = fmax(w, stroke_width(line[n], VG_CAP));
		n++;
		t += cut;
		t += strspn(t, " ");
	}
	y = sv->vg.h - sv->vg.top;
	vg_box_ground(&sv->vg, 1);
	glRectd(0, y, w + (2 * PAD_X), y - (n * lh) - (2 * PAD_Y));
	vg_box_text(&sv->vg);
	for (int k = 0; k < n; k++) {
		vg_stroke(&sv->vg, PAD_X, y - PAD_Y - VG_CAP - (k * lh),
			  line[k]);
	}
}

// The faults of the page shown, if it has fault records: in red at
// the top left, under the page number typed, their number and the text
// of each of no place.
static void fault_stamp(struct schv *sv)
{
	const struct vg_file *f = sv->pages[sv->now];
	double y = sv->vg.h - (2 * (PAD_Y + VG_CAP));

	if (f->nfault) {
		char t[STAMP_LEN];

		(void)snprintf(t, sizeof t,
			       "FAULTS: %zu, THIS DRAWING IS NOT GOOD",
			       f->nfault);
		glColor3d(1, 0, 0);
		vg_stroke(&sv->vg, PAD_X, y, t);
		for (size_t i = 0; i < f->nfree; i++) {
			y -= 2 * VG_CAP;
			vg_stroke(&sv->vg, PAD_X, y, f->free_fault[i]);
		}
	}
}

// The page number being typed after g, at the top left, and the name of
// the net selected at the top right.
static void overlay(struct vg *vg)
{
	struct schv *sv = vg->user;

	static const double typing_gray[3] = { TYPING_GRAY, TYPING_GRAY,
					       TYPING_GRAY };
	static const double typing_dark[3] = { 1 - TYPING_GRAY, 1 - TYPING_GRAY,
					       1 - TYPING_GRAY };

	if (sv->typing >= 0) {
		char t[GO_LEN];

		// It fits: the text and an int.
		(void)snprintf(t, sizeof t, "go to:");
		if (sv->typing > 0) {
			(void)snprintf(t + strlen(t), sizeof t - strlen(t),
				       " %d", sv->typing);
		}
		vg_color(&sv->vg, sv->vg.light ? typing_dark : typing_gray, 1);
		vg_stroke(&sv->vg, PAD_X, sv->vg.h - PAD_Y - VG_CAP, t);
	}
	// A net selected alone: CLASS:NET, its line.
	if (vg_alone(vg) && vg->item[0].kind == ITEM_NET) {
		vg_corner(&sv->vg, vg->item[0].line);
	}
	fault_stamp(sv);
	if (sv->hover >= 0) {
		note_text(sv, sv->notes[sv->hover].text);
	}
}

// The commands of stdin past vecgl's: "page next", "page prev" and
// "page N".
static int command(struct vg *vg, const char *c)
{
	struct schv *sv = vg->user;

	int n = 0;
	const char *r = c;
	struct vg_place from = vg_here(vg);

	if (!strcmp(c, "page next") || !strcmp(c, "page prev")) {
		turn(sv, next_page(sv, c[strlen("page ")] == 'n'));
	} else if (scan(&r, "page %d", &n) == 1) {
		for (size_t p = 0; p < sv->npages; p++) {
			if (sv->numbers[p] == n) {
				turn(sv, p);
			}
		}
	}
	// A page turned from stdin is a jump; any command else moves nothing.
	vg_jumped(vg, from);
	return 1;
}

// Shows page p, at the zoom as it was, centered on its port of the name.
static void go_to(struct schv *sv, size_t p, const char *net)
{
	double z = sv->vg.zoom;
	struct vg_place from = vg_here(&sv->vg);

	turn(sv, p);
	sv->vg.zoom = z;
	for (size_t j = 0; j < sv->nflags; j++) {
		if (sv->flags[j].page == p && sv->flags[j].port &&
		    !strcmp(sv->flags[j].net, net)) {
			sv->vg.x = sv->flags[j].x;
			sv->vg.y = sv->flags[j].y;
			break;
		}
	}
	vg_jumped(&sv->vg, from);
}

// The page of a number, or npages.
static size_t page_numbered(const struct schv *sv, int n)
{
	for (size_t p = 0; p < sv->npages; p++) {
		if (sv->numbers[p] == n) {
			return p;
		}
	}
	return sv->npages;
}

// The first page a port lists other than the one shown, or npages.
static size_t first_other(const struct schv *sv, const struct flag *f)
{
	for (int k = 1; k < f->nspan; k++) {
		if (isdigit((unsigned char)f->span[k].t[0]) &&
		    (int)strtol(f->span[k].t, NULL, DECIMAL) !=
			    sv->numbers[sv->now]) {
			return page_numbered(sv, (int)strtol(f->span[k].t, NULL,
							     DECIMAL));
		}
	}
	return sv->npages;
}

// Box b empty, for grow_box.
static void empty_box(double b[4])
{
	b[0] = b[1] = FAR;
	b[2] = b[3] = -FAR;
}

// Box b grown to hold what is within r of (x, y).
static void grow_box(double b[4], double x, double y, double r)
{
	b[0] = fmin(b[0], x - r);
	b[1] = fmin(b[1], y - r);
	b[2] = fmax(b[2], x + r);
	b[3] = fmax(b[3], y + r);
}

// The box o of flag f, its symbol and its name.
static void flag_box(const struct flag *f, double o[4])
{
	memcpy(o, f->body, sizeof f->body);
	for (int k = 0; k < f->nspan; k++) {
		grow_box(o, f->span[k].b[0], f->span[k].b[1], 0);
		grow_box(o, f->span[k].b[2], f->span[k].b[3], 0);
	}
}

// The distance of (x, y) from box b, 0 inside it.
static double box_dist(const double b[4], double x, double y)
{
	return hypot(fmax(fmax(b[0] - x, x - b[2]), 0),
		     fmax(fmax(b[1] - y, y - b[3]), 0));
}

// The flag of the page shown nearest point p, within tol, into *at: the
// span of its text there (0 its symbol or its first span); -1 for none.
// The nearest, not the first within tol: the numbers of a port's list
// stand closer together than tol is wide when zoomed out.
static long flag_at(struct schv *sv, struct vg_point p, double tol, int *at)
{
	double best = tol;
	long hit = -1;

	for (size_t i = 0; i < sv->nflags; i++) {
		const struct flag *f = &sv->flags[i];
		double d = fmin(
			box_dist(f->body, p.x, p.y),
			fmax(hypot(f->x - p.x, f->y - p.y) - (f->size / 4), 0));

		if (f->page != sv->now) {
			continue;
		}
		if (d < best || (hit < 0 && d <= best)) {
			best = d;
			hit = (long)i;
			*at = 0;
		}
		for (int k = 0; k < f->nspan; k++) {
			d = box_dist(f->span[k].b, p.x, p.y);
			if (d < best || (hit < 0 && d <= best)) {
				best = d;
				hit = (long)i;
				*at = k;
			}
		}
	}
	return hit;
}

// The distance of (x, y) from wire wr.
static double wire_dist(const struct wire *wr, double x, double y)
{
	const double p[2] = { x, y };
	double best = wr->n ? vg_seg_dist(p, wr->xy, wr->xy) : FAR;

	for (size_t k = 0; k + 1 < wr->n; k++) {
		best = fmin(best, vg_seg_dist(p, &wr->xy[2 * k],
					      &wr->xy[(2 * k) + 2]));
	}
	return best;
}

// The length of wire wr.
static double wire_len(const struct wire *wr)
{
	double l = 0;

	for (size_t k = 0; k + 1 < wr->n; k++) {
		l += hypot(wr->xy[(2 * k) + 2] - wr->xy[2 * k],
			   wr->xy[(2 * k) + 3] - wr->xy[(2 * k) + 1]);
	}
	return l;
}

// The wire of net n on the page shown nearest (x, y), of two as near
// the shorter (the one of the pin, not of the tree it joins); -1 for
// none.
static long wire_at(const struct schv *sv, int n, double x, double y)
{
	long best = -1;
	double bd = FAR;
	double bl = FAR;

	for (size_t i = 0; i < sv->nwires; i++) {
		const struct wire *wr = &sv->wires[i];
		double d = NAN;
		double l = NAN;

		if (wr->page != sv->now || wr->net != n || !wr->n) {
			continue;
		}
		d = wire_dist(wr, x, y);
		l = wire_len(wr);
		if (d < bd - PIN_TOL || (d < bd + PIN_TOL && l < bl)) {
			best = (long)i;
			bd = d;
			bl = l;
		}
	}
	return best;
}

// The straight segment of the path of wire wire (-1 none) nearest
// (x, y), from its point k to point k + 1, of two as near the first;
// -1 for none.
static long seg_at(const struct schv *sv, long wire, double x, double y)
{
	const double p[2] = { x, y };

	return wire >= 0 ? vg_seg_near(sv->wires[wire].xy, sv->wires[wire].n, p,
				       PIN_TOL) :
			   -1;
}

// Compares two pins, a run of digits by its number (U1.9 before
// U1.10).
static int pin_cmp(const void *pa, const void *pb)
{
	const char *a = *(const char *const *)pa;
	const char *b = *(const char *const *)pb;

	while (*a && *b) {
		if (isdigit((unsigned char)*a) && isdigit((unsigned char)*b)) {
			size_t na = strspn(a, "0123456789");
			size_t nb = strspn(b, "0123456789");
			int c = 0;

			while (na > 1 && *a == '0') {
				a++;
				na--;
			}
			while (nb > 1 && *b == '0') {
				b++;
				nb--;
			}
			c = na != nb ? (na > nb) - (na < nb) :
				       strncmp(a, b, na);
			if (c) {
				return c;
			}
			a += na;
			b += nb;
		} else if (*a != *b) {
			return (unsigned char)*a - (unsigned char)*b;
		} else {
			a++;
			b++;
		}
	}
	return (unsigned char)*a - (unsigned char)*b;
}

// Prints net n selected, net NAME (vg_report_net), then pins and the
// pins of its wires on every page (REF.PIN, a flag's aside), in order;
// and of its wire selected, if any (not -1): wire FILE:LINE TEXT, ends
// END END and path X Y ...; and of its segment seg clicked, if any (not
// -1): segment K X0 Y0 X1 Y1, K counted from 1 along the path.
static void report_net(struct schv *sv, int n, long wire, long seg)
{
	const char **pin = NULL;
	size_t np = 0;

	vg_report_net(&sv->vg, vg_net_name(&sv->vg, n));
	for (size_t i = 0; i < sv->nwires; i++) {
		for (int e = 0; sv->wires[i].net == n && e < 2; e++) {
			const char *p = sv->wires[i].end[e];

			if (strchr(p, ':') || !strcmp(p, "-")) {
				continue;
			}
			pin = (const char **)grow((void *)pin,
						  (np + 1) * sizeof *pin);
			pin[np++] = p;
		}
	}
	if (np) {
		qsort((void *)pin, np, sizeof *pin, pin_cmp);
	}
	vg_say(&sv->vg, "pins");
	for (size_t i = 0; i < np; i++) {
		if (!i || strcmp(pin[i], pin[i - 1]) != 0) {
			vg_say(&sv->vg, " %s", pin[i]);
		}
	}
	vg_say(&sv->vg, "\n");
	free((void *)pin);
	if (wire >= 0) {
		const struct wire *wr = &sv->wires[wire];

		vg_say(&sv->vg, "wire %s %s\nends %s %s\npath", wr->where,
		       wr->text, wr->end[0], wr->end[1]);
		for (size_t k = 0; k < wr->n; k++) {
			vg_say(&sv->vg, " %.3f %.3f", wr->xy[2 * k],
			       wr->xy[(2 * k) + 1]);
		}
		vg_say(&sv->vg, "\n");
	}
	if (wire >= 0 && seg >= 0) {
		const double *p = &sv->wires[wire].xy[2 * seg];

		vg_say(&sv->vg, "segment %ld %.3f %.3f %.3f %.3f\n", seg + 1,
		       p[0], p[1], p[2], p[3]);
	}
}

// The text a text record r prints, past its numbers.
static const char *rec_text(const char *r)
{
	int at = 0;

	(void)sscanf(r, "text %*f %*f %*d %*f %*f %n", &at);
	return r + at;
}

// Net n into the selection, its wire wire (-1 none) yellow, the segment
// seg of it clicked (-1 none) amber; with flip, out of it if in.
// A net of none (-1) is none.
static void net_put(struct schv *sv, int n, long wire, long seg, int flip)
{
	long k = vg_item_find(&sv->vg, ITEM_NET, n, 0);
	const char *name = n >= 0 ? vg_net_name(&sv->vg, n) : "";
	const char *c = n >= 0 ? vg_net_class(&sv->vg, n) : NULL;
	size_t size = strlen(name) + (c ? strlen(c) + 1 : 0) + 1;
	char *line = NULL;
	struct own *o = NULL;

	if (k >= 0 && flip) {
		vg_item_drop(&sv->vg, (size_t)k);
	}
	if (k >= 0 || n < 0) {
		return;
	}
	o = calloc(1, sizeof *o);
	line = malloc(size);
	if (!o || !line) {
		fail("out of memory", 0);
	}
	o->wire = wire;
	o->seg = wire >= 0 ? seg : -1;
	o->f = wire >= 0 ?
		       wire_drawn(sv, &sv->wires[wire], 0, sv->wires[wire].n) :
		       NULL;
	o->sf = o->seg >= 0 ? wire_drawn(sv, &sv->wires[wire], (size_t)seg,
					 (size_t)seg + 2) :
			      NULL;
	// CLASS:NET, or NET for a net of no class.
	(void)snprintf(line, size, "%s%s%s", c ? c : "", c ? ":" : "", name);
	vg_item_add(&sv->vg, ITEM_NET, n, 0, name, line, o);
	free(line);
}

// The name of the part of label t and its designator (- none), into s
// of size n; s.
static const char *label_who(struct schv *sv, const struct item *t, char *s,
			     size_t n)
{
	const char *ref = NULL;
	const char *f = NULL;

	vg_about(&sv->vg, t->part, &ref, &f);
	(void)snprintf(s, n, "%s %s", vg_part_name(&sv->vg, t->part),
		       ref && *ref ? ref : "-");
	return s;
}

// Text i of the source (or a label) into the selection, yellow, with
// its line: FILE:LINE and its text (of a label, NAME REF); with flip,
// out of it if in.
static void text_put(struct schv *sv, size_t i, int flip)
{
	long k = vg_item_find(&sv->vg, ITEM_TEXT, (long)i, 0);
	const struct item *t = &sv->items[i];
	char who[LINE_LEN]; // Of a label: NAME REF, as it prints.
	const char *text = t->label ? label_who(sv, t, who, sizeof who) :
				      rec_text(t->rec);
	size_t size = strlen(t->src) + strlen(text) + sizeof "  ";
	char *line = NULL;
	struct own *o = NULL;

	if (k >= 0 && flip) {
		vg_item_drop(&sv->vg, (size_t)k);
	}
	if (k >= 0) {
		return;
	}
	o = calloc(1, sizeof *o);
	line = malloc(size);
	if (!o || !line) {
		fail("out of memory", 0);
	}
	o->wire = o->seg = -1;
	o->f = text_drawn(sv, i);
	(void)snprintf(line, size, "%s%s%s", t->src, t->label ? " " : "  ",
		       text);
	vg_item_add(&sv->vg, ITEM_TEXT, (long)i, 0, t->src, line, o);
	free(line);
}

static void report_item(struct schv *sv, size_t i);

// The text statement or label of item it selected, for a move: an index
// into the source of its page, into *f; -1 for none (a net, a field).
static int text_of(struct vg *vg, const struct vg_item *it, struct vg_file **f)
{
	struct schv *sv = vg->user;
	const struct item *t = NULL;

	if (it->kind != ITEM_TEXT) {
		return -1;
	}
	t = &sv->items[it->a];
	*f = sv->pages[t->page];
	for (size_t k = 0; k < (*f)->nsource; k++) {
		const struct vg_source *c = &(*f)->source[k];

		if (t->label ? c->part == t->part && c->place >= 0 &&
				       !c->val == (t->label == LABEL_REF) &&
				       !strcmp(c->src, t->src) :
			       c->text && !strcmp(c->src, t->src)) {
			return (int)k;
		}
	}
	return -1;
}

// Says item it as a click says it: a net and its wire (report_net), a
// text (report_item).
static void tell(struct vg *vg, const struct vg_item *it)
{
	struct schv *sv = vg->user;

	if (it->kind == ITEM_NET) {
		const struct own *o = it->own;

		report_net(sv, (int)it->a, o->wire, o->seg);
	} else {
		report_item(sv, (size_t)it->a);
	}
}

// Says the item selected last, as a click on it says it.
static void report(struct schv *sv)
{
	if (sv->vg.nitem) {
		tell(&sv->vg, &sv->vg.item[sv->vg.nitem - 1]);
	}
}

// Frees the drawing of an item.
static void item_free(struct vg *vg, struct vg_item *it)
{
	struct own *o = it->own;

	if (o && o->f) {
		vg_free(vg, o->f);
		free(o->f);
	}
	if (o && o->sf) {
		vg_free(vg, o->sf);
		free(o->sf);
	}
	free(o);
}

// A click on port f, at the span at of its text: on its circle or name,
// the first other page it lists, centered on its port there at the zoom
// as it was; on a number of its list, that page (its own, or a bracket
// or a comma, nothing).
static void port_click(struct schv *sv, const struct flag *f, int at)
{
	size_t p = sv->npages;

	if (at == 0) {
		p = first_other(sv, f);
	} else if (isdigit((unsigned char)f->span[at].t[0])) {
		int n = (int)strtol(f->span[at].t, NULL, DECIMAL);

		if (n != sv->numbers[sv->now]) {
			p = page_numbered(sv, n);
		}
	}
	if (p < sv->npages) {
		go_to(sv, p, f->net);
	}
}

static int pick(const struct vg *vg, double x, double y, double tol);

// The note whose badge is under pixel (px, py) of the page shown, the
// last of them; -1 for none.
static long note_at(struct schv *sv, int px, int py)
{
	struct vg_point w = vg_point_at(&sv->vg, px, py);
	long at = -1;

	for (size_t i = 0; px >= 0 && i < sv->nnotes; i++) {
		if (sv->notes[i].page == sv->now &&
		    fabs(sv->notes[i].x - w.x) <= SCH_NOTE_BOX / 2 &&
		    fabs(sv->notes[i].y - w.y) <= SCH_NOTE_BOX / 2) {
			at = (long)i;
		}
	}
	return at;
}

// The pointer moved: the note under it, if any, shown; the selection
// unchanged.
static int move(struct vg *vg, int px, int py)
{
	struct schv *sv = vg->user;
	long was = sv->hover;

	sv->px = px;
	sv->py = py;
	sv->hover = note_at(sv, px, py);
	return sv->hover != was || sv->hover >= 0;
}

// A click on a note's badge: the parts its hover lights, its group's
// and those it speaks of (vgview selects them).
static int group_at(struct vg *vg, int px, int py, unsigned char *in)
{
	struct schv *sv = vg->user;
	long i = note_at(sv, px, py);

	for (size_t k = 0; i >= 0 && k < sv->vg.nparts; k++) {
		in[k] = in_group(sv, i, (int)k) || about_of(sv, i, (int)k);
	}
	return i >= 0;
}

// The first hit of a net on the page shown within tol of (x, y): a
// name's box, or a stroke within its width; nhits for none.
static size_t hit_at(const struct schv *sv, double x, double y, double tol)
{
	size_t i = 0;

	for (i = 0; i < sv->nhits; i++) {
		const struct hit *h = &sv->hits[i];
		double dx = h->b[0] - h->a[0];
		double dy = h->b[1] - h->a[1];
		double l = (dx * dx) + (dy * dy);
		double u = NAN;

		if (h->page != sv->now) {
			continue;
		}
		if (h->r < 0) {
			const double b[4] = { h->a[0], h->a[1], h->b[0],
					      h->b[1] };

			if (box_dist(b, x, y) <= tol) {
				break;
			}
			continue;
		}
		u = l > 0 ? ((x - h->a[0]) * dx + (y - h->a[1]) * dy) / l : 0;
		if (u < 0) {
			u = 0;
		} else if (u > 1) {
			u = 1;
		}
		if (hypot(x - h->a[0] - (u * dx), y - h->a[1] - (u * dy)) <=
		    h->r + tol) {
			break;
		}
	}
	return i;
}

// The text of the source, or with label the label of a part, on the
// page shown within tol of (x, y) by its box; nitems for none.
static size_t item_at(const struct schv *sv, double x, double y, double tol,
		      int label)
{
	size_t i = 0;

	while (i < sv->nitems &&
	       (sv->items[i].page != sv->now || !sv->items[i].label != !label ||
		box_dist(sv->items[i].b, x, y) > tol)) {
		i++;
	}
	return i;
}

// Text i of the source said: text FILE:LINE TEXT; a label as its part
// ("select NAME", among many "add NAME"), then "label ref|val FILE:LINE
// NAME REF".
static void report_item(struct schv *sv, size_t i)
{
	const struct item *t = &sv->items[i];
	char who[LINE_LEN];

	if (!t->label) {
		vg_say(&sv->vg, "text %s %s\n", t->src, rec_text(t->rec));
		return;
	}
	vg_say(&sv->vg, "%s %s\nlabel %s %s %s\n",
	       sv->vg.many ? "add" : "select", vg_part_name(&sv->vg, t->part),
	       t->label == LABEL_REF ? "ref" : "val", t->src,
	       label_who(sv, t, who, sizeof who));
}

// What is at a point: nothing, a port, a part, a net or a text of the
// source or a label of a part (an item).
enum { AT_NONE, AT_PORT, AT_PART, AT_NET, AT_TEXT };

// What is there: a port by its flag and the span of its text, a net by
// its wire and segment (net_put), a text by its index.
struct found {
	long flag, wire, seg;
	int span, net;
	size_t text;
};

// The global or label on the page shown whose box, its symbol and its
// name, holds (x, y); -1 for none.
static long flag_round(const struct schv *sv, double x, double y)
{
	for (size_t i = 0; i < sv->nflags; i++) {
		const struct flag *f = &sv->flags[i];
		double b[4];

		flag_box(f, b);
		if (f->page == sv->now && !f->port && box_dist(b, x, y) <= 0) {
			return (long)i;
		}
	}
	return -1;
}

// What a click at pixel (px, py) is on, within 3 pixels, into *o: a
// flag, by its symbol or its name (a port, or the net of a global or a
// label and the wire to it); a label of a part by its box; a part (its
// number vgview's to find); a wire, a dot, a pin's end or a name of a
// net, with its nearest wire; a flag by the rest of its box; a text of
// the source.
static int find_at(struct schv *sv, int px, int py, struct found *o)
{
	struct vg_point w = vg_point_at(&sv->vg, px, py);
	double tol = 3 / sv->vg.zoom;

	o->wire = o->seg = -1;
	o->net = o->span = -1;
	o->flag = flag_at(sv, w, tol, &o->span);
	if (o->flag >= 0 && sv->flags[o->flag].port) {
		return AT_PORT;
	}
	if (o->flag < 0) {
		size_t h = hit_at(sv, w.x, w.y, tol);

		o->text = item_at(sv, w.x, w.y, tol, 1);
		if (o->text < sv->nitems) {
			return AT_TEXT;
		}
		if (pick(&sv->vg, w.x, w.y, tol) >= 0) {
			return AT_PART;
		}
		if (h < sv->nhits) {
			o->net = sv->hits[h].net;
			o->wire = wire_at(sv, o->net, w.x, w.y);
			o->seg = seg_at(sv, o->wire, w.x, w.y);
			return AT_NET;
		}
		o->flag = flag_round(sv, w.x, w.y);
	}
	if (o->flag >= 0) {
		const struct flag *f = &sv->flags[o->flag];

		o->net = vg_net(&sv->vg, f->net);
		o->wire = wire_at(sv, o->net, f->x, f->y);
		return AT_NET;
	}
	o->text = item_at(sv, w.x, w.y, tol, 0);
	return o->text < sv->nitems ? AT_TEXT : AT_NONE;
}

// A click, on what find_at says: on a port, as port_click; on a part,
// the part (vgview's); on a net, the net and its wire selected and the
// part cleared; on a text of the source (a text statement, a field of
// the title block), the text alone; on nothing, all cleared.
static int click(struct vg *vg, int px, int py)
{
	struct schv *sv = vg->user;
	struct found o;

	switch (find_at(sv, px, py, &o)) {
	case AT_PORT:
		port_click(sv, &sv->flags[o.flag], o.span);
		return 1;
	case AT_NET:
		vg_select(vg, -1);
		net_put(sv, o.net, o.wire, o.seg, 0);
		break;
	case AT_TEXT:
		vg_select(vg, -1);
		text_put(sv, o.text, 0);
		break;
	default:
		return 0;
	}
	report(sv);
	return 1;
}

// A click with Ctrl or Shift: what a click there selects, a global's
// or a label's net, a net, a text, in or out of the selection (a net by
// its name, whichever wire), the rest kept; on a part, 0 for vgview's;
// on a port or on nothing, nothing.
static int toggle(struct vg *vg, int px, int py)
{
	struct schv *sv = vg->user;
	struct found o;

	switch (find_at(sv, px, py, &o)) {
	case AT_PART:
		return 0;
	case AT_NET:
		net_put(sv, o.net, o.wire, o.seg, 1);
		break;
	case AT_TEXT:
		text_put(sv, o.text, 1);
		break;
	default:
		break;
	}
	return 1;
}

// Whether wire wr is in box b (vg_seg_in), wholly or with cross
// touching it.
static int wire_in(const struct wire *wr, const double b[4], int cross)
{
	for (size_t k = 0; k + 1 < wr->n; k++) {
		int in = vg_seg_in(&wr->xy[2 * k], &wr->xy[(2 * k) + 2],
				   wr->w / 2, b, cross);

		if (in == cross) {
			return in;
		}
	}
	return wr->n > 1 && !cross;
}

// Net n into the selection by its wire wire, or with flip in or out, if
// not seen yet; whether it is a net.
static int box_net(struct schv *sv, unsigned char *seen, int n, long wire,
		   int flip)
{
	if (n < 0 || (size_t)n >= sv->vg.nnets) {
		return 0;
	}
	if (!seen[n]) {
		seen[n] = 1;
		net_put(sv, n, wire, -1, flip);
	}
	return 1;
}

// A box b on the page shown, of no part: the nets of the wires and of
// the globals and labels in it (a window: wholly inside; a crossing:
// touching), a flag by its symbol, or by its name if it draws none; or
// with none the texts of the source in it, into the selection, or with
// flip each in or out, a net once.
static void box_items(struct vg *vg, const double b[4], int cross, int flip)
{
	struct schv *sv = vg->user;
	unsigned char *seen = calloc(vg->nnets + 1, 1);
	int nets = 0;

	if (!seen) {
		fail("out of memory", 0);
	}
	for (size_t i = 0; i < sv->nwires; i++) {
		const struct wire *wr = &sv->wires[i];

		if (wr->page == sv->now && wire_in(wr, b, cross) &&
		    box_net(sv, seen, wr->net, (long)i, flip)) {
			nets = 1;
		}
	}
	for (size_t i = 0; i < sv->nflags; i++) {
		const struct flag *f = &sv->flags[i];
		double o[4];
		int n = -1;

		if (f->page != sv->now || f->port) {
			continue;
		}
		if (f->body[0] <= f->body[2]) {
			memcpy(o, f->body, sizeof o);
		} else {
			flag_box(f, o);
		}
		if (!vg_box_in(o, b, cross)) {
			continue;
		}
		n = vg_net(vg, f->net);
		if (box_net(sv, seen, n, wire_at(sv, n, f->x, f->y), flip)) {
			nets = 1;
		}
	}
	free(seen);
	for (size_t i = 0; !nets && i < sv->nitems; i++) {
		if (sv->items[i].page == sv->now && !sv->items[i].label &&
		    vg_box_in(sv->items[i].b, b, cross)) {
			text_put(sv, i, flip);
		}
	}
}

// What a click at pixel (px, py) would select, said (a note's): a net
// and its wire or a text, as click says them; on a part, 0 for
// vgview's; on a port, nothing.
static int under(struct vg *vg, int px, int py)
{
	struct schv *sv = vg->user;
	struct found o;

	switch (find_at(sv, px, py, &o)) {
	case AT_PART:
		return 0;
	case AT_NET:
		report_net(sv, o.net, o.wire, o.seg);
		break;
	case AT_TEXT:
		report_item(sv, o.text);
		break;
	default:
		break;
	}
	return 1;
}

// What u last left, as the file of the view keeps it, if there is one;
// the first line not known said on stderr.
static void view_load(struct vg *vg)
{
	FILE *f = *vg->view_path ? fopen(vg->view_path, "r") : NULL;
	char *line = NULL;
	size_t cap = 0;
	long bad = 0;

	if (!f) {
		return;
	}
	for (long ln = 1; get_line(&line, &cap, f) >= 0; ln++) {
		line[strcspn(line, "\r\n")] = 0;
		if (!strcmp(line, "untested on")) {
			vg->untested_off = 0;
		} else if (!strcmp(line, "untested off")) {
			vg->untested_off = 1;
		} else if (*line && !bad) {
			bad = ln;
		}
	}
	free(line);
	(void)fclose(f);
	if (bad) {
		(void)fprintf(stderr,
			      "%s:%ld: not a line of the view, passed over\n",
			      vg->view_path, bad);
	}
}

static int key(struct vg *vg, KeySym k)
{
	struct schv *sv = vg->user;

	if (k == XK_Escape) {
		sv->typing = -1;
		return 1;
	}
	if (k == XK_Next || k == XK_Prior) {
		turn(sv, next_page(sv, k == XK_Next));
	} else if (k == XK_i) {
		sv->vg.light = !sv->vg.light;
	} else if (k == XK_u) {
		sv->vg.untested_off = !sv->vg.untested_off;
		vg_view_write(&sv->vg,
			      xstrdup(sv->vg.untested_off ? "untested off\n" :
							    "untested on\n"));
	} else if (k == XK_g) {
		sv->typing = 0;
	} else if (sv->typing >= 0 && k >= XK_0 && k <= XK_9) {
		sv->typing = (sv->typing * DECIMAL) + (int)(k - XK_0);
	} else if (sv->typing >= 0 && (k == XK_Return || k == XK_KP_Enter)) {
		for (size_t p = 0; p < sv->npages; p++) {
			if (sv->numbers[p] == sv->typing) {
				turn(sv, p);
			}
		}
		sv->typing = -1;
	} else {
		sv->typing = -1;
		return 0;
	}
	return 1;
}

static int pick(const struct vg *vg, double x, double y, double tol)
{
	const struct schv *sv = vg->user;

	int best = -1;
	double area = FAR;

	vg_pick(sv->pages[sv->now], x, y, tol, NULL, &best, &area);
	return best;
}

// Whether s starts with pre.
static int starts(const char *s, const char *pre)
{
	return !strncmp(s, pre, strlen(pre));
}

// What read_page keeps from line to line: the page, the spans of the
// text records just before (and the size of the last), the net of the
// records and the width of its last line, and the first hit and the
// first wire of the page.
struct page_reader {
	size_t pg;
	int part; // Of the part bracket open, -1 none.
	long label; // The item of its label open, -1 none.
	struct span sp[SPANS];
	double size, w;
	double body[4]; // Of what the net's bracket draws, its texts aside.
	int nsp;
	int net;
	size_t first, first_wire;
	char src[SRC_LEN]; // Of the source bracket open, "" none.
};

// The box b of a text record, as the stroke font draws it, turned about
// its point, and its capitals' height into *size; the text, or NULL for
// no text record.
static const char *text_box(const char *line, double b[4], double *size)
{
	const char *r = line;
	double a = NAN;
	double x = NAN;
	double y = NAN;
	double w = NAN;
	double c = NAN;
	double s = NAN;
	double u[4];
	int al = 0;
	int at = 0;

	if (scan(&r, "text %lf %lf %d %lf %lf %n", size, &a, &al, &x, &y,
		 &at) != 5 ||
	    !at) {
		return NULL;
	}
	*size = fabs(*size);
	w = stroke_width(line + at, *size);
	u[0] = -w * al / 2;
	u[1] = -BELOW * *size;
	u[2] = u[0] + w;
	u[3] = ABOVE * *size;
	c = cos(a * PI / 180);
	s = sin(a * PI / 180);
	empty_box(b);
	for (int k = 0; k < 4; k++) {
		double ux = u[k % 2 ? 2 : 0];
		double uy = u[k / 2 ? 3 : 1];

		grow_box(b, x + (ux * c) - (uy * s), y + (ux * s) + (uy * c),
			 0);
	}
	return line + at;
}

// A text record, a span of the flag that may follow; whether it is one.
static int span_record(struct page_reader *pr, const char *line)
{
	struct span *sp = &pr->sp[pr->nsp];
	const char *t = NULL;
	double b[4];
	size_t n = 0;

	if (pr->nsp >= SPANS || !(t = text_box(line, b, &pr->size))) {
		return 0;
	}
	// The text, cut at the room of a span.
	n = stroke_bytes(t, strlen(t), sizeof sp->t - 1);
	memcpy(sp->t, t, n);
	sp->t[n] = 0;
	memcpy(sp->b, b, sizeof sp->b);
	pr->nsp++;
	return 1;
}

// A note record: note X Y GROUP TEXT, or layout X Y GROUP TEXT.
static void note_record(struct schv *sv, const char *line, size_t pg)
{
	const char *r = line;
	struct note nt;
	int o = 0;

	memset(&nt, 0, sizeof nt);
	nt.layout = starts(line, "layout ");
	if (scan(&r, "%*s %lf %lf %511s %n", &nt.x, &nt.y, nt.group, &o) == 3 &&
	    o) {
		nt.text = xstrdup(line + o);
		nt.page = pg;
		sv->notes =
			grow(sv->notes, (sv->nnotes + 1) * sizeof *sv->notes);
		sv->notes[sv->nnotes++] = nt;
	}
}

// An about record: about GROUP PART..., one about for each part.
static void about_record(struct schv *sv, const char *line)
{
	char *s = xstrdup(line + strlen("about "));
	char *save = NULL;
	const char *g = strtok_r(s, " \t", &save);

	for (char *p = g ? strtok_r(NULL, " \t", &save) : NULL; p;
	     p = strtok_r(NULL, " \t", &save)) {
		struct about ab = { xstrdup(g), xstrdup(p) };

		sv->abouts = grow(sv->abouts,
				  (sv->nabouts + 1) * sizeof *sv->abouts);
		sv->abouts[sv->nabouts++] = ab;
	}
	free(s);
}

// A flag record: flag NET X Y KIND, its spans the text records before,
// its symbol what else its bracket draws.
static void flag_record(struct schv *sv, const char *line,
			const struct page_reader *pr)
{
	const char *r = line;
	char kind[KIND_LEN] = "";
	struct flag f;

	memset(&f, 0, sizeof f);
	if (scan(&r, "flag %127s %lf %lf %15s", f.net, &f.x, &f.y, kind) >= 3) {
		f.port = !strcmp(kind, "port");
		f.size = pr->nsp ? pr->size : 0;
		empty_box(f.body);
		if (!f.port) {
			memcpy(f.body, pr->body, sizeof f.body);
		}
		f.page = pr->pg;
		f.nspan = pr->nsp;
		memcpy(f.span, pr->sp, (size_t)pr->nsp * sizeof *pr->sp);
		sv->flags =
			grow(sv->flags, (sv->nflags + 1) * sizeof *sv->flags);
		sv->flags[sv->nflags++] = f;
	}
}

static void add_hit(struct schv *sv, const struct hit *h)
{
	sv->hits = grow(sv->hits, (sv->nhits + 1) * sizeof *sv->hits);
	sv->hits[sv->nhits++] = *h;
}

// A line (wire) or a disk of a net, p its numbers after the width of a
// line, w half that width or the disk's radius: a wire, segment by
// segment; a dot, a point of its radius.
static void wire_record(struct schv *sv, const struct page_reader *pr, int wire,
			const char *p, double w)
{
	char *end = NULL;
	double q[2];
	double r[2];
	int k = 0;

	while (k < 2 && (q[k] = strtod(p, &end), end != p)) {
		p = end;
		k++;
	}
	if (k < 2) {
		return;
	}
	do {
		struct hit h;

		r[0] = q[0];
		r[1] = q[1];
		if (wire) {
			r[0] = strtod(p, &end);
			if (end == p) {
				break;
			}
			p = end;
			r[1] = strtod(p, &end);
			p = end;
		}
		h.a[0] = q[0];
		h.a[1] = q[1];
		h.b[0] = r[0];
		h.b[1] = r[1];
		h.r = w;
		h.net = pr->net;
		h.page = pr->pg;
		add_hit(sv, &h);
		q[0] = r[0];
		q[1] = r[1];
	} while (wire);
}

// A wire record of a net: wire FILE:LINE END END TEXT.
static void join_record(struct schv *sv, const struct page_reader *pr,
			const char *line)
{
	char *s = xstrdup(line + strlen("wire "));
	char *save = s;
	struct wire wr;

	memset(&wr, 0, sizeof wr);
	wr.where = token(&save, " ");
	wr.end[0] = token(&save, " ");
	wr.end[1] = token(&save, " ");
	if (!wr.end[1]) {
		free(s);
		return;
	}
	wr.text = save;
	wr.page = pr->pg;
	wr.net = pr->net;
	wr.w = pr->w;
	sv->wires = grow(sv->wires, (sv->nwires + 1) * sizeof *sv->wires);
	sv->wires[sv->nwires++] = wr;
}

// A path record: the points of the wire just before, of this page.
static void path_record(struct schv *sv, const struct page_reader *pr,
			const char *line)
{
	struct wire *wr =
		sv->nwires > pr->first_wire ? &sv->wires[sv->nwires - 1] : NULL;
	const char *p = line + strlen("path ");
	char *end = NULL;
	double v = NAN;
	double *xy = NULL;
	size_t k = 0;

	if (!wr || wr->n) {
		return;
	}
	xy = wr->xy;
	for (; (v = strtod(p, &end)), end != p; k++) {
		if (k % 2 == 0) {
			xy = grow(xy, (k + 2) * sizeof *xy);
		}
		xy[k] = v;
		p = end;
	}
	wr->xy = xy;
	wr->n = k / 2; // Whole points alone.
}

// A pin's end at (x, y), of the net of the wire of the page that ends
// there.
static void pin_end(struct schv *sv, const struct page_reader *pr, double x,
		    double y)
{
	for (size_t i = pr->first; i < sv->nhits; i++) {
		if (sv->hits[i].r >= 0 &&
		    (hypot(sv->hits[i].a[0] - x, sv->hits[i].a[1] - y) <
			     PIN_TOL ||
		     hypot(sv->hits[i].b[0] - x, sv->hits[i].b[1] - y) <
			     PIN_TOL)) {
			struct hit h = {
				{ x, y }, { x, y }, 0, sv->hits[i].net, pr->pg
			};

			add_hit(sv, &h);
			break;
		}
	}
}

// What a line, poly or disk record draws into the box of the net's
// bracket.
static void body_record(struct page_reader *pr, const char *line)
{
	const char *p = strchr(line, ' ');
	char *end = NULL;
	double v[3] = { 0, 0, 0 };
	double hw = 0;

	if (!p) {
		return;
	}
	if (starts(line, "disk ")) {
		if (scan(&p, "%lf %lf %lf", &v[0], &v[1], &v[2]) == 3) {
			grow_box(pr->body, v[0], v[1], v[2]);
		}
		return;
	}
	if (starts(line, "line ")) {
		hw = strtod(p, &end) / 2;
		p = end;
	} else if (!starts(line, "poly ")) {
		return;
	}
	for (;;) {
		v[0] = strtod(p, &end);
		if (end == p) {
			return;
		}
		p = end;
		v[1] = strtod(p, &end);
		if (end == p) {
			return;
		}
		p = end;
		grow_box(pr->body, v[0], v[1], hw);
	}
}

// A line of the page that is not a span.
static void page_record(struct schv *sv, struct page_reader *pr, char *line)
{
	const char *r = line;
	double v[RECORD_NUMS];
	char t[SPAN_LEN];
	double x = NAN;
	double y = NAN;

	if (starts(line, "note ") || starts(line, "layout ")) {
		note_record(sv, line, pr->pg);
	}
	if (starts(line, "about ")) {
		about_record(sv, line);
	}
	if (starts(line, "flag ")) {
		flag_record(sv, line, pr);
	}
	pr->nsp = 0;
	if (starts(line, "net") && (!line[3] || line[3] == ' ')) {
		pr->net = line[3] ? vg_net_record(&sv->vg, line + 4) : -1;
		empty_box(pr->body);
		return;
	}
	if (pr->net >= 0) {
		body_record(pr, line);
	}
	if (pr->net >= 0 && starts(line, "wire ")) {
		join_record(sv, pr, line);
		return;
	}
	if (starts(line, "path ")) {
		path_record(sv, pr, line);
		return;
	}
	if (pr->net >= 0 && scan(&r, "line %lf %lf %lf %lf %lf", &v[0], &v[1],
				 &v[2], &v[3], &v[4]) == WIRE_FIELDS) {
		char *end = NULL;
		double w = strtod(line + strlen("line "), &end) / 2;

		pr->w = 2 * w;
		wire_record(sv, pr, 1, end, w);
		return;
	}
	r = line;
	if (pr->net >= 0 &&
	    scan(&r, "disk %lf %lf %lf", &v[1], &v[2], &v[0]) == 3) {
		wire_record(sv, pr, 0, line + strlen("disk "), v[0]);
		return;
	}
	r = line;
	if (scan(&r, "pin %63s %lf %lf", t, &x, &y) == 3) {
		pin_end(sv, pr, x, y);
	}
}

// The records of a label of a part: a label record opens it (an item
// of the page, of no text yet) and the text records after it are its,
// up to the next label record or the end of the part.
static void label_item(struct schv *sv, struct page_reader *pr,
		       const char *line)
{
	struct item *it = NULL;
	char kind[4];
	int n = 0;

	if (starts(line, "part") && (!line[4] || line[4] == ' ')) {
		const char *r = line + strlen("part");
		char name[LINE_LEN];

		pr->label = -1;
		pr->part = sscanf(r, "%4095s", name) == 1 ?
				   vg_part(&sv->vg, name) :
				   -1;
		return;
	}
	if (pr->part >= 0 && starts(line, "label ") &&
	    sscanf(line, "label %3s %*f %*f %*s %n", kind, &n) == 1 && n &&
	    line[n] && (!strcmp(kind, "ref") || !strcmp(kind, "val"))) {
		sv->items =
			grow(sv->items, (sv->nitems + 1) * sizeof *sv->items);
		it = &sv->items[sv->nitems];
		memset(it, 0, sizeof *it);
		it->page = pr->pg;
		it->src = xstrdup(line + n);
		it->rec = xstrdup("");
		it->label = kind[0] == 'r' ? LABEL_REF : LABEL_VAL;
		it->part = pr->part;
		empty_box(it->b);
		pr->label = (long)sv->nitems++;
		return;
	}
	if (pr->label >= 0 && starts(line, "text ")) {
		double b[4];
		double size = NAN;
		size_t had = 0;

		it = &sv->items[pr->label];
		if (!text_box(line, b, &size)) {
			return;
		}
		had = strlen(it->rec);
		it->rec = grow(it->rec, had + strlen(line) + 2);
		(void)sprintf(it->rec + had, "%s%s", had ? "\n" : "", line);
		grow_box(it->b, b[0], b[1], 0);
		grow_box(it->b, b[2], b[3], 0);
	}
}

// A text record in a source bracket: an item of the page.
static void text_item(struct schv *sv, const struct page_reader *pr,
		      const char *line)
{
	struct item *it = NULL;
	double size = NAN;
	double b[4];

	if (!text_box(line, b, &size)) {
		return;
	}
	sv->items = grow(sv->items, (sv->nitems + 1) * sizeof *sv->items);
	it = &sv->items[sv->nitems++];
	it->page = pr->pg;
	it->src = xstrdup(pr->src);
	it->rec = xstrdup(line);
	memcpy(it->b, b, sizeof it->b);
	it->label = 0;
	it->part = -1;
}

// Reads what a click finds on page pg of the text buf: the flags and
// their texts' spans (the text records just before a flag record are
// its), and the wires, dots and pin ends of the nets, a pin by the wire
// that meets it.
static void read_page(struct schv *sv, size_t pg, const char *buf, size_t len)
{
	struct page_reader pr;

	memset(&pr, 0, sizeof pr);
	pr.pg = pg;
	pr.net = -1;
	pr.part = -1;
	pr.label = -1;
	empty_box(pr.body);
	pr.first = sv->nhits;
	pr.first_wire = sv->nwires;
	for (const char *l = buf; l && l < buf + len;) {
		const char *e = memchr(l, '\n', (size_t)(buf + len - l));
		size_t n = e ? (size_t)(e - l) : (size_t)(buf + len - l);
		char line[LINE_LEN];

		n = n < sizeof line - 1 ? n : sizeof line - 1;
		memcpy(line, l, n);
		line[n] = 0;
		l = e ? e + 1 : NULL;
		if (starts(line, "source")) {
			(void)snprintf(pr.src, sizeof pr.src, "%.*s",
				       (int)sizeof pr.src - 1,
				       line[strlen("source")] == ' ' ?
					       line + strlen("source ") :
					       "");
		} else if (*pr.src && starts(line, "text ")) {
			text_item(sv, &pr, line);
		} else {
			label_item(sv, &pr, line);
		}
		if (!span_record(&pr, line)) {
			page_record(sv, &pr, line);
		} else if (pr.net >= 0) {
			const double *b = pr.sp[pr.nsp - 1].b;
			struct hit h = {
				{ b[0], b[1] }, { b[2], b[3] }, -1, pr.net, pg
			};

			add_hit(sv, &h);
		}
	}
}

// The badge of a note: its box with an N in it, an L of a layout note.
static void badge(FILE *out, const struct note *nt)
{
	double h = SCH_NOTE_BOX / 2;

	// An error of a write shows as the file is read back.
	(void)fprintf(out,
		      "line 0.6 %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f "
		      "%.3f %.3f\n",
		      nt->x - h, nt->y - h, nt->x + h, nt->y - h, nt->x + h,
		      nt->y + h, nt->x - h, nt->y + h, nt->x - h, nt->y - h);
	(void)fprintf(out, "text %.3f 0 1 %.3f %.3f %c\n", SCH_NOTE_BOX / 2,
		      nt->x, nt->y - (SCH_NOTE_BOX / 4),
		      nt->layout ? 'L' : 'N');
}

// The boxes of the notes of page pg, each with an N or an L in it, into
// a file of their own.
static void note_boxes(struct schv *sv, size_t pg)
{
	FILE *out = tmpfile();
	size_t n = 0;

	sv->note_files = (struct vg_file **)grow(
		(void *)sv->note_files, (pg + 1) * sizeof *sv->note_files);
	if (!out) {
		fail("cannot make a temporary file", errno);
	}
	sv->note_files[pg] = NULL;
	for (size_t i = 0; i < sv->nnotes; i++) {
		const struct note *nt = &sv->notes[i];

		if (nt->page == pg) {
			badge(out, nt);
			n++;
		}
	}
	rewind_text(out);
	if (n) {
		sv->note_files[pg] = calloc(1, sizeof **sv->note_files);
		if (!sv->note_files[pg]) {
			fail("out of memory", 0);
		}
		vg_load_stream(&sv->vg, sv->note_files[pg], out, 0);
	}
	(void)fclose(out);
}

// The number of the page of the text buf: of its page record, page W H
// N, or else its place.
static int page_number(const struct schv *sv, const char *buf)
{
	const char *pg = starts(buf, "page ") ? buf : strstr(buf, "\npage ");
	int w = 0;
	int h = 0;
	int num = 0;

	pg = pg && *pg == '\n' ? pg + 1 : pg;
	return pg && scan(&pg, "page %d %d %d", &w, &h, &num) == 3 ?
		       num :
		       (int)sv->npages + 1;
}

// Takes the text buf of a page, len long and a NUL after, as the next
// page.
static void add_page(struct schv *sv, const char *buf, size_t len)
{
	FILE *m = text_stream(buf, len);

	sv->pages = (struct vg_file **)grow(
		(void *)sv->pages, (sv->npages + 1) * sizeof *sv->pages);
	sv->numbers = grow(sv->numbers, (sv->npages + 1) * sizeof *sv->numbers);
	if (!m) {
		fail("cannot read a page from memory", errno);
	}
	sv->pages[sv->npages] = calloc(1, sizeof **sv->pages);
	if (!sv->pages[sv->npages]) {
		fail("out of memory", 0);
	}
	vg_load_stream(&sv->vg, sv->pages[sv->npages], m, 0);
	(void)fclose(m);
	read_page(sv, sv->npages, buf, len);
	note_boxes(sv, sv->npages);
	sv->numbers[sv->npages] = page_number(sv, buf);
	sv->pages[sv->npages]->page = sv->numbers[sv->npages];
	sv->npages++;
}

// Reads the file, from in, a page from each page record to the next.
static void load(struct schv *sv, FILE *in)
{
	char *line = NULL;
	char *buf = NULL;
	size_t cap = 0;
	size_t len = 0;
	size_t bcap = 0;
	int paged = 0;

	vg_items_clear(&sv->vg); // Of the wires and texts read before.
	lit_drop(sv);
	sv->npages = 0;
	sv->nflags = 0;
	sv->nhits = 0;
	for (size_t i = 0; i < sv->nwires; i++) {
		free(sv->wires[i].where);
		free(sv->wires[i].xy);
	}
	sv->nwires = 0;
	for (size_t i = 0; i < sv->nitems; i++) {
		free(sv->items[i].src);
		free(sv->items[i].rec);
	}
	sv->nitems = 0;
	for (size_t i = 0; i < sv->nnotes; i++) {
		free(sv->notes[i].text);
	}
	sv->nnotes = 0;
	for (size_t i = 0; i < sv->nabouts; i++) {
		free(sv->abouts[i].group);
		free(sv->abouts[i].part);
	}
	sv->nabouts = 0;
	sv->hover = -1;
	sv->vg.unknown = 0;
	for (int more = 1; more;) {
		long n = get_line(&line, &cap, in);

		more = n > 0;
		// A page ends at the next page record; what comes before the
		// first is the first page's.
		if ((!more || (starts(line, "page ") && paged)) && len) {
			add_page(sv, buf, len);
			len = 0;
			paged = 0;
		}
		if (more && starts(line, "page ")) {
			paged = 1;
		}
		if (more) {
			if (len + (size_t)n + 1 > bcap) {
				bcap = 2 * (len + (size_t)n + 1);
				buf = grow(buf, bcap);
			}
			memcpy(buf + len, line, (size_t)n);
			len += (size_t)n;
			buf[len] = 0; // For finding its page record.
		}
	}
	free(line);
	free(buf);
	vg_unknown(&sv->vg, sv->path);
	if (!sv->npages) {
		(void)fprintf(stderr, "schview: %s has nothing to show\n",
			      sv->path);
		exit(2);
	}
	if (sv->now >= sv->npages) {
		sv->now = 0;
	}
}

// Whether page p draws anything of net n (a wire, a dot, a flag).
static int page_has(const struct schv *sv, size_t p, int n)
{
	for (size_t r = 0; r < sv->pages[p]->nrun; r++) {
		if (sv->pages[p]->run[r].net == n) {
			return 1;
		}
	}
	return 0;
}

// The page of net n: the page shown, if it has it, else the first that
// has it, else the page shown.
static size_t net_page(const struct schv *sv, int n)
{
	for (size_t p = 0;
	     n >= 0 && !page_has(sv, sv->now, n) && p < sv->npages; p++) {
		if (page_has(sv, p, n)) {
			return p;
		}
	}
	return sv->now;
}

// "net NAME", "add net NAME": the net added to the selection, and,
// selected alone, its page shown (net_page).
static void net(struct vg *vg, const char *name)
{
	struct schv *sv = vg->user;
	int n = vg_net_find(&sv->vg, name);

	net_put(sv, n, -1, -1, 0);
	if (n >= 0 && vg_alone(vg)) {
		turn(sv, net_page(sv, n));
	}
}

// The box of the nets and texts selected on the page shown, for c.
static void own_box(const struct vg *vg, double b[4])
{
	const struct schv *sv = vg->user;

	for (size_t i = 0; i < vg->nitem; i++) {
		const struct vg_item *it = &vg->item[i];
		const struct item *t = &sv->items[it->a];

		if (it->kind == ITEM_NET) {
			vg_net_box(sv->pages[sv->now], (int)it->a, b);
		} else if (t->page == sv->now) {
			b[0] = fmin(b[0], t->b[0]);
			b[1] = fmin(b[1], t->b[1]);
			b[2] = fmax(b[2], t->b[2]);
			b[3] = fmax(b[3], t->b[3]);
		}
	}
}

// The name of the net selected alone, NULL for none.
static const char *net_of(const struct vg *vg)
{
	return vg_alone(vg) && vg->item[0].kind == ITEM_NET ? vg->item[0].name :
							      NULL;
}

// The page shown; with p 0 or more, page p shown first, the view to be
// set (the end of a search), whatever is selected.
static long page(struct vg *vg, long p)
{
	struct schv *sv = vg->user;

	if (p >= 0 && (size_t)p < sv->npages) {
		turn(sv, (size_t)p);
		sv->shown = sv->vg.sel;
	}
	return (long)sv->now;
}

// The page shown, by its number, as "page N" turns to it.
static void where(const struct vg *vg, char *s, size_t n)
{
	const struct schv *sv = vg->user;

	if (sv->now < sv->npages) {
		(void)snprintf(s, n, "page %d", sv->numbers[sv->now]);
	}
}

// Whether the file is of the page shown: a box selects on it alone.
static int shows(struct vg *vg, const struct vg_file *f)
{
	struct schv *sv = vg->user;

	return f == sv->pages[sv->now];
}

// The name a part statement of the board places, in st (a statement,
// its lines joined), after the names placed before.
static void part_statement(struct schv *sv, const char *st)
{
	char *name = NULL;
	size_t n = 0;

	st += strspn(st, " \t");
	if (strncmp(st, "part", strlen("part")) != 0 ||
	    (st[strlen("part")] != ' ' && st[strlen("part")] != '\t')) {
		return;
	}
	st += strlen("part");
	st += strspn(st, " \t");
	sv->names = grow(sv->names, sv->nnames + strlen(st) + 1);
	name = sv->names + sv->nnames;
	if (*st == '"') {
		// A quote in a quoted word doubled.
		for (st++; *st && (*st != '"' || st[1] == '"'); st++) {
			st += *st == '"';
			name[n++] = *st;
		}
	} else {
		n = strcspn(st, " \t\r\n#");
		memcpy(name, st, n);
	}
	name[n] = 0;
	if (n) {
		sv->nnames += n + 1;
		sv->nplaced++;
	}
}

// The names the part statements of the board of -p place, read anew
// (pcb(5): a line that ends in a backslash goes on on the next); a
// board that cannot be read is told, and no part is unplaced.
static void read_board(struct schv *sv)
{
	FILE *in = NULL;
	char *line = NULL;
	char *st = NULL;
	size_t cap = 0;
	size_t len = 0;
	long n = 0;

	sv->nnames = 0;
	sv->nplaced = 0;
	sv->board_read = 0;
	if (!sv->board) {
		return;
	}
	in = fopen(sv->board, "r");
	if (!in) {
		int e = errno;
		char what[SRC_LEN];

		(void)snprintf(what, sizeof what, "cannot read %s", sv->board);
		failed(what, e);
		return;
	}
	while ((n = get_line(&line, &cap, in)) >= 0) {
		size_t k = (size_t)n;
		int more = 0;

		while (k && (line[k - 1] == '\n' || line[k - 1] == '\r')) {
			k--;
		}
		more = k && line[k - 1] == '\\';
		k -= (size_t)more;
		st = grow(st, len + k + 2);
		memcpy(st + len, line, k);
		len += k;
		st[len] = 0;
		if (more) {
			st[len++] = ' ';
			st[len] = 0;
			continue;
		}
		part_statement(sv, st);
		len = 0;
	}
	if (len) {
		part_statement(sv, st);
	}
	free(st);
	free(line);
	(void)fclose(in);
	sv->placed = (const char **)grow(
		(void *)sv->placed, (sv->nplaced + 1) * sizeof *sv->placed);
	for (size_t i = 0, at = 0; i < sv->nplaced; i++) {
		sv->placed[i] = sv->names + at;
		at += strlen(sv->names + at) + 1;
	}
	qsort(sv->placed, sv->nplaced, sizeof *sv->placed, by_name);
	sv->board_read = 1;
}

// Reads the file anew; one that cannot be read (gone, unreadable or
// empty) leaves the pages as they were, and says why in the window.
static void reload(struct vg *vg)
{
	struct schv *sv = vg->user;
	FILE *in = NULL;
	char *buf = NULL;

	if (!vg_snapshot(vg, sv->path, &in, &buf)) {
		return;
	}
	*vg->trouble = 0;
	for (size_t p = 0; p < sv->npages; p++) {
		vg_free(&sv->vg, sv->pages[p]);
		free(sv->pages[p]);
		if (sv->note_files[p]) {
			vg_free(&sv->vg, sv->note_files[p]);
			free(sv->note_files[p]);
		}
	}
	sv->badge_of = -2; // The notes are new: the badge open is made anew.
	read_board(sv);
	load(sv, in);
	(void)fclose(in);
	free(buf);
	if (sv->now < sv->npages) {
		vg_box(&sv->vg, sv->pages[sv->now]->box);
	}
}

// The text of the part of e, all its lines, as the part is turned by on,
// its body to c: upright, as a block on the side schdraw puts it; placed
// by the source, its middle turned with the part.
static void label_turn(const struct vg_file *f, const struct vg_elem *e,
		       const struct vg_turn *on, const double c[4],
		       struct vg_turn *to)
{
	const char *sides = f->place[e->piece].sides;
	char side = sides[0] == '-' ? '-' : sides[on->q & 3];
	int just = side == 'r' ? 0 : side == 'l' ? 2 : 1;
	double u[4] = { FAR, FAR, -FAR, -FAR }; // Of all the lines.
	double h = 0;
	double x = side == 'r' ? c[2] + SCH_GAP :
		   side == 'l' ? c[0] - SCH_GAP :
				 (c[0] + c[2]) / 2;
	double y = 0;

	for (size_t i = 0; i < f->nelem; i++) {
		const struct vg_elem *t = &f->elem[i];

		if (t->piece == e->piece && t->label && t->size > 0) {
			double left = t->x - (t->just * t->w / 2);

			u[0] = fmin(u[0], left);
			u[1] = fmin(u[1], t->y - SCH_DESCENT);
			u[2] = fmax(u[2], left + t->w);
			u[3] = fmax(u[3], t->y + t->size);
		}
	}
	to->q = 0;
	if (side == '-') {
		const double p[2] = { (u[0] + u[2]) / 2, (u[1] + u[3]) / 2 };

		memcpy(to->o, p, sizeof p);
		vg_turned(on, p, to->t);
		return;
	}
	h = u[3] - u[1];
	y = side == 'u' ? c[3] + SCH_GAP + h :
	    side == 'd' ? c[1] - SCH_GAP :
			  ((c[1] + c[3]) / 2) + (h / 2);
	to->o[0] = to->o[1] = 0;
	to->t[0] = x - (just * e->w / 2) - (e->x - (e->just * e->w / 2));
	to->t[1] = y - u[3];
}

// The number e of a pin, the body from b, as the part is turned by on:
// upright by its lead, as schdraw puts it.
static void number_turn(const struct vg_elem *e, const struct vg_turn *on,
			const double b[4], const double mid[2],
			struct vg_turn *to)
{
	// How far the pin's end stands out of each side, right first.
	const double out[4] = { e->pin[0] - b[2], e->pin[1] - b[3],
				b[0] - e->pin[0], b[1] - e->pin[1] };
	double end[2];
	double half = 0;
	double was = 0;
	double d = SCH_NUM_ALONG;
	double x = 0;
	double y = 0;
	int way = 0;

	for (int i = 1; i < 4; i++) {
		way = out[i] > out[way] ? i : way;
	}
	was = way % 2 ? fabs(mid[1] - e->pin[1]) : fabs(mid[0] - e->pin[0]);
	vg_turned(on, e->pin, end);
	half = ((way + on->q) % 2 ? e->size : e->w) / 2;
	if (out[way] > 0) {
		d = fmin(d, out[way] - SCH_NUM_CLEAR - half);
	}
	if (was > SCH_NUM_ALONG + PIN_TOL) { // Clear of an nc mark.
		d = fmax(d, was);
	}
	way = (way + on->q) % 4;
	if (way % 2) {
		x = end[0] + SCH_NUM_RIGHT;
		y = end[1] + (way == 1 ? -d : d) - half;
	} else {
		x = end[0] + (way == 2 ? d : -d) - half;
		y = end[1] + SCH_NUM_OFF;
	}
	to->q = 0;
	to->o[0] = to->o[1] = 0;
	to->t[0] = x - (e->x - (e->just * e->w / 2));
	to->t[1] = y - e->y;
}

// How a text of a part shows as the part is turned by a move, near as
// schdraw draws it: the part's own on its side, a pin's number by its
// lead, its name in the body turned, never upside down.
static int text_turn(const struct vg_file *f, const struct vg_elem *e,
		     const struct vg_turn *on, struct vg_turn *to)
{
	const struct vg_place_rec *p = NULL;
	double b[4];
	double c[4];
	double q[2];
	double mid[2];
	double along = e->w * (1 - e->just) / 2;
	int up = e->angle > 1; // Reading upward.

	if (e->piece < 0) {
		return 0;
	}
	p = &f->place[e->piece];
	for (int i = 0; i < 4; i++) {
		b[i] = p->box[i] + (i < 2 ? SCH_NAME_PAD : -SCH_NAME_PAD);
	}
	vg_turned(on, b, c);
	vg_turned(on, b + 2, q);
	for (int i = 0; i < 2; i++) {
		double t = c[i];

		c[i] = fmin(t, q[i]);
		c[i + 2] = fmax(t, q[i]);
	}
	if (e->label) {
		label_turn(f, e, on, c, to);
		return 1;
	}
	mid[0] = e->x + (up ? -e->size / 2 : along);
	mid[1] = e->y + (up ? along : e->size / 2);
	if (fabs(e->size - SCH_NUM_TEXT) < PIN_TOL) {
		number_turn(e, on, b, mid, to);
		return 1;
	}
	to->q = (on->q + ((up + on->q) % 4 >= 2 ? 2 : 0)) % 4;
	memcpy(to->o, mid, sizeof mid);
	vg_turned(on, mid, to->t);
	return 1;
}

int main(int argc, char **argv)
{
	static const struct vg_viewer v = { .name = "schview",
					    .help = help,
					    .untested_ink = amber,
					    .untested_ink_light = dark_amber,
					    .draw = draw,
					    .pick = pick,
					    .overlay = overlay,
					    .key = key,
					    .command = command,
					    .click = click,
					    .move = move,
					    .reload = reload,
					    .net = net,
					    .own_box = own_box,
					    .fit_least = FIT_LEAST,
					    .page = page,
					    .net_of = net_of,
					    .toggle = toggle,
					    .add_click = toggle,
					    .box = box_items,
					    .tell = tell,
					    .item_free = item_free,
					    .where = where,
					    .under = under,
					    .places = 3,
					    .move_unit = SCH_GRID,
					    .move_step = 1,
					    .text_turn = text_turn,
					    .text_of = text_of,
					    .ruler = VG_RULER_PT,
					    .group_at = group_at,
					    .shows = shows,
					    .seek = seek };
	static const double nothing[4] = { 0, 0, 1, 1 };
	struct schv ctx;
	FILE *in = NULL;
	char *buf = NULL;
	int i = 0;

	memset(&ctx, 0, sizeof ctx);
	vg_setup(&ctx.vg, &ctx);
	ctx.typing = -1;
	ctx.hover = -1;
	ctx.px = -1;
	ctx.py = -1;
	ctx.badge_of = -1;
	ctx.shown = -1;
	// -p BOARD taken out of the options, before vg_start reads the rest.
	i = 1;
	for (int a = 1; a < argc; a++) {
		if (argv[a][0] == '-' && a + 1 < argc &&
		    !strcmp(argv[a], "-p")) {
			ctx.board = argv[++a];
			continue;
		}
		argv[i++] = argv[a];
		if (argv[a][0] != '-') {
			while (++a < argc) {
				argv[i++] = argv[a];
			}
		} else if (a + 1 < argc &&
			   (!strcmp(argv[a], "-s") || !strcmp(argv[a], "-n") ||
			    !strcmp(argv[a], "-name"))) {
			argv[i++] = argv[++a];
		}
	}
	argv[i] = NULL;
	argc = i;
	read_board(&ctx);
	i = vg_start(&ctx.vg, argc, argv, &v);
	vg_view_path(&ctx.vg);
	view_load(&ctx.vg);

	ctx.vg.solid = 1; // A line thinner than a pixel stays a pixel, whole,
	ctx.vg.fit = 1; // and lines and characters fall on whole pixels.
	ctx.vg.fill = 1; // Fitted, the frame of the sheet meets the window.
	ctx.path = argv[i];
	ctx.vg.paths = (const char *const *)&ctx.path;
	ctx.vg.npaths = 1;
	// A file not there yet (or not whole) is waited for: a page of
	// nothing until it is.
	ctx.vg.waiting = 1;
	if (vg_snapshot(&ctx.vg, ctx.path, &in, &buf)) {
		ctx.vg.waiting = 0;
	} else {
		in = text_stream("#\n", 2);
		if (!in) {
			fail("cannot make a temporary file", errno);
		}
	}
	load(&ctx, in);
	(void)fclose(in);
	free(buf);
	vg_loop(&ctx.vg, ctx.vg.waiting ? nothing : ctx.pages[ctx.now]->box);
	return 0;
}
