// SPDX-License-Identifier: GPL-3.0-only
// pcbview.c -- Show the layers of a board in a window
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: pcbview [-s FILE] [-n FILE] [-S SHEET] [-L DIR]... [-f NAME=VALUE]...
//                LAYER.vec...
//
// Shows the vec(5) files in an X11 window by OpenGL (vecgl.h), the
// first underneath, in the colors of KiCad's default theme; each file's
// layer comes from its layer record, by KiCad's name of it (F.Cu,
// In1.Cu, F.Silkscreen, Edge.Cuts, ...), as pcbvec and gbrvec write it.  It
// opens fitted to all the layers; the wheel zooms, the right button
// drags, the left button drags a box that selects, the middle button a
// ruler (vecgl.h): dx, dy, length and angle as the board is seen, shown
// while it is held and printed when let go.  A
// click within 3 pixels of the box of an element of a part on
// a layer shown (a pad, its silk), or in its courtyard or within 3
// pixels of its outline, selects the part, of the smallest such
// element, prints "select NAME", and draws it
// brightened as KiCad does; a click on none clears it here alone.  A
// click on a via or a track selects it alone, before any part, and
// one on the copper of a zone (no track, via or element of a part there,
// a courtyard's inside too) the zone, each brightened, its net in the
// corner, and prints "net NAME"; with Ctrl, a click on any of them or
// on a pad of a pin selects its net whole instead, with Ctrl and Shift
// adds it to the selection.  Before the part,
// out of the pads of its pins, a click on an item of a silkscreen shown
// (the strokes of a text or silk statement, its vec(5) source bracket,
// or a line of a footprint's) selects it alone, brightened, and prints
// "silk LAYER FILE:LINE" or "silk LAYER NAME FOOTPRINT".  A click on
// a designator (its strokes first of all, or its box before the part)
// selects it alone and prints "select NAME" and "ref LAYER FILE:LINE
// NAME REF" (- for no ref statement).  A click
// with Shift (or with Ctrl off the copper) takes what a click there
// selects in or out of the selection, the rest kept (of a track, a
// segment), and a box takes the parts it holds, or
// with none the items of one kind it holds, the first there of tracks,
// vias, zones (in a window) and silk items of the board's statements,
// but with Shift the parts and the items of every kind;
// a selection of more than one prints "select", "add NAME"
// of each part, then each other item as a click on it prints it, a
// net's "net NAME" as "add net NAME" (vecgl.h).  Where parts
// of both sides of the board are, a click or a box takes the side's seen, or
// the other's if a layer of it (F.* the top, B.* the bottom) was raised
// by a layer key with Shift above any raised of the side seen; of the
// other side only if none is there.  A click (with Shift or Ctrl
// too) takes first what the layers raised by a layer key with Shift
// hold, the last raised first, by the order above on those alone, and
// only where none holds anything by that order on all.  PageDown shows the board from below, PageUp from
// above (at first): from below mirrored left for right about the middle
// of the view, the layers of a side or of copper in the reverse of the
// files' order among their places (the holes and the edge in theirs),
// the names of the copper read from below, and "bottom" right of the
// bar.  R turns the view a quarter counterclockwise ("rotate"; "rotate
// 0", 90, 180 or 270 turns it so far from as read), the names of the
// copper upright still.  The
// keys t and b show or hide the top and bottom copper, 1 to 9 the inner
// layers, y the courtyards, s and k the top and bottom silkscreen, h the
// solder mask, p the
// paste, e the edge, d the holes, f the fabrication drawing (hidden at
// first, and of the box Space fits only while shown);
// a shows all and A hides all; 0 shows the layer on top alone, the
// edge and the holes aside and kept as they were, and again the layers
// as they were before it, whatever was shown or hidden between; a layer
// key with Shift (T, B, S, K, H,
// P, Y, E, D, and ! to ( for 1 to 9) moves that layer on top of the others,
// shown, the others keeping their order; z draws the zones filled or as
// outlines (outlines at first), each zone polygon edged either way by
// its outline and short hatch marks inside it, as KiCad's; r shows the
// side seen as the board is made (realistic, in the colors of KiCad's
// 3D viewer; its copper raised above the holes drawn whole over them,
// the silkscreen still over it), and again the layers, each view with its own layers shown
// and hidden and its own zones filled or outlined; Esc clears the part and the track
// selected; l shows or hides the bar of the layers at the top left, whose keys do
// as clicked and are named as the pointer passes; c, C, Space, ? and q
// are vecgl's.  With -S the sheet of the board's drawing stands round
// it, as vecps -b -s SHEET prints a page, its logo from -L, its fields
// from -f (sheet_make); Space still fits the layers, Shift+Space (and
// "fit sheet") the sheet.  The window's title is the directory of the files.  Commands come on stdin, a line each: those of vecgl, "net NAME" and
// "add net NAME" (the net brightened whole: its pads, tracks, vias and
// zones), and
// "layer top", "layer bottom", "layer N", "layer silk" (both),
// "layer topsilk", "layer bottomsilk", "layer edge", "layer drill",
// "layer fab", "layer all", "layer none", "courtyard", "zones fill",
// "zones outline", "bar", "view top", "view bottom", "rotate" and
// "rotate 0|90|180|270".
// The selection is kept in LAYER.vec.sel of the first file, or FILE
// (- none), as vecgl.h says: "view top" or "view bottom", then its
// lines.  The notes (o) are kept in LAYER.vec.notes, or -n FILE (-
// none), at a point of the board in mm on a side ("view top").  The
// state of the view (its side, turn, zoom and center, and each view's
// layers, zones and sheet) is kept beside the notes, .notes made .view,
// read at the start and written as it changes.
//
// The opaque layers are drawn from the top down at depths, so a pixel is
// drawn about once; of each, its runs alike in polarity from the last
// group to the first, each where the stencil is not yet set, setting it:
// a dark one in its color, a clear one only into the stencil, so a clear
// record erases what came before it alone (a plane's clearances cut it
// and the zones before it, not the pads after).
#define GL_GLEXT_PROTOTYPES

#include "pcblayer.h"
#include "pcbsheet.h"
#include "stroke.h"
#include "util.h"
#include "vecgl.h"
#include <GL/gl.h>
#include <GL/glext.h>
#include <X11/X.h>
#include <X11/keysym.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *const help[] = {
	"right drag      move",
	"middle drag     measure: dx, dy, r, theta as seen; print them",
	"wheel           zoom",
	"click           select a part, print its name; on none, clear",
	"left drag right select the parts wholly inside (labels aside)",
	"left drag left  select the parts it touches (labels aside)",
	"Shift click     add what a click selects, or take it out",
	"Shift drag      add all the box holds: parts, tracks, vias, zones, silk",
	"click a field   of the part's box: copy its value (clipboard)",
	"click a track   select its segment there alone, print its net",
	"click a via     select it alone, print its net",
	"click silk      select a silk item alone, print its source",
	"Ctrl click cu   select the net of a pad, track, via or zone",
	"Ctrl Shift cu   add the net of a pad, track, via or zone",
	"click a zone    select it, print its net (filled; tracks, parts first)",
	"space           fit all",
	"Shift+space     fit the sheet (-S)",
	"F5              read the files again",
	"Esc             deselect parts, tracks, zones; hide this help",
	"t b             top, bottom copper on and off",
	"1 ... 9         inner layer N on and off",
	"Shift+layer key that layer on top (shown), the rest in order",
	"! ... (         the same for inner layer 1 to 9",
	"s k             top, bottom silkscreen on and off",
	"y e d           courtyards, edge, holes on and off",
	"h p             solder mask, paste on and off",
	"f               fabrication drawing on and off (at first off)",
	"z               zones filled or outlined (at first outlined; realistic filled)",
	"a A             all layers on, all off",
	"0               the layer on top alone; again, as before",
	"PageDown PageUp the board from below, from above",
	"r               realistic view: the side seen as made; again, back",
	"R               the view turned 90 degrees counterclockwise",
	"c               center the parts selected; centered: zoom in",
	"C               center the parts selected; centered: zoom out",
	"F               fit the view to the selection",
	"Alt+BackSpace   back to the view before the last search jump",
	"/ text Enter    find a part or a net by name; Esc: back",
	"n N             the next, the previous part found",
	"m               move the parts, texts selected, else what is here",
	"m, r Esc click  while moving: turn 90 degrees; give up; place",
	"o               a note here, for the notes file; on a note, it again",
	"l               the bar of the layers, on and off",
	"w               the sheet (-S) on and off, in the view showing",
	"bar             click a key: as the key; the pointer names it",
	"?               this help, on and off",
	"q               quit",
	NULL,
};

// The names on a layer of copper, as KiCad shows them once they can be
// read: of the pads (the number and the net), of the tracks (the net,
// along them) and of the vias (the net, across), each by the size of its text, a file of text for each
// size twice as large as the one before (NAMES of them, from 1/256 mm),
// so a frame draws only those large enough, and they go to the GPU once;
// a set for each side the board is seen from, each read from there.
enum {
	NAMES = 14,
	NAME_EXP = 8, // The first file's sizes from 2^-NAME_EXP mm.
	NET_LEN = 512, // Room for the text of the corner: a net and more.
	NET_NAME_LEN = 256, // Room for the name of a net, of its class, of
	CLASS_LEN = 64, // a pin, and of its number.
	PIN_LEN = 256,
	NUM_LEN = 64,
	SEG_GAP = 2, // The blanks before a segment in the line of a track.
	LAYER_LEN = 64, // Room for the name of a layer, and of a key.
	KEY_NAME_LEN = 64,
	NUMS = 512, // The numbers of a record read, the most.
	TRACK_LEAST = 5, // A track's numbers, the least: its width, two points.
	BAR_MAX = 21, // The keys of the bar, the most.
	KEY_MARGIN = 5, // The margin of a key's character, either side,
	KEY_TOP = 6, // and above its capital.
	NAME_MARGIN = 8, // The margin of a key's name in its box.
	ASCII_END = 128,
	SHEET_TEXT = 5, // The numbers of a text record.
	HALF_TURN = 180, // Degrees.
	QUARTER_TURN = 90,
	// The ways the board is seen, each with names of its own: from
	// above or below (4 apart), turned 0 to 3 quarter turns.
	VIEWS = 8
};
#define NONE_YET 1e300 // Beyond any box.
#define READ 5.0 // The capital height, in pixels, of text that can be read.
#define PI 3.14159265358979323846
#define RGB_MAX 255.0 // A component of a color, at full.
#define GRAY 0.5 // The color of a layer not known.
// KiCad's weights of red, green and blue in the brightness: of a color
// selected (its blue as KiCad has it), and of a key's color in the bar.
#define LUMA_R 0.299
#define LUMA_G 0.587
#define LUMA_B 0.117
#define LUMA_B_BAR 0.114
#define LIGHT 0.5 // A key's color this bright or less takes white text.
#define BRIGHT_LEAST 0.25 // The least factor of brightening.
#define BRIGHT_SAME 0.05 // A change of brightness this small is none,
#define DARKEN 0.8 // and the color darkened by this instead.
#define DARK_MOST 0.05 // A color this dark or darker is not brightened.
// The depths of the selected track and of the names within their
// layer's.
#define SEL_WITHIN 1.25
#define NAMES_WITHIN 1.5
#define HATCH_GAP 12.0 // Pixels between the hatch marks of a zone's edge,
#define HATCH_LEN 6.0 // and the length of each, inward at 45 degrees.
#define HATCH_REACH 3.0 // The views round the view a hatch is made for,
#define HATCH_SPILL 2.0 // and the pixels a line may show past its ends.
#define NAME_GROUND 0.1 // The gray of the box of a key's name.
// KiCad's names of a pad: upright if this much taller than wide; the
// heights of its number and net as a share of the side across, and of a
// name alone; their offsets across from the middle; the share of the
// side along they fill, the width of a text no less than TEXT_LEAST.
#define TALL 1.2
#define NUM_HEIGHT 0.29
#define NET_HEIGHT 0.22
#define ONE_HEIGHT 0.43
#define NUM_OFF 0.22
#define NET_OFF 0.2
#define ALONG_FILL 0.85
#define TEXT_LEAST 0.1
#define TRACK_ROOM 1.25 // A segment this many times its name long takes it.
// The angles of a text upright, a little past a quarter turn up.
#define UPRIGHT_MOST 90.001
#define UPRIGHT_LEAST (-89.999)
#define PAD_SLACK 1e-6 // Of the box of a pad, a point in it.
#define OVAL_NUMS 5 // Of a line of an oval pad: its width, its ends.
#define JOIN_TOL 1e-4 // Ends this near meet.
#define PIN_TOL 1e-3 // A pin this near the middle of a pad is its.
#define MM_PER_MIL 0.0254
#define VIA_HOLE 0.2 // A drill hole of this radius or less is a via's.
#define MOVE_STEP 0.01 // The step of a move (m), in mm.
#define FIT_LEAST 3.0 // The least margin of F, in mm.

// A track of a copper layer, as its file draws it: a line of a net out
// of any part, its points and width.
struct track {
	char net[NET_NAME_LEN], klass[CLASS_LEN]; // Its net, its class or "".
	double *xy, w;
	int n;
};

// A via of a copper layer, as its file draws it: a dark disk of a net
// out of any part and any zone, its center, diameter and net.
struct via {
	double x, y, d;
	char net[NET_NAME_LEN];
};

// A record of a layer's file that makes or clears the copper of its
// zones: a dark polygon, disk or line of a zone (kind 'p', 'd' or 'l'),
// or a clear one of anywhere (zone -1), which erases what came before
// it; its numbers and its box.
struct zrec {
	int zone, n;
	char kind;
	double *v, b[4];
};

// A zone of a layer: a zone ... end bracket of its file, of its net,
// its first record and the box of its dark ones.
struct zone {
	char net[NET_NAME_LEN];
	size_t first;
	double b[4];
};

struct names {
	struct vg_file pad[VIEWS][NAMES], track[VIEWS][NAMES]; // seen_as.
	// The records of those not yet read (names_file), NULL for none.
	char *pad_src[VIEWS][NAMES], *track_src[VIEWS][NAMES];
	struct track *tracks;
	size_t ntracks;
	struct pad *pads;
	size_t npads;
	struct via *vias;
	size_t nvias;
	struct zrec *zrecs; // The records of the zones, in the file's order.
	size_t nzrecs;
	struct zone *zones;
	size_t nzones;
	// The hatch of the zones' edges (zone_edges) as last made: its
	// buffer of nhatch points, at hatch_zoom, of what lies within the
	// box hatch_box.
	unsigned hatch_buf;
	int nhatch;
	double hatch_zoom, hatch_box[4];
};

// An item of a silkscreen a click selects: the source of a text or
// silk statement of the board (FILE:LINE), or the part of a line of a
// footprint's or of a designator (part, its name); its records, to draw
// it, and its strokes, each x0 y0 x1 y1 and half its width, n of them
// (a designator's are its source's); and the statement or designator in
// the layer's file (index into source, vecgl.h), -1 none.
struct silk_item {
	char *src;
	int part, statement;
	char *recs;
	double *seg;
	size_t n;
};

// A layer: its file, shown or not (and before the key 0), the key that
// shows it (0: always shown), its side (1 the top, a layer F.*, -1 the
// bottom, B.*, 0 neither), its color and opacity, its names (copper
// only), and its items (silkscreen only).  Shown, was and rank are
// of the view showing, the layers' or the realistic; oshown, owas and
// orank the same of the other, each view keeping its own; its name
// (its layer record's, "" none).
struct layer {
	struct vg_file f;
	char name[LAYER_LEN];
	int shown, was, key, side, oshown, owas;
	size_t rank; // Its place in the order of drawing, the highest on top.
	size_t orank;
	double rgba[4];
	struct names *names;
	struct silk_item *items;
	size_t nitems;
};

// The kinds of the items of the selection (vecgl.h), a the layer and b
// the index in it: a track, a via, a zone, an item of a silkscreen; and
// a net whole (a its index, vg_net; b 0).  A part, vgview's, is none of
// them: what hit returns for one.
enum { ITEM_TRACK, ITEM_VIA, ITEM_ZONE, ITEM_SILK, ITEM_NET, ITEM_PART };

// What the viewer keeps of an item: the file of a track's line, a via's
// disk or a silk item's strokes, or of a zone's copper and of what
// clears it, drawn brightened over its layer; of a net whole, its zones
// on each layer, a file a layer; of a track, the straight segment of it
// clicked (from point seg to the next, -1 none: the track whole) and its
// file, amber, and where its item's line has what it says of the
// segment, from head up to tail, the net before it, the track after it.
// Each segment selected of a track is an item.
struct own {
	struct vg_file f, sf;
	struct vg_file *netz;
	long seg;
	int head, tail;
};

// The board shown: the viewer; the layers, their files; whether the bar
// and the outline show, the layer key hovered, the layer drawn; the
// color of the names drawn; the rank above all: each Shift of a layer
// key gives its layers the next, so they go on top and the rest keep
// their order; the names of the vias, once for all the layers;
// whether the key 0 shows the layer on top alone; the nets selected
// whole, a flag a net (vg_net), nlit of them, and the parts the note
// under the pointer names (vg_note_names), a flag a part, nhint of
// them, both set as a frame begins and lit as the selection is; of
// each layer, its place in the order of the files seen from below (the
// layers of a side or of copper reversed among themselves, the others
// kept), and the layers by their ranks, as they are seen, from the
// lowest.
struct pcbv {
	struct vg vg;
	struct layer *ls;
	size_t nls;
	char **paths;
	int bar_on, outline, hover;
	const struct layer *now;
	const double *name_color;
	size_t ranks;
	struct vg_file via_names[VIEWS][NAMES];
	char *via_src[VIEWS][NAMES]; // As the names' pad_src.
	int solo;
	unsigned char *lit, *hint;
	size_t nlit, nhint;
	size_t *mirror, *order;
	// The realistic view (r) on; while it draws, the colors of the
	// layers plain (a part selected not brightened), and the bits of the
	// stencil past the first a layer is drawn where all are as in sref
	// (smask 0: anywhere).
	int real, plain;
	// The rank of the raised layers a click looks on alone (live), 0
	// for all those shown.
	size_t only;
	unsigned sref, smask;
	// Whether the other view shows the layer on top alone (solo), and
	// its zones as outlines (outline).
	int osolo, ooutline;
	// The sheet (-S, NULL none): its template, the libraries of its
	// logo (-L) and its fields (-f); the window it is laid round, of
	// the board and of the fabrication drawing but its blocks for
	// paper, and its fit (if fitted, sheet_fit; once a read); the
	// sheet laid, and as what (sheet_make; 0 none); the
	// text of the fabrication drawing as read (NULL none), its blocks
	// laid on the sheet with it.
	const char *sheet_path;
	struct pcb_sheet sheet;
	char **lib, **field;
	size_t nlib, nfield;
	double win[4];
	struct pcb_fit fit;
	int fitted;
	char *fab_text;
	size_t fab_len;
	struct vg_file sheet_f;
	int sheet_as;
	int sheet_on[2]; // The sheet shown (w), in the layers' view and the realistic.
};
static const double via_hole[3] = { 227 / 255.0, 183 / 255.0, 46 / 255.0 };
// Amber (#FFB000) for the segment clicked of a track selected.
static const double amber[4] = { 1, 0xb0 / 255.0, 0, 1 };

// Whether s starts with pre.
static int starts(const char *s, const char *pre)
{
	return !strncmp(s, pre, strlen(pre));
}

// KiCad's default colors, by the layer the file draws (its layer
// record): the key, color and opacity.  A file of no layer known is
// gray.
static void style(FILE *in, struct layer *l)
{
	const struct pcb_layer_look *t = NULL;
	char name[LAYER_LEN];

	vg_layer_stream(in, name, sizeof name);
	rewind(in);
	(void)snprintf(l->name, sizeof l->name, "%s", name);
	l->side = pcb_layer_side(name);
	t = pcb_layer_look(name);
	if (!t) {
		l->rgba[0] = l->rgba[1] = l->rgba[2] = GRAY;
		l->rgba[3] = 1;
		return;
	}
	l->key = t->key;
	l->rgba[0] = t->r / RGB_MAX;
	l->rgba[1] = t->g / RGB_MAX;
	l->rgba[2] = t->b / RGB_MAX;
	l->rgba[3] = t->a;
	if (l->key == 'f') { // The fabrication drawing: hidden at first.
		l->shown = 0;
	}
}

// The runs drawn: a zone's outline only when the zones are outlines,
// its fill only else.
static int want(const struct vg *vg, const struct vg_run *r)
{
	const struct pcbv *pv = vg->user;

	return r->edge ? pv->outline : !(pv->outline && r->zone);
}

static int dark(const struct vg *vg, const struct vg_run *r)
{
	(void)vg;
	return r->dark;
}

// Whether part p (-1 none) is selected, or named by the note under
// the pointer.
static int picked(const struct pcbv *pv, int p)
{
	return vg_selected(&pv->vg, p) ||
	       (p >= 0 && (size_t)p < pv->nhint && pv->hint[p]);
}

// Whether net n (-1 none) is selected whole, or named by the note
// under the pointer.
static int whole(const struct pcbv *pv, int n)
{
	return n >= 0 && (size_t)n < pv->nlit && pv->lit[n];
}

// KiCad's color of a selected item: brightened by a factor that grows
// with the brightness, or where that changes little, darkened with its
// blue raised.
static void brighten(const double c[3], double s[3])
{
	double br = (c[0] * LUMA_R) + (c[1] * LUMA_G) + (c[2] * LUMA_B);
	double f = fmin(1, BRIGHT_LEAST + pow(br, 3));

	for (int i = 0; i < 3; i++) {
		s[i] = c[i] * (1 - f) + f;
	}
	if (fabs((s[0] * LUMA_R) + (s[1] * LUMA_G) + (s[2] * LUMA_B) - br) <
	    BRIGHT_SAME) {
		s[0] = c[0] * DARKEN;
		s[1] = c[1] * DARKEN;
		s[2] = c[2] * (1 - f) + f;
	}
}

// The color of a run: brightened for a selected part or of the net
// selected whole (its pads, tracks and vias; its zones are drawn
// apart), a via's hole's, or the layer's; opaque, a layer's opacity
// being the blend's (translucent).
static void color(struct vg *vg, const struct vg_run *r)
{
	struct pcbv *pv = vg->user;

	const double *c = r->via ? via_hole : pv->now->rgba;
	double s[3];
	double br = (c[0] * LUMA_R) + (c[1] * LUMA_G) + (c[2] * LUMA_B);
	int lit = !pv->plain &&
		  (picked(pv, r->part) || (whole(pv, r->net) && !r->zone));

	brighten(c, s);
	vg_color(&pv->vg, lit && br >= DARK_MOST ? s : c, 1);
}

// The color of the selected track: its layer's, brightened.
static void bright(struct vg *vg, const struct vg_run *r)
{
	struct pcbv *pv = vg->user;

	double s[3];

	(void)r;
	brighten(pv->now->rgba, s);
	vg_color(&pv->vg, s, 1);
}

// The color of the segment clicked of a track selected: amber.
static void seg_ink(struct vg *vg, const struct vg_run *r)
{
	(void)r;
	vg_color(vg, amber, 1);
}

// Ink drawn from now at opacity a, the blend's constant, and its soft
// edges as the coverage of the samples, not as opacity: each sample
// the stencil lets through takes the color once at a, so where strokes
// overlap, one's faint edge over the core of the next, it shows no
// darker or lighter than either.  The ink's own alpha is to be 1.
static void translucent(double a)
{
	glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glEnable(GL_SAMPLE_ALPHA_TO_ONE);
	glBlendColor(0, 0, 0, (float)a);
	glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
}

// The blend as before translucent.
static void opaque_again(void)
{
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glDisable(GL_SAMPLE_ALPHA_TO_ONE);
}

// Draws layer l at depth, a clear record erasing what came before it
// alone (vec(5)): its runs alike in polarity one after another, from the
// last such group to the first, each where none drawn after it has gone
// (the stencil set), a dark one in its color, a clear one only into the
// stencil; then the stencil cleared.  A layer not opaque is drawn as the
// names are (draw_names): each sample once, at the layer's opacity, so
// strokes that overlap do not show darker where they meet.
static void draw_layer(struct pcbv *pv, const struct layer *l, double depth)
{
	int clear = l->rgba[3] < 1;

	pv->now = l;
	if (clear) {
		translucent(l->rgba[3]);
	}
	glDepthRange(depth, depth);
	if (pv->smask) {
		glStencilFunc(GL_EQUAL, (GLint)pv->sref, 1 | pv->smask);
	} else {
		glStencilFunc(GL_NOTEQUAL, 1, 1);
	}
	for (size_t e = l->f.nrun; e > 0;) {
		int d = l->f.run[e - 1].dark;
		size_t s = e - 1;

		while (s > 0 && l->f.run[s - 1].dark == d) {
			s--;
		}
		GLboolean on = d ? GL_TRUE : GL_FALSE;

		glColorMask(on, on, on, on);
		glDepthMask(d && l->rgba[3] >= 1 ? GL_TRUE : GL_FALSE);
		vg_draw_runs(&pv->vg, &l->f, s, e, want, color);
		e = s;
	}
	glColorMask(1, 1, 1, 1);
	glClear(GL_STENCIL_BUFFER_BIT);
	if (clear) {
		opaque_again();
	}
}

// The names, at the depth of their layer, so the copper above hides
// them; each sample takes their ink once, where the stencil is not yet
// set, so the strokes that overlap make their union, with no seam at a
// joint.  A stroke's soft edge goes to the coverage of its samples, not
// to its opacity, which is the name's alone (the blend's constant): a
// faint edge of one stroke takes no sample from the core of the next.

static void name_ink(struct vg *vg, const struct vg_run *r)
{
	struct pcbv *pv = vg->user;

	(void)r;
	vg_color(&pv->vg, pv->name_color, 1);
}

static void out_of_memory(void);
static void no_temp(void);

// The file of names f, read from its records *src first if they are
// not yet: the names of a view are made of their records only once it
// is seen, as every view's would take far more room than the drawing.
static const struct vg_file *names_file(struct pcbv *pv, struct vg_file *f,
					char **src)
{
	FILE *in = NULL;

	if (!*src) {
		return f;
	}
	in = fmemopen(*src, strlen(*src), "r");
	if (!in) {
		out_of_memory();
	}
	vg_load_stream(&pv->vg, f, in, -1);
	(void)fclose(in);
	free(*src);
	*src = NULL;
	return f;
}

// Keeps the records written to f, a stream of names, in *src, f closed.
static void names_keep(FILE *f, char **src)
{
	*src = stream_text(f);
	if (!*src) {
		no_temp();
	}
}

static void draw_names(struct pcbv *pv, const struct vg_file *f)
{
	translucent(pv->name_color[3]);
	glStencilFunc(GL_NOTEQUAL, 1, 1);
	vg_draw(&pv->vg, f, dark, name_ink);
	opaque_again();
}

// The way the board is seen, as the names are made for it (VIEWS).
static int seen_as(const struct pcbv *pv)
{
	return (pv->vg.flip * 4) + (pv->vg.turn & 3);
}

// The rank of layer i as the board is seen: from below, one of the
// files' order is that of its place reversed (mirror); one raised by a
// layer key with Shift is its own.
static size_t rank_of(const struct pcbv *pv, size_t i)
{
	size_t r = pv->ls[i].rank;

	return pv->vg.flip && r < pv->nls ? pv->mirror[i] : r;
}

// The layers by their ranks as seen, from the lowest, into order.
static void sort_layers(struct pcbv *pv)
{
	for (size_t i = 0; i < pv->nls; i++) {
		size_t j = i;

		for (; j > 0 && rank_of(pv, pv->order[j - 1]) > rank_of(pv, i);
		     j--) {
			pv->order[j] = pv->order[j - 1];
		}
		pv->order[j] = i;
	}
}

// The depth of layer i by its rank, the higher nearer.
static double depth_of(const struct pcbv *pv, size_t i, double within)
{
	return 1 -
	       (((double)rank_of(pv, i) + within) / (double)(pv->ranks + 2));
}

// Whether the text of file b of the names can be read at the zoom: the
// least size of its text, on the screen, at least READ.
static int legible(const struct pcbv *pv, int b)
{
	return ldexp(1, b - NAME_EXP) * pv->vg.zoom >= READ;
}

// KiCad's colors of the names: of pads and vias, white at 90%; of
// tracks, white at 70%.
static const double pad_ink[4] = { 1, 1, 1, 0.9 };
static const double track_ink[4] = { 1, 1, 1, 0.7 };

static void names_of(struct pcbv *pv, const struct layer *l, double depth)
{
	struct names *nm = l->names;
	int v = seen_as(pv);

	glDepthRange(depth, depth);
	glDepthMask(GL_FALSE);
	// The copper left the stencil set where it is dark.
	glClear(GL_STENCIL_BUFFER_BIT);
	for (int b = 0; b < NAMES; b++) {
		if (!legible(pv, b)) {
			continue;
		}
		pv->name_color = pad_ink;
		draw_names(pv,
			   names_file(pv, &nm->pad[v][b], &nm->pad_src[v][b]));
		pv->name_color = track_ink;
		draw_names(pv, names_file(pv, &nm->track[v][b],
					  &nm->track_src[v][b]));
	}
}

// The names of the vias, once, over the copper shown and the holes, at
// the depth of the highest of them; none with no copper shown.
static void via_names_of(struct pcbv *pv)
{
	long top = -1;
	int copper = 0;

	for (size_t i = 0; i < pv->nls; i++) {
		if (!pv->ls[i].shown ||
		    (!pv->ls[i].names && pv->ls[i].key != 'd')) {
			continue;
		}
		copper |= pv->ls[i].names != NULL;
		if (top < 0 || rank_of(pv, i) > rank_of(pv, (size_t)top)) {
			top = (long)i;
		}
	}
	if (!copper) {
		return;
	}
	glDepthRange(depth_of(pv, (size_t)top, NAMES_WITHIN),
		     depth_of(pv, (size_t)top, NAMES_WITHIN));
	glDepthMask(GL_FALSE);
	glClear(GL_STENCIL_BUFFER_BIT);
	pv->name_color = pad_ink;
	for (int b = 0; b < NAMES; b++) {
		if (legible(pv, b)) {
			int v = seen_as(pv);

			draw_names(pv, names_file(pv, &pv->via_names[v][b],
						  &pv->via_src[v][b]));
		}
	}
}

// The runs over a zone: the dark ones of no zone (pads, tracks, vias).
static int over_zone(const struct vg *vg, const struct vg_run *r)
{
	(void)vg;
	return r->dark && !r->zone && !r->edge;
}

// The zone selected of layer l, of file f (an item's, or the layer's
// zones of the net selected), its copper as its layer draws it (its
// clear runs first into the stencil), brightened over its layer, and
// the pads, tracks and vias of its layer over it again.
static void draw_zone(struct pcbv *pv, size_t l, const struct vg_file *f)
{
	struct layer z = pv->ls[l];

	z.f = *f;
	brighten(pv->ls[l].rgba, z.rgba);
	z.rgba[3] = 1;
	// As an opaque layer is drawn: a soft edge to the samples it covers.
	glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glEnable(GL_SAMPLE_ALPHA_TO_ONE);
	draw_layer(pv, &z, depth_of(pv, l, SEL_WITHIN));
	glDisable(GL_STENCIL_TEST);
	pv->now = &pv->ls[l];
	vg_draw(&pv->vg, &pv->ls[l].f, over_zone, color);
	glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glDisable(GL_SAMPLE_ALPHA_TO_ONE);
	glEnable(GL_STENCIL_TEST);
}

// The key of the layer on top: the shown one of the highest rank (the
// edge, drawn over all, aside); 0 for none.
static int top_key(struct pcbv *pv)
{
	size_t best = 0;
	int k = 0;

	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].shown && pv->ls[i].key && pv->ls[i].key != 'e' &&
		    (!k || rank_of(pv, i) > best)) {
			best = rank_of(pv, i);
			k = pv->ls[i].key;
		}
	}
	return k;
}

// The key 0: the shown layers of the highest rank as seen alone, the
// edge and the holes aside and as they were, each
// layer's shown kept in was; again, every layer's shown back from was.
static void solo(struct pcbv *pv)
{
	size_t best = 0;
	int any = 0;

	if (pv->solo) {
		for (size_t i = 0; i < pv->nls; i++) {
			pv->ls[i].shown = pv->ls[i].was;
		}
		pv->solo = 0;
		return;
	}
	for (size_t i = 0; i < pv->nls; i++) {
		int k = pv->ls[i].key;

		if (pv->ls[i].shown && k && k != 'e' && k != 'd' &&
		    (!any || rank_of(pv, i) > best)) {
			best = rank_of(pv, i);
			any = 1;
		}
	}
	for (size_t i = 0; any && i < pv->nls; i++) {
		struct layer *l = &pv->ls[i];

		l->was = l->shown;
		if (l->key != 'e' && l->key != 'd') {
			l->shown = l->shown && l->key && rank_of(pv, i) == best;
		}
	}
	pv->solo = any;
}

// Points, n of them, x y each, with room for cap.
struct points {
	double *v;
	size_t n, cap;
};

// Adds to p the line from (x0, y0) to (x1, y1).
static void line_to(struct points *p, double x0, double y0, double x1,
		    double y1)
{
	PUSH(p->v, p->n, p->cap, x0);
	PUSH(p->v, p->n, p->cap, y0);
	PUSH(p->v, p->n, p->cap, x1);
	PUSH(p->v, p->n, p->cap, y1);
}

// Whether the box of the points (x0, y0) and (x1, y1) meets box b.
static int line_meets(const double b[4], double x0, double y0, double x1,
		      double y1)
{
	return fmax(x0, x1) >= b[0] && fmin(x0, x1) <= b[2] &&
	       fmax(y0, y1) >= b[1] && fmin(y0, y1) <= b[3];
}

// The outline of zone polygon z, n numbers, and its hatch, as KiCad
// draws a zone: short marks HATCH_GAP pixels apart along the inside of
// each edge, at 45 degrees to it, so a zone reads as one at any zoom;
// as lines into p, those that come within a mark and a pixel or two of
// box b (those that may show in it).
static void hatch(struct points *p, const double *v, int n, double zoom,
		  const double b[4])
{
	double area = 0;
	double gap = HATCH_GAP / zoom;
	double len = HATCH_LEN / zoom / sqrt(2);
	double m = (HATCH_LEN + HATCH_SPILL) / zoom;
	const double g[4] = { b[0] - m, b[1] - m, b[2] + m, b[3] + m };

	for (int k = 0; k < n; k += 2) {
		area += (v[k] * v[(k + 3) % n]) - (v[(k + 2) % n] * v[k + 1]);
	}
	for (int k = 0; k < n; k += 2) {
		double x0 = v[k];
		double y0 = v[k + 1];
		double dx = v[(k + 2) % n] - x0;
		double dy = v[(k + 3) % n] - y0;
		double l = hypot(dx, dy);
		// The edge's way, and its normal into the polygon.
		double ex = l > 0 ? dx / l : 0;
		double ey = l > 0 ? dy / l : 0;
		double nx = area > 0 ? -ey : ey;
		double ny = area > 0 ? ex : -ex;

		if (!line_meets(g, x0, y0, x0 + dx, y0 + dy)) {
			continue;
		}
		line_to(p, x0, y0, x0 + dx, y0 + dy);
		for (double t = gap / 2; t < l; t += gap) {
			double mx = x0 + (ex * t);
			double my = y0 + (ey * t);
			double tx = mx + ((nx + ex) * len);
			double ty = my + ((ny + ey) * len);

			if (line_meets(g, mx, my, tx, ty)) {
				line_to(p, mx, my, tx, ty);
			}
		}
	}
}

// Makes the hatch of the zones of nm (hatch) anew if the view, at its
// zoom, is not all within what it was made for: then for the view and
// HATCH_REACH times its reach round it, so a pan within that does not
// make it again.
static void hatch_make(struct pcbv *pv, struct names *nm)
{
	const struct vg *vg = &pv->vg;
	double r = hypot(vg->w, vg->h) / (2 * vg->zoom);
	const double *b = nm->hatch_box;
	struct points p = { NULL, 0, 0 };

	if (nm->hatch_buf && nm->hatch_zoom == vg->zoom && vg->x - r >= b[0] &&
	    vg->x + r <= b[2] && vg->y - r >= b[1] && vg->y + r <= b[3]) {
		return;
	}
	r *= HATCH_REACH;
	nm->hatch_box[0] = vg->x - r;
	nm->hatch_box[1] = vg->y - r;
	nm->hatch_box[2] = vg->x + r;
	nm->hatch_box[3] = vg->y + r;
	nm->hatch_zoom = vg->zoom;
	for (size_t z = 0; z < nm->nzrecs; z++) {
		const struct zrec *zr = &nm->zrecs[z];

		if (zr->zone >= 0 && zr->kind == 'p') {
			hatch(&p, zr->v, zr->n - (zr->n % 2), vg->zoom,
			      nm->hatch_box);
		}
	}
	if (!nm->hatch_buf) {
		glGenBuffers(1, &nm->hatch_buf);
	}
	glBindBuffer(GL_ARRAY_BUFFER, nm->hatch_buf);
	glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(p.n * sizeof *p.v), p.v,
		     GL_STATIC_DRAW);
	glBindBuffer(GL_ARRAY_BUFFER, 0);
	nm->nhatch = (int)(p.n / 2);
	free(p.v);
}

// The hatched outlines of the zones of each copper layer shown, at its
// depth, under the copper of the layers above, in its color (brightened
// over the fill); the viewer's alone: the files hold the zones'
// polygons, not the marks.
static void zone_edges(struct pcbv *pv)
{
	glDisable(GL_STENCIL_TEST);
	glDepthMask(GL_FALSE);
	for (size_t i = 0; i < pv->nls; i++) {
		const struct layer *l = &pv->ls[i];

		if (!l->shown || !l->names) {
			continue;
		}
		double c[3];

		// Over a fill, brightened, so the edge shows on it.
		memcpy(c, l->rgba, sizeof c);
		if (!pv->outline) {
			brighten(l->rgba, c);
		}
		glDepthRange(depth_of(pv, i, NAMES_WITHIN),
			     depth_of(pv, i, NAMES_WITHIN));
		glColor3dv(c);
		hatch_make(pv, l->names);
		glBindBuffer(GL_ARRAY_BUFFER, l->names->hatch_buf);
		glVertexPointer(2, GL_DOUBLE, 0, NULL);
		glDrawArrays(GL_LINES, 0, l->names->nhatch);
		glBindBuffer(GL_ARRAY_BUFFER, 0);
	}
	glEnable(GL_STENCIL_TEST);
}

// Whether item k of the selection is a segment of a track that an item
// before it has drawn.
static int drawn_before(const struct vg *vg, size_t k)
{
	const struct vg_item *it = &vg->item[k];

	return it->kind == ITEM_TRACK &&
	       vg_item_find(vg, it->kind, it->a, it->b) < (long)k;
}

// What f draws (a track, a via or a silk item selected, or a segment)
// over layer l in ink.
static void draw_over(struct pcbv *pv, size_t l, const struct vg_file *f,
		      void (*ink)(struct vg *vg, const struct vg_run *r))
{
	glDisable(GL_STENCIL_TEST);
	glDepthRange(depth_of(pv, l, SEL_WITHIN), depth_of(pv, l, SEL_WITHIN));
	glDepthMask(GL_FALSE);
	pv->now = &pv->ls[l];
	vg_draw(&pv->vg, f, dark, ink);
	glEnable(GL_STENCIL_TEST);
}

// The tracks, vias, zones and silk items selected, each brightened over
// its layer, and the zones of the nets selected whole; then the
// segments clicked of the tracks, over them.
static void draw_selected(struct pcbv *pv)
{
	for (size_t k = 0; k < pv->vg.nitem; k++) {
		const struct vg_item *it = &pv->vg.item[k];
		const struct own *o = it->own;
		size_t l = (size_t)it->a;

		if (it->kind == ITEM_NET) {
			for (size_t i = 0; i < pv->nls; i++) {
				if (pv->ls[i].shown && o->netz[i].nrun) {
					draw_zone(pv, i, &o->netz[i]);
				}
			}
		} else if (pv->ls[l].shown && it->kind == ITEM_ZONE) {
			draw_zone(pv, l, &o->f);
		} else if (pv->ls[l].shown && !drawn_before(&pv->vg, k)) {
			draw_over(pv, l, &o->f, bright);
		}
	}
	for (size_t k = 0; k < pv->vg.nitem; k++) {
		const struct vg_item *it = &pv->vg.item[k];
		const struct own *o = it->own;

		if (it->kind == ITEM_TRACK && o->seg >= 0 &&
		    pv->ls[it->a].shown) {
			draw_over(pv, (size_t)it->a, &o->sf, seg_ink);
		}
	}
}

// The sheet (-S): the template round the board as vecps -b prints its
// page (pcbsheet.h), in board mm.  The window is of the layers of the
// board as made (all but the courtyards) and the fabrication drawing,
// its texts counted, but its blocks for paper, shown or not, as
// vecps's pages; those blocks are laid where vecps lays them on the
// page of the drawing.  Seen from below the sheet is laid mirrored,
// its texts too, so the view's mirror shows it as printed.

// Khaki (#BBBB99), schview's color of the frame, on the layers' dark
// ground; on the realistic view's light one, black, as the fabrication
// drawing and as schview's light view.
static const double sheet_ink[4] = { 0xbb / 255.0, 0xbb / 255.0, 0x99 / 255.0,
				     1 };
static const double sheet_black[4] = { 0, 0, 0, 1 };

// The window of the sheet from the files but the fabrication
// drawing's (sheet_fit counts it).
static void sheet_windows(struct pcbv *pv)
{
	pv->win[0] = pv->win[1] = NONE_YET;
	pv->win[2] = pv->win[3] = -NONE_YET;
	for (size_t i = 0; pv->sheet_path && i < pv->nls; i++) {
		int k = pv->ls[i].key;
		FILE *f = NULL;

		if (!k || k == 'y') {
			continue;
		}
		f = fopen(pv->paths[i], "r");
		if (f) {
			if (k != 'f') {
				pcb_extent(f, pv->win, 0);
			}
			(void)fclose(f);
		}
	}
	pv->sheet_as = 0;
	pv->fitted = 0;
}

// The point q of the sheet (points) on the board (mm), as fit lays it,
// mirrored about the middle of the window if flip.
static void sheet_point(const struct pcb_fit *f, int flip, const double q[2],
			double p[2])
{
	double k = PCB_MM_PT * f->grow;
	double dx = (q[0] - ((f->drawn[0] + f->drawn[2]) / 2)) / k;
	double dy = (q[1] - ((f->drawn[1] + f->drawn[3]) / 2)) / k;
	double cx = (f->win[0] + f->win[2]) / 2;
	double cy = (f->win[1] + f->win[3]) / 2;

	p[0] = cx + (f->turned ? dy : dx);
	p[1] = cy + (f->turned ? -dx : dy);
	if (flip) {
		p[0] = (2 * cx) - p[0];
	}
}

// The sheet's fit, fitted once a read, and the box of its paper on
// the board, into vg.sheet_box; whether there is a sheet.
static int sheet_fit(struct pcbv *pv, struct pcb_fit *f)
{
	const double *win = pv->win;
	double *b = pv->vg.sheet_box;

	pv->vg.has_sheet = pv->sheet_path && win[2] > win[0];
	if (!pv->vg.has_sheet) {
		return 0;
	}
	if (!pv->fitted && pv->fab_text) {
		FILE *in = fmemopen(pv->fab_text, pv->fab_len, "r");

		if (!in) {
			out_of_memory();
		}
		pcb_sheet_fit_drawing(&pv->sheet, win, in, 0, &pv->fit);
		(void)fclose(in);
	} else if (!pv->fitted) {
		pcb_sheet_fit(&pv->sheet, win, 0, &pv->fit);
	}
	pv->fitted = 1;
	*f = pv->fit;
	b[0] = b[1] = NONE_YET;
	b[2] = b[3] = -NONE_YET;
	for (int c = 0; c < 4; c++) {
		const double q[2] = { (c & 1) ? pv->sheet.paper[0] : 0,
				      (c & 2) ? pv->sheet.paper[1] : 0 };
		double p[2];

		sheet_point(f, pv->vg.flip, q, p);
		b[0] = fmin(b[0], p[0]);
		b[1] = fmin(b[1], p[1]);
		b[2] = fmax(b[2], p[0]);
		b[3] = fmax(b[3], p[1]);
	}
	return 1;
}

// Writes the points of s (x y ...) laid on the board to out.
static void sheet_points(FILE *out, const struct pcb_fit *f, int flip,
			 const char *s)
{
	char *end = NULL;

	for (;;) {
		double q[2];
		double p[2];

		q[0] = strtod(s, &end);
		if (end == s) {
			break;
		}
		s = end;
		q[1] = strtod(s, &end);
		s = end;
		sheet_point(f, flip, q, p);
		(void)fprintf(out, " %.4f %.4f", p[0], p[1]);
	}
	(void)fputc('\n', out);
}

// Writes record r of the sheet filled (points) laid on the board.
static void sheet_record(FILE *out, const struct pcb_fit *f, int flip,
			 const char *r)
{
	double k = PCB_MM_PT * f->grow;
	const char *s = r;
	double v[SHEET_TEXT];
	int align = 0;
	int at = 0;

	if (starts(r, "line ")) {
		char *end = NULL;
		double w = strtod(r + strlen("line "), &end);

		(void)fprintf(out, "line %.4f", w / k);
		sheet_points(out, f, flip, end);
	} else if (starts(r, "poly ")) {
		(void)fprintf(out, "poly");
		sheet_points(out, f, flip, r + strlen("poly"));
	} else if (!strcmp(r, "clear") || !strcmp(r, "dark")) {
		(void)fprintf(out, "%s\n", r);
	} else if (scan(&s, "text %lf %lf %d %lf %lf %n", &v[0], &v[1], &align,
			&v[3], &v[4], &at) == SHEET_TEXT &&
		   at > 0) {
		double a = v[1] - (f->turned ? QUARTER_TURN : 0);
		double p[2];

		sheet_point(f, flip, v + 3, p);
		(void)fprintf(out, "text %.4f %.4f %d %.4f %.4f %s\n",
			      (flip ? -v[0] : v[0]) / k, flip ? -a : a, align,
			      p[0], p[1], r + at);
	}
}

// How a block for paper is laid on the board: its point p (mm) on the
// paper (points) at k p + at, the paper on the board as f lays it,
// mirrored if flip.
struct block_lay {
	const struct pcb_fit *f;
	int flip;
	double k;
	const double *at;
};

// Writes the points of s (x y ...) of a block laid as bl to out.
static void block_points(FILE *out, const struct block_lay *bl, const char *s)
{
	char *end = NULL;

	for (;;) {
		double q[2];
		double p[2];

		q[0] = strtod(s, &end);
		if (end == s) {
			break;
		}
		s = end;
		q[1] = strtod(s, &end);
		s = end;
		q[0] = (bl->k * q[0]) + bl->at[0];
		q[1] = (bl->k * q[1]) + bl->at[1];
		sheet_point(bl->f, bl->flip, q, p);
		(void)fprintf(out, " %.4f %.4f", p[0], p[1]);
	}
	(void)fputc('\n', out);
}

// Writes record r of a block for paper laid as bl to out.
static void block_record(FILE *out, const struct block_lay *bl, const char *r)
{
	double k = bl->k / (PCB_MM_PT * bl->f->grow);
	const char *s = r;
	double v[SHEET_TEXT];
	int align = 0;
	int at = 0;

	if (starts(r, "line ")) {
		char *end = NULL;
		double w = strtod(r + strlen("line "), &end);

		(void)fprintf(out, "line %.4f", w * k);
		block_points(out, bl, end);
	} else if (starts(r, "poly ")) {
		(void)fprintf(out, "poly");
		block_points(out, bl, r + strlen("poly"));
	} else if (scan(&s, "disk %lf %lf %lf", &v[0], &v[1], &v[2]) == 3) {
		double q[2] = { (bl->k * v[0]) + bl->at[0],
				(bl->k * v[1]) + bl->at[1] };
		double p[2];

		sheet_point(bl->f, bl->flip, q, p);
		(void)fprintf(out, "disk %.4f %.4f %.4f\n", p[0], p[1],
			      v[2] * k);
	} else if ((s = r, scan(&s, "text %lf %lf %d %lf %lf %n", &v[0], &v[1],
				&align, &v[3], &v[4], &at)) == SHEET_TEXT &&
		   at > 0) {
		double a = v[1] - (bl->f->turned ? QUARTER_TURN : 0);
		double q[2] = { (bl->k * v[3]) + bl->at[0],
				(bl->k * v[4]) + bl->at[1] };
		double p[2];

		sheet_point(bl->f, bl->flip, q, p);
		(void)fprintf(out, "text %.4f %.4f %d %.4f %.4f %s\n",
			      (bl->flip ? -v[0] : v[0]) * k, bl->flip ? -a : a,
			      align, p[0], p[1], r + at);
	} else {
		(void)fprintf(out, "%s\n", r);
	}
}

// Writes record r of the fabrication drawing to out, scaled by k about
// the point about of the board, its text upright on the sheet fitted f.
static void sized_record(FILE *out, const struct pcb_fit *f, double k,
			 const double about[2], const char *r)
{
	const char *s = r;
	double v[SHEET_TEXT];
	int align = 0;
	int at = 0;

	if (scan(&s, "text %lf %lf %d %lf %lf %n", &v[0], &v[1], &align, &v[3],
		 &v[4], &at) == SHEET_TEXT &&
	    at > 0) {
		v[0] *= k;
		v[3] = about[0] + (k * (v[3] - about[0]));
		v[4] = about[1] + (k * (v[4] - about[1]));
		pcb_upright(v, align, r + at, f);
		(void)fprintf(out, "text %.4f %.4f %d %.4f %.4f %s\n", v[0],
			      v[1], align, v[3], v[4], r + at);
	} else if (k != 1 && (starts(r, "line ") || starts(r, "poly "))) {
		const char *p = r + strlen("line ");
		char *end = NULL;

		if (r[0] == 'l') {
			(void)fprintf(out, "line %.4f", k * strtod(p, &end));
			p = end;
		} else {
			(void)fprintf(out, "poly");
		}
		for (int c = 0;; c++) {
			double x = strtod(p, &end);

			if (end == p) {
				break;
			}
			p = end;
			(void)fprintf(out, " %.4f",
				      about[c & 1] + (k * (x - about[c & 1])));
		}
		(void)fputc('\n', out);
	} else {
		(void)fprintf(out, "%s\n", r);
	}
}

// Writes record r of the fabrication drawing to out, a line of its
// width scaled by k.
static void widths_record(FILE *out, double k, const char *r)
{
	char *end = NULL;

	if (starts(r, "line ")) {
		double w = strtod(r + strlen("line "), &end);

		(void)fprintf(out, "line %.4f%s\n", k * w, end);
	} else {
		(void)fprintf(out, "%s\n", r);
	}
}

// What the window says if the blocks for paper of the fabrication
// drawing find no spot on the sheet.
#define NO_ROOM "its notes find no room on the sheet; shown without them"

// Lays the blocks for paper of the fabrication drawing on the sheet
// fitted f, its records filled rec (n of them), where vecps lays them
// on the drawing's page, and its other texts upright on the sheet, as
// vecps: the drawing loaded anew.
static void fab_lay(struct pcbv *pv, const struct pcb_fit *f, char *const *rec,
		    size_t n)
{
	size_t li = 0;
	struct pcb_blocks b;
	double board[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	double(*at)[2] = NULL;
	FILE *in = NULL;
	FILE *out = NULL;
	char *buf = NULL;
	size_t len = 0;
	char *line = NULL;
	size_t cap = 0;
	size_t blk = 0;
	int on = 0; // In a block for paper (1), or of a sheet's size (2).
	double about[2] = { 0, 0 };
	double sized = 1;
	char why[VG_TROUBLE_LEN];

	while (li < pv->nls && pv->ls[li].key != 'f') {
		li++;
	}
	if (li == pv->nls || !pv->fab_text) {
		return;
	}
	in = fmemopen(pv->fab_text, pv->fab_len, "r");
	if (!in) {
		out_of_memory();
	}
	pcb_blocks_read(in, &b);
	rewind(in);
	pcb_extent_at(in, board, 1, f->grow);
	rewind(in);
	at = xmalloc((b.n ? b.n : 1) * sizeof *at);
	(void)snprintf(why, sizeof why, "%s: %s", pv->paths[li], NO_ROOM);
	if (!pcb_sheet_place(&pv->sheet, f, rec, n, board, &b, at)) {
		if (strcmp(pv->vg.trouble, why) != 0) { // Said once.
			vg_trouble(&pv->vg, pv->paths[li], NO_ROOM);
		}
		b.n = 0;
	} else if (!strcmp(pv->vg.trouble, why)) {
		*pv->vg.trouble = 0;
	}
	out = open_memstream(&buf, &len);
	if (!out) {
		out_of_memory();
	}
	while (get_line(&line, &cap, in) > 0) {
		const char *r = line;

		line[strcspn(line, "\n")] = 0;
		if (starts(line, "paper")) {
			double h = 0;
			int w = -1;
			int k = scan(&r, "paper %lf widths%n", &h, &w);

			if (k == 1 && w > 0) {
				on = h > 0 ? 3 : 0;
			} else {
				r = line;
				k = scan(&r, "paper %lf %lf %lf", &h, &about[0],
					 &about[1]);
				on = k == 1 ? 1 : k == 3 && h > 0 ? 2 : 0;
			}
			blk += (size_t)(on == 1);
			sized = on >= 2 ?
					PCB_DIM_PT / h / (PCB_MM_PT * f->grow) :
					1;
			(void)fprintf(out, "%s\n", line);
		} else if (on == 1) {
			// Of the blocks laid; none if they found no spot.
			if (blk <= b.n) {
				struct block_lay bl = {
					f, pv->vg.flip,
					b.h > 0 ? PCB_BLOCK_PT / b.h : 1,
					at[blk - 1]
				};

				block_record(out, &bl, line);
			}
		} else if (on == 3) {
			widths_record(out, sized, line);
		} else {
			sized_record(out, f, on == 2 ? sized : 1, about, line);
		}
	}
	free(line);
	(void)fclose(in);
	if (fclose(out) != 0) {
		out_of_memory();
	}
	in = fmemopen(buf, len, "r");
	if (!in) {
		out_of_memory();
	}
	vg_free(&pv->vg, &pv->ls[li].f);
	vg_load_stream(&pv->vg, &pv->ls[li].f, in, -1);
	(void)fclose(in);
	free(buf);
	free((void *)at);
	pcb_blocks_free(&b);
}

// The box Space fits: of all the layers, the fabrication drawing only
// while it is shown.
static void layers_box(const struct pcbv *pv, double box[4])
{
	box[0] = box[1] = NONE_YET;
	box[2] = box[3] = -NONE_YET;
	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].key == 'f' && !pv->ls[i].shown) {
			continue;
		}
		for (int j = 0; j < 4; j++) {
			box[j] = j < 2 ? fmin(box[j], pv->ls[i].f.box[j]) :
					 fmax(box[j], pv->ls[i].f.box[j]);
		}
	}
}

// The sheet as the view wants it, made anew if it wants it otherwise
// (the side seen), and the blocks of the fabrication drawing on it;
// the box Space fits made of the drawing so laid, and fitted anew
// (another frame asked) while the view is the first fit.
static void sheet_make(struct pcbv *pv)
{
	struct pcb_fit f;
	int as = 0;
	char why[PCB_WHY_LEN] = "";
	char own[NET_LEN];
	struct pcb_fields fl = { .field = pv->field,
				 .nfield = pv->nfield,
				 .lib = pv->lib,
				 .nlib = pv->nlib,
				 .page = "1",
				 .pages = "1",
				 .file = "" };
	char **rec = NULL;
	size_t n = 0;
	char *buf = NULL;
	size_t len = 0;
	FILE *out = NULL;
	FILE *in = NULL;
	double box[4];

	if (!sheet_fit(pv, &f)) {
		vg_free(&pv->vg, &pv->sheet_f);
		pv->sheet_as = 0;
		return;
	}
	as = 1 + pv->vg.flip;
	if (as == pv->sheet_as) {
		return;
	}
	vg_free(&pv->vg, &pv->sheet_f);
	pv->sheet_as = as;
	(void)snprintf(own, sizeof own, "View=%s",
		       pv->vg.flip ? "bottom" : "top");
	fl.own = own;
	if (pv->vg.flip) { // The board as seen, mirrored on the sheet.
		double cx = f.win[0] + f.win[2];
		double x0 = cx - f.board[2];

		f.board[2] = cx - f.board[0];
		f.board[0] = x0;
	}
	rec = pcb_sheet_fill(&pv->sheet, &f, &fl, &n, why);
	if (!rec && *why) {
		(void)fprintf(stderr, "pcbview: %s: %s\n", pv->sheet_path, why);
		exit(2);
	}
	out = open_memstream(&buf, &len);
	if (!out) {
		out_of_memory();
	}
	(void)fprintf(out, "dark\n");
	for (size_t i = 0; i < n; i++) {
		sheet_record(out, &f, pv->vg.flip, rec[i]);
	}
	fab_lay(pv, &f, rec, n);
	for (size_t i = 0; i < n; i++) {
		free(rec[i]);
	}
	free((void *)rec);
	if (fclose(out) != 0) {
		out_of_memory();
	}
	in = fmemopen(buf, len, "r");
	if (!in) {
		out_of_memory();
	}
	vg_load_stream(&pv->vg, &pv->sheet_f, in, -1);
	(void)fclose(in);
	free(buf);
	layers_box(pv, box);
	if (pv->vg.fresh) {
		vg_fit(&pv->vg, box);
		pv->vg.redraw = 1;
	} else {
		vg_box(&pv->vg, box);
	}
}

// Draws the sheet in ink at depth (the layers' view: behind them all).
static void sheet_draw(struct pcbv *pv, const double ink[4], double depth)
{
	struct layer z;

	if (!pv->sheet_f.nrun || !pv->sheet_on[pv->real != 0]) {
		return;
	}
	memset(&z, 0, sizeof z);
	z.f = pv->sheet_f;
	memcpy(z.rgba, ink, sizeof z.rgba);
	draw_layer(pv, &z, depth);
}

// The realistic view (r): the side seen as the board is made, flat, in
// the colors of KiCad's 3D viewer: its ground from light at the top of
// the window to dark at the bottom; the board's body, the solder mask
// over it at 83% (so copper under the mask shows lighter), the copper
// in the openings of the mask in the finish (KiCad's default, gold, as
// of ENIG; the files say none), the silkscreen white but in openings;
// the board cut to its outline and its holes, the ground through them,
// but holes covered on the board as made (a via filled or tented).
// Each layer shows as it is shown or hidden by its key: with the mask
// hidden, the copper under it bare (KiCad's color of copper, as OSP)
// and the board's body bare, the finish still only in the openings;
// with the edge hidden, the board uncut; with the holes hidden, none.
// The layers not of the board as made (courtyards, paste, those not
// known) of the side seen or of none show over it in their colors, if
// shown, those of the far side not; the fabrication drawing in black.
// What is selected is drawn over all in HILITE.
static const double real_top[3] = { 0.8, 0.8, 0.9 };
static const double real_bottom[3] = { 0.4, 0.4, 0.5 };
static const double real_body[3] = { PCB_REAL_BODY };
static const double real_mask[3] = { PCB_REAL_MASK };
static const double real_finish[3] = { PCB_REAL_FINISH };
static const double real_copper[3] = { PCB_REAL_COPPER };
static const double real_silk[3] = { PCB_REAL_SILK };
static const double hilite[4] = { 1, 0.25, 0.85, 0.6 };

// The bits of the stencil the realistic view keeps past the first (the
// layers' own): in an opening of the mask, on the board.
enum {
	REAL_OPEN = 2,
	REAL_BOARD = 4,
	SEG_FLOATS = 5 // A segment kept off the GPU (vecgl.h): x0 y0 x1 y1 w.
};

// A quad over all the window, of color top at its top and bottom at its
// bottom.
static void real_quad(struct pcbv *pv, const double top[3],
		      const double bottom[3])
{
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glBegin(GL_QUADS);
	vg_color(&pv->vg, bottom, 1);
	glVertex2d(-1, -1);
	glVertex2d(1, -1);
	vg_color(&pv->vg, top, 1);
	glVertex2d(1, 1);
	glVertex2d(-1, 1);
	glEnd();
	glPopMatrix();
}

// Of the holes, those open on the board as made: not covered (vec(5)).
static int open_hole(const struct vg *vg, const struct vg_run *r)
{
	(void)vg;
	return r->dark && !r->covered;
}

static int any_run(const struct vg *vg, const struct vg_run *r)
{
	(void)vg;
	return !r->edge;
}

static const double white_ink[3] = { 1, 1, 1 };

static void white(struct vg *vg, const struct vg_run *r)
{
	(void)r;
	vg_color(vg, white_ink, 1);
}

// Into the stencil of an opening of the mask: a dark run opens it, a
// clear one closes it again.
static void open_ink(struct vg *vg, const struct vg_run *r)
{
	glStencilFunc(GL_ALWAYS, r->dark ? REAL_OPEN : 0, 0);
	vg_color(vg, white_ink, 1);
}

// Whether a layer is of the board as made: copper, mask, silkscreen,
// the edge, the holes.
static int physical(const struct layer *l)
{
	return l->names || (l->key && strchr("hskde", l->key));
}

// The board into the stencil: inside its outline shown (by parity: a
// triangle from one point to each segment of the outline inverts it),
// its holes shown out, but those covered (open_hole); anywhere with
// none.  The openings of the mask of the side seen, shown or not;
// anywhere with no mask.  Returns whether a mask of the side seen is
// shown.
static int real_stencil(struct pcbv *pv, int seen)
{
	int edge = 0;
	int mask = 0;
	int on = 0;

	glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	glStencilMask(REAL_BOARD);
	glStencilFunc(GL_ALWAYS, REAL_BOARD, 0);
	glStencilOp(GL_KEEP, GL_KEEP, GL_INVERT);
	glColor4d(1, 1, 1, 1);
	for (size_t i = 0; i < pv->nls; i++) {
		const struct vg_file *f = &pv->ls[i].f;

		if (pv->ls[i].key != 'e' || !pv->ls[i].shown || !f->nseg) {
			continue;
		}
		edge = 1;
		glBegin(GL_TRIANGLES);
		for (size_t k = 0; k < f->nseg; k++) {
			const float *s = f->seg + (k * SEG_FLOATS);

			glVertex2f(f->seg[0], f->seg[1]);
			glVertex2f(s[0], s[1]);
			glVertex2f(s[2], s[3]);
		}
		glEnd();
	}
	glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
	if (!edge) {
		real_quad(pv, real_top, real_top);
	}
	glStencilFunc(GL_ALWAYS, 0, 0);
	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].key == 'd' && pv->ls[i].shown) {
			vg_draw(&pv->vg, &pv->ls[i].f, open_hole, white);
		}
	}
	glStencilMask(REAL_OPEN);
	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].key == 'h' && pv->ls[i].side == seen) {
			mask = 1;
			on |= pv->ls[i].shown;
			vg_draw(&pv->vg, &pv->ls[i].f, any_run, open_ink);
		}
	}
	if (!mask) {
		glStencilFunc(GL_ALWAYS, REAL_OPEN, 0);
		real_quad(pv, real_top, real_top);
	}
	glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
	return on;
}

// Whether layer i is raised over the holes: of a rank as seen above
// that of every layer of holes shown, of which there is one.
static int over_holes(const struct pcbv *pv, size_t i)
{
	int any = 0;

	for (size_t j = 0; j < pv->nls; j++) {
		if (pv->ls[j].key == 'd' && pv->ls[j].shown) {
			if (rank_of(pv, i) <= rank_of(pv, j)) {
				return 0;
			}
			any = 1;
		}
	}
	return any;
}

// The layers shown of the side seen of a kind (copper: names, else key k) in
// color c, where the stencil's bits are as in ref, of those of mask;
// the copper raised over the holes aside (real_raised).
static void real_layers(struct pcbv *pv, int seen, int k, const double c[3],
			unsigned ref)
{
	pv->sref = ref;
	pv->smask = REAL_BOARD | REAL_OPEN;
	for (size_t i = 0; i < pv->nls; i++) {
		struct layer z = pv->ls[i];

		if (!z.shown || z.side != seen || (k ? z.key != k : !z.names) ||
		    (!k && over_holes(pv, i))) {
			continue;
		}
		memcpy(z.rgba, c, sizeof c[0] * 3);
		z.rgba[3] = 1;
		draw_layer(pv, &z, 1);
	}
	pv->smask = 0;
}

// Layer i in color c where the opening bit of the stencil is as in
// ref, holes or not.
static void real_whole(struct pcbv *pv, size_t i, const double c[3],
		       unsigned ref)
{
	struct layer z = pv->ls[i];

	memcpy(z.rgba, c, sizeof c[0] * 3);
	z.rgba[3] = 1;
	pv->sref = ref;
	pv->smask = REAL_OPEN;
	draw_layer(pv, &z, 1);
	pv->smask = 0;
}

// The copper shown of the side seen raised over the holes (over_holes),
// from the lowest raised: as real_layers draws it, but whole, over the
// holes and the copper under it; the silkscreen goes over it after.
static void real_raised(struct pcbv *pv, int seen, const double copper[3])
{
	sort_layers(pv);
	for (size_t o = 0; o < pv->nls; o++) {
		size_t i = pv->order[o];
		const struct layer *l = &pv->ls[i];

		if (!l->shown || l->side != seen || !over_holes(pv, i)) {
			continue;
		}
		if (l->names) {
			real_whole(pv, i, copper, 0);
			real_whole(pv, i, real_finish, REAL_OPEN);
		}
	}
}

// A color c over color u, KiCad's mask at 83%, as KiCad blends.
static void over(const double c[3], const double u[3], double s[3])
{
	for (int i = 0; i < 3; i++) {
		s[i] = (c[i] * PCB_REAL_MASK_ALPHA) +
		       (u[i] * (1 - PCB_REAL_MASK_ALPHA));
	}
}

// Of what is selected: the runs of the parts selected and of the net
// selected whole.
static int lit_run(const struct vg *vg, const struct vg_run *r)
{
	const struct pcbv *pv = vg->user;

	return r->dark && !r->edge &&
	       (picked(pv, r->part) || (whole(pv, r->net) && !r->zone));
}

static void lit_ink(struct vg *vg, const struct vg_run *r)
{
	(void)r;
	vg_color(vg, hilite, 1); // At its opacity as translucent draws.
}

// File f (a track or a zone selected, the zones of a net) in color c
// (HILITE; amber for a track's segment clicked), its clear runs
// erasing as a layer's do.
static void real_lit(struct pcbv *pv, const struct vg_file *f,
		     const double c[4])
{
	struct layer z = { 0 };

	z.f = *f;
	memcpy(z.rgba, c, sizeof z.rgba);
	draw_layer(pv, &z, 1);
}

// What is selected over the board: the parts selected (their pads,
// silkscreen and courtyards, either side), the nets selected whole, the
// tracks, vias, zones and silk items selected.
static void real_selected(struct pcbv *pv)
{
	// Over all, each sample once (the stencil's first bit, cleared),
	// whatever layers overlap there.
	glEnable(GL_STENCIL_TEST);
	glStencilMask(~0U);
	glClear(GL_STENCIL_BUFFER_BIT);
	glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
	glStencilFunc(GL_NOTEQUAL, 1, 1);
	translucent(hilite[3]);
	for (size_t i = 0; i < pv->nls; i++) {
		int k = pv->ls[i].key;

		if (k && k != 'e' && k != 'd' && k != 'h' && k != 'p') {
			vg_draw(&pv->vg, &pv->ls[i].f, lit_run, lit_ink);
		}
	}
	opaque_again();
	glClear(GL_STENCIL_BUFFER_BIT);
	for (size_t k = 0; k < pv->vg.nitem; k++) {
		const struct vg_item *it = &pv->vg.item[k];
		const struct own *o = it->own;

		for (size_t i = 0; it->kind == ITEM_NET && i < pv->nls; i++) {
			if (pv->ls[i].shown && o->netz[i].nrun) {
				real_lit(pv, &o->netz[i], hilite);
			}
		}
		if (it->kind != ITEM_NET && pv->ls[it->a].shown &&
		    !drawn_before(&pv->vg, k)) {
			real_lit(pv, &o->f, hilite);
		}
	}
	for (size_t k = 0; k < pv->vg.nitem; k++) {
		const struct vg_item *it = &pv->vg.item[k];
		const struct own *o = it->own;

		if (it->kind == ITEM_TRACK && o->seg >= 0 &&
		    pv->ls[it->a].shown) {
			real_lit(pv, &o->sf, amber);
		}
	}
}

// The layers shown not of the board as made, of the side seen or of
// none, in their colors: the opaque, then the others.
static void real_others(struct pcbv *pv, int seen)
{
	glEnable(GL_STENCIL_TEST);
	glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
	for (int opaque = 1; opaque >= 0; opaque--) {
		if (opaque) {
			glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
			glEnable(GL_SAMPLE_ALPHA_TO_ONE);
			sheet_draw(pv, sheet_black, 1); // As the fab drawing.
		}
		for (size_t i = 0; i < pv->nls; i++) {
			struct layer z = pv->ls[i];

			if (z.key == 'f') { // The fabrication drawing: black.
				memset(z.rgba, 0, sizeof z.rgba);
				z.rgba[3] = 1;
			}
			if (z.shown && !physical(&z) &&
			    pcb_layer_drawn(z.name, 1, seen) &&
			    (z.rgba[3] >= 1) == opaque) {
				draw_layer(pv, &z, 1);
			}
		}
		glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
		glDisable(GL_SAMPLE_ALPHA_TO_ONE);
	}
}

// r: the realistic view, or the layers' view, each with the layers it
// shows and its zones filled or outlined, as it left them.
static void real_key(struct pcbv *pv)
{
	int t = pv->solo;

	pv->real = !pv->real;
	pv->solo = pv->osolo;
	pv->osolo = t;
	t = pv->outline;
	pv->outline = pv->ooutline;
	pv->ooutline = t;
	for (size_t i = 0; i < pv->nls; i++) {
		struct layer *l = &pv->ls[i];
		size_t r = l->rank;

		t = l->shown;
		l->shown = l->oshown;
		l->oshown = t;
		t = l->was;
		l->was = l->owas;
		l->owas = t;
		l->rank = l->orank;
		l->orank = r;
	}
}

// The realistic view's layers as at first, its own (shown if the view
// shows, else other): those of the board as made shown, the rest
// (courtyards, paste, those not known) hidden, in the files' order.
static void real_defaults(struct pcbv *pv)
{
	for (size_t i = 0; i < pv->nls; i++) {
		struct layer *l = &pv->ls[i];
		int on = physical(l);

		if (pv->real) {
			l->shown = l->was = on;
			l->rank = i;
		} else {
			l->oshown = l->owas = on;
			l->orank = i;
		}
	}
}

// The state of the view, kept in a file beside the notes (pcbview(1),
// FILES): the view showing, the side seen, the turn, the zoom and the
// center, the bar; and of each view, the layers' and the realistic,
// the layers shown and hidden by name, those raised on top from the
// lowest (a group raised by one key joined by commas), the zones and
// the sheet.  A view is 0 the layers', 1 the realistic.
static const char *const view_names[2] = { "layers", "realistic" };

// Whether view v is the one showing (its layers in shown and rank).
static int view_showing(const struct pcbv *pv, int v)
{
	return (pv->real != 0) == v;
}

// Whether layer i's name is that of a layer before it.
static int named_before(const struct pcbv *pv, size_t i)
{
	for (size_t j = 0; j < i; j++) {
		if (!strcmp(pv->ls[j].name, pv->ls[i].name)) {
			return 1;
		}
	}
	return 0;
}

// The lines of view v into out.
static void view_put(FILE *out, const struct pcbv *pv, int v)
{
	int now = view_showing(pv, v);

	for (int on = 1; on >= 0; on--) {
		(void)fprintf(out, "%s.%s", view_names[v],
			      on ? "shown" : "hidden");
		for (size_t i = 0; i < pv->nls; i++) {
			const struct layer *l = &pv->ls[i];

			if (*l->name && !named_before(pv, i) &&
			    (now ? l->shown : l->oshown) == on) {
				(void)fprintf(out, " %s", l->name);
			}
		}
		(void)fputc('\n', out);
	}
	(void)fprintf(out, "%s.top", view_names[v]);
	for (size_t r = pv->nls; r <= pv->ranks; r++) {
		int first = 1;

		for (size_t i = 0; i < pv->nls; i++) {
			const struct layer *l = &pv->ls[i];

			if (*l->name && !named_before(pv, i) &&
			    (now ? l->rank : l->orank) == r) {
				(void)fprintf(out, "%s%s", first ? " " : ",",
					      l->name);
				first = 0;
			}
		}
	}
	(void)fprintf(out, "\n%s.zones %s\n%s.sheet %s\n", view_names[v],
		      (now ? pv->outline : pv->ooutline) ? "outline" : "fill",
		      view_names[v], pv->sheet_on[v] ? "on" : "off");
}

// The text of the file of the view as it is.
static char *view_text(const struct pcbv *pv)
{
	char *buf = NULL;
	size_t len = 0;
	FILE *out = open_memstream(&buf, &len);

	if (!out) {
		out_of_memory();
	}
	(void)fprintf(out,
		      "realistic %d\nview %s\nrotate %d\nzoom %.17g\n"
		      "center %.17g %.17g\nbar %s\n",
		      pv->real != 0, pv->vg.flip ? "bottom" : "top",
		      (pv->vg.turn & 3) * QUARTER_TURN, pv->vg.zoom, pv->vg.x,
		      pv->vg.y, pv->bar_on ? "on" : "off");
	view_put(out, pv, 0);
	view_put(out, pv, 1);
	if (fclose(out) != 0 || !buf) {
		out_of_memory();
	}
	return buf;
}

// Writes the file of the view if the view changed since it was last
// written, but while a button is down or the files are waited for.
static void view_save(struct pcbv *pv)
{
	if (*pv->vg.view_path && !pv->vg.waiting && !pv->vg.down) {
		vg_view_write(&pv->vg, view_text(pv));
	}
}

// The layers named name, of view v, shown or hidden; or with top
// raised to rank top.
static void view_layer(struct pcbv *pv, int v, const char *name, int on,
		       size_t top)
{
	int now = view_showing(pv, v);

	for (size_t i = 0; i < pv->nls; i++) {
		struct layer *l = &pv->ls[i];

		if (strcmp(l->name, name) != 0) {
			continue;
		}
		if (top) {
			*(now ? &l->rank : &l->orank) = top;
		} else if (now) {
			l->shown = l->was = on;
		} else {
			l->oshown = l->owas = on;
		}
	}
}

// A line of the file of the view, s (its newline cut), taken; whether
// it is one known.  *real is set by "realistic", *place by "zoom" and
// "center" (1 and 2).
static int view_line(struct pcbv *pv, char *s, int *real, int *place)
{
	char *k = token(&s, " \t");
	char *w = token(&s, " \t");
	const char *dot = k ? strchr(k, '.') : NULL;
	char *end = NULL;

	if (!k || !w) { // An empty list.
		return k && dot &&
		       (!strcmp(dot, ".top") || !strcmp(dot, ".shown") ||
			!strcmp(dot, ".hidden"));
	}
	if (!strcmp(k, "realistic") && (!strcmp(w, "0") || !strcmp(w, "1"))) {
		*real = *w == '1';
	} else if (!strcmp(k, "view") &&
		   (!strcmp(w, "top") || !strcmp(w, "bottom"))) {
		pv->vg.flip = *w == 'b';
	} else if (!strcmp(k, "rotate") &&
		   (!strcmp(w, "0") || !strcmp(w, "90") || !strcmp(w, "180") ||
		    !strcmp(w, "270"))) {
		pv->vg.turn = (int)strtol(w, NULL, 10) / QUARTER_TURN;
	} else if (!strcmp(k, "zoom")) {
		double z = strtod(w, &end);

		if (*end || !isfinite(z) || z <= 0) {
			return 0;
		}
		pv->vg.zoom = z;
		*place |= 1;
	} else if (!strcmp(k, "center")) {
		const char *y = token(&s, " \t");
		double cx = strtod(w, &end);
		double cy = 0;

		if (*end || !y) {
			return 0;
		}
		cy = strtod(y, &end);
		if (*end || !isfinite(cx) || !isfinite(cy)) {
			return 0;
		}
		pv->vg.x = cx;
		pv->vg.y = cy;
		*place |= 2;
	} else if (!strcmp(k, "bar") &&
		   (!strcmp(w, "on") || !strcmp(w, "off"))) {
		pv->bar_on = w[1] == 'n';
	} else if (dot) {
		int v = -1;

		for (int i = 0; i < 2; i++) {
			if ((size_t)(dot - k) == strlen(view_names[i]) &&
			    !strncmp(k, view_names[i], (size_t)(dot - k))) {
				v = i;
			}
		}
		if (v < 0) {
			return 0;
		}
		dot++;
		if (!strcmp(dot, "shown") || !strcmp(dot, "hidden")) {
			for (; w; w = token(&s, " \t")) {
				view_layer(pv, v, w, *dot == 's', 0);
			}
		} else if (!strcmp(dot, "top")) {
			for (; w; w = token(&s, " \t")) {
				char *g = w;

				pv->ranks++;
				for (char *n = token(&g, ","); n;
				     n = token(&g, ",")) {
					view_layer(pv, v, n, 1, pv->ranks);
				}
			}
		} else if (!strcmp(dot, "zones") &&
			   (!strcmp(w, "fill") || !strcmp(w, "outline"))) {
			*(view_showing(pv, v) ? &pv->outline : &pv->ooutline) =
				*w == 'o';
		} else if (!strcmp(dot, "sheet") &&
			   (!strcmp(w, "on") || !strcmp(w, "off"))) {
			pv->sheet_on[v] = w[1] == 'n';
		} else {
			return 0;
		}
	} else {
		return 0;
	}
	return 1;
}

// The view as the file of the view keeps it, if there is one: its
// lines known taken, a layer of a name not shown left as it is; the
// first line not known said on stderr.  The zoom and the center, both
// given, are the view's, not fitted.
static void view_load(struct pcbv *pv)
{
	FILE *f = *pv->vg.view_path ? fopen(pv->vg.view_path, "r") : NULL;
	char *line = NULL;
	size_t cap = 0;
	long bad = 0;
	int real = 0;
	int place = 0;

	if (!f) {
		return;
	}
	for (long ln = 1; get_line(&line, &cap, f) >= 0; ln++) {
		line[strcspn(line, "\r\n")] = 0;
		if (*line && !view_line(pv, line, &real, &place) && !bad) {
			bad = ln;
		}
	}
	free(line);
	(void)fclose(f);
	if (bad) {
		(void)fprintf(stderr,
			      "%s:%ld: not a line of the view, passed over\n",
			      pv->vg.view_path, bad);
	}
	if (real) {
		real_key(pv);
	}
	if (place == 3) {
		pv->vg.fresh = 0;
	}
}

static void real_draw(struct pcbv *pv)
{
	int seen = pv->vg.flip ? -1 : 1;
	double board[3], copper[3];

	pv->plain = 1;
	real_quad(pv, real_top, real_bottom);
	glEnable(GL_STENCIL_TEST);
	glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glEnable(GL_SAMPLE_ALPHA_TO_ONE);
	if (real_stencil(pv, seen)) {
		over(real_mask, real_body, board);
		over(real_mask, real_finish, copper);
	} else {
		memcpy(board, real_body, sizeof board);
		memcpy(copper, real_copper, sizeof copper);
	}
	// The ground of the board, under the mask and in its openings; then
	// the layers, each sample once (the first bit, inverted from 0).
	glStencilMask(0);
	glStencilFunc(GL_EQUAL, REAL_BOARD, REAL_BOARD | REAL_OPEN);
	real_quad(pv, board, board);
	glStencilFunc(GL_EQUAL, REAL_BOARD | REAL_OPEN, REAL_BOARD | REAL_OPEN);
	real_quad(pv, real_body, real_body);
	glStencilMask(1);
	glStencilOp(GL_KEEP, GL_KEEP, GL_INVERT);
	real_layers(pv, seen, 0, copper, REAL_BOARD);
	real_layers(pv, seen, 0, real_finish, REAL_BOARD | REAL_OPEN);
	real_raised(pv, seen, copper);
	real_layers(pv, seen, seen > 0 ? 's' : 'k', real_silk, REAL_BOARD);
	glStencilMask(~0U);
	glClear(GL_STENCIL_BUFFER_BIT);
	glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glDisable(GL_SAMPLE_ALPHA_TO_ONE);
	glDisable(GL_STENCIL_TEST);
	real_others(pv, seen);
	real_selected(pv);
	pv->plain = 0;
	glDepthMask(GL_TRUE);
	glDepthRange(0, 1);
	glDisable(GL_STENCIL_TEST);
}

// How a move shows item it of layer l; NULL as the file has it.
static const struct vg_turn *item_turn(const struct layer *l,
				       const struct silk_item *it)
{
	const struct vg_turn *on =
		it->statement >= 0 ? &l->f.source[it->statement].on : NULL;

	return on && vg_turns(on) ? on : NULL;
}

static void draw(struct vg *vg)
{
	static const struct vg_turn unmoved;
	struct pcbv *pv = vg->user;

	// The nets selected whole and the parts and nets of the note under
	// the pointer, for color and lit_run.
	pv->lit = xrealloc(pv->lit, vg->nnets + 1);
	pv->nlit = vg->nnets;
	memset(pv->lit, 0, vg->nnets + 1);
	for (size_t k = 0; k < vg->nitem; k++) {
		long n = vg->item[k].a;

		if (vg->item[k].kind == ITEM_NET && n >= 0 &&
		    (size_t)n < pv->nlit) {
			pv->lit[n] = 1;
		}
	}
	for (size_t n = 0; n < pv->nlit; n++) {
		pv->lit[n] |= (unsigned char)vg_note_names(vg, -1, (int)n);
	}
	pv->hint = xrealloc(pv->hint, vg->nparts + 1);
	pv->nhint = vg->nparts;
	for (size_t p = 0; p < pv->nhint; p++) {
		pv->hint[p] = (unsigned char)vg_note_names(vg, (int)p, -1);
	}
	// The texts selected, lit where a move shows them.
	for (size_t k = 0; k < vg->nitem; k++) {
		const struct vg_item *it = &vg->item[k];
		struct own *o = it->own;

		if (it->kind == ITEM_SILK) {
			const struct layer *l = &pv->ls[it->a];
			const struct vg_turn *on =
				item_turn(l, &l->items[it->b]);

			vg_turn_part(vg, &o->f, -1, -1, on ? on : &unmoved);
		}
	}
	sheet_make(pv);
	if (pv->real) {
		real_draw(pv);
		return;
	}
	glEnable(GL_STENCIL_TEST);
	glEnable(GL_DEPTH_TEST);
	// The coverage of a fragment becomes that of its samples, so the
	// stencil and the depth take the soft edge sample by sample, and a
	// sample it covers takes the whole color: strokes that overlap make
	// their union, with no seam.
	glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glEnable(GL_SAMPLE_ALPHA_TO_ONE);
	glDepthFunc(GL_LEQUAL);
	glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
	sort_layers(pv);
	for (size_t o = pv->nls; o-- > 0;) {
		size_t i = pv->order[o];

		if (pv->ls[i].shown && pv->ls[i].rgba[3] >= 1 &&
		    pv->ls[i].key != 'e') {
			draw_layer(pv, &pv->ls[i], depth_of(pv, i, 1));
		}
	}
	sheet_draw(pv, sheet_ink, 1);
	glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
	glDisable(GL_SAMPLE_ALPHA_TO_ONE);
	for (size_t o = 0; o < pv->nls; o++) {
		size_t i = pv->order[o];

		if (pv->ls[i].shown && pv->ls[i].rgba[3] < 1) {
			draw_layer(pv, &pv->ls[i], depth_of(pv, i, 1));
		}
	}
	draw_selected(pv);
	zone_edges(pv);
	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].shown && pv->ls[i].names) {
			names_of(pv, &pv->ls[i], depth_of(pv, i, NAMES_WITHIN));
		}
	}
	via_names_of(pv);
	glDepthMask(GL_TRUE);
	glDepthRange(0, 1);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_STENCIL_TEST);
	// The outline over all.
	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].shown && pv->ls[i].key == 'e') {
			pv->now = &pv->ls[i];
			vg_draw(&pv->vg, &pv->ls[i].f, dark, color);
		}
	}
}

// The keys of the bar, from the top down, each with its layer on top as
// the board is seen, then w if there is a sheet, and z last; returns
// how many.
static int bar_keys(struct pcbv *pv, int keys[BAR_MAX],
		    const struct layer *of[BAR_MAX])
{
	int n = 0;

	for (const char *o = "t123456789bskhpyedf"; *o; o++) {
		long best = -1;

		for (size_t i = 0; i < pv->nls; i++) {
			if (pv->ls[i].key == *o &&
			    (best < 0 ||
			     rank_of(pv, i) > rank_of(pv, (size_t)best))) {
				best = (long)i;
			}
		}
		if (best >= 0) {
			keys[n] = (unsigned char)*o;
			of[n++] = &pv->ls[best];
		}
	}
	if (pv->sheet_f.nrun) {
		keys[n] = 'w';
		of[n++] = NULL;
	}
	keys[n] = 'z';
	of[n++] = NULL;
	return n;
}

// The cells of the bar's keys, in pixels: a character of the stroke font
// and margins 5 wide; as tall as vg_corner's box, the descenders in it.
#define KEY_H ((VG_CAP * 4 / 3) + 12)

static double key_w(void)
{
	return stroke_width("m", VG_CAP) + (2 * KEY_MARGIN);
}

// The key of the bar at a point, or 0.
static int bar_at(struct pcbv *pv, int x, int y)
{
	int keys[BAR_MAX];
	int n = bar_keys(pv, keys, (const struct layer *[BAR_MAX]){ 0 });
	int i = (int)(x / key_w());

	return pv->bar_on && x >= 0 && y >= 0 && y < KEY_H && i < n ? keys[i] :
								      0;
}

// The bar: a shown layer's key on its color, in black or white as the
// color is light or dark, a hidden one's plain, w on gray while the sheet
// shows, z on gray while the
// zones are filled, the key of the layer on top underlined; the name of
// the key under the pointer under it.
// The box in the upper right corner of item it selected alone: its
// line; of a track with a segment clicked, what it says of the segment
// on a line of its own.
static void corner(struct pcbv *pv, const struct vg_item *it)
{
	const struct own *o = it->own;
	char s[2 * NET_LEN];

	if (it->kind != ITEM_TRACK || o->seg < 0) {
		vg_corner(&pv->vg, it->line);
		return;
	}
	// It fits: the line is of that size.
	(void)snprintf(s, sizeof s, "%.*s%s\n%.*s", o->head, it->line,
		       it->line + o->tail, o->tail - o->head - SEG_GAP,
		       it->line + o->head + SEG_GAP);
	vg_corner(&pv->vg, s);
}

static void overlay(struct vg *vg)
{
	struct pcbv *pv = vg->user;

	static const double gray[4] = { 0.8, 0.8, 0.8, 1 };
	static const char *const names[] = {
		"t top copper (F.Cu)",
		"b bottom copper (B.Cu)",
		"s top silkscreen",
		"k bottom silkscreen",
		"h solder mask",
		"p solder paste",
		"y courtyards",
		"e board edge",
		"d drill holes",
		"f fabrication drawing",
		"w sheet",
		"z zones: filled",
		"Z zones: outlines",
	};
	const struct layer *of[BAR_MAX];
	int keys[BAR_MAX];
	int n = bar_keys(pv, keys, of);
	int top = top_key(pv);

	view_save(pv); // The view as this frame shows it, if it changed.
	double cw = key_w();
	double ch = KEY_H;

	// The track, via, zone, silk item or net selected alone, in the
	// upper right corner: its line, and a track's segment clicked.
	if (vg_alone(vg)) {
		corner(pv, &vg->item[0]);
	}

	for (int i = 0; pv->bar_on && i < n; i++) {
		const double *c = of[i] ? of[i]->rgba : gray;
		int on = of[i]		? of[i]->shown :
			 keys[i] == 'w' ? pv->sheet_on[pv->real != 0] :
					  !pv->outline;
		char k[2] = { (char)keys[i], 0 };
		char name[KEY_NAME_LEN];
		double lum =
			(c[0] * LUMA_R) + (c[1] * LUMA_G) + (c[2] * LUMA_B_BAR);

		glColor3d(1, 1, 1);
		if (on) {
			glColor3dv(c);
			glRectd(i * cw, pv->vg.h, (i + 1) * cw, pv->vg.h - ch);
			glColor3d(lum <= LIGHT, lum <= LIGHT, lum <= LIGHT);
		}
		vg_stroke(&pv->vg, (i * cw) + KEY_MARGIN,
			  pv->vg.h - KEY_TOP - VG_CAP, k);
		// The layer drawn on top, underlined under the descenders.
		if (keys[i] == top) {
			glRectd((i * cw) + 4, pv->vg.h - ch + 2,
				((i + 1) * cw) - 4, pv->vg.h - ch + 4);
		}
		if (keys[i] != pv->hover) {
			continue;
		}
		// Both fit: the names are short.
		(void)snprintf(name, sizeof name, "inner %c (In%c.Cu)", k[0],
			       k[0]);
		for (size_t j = 0; j < sizeof names / sizeof *names; j++) {
			if (names[j][0] ==
			    (keys[i] == 'z' && pv->outline ? 'Z' : k[0])) {
				(void)snprintf(name, sizeof name, "%s",
					       names[j] + 2);
			}
		}
		glColor3d(NAME_GROUND, NAME_GROUND, NAME_GROUND);
		glRectd(i * cw, pv->vg.h - ch - 2,
			(i * cw) + (2 * NAME_MARGIN) +
				stroke_width(name, VG_CAP),
			pv->vg.h - (2 * ch) - 2);
		glColor3d(1, 1, 1);
		vg_stroke(&pv->vg, (i * cw) + NAME_MARGIN,
			  pv->vg.h - ch - NAME_MARGIN - VG_CAP, name);
	}
	// Seen from below: said right of the bar.
	if (pv->vg.flip) {
		double x = pv->bar_on ? n * cw : 0;

		glColor3d(NAME_GROUND, NAME_GROUND, NAME_GROUND);
		glRectd(x, pv->vg.h,
			x + (2 * NAME_MARGIN) + stroke_width("bottom", VG_CAP),
			pv->vg.h - ch);
		glColor3d(1, 1, 1);
		vg_stroke(&pv->vg, x + NAME_MARGIN, pv->vg.h - KEY_TOP - VG_CAP,
			  "bottom");
	}
}

// A pad of a layer's file: its box, its net, its pin's number and the
// pin (REF.PIN, "" for none) at its middle (x, y).
struct pad {
	double b[4], x, y;
	char net[NET_NAME_LEN], num[NUM_LEN], pin[PIN_LEN];
};

// The files of the names of one kind, of pads or of tracks: the text of
// each size as it is written, a temporary file opened when a name of the
// size comes.
struct sizes {
	FILE *out[NAMES];
};

// The text of a name, centered at (x, y), turned a degrees on the
// window and upright, of the size s, into the stream of its size, as it
// reads seen as view says (seen_as): from below mirrored on the board.
static void name(struct sizes *o, const char *text, double x, double y,
		 double a, double s, int view)
{
	int b = 0;
	int flip = view / 4;
	double r = 0;

	a -= (view % 4) * QUARTER_TURN;
	r = (flip ? -a : a) * PI / HALF_TURN;

	while (b < NAMES && ldexp(1, b + 1 - NAME_EXP) <= s) {
		b++; // The file of sizes from 2^(b - NAME_EXP) mm.
	}
	if (s < ldexp(1, -NAME_EXP) || b >= NAMES || !*text) {
		return;
	}
	if (!o->out[b]) {
		o->out[b] = tmpfile();
		if (!o->out[b]) {
			return;
		}
	}
	// The middle of the capitals on (x, y); an error shows as the file
	// is read back.
	(void)fprintf(o->out[b], "text %.5f %.3f 1 %.5f %.5f %s\n",
		      flip ? -s : s, flip ? -a : a, x + (s * sin(r) / 2),
		      y - (s * cos(r) / 2), text);
}

// The names of a pad as KiCad lays them out: its number over its net,
// along its longer side, each as large as fits, as seen as view says.
static void pad_names(struct sizes *o, const struct pad *p, int view)
{
	double w = p->b[2] - p->b[0];
	double h = p->b[3] - p->b[1];
	double x = (p->b[0] + p->b[2]) / 2;
	double y = (p->b[1] + p->b[3]) / 2;
	int up = h > TALL * w;
	double along = up ? h : w;
	double across = up ? w : h;
	int high = (up + view) % 2; // Upright on the window.
	double a = high ? QUARTER_TURN : 0;
	double ux = high ? -1 : 0; // Across, the upper side, on the window;
	double uy = high ? 0 : 1;
	double tn = stroke_width(p->num, 1);
	double tw = stroke_width(p->net, 1);

	for (int t = 0; t < view % 4; t++) { // on the board.
		double v = ux;

		ux = uy;
		uy = -v;
	}
	ux *= view / 4 ? -1 : 1;
	if (*p->num && *p->net) {
		double sn = fmin(across * NUM_HEIGHT,
				 ALONG_FILL * along / fmax(tn, TEXT_LEAST));
		double sw = fmin(across * NET_HEIGHT,
				 ALONG_FILL * along / fmax(tw, TEXT_LEAST));

		name(o, p->num, x + (ux * across * NUM_OFF),
		     y + (uy * across * NUM_OFF), a, sn, view);
		name(o, p->net, x - (ux * across * NET_OFF),
		     y - (uy * across * NET_OFF), a, sw, view);
	} else if (*p->num || *p->net) {
		const char *t = *p->num ? p->num : p->net;
		double tt = *p->num ? tn : tw;

		name(o, t, x, y, a,
		     fmin(across * ONE_HEIGHT,
			  ALONG_FILL * along / fmax(tt, TEXT_LEAST)),
		     view);
	}
}

// The names of a track: its net along each of its segments long enough
// for it, its capitals half its width high, upright as seen as view
// says.
static void track_names(struct sizes *o, const char *net, const double *v,
			int n, int view)
{
	double s = v[0] / 2;
	double tw = stroke_width(net, s);

	for (int k = 1; k + 3 < n; k += 2) {
		double dx = v[k + 2] - v[k];
		double dy = v[k + 3] - v[k + 1];
		double a = (atan2(dy, view / 4 ? -dx : dx) * HALF_TURN / PI) +
			   ((view % 4) * QUARTER_TURN);

		if (hypot(dx, dy) < tw * TRACK_ROOM || s <= 0) {
			continue;
		}
		if (a > HALF_TURN) {
			a -= 2 * HALF_TURN;
		}
		if (a > UPRIGHT_MOST || a < UPRIGHT_LEAST) {
			a += a > 0 ? -HALF_TURN : HALF_TURN; // Upright.
		}
		name(o, net, (v[k] + v[k + 2]) / 2, (v[k + 1] + v[k + 3]) / 2,
		     a, s, view);
	}
}

// The name of a via: its net, centered, level, as large as its box fits
// in the via's ring, its diagonal ALONG_FILL of the diameter, its
// capitals no higher than a pad's name alone, as seen as view says.
static void via_name(struct sizes *o, const struct via *v, int view)
{
	double tw = fmax(stroke_width(v->net, 1), TEXT_LEAST);

	name(o, v->net, v->x, v->y, 0,
	     fmin(v->d * ONE_HEIGHT, ALONG_FILL * v->d / hypot(tw, 1)), view);
}

// The pad of the layer (x, y) is in, NULL for none.
static const struct pad *pad_at(const struct names *nm, double x, double y)
{
	for (size_t i = 0; i < nm->npads; i++) {
		const double *b = nm->pads[i].b;

		if (x >= b[0] - PAD_SLACK && x <= b[2] + PAD_SLACK &&
		    y >= b[1] - PAD_SLACK && y <= b[3] + PAD_SLACK) {
			return &nm->pads[i];
		}
	}
	return NULL;
}

// What make_names keeps as it reads a layer: the names, the streams of
// the names of the pads and of the tracks, from above and from below,
// the net and its class of the
// records that follow, the pads, whether the records are a part's or a
// zone's, and whether they are dark.
struct reader {
	struct names *nm;
	struct sizes out[VIEWS][2]; // [seen_as][a track's]
	char net[NET_NAME_LEN], klass[CLASS_LEN];
	struct pad *pads;
	size_t npad;
	int in_part, in_zone, clear;
};

static void out_of_memory(void)
{
	(void)fprintf(stderr, "pcbview: out of memory\n");
	exit(2);
}

static void no_temp(void)
{
	(void)fprintf(stderr, "pcbview: cannot write a temporary file\n");
	exit(2);
}

// A net record: net NAME [class CLASS].
static void net_record(struct reader *rd, char *line)
{
	char *c = line + 3 + !!line[3];

	c += strcspn(c, " ");
	*rd->klass = 0;
	if (starts(c, " class ")) {
		xsnprintf(rd->klass, "%s", c + strlen(" class "));
	}
	*c = 0;
	xsnprintf(rd->net, "%s", line[3] ? line + 4 : "");
}

// A pin record: the number of the pin to the pads it is in the middle of.
static void pin_record(struct reader *rd, const char *line)
{
	const char *r = line;
	char pin[PIN_LEN];
	double px = NAN;
	double py = NAN;

	if (scan(&r, "pin %255s %lf %lf", pin, &px, &py) != 3 ||
	    !strrchr(pin, '.')) {
		return;
	}
	for (size_t i = 0; i < rd->npad; i++) {
		const double *b = rd->pads[i].b;

		if (fabs(((b[0] + b[2]) / 2) - px) < PIN_TOL &&
		    fabs(((b[1] + b[3]) / 2) - py) < PIN_TOL) {
			xsnprintf(rd->pads[i].num, "%s", strrchr(pin, '.') + 1);
			xsnprintf(rd->pads[i].pin, "%s", pin);
			rd->pads[i].x = px;
			rd->pads[i].y = py;
		}
	}
}

// A line of a net out of any part, its n numbers v: its names, and a
// track of it.
static void track_record(struct reader *rd, const double *v, int n)
{
	struct names *nm = rd->nm;
	struct track *t = NULL;

	for (int f = 0; f < VIEWS; f++) {
		track_names(&rd->out[f][1], rd->net, v, n, f);
	}
	if (n < TRACK_LEAST) {
		return;
	}
	t = realloc(nm->tracks, (nm->ntracks + 1) * sizeof *nm->tracks);
	if (!t) {
		out_of_memory();
	}
	nm->tracks = t;
	t = &nm->tracks[nm->ntracks];
	memcpy(t->net, rd->net, sizeof t->net);
	memcpy(t->klass, rd->klass, sizeof t->klass);
	t->w = v[0];
	t->n = (n - 1) / 2;
	t->xy = malloc((size_t)(n - 1) * sizeof *t->xy);
	if (!t->xy) {
		return;
	}
	memcpy(t->xy, v + 1, (size_t)(n - 1) * sizeof *t->xy);
	nm->ntracks++;
}

// A polygon or a disk of a part, its n numbers v: a pad, its box.
static void pad_record(struct reader *rd, const double *v, int n)
{
	struct pad *q = realloc(rd->pads, (rd->npad + 1) * sizeof *rd->pads);

	if (!q) {
		out_of_memory();
	}
	rd->pads = q;
	q = &rd->pads[rd->npad++];
	memset(q, 0, sizeof *q);
	memcpy(q->net, rd->net, sizeof q->net);
	q->b[0] = q->b[1] = NONE_YET;
	q->b[2] = q->b[3] = -NONE_YET;
	for (int k = 0; k + 1 < n && n != 3; k += 2) {
		q->b[0] = fmin(q->b[0], v[k]);
		q->b[1] = fmin(q->b[1], v[k + 1]);
		q->b[2] = fmax(q->b[2], v[k]);
		q->b[3] = fmax(q->b[3], v[k + 1]);
	}
	if (n == 3) {
		q->b[0] = v[0] - v[2];
		q->b[1] = v[1] - v[2];
		q->b[2] = v[0] + v[2];
		q->b[3] = v[1] + v[2];
	}
}

// A line of a part, its width and two ends v: an oval pad, its box.
static void oval_record(struct reader *rd, const double *v)
{
	const double r = v[0] / 2;
	const double box[4] = { fmin(v[1], v[3]) - r, fmin(v[2], v[4]) - r,
				fmax(v[1], v[3]) + r, fmax(v[2], v[4]) + r };

	pad_record(rd, box, 4);
}

// A dark disk of a net out of any part and any zone, its numbers v: a
// via.
static void via_record(struct reader *rd, const double *v)
{
	struct names *nm = rd->nm;
	struct via *q = realloc(nm->vias, (nm->nvias + 1) * sizeof *nm->vias);

	if (!q) {
		out_of_memory();
	}
	nm->vias = q;
	q = &nm->vias[nm->nvias++];
	q->x = v[0];
	q->y = v[1];
	q->d = 2 * v[2];
	memcpy(q->net, rd->net, sizeof q->net);
}

// A zone record, of the net: a zone of the layer begins.
static void zone_open(struct reader *rd, const char *net)
{
	struct names *nm = rd->nm;
	struct zone *z = realloc(nm->zones, (nm->nzones + 1) * sizeof *z);

	if (!z) {
		out_of_memory();
	}
	nm->zones = z;
	z = &nm->zones[nm->nzones++];
	xsnprintf(z->net, "%s", net);
	z->first = nm->nzrecs;
	z->b[0] = z->b[1] = NONE_YET;
	z->b[2] = z->b[3] = -NONE_YET;
}

// Grows box b by the n points xy, each by r.
static void grow(double b[4], const double *xy, int n, double r)
{
	for (int k = 0; k + 1 < 2 * n; k += 2) {
		b[0] = fmin(b[0], xy[k] - r);
		b[1] = fmin(b[1], xy[k + 1] - r);
		b[2] = fmax(b[2], xy[k] + r);
		b[3] = fmax(b[3], xy[k + 1] + r);
	}
}

// A drawing of the zone open, or a clear one, line its text: all its
// numbers (an outline may have many), and its box.
static void zone_record(struct reader *rd, const char *line)
{
	struct names *nm = rd->nm;
	struct zrec *z = realloc(nm->zrecs, (nm->nzrecs + 1) * sizeof *z);
	const char *p = line + strlen("poly");
	char *end = NULL;
	size_t cap = 0;
	double d = strtod(p, &end);

	if (!z) {
		out_of_memory();
	}
	nm->zrecs = z;
	z = &nm->zrecs[nm->nzrecs];
	memset(z, 0, sizeof *z);
	z->kind = line[0];
	z->zone = rd->clear || !nm->nzones ? -1 : (int)nm->nzones - 1;
	while (end != p) {
		if ((size_t)z->n == cap) {
			double *v = realloc(z->v, (2 * cap + 1) * sizeof *v);

			if (!v) {
				out_of_memory();
			}
			z->v = v;
			cap = (2 * cap) + 1;
		}
		z->v[z->n++] = d;
		p = end;
		d = strtod(p, &end);
	}
	z->b[0] = z->b[1] = NONE_YET;
	z->b[2] = z->b[3] = -NONE_YET;
	if (z->kind == 'd' && z->n == 3) {
		grow(z->b, z->v, 1, z->v[2]);
	} else if (z->kind == 'l' && z->n >= 3 && z->v[0] > 0) {
		grow(z->b, z->v + 1, (z->n - 1) / 2, z->v[0] / 2);
	} else if (z->kind == 'p' && z->n >= 6) {
		grow(z->b, z->v, z->n / 2, 0);
	} else {
		free(z->v); // Draws nothing.
		return;
	}
	if (z->zone >= 0) {
		double *b = nm->zones[z->zone].b;

		grow(b, z->b, 1, 0);
		grow(b, z->b + 2, 1, 0);
	}
	nm->nzrecs++;
}

// A record of the layer.
static void record(struct reader *rd, char *line)
{
	double v[NUMS];
	int n = 0;
	char *p = line + strcspn(line, " \n");
	char *end = NULL;

	line[strcspn(line, "\n")] = 0;
	if (starts(line, "net") && (!line[3] || line[3] == ' ')) {
		net_record(rd, line);
		return;
	}
	if (starts(line, "part") && (!line[4] || line[4] == ' ')) {
		rd->in_part = line[4] == ' ';
		return;
	}
	if (starts(line, "pin")) {
		pin_record(rd, line);
		return;
	}
	if (starts(line, "zone ") || !strcmp(line, "end")) {
		rd->in_zone = line[0] == 'z';
		if (rd->in_zone) {
			zone_open(rd, line + strlen("zone "));
		}
		return;
	}
	if (!strcmp(line, "dark") || !strcmp(line, "clear")) {
		rd->clear = line[0] == 'c';
		return;
	}
	if (!starts(line, "line ") && !starts(line, "poly ") &&
	    !starts(line, "disk ")) {
		return;
	}
	if (rd->clear || rd->in_zone) {
		zone_record(rd, line);
	}
	while (n < NUMS && (v[n] = strtod(p, &end), end != p)) {
		p = end;
		n++;
	}
	if (line[0] == 'l' && !rd->in_part && *rd->net) {
		track_record(rd, v, n);
	} else if (rd->in_part && line[0] == 'l' && n == OVAL_NUMS) {
		oval_record(rd, v);
	} else if (rd->in_part && (line[0] == 'p' || n == 3) && n >= 3) {
		pad_record(rd, v, n);
	} else if (line[0] == 'd' && n == 3 && !rd->in_part && !rd->in_zone &&
		   !rd->clear && *rd->net) {
		via_record(rd, v);
	}
}

// Keeps the records of the names, from their streams, to be read as
// their view is seen (names_file).
static void load_names(struct names *nm, struct sizes out[VIEWS][2])
{
	for (int fl = 0; fl < VIEWS; fl++) {
		for (int k = 0; k < 2; k++) {
			for (int b = 0; b < NAMES; b++) {
				FILE *f = out[fl][k].out[b];

				if (f) {
					names_keep(f,
						   k ? &nm->track_src[fl][b] :
						       &nm->pad_src[fl][b]);
				}
			}
		}
	}
}

// Makes the names of a copper layer from its file: its pads (polygons,
// disks and lines of a part under a net), their numbers (its pin
// records) and its tracks (the lines of a net out of any part).
static struct names *make_names(FILE *in)
{
	char *line = NULL;
	size_t cap = 0;
	struct reader rd;

	memset(&rd, 0, sizeof rd);
	rd.nm = calloc(1, sizeof *rd.nm);
	if (!rd.nm) {
		out_of_memory();
	}
	while (get_line(&line, &cap, in) > 0) {
		record(&rd, line);
	}
	for (size_t i = 0; i < rd.npad; i++) {
		for (int f = 0; f < VIEWS; f++) {
			pad_names(&rd.out[f][0], &rd.pads[i], f);
		}
	}
	rd.nm->pads = rd.pads;
	rd.nm->npads = rd.npad;
	load_names(rd.nm, rd.out);
	free(line);
	return rd.nm;
}

// Vias in order of their centers, then of their nets.
static int by_place(const void *a, const void *b)
{
	const struct via *u = a;
	const struct via *v = b;

	if (u->x != v->x) {
		return u->x < v->x ? -1 : 1;
	}
	if (u->y != v->y) {
		return u->y < v->y ? -1 : 1;
	}
	return strcmp(u->net, v->net);
}

// Makes the names of the vias of all the layers of copper, once for
// each via, whatever layers it spans: one of the same center and net on
// another layer is the same via, and the smallest of its rings sizes
// its name.
static void make_via_names(struct pcbv *pv)
{
	struct sizes o[VIEWS];
	struct via *all = NULL;
	size_t n = 0;

	memset(o, 0, sizeof o);
	for (size_t i = 0; i < pv->nls; i++) {
		const struct names *nm = pv->ls[i].names;
		struct via *q = NULL;

		if (!nm || !nm->nvias) {
			continue;
		}
		q = realloc(all, (n + nm->nvias) * sizeof *all);
		if (!q) {
			out_of_memory();
		}
		all = q;
		memcpy(all + n, nm->vias, nm->nvias * sizeof *all);
		n += nm->nvias;
	}
	if (n) {
		qsort(all, n, sizeof *all, by_place);
	}
	for (size_t i = 0; i < n;) {
		size_t j = i + 1;
		struct via v = all[i];

		while (j < n && fabs(all[j].x - v.x) < JOIN_TOL &&
		       fabs(all[j].y - v.y) < JOIN_TOL &&
		       !strcmp(all[j].net, v.net)) {
			v.d = fmin(v.d, all[j++].d);
		}
		for (int f = 0; f < VIEWS; f++) {
			via_name(&o[f], &v, f);
		}
		i = j;
	}
	free(all);
	for (int f = 0; f < VIEWS; f++) {
		for (int b = 0; b < NAMES; b++) {
			if (o[f].out[b]) {
				names_keep(o[f].out[b], &pv->via_src[f][b]);
			}
		}
	}
}

// Whether layer i is one a click looks on: shown, and with only set
// (a rank of the raised) of that rank.
static int live(const struct pcbv *pv, size_t i)
{
	return pv->ls[i].shown && (!pv->only || pv->ls[i].rank == pv->only);
}

// The rank of the raised layers shown (by a layer key with Shift) next
// below rank r, as they are drawn, the higher on top; 0 for none.
static size_t raised_below(const struct pcbv *pv, size_t r)
{
	size_t best = 0;

	for (size_t i = 0; i < pv->nls; i++) {
		size_t k = pv->ls[i].rank;

		if (pv->ls[i].shown && k >= pv->nls && k < r && k > best) {
			best = k;
		}
	}
	return best;
}

// The side of the board whose parts a click or a box takes first: that
// of a layer raised on top (a layer key with Shift) above any raised
// layer of the other, else the side seen, the top (1) or the bottom (-1).
static int side_up(const struct pcbv *pv)
{
	size_t best = 0;
	int seen = pv->vg.flip ? -1 : 1;
	int side = seen;

	for (size_t i = 0; i < pv->nls; i++) {
		const struct layer *l = &pv->ls[i];

		// Raised: of a rank past those of the files' order.
		if (!l->shown || !l->side || l->rank < pv->nls ||
		    l->rank < best) {
			continue;
		}
		side = l->rank > best || l->side == side ? l->side : seen;
		best = l->rank;
	}
	return side;
}

// Whether a file is of a layer shown of the side up (side_up).
static int first(struct vg *vg, const struct vg_file *f)
{
	struct pcbv *pv = vg->user;

	for (size_t i = 0; i < pv->nls; i++) {
		if (&pv->ls[i].f == f) {
			return pv->ls[i].shown && pv->ls[i].side == side_up(pv);
		}
	}
	return 0;
}

// The part under (x, y), on the layers a click looks on (live), or
// with all shown within its courtyard with the courtyards hidden if it
// draws on a layer shown: of those of the side up first, of all if
// none is there.
static int pick_on(const struct pcbv *pv, double x, double y, double tol)
{
	const struct vg *vg = &pv->vg;
	int best = -1;
	double area = NONE_YET;
	int up = side_up(pv);
	unsigned char *seen = xrealloc(NULL, vg->nparts + 1);

	memset(seen, 0, vg->nparts + 1);
	for (size_t i = 0; i < pv->nls; i++) {
		const struct vg_file *f = &pv->ls[i].f;

		for (size_t k = 0; pv->ls[i].shown && k < f->nelem; k++) {
			seen[f->elem[k].part] = 1;
		}
	}
	for (int all = 0; best < 0 && all < 2; all++) {
		for (size_t i = 0; i < pv->nls; i++) {
			const struct layer *l = &pv->ls[i];
			int court = !pv->only && !l->shown && l->key == 'y';

			if ((live(pv, i) || court) && (all || l->side == up)) {
				vg_pick(&l->f, x, y, tol, court ? seen : NULL,
					&best, &area);
			}
		}
	}
	free(seen);
	return best;
}

// The part under (x, y) (pick_on): on the raised layers first, the
// highest raised first, then on all shown; with only set, on its
// layers alone.  The same in either view, each by the layers it shows.
static int pick(const struct vg *vg, double x, double y, double tol)
{
	struct pcbv *pv = vg->user;
	int best = -1;

	if (pv->only) {
		return pick_on(pv, x, y, tol);
	}
	for (size_t r = raised_below(pv, pv->ranks + 1); best < 0 && r;
	     r = raised_below(pv, r)) {
		pv->only = r;
		best = pick_on(pv, x, y, tol);
		pv->only = 0;
	}
	return best < 0 ? pick_on(pv, x, y, tol) : best;
}

// Shows or hides the layers of a key, or all (a) or none (A), or draws
// the zones the other way.
static int layer_key(struct vg *vg, KeySym k)
{
	struct pcbv *pv = vg->user;

	static const char shifted[] = "TBSKHPYED!@#$%^&*(";
	static const char plain[] = "tbskhpyed123456789";
	const char *at = k < ASCII_END && k ? strchr(shifted, (int)k) : NULL;
	int any = k == 'z' || k == 'a' || k == 'A';

	// The board seen from below, from above.
	if (k == XK_Next || k == XK_Prior) {
		pv->vg.flip = k == XK_Next;
		return 1;
	}
	// R: the view turned a quarter counterclockwise.
	if (k == 'R') {
		pv->vg.turn = (pv->vg.turn + 1) % 4;
		return 1;
	}
	// Esc: the selection is cleared (vgview's).
	if (k == XK_Escape) {
		return 1;
	}
	// r: the realistic view, or the layers again.
	if (k == 'r') {
		real_key(pv);
		return 1;
	}
	// 0: the layer on top alone; again, the layers as before.
	if (k == '0') {
		solo(pv);
		return 1;
	}
	// A shifted layer key: that layer on top, shown; again, back.
	if (at) {
		int lk = (unsigned char)plain[at - shifted];

		pv->ranks++;
		for (size_t i = 0; i < pv->nls; i++) {
			if (pv->ls[i].key == lk) {
				pv->ls[i].shown = 1;
				pv->ls[i].rank = pv->ranks;
			}
		}
		return 1;
	}

	for (size_t i = 0; (k == 'a' || k == 'A') && i < pv->nls; i++) {
		pv->ls[i].shown = k == 'a';
	}
	if (k == 'z') {
		pv->outline = !pv->outline;
	}
	if (k == 'l') {
		pv->bar_on = !pv->bar_on;
	}
	if (k == 'w') { // The sheet, in the view showing.
		pv->sheet_on[pv->real != 0] = !pv->sheet_on[pv->real != 0];
	}
	for (size_t i = 0; i < pv->nls; i++) {
		if (pv->ls[i].key && pv->ls[i].key == (int)k) {
			pv->ls[i].shown = !pv->ls[i].shown;
			any = 1;
		}
	}
	return any || k == 'l' || k == 'w';
}

// A key, and the box Space fits again, the fabrication drawing in it
// only while it is shown.
static int key(struct vg *vg, KeySym k)
{
	const struct pcbv *pv = vg->user;
	double box[4];
	int r = layer_key(vg, k);

	layers_box(pv, box);
	vg_box(vg, box);
	return r;
}

// The track under a point of the board within tol, on the copper shown
// from the layer on top down, out of the pads (a pad is its part's), and
// its layer into *layer; NULL for none.
static const struct track *track_at(struct pcbv *pv, double x, double y,
				    double tol, size_t *layer)
{
	const double p[2] = { x, y };

	sort_layers(pv);
	for (size_t o = pv->nls; o-- > 0;) {
		size_t i = pv->order[o];
		const struct names *nm = pv->ls[i].names;

		for (size_t k = 0; nm && live(pv, i) && k < nm->ntracks; k++) {
			const struct track *r = &nm->tracks[k];

			for (int j = 1; j < r->n; j++) {
				const double *a = &r->xy[(2 * j) - 2];
				const double *b = &r->xy[2 * (size_t)j];

				if (vg_seg_dist(p, a, b) <= r->w / 2 + tol &&
				    !pad_at(nm, x, y)) {
					*layer = i;
					return r;
				}
			}
		}
	}
	return NULL;
}

// Whether (x, y) is in what record z draws: in its polygon (by the
// crossings of a ray from it, so a hole joined to the outline by a slit
// is out), its disk, or within half its width of its line.
static int in_zrec(const struct zrec *z, double x, double y)
{
	const double p[2] = { x, y };
	const double *v = z->v;
	int in = 0;

	if (x < z->b[0] || x > z->b[2] || y < z->b[1] || y > z->b[3]) {
		return 0;
	}
	if (z->kind == 'd') {
		return hypot(x - v[0], y - v[1]) <= v[2];
	}
	if (z->kind == 'l') {
		for (int k = 1; k + 1 < z->n; k += 2) {
			const double *b = k + 3 < z->n ? &v[k + 2] : &v[k];

			if (vg_seg_dist(p, &v[k], b) <= v[0] / 2) {
				return 1;
			}
		}
		return 0;
	}
	for (int i = 0; i < z->n / 2; i++) {
		const double *a = &v[2 * i];
		const double *b = &v[2 * ((i + 1) % (z->n / 2))];

		if ((a[1] > y) != (b[1] > y) &&
		    x < a[0] + ((b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]))) {
			in = !in;
		}
	}
	return in;
}

// The zone of a layer whose copper is at (x, y) as its file draws it,
// of the last record there: a dark one of a zone, not a clear one,
// which erases; -1 for none.
static int zone_at(const struct names *nm, double x, double y)
{
	int z = -1;

	for (size_t i = 0; i < nm->nzrecs; i++) {
		if (in_zrec(&nm->zrecs[i], x, y)) {
			z = nm->zrecs[i].zone;
		}
	}
	return z;
}

// Whether (x, y) is in a via of the layer.
static int in_via(const struct names *nm, double x, double y)
{
	for (size_t i = 0; i < nm->nvias; i++) {
		const struct via *v = &nm->vias[i];

		if (hypot(x - v->x, y - v->y) <= v->d / 2) {
			return 1;
		}
	}
	return 0;
}

// The zone under a point of the board, on the copper shown from the
// layer on top down (the highest rank), and its layer into *layer; -1
// for none, or for a pad or a via above it or there, or with the zones
// drawn as outlines (z): what is not drawn is not picked.
static int zone_under(struct pcbv *pv, double x, double y, size_t *layer)
{
	size_t above = (pv->ranks + 1) * pv->nls; // A layer's place, unique.

	if (pv->outline) {
		return -1;
	}

	for (;;) {
		long top = -1;
		size_t at = 0;

		for (size_t i = 0; i < pv->nls; i++) {
			size_t p = (rank_of(pv, i) * pv->nls) + i;

			if (live(pv, i) && pv->ls[i].names && p < above &&
			    (top < 0 || p > at)) {
				top = (long)i;
				at = p;
			}
		}
		if (top < 0) {
			return -1;
		}
		const struct names *nm = pv->ls[top].names;
		int z = -1;

		if (pad_at(nm, x, y) || in_via(nm, x, y)) {
			return -1;
		}
		z = zone_at(nm, x, y);
		if (z >= 0) {
			*layer = (size_t)top;
			return z;
		}
		above = at;
	}
}

// The class of a net, by its net records in the files read; "" for
// none.
static const char *class_of(struct pcbv *pv, const char *net)
{
	for (size_t i = 0; i < pv->vg.nnets; i++) {
		if (!strcmp(pv->vg.nets[i], net)) {
			const char *c = vg_net_class(&pv->vg, (int)i);

			return c ? c : "";
		}
	}
	return "";
}

// Whether boxes a and b meet.
static int meet(const double a[4], const double b[4])
{
	return a[0] <= b[2] && a[2] >= b[0] && a[1] <= b[3] && a[3] >= b[1];
}

// Whether zone i of nm is of what zone_file takes: zone z, or with z
// -1 any zone of the net.
static int taken(const struct names *nm, int i, int z, const char *net)
{
	if (i < 0) {
		return 0;
	}
	if (z >= 0) {
		return i == z;
	}
	return !strcmp(nm->zones[i].net, net);
}

// Writes zone record r as its vec(5) record.
static void write_zrec(FILE *out, const struct zrec *r)
{
	const char *kind = "line";

	if (r->kind == 'p') {
		kind = "poly";
	} else if (r->kind == 'd') {
		kind = "disk";
	}
	(void)fprintf(out, "%s", kind);
	for (int j = 0; j < r->n; j++) {
		(void)fprintf(out, " %.5f", r->v[j]);
	}
	(void)fprintf(out, "\n");
}

// Reads into f, emptied first, zone z of the names nm of a layer, or
// with z -1 every zone of the net there: its copper, and the clear
// records after its first that may cut it, a zone of a file of their
// own, to be drawn brightened as its layer draws it.  Returns 0 for no
// such zone (f empty).
static int zone_file(struct pcbv *pv, const struct names *nm, const char *net,
		     int z, struct vg_file *f)
{
	double b[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	size_t from = nm ? nm->nzrecs : 0;
	FILE *out = NULL;
	int on = 1;

	vg_free(&pv->vg, f);
	for (size_t i = 0; nm && i < nm->nzones; i++) {
		const struct zone *zn = &nm->zones[i];

		if (!taken(nm, (int)i, z, net)) {
			continue;
		}
		from = zn->first < from ? zn->first : from;
		b[0] = fmin(b[0], zn->b[0]);
		b[1] = fmin(b[1], zn->b[1]);
		b[2] = fmax(b[2], zn->b[2]);
		b[3] = fmax(b[3], zn->b[3]);
	}
	if (!nm || from >= nm->nzrecs) {
		return 0;
	}
	out = tmpfile();
	if (!out) {
		return 0;
	}
	// An error of a write shows as the file is read back.
	(void)fprintf(out, "zone %s\n", net);
	for (size_t i = from; i < nm->nzrecs; i++) {
		const struct zrec *r = &nm->zrecs[i];
		int mine = taken(nm, r->zone, z, net);

		if (!mine && (r->zone >= 0 || !meet(r->b, b))) {
			continue;
		}
		if (mine != on) {
			on = mine;
			(void)fprintf(out, on ? "dark\n" : "clear\n");
		}
		write_zrec(out, r);
	}
	(void)fprintf(out, "end\n");
	if (!stream_rewind(out)) {
		no_temp();
	}
	vg_load_stream(&pv->vg, f, out, -1);
	(void)fclose(out);
	return 1;
}

// A new own of an item, empty.
static struct own *own_new(void)
{
	struct own *o = calloc(1, sizeof *o);

	if (!o) {
		out_of_memory();
	}
	o->seg = -1;
	return o;
}

// Frees what an item keeps: its file, or a net's zones.
static void item_free(struct vg *vg, struct vg_item *it)
{
	const struct pcbv *pv = vg->user;
	struct own *o = it->own;

	if (!o) {
		return;
	}
	vg_free(vg, &o->f);
	vg_free(vg, &o->sf);
	for (size_t i = 0; o->netz && i < pv->nls; i++) {
		vg_free(vg, &o->netz[i]);
	}
	free(o->netz);
	free(o);
}

// Reads what out draws (a track, a via or a silk item) into f.
static void read_drawn(struct pcbv *pv, struct vg_file *f, FILE *out)
{
	if (!stream_rewind(out)) {
		no_temp();
	}
	vg_load_stream(&pv->vg, f, out, -1);
	(void)fclose(out);
}

// "net NAME", "add net NAME": the net added to the selection whole, its
// pads, tracks and vias drawn brightened (color), and its zones, of
// each layer, as a zone selected is; its line CLASS:NET.  A name of no
// net adds nothing.
static void net(struct vg *vg, const char *name)
{
	struct pcbv *pv = vg->user;
	const char *c = class_of(pv, name);
	struct own *o = NULL;
	char line[NET_LEN];
	int any = vg_net_find(vg, name) >= 0;
	int n = 0;

	o = own_new();
	o->netz = calloc(pv->nls + 1, sizeof *o->netz);
	if (!o->netz) {
		out_of_memory();
	}
	for (size_t i = 0; i < pv->nls; i++) {
		if (zone_file(pv, pv->ls[i].names, name, -1, &o->netz[i])) {
			any = 1;
		}
	}
	n = any ? vg_net(vg, name) : -1;
	if (!any || vg_item_find(vg, ITEM_NET, n, 0) >= 0) {
		struct vg_item it = { .own = o };

		item_free(vg, &it);
		return;
	}
	// A text too long for the line is cut.
	if (snprintf(line, sizeof line, "%s%s%s", c, *c ? ":" : "", name) < 0) {
		*line = 0;
	}
	vg_item_add(vg, ITEM_NET, n, 0, name, line, o);
}

// The line of track t selected: CLASS:NET (NET for a net of no class),
// the width of t, and the length of all the tracks of its net on the
// layers of copper, in mm and in mil, into s.
static void track_line(struct pcbv *pv, const struct track *t, char *s,
		       size_t n)
{
	double len = 0;

	for (size_t i = 0; i < pv->nls; i++) {
		for (size_t k = 0;
		     pv->ls[i].names && k < pv->ls[i].names->ntracks; k++) {
			const struct track *r = &pv->ls[i].names->tracks[k];

			for (int j = 0; !strcmp(r->net, t->net) && j + 1 < r->n;
			     j++) {
				len += hypot(r->xy[(2 * j) + 2] -
						     r->xy[2 * (size_t)j],
					     r->xy[(2 * j) + 3] -
						     r->xy[(2 * j) + 1]);
			}
		}
	}
	// A text too long for the line is cut.
	if (snprintf(s, n,
		     "%s%s%s  width %.3f mm = %.1f mil  routed %.2f mm = %.1f "
		     "mil",
		     t->klass, *t->klass ? ":" : "", t->net, t->w,
		     t->w / MM_PER_MIL, len, len / MM_PER_MIL) < 0) {
		*s = 0;
	}
}

static void item_source(struct pcbv *pv, const struct silk_item *it, char *s,
			size_t n);

// The line of track t from its point k0 up to point k1 (not it), as
// its file would draw it, into f.
static void track_drawn(struct pcbv *pv, const struct track *t, int k0, int k1,
			struct vg_file *f)
{
	FILE *out = tmpfile();

	if (!out) {
		no_temp();
	}
	// An error of a write shows as the file is read back.
	(void)fprintf(out, "line %.5f", t->w);
	for (int j = 2 * k0; j < 2 * k1; j++) {
		(void)fprintf(out, " %.5f", t->xy[j]);
	}
	(void)fprintf(out, "\n");
	read_drawn(pv, f, out);
}

// Whether item it of the selection is item b of its kind on layer l: of
// a track, its segment seg or the track whole, or with seg -1 any of
// it; a via on whichever layer, by its center.
static int same_item(const struct pcbv *pv, const struct vg_item *it, int kind,
		     size_t l, size_t b, long seg)
{
	const struct own *o = it->own;

	if (it->kind != kind) {
		return 0;
	}
	if (kind == ITEM_VIA) {
		const struct via *v = &pv->ls[it->a].names->vias[it->b];
		const struct via *w = &pv->ls[l].names->vias[b];

		return fabs(v->x - w->x) < PIN_TOL &&
		       fabs(v->y - w->y) < PIN_TOL;
	}
	return it->a == (long)l && it->b == (long)b &&
	       (seg < 0 || o->seg < 0 || o->seg == seg);
}

// The first item of the selection that is (same_item), -1 for none.
static long item_in(const struct pcbv *pv, int kind, size_t l, size_t b,
		    long seg)
{
	for (size_t i = 0; i < pv->vg.nitem; i++) {
		if (same_item(pv, &pv->vg.item[i], kind, l, b, seg)) {
			return (long)i;
		}
	}
	return -1;
}

// Segment seg of track t clicked, amber, into o, and the line s of t
// (track_line; of size n) with what it is after the net: "segment K of
// N", its ends and its length in mm.
static void seg_put(struct pcbv *pv, const struct track *t, long seg,
		    struct own *o, char *s, size_t n)
{
	const double *p = &t->xy[2 * seg];
	char rest[NET_LEN];
	size_t k = strlen(t->net);
	int m = 0;

	k += *t->klass ? strlen(t->klass) + 1 : 0;
	(void)snprintf(rest, sizeof rest, "%s", s + k);
	// It fits: a few numbers, in half the room.
	m = snprintf(s + k, n - k,
		     "%*ssegment %ld of %d  %.4f %.4f to %.4f %.4f  %.3f mm",
		     SEG_GAP, "", seg + 1, t->n - 1, p[0], p[1], p[2], p[3],
		     hypot(p[2] - p[0], p[3] - p[1]));
	o->seg = seg;
	o->head = (int)k;
	o->tail = (int)k + m;
	(void)snprintf(s + o->tail, n - (size_t)o->tail, "%s", rest);
	track_drawn(pv, t, (int)seg, (int)seg + 2, &o->sf);
}

// Item b of its kind on layer l into the selection (a track, a via, a
// zone, a silk item), drawn brightened over its layer, with its line
// (as the corner shows it) and its name (its net, or a silk item's
// source); of a track, its segment seg clicked (-1 none: the track
// whole) amber, each segment an item; with flip, out of it if in.
static void item_put(struct pcbv *pv, int kind, size_t l, size_t b, long seg,
		     int flip)
{
	struct vg *vg = &pv->vg;
	const struct names *nm = pv->ls[l].names;
	long k = item_in(pv, kind, l, b, seg);
	int in = k >= 0;
	struct own *o = NULL;
	FILE *out = NULL;
	char line[2 * NET_LEN];
	char src[NET_LEN];

	for (; flip && k >= 0; k = item_in(pv, kind, l, b, seg)) {
		vg_item_drop(vg, (size_t)k);
	}
	if (in) {
		return;
	}
	o = own_new();
	if (kind == ITEM_TRACK) {
		const struct track *t = &nm->tracks[b];

		track_drawn(pv, t, 0, t->n, &o->f);
		track_line(pv, t, line, sizeof line / 2);
		if (seg >= 0 && seg + 1 < t->n) {
			seg_put(pv, t, seg, o, line, sizeof line);
		}
		(void)snprintf(src, sizeof src, "%s", t->net);
		vg_item_add(vg, kind, (long)l, (long)b, src, line, o);
		return;
	}
	if (kind == ITEM_ZONE) {
		const struct zone *zn = &nm->zones[b];
		const char *c = class_of(pv, zn->net);
		char layer[LAYER_LEN];

		if (!zone_file(pv, nm, zn->net, (int)b, &o->f)) {
			free(o);
			return;
		}
		vg_layer(pv->paths[l], layer, sizeof layer);
		(void)snprintf(src, sizeof src, "%s", zn->net);
		// A text too long for the line is cut.
		if (snprintf(line, sizeof line, "%s%s%s  zone on %s", c,
			     *c ? ":" : "", zn->net, layer) < 0) {
			*line = 0;
		}
		vg_item_add(vg, kind, (long)l, (long)b, src, line, o);
		return;
	}
	out = tmpfile();
	if (!out) {
		free(o);
		return;
	}
	// An error of a write shows as the file is read back.
	if (kind == ITEM_VIA) {
		const struct via *v = &nm->vias[b];
		const char *c = class_of(pv, v->net);

		(void)fprintf(out, "disk %.5f %.5f %.5f\n", v->x, v->y,
			      v->d / 2);
		(void)snprintf(src, sizeof src, "%s", v->net);
		// A text too long for the line is cut.
		if (snprintf(line, sizeof line,
			     "%s%s%s  via %.3f mm = %.1f mil", c, *c ? ":" : "",
			     v->net, v->d, v->d / MM_PER_MIL) < 0) {
			*line = 0;
		}
	} else {
		const struct silk_item *it = &pv->ls[l].items[b];

		(void)fputs(it->recs ? it->recs : "", out);
		item_source(pv, it, src, sizeof src);
		(void)snprintf(line, sizeof line, "%s", src);
	}
	read_drawn(pv, &o->f, out);
	vg_item_add(vg, kind, (long)l, (long)b, src, line, o);
}

// The via under a point of the board within tol, on the copper shown
// from the layer on top down, and its layer into *layer; NULL for none.
static const struct via *via_at(struct pcbv *pv, double x, double y, double tol,
				size_t *layer)
{
	sort_layers(pv);
	for (size_t o = pv->nls; o-- > 0;) {
		const struct names *nm = pv->ls[pv->order[o]].names;

		for (size_t k = 0;
		     nm && live(pv, pv->order[o]) && k < nm->nvias; k++) {
			const struct via *v = &nm->vias[k];

			if (hypot(x - v->x, y - v->y) <= v->d / 2 + tol) {
				*layer = pv->order[o];
				return v;
			}
		}
	}
	return NULL;
}

// The via of the line s, "NET X Y" (what a click prints after it, its
// diameter and drill, passed over), selected alone, or with add added
// to the selection, its layer shown or not; no such via, none.
static void via_select(struct pcbv *pv, const char *s, int add)
{
	size_t n = strcspn(s, " ");
	char *end = NULL;
	double x = strtod(s + n, &end);
	const char *r = end;
	double y = strtod(r, &end);
	int good = r != s + n && end != r;

	if (!add) {
		vg_select(&pv->vg, -1);
	}
	for (size_t l = 0; good && l < pv->nls; l++) {
		const struct names *nm = pv->ls[l].names;

		for (size_t k = 0; nm && k < nm->nvias; k++) {
			const struct via *v = &nm->vias[k];

			if (strlen(v->net) == n && !strncmp(v->net, s, n) &&
			    hypot(x - v->x, y - v->y) <= v->d / 2) {
				item_put(pv, ITEM_VIA, l, k, -1, 0);
				return;
			}
		}
	}
}

// The command "layer w": as its keys do; a word not taken, or an inner
// layer of no file, told on stderr.
static void layer_command(struct pcbv *pv, const char *w)
{
	const char *keys = pcb_layer_command(w);
	int found = keys && (*keys < '1' || *keys > '9');

	for (size_t i = 0; keys && i < pv->nls && !found; i++) {
		found = pv->ls[i].key == *keys;
	}
	if (!found) {
		(void)fprintf(stderr, "pcbview: layer %s: no such layer\n", w);
		return;
	}
	for (; *keys; keys++) {
		key(&pv->vg, (KeySym)*keys);
	}
}

static int command(struct vg *vg, const char *s)
{
	struct pcbv *pv = vg->user;

	if (starts(s, "layer ")) {
		layer_command(pv, s + strlen("layer "));
	} else if (!strcmp(s, "courtyard")) {
		key(&pv->vg, 'y');
	} else if (!strcmp(s, "bar")) {
		key(&pv->vg, 'l');
	} else if (starts(s, "via ")) {
		via_select(pv, s + strlen("via "), 0);
	} else if (starts(s, "add via ")) {
		via_select(pv, s + strlen("add via "), 1);
	} else if (starts(s, "zones ")) {
		pv->outline = s[strlen("zones ")] == 'o';
	} else if (!strcmp(s, "view top") || !strcmp(s, "view bottom")) {
		pv->vg.flip = s[strlen("view ")] == 'b';
	} else if (!strcmp(s, "rotate")) {
		key(&pv->vg, 'R');
	} else if (!strcmp(s, "rotate 0") || !strcmp(s, "rotate 90") ||
		   !strcmp(s, "rotate 180") || !strcmp(s, "rotate 270")) {
		pv->vg.turn = (int)strtol(s + strlen("rotate "), NULL, 10) /
			      QUARTER_TURN;
	}
	return 1;
}

// The pad under a point of the board that is a pin's, on the copper
// shown from the layer on top down, and its layer into *layer; NULL for
// none.
static const struct pad *pin_pad_at(struct pcbv *pv, double x, double y,
				    size_t *layer)
{
	sort_layers(pv);
	for (size_t o = pv->nls; o-- > 0;) {
		size_t i = pv->order[o];
		const struct names *nm = pv->ls[i].names;
		const struct pad *p = nm && live(pv, i) ? pad_at(nm, x, y) :
							  NULL;

		if (p && *p->pin) {
			*layer = i;
			return p;
		}
	}
	return NULL;
}

// The diameter of the hole of the drill layers centered at (x, y), 0
// for none.
static double drill_at(const struct pcbv *pv, double x, double y)
{
	double d = 0;

	for (size_t i = 0; !d && i < pv->nls; i++) {
		FILE *in = pv->ls[i].key == 'd' ? fopen(pv->paths[i], "r") :
						  NULL;
		char *line = NULL;
		size_t cap = 0;

		while (in && !d && get_line(&line, &cap, in) > 0) {
			const char *r = line;
			double hx = NAN;
			double hy = NAN;
			double hr = NAN;

			if (scan(&r, "disk %lf %lf %lf", &hx, &hy, &hr) == 3 &&
			    fabs(hx - x) < PIN_TOL && fabs(hy - y) < PIN_TOL) {
				d = 2 * hr;
			}
		}
		free(line);
		if (in) {
			(void)fclose(in);
		}
	}
	return d;
}

// What a click selected, besides its net or part, on stdout: track t
// of layer l, as its file draws it, "track NET LAYER W X Y X Y ...";
// and its segment seg clicked, if any (not -1), "segment K X0 Y0 X1
// Y1", K counted from 1 along the track.
static void report_track(struct pcbv *pv, size_t l, const struct track *t,
			 long seg)
{
	char layer[LAYER_LEN];

	vg_layer(pv->paths[l], layer, sizeof layer);
	vg_say(&pv->vg, "track %s %s %.4f", t->net, layer, t->w);
	for (int j = 0; j < 2 * t->n; j++) {
		vg_say(&pv->vg, " %.4f", t->xy[j]);
	}
	vg_say(&pv->vg, "\n");
	if (seg >= 0 && seg + 1 < t->n) {
		const double *p = &t->xy[2 * seg];

		vg_say(&pv->vg, "segment %ld %.4f %.4f %.4f %.4f\n", seg + 1,
		       p[0], p[1], p[2], p[3]);
	}
}

// The straight segment of track t nearest (x, y), from its point k to
// point k + 1, of two as near the first; -1 for none.
static long track_seg(const struct track *t, double x, double y)
{
	const double p[2] = { x, y };

	return vg_seg_near(t->xy, (size_t)t->n, p, JOIN_TOL);
}

// Via v, "via NET X Y D [DRILL]", the drill of the hole there.
static void report_via(struct pcbv *pv, const struct via *v)
{
	double d = drill_at(pv, v->x, v->y);

	vg_say(&pv->vg, "via %s %.4f %.4f %.4f", v->net, v->x, v->y, v->d);
	if (d > 0) {
		vg_say(&pv->vg, " %.4f", d);
	}
	vg_say(&pv->vg, "\n");
}

// Pad p of layer l, "pad REF.PIN LAYER X Y [NET]".
static void report_pad(struct pcbv *pv, size_t l, const struct pad *p)
{
	char layer[LAYER_LEN];

	vg_layer(pv->paths[l], layer, sizeof layer);
	vg_say(&pv->vg, "pad %s %s %.4f %.4f%s%s\n", p->pin, layer, p->x, p->y,
	       *p->net ? " " : "", p->net);
}

// Whether item it is the designator of a part.
static int is_ref(const struct silk_item *it)
{
	return it->part >= 0 && it->statement >= 0;
}

// The silkscreen item under a point of the board within tol (by its
// strokes, a designator's those of its text), with refs a designator
// of the side up (side_up) alone, on the silkscreen shown from the
// layer on top down, and its layer into *layer; NULL for none.
static const struct silk_item *silk_at(struct pcbv *pv, double x, double y,
				       double tol, size_t *layer, int refs)
{
	int up = side_up(pv);

	sort_layers(pv);
	for (size_t o = pv->nls; o-- > 0;) {
		size_t i = pv->order[o];

		if (refs && pv->ls[i].side != up) {
			continue;
		}
		for (size_t k = 0; live(pv, i) && k < pv->ls[i].nitems; k++) {
			const struct silk_item *it = &pv->ls[i].items[k];
			const struct vg_turn *on = item_turn(&pv->ls[i], it);
			double p[2] = { x, y };

			if (refs && !is_ref(it)) {
				continue;
			}
			if (on) {
				vg_unturned(on, p, p);
			}
			if (is_ref(it) &&
			    vg_source_dist(&pv->ls[i].f, it->statement, p) <=
				    tol) {
				*layer = i;
				return it;
			}
			for (size_t j = 0; !refs && j < it->n; j++) {
				const double *s = &it->seg[j * 5];

				if (vg_seg_dist(p, s, s + 2) <= s[4] + tol) {
					*layer = i;
					return it;
				}
			}
		}
	}
	return NULL;
}

// The designator whose box holds a point of the board, on the
// silkscreen shown from the layer on top down, and its layer into
// *layer; NULL for none.
static const struct silk_item *ref_box_at(struct pcbv *pv, double x, double y,
					  size_t *layer)
{
	sort_layers(pv);
	for (size_t o = pv->nls; o-- > 0;) {
		size_t i = pv->order[o];

		for (size_t k = 0; live(pv, i) && k < pv->ls[i].nitems; k++) {
			const struct silk_item *it = &pv->ls[i].items[k];
			const struct vg_turn *on = item_turn(&pv->ls[i], it);
			double p[2] = { x, y };
			double b[4] = { NONE_YET, NONE_YET, -NONE_YET,
					-NONE_YET };

			if (!is_ref(it)) {
				continue;
			}
			if (on) {
				vg_unturned(on, p, p);
			}
			vg_source_box(&pv->ls[i].f, it->statement, b);
			if (p[0] >= b[0] && p[0] <= b[2] && p[1] >= b[1] &&
			    p[1] <= b[3]) {
				*layer = i;
				return it;
			}
		}
	}
	return NULL;
}

// The footprint of part p, by its field records, into fp ("-" for
// none known).
static void footprint_of(const struct pcbv *pv, int p, char *fp, size_t n)
{
	const char *ref = NULL;
	const char *f = NULL;

	vg_about(&pv->vg, p, &ref, &f);
	(void)snprintf(fp, n, "-");
	for (const char *s = f; s && *s;
	     s = strchr(s, '\n') ? strchr(s, '\n') + 1 : NULL) {
		if (starts(s, "footprint ")) {
			s += strlen("footprint ");
			(void)snprintf(fp, n, "%.*s", (int)strcspn(s, "\n"), s);
			return;
		}
	}
}

// What item it is of: FILE:LINE of its statement, the name of its
// part and the footprint, or of a designator FILE:LINE of its ref
// statement (- none), the name of its part and the designator, into s.
static void item_source(struct pcbv *pv, const struct silk_item *it, char *s,
			size_t n)
{
	char fp[NET_NAME_LEN];

	if (it->part < 0) {
		(void)snprintf(s, n, "%s", it->src);
		return;
	}
	if (is_ref(it)) {
		const char *ref = NULL;
		const char *f = NULL;

		vg_about(&pv->vg, it->part, &ref, &f);
		(void)snprintf(s, n, "%s %s %s", it->src,
			       vg_part_name(&pv->vg, it->part),
			       ref && *ref ? ref : "-");
		return;
	}
	footprint_of(pv, it->part, fp, sizeof fp);
	(void)snprintf(s, n, "%s %s", vg_part_name(&pv->vg, it->part), fp);
}

// Item it of layer l, "silk LAYER FILE:LINE" of a statement of the
// board, "silk LAYER NAME FOOTPRINT" of a footprint; a designator as
// its part ("select NAME", among many "add NAME"), then "ref LAYER
// FILE:LINE|- NAME REF".
static void report_silk(struct pcbv *pv, size_t l, const struct silk_item *it)
{
	char layer[LAYER_LEN];
	char s[NET_LEN];

	vg_layer(pv->paths[l], layer, sizeof layer);
	item_source(pv, it, s, sizeof s);
	if (is_ref(it)) {
		vg_say(&pv->vg, "%s %s\nref %s %s\n",
		       pv->vg.many ? "add" : "select",
		       vg_part_name(&pv->vg, it->part), layer, s);
		return;
	}
	vg_say(&pv->vg, "silk %s %s\n", layer, s);
}

// Says item it as a click on it says it: a track's, a via's or a
// zone's net (vg_report_net) and the track or the via; a silk item; a
// net whole.
static void tell(struct vg *vg, const struct vg_item *it)
{
	struct pcbv *pv = vg->user;
	size_t l = (size_t)it->a;
	const struct names *nm = it->kind == ITEM_NET ? NULL : pv->ls[l].names;

	if (it->kind == ITEM_TRACK) {
		const struct own *o = it->own;

		vg_report_net(vg, nm->tracks[it->b].net);
		report_track(pv, l, &nm->tracks[it->b], o->seg);
	} else if (it->kind == ITEM_VIA) {
		vg_report_net(vg, nm->vias[it->b].net);
		report_via(pv, &nm->vias[it->b]);
	} else if (it->kind == ITEM_ZONE) {
		vg_report_net(vg, nm->zones[it->b].net);
	} else if (it->kind == ITEM_SILK) {
		report_silk(pv, l, &pv->ls[l].items[it->b]);
	} else {
		vg_report_net(vg, it->name);
	}
}

// Item b of its kind on layer l selected alone, a track's segment seg
// (-1 none), and said (tell).
static void select_item(struct pcbv *pv, int kind, size_t l, size_t b, long seg)
{
	vg_select(&pv->vg, -1);
	item_put(pv, kind, l, b, seg, 0);
	if (pv->vg.nitem) {
		tell(&pv->vg, &pv->vg.item[0]);
	}
}

// What a click at (x, y) of the board hits on the layers it looks on
// (live), as click takes it: a
// designator by its strokes, a via, a track, out of the pads of the
// pins an item of a silkscreen by its strokes, or a designator by its
// box, on its part or not, a part (returning ITEM_PART), a zone; its
// kind, its layer and its index into *l and *b, and of a track the
// segment nearest the click into *seg (-1 else); -1 for none.
static int hit_on(struct pcbv *pv, struct vg_point w, double tol, size_t *l,
		  size_t *b, long *seg)
{
	const struct silk_item *s = silk_at(pv, w.x, w.y, tol, l, 1);
	const struct via *v = s ? NULL : via_at(pv, w.x, w.y, tol, l);
	const struct track *t = s || v ? NULL : track_at(pv, w.x, w.y, tol, l);
	int z = -1;

	*seg = -1;
	if (s) {
		*b = (size_t)(s - pv->ls[*l].items);
		return ITEM_SILK;
	}
	if (v) {
		*b = (size_t)(v - pv->ls[*l].names->vias);
		return ITEM_VIA;
	}
	if (t) {
		*b = (size_t)(t - pv->ls[*l].names->tracks);
		*seg = track_seg(t, w.x, w.y);
		return ITEM_TRACK;
	}
	s = pin_pad_at(pv, w.x, w.y, l) ? NULL :
					  silk_at(pv, w.x, w.y, tol, l, 0);
	if (s) {
		*b = (size_t)(s - pv->ls[*l].items);
		return ITEM_SILK;
	}
	s = pin_pad_at(pv, w.x, w.y, l) ? NULL : ref_box_at(pv, w.x, w.y, l);
	if (s) {
		*b = (size_t)(s - pv->ls[*l].items);
		return ITEM_SILK;
	}
	if (pick(&pv->vg, w.x, w.y, tol) >= 0) {
		return ITEM_PART;
	}
	z = zone_under(pv, w.x, w.y, l);
	if (z >= 0) {
		*b = (size_t)z;
		return ITEM_ZONE;
	}
	return -1;
}

// What a click at (x, y) hits (hit_on): on the raised layers first, as
// they are drawn, the highest raised first, then on all shown; the
// rank of the raised layers it is on into *rank (0 none).
static int hit(struct pcbv *pv, struct vg_point w, double tol, size_t *l,
	       size_t *b, long *seg, size_t *rank)
{
	for (*rank = raised_below(pv, pv->ranks + 1); *rank;
	     *rank = raised_below(pv, *rank)) {
		int kind = 0;

		pv->only = *rank;
		kind = hit_on(pv, w, tol, l, b, seg);
		pv->only = 0;
		if (kind >= 0) {
			return kind;
		}
	}
	return hit_on(pv, w, tol, l, b, seg);
}

// A click: on a key of the bar, as the key; on a stroke of a
// designator, the designator alone selected; on a via, the via alone;
// on a track, out of the pads, the track alone; else out of the pads of
// the pins, on an item of the silkscreen, the item alone (a stroke of a
// text or silk statement, its statement's; a line of a footprint), or
// in the box of a designator, on its part or not, the designator; else
// on an element of a part (within a courtyard too), the part, and its
// pad; else on the copper of a zone, out of the pads and vias, the
// zone; on none, nothing.  Each said as tell says it.
static int click(struct vg *vg, int x, int y)
{
	struct pcbv *pv = vg->user;

	int k = bar_at(pv, x, y);
	struct vg_point w = vg_point_at(&pv->vg, x, y);
	double tol = 3 / pv->vg.zoom;
	size_t l = 0;
	size_t b = 0;
	long seg = -1;
	size_t r = 0;
	const struct pad *p = NULL;
	int kind = -1;

	if (k) {
		return key(&pv->vg, (KeySym)k);
	}
	kind = hit(pv, w, tol, &l, &b, &seg, &r);
	if (kind >= 0 && kind != ITEM_PART) {
		select_item(pv, kind, l, b, seg);
		return 1;
	}
	vg_select(vg, kind == ITEM_PART ? pick(vg, w.x, w.y, tol) : -1);
	if (vg->sel >= 0) {
		vg_report_part(vg);
		pv->only = r;
		p = pin_pad_at(pv, w.x, w.y, &l);
		pv->only = 0;
		if (p) {
			report_pad(pv, l, p);
		}
	}
	return 1;
}

// Whether the strokes s (n of them, x0 y0 x1 y1 and half the width
// each) are in box b (vg_seg_in), all, or with cross any.
static int strokes_in(const double *s, size_t n, const double b[4], int cross)
{
	for (size_t j = 0; j < n; j++) {
		const double *g = &s[j * SEG_FLOATS];

		if (vg_seg_in(g, g + 2, g[4], b, cross) == cross) {
			return cross;
		}
	}
	return n > 0 && !cross;
}

// Whether track t is in box b, wholly or with cross touching it.
static int track_in(const struct track *t, const double b[4], int cross)
{
	for (int j = 0; j + 1 < t->n; j++) {
		const double *a = &t->xy[2 * (size_t)j];

		if (vg_seg_in(a, a + 2, t->w / 2, b, cross) == cross) {
			return cross;
		}
	}
	return t->n > 1 && !cross;
}

// An item found in a box (layer_box): *any set, and with take the item
// taken in, or with flip in or out (item_put).
static void found(struct pcbv *pv, int kind, size_t l, size_t k, int flip,
		  int take, int *any)
{
	*any = 1;
	if (take) {
		item_put(pv, kind, l, k, -1, flip);
	}
}

// The items of kind kind (a track, a via, a zone in a window alone, a
// silk item of the board's statements; a footprint's go with its part)
// of layer l in box b into the selection, or with flip each in or out;
// whether any is there.  With take 0, none is taken: whether any is
// there.
static int layer_box(struct pcbv *pv, size_t l, int kind, const double b[4],
		     int cross, int flip, int take)
{
	const struct names *nm = pv->ls[l].names;
	int any = 0;

	for (size_t k = 0; nm && kind == ITEM_TRACK && k < nm->ntracks; k++) {
		if (track_in(&nm->tracks[k], b, cross)) {
			found(pv, ITEM_TRACK, l, k, flip, take, &any);
		}
	}
	for (size_t k = 0; nm && kind == ITEM_VIA && k < nm->nvias; k++) {
		const struct via *v = &nm->vias[k];
		const double c[2] = { v->x, v->y };

		if (vg_seg_in(c, c, v->d / 2, b, cross)) {
			found(pv, ITEM_VIA, l, k, flip, take, &any);
		}
	}
	// A zone wholly inside a window; a crossing would take a plane
	// wherever it is dragged.
	for (size_t k = 0; nm && kind == ITEM_ZONE && !cross && !pv->outline &&
			   k < nm->nzones;
	     k++) {
		if (vg_box_in(nm->zones[k].b, b, 0)) {
			found(pv, ITEM_ZONE, l, k, flip, take, &any);
		}
	}
	for (size_t k = 0; kind == ITEM_SILK && k < pv->ls[l].nitems; k++) {
		const struct silk_item *it = &pv->ls[l].items[k];
		const struct vg_turn *on = item_turn(&pv->ls[l], it);
		double p[2] = { b[0], b[1] };
		double q[2] = { b[2], b[3] };

		if (on) { // The box where the file has the item.
			vg_unturned(on, p, p);
			vg_unturned(on, q, q);
		}
		if (it->part < 0 &&
		    strokes_in(it->seg, it->n,
			       (const double[4]){
				       fmin(p[0], q[0]), fmin(p[1], q[1]),
				       fmax(p[0], q[0]), fmax(p[1], q[1]) },
			       cross)) {
			found(pv, ITEM_SILK, l, k, flip, take, &any);
		}
	}
	return any;
}

// The items of kind kind in box b on the layers shown into the
// selection, or with flip each in or out: of the side up (side_up) if
// any is there, else of all; whether any is there.
static int box_kind(struct pcbv *pv, int kind, const double b[4], int cross,
		    int flip)
{
	int up = side_up(pv);
	int any = 0;
	int all = 0;

	for (size_t l = 0; !any && l < pv->nls; l++) {
		any = pv->ls[l].shown && pv->ls[l].side == up &&
		      layer_box(pv, l, kind, b, cross, flip, 0);
	}
	for (size_t l = 0; l < pv->nls; l++) {
		if (pv->ls[l].shown && (!any || pv->ls[l].side == up) &&
		    layer_box(pv, l, kind, b, cross, flip, 1)) {
			all = 1;
		}
	}
	return all;
}

// A box b of no part (a window: wholly inside; a crossing: touching):
// the items in it of the first kind there of tracks, vias, zones (in a
// window alone) and silk items, into the selection, or with flip each
// in or out (box_kind); with Shift alone, parts there or not, the items
// of every kind.
static void box_items(struct vg *vg, const double b[4], int cross, int flip)
{
	static const int kinds[] = { ITEM_TRACK, ITEM_VIA, ITEM_ZONE,
				     ITEM_SILK };
	struct pcbv *pv = vg->user;

	for (size_t i = 0; i < sizeof kinds / sizeof *kinds; i++) {
		if (box_kind(pv, kinds[i], b, cross, flip) &&
		    (flip || !vg->add)) {
			return;
		}
	}
}

// A click with Shift: what a click there selects, a via, a segment of a
// track (of one selected whole, the track), a silk item or a zone, in or out of the selection, the rest kept; on a
// part, 0 for vgview's; on the bar, as the key.
static int add_click(struct vg *vg, int x, int y)
{
	struct pcbv *pv = vg->user;

	int k = bar_at(pv, x, y);
	size_t l = 0;
	size_t b = 0;
	long seg = -1;
	size_t r = 0;
	int kind = -1;

	if (k) {
		return key(&pv->vg, (KeySym)k);
	}
	kind = hit(pv, vg_point_at(vg, x, y), 3 / vg->zoom, &l, &b, &seg, &r);
	if (kind == ITEM_PART) {
		return 0;
	}
	if (kind >= 0) {
		item_put(pv, kind, l, b, seg, 1);
	}
	return 1;
}

// A click with Ctrl: on the copper of a via, a track, a pad of a pin
// (of a net) or a zone, as a click there selects (parts before zones),
// on the layers a click there takes (hit, raised first), its net
// selected whole alone, said as the click says it; with Shift too, the
// net added to the selection; elsewhere as with Shift alone.
static int toggle(struct vg *vg, int x, int y)
{
	struct pcbv *pv = vg->user;

	struct vg_point w = vg_point_at(vg, x, y);
	double tol = 3 / vg->zoom;
	size_t l = 0;
	size_t b = 0;
	long seg = -1;
	size_t r = 0;
	const struct track *t = NULL;
	const struct via *v = NULL;
	const struct pad *p = NULL;
	const char *n = NULL;
	int part = -1;
	int z = -1;

	if (bar_at(pv, x, y)) {
		return add_click(vg, x, y);
	}
	(void)hit(pv, w, tol, &l, &b, &seg, &r);
	pv->only = r;
	v = via_at(pv, w.x, w.y, tol, &l);
	t = v ? NULL : track_at(pv, w.x, w.y, tol, &l);
	p = v || t ? NULL : pin_pad_at(pv, w.x, w.y, &l);
	part = v || t || (p && *p->net) ? -1 : pick(vg, w.x, w.y, tol);
	z = v || t || (p && *p->net) || part >= 0 ?
		    -1 :
		    zone_under(pv, w.x, w.y, &l);
	pv->only = 0;
	if (v) {
		n = v->net;
	} else if (t) {
		n = t->net;
	} else if (p && *p->net) {
		n = p->net;
	} else if (z >= 0) {
		n = pv->ls[l].names->zones[z].net;
	} else {
		return add_click(vg, x, y);
	}
	if (vg->add) {
		net(vg, n);
		return 1;
	}
	vg_select(vg, -1);
	net(vg, n);
	vg_report_net(vg, n);
	if (v) {
		report_via(pv, v);
	} else if (t) {
		report_track(pv, l, t, track_seg(t, w.x, w.y));
	} else if (p) {
		report_pad(pv, l, p);
	}
	return 2;
}

// What a click at pixel (x, y) would select (hit), said as click says
// it (a note's), nothing selected: a via's or a track's net and it, an
// item of the silkscreen, a part and its pad, a zone's net; on the bar,
// nothing.
static int under(struct vg *vg, int x, int y)
{
	struct pcbv *pv = vg->user;

	struct vg_point w = vg_point_at(vg, x, y);
	double tol = 3 / vg->zoom;
	size_t l = 0;
	size_t b = 0;
	long seg = -1;
	size_t r = 0;
	const struct names *nm = NULL;
	const struct pad *p = NULL;
	int kind = -1;

	if (bar_at(pv, x, y)) {
		return 1;
	}
	kind = hit(pv, w, tol, &l, &b, &seg, &r);
	nm = kind >= 0 ? pv->ls[l].names : NULL;
	if (kind == ITEM_SILK) {
		report_silk(pv, l, &pv->ls[l].items[b]);
	} else if (kind == ITEM_VIA) {
		vg_report_net(vg, nm->vias[b].net);
		report_via(pv, &nm->vias[b]);
	} else if (kind == ITEM_TRACK) {
		vg_report_net(vg, nm->tracks[b].net);
		report_track(pv, l, &nm->tracks[b], seg);
	} else if (kind == ITEM_ZONE) {
		vg_report_net(vg, nm->zones[b].net);
	} else if (kind == ITEM_PART) {
		int part = pick(vg, w.x, w.y, tol);

		if (part < 0) {
			return 1;
		}
		vg_say(vg, "select %s\n", vg_part_name(vg, part));
		pv->only = r;
		p = pin_pad_at(pv, w.x, w.y, &l);
		pv->only = 0;
		if (p) {
			report_pad(pv, l, p);
		}
	}
	return 1;
}

// The pointer over the bar, or just off it: the name of its key.
static int move(struct vg *vg, int x, int y)
{
	struct pcbv *pv = vg->user;

	int k = bar_at(pv, x, y);
	int changed = k != pv->hover;

	pv->hover = k;
	return changed;
}

// Whether a layer is of the board's stack: of a side, or of copper.
static int stacked(const struct layer *l)
{
	return l->side || (l->key >= '1' && l->key <= '9');
}

// The items of silkscreen layer l freed.
static void free_items(struct layer *l)
{
	for (size_t k = 0; k < l->nitems; k++) {
		free(l->items[k].src);
		free(l->items[k].recs);
		free(l->items[k].seg);
	}
	free(l->items);
	l->items = NULL;
	l->nitems = 0;
}

// Record line added to item it, to draw it by.
static void item_rec(struct silk_item *it, const char *line)
{
	size_t had = it->recs ? strlen(it->recs) : 0;

	it->recs = xrealloc(it->recs, had + strlen(line) + 2);
	(void)sprintf(it->recs + had, "%s\n", line);
}

// The designator of part p (of a ref record) as a new item of layer l;
// whether it is one (its source in l's file known: on a board the only
// source of a part).
static int ref_item(struct layer *l, int p)
{
	struct silk_item *it = NULL;
	int k = -1;

	for (size_t i = 0; k < 0 && i < l->f.nsource; i++) {
		k = l->f.source[i].part == p ? (int)i : -1;
	}
	if (k < 0) {
		return 0;
	}
	l->items = xrealloc(l->items, (l->nitems + 1) * sizeof *l->items);
	it = &l->items[l->nitems++];
	memset(it, 0, sizeof *it);
	it->part = p;
	it->src = xstrdup(l->f.source[k].src);
	it->statement = k;
	return 1;
}

// Record line, a line record, added to item it: its text to draw it
// by, and its strokes.
static void item_line(struct silk_item *it, const char *line)
{
	char *end = NULL;
	const char *p = line + strlen("line");
	double w = strtod(p, &end);
	double xy[4];
	int k = 0;

	item_rec(it, line);
	for (p = end; (xy[2] = strtod(p, &end)), end != p; p = end) {
		xy[3] = strtod(end, &end);
		if (k++) {
			it->seg = xrealloc(it->seg,
					   (it->n + 1) * 5 * sizeof *it->seg);
			memcpy(&it->seg[it->n * 5], xy, 4 * sizeof *xy);
			it->seg[(it->n * 5) + 4] = w / 2;
			it->n++;
		}
		xy[0] = xy[2];
		xy[1] = xy[3];
	}
}

// Reads the items of silkscreen layer l from in: the strokes of each
// source bracket (vec(5) source FILE:LINE), and each line record of a
// part.
static void load_items(struct pcbv *pv, struct layer *l, FILE *in)
{
	char *line = NULL;
	size_t cap = 0;
	int part = -1;
	int src = 0;
	int ref = 0; // In a designator: its text records go to its item.

	free_items(l);
	while (get_line(&line, &cap, in) > 0) {
		line[strcspn(line, "\n")] = 0;
		if (starts(line, "part")) {
			char *r = line + strlen("part");

			r += *r == ' ';
			r[strcspn(r, " ")] = 0;
			part = *r ? vg_part(&pv->vg, r) : -1;
			ref = 0;
		} else if (starts(line, "source")) {
			src = line[strlen("source")] == ' ';
		}
		if (starts(line, "ref ") && part >= 0 && !src) {
			ref = ref_item(l, part);
			continue;
		}
		if (ref && starts(line, "text ")) {
			item_rec(&l->items[l->nitems - 1], line);
			continue;
		}
		if ((starts(line, "source ") ||
		     (starts(line, "line ") && !src && part >= 0))) {
			struct silk_item *it = NULL;

			l->items = xrealloc(l->items,
					    (l->nitems + 1) * sizeof *l->items);
			it = &l->items[l->nitems++];
			memset(it, 0, sizeof *it);
			it->part = src ? -1 : part;
			it->src = xstrdup(src ? line + strlen("source ") : "");
			it->statement = -1;
			for (size_t k = 0; src && k < l->f.nsource; k++) {
				if (l->f.source[k].part < 0 &&
				    !strcmp(l->f.source[k].src, it->src)) {
					it->statement = (int)k;
				}
			}
		}
		if (starts(line, "line ") && (src || part >= 0)) {
			item_line(&l->items[l->nitems - 1], line);
		}
	}
	free(line);
}

// Reads the file of layer i, from in: its drawing, for copper its
// names, and for silkscreen its items.
static void load_layer(struct pcbv *pv, size_t i, FILE *in)
{
	if (pv->ls[i].key == 'f' && pv->sheet_path) {
		FILE *keep = NULL;
		char *line = NULL;
		size_t cap = 0;

		free(pv->fab_text);
		pv->fab_text = NULL;
		keep = open_memstream(&pv->fab_text, &pv->fab_len);
		if (!keep) {
			out_of_memory();
		}
		while (get_line(&line, &cap, in) > 0) {
			(void)fputs(line, keep);
		}
		free(line);
		if (fclose(keep) != 0) {
			out_of_memory();
		}
		rewind(in);
	}
	pv->vg.hair = pv->ls[i].key == 'e' || pv->ls[i].key == 'y';
	pv->vg.unknown = 0;
	vg_load_stream(&pv->vg, &pv->ls[i].f, in,
		       pv->ls[i].key == 'd' ? VIA_HOLE : -1);
	vg_unknown(&pv->vg, pv->paths[i]);
	pv->vg.hair = 0;
	if (pv->ls[i].key == 't' || pv->ls[i].key == 'b' ||
	    (pv->ls[i].key >= '1' && pv->ls[i].key <= '9')) {
		rewind(in);
		pv->ls[i].names = make_names(in);
		// A net of zones alone is a net to search too.
		for (size_t z = 0; z < pv->ls[i].names->nzones; z++) {
			(void)vg_net(&pv->vg, pv->ls[i].names->zones[z].net);
		}
	}
	if (pv->ls[i].key == 's' || pv->ls[i].key == 'k') {
		rewind(in);
		load_items(pv, &pv->ls[i], in);
	}
}

// The text statement or designator of item k of layer l, its file
// into *f; -1 if it is none (a silk statement, a footprint's line).
static int item_text(struct pcbv *pv, size_t l, size_t k, struct vg_file **f)
{
	int s = pv->ls[l].items[k].statement;

	*f = &pv->ls[l].f;
	return s >= 0 && ((*f)->source[s].text || (*f)->source[s].part >= 0) ?
		       s :
		       -1;
}

// The text statement of item it selected, for a move.
static int text_of(struct vg *vg, const struct vg_item *it, struct vg_file **f)
{
	return it->kind == ITEM_SILK ?
		       item_text(vg->user, (size_t)it->a, (size_t)it->b, f) :
		       -1;
}

// The side the board is seen from, as "view top" turns to it.
static void where(const struct vg *vg, char *s, size_t n)
{
	(void)snprintf(s, n, "view %s", vg->flip ? "bottom" : "top");
}

// The name of the net of the item selected alone, whole or of a track,
// a via or a zone; NULL for none (a silk item).
static const char *net_of(const struct vg *vg)
{
	const struct vg_item *it = vg->item;

	return vg_alone(vg) && it->kind != ITEM_SILK && *it->name ? it->name :
								    NULL;
}

// The box of what is selected besides the parts, for c: the nets
// selected whole (their pads, tracks and vias on every layer, and their
// zones), and the tracks, vias, zones and silk items selected.
static void own_box(const struct vg *vg, double b[4])
{
	const struct pcbv *pv = vg->user;

	for (size_t k = 0; k < vg->nitem; k++) {
		const struct vg_item *it = &vg->item[k];
		const struct own *o = it->own;

		for (size_t i = 0; it->kind == ITEM_NET && i < pv->nls; i++) {
			vg_net_box(&pv->ls[i].f, (int)it->a, b);
			vg_net_box(&o->netz[i], -1, b);
		}
		if (it->kind != ITEM_NET) {
			vg_net_box(&o->f, -1, b);
		}
	}
}

// Whether a file is of a layer shown: a box selects on those alone.
static int shows(struct vg *vg, const struct vg_file *f)
{
	struct pcbv *pv = vg->user;

	for (size_t i = 0; i < pv->nls; i++) {
		if (&pv->ls[i].f == f) {
			return pv->ls[i].shown;
		}
	}
	return 0;
}

// The places of the layers in the files' order seen from below: those
// of a side or of copper in the reverse of theirs, among their places,
// the others (the holes, the edge) in theirs.
static void mirror(struct pcbv *pv)
{
	size_t lo = 0;
	size_t hi = pv->nls;

	for (size_t i = 0; i < pv->nls; i++) {
		pv->mirror[i] = i;
	}
	for (;;) {
		while (lo < pv->nls && !stacked(&pv->ls[lo])) {
			lo++;
		}
		while (hi > 0 && !stacked(&pv->ls[hi - 1])) {
			hi--;
		}
		if (hi == 0 || lo >= hi - 1) {
			return;
		}
		pv->mirror[lo] = hi - 1;
		pv->mirror[hi - 1] = lo;
		lo++;
		hi--;
	}
}

// F5: every layer read again, shown and ordered as it was.
// Reads the files anew; if one cannot be read (gone, unreadable or
// empty), none is, the layers stay as they were, and the window says
// why.
static void reload(struct vg *vg)
{
	struct pcbv *pv = vg->user;
	double box[4] = { 0 };
	FILE **in = calloc(pv->nls + 1, sizeof *in);
	char **buf = calloc(pv->nls + 1, sizeof *buf);
	size_t got = 0;

	if (!in || !buf) {
		// Too little memory to read them: the drawing stays.
		(void)snprintf(vg->trouble, sizeof vg->trouble,
			       "cannot reload (out of memory); shown as "
			       "last read");
		(void)fprintf(stderr, "pcbview: %s\n", vg->trouble);
		vg->trouble_path = "pcbview";
		free((void *)in);
		free((void *)buf);
		return;
	}
	while (got < pv->nls &&
	       vg_snapshot(vg, pv->paths[got], &in[got], &buf[got])) {
		got++;
	}
	if (got < pv->nls) {
		for (size_t i = 0; i < got; i++) {
			(void)fclose(in[i]);
			free(buf[i]);
		}
		free((void *)in);
		free((void *)buf);
		return;
	}
	*vg->trouble = 0;
	vg_items_clear(vg); // Of the layers read before.
	if (vg->waiting) { // The first read: the look of each by its layer.
		for (size_t i = 0; i < pv->nls; i++) {
			style(in[i], &pv->ls[i]);
		}
		mirror(pv);
		real_defaults(pv);
		view_load(pv);
	}
	for (size_t i = 0; i < pv->nls; i++) {
		vg_free(&pv->vg, &pv->ls[i].f);
		if (pv->ls[i].names) {
			struct names *nm = pv->ls[i].names;

			for (int b = 0; b < VIEWS * NAMES; b++) {
				vg_free(&pv->vg,
					&nm->pad[b / NAMES][b % NAMES]);
				vg_free(&pv->vg,
					&nm->track[b / NAMES][b % NAMES]);
				free(nm->pad_src[b / NAMES][b % NAMES]);
				free(nm->track_src[b / NAMES][b % NAMES]);
			}
			for (size_t t = 0; t < pv->ls[i].names->ntracks; t++) {
				free(pv->ls[i].names->tracks[t].xy);
			}
			free(pv->ls[i].names->tracks);
			free(pv->ls[i].names->vias);
			free(pv->ls[i].names->pads);
			for (size_t z = 0; z < pv->ls[i].names->nzrecs; z++) {
				free(pv->ls[i].names->zrecs[z].v);
			}
			free(pv->ls[i].names->zrecs);
			free(pv->ls[i].names->zones);
			glDeleteBuffers(1, &pv->ls[i].names->hatch_buf);
			free(pv->ls[i].names);
			pv->ls[i].names = NULL;
		}
		load_layer(pv, i, in[i]);
		(void)fclose(in[i]);
		free(buf[i]);
	}
	free((void *)in);
	free((void *)buf);
	for (int b = 0; b < VIEWS * NAMES; b++) {
		vg_free(&pv->vg, &pv->via_names[b / NAMES][b % NAMES]);
		free(pv->via_src[b / NAMES][b % NAMES]);
		pv->via_src[b / NAMES][b % NAMES] = NULL;
	}
	make_via_names(pv);
	sheet_windows(pv);
	layers_box(pv, box);
	vg_box(&pv->vg, box);
}

// Takes the options of the sheet out of argv, before the files: -S
// SHEET, -L DIR and -f NAME=VALUE, as vecps -b's -s, -L and -f; the
// template read.  Returns the arguments left.
static int sheet_opts(struct pcbv *pv, int argc, char **argv)
{
	int to = 1;
	int a = 1;
	size_t lcap = 0;
	size_t fcap = 0;

	for (; a < argc && argv[a][0] == '-'; a++) {
		if (a + 1 < argc && !strcmp(argv[a], "-S")) {
			pv->sheet_path = argv[++a];
		} else if (a + 1 < argc && !strcmp(argv[a], "-L")) {
			PUSH(pv->lib, pv->nlib, lcap, argv[++a]);
		} else if (a + 1 < argc && !strcmp(argv[a], "-f") &&
			   strchr(argv[a + 1], '=')) {
			PUSH(pv->field, pv->nfield, fcap, argv[++a]);
		} else {
			argv[to++] = argv[a];
			if (a + 1 < argc &&
			    (!strcmp(argv[a], "-s") || !strcmp(argv[a], "-n") ||
			     !strcmp(argv[a], "-name"))) {
				argv[to++] = argv[++a];
			}
		}
	}
	while (a < argc) {
		argv[to++] = argv[a++];
	}
	argv[to] = NULL;
	if (pv->sheet_path) {
		const char *why = pcb_sheet_read(pv->sheet_path, &pv->sheet);

		if (why) {
			(void)fprintf(stderr, "pcbview: %s: %s\n",
				      pv->sheet_path, why);
			exit(2);
		}
	}
	return to;
}

int main(int argc, char **argv)
{
	static const struct vg_viewer v = { .name = "pcbview",
					    .dir_title = 1,
					    .ruler = VG_RULER_MM,
					    .reload = reload,
					    .net = net,
					    .shows = shows,
					    .first = first,
					    .own_box = own_box,
					    .net_of = net_of,
					    .toggle = toggle,
					    .box = box_items,
					    .box_mixed = 1,
					    .tell = tell,
					    .item_free = item_free,
					    .where = where,
					    .under = under,
					    .places = 4,
					    .move_unit = 1,
					    .move_step = MOVE_STEP,
					    .text_of = text_of,
					    .fit_least = FIT_LEAST,
					    .bg = { 0, 0, 0 },
					    .help = help,
					    .draw = draw,
					    .overlay = overlay,
					    .pick = pick,
					    .key = key,
					    .command = command,
					    .click = click,
					    .add_click = add_click,
					    .move = move };
	static const double nothing[4] = { 0, 0, 1, 1 };
	struct pcbv ctx;
	FILE **in = NULL;
	char **buf = NULL;
	size_t got = 0;
	int a = 0;
	double box[4] = { 0 };

	memset(&ctx, 0, sizeof ctx);
	argc = sheet_opts(&ctx, argc, argv);
	vg_setup(&ctx.vg, &ctx);
	ctx.bar_on = 1;
	ctx.sheet_on[0] = ctx.sheet_on[1] = 1;
	ctx.outline = 1; // The layers' view: zones outlined.
	ctx.ooutline = 0; // The realistic view: filled, as made.
	a = vg_start(&ctx.vg, argc, argv, &v);

	ctx.vg.top = (int)ceil(KEY_H); // The bar.
	ctx.vg.solid = 1;
	ctx.nls = (size_t)(argc - a);
	ctx.ranks = ctx.nls;
	ctx.ls = calloc(ctx.nls, sizeof *ctx.ls);
	ctx.paths = argv + a;
	ctx.vg.paths = (const char *const *)ctx.paths;
	ctx.vg.npaths = ctx.nls;
	ctx.mirror = calloc(ctx.nls + 1, sizeof *ctx.mirror);
	ctx.order = calloc(ctx.nls + 1, sizeof *ctx.order);
	in = calloc(ctx.nls + 1, sizeof *in);
	buf = calloc(ctx.nls + 1, sizeof *buf);
	if (!ctx.ls || !ctx.mirror || !ctx.order || !in || !buf) {
		out_of_memory();
	}
	// Files not there yet (or not whole) are waited for, nothing shown
	// until all are.
	ctx.vg.waiting = 1;
	while (got < ctx.nls &&
	       vg_snapshot(&ctx.vg, ctx.paths[got], &in[got], &buf[got])) {
		got++;
	}
	ctx.vg.waiting = got < ctx.nls;
	for (size_t i = 0; i < ctx.nls; i++) {
		ctx.ls[i].rank = i;
		ctx.ls[i].shown = 1;
		if (!ctx.vg.waiting) {
			style(in[i], &ctx.ls[i]);
			load_layer(&ctx, i, in[i]);
		}
		if (i < got) {
			(void)fclose(in[i]);
			free(buf[i]);
		}
	}
	free((void *)in);
	free((void *)buf);
	mirror(&ctx);
	vg_view_path(&ctx.vg);
	if (!ctx.vg.waiting) {
		real_defaults(&ctx);
		view_load(&ctx);
	}
	make_via_names(&ctx);
	if (!ctx.vg.waiting) {
		sheet_windows(&ctx);
	}
	layers_box(&ctx, box);
	vg_loop(&ctx.vg, ctx.vg.waiting ? nothing : box);
	return 0;
}
