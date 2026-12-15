// SPDX-License-Identifier: GPL-3.0-only
// schdraw.c -- Draw a schematic sheet as plain vectors
// Copyright (c) 2026 Jakob Kastelic

// Usage: schdraw [-v] [-L LIB]... sheet.sch > sheet.vec
//
// Reads the source (sch(5)), page by page, which the reader places, and
// the symbols it names from the project (symbols and sheets next to the
// source) and the library directories (LIB/symbols, LIB/sheets; by
// default ../lib next to the program); routes the wires; and writes the
// pages as vec(5), each from its page record: the template of the sheet,
// each net's wires, dots and names, and each part's symbol and text,
// the parts and nets named, the text as text, and where each pin and
// flag meets its wire, so a test (schconn) can tell from the drawing
// alone that it joins what the netlist joins, and the wire of each
// statement that joins two pins, by its line, for the viewer.  Each port of the sheet
// names the other pages it is on, as BUF(2,5).  vecps prints it.
//
// The wires run on the grid of the source, 0.1 in at scale 1.  The pins
// of a net are wired in groups: each pin with a flag of its own and the
// flag are a group, and the other pins of the net are one group with
// the first of them.  A group is routed as a tree: first the wires the
// source names, then the two pins that face each other on one line
// farthest apart, so the line of the signal is straight; then each pin
// that faces a pin of the tree on one line, the farthest first, runs
// along it to the tree, where nothing else is in the way, though the
// tree may join that line short of the pin; then each
// further pin, the nearest first, takes the cheapest path to the tree,
// by Dijkstra's method over the points of the grid and the way a wire
// comes into each.  A path leaves a pin and comes into one along the
// way the pin points; it runs through no body and no other pin, over no
// drawing of a part but at its pins (mark_draw_edges), along no wire of
// another group, and may cross one at right angles; it joins
// its own tree where that makes a T and nowhere else, so there are no
// four-way junctions; on a pin only where the pin's one wire runs on
// straight from its lead and the path comes in across it (pin_tee).
// A wire running along the side of a body keeps from its box at least
// the room two bodies keep apart, at the cost of a step within the
// room of a text.
// Bends, crossings, running next to a body or a foreign wire, a
// junction next to another or next to a pin (or on one) and, for a
// wire the source gives a side, straying off that side, and a turn at
// a tee spot (mark_tee_spots) cost more than length.  A path from a pin to a pin that faces it on one line, with
// nothing on the line between, is the line itself.  The smallest groups are routed first.  A group that finds no
// way is put first and all are routed again (rip-up); once all are
// routed, each is ripped up and routed again among the others, and its
// new path kept if it costs no more; then each two whose wires cross
// are ripped up together and routed again, each first in turn, and the
// cheapest of the three kept.  Old and new are costed among the wires
// as they lie, an old path with each crossing of a wire laid after it,
// so the order the groups were first routed in does not keep a
// crossing a way round would spare.  Last, each piece of wire that bends
// between two pins or junctions is laid straight from one of them where
// a straight wire, no longer, would join the tree beyond the bend clear
// (straighten): the test of the warning of a needless bend (look_bends)
// on the grid; then each piece between two pins that bends twice or
// more is routed again from one pin to the other where that is cheaper
// (reroute_pieces), and the wires straightened again; each notch, a
// step off a line and back, is laid on the line where that is free
// (unnotch).
//
// Blocks that nothing joins, side by side across the sheet or one over
// another, are spread so the margins and the gaps between them come
// out alike (spread).
//
// The room the drawing keeps, round bodies and text, is the sheet
// template's (its clear records); each pair of things too close is
// printed, and the exit status is 1.  So is each join of the drawing,
// read from its wires, pins and flags alone, that its nets do not make,
// and each pin its net's wires miss (check_joins).  With -v each placement is told on
// stderr, with its line and the rule it came from.

#include "schsrc.h"
#include "stroke.h"
#include "util.h"
#include <limits.h>
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define GRID SCH_GRID
#define LW SCH_LW
#define PI 3.14159265358979323846
#define DOT_R 1.64 // The radius of a junction dot.
#define TEXT SCH_TEXT
#define LEAD SCH_LEAD
#define DESCENT SCH_DESCENT
#define FLAG_TEXT SCH_FLAG_TEXT
#define FLAG_DESCENT SCH_FLAG_DESCENT
#define PINNUM 3.25 // The pin numbers of an integrated circuit.
#define NOTE_BOX 10.0 // The side of the box of a note, in points of the page,
#define NOTE_ROOM 1.0 // and the room round it, in points of the drawing.
// The room round a note box that a corner must have to be taken in the
// first pass, in points of the drawing: two units of the grid.
#define NOTE_WIDE (2 * GRID)
#define NAME_GAP SCH_NAME_GAP // The text of a name off its wire, in points,
#define NAME_PAD SCH_NAME_PAD // and in from the ends of its piece, at least.
#define PINNUM_IN \
	0.45 // A pin number in from the end of its pin, in grid units,
#define PINNUM_UP 1.2 // above a pin across, in points,
#define PINNUM_RIGHT 1.5 // and right of one up or down.
#define PINNAME_IN 2.0 // A pin name in from the edge of the box, in points.
#define COVER_ANY 10.0 // What any overlap costs, beyond its area,
#define COVER_CROSS 1000.0 // and a wire right across the box, beyond that.
#define BEST_NONE 1e300 // Worse than any place.
#define LABEL_OUT 3.0 // The steps a label moves out from its side,
#define LABEL_SLIDE 1.5 // and slides along it, in points,
#define LABEL_ABOVE SCH_LABEL_ABOVE
#define CLASH_RULE 1e6 // The cost of a place too near to something,
#define SIDE_COST 8.0 // of each side past the label's own,
#define SLIDE_COST 0.4 // and of a point of slide.
#define OVER_COST 1.0 // A point of a name past the ends of its piece,
#define UNDER_COST 1e4 // and a name under it, beyond any slide,
#define CROWD_COST 2e4 // and one within the room of a text,
#define SPACE_COST 50.0 // and one too near other text (level_near),
#define OWN_COST 1e4 // and one nearer another body than its own.
#define STEP_SLACK 1e-9 // What a count of steps lets go of rounding.
#define FAR_GRID 1e9 // Beyond any page, in grid units.
#define NC_R 1.8 // Half the cross of a pin left unconnected, in points.
// How far along a wire from the end of a pin it meets the drawing of
// the pin's part may touch it, in points: its lead, or what its symbol
// draws from there.
#define PIN_TRIM 2.5
#define ROOM_SLACK 0.01 // What the room the drawing keeps lets go, in points.
#define NO_ROW (-1e9) // The top of the row at the bottom when there is none,
#define ROW_FLOOR (-1e8) // and over any top it has.
#define ROW_GAP \
	1 // Between the rows the row at the bottom wraps into, in units.
#define FAR_PT 1e9 // Past any point of a sheet, in points.
#define CENTRE_TRIES 8 // The most moves centre makes of a block.
#define CENTRE_ROUNDS 12 // How many times the centres stand again at most.
#define TITLE_GAP 0.5 // Between a group's title and its parts, in units,
#define TITLE_STEPS 4 // and the most half units further it may stand;
#define TITLE_LINE 2 // the half units the router keeps it out, for a line.
#define BUS_FAR 20 // How far out from its pins a bus may run, in units.
#define BUS_WHY 160 // The longest reason a bus was not wired straight.
// The room, in grid units, a block standing low or over a group keeps
// from what ends its free room: the margin of the drawing.
#define CENTRE_GAP 2
enum {
	MARGIN = 8, // Grid units round everything, for the router.
	LABEL_OUTS = 4, // The steps a label moves out.
	RUNS_MOST = 256, // The most runs of the text of a flag,
	PIECE_LEN = 8, // and room for a piece of its list of pages.
	TEXT_NUMBERS = 4, // The numbers of a text record but its alignment.
	DECIMAL = 10,
	TURN = 90, // A text that reads upward is turned so, in degrees.
	CIRCLE_STEPS = 128, // The pieces of a circle.
	PAGE_LEN = 16, // Room for a page number.
	NOTE_STEPS = 400, // The most steps a note box goes out,
	NOTE_WIDE_STEPS = 12, // and the most in its first pass.
	SPREAD_MIN = 2, // The least gap between blocks spread, in grid units.
	NAME_LEN = 512, // Room for the name of a thing of the drawing,
	FAULT_LEN = 4096 // and for a fault told.
};

enum {
	STEP = 10,
	BEND = 30,
	CROSS_STEPS = 16, // A crossing costs this many steps.
	CROSS = STEP * CROSS_STEPS,
	NAME_BEND = 8 * STEP, // A turn short of the run of a name.
	TEE_REACH = 4, // How far from its pin a tee spot stands, at most.
	NEAR = 4,
	CROWD = 60,
	SIDE = 40, // A point off a side said that no pin points away from,
	SIDE_KEPT = CROSS, // and one off a side its pins allow.
	TEXT_STEP = 400, // A step within the room of a text: a long way round.
	END_GAP = 1, // Units between two nets' wires end to end on one line
	END_ON = CROSS, // that read as one, and what a step so costs.
	TRIES = 40,
	PASSES = 2
};
enum {
	WAYS_X = 0x5, // The ways of a wire along x: right and left,
	WAYS_Y = 0xA // and along y: up and down.
};

static const int way_dx[4] = { 1, 0, -1, 0 };
static const int way_dy[4] = { 0, 1, 0, -1 };

// A run of text in the stroke font: its size, the capital height.
struct run {
	char *s;
	double size;
};

// A block of text: lines of runs, placed by its box in points, and the
// side of its part it stands on (its lines align to the part).
struct label {
	struct run run[SCH_LINES][4];
	int nrun[SCH_LINES], nline, side;
	double w, h;
	double x, y; // The lower left corner of the box.
};

// The polylines of the drawing, in grid units, with their nets, and
// whether each is of the row at the bottom.
struct poly {
	int *xy;
	size_t n;
	size_t net;
	int row;
};

// A group of pins of a net that are wired together, with the edges of
// the grid its wires take and what they cost, and how many wires of
// other groups they crossed when laid, of those that cost (crossed):
// a group laid later may cross them too, which its own cost holds.
struct group {
	size_t net, *end, nend;
	int *edge, cost, crossed;
	size_t nedge;
};

// The text of a name statement (sch.netname) placed on the wire of
// its net, net, that leaves its pin: whether the piece of wire under it
// runs up (1) or across (0), and its line (x or y) in grid units from
// the end of the pin; whether a place was found; and the box of the
// text in points from the end of the pin, which it moves with.
struct name_text {
	int net, up, line, placed;
	double rel[4];
};

// The drawing under way.
struct draw {
	struct sch sch; // The page drawn,
	struct sch *pages; // and all pages read.
	struct poly *polys;
	size_t npolys;
	struct label *labels; // One for each part, if it has one.
	struct name_text *names; // One for each name statement.
	// Of each part, a flag that underlines its name: the points its
	// text stands back toward the pin it hangs from, to start where the
	// names of that pin's column do, if it has any (back), and the part
	// of that pin (hang, -1 none); of each part, the descent of the
	// names and such flags on its pins, which all keep, on one baseline
	// over their wires (descent).
	double *back;
	long *hang;
	double *descent;
	int failed;
	// Of each bus statement of the page: the line a flag of its net
	// stands at the end of (bus_row, INT_MIN for none), and why it was
	// not wired straight, if it was not (bus_why, "" if it was).
	int *bus_row;
	// The lines of the buses the drawing aside (seek_near) found, which
	// the drawing anew keeps, nbus_kept of them.
	int *bus_kept;
	size_t nbus_kept;
	char (*bus_why)[BUS_WHY];
	int verbose; // Whether -v tells the routes too.
	// The labels a wire ran too near, of a drawing of the page tried
	// before: each its part and its box, in points from the part's
	// place; the router keeps off them as off text known before.
	size_t *near_part;
	double (*near_box)[4];
	size_t nnear;
	// The parts whose text the drawing aside put nearer another part's
	// body than their own, and where, for the page read anew (sch_lib).
	char **read_part;
	double (*read_box)[4];
	size_t nread;
	int seek_near; // Whether to gather them, of the drawing tried.
	// The grid of the router: the bodies, the pins (the net of each, -1
	// none, -2 a pin on no net) and the edges (the group whose wire
	// takes each, -1 none): edge 2a runs right from point a, edge 2a+1
	// up; and the edges within the room of a text, or along the side of
	// a body nearer than two bodies keep apart (etext).  The points
	// of the lead of a part hung near its pin (lead): a wire crosses
	// there at no cost.  The points out from a named pin short of the
	// run its name needs (namerun): a wire turns there at a cost.  The
	// tee spots (mark_tee_spots), with the ways their pins point in (tee):
	// a wire turns there at a cost with an arm out that way, on the far
	// side from the pin.
	int x0, y0, w, h;
	unsigned char *blocked;
	unsigned char *etext;
	unsigned char *lead;
	unsigned char *namerun;
	unsigned char *tee;
	// At the pin of a part placed across two lines, the way it points
	// and 1, which a wire of its net may pass straight across.
	unsigned char *thru;
	int *pinnet;
	int *eown;
	// Of each net, whether a group of it found no way: told once, by
	// what is in its way, and not again pin by pin.
	unsigned char *noway;
	// Of each edge, the net of the flag whose name it underlines, or
	// whose pin it joins to the flag (-1 none): no other net's wire
	// runs along it, though one may cross it.
	int *erun;
	struct group *groups;
	size_t ngroups;
	// The heap of Dijkstra's method: states are point * 4 + the way in.
	int *heap;
	int *cost;
	int *from;
	size_t nheap;
	// The transform of the page: the point of the drawing at the origin
	// of the grid, and the scale.
	double ox, oy, sc;
	// The note boxes placed so far, in points of the drawing, and the
	// note of each.
	double (*note_box)[4];
	size_t *note_of;
	size_t nnote_box;
	// The room of the row of parts at the bottom of the sheet, in
	// points, from the foot record of its template, and the top of the
	// row in grid units, NO_ROW for none.
	double foot[4];
	double row_top;
	// Whether the blocks in the corners of the room of the sheet count
	// in the extent of the drawing and stay where they stand, and how
	// far each has moved, in grid units, on each axis.
	int corner_held;
	int corner_moved[3][2];
	// The corner of the block each wire then known is of, or 0
	// (find_corner).
	int *wire_corner;
	size_t nwire_corner;
	// The rows the row at the bottom wraps into, and its units (parts
	// placed bottom) in each but the last; 1 and 0 unwrapped.
	size_t row_rows, row_units;
	// The box of the closed lines of the template (of all its lines
	// if none is closed), its frame, and of those that reach into it
	// and span neither its width nor its height, its title block,
	// each line but the tips of its ticks, in points; a title block with title[2]
	// < title[0] is none.
	double frame[4];
	double title[4];
};

// Tells a fault of the drawing on stderr, at x y of its page in points
// (NAN for nowhere), and keeps it for the fault records of the page.
static void draw_fault(double x, double y, const char *fmt, ...)
{
	va_list ap;
	char t[FAULT_LEN];

	va_start(ap, fmt);
	(void)vsnprintf(t, sizeof t, fmt, ap);
	va_end(ap);
	sch_fault(x, y, "%s", t);
}

static int idx(const struct draw *dr, int x, int y)
{
	return ((y - dr->y0) * dr->w) + (x - dr->x0);
}

static int inside(const struct draw *dr, int x, int y)
{
	return x >= dr->x0 && x < dr->x0 + dr->w && y >= dr->y0 &&
	       y < dr->y0 + dr->h;
}

// The net of pin p of part i, or -1.
static int net_of(const struct draw *dr, size_t i, size_t p)
{
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		for (size_t j = 0; j < dr->sch.net[k].nend; j++) {
			if (dr->sch.net[k].end[j].part == i &&
			    dr->sch.net[k].end[j].pin == p) {
				return (int)k;
			}
		}
	}
	return -1;
}

// Adds a copy of the polyline o.
static void add_poly(struct draw *dr, const struct poly *o)
{
	struct poly p = *o;

	p.xy = sch_alloc(2 * p.n * sizeof *p.xy);
	memcpy(p.xy, o->xy, 2 * p.n * sizeof *o->xy);
	dr->polys = xrealloc(dr->polys, (dr->npolys + 1) * sizeof *dr->polys);
	dr->polys[dr->npolys++] = p;
}

// The number of steps from 0 by step to len, len itself if it is one
// (to within STEP_SLACK of a step).
static int steps_upto(double len, double step)
{
	return (int)floor((len / step) + STEP_SLACK) + 1;
}

// The grid lines at or under, and at or over, a coordinate.
static int lo(double v)
{
	double f = floor(v);

	return (int)f;
}

static int hi(double v)
{
	double c = ceil(v);

	return (int)c;
}

// The extent of the parts and their pins, in grid units: x0, y0, x1, y1
// into e.
static void parts_extent(const struct draw *dr, int e[4])
{
	e[0] = e[1] = INT_MAX;
	e[2] = e[3] = INT_MIN;
	for (size_t i = 0; i < dr->sch.npart; i++) {
		double b[4];

		sch_box(&dr->sch.part[i], b);
		e[0] = e[0] < lo(b[0]) ? e[0] : lo(b[0]);
		e[1] = e[1] < lo(b[1]) ? e[1] : lo(b[1]);
		e[2] = e[2] > hi(b[2]) ? e[2] : hi(b[2]);
		e[3] = e[3] > hi(b[3]) ? e[3] : hi(b[3]);
		for (size_t p = 0; p < dr->sch.part[i].dev->shape->npin; p++) {
			struct sch_at pin_at = sch_pin_at(&dr->sch.part[i], p);
			int x = pin_at.x;
			int y = pin_at.y;

			e[0] = x < e[0] ? x : e[0];
			e[1] = y < e[1] ? y : e[1];
			e[2] = x > e[2] ? x : e[2];
			e[3] = y > e[3] ? y : e[3];
		}
	}
}

// Blocks the points of the grid in the body of part i and the room
// round it: no place for a wire.
static void block_body(struct draw *dr, size_t i)
{
	double b[4];
	double m = dr->sch.part[i].dev->shape->flag ? 0 :
						      dr->sch.clear_body / GRID;

	sch_box(&dr->sch.part[i], b);
	for (int y = hi(b[1] - m); y <= lo(b[3] + m); y++) {
		for (int x = hi(b[0] - m); x <= lo(b[2] + m); x++) {
			if (x > b[0] - m && x < b[2] + m && y > b[1] - m &&
			    y < b[3] + m) {
				dr->blocked[idx(dr, x, y)] = 1;
			}
		}
	}
}

// Marks the pins of part i on the grid, by their nets.
static void mark_pins(struct draw *dr, size_t i)
{
	for (size_t p = 0; p < dr->sch.part[i].dev->shape->npin; p++) {
		struct sch_at pin_at = sch_pin_at(&dr->sch.part[i], p);
		int n = net_of(dr, i, p);
		int a = idx(dr, pin_at.x, pin_at.y);

		if (dr->pinnet[a] != -1) {
			sch_die("%s:%d: two pins meet at %d %d", dr->sch.file,
				dr->sch.part[i].line, pin_at.x, pin_at.y);
		}
		dr->pinnet[a] = n < 0 ? -2 : n;
		dr->blocked[a] = 0;
		dr->thru[a] = dr->sch.part[i].across ?
				      (unsigned char)(pin_at.dir + 1) :
				      0;
	}
}

// Marks the points of the leads of the parts hung near their pins: of
// each such wire of the source, from the pin of the part straight out
// to the line of the pin it hangs from.
static void mark_leads(struct draw *dr)
{
	for (size_t h = 0; h < dr->sch.nhint; h++) {
		const struct sch_hint *hn = &dr->sch.hint[h];
		struct sch_at a = { 0, 0, 0 };
		struct sch_at b = { 0, 0, 0 };

		if (!hn->near) {
			continue;
		}
		a = sch_pin_at(&dr->sch.part[hn->part[0]], hn->pin[0]);
		b = sch_pin_at(&dr->sch.part[hn->part[1]], hn->pin[1]);
		while (inside(dr, b.x, b.y) &&
		       (b.dir % 2 ? b.y != a.y : b.x != a.x)) {
			dr->lead[idx(dr, b.x, b.y)] = 1;
			b.x += way_dx[b.dir];
			b.y += way_dy[b.dir];
		}
	}
}

// Marks the points straight out from each named pin, from its end, up
// to where the run of the wire is long enough for the name to lie on it.
static void mark_name_runs(struct draw *dr)
{
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		const struct sch_netname *nn = &dr->sch.netname[n];
		struct sch_at b = sch_pin_at(&dr->sch.part[nn->part], nn->pin);
		int run = hi(
			((2 * NAME_PAD) + sch_text_width(nn->text, FLAG_TEXT)) /
			GRID);

		for (int i = 1; i < run; i++) {
			b.x += way_dx[b.dir];
			b.y += way_dy[b.dir];
			if (!inside(dr, b.x, b.y)) {
				break;
			}
			dr->namerun[idx(dr, b.x, b.y)] = 1;
		}
	}
}

// Marks the tee spots: where the run straight out of a pin, a few units
// long, meets across it the line between two other pins of its net that
// face each other on it.  That line runs straight through there and
// the pin's wire joins it as a T: a wire of the net that turned there
// with an arm out on the far side would make the pin's join four ways,
// or step it round.
static void mark_tee_spots(struct draw *dr)
{
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		const struct sch_net *t = &dr->sch.net[k];

		for (size_t i = 0; i < t->nend; i++) {
			struct sch_at a = sch_pin_at(
				&dr->sch.part[t->end[i].part], t->end[i].pin);

			for (size_t j = 0; j < t->nend; j++) {
				struct sch_at b = sch_pin_at(
					&dr->sch.part[t->end[j].part],
					t->end[j].pin);
				int len = abs(b.x - a.x) + abs(b.y - a.y);

				if (i == j || b.dir != (a.dir + 2) % 4 ||
				    a.x + (way_dx[a.dir] * len) != b.x ||
				    a.y + (way_dy[a.dir] * len) != b.y) {
					continue;
				}
				for (size_t m = 0; m < t->nend; m++) {
					struct sch_at p = sch_pin_at(
						&dr->sch.part[t->end[m].part],
						t->end[m].pin);
					int x = a.dir % 2 ? a.x : p.x;
					int y = a.dir % 2 ? p.y : a.y;
					int u = abs(x - p.x) + abs(y - p.y);
					int v = abs(x - a.x) + abs(y - a.y);

					if (p.dir % 2 == a.dir % 2 || u < 1 ||
					    u > TEE_REACH || v < 1 ||
					    v >= len ||
					    p.x + (way_dx[p.dir] * u) != x ||
					    p.y + (way_dy[p.dir] * u) != y ||
					    !inside(dr, x, y)) {
						continue;
					}
					dr->tee[idx(dr, x, y)] |=
						(unsigned char)(1U << p.dir);
				}
			}
		}
	}
}

static void mark_flag_runs(struct draw *dr);
// Where a text goes: its point, its alignment, left (0), centered (1)
// or right (2), and whether it reads upward.
struct text_at {
	double x, y;
	int align, up;
};

static int flag_box(const struct draw *dr, const struct sch_part *q,
		    double b[4], struct text_at *ta);
static void thing_name(const struct draw *dr, size_t i, char *s);

// Whether the edge e is not free for a wire of group g: off the grid,
// laid, the run of a flag of another net, or over the drawing of a
// part (of no net, mark_draw_edges).
static int edge_taken(const struct draw *dr, int e, int g)
{
	return e < 0 || dr->eown[e] >= 0 ||
	       (dr->erun[e] >= 0 && dr->erun[e] != (int)dr->groups[g].net);
}

static int draw_extent(const struct sch_part *q, double e[4]);
static int wire_draw_touch(const struct sch_part *q, const int *a, const int *b,
			   double at[2]);

static void mark_draw_edges(struct draw *dr);

// Sets up the grid: its extent, the bodies and the pins.
static void grid(struct draw *dr)
{
	int e[4];
	size_t n = 0;

	if (!dr->sch.npart) {
		sch_die("%s: nothing to draw", dr->sch.file);
	}
	parts_extent(dr, e);
	dr->x0 = e[0] - MARGIN;
	dr->y0 = e[1] - MARGIN;
	dr->w = e[2] - e[0] + 2 * MARGIN + 1;
	dr->h = e[3] - e[1] + 2 * MARGIN + 1;
	n = (size_t)dr->w * (size_t)dr->h;
	dr->blocked = sch_alloc(n);
	dr->lead = sch_alloc(n);
	dr->namerun = sch_alloc(n);
	dr->tee = sch_alloc(n);
	dr->thru = sch_alloc(n);
	dr->pinnet = sch_alloc(n * sizeof *dr->pinnet);
	dr->eown = sch_alloc(2 * n * sizeof *dr->eown);
	dr->erun = sch_alloc(2 * n * sizeof *dr->erun);
	for (size_t i = 0; i < n; i++) {
		dr->pinnet[i] = -1;
		dr->eown[2 * i] = dr->eown[(2 * i) + 1] = -1;
		dr->erun[2 * i] = dr->erun[(2 * i) + 1] = -1;
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		block_body(dr, i);
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		mark_pins(dr, i);
	}
	mark_leads(dr);
	mark_name_runs(dr);
	mark_tee_spots(dr);
	mark_flag_runs(dr);
	mark_draw_edges(dr);
}

// A point of the grid.
struct gpt {
	int x, y;
};

// A step of the grid: from point a, the way d.
struct gstep {
	int a, d;
};

// The edge of step st, or -1 off the grid.
static int edge(const struct draw *dr, struct gstep st)
{
	int a = st.a;
	int x = a % dr->w;
	int y = a / dr->w;

	switch (st.d) {
	case SCH_R:
		return x + 1 < dr->w ? 2 * a : -1;
	case SCH_U:
		return y + 1 < dr->h ? (2 * a) + 1 : -1;
	case SCH_L:
		return x > 0 ? 2 * (a - 1) : -1;
	default:
		return y > 0 ? (2 * (a - dr->w)) + 1 : -1;
	}
}

// Marks the edges of the grid that touch the drawing of a part, but at
// its pins (wire_draw_touch), as runs of no net (erun): no wire runs
// along or across them.
static void mark_draw_edges(struct draw *dr)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		double e[4];

		if (!draw_extent(q, e)) {
			continue;
		}
		for (int y = (int)floor(e[1] / GRID) - 1;
		     y <= (int)ceil(e[3] / GRID) + 1; y++) {
			for (int x = (int)floor(e[0] / GRID) - 1;
			     x <= (int)ceil(e[2] / GRID) + 1; x++) {
				for (int d = 0; inside(dr, x, y) && d < 2;
				     d++) {
					const int a[2] = { x, y };
					const int b[2] = { x + way_dx[d],
							   y + way_dy[d] };
					int k = edge(dr, (struct gstep){
								 idx(dr, x, y),
								 d });
					double at[2];

					if (k >= 0 && dr->erun[k] < 0 &&
					    wire_draw_touch(q, a, b, at)) {
						dr->erun[k] = INT_MAX;
					}
				}
			}
		}
	}
}

// The bit of the way d among the ways of a point.
static unsigned way_bit(int d)
{
	return 1U << (unsigned)d;
}

// The ways of a wire straight across the way d.
static unsigned across(int d)
{
	return d % 2 ? (unsigned)WAYS_X : (unsigned)WAYS_Y;
}

// The ways from point a whose edges group gr takes (NULL: any group).
static unsigned ways(const struct draw *dr, int a, const struct group *gr)
{
	unsigned m = 0;

	for (int d = 0; d < 4; d++) {
		int e = edge(dr, (struct gstep){ a, d });

		if (e >= 0 && dr->eown[e] >= 0 &&
		    (!gr || dr->eown[e] == (int)(gr - dr->groups))) {
			m |= way_bit(d);
		}
	}
	return m;
}

static int bits(unsigned m)
{
	int n = 0;

	for (; m; m >>= 1U) {
		n += (int)(m & 1U);
	}
	return n;
}

static void push(struct draw *dr, int s)
{
	size_t i = dr->nheap++;

	dr->heap[i] = s;
	while (i > 0) {
		size_t up = (i - 1) / 2;
		int t = 0;

		if (dr->cost[dr->heap[up]] <= dr->cost[dr->heap[i]]) {
			break;
		}
		t = dr->heap[up];
		dr->heap[up] = dr->heap[i];
		dr->heap[i] = t;
		i = up;
	}
}

static int pop(struct draw *dr)
{
	int top = dr->heap[0];
	size_t i = 0;

	dr->heap[0] = dr->heap[--dr->nheap];
	for (;;) {
		size_t l = (2 * i) + 1;
		size_t r = l + 1;
		size_t m = i;
		int t = 0;

		if (l < dr->nheap &&
		    dr->cost[dr->heap[l]] < dr->cost[dr->heap[m]]) {
			m = l;
		}
		if (r < dr->nheap &&
		    dr->cost[dr->heap[r]] < dr->cost[dr->heap[m]]) {
			m = r;
		}
		if (m == i) {
			return top;
		}
		t = dr->heap[m];
		dr->heap[m] = dr->heap[i];
		dr->heap[i] = t;
		i = m;
	}
}

// The extra cost of a point for group gr: next to a body or another
// group's wire.
static int near_cost(const struct draw *dr, struct gpt p,
		     const struct group *gr)
{
	int c = 0;

	for (int d = 0; d < 4; d++) {
		int nx = p.x + way_dx[d];
		int ny = p.y + way_dy[d];
		int a = 0;

		if (!inside(dr, nx, ny)) {
			continue;
		}
		a = idx(dr, nx, ny);
		if (dr->blocked[a] || (ways(dr, a, NULL) & ~ways(dr, a, gr))) {
			c += NEAR;
		}
	}
	return c;
}

// Whether a junction, or a point that would become one, stands next to
// p: two dots side by side read as a smudge.
static int next_to_dot(const struct draw *dr, struct gpt p)
{
	for (int d = 0; d < 4; d++) {
		int nx = p.x + way_dx[d];
		int ny = p.y + way_dy[d];

		if (inside(dr, nx, ny) &&
		    bits(ways(dr, idx(dr, nx, ny), NULL)) >= 3) {
			return 1;
		}
	}
	return 0;
}

// Whether a pin stands next to p: a junction there would sit on its
// lead, as if the branch came from the pin.  But for a pin of group g
// that faces as the pin s does, p on the line across through the point
// out from s: a junction on the wire down a column of pins of a net,
// unless a pin of the group faces p down that line.
static int next_to_pin(const struct draw *dr, int g, struct sch_at s,
		       struct gpt p)
{
	const struct group *gr = &dr->groups[g];
	const struct sch_net *t = &dr->sch.net[gr->net];
	int back = (s.dir + 2) % 4;
	int col = s.dir % 2 ? p.y == s.y + way_dy[s.dir] :
			      p.x == s.x + way_dx[s.dir];
	int own = 0;
	int aimed = 0;

	for (size_t j = 0; col && j < gr->nend; j++) {
		const struct sch_end *e = &t->end[gr->end[j]];
		struct sch_at a = sch_pin_at(&dr->sch.part[e->part], e->pin);
		int k = abs(p.x - a.x) + abs(p.y - a.y);

		own = own || (a.x == p.x + way_dx[back] &&
			      a.y == p.y + way_dy[back] && a.dir == s.dir);
		aimed = aimed || (a.dir % 2 != s.dir % 2 && k > 0 &&
				  a.x + (way_dx[a.dir] * k) == p.x &&
				  a.y + (way_dy[a.dir] * k) == p.y);
	}
	for (int d = 0; d < 4; d++) {
		int nx = p.x + way_dx[d];
		int ny = p.y + way_dy[d];

		if (inside(dr, nx, ny) && dr->pinnet[idx(dr, nx, ny)] != -1 &&
		    !(d == back && own && !aimed)) {
			return 1;
		}
	}
	return 0;
}

// A side a path keeps to: the way, and the two pins it runs between.
struct keep {
	int side, x[2], y[2];
	int cost; // Of each point off the side.
};

// The cost of straying off the side: a point past the line of the pins
// on the wrong side, but for the points next to the pins.
static int stray(const struct keep *k, struct gpt p)
{
	int near = 0;
	int off = 0;
	int x = p.x;
	int y = p.y;

	if (!k || k->side < 0) {
		return 0;
	}
	for (int i = 0; i < 2; i++) {
		near = near || abs(x - k->x[i]) + abs(y - k->y[i]) <= 1;
	}
	switch (k->side) {
	case SCH_U:
		off = y < (k->y[0] > k->y[1] ? k->y[0] : k->y[1]);
		break;
	case SCH_D:
		off = y > (k->y[0] < k->y[1] ? k->y[0] : k->y[1]);
		break;
	case SCH_R:
		off = x < (k->x[0] > k->x[1] ? k->x[0] : k->x[1]);
		break;
	default:
		off = x > (k->x[0] < k->x[1] ? k->x[0] : k->x[1]);
		break;
	}
	return off && !near ? k->cost : 0;
}

// A path to route: of group g, from the pin s to its tree: a point of
// its wires where a T may be made, or, if the tree has no wire yet (t.x
// not INT_MIN), the pin t; kept to the side k, if any.  A free leg, the
// lead of a part hung near its pin, crosses other wires at no cost.
struct leg {
	int g;
	struct sch_at s, t;
	const struct keep *k;
	int free;
	int straight; // Said straight: one turn at the most, if it may.
	int only; // To the pin t alone, through no point of the tree.
	// Of a leg said straight to the tree from s, the other pin of the
	// wire said, in the tree already, whose line out the leg ends on;
	// NULL if none.
	const struct sch_at *on;
};

// Whether a wire of group g may pass the point a the way d: no body
// there, and no pin but one of a part placed across two lines, of the
// group's net, that points across the way.
static int may_pass(const struct draw *dr, int a, int g, int d)
{
	if (dr->blocked[a]) {
		return 0;
	}
	if (dr->pinnet[a] == -1) {
		return 1;
	}
	return dr->thru[a] && dr->pinnet[a] == (int)dr->groups[g].net &&
	       (dr->thru[a] - 1) % 2 != d % 2;
}

// Starts the search of the leg lg: the point out from its pin, if a
// wire may start there.  Returns 0 if not.
static int route_start(struct draw *dr, const struct leg *lg)
{
	const struct group *gr = &dr->groups[lg->g];
	int sd = lg->s.dir;
	int s0x = lg->s.x + way_dx[sd];
	int s0y = lg->s.y + way_dy[sd];
	int at_t = s0x == lg->t.x && s0y == lg->t.y;
	int a = 0;
	unsigned other = 0;

	if (!inside(dr, s0x, s0y)) {
		return 0;
	}
	a = idx(dr, s0x, s0y);
	other = ways(dr, a, NULL) & ~ways(dr, a, gr);
	if ((dr->blocked[a] && !at_t) || (dr->pinnet[a] != -1 && !at_t) ||
	    (other && (other != across(sd) || ways(dr, a, gr)))) {
		return 0;
	}
	dr->cost[(a * 4) + sd] = STEP;
	push(dr, (a * 4) + sd);
	return 1;
}

// The way the pin of group gr at point a points, or -1 if none of its
// pins is there.
static int group_pin_way(const struct draw *dr, const struct group *gr, int a)
{
	const struct sch_net *t = &dr->sch.net[gr->net];
	int x = (a % dr->w) + dr->x0;
	int y = (a / dr->w) + dr->y0;

	for (size_t j = 0; j < gr->nend; j++) {
		const struct sch_end *e = &t->end[gr->end[j]];
		struct sch_at at = sch_pin_at(&dr->sch.part[e->part], e->pin);

		if (at.x == x && at.y == y) {
			return at.dir;
		}
	}
	return -1;
}

// Whether a wire of group gr coming the way d may end at the point a, a
// pin of the group, as a T: the pin's one wire runs straight on from
// its lead, the wire comes in across it, and no other net's wire and
// no junction is there or next to it.  The lead, its wire and the new
// one meet there with a dot, as on any wire.
static int pin_tee(const struct draw *dr, const struct group *gr, int a, int d)
{
	int pd = group_pin_way(dr, gr, a);
	unsigned mine = ways(dr, a, gr);
	struct gpt p = { (a % dr->w) + dr->x0, (a / dr->w) + dr->y0 };

	return pd >= 0 && !dr->thru[a] && mine == way_bit(pd) &&
	       pd % 2 != d % 2 && !(ways(dr, a, NULL) & ~mine) &&
	       !next_to_dot(dr, p);
}

// Whether a wire of another net than group g's runs on along the line
// from point a the way d, after no more than END_GAP units free of
// anything (no wire, body or pin): so a wire of g ending at a would lie
// end to end with it on one line, and read as one with it.
static int collinear_near(const struct draw *dr, size_t g, int a, int d)
{
	int net = (int)dr->groups[g].net;
	int x = (a % dr->w) + dr->x0;
	int y = (a / dr->w) + dr->y0;

	for (int j = 1; j <= END_GAP + 1; j++) {
		int p = idx(dr, x, y);
		int e = edge(dr, (struct gstep){ p, d });
		int o = e < 0 ? -1 : dr->eown[e];

		if (e < 0) {
			return 0;
		}
		if (o >= 0) {
			return j > 1 && (int)dr->groups[o].net != net;
		}
		if (j > END_GAP) {
			return 0;
		}
		x += way_dx[d];
		y += way_dy[d];
		p = idx(dr, x, y);
		if (dr->blocked[p] || dr->pinnet[p] != -1 ||
		    ways(dr, p, NULL)) {
			e = edge(dr, (struct gstep){ p, d });
			o = e < 0 ? -1 : dr->eown[e];
			return !dr->blocked[p] && dr->pinnet[p] == -1 &&
			       o >= 0 && (int)dr->groups[o].net != net;
		}
	}
	return 0;
}

// The cost of the step of the leg lg from state s, at the way d, the
// way nd to the point b at p; or -1 if the step may not be taken.
static int step_cost(const struct draw *dr, const struct leg *lg, int s,
		     struct gstep to, struct gpt p)
{
	const struct group *gr = &dr->groups[lg->g];
	int d = s % 4;
	int nd = to.d;
	int b = to.a;
	unsigned bm = 0;
	unsigned bo = 0;
	int crossing = 0;
	int c = 0;

	if (p.x == lg->t.x && p.y == lg->t.y) {
		if (nd != (lg->t.dir + 2) % 4) {
			return -1;
		}
	} else if (!may_pass(dr, b, lg->g, nd) && !pin_tee(dr, gr, b, nd)) {
		return -1;
	}
	bm = ways(dr, b, gr);
	bo = ways(dr, b, NULL) & ~bm;
	crossing = bo != 0;
	if (bm && lg->only) {
		return -1;
	}
	if (crossing && (bm || bo != across(nd))) {
		return -1;
	}
	if (bm && (bits(bm) > 2 || (bm & way_bit((nd + 2) % 4)))) {
		return -1;
	}
	c = dr->cost[s] + STEP +
	    (nd != d ? BEND + (dr->namerun[s / 4] ? NAME_BEND : 0) +
			       ((dr->tee[s / 4] &
				 (way_bit((d + 2) % 4) | way_bit(nd))) ?
					NAME_BEND :
					0) :
		       0) +
	    (crossing && !lg->free && !dr->lead[b] ? CROSS : 0) +
	    near_cost(dr, p, gr) + stray(lg->k, p);
	if (bm && (next_to_dot(dr, p) || next_to_pin(dr, lg->g, lg->s, p) ||
		   dr->pinnet[b] != -1)) {
		c += CROWD;
	}
	if (collinear_near(dr, (size_t)lg->g, b, nd) ||
	    collinear_near(dr, (size_t)lg->g, s / 4, (nd + 2) % 4)) {
		c += END_ON;
	}
	return c;
}

// Takes the steps of the leg lg from state s at point x: each way on but
// back, to a point it may go to, at what it costs.  Through a wire of
// another group only straight across.
static void expand(struct draw *dr, const struct leg *lg, int s, struct gpt x)
{
	int a = s / 4;
	int d = s % 4;
	unsigned other = ways(dr, a, NULL) & ~ways(dr, a, &dr->groups[lg->g]);

	for (int nd = 0; nd < 4; nd++) {
		struct gpt p = { x.x + way_dx[nd], x.y + way_dy[nd] };
		int e = 0;
		int c = 0;
		int ns = 0;

		// Across the pin of a part placed across, straight on.
		if (nd == (d + 2) % 4 || !inside(dr, p.x, p.y) ||
		    ((other || (dr->pinnet[a] != -1 && dr->thru[a])) &&
		     nd != d)) {
			continue;
		}
		e = edge(dr, (struct gstep){ a, nd });
		if (edge_taken(dr, e, lg->g)) {
			continue;
		}
		c = step_cost(dr, lg, s,
			      (struct gstep){ idx(dr, p.x, p.y), nd }, p);
		c += c >= 0 && dr->etext[e] ? TEXT_STEP : 0;
		ns = (idx(dr, p.x, p.y) * 4) + nd;
		if (c >= 0 && c < dr->cost[ns]) {
			dr->cost[ns] = c;
			dr->from[ns] = s;
			push(dr, ns);
		}
	}
}

// Searches the way of the leg lg; returns the state it ends in, or -1.
static int route_search(struct draw *dr, const struct leg *lg)
{
	const struct group *gr = &dr->groups[lg->g];

	while (dr->nheap) {
		int s = pop(dr);
		int a = s / 4;
		int d = s % 4;
		struct gpt x = { (a % dr->w) + dr->x0, (a / dr->w) + dr->y0 };
		unsigned mine = ways(dr, a, gr);
		unsigned other = ways(dr, a, NULL) & ~mine;

		if (x.x == lg->t.x && x.y == lg->t.y) {
			if (d == (lg->t.dir + 2) % 4) {
				return s;
			}
			continue;
		}
		if (mine && (dr->pinnet[a] == -1 || pin_tee(dr, gr, a, d))) {
			if (bits(mine) <= 2 && !(mine & way_bit((d + 2) % 4)) &&
			    !other) {
				return s;
			}
			continue;
		}
		expand(dr, lg, s, x);
	}
	return -1;
}

// The cost of a path of one turn at the most: of its length and running
// next to what it passes (run), and of its turn, crossings, text and
// crowded junction (pen).
struct ell_cost {
	int run, pen;
};

// Adds the cost of a step of the leg lg into point p the way d, laid as
// one turn at the most, to *ec, as step_cost has it; returns -1 if the
// step may not be taken, else 0.  *end is set if p is where the leg
// ends: its pin, or a point of its tree where it makes a T.
// Whether the point p lies where a leg said straight may end: on the
// line out of the other pin of its wire (lg->on), if it has one, so the
// whole wire from pin to pin turns at most once.
static int on_line(const struct leg *lg, struct gpt p)
{
	const struct sch_at *o = lg->on;

	return !o || (o->dir % 2 == 0 ?
			      p.y == o->y && (p.x - o->x) * way_dx[o->dir] > 0 :
			      p.x == o->x && (p.y - o->y) * way_dy[o->dir] > 0);
}

static int ell_step(const struct draw *dr, const struct leg *lg, struct gpt p,
		    int d, struct ell_cost *ec, int *end)
{
	const struct group *gr = &dr->groups[lg->g];
	int a = 0;
	int e = 0;
	unsigned mine = 0;
	unsigned other = 0;

	*end = 0;
	if (!inside(dr, p.x, p.y)) {
		return -1;
	}
	a = idx(dr, p.x, p.y);
	e = edge(dr, (struct gstep){ idx(dr, p.x - way_dx[d], p.y - way_dy[d]),
				     d });
	if (edge_taken(dr, e, lg->g)) {
		return -1;
	}
	ec->run += STEP;
	if (p.x == lg->t.x && p.y == lg->t.y) {
		*end = d == (lg->t.dir + 2) % 4;
		return *end ? 0 : -1;
	}
	if (dr->blocked[a] || dr->pinnet[a] != -1) {
		return -1;
	}
	mine = ways(dr, a, gr);
	other = ways(dr, a, NULL) & ~mine;
	if (other && (mine || other != across(d))) {
		return -1;
	}
	if (mine) {
		*end = lg->t.x == INT_MIN && bits(mine) <= 2 &&
		       !(mine & way_bit((d + 2) % 4)) && on_line(lg, p);
		ec->pen += next_to_dot(dr, p) ||
					   next_to_pin(dr, lg->g, lg->s, p) ?
				   CROWD :
				   0;
		return *end ? 0 : -1;
	}
	ec->run += near_cost(dr, p, gr);
	ec->pen += (other && !lg->free && !dr->lead[a] ? CROSS : 0) +
		   (dr->etext[e] ? TEXT_STEP : 0);
	return 0;
}

// Walks the leg lg from point p the way d for up to n steps, adding the
// cost of each to *ec; returns the steps to where it ends, 0 if it does
// not, and -1 at a step it may not take.
static int ell_walk(const struct draw *dr, const struct leg *lg, struct gpt p,
		    int d, int n, struct ell_cost *ec)
{
	for (int i = 1; i <= n; i++) {
		struct gpt q = { p.x + (way_dx[d] * i), p.y + (way_dy[d] * i) };
		int end = 0;

		if (ell_step(dr, lg, q, d, ec, &end) < 0) {
			return -1;
		}
		if (end) {
			return i;
		}
	}
	return 0;
}

// The best path of the leg lg of one turn at the most so far: out n
// steps, then m the way d, at the cost c; c.pen INT_MAX for none yet.
struct ell_best {
	int n, d, m;
	struct ell_cost c;
};

// Takes the path out n steps, then m the way d, at the cost c, if it is
// better than *b: with less turn, crossing, text and crowding; of two
// alike, the one that runs further out before it turns, so a wire said
// straight keeps to its own line as long as it may.
static void ell_take(struct ell_best *b, int n, int d, int m, struct ell_cost c)
{
	if (c.pen < b->c.pen || (c.pen == b->c.pen && n > b->n)) {
		*b = (struct ell_best){ n, d, m, c };
	}
}

// Lays the leg lg, said straight, as a path with one turn at the most:
// out the way its pin points, then across to its end; of such paths the
// one ell_take prefers.  Adds its cost; returns 0 if there is none.
static int route_ell(struct draw *dr, const struct leg *lg)
{
	struct group *gr = &dr->groups[lg->g];
	int d0 = lg->s.dir;
	int far = dr->w + dr->h;
	struct ell_best b = { 0, d0, 0, { 0, INT_MAX } };
	struct ell_cost c0 = { 0, 0 };

	for (int n = 1; n <= far; n++) {
		struct gpt p = { lg->s.x + (way_dx[d0] * n),
				 lg->s.y + (way_dy[d0] * n) };
		int end = 0;

		if (ell_step(dr, lg, p, d0, &c0, &end) < 0) {
			break;
		}
		if (end) {
			ell_take(&b, n, d0, 0, c0);
			break;
		}
		for (int t = 1; t < 4; t += 2) {
			int d1 = (d0 + t) % 4;
			struct ell_cost c = { c0.run, c0.pen + BEND };
			int m = ell_walk(dr, lg, p, d1, far, &c);

			if (m > 0) {
				ell_take(&b, n, d1, m, c);
			}
		}
	}
	if (b.c.pen == INT_MAX) {
		return 0;
	}
	for (int i = 0; i < b.n + b.m; i++) {
		int out = i < b.n ? i : b.n;
		int across_n = i < b.n ? 0 : i - b.n;
		int x = lg->s.x + (way_dx[d0] * out) + (way_dx[b.d] * across_n);
		int y = lg->s.y + (way_dy[d0] * out) + (way_dy[b.d] * across_n);
		int e = edge(dr, (struct gstep){ idx(dr, x, y),
						 i < b.n ? d0 : b.d });

		dr->eown[e] = lg->g;
		gr->edge =
			xrealloc(gr->edge, (gr->nedge + 1) * sizeof *gr->edge);
		gr->edge[gr->nedge++] = e;
	}
	gr->cost += b.c.run + b.c.pen;
	return 1;
}

// Lays the leg lg as one straight line, if its pin faces the pin it
// goes to on one line and nothing stands on the way: no body, pin,
// wire or text.  A leg so laid would otherwise bend away from a wire
// beside it as soon as the length beside it costs more than the bends.
// Adds its cost; returns 0 if it is not laid.
static int route_straight(struct draw *dr, const struct leg *lg)
{
	struct group *gr = &dr->groups[lg->g];
	int d = lg->s.dir;
	int len = 0;
	int c = 0;

	if (lg->t.x == INT_MIN) {
		return 0;
	}
	len = abs(lg->t.x - lg->s.x) + abs(lg->t.y - lg->s.y);
	c = STEP * len;
	if (len == 0 || lg->t.dir != (d + 2) % 4 ||
	    lg->s.x + (way_dx[d] * len) != lg->t.x ||
	    lg->s.y + (way_dy[d] * len) != lg->t.y) {
		return 0;
	}
	for (int i = 0; i < len; i++) {
		struct gpt p = { lg->s.x + (way_dx[d] * i),
				 lg->s.y + (way_dy[d] * i) };
		int a = idx(dr, p.x, p.y);
		int e = edge(dr, (struct gstep){ a, d });

		if (edge_taken(dr, e, lg->g) || dr->etext[e]) {
			return 0;
		}
		if (i > 0 &&
		    (!may_pass(dr, a, lg->g, d) || ways(dr, a, NULL))) {
			return 0;
		}
		c += i > 0 ? near_cost(dr, p, gr) : 0;
	}
	gr->edge = xrealloc(gr->edge,
			    (gr->nedge + (size_t)len) * sizeof *gr->edge);
	for (int i = 0; i < len; i++) {
		int a = idx(dr, lg->s.x + (way_dx[d] * i),
			    lg->s.y + (way_dy[d] * i));
		int e = edge(dr, (struct gstep){ a, d });

		dr->eown[e] = lg->g;
		gr->edge[gr->nedge++] = e;
	}
	gr->cost += c;
	return 1;
}

// Routes the leg lg: straight if it may be, else the cheapest way.
// Lays the path and adds its cost; returns 0 if there is none.
static int route(struct draw *dr, const struct leg *lg)
{
	int n = dr->w * dr->h * 4;
	int goal = -1;
	struct group *gr = &dr->groups[lg->g];

	if (route_straight(dr, lg) || (lg->straight && route_ell(dr, lg))) {
		return 1;
	}
	for (int i = 0; i < n; i++) {
		dr->cost[i] = INT_MAX;
		dr->from[i] = -1;
	}
	dr->nheap = 0;
	if (!route_start(dr, lg)) {
		return 0;
	}
	goal = route_search(dr, lg);
	if (goal < 0) {
		return 0;
	}
	gr->cost += dr->cost[goal];
	for (int s = goal; s >= 0; s = dr->from[s]) {
		int e = edge(dr, (struct gstep){ s / 4, ((s % 4) + 2) % 4 });

		dr->eown[e] = lg->g;
		gr->edge =
			xrealloc(gr->edge, (gr->nedge + 1) * sizeof *gr->edge);
		gr->edge[gr->nedge++] = e;
	}
	return 1;
}

// Takes the wires of group g off the grid.
static void rip(struct draw *dr, size_t g)
{
	for (size_t i = 0; i < dr->groups[g].nedge; i++) {
		dr->eown[dr->groups[g].edge[i]] = -1;
	}
	dr->groups[g].nedge = 0;
	dr->groups[g].cost = 0;
	dr->groups[g].crossed = 0;
}

static struct sch_at end_at(struct draw *dr, const struct sch_end *e)
{
	return sch_pin_at(&dr->sch.part[e->part], e->pin);
}

// The pins of a group being routed: where each stands, and whether it
// is wired.
struct group_pins {
	size_t m;
	struct sch_at *p;
	int *done;
};

// The tree of a leg, not a pin.
static const struct sch_at to_tree = { INT_MIN, INT_MIN, 0 };

// The index among the pins gp of group gr of pin i of hint hn, or -1.
static long hint_pin(const struct draw *dr, const struct group *gr,
		     const struct sch_hint *hn, int i)
{
	const struct sch_net *t = &dr->sch.net[gr->net];
	long at = -1;

	for (size_t j = 0; j < gr->nend; j++) {
		const struct sch_end *e = &t->end[gr->end[j]];

		if (e->part == hn->part[i] && e->pin == hn->pin[i]) {
			at = (long)j;
		}
	}
	return at;
}

// Whether hint h is the lead of a part hung near a pin that no wire
// the source names of group gr ends at: a lead that stands alone.
static int lone_lead(const struct draw *dr, const struct group *gr, size_t h)
{
	const struct sch_hint *hn = &dr->sch.hint[h];

	if (!hn->near) {
		return 0;
	}
	for (size_t o = 0; o < dr->sch.nhint; o++) {
		const struct sch_hint *w = &dr->sch.hint[o];

		for (int i = 0; !w->near && i < 2; i++) {
			for (int j = 0; j < 2; j++) {
				if (w->part[i] == hn->part[j] &&
				    w->pin[i] == hn->pin[j] &&
				    hint_pin(dr, gr, w, 0) >= 0 &&
				    hint_pin(dr, gr, w, 1) >= 0) {
					return 0;
				}
			}
		}
	}
	return 1;
}

// The end (0 or 1) of wire hn, said with a side, whose pin points away
// from that side, so its wire leaves the pin on the other side and the
// side cannot be kept; -1 if none.
static int side_away(const struct draw *dr, const struct sch_hint *hn)
{
	for (int i = 0; hn->side >= 0 && i < 2; i++) {
		struct sch_at a =
			sch_pin_at(&dr->sch.part[hn->part[i]], hn->pin[i]);

		if (a.dir == (hn->side + 2) % 4) {
			return i;
		}
	}
	return -1;
}

// Routes the wires of group g that the source names, with their sides,
// first, the leads that stand alone before the rest, so each hangs at
// its pin: the first from pin to pin, each after it from a pin not yet
// wired to the tree, and from both if neither is; *wired is set once a
// wire is laid.  Returns 0 if one finds no way.
static int route_hints(struct draw *dr, size_t g, struct group_pins *gp,
		       int *wired)
{
	const struct group *gr = &dr->groups[g];
	const struct sch_at *p = gp->p;

	for (size_t o = 0; o < 2 * dr->sch.nhint; o++) {
		size_t h = o % dr->sch.nhint;
		const struct sch_hint *hn = &dr->sch.hint[h];
		long a = hint_pin(dr, gr, hn, 0);
		long b = hint_pin(dr, gr, hn, 1);
		struct keep k = { 0, { 0, 0 }, { 0, 0 }, 0 };
		struct leg lg = { (int)g,   to_tree,	  to_tree, &k,
				  hn->near, hn->straight, 0,	   NULL };
		int both = 0;

		if (a < 0 || b < 0 || (gp->done[a] && gp->done[b]) ||
		    lone_lead(dr, gr, h) != (o < dr->sch.nhint)) {
			continue;
		}
		k = (struct keep){ hn->side,
				   { p[a].x, p[b].x },
				   { p[a].y, p[b].y },
				   side_away(dr, hn) < 0 ? SIDE_KEPT : SIDE };
		lg.s = p[b];
		if (!*wired) {
			lg.t = p[a];
		} else if (gp->done[b]) {
			lg.s = p[a];
			lg.on = &p[b];
		} else {
			both = !gp->done[a];
		}
		if (!route(dr, &lg)) {
			return 0;
		}
		lg.s = p[a];
		if (both && !route(dr, &lg)) {
			return 0;
		}
		gp->done[a] = gp->done[b] = 1;
		*wired = 1;
	}
	return 1;
}

// Routes the spine of group g, if nothing is wired: the two pins that
// face each other on one line farthest apart.  Else the first pin is
// where the tree starts.
static void route_spine(struct draw *dr, size_t g, struct group_pins *gp,
			int *wired)
{
	const struct sch_at *p = gp->p;
	int far = -1;
	size_t si = 0;
	size_t sj = 0;

	for (size_t i = 0; i < gp->m; i++) {
		for (size_t j = 0; j < gp->m; j++) {
			int len = abs(p[j].x - p[i].x) + abs(p[j].y - p[i].y);

			if (i != j && p[j].dir == (p[i].dir + 2) % 4 &&
			    p[i].x + way_dx[p[i].dir] * len == p[j].x &&
			    p[i].y + way_dy[p[i].dir] * len == p[j].y &&
			    len > far) {
				far = len;
				si = i;
				sj = j;
			}
		}
	}
	if (far > 0) {
		struct leg lg = { (int)g, p[sj], p[si], NULL, 0, 0, 0, NULL };

		if (route(dr, &lg)) {
			gp->done[si] = gp->done[sj] = 1;
			*wired = 1;
			return;
		}
	}
	gp->done[0] = 1;
}

// Lays the wire of group g from the pin s straight out the way it points
// to the pin t that faces it on that line, or to the first point of the
// group's tree on the way, where it makes a T, if nothing else stands on
// the way: no body, pin, wire or text.  Returns whether it laid it.
static int lay_line(struct draw *dr, size_t g, struct sch_at s, struct sch_at t)
{
	struct group *gr = &dr->groups[g];
	int d = s.dir;
	int len = abs(t.x - s.x) + abs(t.y - s.y);
	int n = 0;
	int c = 0;

	for (n = 1; n <= len; n++) {
		struct gpt p = { s.x + (way_dx[d] * n), s.y + (way_dy[d] * n) };
		int a = idx(dr, p.x, p.y);
		int e = edge(dr, (struct gstep){ idx(dr, p.x - way_dx[d],
						     p.y - way_dy[d]),
						 d });
		unsigned mine = ways(dr, a, &dr->groups[g]);

		if (edge_taken(dr, e, (int)g) || dr->etext[e]) {
			return 0;
		}
		c += STEP;
		if (n == len) {
			break;
		}
		if (dr->blocked[a] || dr->pinnet[a] != -1 ||
		    (ways(dr, a, NULL) & ~mine)) {
			return 0;
		}
		if (mine) {
			if (bits(mine) > 2 || (mine & way_bit((d + 2) % 4))) {
				return 0;
			}
			break;
		}
		c += near_cost(dr, p, gr);
	}
	gr->edge =
		xrealloc(gr->edge, (gr->nedge + (size_t)n) * sizeof *gr->edge);
	for (int i = 0; i < n; i++) {
		int e = edge(dr, (struct gstep){ idx(dr, s.x + (way_dx[d] * i),
						     s.y + (way_dy[d] * i)),
						 d });

		dr->eown[e] = (int)g;
		gr->edge[gr->nedge++] = e;
	}
	gr->cost += c;
	return 1;
}

// Lays the line from each pin of group g not yet wired to a pin wired
// that faces it on one line, the longest first, where lay_line may: so
// a signal runs straight to its pin even where the tree began with the
// source's wires, as a bundle of pins tied together, and the other pins
// would join that nearer, with a bend.
static void route_lines(struct draw *dr, size_t g, struct group_pins *gp)
{
	const struct sch_at *p = gp->p;
	char *tried = sch_alloc(gp->m);

	for (;;) {
		int far = 0;
		size_t si = gp->m;
		size_t sj = 0;

		for (size_t i = 0; i < gp->m; i++) {
			for (size_t j = 0;
			     !gp->done[i] && !tried[i] && j < gp->m; j++) {
				int len = abs(p[j].x - p[i].x) +
					  abs(p[j].y - p[i].y);

				if (gp->done[j] &&
				    p[j].dir == (p[i].dir + 2) % 4 &&
				    p[i].x + (way_dx[p[i].dir] * len) ==
					    p[j].x &&
				    p[i].y + (way_dy[p[i].dir] * len) ==
					    p[j].y &&
				    len > far) {
					far = len;
					si = i;
					sj = j;
				}
			}
		}
		if (si == gp->m) {
			break;
		}
		tried[si] = 1;
		gp->done[si] = lay_line(dr, g, p[si], p[sj]);
	}
	free(tried);
}

// The pin of gp not wired nearest a pin wired, or gp->m if none.
static size_t nearest_pin(const struct group_pins *gp)
{
	const struct sch_at *p = gp->p;
	size_t best = gp->m;
	int bd = INT_MAX;

	for (size_t j = 0; j < gp->m; j++) {
		for (size_t i = 0; !gp->done[j] && i < gp->m; i++) {
			int dd = abs(p[i].x - p[j].x) + abs(p[i].y - p[j].y);

			if (gp->done[i] && dd < bd) {
				bd = dd;
				best = j;
			}
		}
	}
	return best;
}

// Routes the rest of the pins of group g to its tree, the nearest
// first.  Returns 0 if one finds no way.
static int route_rest(struct draw *dr, size_t g, struct group_pins *gp,
		      int wired)
{
	for (;;) {
		size_t best = nearest_pin(gp);
		struct leg lg = {
			(int)g, to_tree, to_tree, NULL, 0, 0, 0, NULL
		};

		if (best == gp->m) {
			return 1;
		}
		// A pin a wire of the tree runs across is joined there.
		if (ways(dr, idx(dr, gp->p[best].x, gp->p[best].y),
			 &dr->groups[g])) {
			gp->done[best] = 1;
			continue;
		}
		lg.s = gp->p[best];
		if (!wired) {
			size_t first = 0;

			while (!gp->done[first]) {
				first++;
			}
			lg.t = gp->p[first];
		}
		if (!route(dr, &lg)) {
			return 0;
		}
		wired = 1;
		gp->done[best] = 1;
	}
}

static int underlines(const struct sch_part *q, double l[4]);

// How many units out from its pin the line under the name of flag q
// reaches, or 0 if it has none.
static int under_units(const struct sch_part *q)
{
	double l[4];

	return q->dev->shape->flag && underlines(q, l) ?
		       hi(fabs(l[2] - l[0]) / GRID) :
		       0;
}

// Marks the edges of the run of the wire under the name of each flag
// of a supply on a pin across, from the pin it hangs from out to the
// end of its underline, and those across at that end, for the flag's
// net alone.
static void mark_flag_runs(struct draw *dr)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		int run = under_units(q);
		struct sch_at f = { 0, 0, 0 };
		int back = 0;
		int k = 1;

		if (!run || q->dev->shape->npin != 1) {
			continue;
		}
		f = sch_pin_at(q, 0);
		back = (f.dir + 2) % 4;
		// The pin it hangs from, a few units in at the most.
		while (k <= LABEL_OUTS &&
		       inside(dr, f.x + (way_dx[f.dir] * k),
			      f.y + (way_dy[f.dir] * k)) &&
		       dr->pinnet[idx(dr, f.x + (way_dx[f.dir] * k),
				      f.y + (way_dy[f.dir] * k))] == -1) {
			k++;
		}
		if (k > LABEL_OUTS) {
			continue;
		}
		for (int j = -k; j < run; j++) {
			int x = f.x + (way_dx[back] * j);
			int y = f.y + (way_dy[back] * j);
			int e = inside(dr, x, y) ?
					edge(dr, (struct gstep){ idx(dr, x, y),
								 back }) :
					-1;

			if (e >= 0) {
				dr->erun[e] = net_of(dr, i, 0);
			}
			// Up through its name, between its ends, no wire.
			e = j > 0 && inside(dr, x, y) ?
				    edge(dr, (struct gstep){ idx(dr, x, y),
							     SCH_U }) :
				    -1;
			if (e >= 0) {
				dr->erun[e] = INT_MAX;
			}
		}
		// Its end, where the rest of its net may join it.
		for (int t = 1; t < 4; t += 2) {
			int x = f.x + (way_dx[back] * run);
			int y = f.y + (way_dy[back] * run);
			int e = inside(dr, x, y) ?
					edge(dr,
					     (struct gstep){ idx(dr, x, y),
							     (back + t) % 4 }) :
					-1;

			if (e >= 0) {
				dr->erun[e] = net_of(dr, i, 0);
			}
		}
	}
}

// Whether the edge of step st is free to lay, to the point a: no wire
// on it, and, but at pin end, no body or pin at a, and no wire but
// one straight across, which it crosses (*cross set).
static int lay_free(const struct draw *dr, struct gstep st, int a, int end,
		    int *cross)
{
	int e = edge(dr, st);
	unsigned w = ways(dr, a, NULL);

	*cross = 0;
	if (e < 0 || dr->eown[e] >= 0) {
		return 0;
	}
	if (end) {
		return 1;
	}
	*cross = w != 0;
	return !dr->blocked[a] && dr->pinnet[a] == -1 &&
	       (!w || w == across(st.d));
}

// Whether the source says a wire from the pin end i of group gr to
// another of its pins.
static int wire_said(const struct draw *dr, const struct group *gr, size_t i)
{
	const struct sch_end *e = &dr->sch.net[gr->net].end[gr->end[i]];

	for (size_t h = 0; h < dr->sch.nhint; h++) {
		const struct sch_hint *hn = &dr->sch.hint[h];

		for (int s = 0; !hn->near && s < 2; s++) {
			if (hn->part[s] == e->part && hn->pin[s] == e->pin &&
			    hint_pin(dr, gr, hn, 1 - s) >= 0) {
				return 1;
			}
		}
	}
	return 0;
}

// Lays the wire of group g from a pin to the flag j of the pins gp that
// stands out in line from it, a supply on a pin across, and on under the
// flag's name, if a wire the source says leaves the pin for another of
// the group and nothing is in the way but wires straight across: the
// run the name underlines, which the rest of the group joins.  Marks the two wired; returns whether it laid it.
static int lay_under(struct draw *dr, size_t g, struct group_pins *gp, size_t j)
{
	struct group *gr = &dr->groups[g];
	const struct sch_end *fe = &dr->sch.net[gr->net].end[gr->end[j]];
	int run = under_units(&dr->sch.part[fe->part]);
	struct sch_at f = gp->p[j];
	size_t h = gp->m;
	int k = 0;
	int n = 0;
	int crossed = 0;

	for (size_t i = 0; run && gp->m > 2 && i < gp->m; i++) {
		struct sch_at a = gp->p[i];
		int dx = f.x - a.x;
		int dy = f.y - a.y;
		int d = abs(dx) + abs(dy);

		if (i != j && a.dir == (f.dir + 2) % 4 && d > 0 &&
		    dx == way_dx[a.dir] * d && dy == way_dy[a.dir] * d) {
			h = i;
			k = d;
		}
	}
	if (h == gp->m || !wire_said(dr, gr, h)) {
		return 0;
	}
	n = k + run;
	for (int i = 0; i < n; i++) {
		struct sch_at a = gp->p[h];
		int x = a.x + (way_dx[a.dir] * (i + 1));
		int y = a.y + (way_dy[a.dir] * (i + 1));
		struct gstep st = {
			idx(dr, x - way_dx[a.dir], y - way_dy[a.dir]), a.dir
		};
		int cross = 0;

		// A wire across may cross it, but not at its end.
		if (!inside(dr, x, y) ||
		    !lay_free(dr, st, idx(dr, x, y), i + 1 == k, &cross) ||
		    (cross && i + 1 == n)) {
			return 0;
		}
		crossed += cross;
	}
	gr->edge =
		xrealloc(gr->edge, (gr->nedge + (size_t)n) * sizeof *gr->edge);
	for (int i = 0; i < n; i++) {
		struct sch_at a = gp->p[h];
		int e = edge(dr,
			     (struct gstep){ idx(dr, a.x + (way_dx[a.dir] * i),
						 a.y + (way_dy[a.dir] * i)),
					     a.dir });

		dr->eown[e] = (int)g;
		gr->edge[gr->nedge++] = e;
	}
	gr->cost += (STEP * n) + (CROSS * crossed);
	gp->done[h] = gp->done[j] = 1;
	return 1;
}

// Takes off the wires of group g that end at no pin and meet no other
// of its wires: of a run under a name that no wire joined past the end.
static void trim_ends(struct draw *dr, size_t g)
{
	struct group *gr = &dr->groups[g];

	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < gr->nedge; i++) {
			int e = gr->edge[i];
			int a = e / 2;
			int b = e % 2 ? a + dr->w : a + 1;
			int dead = 0;

			for (int t = 0; t < 2; t++) {
				int pt = t ? b : a;

				dead = dead || (dr->pinnet[pt] == -1 &&
						bits(ways(dr, pt, gr)) == 1);
			}
			if (dead) {
				dr->eown[e] = -1;
				gr->edge[i--] = gr->edge[--gr->nedge];
				gr->cost -= STEP;
				more = 1;
			}
		}
	}
}

static int crossings(const struct draw *dr, size_t g, long skip);

// The bus statement that wires group g, if any: of the group's net, by
// name, said in a group a part of g is of; -1 if none.
static long bus_of(const struct draw *dr, size_t g)
{
	const struct group *gr = &dr->groups[g];
	const struct sch_net *t = &dr->sch.net[gr->net];

	for (size_t b = 0; t->name && b < dr->sch.nbus; b++) {
		const struct sch_bus *bs = &dr->sch.bus[b];
		size_t len = strlen(bs->group);

		if (strcmp(bs->net, t->name) != 0) {
			continue;
		}
		for (size_t j = 0; j < gr->nend; j++) {
			const char *name =
				dr->sch.part[t->end[gr->end[j]].part].name;

			if (!strncmp(name, bs->group, len) &&
			    name[len] == '.') {
				return (long)b;
			}
		}
	}
	return -1;
}

// Names into why what stands at point x, y of the grid: the body of a
// part, a pin, or a wire of another group than g.
static void point_who(const struct draw *dr, size_t g, int x, int y, char *why)
{
	int a = idx(dr, x, y);

	(void)snprintf(why, BUS_WHY, "something");
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		double m = q->dev->shape->flag ? 0 : dr->sch.clear_body / GRID;
		double b[4];

		for (size_t p = 0; p < q->dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(q, p);

			if (at.x == x && at.y == y) {
				(void)snprintf(why, BUS_WHY, "pin %s.%s",
					       q->name,
					       q->dev->shape->pin[p].name);
				return;
			}
		}
		sch_box(q, b);
		if (dr->blocked[a] && x > b[0] - m && x < b[2] + m &&
		    y > b[1] - m && y < b[3] + m) {
			char t[NAME_LEN];

			thing_name(dr, i, t);
			(void)snprintf(why, BUS_WHY, "%.*s", BUS_WHY - 1, t);
			return;
		}
	}
	for (int d = 0; d < 4; d++) {
		int e = inside(dr, x + way_dx[d], y + way_dy[d]) ?
				edge(dr, (struct gstep){ a, d }) :
				-1;

		if (e >= 0 && dr->eown[e] >= 0 && dr->eown[e] != (int)g) {
			(void)snprintf(
				why, BUS_WHY, "a wire of %s",
				dr->sch.net[dr->groups[dr->eown[e]].net].name);
			return;
		}
	}
}

// Names into why the text that stands at point x, y (in grid units)
// of the drawing: the label of a part or the text of a flag.
static void text_who(const struct draw *dr, double x, double y, char *why)
{
	(void)snprintf(why, BUS_WHY, "the number of a pin");
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		const struct label *l = &dr->labels[i];
		struct text_at ta = { NAN, NAN, 0, 0 };
		double b[4] = { l->x, l->y, l->x + l->w, l->y + l->h };

		if (q->dev->shape->flag && !flag_box(dr, q, b, &ta)) {
			continue;
		}
		if ((q->dev->shape->flag || l->nline) && x * GRID >= b[0] &&
		    x * GRID <= b[2] && y * GRID >= b[1] && y * GRID <= b[3]) {
			char t[NAME_LEN];

			thing_name(dr,
				   q->dev->shape->flag ? i : i + dr->sch.npart,
				   t);
			(void)snprintf(why, BUS_WHY, "%.*s", BUS_WHY - 1, t);
			return;
		}
	}
}

// Names into why the first thing in the way of a line of group g from
// s to t, as lay_line finds it.
static void bus_block(const struct draw *dr, size_t g, struct sch_at s,
		      struct sch_at t, char *why)
{
	int d = s.dir;
	int len = abs(t.x - s.x) + abs(t.y - s.y);

	(void)snprintf(why, BUS_WHY, "a wire of its own");
	for (int n = 1; n <= len; n++) {
		int x = s.x + (way_dx[d] * n);
		int y = s.y + (way_dy[d] * n);
		int a = idx(dr, x, y);
		int e = edge(dr, (struct gstep){
					 idx(dr, x - way_dx[d], y - way_dy[d]),
					 d });

		if (edge_taken(dr, e, (int)g)) {
			point_who(dr, g, x, y, why);
			return;
		}
		if (dr->etext[e]) {
			text_who(dr, x - (way_dx[d] / 2.0),
				 y - (way_dy[d] / 2.0), why);
			return;
		}
		if (n < len &&
		    (dr->blocked[a] || dr->pinnet[a] != -1 ||
		     (ways(dr, a, NULL) & ~ways(dr, a, &dr->groups[g])))) {
			point_who(dr, g, x, y, why);
			return;
		}
	}
}

// Whether the supply flag f stands clear where it stands, its pin on a
// line of net k at y from it to x: nothing on the line but pins of
// the net, no text across it, and nothing in the flag's body or text.
static int bus_flag_clear(const struct draw *dr, size_t f, int k, int x, int y)
{
	const struct sch_part *q = &dr->sch.part[f];
	struct sch_at at = sch_pin_at(q, 0);
	struct text_at ta = { NAN, NAN, 0, 0 };
	int d = x > at.x ? SCH_R : SCH_L;
	double b[4];
	double tb[4];

	for (int u = at.x; u != x + way_dx[d]; u += way_dx[d]) {
		int a = 0;

		if (!inside(dr, u, y) ||
		    (u != x && !inside(dr, u + way_dx[d], y))) {
			return 0;
		}
		a = idx(dr, u, y);
		if (dr->blocked[a] ||
		    (dr->pinnet[a] != -1 && dr->pinnet[a] != k) ||
		    (u != x && dr->etext[edge(dr, (struct gstep){ a, d })])) {
			return 0;
		}
	}
	sch_box(q, b);
	if (flag_box(dr, q, tb, &ta)) {
		b[0] = fmin(b[0], tb[0] / GRID);
		b[1] = fmin(b[1], tb[1] / GRID);
		b[2] = fmax(b[2], tb[2] / GRID);
		b[3] = fmax(b[3], tb[3] / GRID);
		for (size_t i = 0; i < dr->sch.npart; i++) {
			const struct label *l = &dr->labels[i];

			if (i != f && l->nline && l->x < tb[2] &&
			    l->x + l->w > tb[0] && l->y < tb[3] &&
			    l->y + l->h > tb[1]) {
				return 0;
			}
		}
	}
	for (int v = lo(b[1]) - 1; v <= hi(b[3]) + 1; v++) {
		for (int u = lo(b[0]) - 1; u <= hi(b[2]) + 1; u++) {
			if (u > b[0] && u < b[2] && v > b[1] && v < b[3] &&
			    inside(dr, u, v) &&
			    (dr->blocked[idx(dr, u, v)] ||
			     dr->pinnet[idx(dr, u, v)] != -1)) {
				return 0;
			}
		}
	}
	return 1;
}

// The supply flag of the net named t nearest pin p: the one a supply
// statement put on it; -1 for none.
static long flag_on(const struct draw *dr, struct sch_at p, const char *t)
{
	long best = -1;
	int far = INT_MAX;

	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		struct sch_at at = { 0, 0, 0 };
		int d = 0;

		if (!q->dev->shape->flag || !q->text ||
		    strcmp(q->dev->shape->flag, "supply") != 0 ||
		    strcmp(q->text, t) != 0) {
			continue;
		}
		at = sch_pin_at(q, 0);
		d = abs(at.x - p.x) + abs(at.y - p.y);
		if (d < far) {
			far = d;
			best = (long)i;
		}
	}
	return best;
}

// Stands the supply flag of the net of each bus statement in its group,
// if it has one, at the end of the bus the statement says, else at the
// one nearest the edge of the drawing,
// a unit out from the pin there, on the first line out from the pins
// where it and the line stand clear (bus_flag_clear); that line into
// dr->bus_row.  Returns whether it stood one.
static int bus_flags(struct draw *dr)
{
	int moved = 0;
	int ext[4];

	parts_extent(dr, ext);
	dr->bus_row = sch_alloc((dr->sch.nbus + 1) * sizeof *dr->bus_row);
	dr->bus_why = sch_alloc((dr->sch.nbus + 1) * sizeof *dr->bus_why);
	for (size_t b = 0; b < dr->sch.nbus; b++) {
		const struct sch_bus *bs = &dr->sch.bus[b];
		size_t len = strlen(bs->group);
		int up = bs->way == SCH_U;
		int low = INT_MAX;
		int high = INT_MIN;
		int y0 = up ? INT_MIN : INT_MAX;
		long f = -1;
		long k = -1;

		dr->bus_row[b] = INT_MIN;
		for (size_t n = 0; k < 0 && n < dr->sch.nnet; n++) {
			k = dr->sch.net[n].name && !strcmp(dr->sch.net[n].name,
							   bs->net) ?
				    (long)n :
				    -1;
		}
		for (size_t j = 0; k >= 0 && j < dr->sch.net[k].nend; j++) {
			const struct sch_end *e = &dr->sch.net[k].end[j];
			const struct sch_part *q = &dr->sch.part[e->part];
			struct sch_at p = sch_pin_at(q, e->pin);
			int x = p.x + (p.dir % 2 ? 0 : way_dx[p.dir]);

			if (q->dev->shape->flag ||
			    strncmp(q->name, bs->group, len) != 0 ||
			    q->name[len] != '.') {
				continue;
			}
			if (f < 0 && e->flag &&
			    !strcmp(e->flag->flag, "supply")) {
				f = flag_on(dr, p, bs->net);
			}
			low = x < low ? x : low;
			high = x > high ? x : high;
			y0 = up ? (p.y > y0 ? p.y : y0) : (p.y < y0 ? p.y : y0);
		}
		if (f < 0 || low == INT_MAX) {
			continue;
		}
		struct sch_part *q = &dr->sch.part[f];
		struct sch_part was = *q;
		int left = bs->end >= 0 ? bs->end == SCH_L :
					  low - ext[0] <= ext[2] - high;
		int xf = left ? low - 1 : high + 1;

		// A supply that draws a bar stands turned to the line, so the
		// bar stands across it, not along it.
		q->rot = ((q->dev->shape->ndraw ? (left ? SCH_R : SCH_L) :
						  (bs->way + 2) % 4) -
			  q->dev->shape->pin[0].dir + 4) %
			 4;
		for (int r = 1; r <= BUS_FAR; r++) {
			int y = up ? y0 + r : y0 - r;
			struct sch_at at = { 0, 0, 0 };

			if (!dr->seek_near && b < dr->nbus_kept) {
				// The line the drawing aside found.
				y = dr->bus_kept[b];
				r = y == INT_MIN ? BUS_FAR : r;
			}
			if (y == INT_MIN) {
				break;
			}

			q->x = q->y = 0;
			at = sch_pin_at(q, 0);
			q->x = xf - at.x;
			q->y = y - at.y;
			if ((!dr->seek_near && b < dr->nbus_kept) ||
			    bus_flag_clear(dr, (size_t)f, (int)k,
					   left ? high : low, y)) {
				dr->bus_row[b] = y;
				break;
			}
		}
		if (dr->bus_row[b] == INT_MIN) {
			*q = was;
			(void)snprintf(dr->bus_why[b], BUS_WHY, "flag");
			continue;
		}
		moved = 1;
	}
	if (dr->seek_near) {
		free(dr->bus_kept);
		dr->bus_kept =
			sch_alloc((dr->sch.nbus + 1) * sizeof *dr->bus_kept);
		dr->nbus_kept = dr->sch.nbus;
		for (size_t b = 0; b < dr->sch.nbus; b++) {
			dr->bus_kept[b] = dr->bus_row[b];
		}
	}
	return moved;
}

// Joins each pin of group g to its bus on line y, the nearest first, one
// that points to it straight there if it can;
// returns 0 if one finds no way, and names it into why.
static int bus_drops(struct draw *dr, size_t g, struct group_pins *gp, int y,
		     char *why)
{
	const struct sch_net *t = &dr->sch.net[dr->groups[g].net];

	for (size_t j = 0; j < gp->m; j++) {
		gp->done[j] = 0;
	}
	for (;;) {
		size_t best = gp->m;
		struct leg lg = {
			(int)g, to_tree, to_tree, NULL, 0, 0, 0, NULL
		};

		for (size_t j = 0; j < gp->m; j++) {
			if (!gp->done[j] &&
			    (best == gp->m ||
			     abs(gp->p[j].y - y) < abs(gp->p[best].y - y))) {
				best = j;
			}
		}
		if (best == gp->m) {
			return 1;
		}
		gp->done[best] = 1;
		if (ways(dr, idx(dr, gp->p[best].x, gp->p[best].y),
			 &dr->groups[g])) {
			continue;
		}
		lg.s = gp->p[best];
		if (gp->p[best].dir % 2 &&
		    (gp->p[best].dir == SCH_U) == (y > gp->p[best].y) &&
		    lay_line(dr, g, gp->p[best],
			     (struct sch_at){ gp->p[best].x, y, SCH_R })) {
			// Straight to it.
			continue;
		}
		if (!route(dr, &lg)) {
			const struct sch_end *e =
				&t->end[dr->groups[g].end[best]];
			const struct sch_part *q = &dr->sch.part[e->part];

			(void)snprintf(why, BUS_WHY, "pin %s.%s", q->name,
				       q->dev->shape->pin[e->pin].name);
			return 0;
		}
	}
}

// Wires group g by its bus statement, if it has one (bus_of): one
// straight line across, on the side the statement says, past every pin
// of the group (and a unit out from one pointing across), at the first
// line out from them where it lies clear, within BUS_FAR units; then
// each pin joined to it, the nearest first.  Returns whether it wired
// the group so; if not, it lays nothing.
static int route_bus(struct draw *dr, size_t g, struct group_pins *gp)
{
	long b = bus_of(dr, g);
	int up = 0;
	int low = INT_MAX;
	int high = INT_MIN;
	int y0 = 0;

	if (b < 0 || gp->m < 2) {
		return 0;
	}
	up = dr->sch.bus[b].way == SCH_U;
	y0 = up ? INT_MIN : INT_MAX;
	for (size_t j = 0; j < gp->m; j++) {
		struct sch_at p = gp->p[j];
		int x = p.x + (p.dir % 2 || p.y == dr->bus_row[b] ?
				       0 :
				       way_dx[p.dir]);

		low = x < low ? x : low;
		high = x > high ? x : high;
		if (p.y != dr->bus_row[b]) {
			y0 = up ? (p.y > y0 ? p.y : y0) : (p.y < y0 ? p.y : y0);
		}
	}
	if (high <= low) {
		return 0;
	}
	for (int k = 1; k <= BUS_FAR; k++) {
		int y = up ? y0 + k : y0 - k;
		struct sch_at s = { low, y, SCH_R };
		struct sch_at t = { high, y, SCH_R };
		char why[BUS_WHY];

		if (dr->bus_row[b] != INT_MIN) {
			// Its flag stands at the end of its line.
			if (k > 1) {
				break;
			}
			y = s.y = t.y = dr->bus_row[b];
		}
		if (!lay_line(dr, g, s, t)) {
			if (k == 1) {
				bus_block(dr, g, s, t, why);
				(void)snprintf(dr->bus_why[b], BUS_WHY,
					       "%.*s stands on its line",
					       BUS_WHY - 40, why);
			}
			continue;
		}
		if (bus_drops(dr, g, gp, y, why)) {
			trim_ends(dr, g);
			dr->bus_why[b][0] =
				strcmp(dr->bus_why[b], "flag") ? 0 : 'f';
			return 1;
		}
		if (k == 1 || dr->bus_row[b] != INT_MIN) {
			(void)snprintf(dr->bus_why[b], BUS_WHY,
				       "%.*s finds no way up to it",
				       BUS_WHY - 40, why);
		}
		rip(dr, g);
	}
	// The tree starts afresh: no pin of it is wired.
	for (size_t j = 0; j < gp->m; j++) {
		gp->done[j] = 0;
	}
	return 0;
}

// Warns of each bus statement of the page not wired as one straight
// line, saying why, and of a supply flag of its net that found no room
// at its end.
static void warn_buses(const struct draw *dr)
{
	for (size_t b = 0; b < dr->sch.nbus; b++) {
		const struct sch_bus *bs = &dr->sch.bus[b];

		if (!strcmp(dr->bus_why[b], "flag")) {
			(void)fprintf(stderr,
				      "%s:%d: warning: bus %s: its supply "
				      "flag stays on its pin, with no room "
				      "at the end of the bus\n",
				      dr->sch.file, bs->line, bs->net);
		} else if (dr->bus_why[b][0]) {
			(void)fprintf(stderr,
				      "%s:%d: warning: bus %s is wired as a "
				      "tree, not one straight line: %s\n",
				      dr->sch.file, bs->line, bs->net,
				      dr->bus_why[b]);
		}
	}
}

// Faults each bus statement no group of the page wires (bus_of): one
// that names no net joined to its group's parts.
static void check_buses(struct draw *dr)
{
	for (size_t b = 0; b < dr->sch.nbus; b++) {
		int used = 0;

		for (size_t g = 0; !used && g < dr->ngroups; g++) {
			used = bus_of(dr, g) == (long)b;
		}
		if (!used) {
			draw_fault(NAN, NAN,
				   "%s:%d: bus %s: no pins of a net %s are "
				   "joined to the parts of group %s",
				   dr->sch.file, dr->sch.bus[b].line,
				   dr->sch.bus[b].net, dr->sch.bus[b].net,
				   dr->sch.bus[b].group);
			dr->failed = 1;
		}
	}
}

// Routes group g as a tree.  Returns 0 if a pin finds no way.
static int route_group(struct draw *dr, size_t g)
{
	struct group *gr = &dr->groups[g];
	const struct sch_net *t = &dr->sch.net[gr->net];
	struct group_pins gp = { gr->nend, NULL, NULL };
	int wired = 0;
	int under = 0;
	int ok = 1;

	gp.p = sch_alloc(gp.m * sizeof *gp.p);
	gp.done = sch_alloc(gp.m * sizeof *gp.done);
	for (size_t j = 0; j < gp.m; j++) {
		gp.p[j] = end_at(dr, &t->end[gr->end[j]]);
	}
	for (size_t j = 0; bus_of(dr, g) < 0 && j < gp.m; j++) {
		under = lay_under(dr, g, &gp, j) || under;
	}
	wired = under;
	if (!under && route_bus(dr, g, &gp)) {
		goto routed;
	}
	ok = route_hints(dr, g, &gp, &wired);
	if (ok && !wired) {
		route_spine(dr, g, &gp, &wired);
	}
	if (ok) {
		route_lines(dr, g, &gp);
		ok = route_rest(dr, g, &gp, wired);
	}
	if (ok && under) {
		trim_ends(dr, g);
	}
routed:
	gr->crossed = crossings(dr, g, -1);
	free(gp.p);
	free(gp.done);
	return ok;
}

// The groups to wire: the pins of one group number of a net.
static void make_groups(struct draw *dr)
{
	size_t n = 0;

	// At most one group for each pin of each net.
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		n += dr->sch.net[k].nend;
	}
	dr->groups = sch_alloc((n + 1) * sizeof *dr->groups);
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		const struct sch_net *t = &dr->sch.net[k];

		for (size_t j = 0; j < t->nend; j++) {
			int seen = 0;
			struct group *gr = &dr->groups[dr->ngroups];

			for (size_t i = 0; i < j; i++) {
				seen = seen ||
				       t->end[i].group == t->end[j].group;
			}
			if (seen) {
				continue;
			}
			gr->net = k;
			for (size_t i = j; i < t->nend; i++) {
				gr->nend += t->end[i].group == t->end[j].group;
			}
			if (gr->nend < 2) {
				gr->nend = 0;
				continue;
			}
			gr->end = sch_alloc(gr->nend * sizeof *gr->end);
			gr->nend = 0;
			for (size_t i = j; i < t->nend; i++) {
				if (t->end[i].group == t->end[j].group) {
					gr->end[gr->nend++] = i;
				}
			}
			dr->ngroups++;
		}
	}
}

// The size of a group, to order them: its pins and its extent.
static int group_size(struct draw *dr, size_t g)
{
	int x0 = INT_MAX;
	int y0 = INT_MAX;
	int x1 = INT_MIN;
	int y1 = INT_MIN;

	if (!dr->groups[g].nend) {
		return 0;
	}
	for (size_t j = 0; j < dr->groups[g].nend; j++) {
		struct sch_at at =
			end_at(dr, &dr->sch.net[dr->groups[g].net]
					    .end[dr->groups[g].end[j]]);
		int x = at.x;
		int y = at.y;

		x0 = x < x0 ? x : x0;
		y0 = y < y0 ? y : y0;
		x1 = x > x1 ? x : x1;
		y1 = y > y1 ? y : y1;
	}
	return (x1 - x0) + (y1 - y0) + (4 * (int)dr->groups[g].nend);
}

// Sorts the groups of order, the smallest first.
static void sort_groups(struct draw *dr, size_t *order)
{
	for (size_t g = 0; g < dr->ngroups; g++) {
		order[g] = g;
	}
	for (size_t i = 1; i < dr->ngroups; i++) {
		for (size_t j = i;
		     j > 0 &&
		     group_size(dr, order[j]) < group_size(dr, order[j - 1]);
		     j--) {
			size_t t = order[j];

			order[j] = order[j - 1];
			order[j - 1] = t;
		}
	}
}

// Warns of each wire said with a side whose pin points away from it
// (side_away): the wire leaves that pin on the other side, and keeps the
// side for the rest of its way as it can.
static void warn_sides(const struct draw *dr)
{
	static const char *const way[4] = { "right", "up", "left", "down" };

	for (size_t h = 0; h < dr->sch.nhint; h++) {
		const struct sch_hint *hn = &dr->sch.hint[h];
		int i = side_away(dr, hn);
		const struct sch_part *q = NULL;

		if (!hn->line || i < 0) {
			continue;
		}
		q = &dr->sch.part[hn->part[i]];
		sch_warn("%s:%d: warning: pin %s.%s points %s, so its wire "
			 "leaves it %s, not %s; the rest keeps %s as it can",
			 dr->sch.file, hn->line, q->name,
			 q->dev->shape->pin[hn->pin[i]].name,
			 way[(hn->side + 2) % 4], way[(hn->side + 2) % 4],
			 way[hn->side], way[hn->side]);
	}
}

// Routes the groups in order, the one that fails put first and all
// again, TRIES times at the most; returns whether all found a way.
static int route_tries(struct draw *dr, size_t *order)
{
	int ok = 0;

	for (int tries = 0; tries < TRIES && !ok; tries++) {
		ok = 1;
		for (size_t g = 0; g < dr->ngroups; g++) {
			rip(dr, g);
		}
		for (size_t o = 0; o < dr->ngroups; o++) {
			if (!route_group(dr, order[o])) {
				size_t bad = order[o];

				memmove(order + 1, order, o * sizeof *order);
				order[0] = bad;
				ok = 0;
				break;
			}
		}
	}
	return ok;
}

// The wires of a group taken off the grid, to be laid again.
struct laid {
	int *edge, cost, crossed;
	size_t nedge;
};

// Takes the wires of group g off the grid and out of the group.
static struct laid lift(struct draw *dr, size_t g)
{
	struct group *gr = &dr->groups[g];
	struct laid l = { gr->edge, gr->cost, gr->crossed, gr->nedge };

	for (size_t i = 0; i < l.nedge; i++) {
		dr->eown[l.edge[i]] = -1;
	}
	gr->edge = NULL;
	gr->nedge = 0;
	gr->cost = 0;
	gr->crossed = 0;
	return l;
}

// Lays the wires l of group g, in place of those it has.
static void lay_back(struct draw *dr, size_t g, struct laid l)
{
	struct group *gr = &dr->groups[g];

	free(lift(dr, g).edge);
	gr->edge = l.edge;
	gr->nedge = l.nedge;
	gr->cost = l.cost;
	gr->crossed = l.crossed;
	for (size_t i = 0; i < l.nedge; i++) {
		dr->eown[l.edge[i]] = (int)g;
	}
}

// Sets the points of the grid in the body of part i, as block_body
// blocks them, to v.
static void set_body(struct draw *dr, size_t i, unsigned char v)
{
	double b[4];
	double m = dr->sch.part[i].dev->shape->flag ? 0 :
						      dr->sch.clear_body / GRID;

	sch_box(&dr->sch.part[i], b);
	for (int y = hi(b[1] - m); y <= lo(b[3] + m); y++) {
		for (int x = hi(b[0] - m); x <= lo(b[2] + m); x++) {
			if (inside(dr, x, y) && x > b[0] - m && x < b[2] + m &&
			    y > b[1] - m && y < b[3] + m &&
			    dr->pinnet[idx(dr, x, y)] == -1) {
				dr->blocked[idx(dr, x, y)] = v;
			}
		}
	}
}

static void text_edges_but(struct draw *dr, long skip, long skip2);

// Whether group g, which found no way, finds one with the bodies of
// parts i and j (-1 for none) off the grid, and the texts of them the
// router knows; it lays nothing.
static int way_but_parts(struct draw *dr, size_t g, size_t i, long j)
{
	size_t n = (size_t)dr->w * (size_t)dr->h;
	unsigned char *was = sch_alloc(n);
	unsigned char *text = dr->etext;
	int ok = 0;

	memcpy(was, dr->blocked, n);
	set_body(dr, i, 0);
	if (j >= 0) {
		set_body(dr, (size_t)j, 0);
	}
	dr->etext = NULL;
	text_edges_but(dr, (long)i, j);
	ok = route_group(dr, g);
	rip(dr, g);
	free(dr->etext);
	dr->etext = text;
	memcpy(dr->blocked, was, n);
	free(was);
	return ok;
}

// Whether group g, which found no way, finds one with the wires of
// group h lifted; h's wires go back, and g lays nothing.
static int way_but_wires(struct draw *dr, size_t g, size_t h)
{
	struct laid l = lift(dr, h);
	int ok = route_group(dr, g);

	rip(dr, g);
	lay_back(dr, h, l);
	return ok;
}

// The distance in grid units from the pins of group g to the box of
// part i.
static int group_dist(struct draw *dr, size_t g, size_t i)
{
	const struct group *gr = &dr->groups[g];
	double b[4];
	int best = INT_MAX;

	sch_box(&dr->sch.part[i], b);
	for (size_t j = 0; j < gr->nend; j++) {
		struct sch_at a =
			end_at(dr, &dr->sch.net[gr->net].end[gr->end[j]]);
		double dx = fmax(fmax(b[0] - a.x, a.x - b[2]), 0);
		double dy = fmax(fmax(b[1] - a.y, a.y - b[3]), 0);
		int d = (int)ceil(dx + dy);

		best = d < best ? d : best;
	}
	return best;
}

// The name of part i for a fault: NAME (REF) (line N), or the KIND
// NAME (line N) of a flag or a drawing, into s.
static void blocker_name(const struct draw *dr, size_t i, char *s, size_t n)
{
	const struct sch_part *q = &dr->sch.part[i];

	if (q->dev->shape->flag || !q->ref) {
		(void)snprintf(s, n, "the %s %s (line %d)",
			       q->dev->shape->flag ? q->dev->shape->flag :
						     q->dev->shape->name,
			       q->name, q->line);
	} else {
		(void)snprintf(s, n, "%s (%s) (line %d)", q->name, q->ref,
			       q->line);
	}
}

// The nearest parts tried two at once for what is in a way.
enum { NEAR_TWO = 8 };

// Tells that group g finds no way: its pins, and what is in its way,
// as far as one thing is: the nearest part whose body, taken off, lets
// it through, else the wires of a net laid before it that do, else
// nothing named.
static void tell_noway(struct draw *dr, size_t g)
{
	const struct group *gr = &dr->groups[g];
	const struct sch_net *t = &dr->sch.net[gr->net];
	char pins[FAULT_LEN / 2] = "";
	char why[FAULT_LEN / 2] = "";
	size_t len = 0;
	long by = -1;
	int near = INT_MAX;

	for (size_t j = 0; j < gr->nend; j++) {
		const struct sch_end *e = &t->end[gr->end[j]];
		const struct sch_part *q = &dr->sch.part[e->part];
		int w = 0;

		if (q->dev->shape->flag) {
			w = snprintf(pins + len, sizeof pins - len,
				     "%s the %s %s", len ? "," : "",
				     q->dev->shape->flag, q->name);
		} else {
			w = snprintf(pins + len, sizeof pins - len,
				     "%s %s.%s (%s.%s)", len ? "," : "",
				     q->name, q->dev->shape->pin[e->pin].name,
				     q->ref ? q->ref : "",
				     sch_pnum(q->dev, e->pin));
		}
		if (w < 0 || (size_t)w >= sizeof pins - len) {
			break;
		}
		len += (size_t)w;
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		int d = group_dist(dr, g, i);

		if (d < near && way_but_parts(dr, g, i, -1)) {
			near = d;
			by = (long)i;
		}
	}
	if (by >= 0) {
		char nm[NAME_LEN];

		blocker_name(dr, (size_t)by, nm, sizeof nm);
		(void)snprintf(why, sizeof why,
			       "; %s stands in its way: place it clear of "
			       "them",
			       nm);
	} else {
		// Two at once, of the nearest few.
		size_t nn = 0;
		size_t ord[NEAR_TWO];

		for (size_t i = 0; i < dr->sch.npart; i++) {
			size_t k = nn < NEAR_TWO ? nn++ : NEAR_TWO;

			if (k == NEAR_TWO &&
			    group_dist(dr, g, i) >=
				    group_dist(dr, g, ord[NEAR_TWO - 1])) {
				continue;
			}
			k -= k == NEAR_TWO;
			for (; k > 0 && group_dist(dr, g, ord[k - 1]) >
						group_dist(dr, g, i);
			     k--) {
				ord[k] = ord[k - 1];
			}
			ord[k] = i;
		}
		for (size_t a = 0; by < 0 && a < nn; a++) {
			for (size_t b = a + 1; by < 0 && b < nn; b++) {
				if (way_but_parts(dr, g, ord[a],
						  (long)ord[b])) {
					char na[NAME_LEN];
					char nb[NAME_LEN];

					blocker_name(dr, ord[a], na, sizeof na);
					blocker_name(dr, ord[b], nb, sizeof nb);
					(void)snprintf(why, sizeof why,
						       "; %s and %s stand in "
						       "its way: place one "
						       "clear of them",
						       na, nb);
					by = (long)ord[a];
				}
			}
		}
	}
	for (size_t h = 0; by < 0 && h < dr->ngroups; h++) {
		if (h != g && dr->groups[h].nedge && way_but_wires(dr, g, h)) {
			(void)snprintf(why, sizeof why,
				       "; the wires of net %s (line %d) are "
				       "in its way",
				       dr->sch.net[dr->groups[h].net].name,
				       dr->sch.net[dr->groups[h].net].line);
			break;
		}
	}
	draw_fault(NAN, NAN, "%s:%d: no way for net %s to join%s%s",
		   dr->sch.file, t->line, t->name, pins, why);
}

// Routes the groups in order, those with no way left without wires,
// and told.
static void route_what_goes(struct draw *dr, const size_t *order)
{
	free(dr->noway);
	dr->noway = sch_alloc(dr->sch.nnet + 1);
	for (size_t g = 0; g < dr->ngroups; g++) {
		rip(dr, g);
	}
	for (size_t o = 0; o < dr->ngroups; o++) {
		if (!route_group(dr, order[o])) {
			rip(dr, order[o]);
			tell_noway(dr, order[o]);
			dr->noway[dr->groups[order[o]].net] = 1;
			dr->failed = 1;
		}
	}
}

// The cost of the wires of group g as they lie now, among the wires of
// the rest: as laid, with each crossing of a group laid after it.
static int cost_now(const struct draw *dr, size_t g)
{
	const struct group *gr = &dr->groups[g];

	return gr->cost + (CROSS * (crossings(dr, g, -1) - gr->crossed));
}

// Rips up group g and routes it again among the rest; the old path
// comes back if the new one is no better, each costed among the rest.
static void reroute(struct draw *dr, size_t g)
{
	int was = cost_now(dr, g);
	struct laid old = lift(dr, g);

	if (!route_group(dr, g) || dr->groups[g].cost > was) {
		lay_back(dr, g, old);
	} else {
		free(old.edge);
	}
}

// Whether a wire of one group crosses one of another at point a, and
// if so the two, the lower first, into gh.
static int crossing_at(const struct draw *dr, int a, size_t gh[2])
{
	int o[4];

	for (int d = 0; d < 4; d++) {
		int e = edge(dr, (struct gstep){ a, d });

		o[d] = e >= 0 ? dr->eown[e] : -1;
	}
	if (o[SCH_R] < 0 || o[SCH_R] != o[SCH_L] || o[SCH_U] < 0 ||
	    o[SCH_U] != o[SCH_D] || o[SCH_R] == o[SCH_U]) {
		return 0;
	}
	gh[0] = (size_t)(o[SCH_R] < o[SCH_U] ? o[SCH_R] : o[SCH_U]);
	gh[1] = (size_t)(o[SCH_R] < o[SCH_U] ? o[SCH_U] : o[SCH_R]);
	return 1;
}

// How many times the wires of group g cross those of other groups but
// skip (-1 none), as a crossing costs: not on the lead of a part hung
// near its pin.
static int crossings(const struct draw *dr, size_t g, long skip)
{
	const struct group *gr = &dr->groups[g];
	int n = 0;

	for (size_t i = 0; i < gr->nedge; i++) {
		int a = gr->edge[i] / 2;
		size_t gh[2] = { 0, 0 };

		// Each crossing once: at the edge of g that starts there.
		if (crossing_at(dr, a, gh) && !dr->lead[a] &&
		    (gh[0] == g || gh[1] == g) &&
		    (long)(gh[0] == g ? gh[1] : gh[0]) != skip) {
			n++;
		}
	}
	return n;
}

// Rips up groups g and h, whose wires cross, and routes them again,
// each first in turn: the one first takes its way as if alone, and the
// other goes round it, so of two leads from neighbouring pins that
// turn the same way the inner turns first.  The cheapest of the old
// paths and the new are kept.
static void reroute_pair(struct draw *dr, size_t g, size_t h)
{
	// Each costs its crossings of the other: count them once.
	int best = cost_now(dr, g) + cost_now(dr, h) +
		   (CROSS * crossings(dr, g, (long)h)) -
		   (CROSS * crossings(dr, g, -1));
	struct laid kg = lift(dr, g);
	struct laid kh = lift(dr, h);

	for (int turn = 0; turn < 2; turn++) {
		size_t a = turn ? g : h;
		size_t b = turn ? h : g;
		int ok = route_group(dr, a) && route_group(dr, b);

		if (ok && dr->groups[g].cost + dr->groups[h].cost < best) {
			best = dr->groups[g].cost + dr->groups[h].cost;
			free(kg.edge);
			free(kh.edge);
			kg = lift(dr, g);
			kh = lift(dr, h);
		} else {
			free(lift(dr, g).edge);
			free(lift(dr, h).edge);
		}
	}
	lay_back(dr, g, kg);
	lay_back(dr, h, kh);
}

// Routes again each two groups whose wires cross, once.
static void reroute_crossings(struct draw *dr)
{
	size_t *tried = NULL;
	size_t n = 0;

	for (int a = 0; a < dr->w * dr->h; a++) {
		size_t gh[2] = { 0, 0 };
		size_t i = 0;

		if (!crossing_at(dr, a, gh)) {
			continue;
		}
		while (i < n &&
		       (tried[2 * i] != gh[0] || tried[(2 * i) + 1] != gh[1])) {
			i++;
		}
		if (i < n) {
			continue;
		}
		tried = xrealloc(tried, 2 * (n + 1) * sizeof *tried);
		tried[2 * n] = gh[0];
		tried[(2 * n) + 1] = gh[1];
		n++;
		reroute_pair(dr, gh[0], gh[1]);
	}
	free(tried);
}

// The way from point a of the grid to the point b next to it.
static int way_to(const struct draw *dr, int a, int b)
{
	int d = 0;

	while (d < 3 && a + way_dx[d] + (way_dy[d] * dr->w) != b) {
		d++;
	}
	return d;
}

// Whether point a is a node of the wires of group gr: a pin, an end or
// a junction.
static int is_node(const struct draw *dr, int a, const struct group *gr)
{
	return bits(ways(dr, a, gr)) != 2 || dr->pinnet[a] != -1;
}

// Whether point a is a pin or a junction of the wires of group gr.
static int pin_or_junction(const struct draw *dr, int a, const struct group *gr)
{
	return dr->pinnet[a] != -1 || bits(ways(dr, a, gr)) > 2;
}

// Room for straightening a group: the points of a piece of its wire
// (pt), and the points of its tree joined to the far end of the piece
// (side), with a stack to find them.
struct straight {
	int *pt;
	int *stack;
	unsigned char *side;
};

// Marks in st->side the points joined to point f by wires of group gr;
// returns their number, the points left in st->stack.
static int straight_side(const struct draw *dr, const struct group *gr, int f,
			 struct straight *st)
{
	int n = 1;

	st->stack[0] = f;
	st->side[f] = 1;
	for (int i = 0; i < n; i++) {
		int a = st->stack[i];
		unsigned m = ways(dr, a, gr);

		for (int d = 0; d < 4; d++) {
			int b = a + way_dx[d] + (way_dy[d] * dr->w);

			if ((m & way_bit(d)) && !st->side[b]) {
				st->side[b] = 1;
				st->stack[n++] = b;
			}
		}
	}
	return n;
}

// The steps of a straight wire of group gr from point a the way d, at
// most len, to where it joins the tree on the far side (st->side) of
// the piece taken off, as a T with no junction next to it (on a wire,
// or at a pin as pin_tee has it), or to that piece's far end f, coming
// in the way the piece came in (last); 0 if it meets anything else
// first, runs through a body, a pin or the room of a text, or would end
// on the line of a wire of another net (collinear_near).
static int straight_run(const struct draw *dr, const struct group *gr, int a,
			int d, int len, int f, int last,
			const struct straight *st)
{
	size_t g = (size_t)(gr - dr->groups);
	int p = a;

	for (int k = 1; k <= len; k++) {
		int x = (p % dr->w) + dr->x0 + way_dx[d];
		int y = (p / dr->w) + dr->y0 + way_dy[d];
		int e = edge(dr, (struct gstep){ p, d });
		unsigned mine = 0;

		if (!inside(dr, x, y) ||
		    edge_taken(dr, e, (int)(gr - dr->groups)) || dr->etext[e]) {
			return 0;
		}
		p = idx(dr, x, y);
		if (p == f) {
			return last == d ? k : 0;
		}
		mine = ways(dr, p, gr);
		if (k == 1 && dr->pinnet[a] == -1 &&
		    collinear_near(dr, g, a, (d + 2) % 4)) {
			return 0;
		}
		if (dr->pinnet[p] != -1 && st->side[p]) {
			return pin_tee(dr, gr, p, d) ? k : 0;
		}
		if (dr->blocked[p] || dr->pinnet[p] != -1 ||
		    (ways(dr, p, NULL) & ~mine)) {
			return 0;
		}
		if (mine) {
			int t = st->side[p] && bits(mine) <= 2 &&
				!next_to_dot(dr, (struct gpt){ x, y }) &&
				!collinear_near(dr, g, p, d);

			return t ? k : 0;
		}
	}
	return 0;
}

// Sets the edges of the piece of wire st->pt of n points to the owner o.
static void own_piece(struct draw *dr, const struct straight *st, int n, int o)
{
	for (int i = 1; i < n; i++) {
		int w = way_to(dr, st->pt[i - 1], st->pt[i]);

		dr->eown[edge(dr, (struct gstep){ st->pt[i - 1], w })] = o;
	}
}

// Lays the piece of the wire of group g from the node a the way d0 to
// the next node straight, if it bends between two pins or junctions
// and a straight wire from a, no longer, would join the tree where the
// piece does or beyond it (straight_run): from a pin the way the piece
// leaves it, from a junction any way no other of its wires takes.
// Returns whether it did.
static int straighten_at(struct draw *dr, size_t g, int a, int d0,
			 struct straight *st)
{
	struct group *gr = &dr->groups[g];
	int n = 1;
	int bend = 0;
	int k = 0;
	int d = 0;
	int ns = 0;

	st->pt[0] = a;
	for (int b = a, dd = d0;;) {
		unsigned bm = 0;
		int nd = 0;

		b += way_dx[dd] + (way_dy[dd] * dr->w);
		st->pt[n++] = b;
		if (b == a) {
			return 0;
		}
		if (is_node(dr, b, gr)) {
			break;
		}
		bm = ways(dr, b, gr);
		while (!(bm & way_bit(nd)) || nd == (dd + 2) % 4) {
			nd++;
		}
		bend = bend || nd != dd;
		dd = nd;
	}
	if (!bend || !pin_or_junction(dr, a, gr) ||
	    !pin_or_junction(dr, st->pt[n - 1], gr)) {
		return 0;
	}
	own_piece(dr, st, n, -1);
	ns = straight_side(dr, gr, st->pt[n - 1], st);
	for (; d < 4 && !k; d++) {
		if (dr->pinnet[a] != -1 ? d == d0 :
					  !(ways(dr, a, gr) & way_bit(d))) {
			k = straight_run(
				dr, gr, a, d, n - 1, st->pt[n - 1],
				way_to(dr, st->pt[n - 2], st->pt[n - 1]), st);
		}
	}
	for (int i = 0; i < ns; i++) {
		st->side[st->stack[i]] = 0;
	}
	if (!k) {
		own_piece(dr, st, n, (int)g);
		return 0;
	}
	d--;
	for (int i = 0; i < k; i++) {
		dr->eown[edge(dr, (struct gstep){ a, d })] = (int)g;
		a += way_dx[d] + (way_dy[d] * dr->w);
	}
	ns = 0;
	for (size_t i = 0; i < gr->nedge; i++) {
		ns += dr->eown[gr->edge[i]] == (int)g;
	}
	gr->edge =
		xrealloc(gr->edge, ((size_t)ns + (size_t)k) * sizeof *gr->edge);
	gr->nedge = 0;
	for (int e = 0; e < 2 * dr->w * dr->h; e++) {
		if (dr->eown[e] == (int)g) {
			gr->edge[gr->nedge++] = e;
		}
	}
	gr->cost += STEP * (k - (n - 1));
	return 1;
}

// The plain cost of a path of len steps, the edges e[0 .. len - 1] in
// order, of group g: its length, bends and crossings.
static int plain_cost(const struct draw *dr, size_t g, const int *e, int len)
{
	int c = STEP * len;
	int x = 0;

	for (int i = 0; i < len; i++) {
		int a = e[i] / 2;
		int b = a + (e[i] % 2 ? dr->w : 1);

		c += i > 0 && e[i] % 2 != e[i - 1] % 2 ? BEND : 0;
		for (int k = 0; k < 2; k++) {
			int p = k ? b : a;

			x += (ways(dr, p, NULL) &
			      ~ways(dr, p, &dr->groups[g])) != 0;
		}
	}
	// Each point crossed is an end of two of the edges.
	return c + (CROSS * (x / 2));
}

// The pin of group gr at point a, its place and way, into *at; 0 if
// none of its pins is there.
static int group_pin_at(const struct draw *dr, const struct group *gr, int a,
			struct sch_at *at)
{
	int d = group_pin_way(dr, gr, a);

	*at = (struct sch_at){ (a % dr->w) + dr->x0, (a / dr->w) + dr->y0, d };
	return d >= 0;
}

// Routes the piece of the wire of group g from the pin at node a the
// way d0 to the next node, a pin too, again, the cheapest way from
// either pin to the other alone, where that costs less than the piece
// (plain_cost): a piece a later wire or a straightened one left
// bending, as a jog beside a T at a pin.  Returns whether it did.
static int reroute_at(struct draw *dr, size_t g, int a, int d0,
		      struct straight *st)
{
	struct group *gr = &dr->groups[g];
	struct sch_at pa;
	struct sch_at pb;
	int *old = NULL;
	int n = 1;
	int bends = 0;
	int best = 0;
	int bi = -1;
	size_t n0 = gr->nedge;
	int c0 = gr->cost;

	st->pt[0] = a;
	for (int b = a, dd = d0;;) {
		unsigned bm = 0;
		int nd = 0;

		b += way_dx[dd] + (way_dy[dd] * dr->w);
		st->pt[n++] = b;
		if (b == a) {
			return 0;
		}
		if (is_node(dr, b, gr)) {
			break;
		}
		bm = ways(dr, b, gr);
		while (!(bm & way_bit(nd)) || nd == (dd + 2) % 4) {
			nd++;
		}
		bends += nd != dd;
		dd = nd;
	}
	if (bends < 2 || !group_pin_at(dr, gr, a, &pa) ||
	    !group_pin_at(dr, gr, st->pt[n - 1], &pb)) {
		return 0;
	}
	old = sch_alloc((size_t)n * sizeof *old);
	for (int i = 1; i < n; i++) {
		old[i - 1] = edge(dr, (struct gstep){ st->pt[i - 1],
						      way_to(dr, st->pt[i - 1],
							     st->pt[i]) });
	}
	best = plain_cost(dr, g, old, n - 1);
	own_piece(dr, st, n, -1);
	for (int t = 0; t < 2; t++) {
		struct leg lg = { (int)g, t ? pb : pa, t ? pa : pb, NULL,
				  0,	  0,	       1,	    NULL };

		if (route(dr, &lg)) {
			int c = plain_cost(dr, g, &gr->edge[n0],
					   (int)(gr->nedge - n0));

			if (c < best) {
				best = c;
				bi = t;
			}
		}
		for (size_t i = n0; i < gr->nedge; i++) {
			dr->eown[gr->edge[i]] = -1;
		}
		gr->nedge = n0;
		gr->cost = c0;
	}
	if (bi >= 0) {
		struct leg lg = {
			(int)g, bi ? pb : pa, bi ? pa : pb, NULL, 0, 0, 1, NULL
		};

		(void)route(dr, &lg);
		gr->cost = c0 + best - plain_cost(dr, g, old, n - 1);
		for (int i = 1; i < n; i++) {
			for (size_t k = 0; k < gr->nedge; k++) {
				if (gr->edge[k] == old[i - 1]) {
					gr->edge[k] = gr->edge[--gr->nedge];
					break;
				}
			}
		}
	} else {
		own_piece(dr, st, n, (int)g);
	}
	free(old);
	return bi >= 0;
}

// Routes again each piece of the wires of each group between two pins
// that bends twice or more, where reroute_at finds a cheaper way.
// Returns whether any changed.
static int reroute_pieces(struct draw *dr)
{
	size_t n = (size_t)dr->w * (size_t)dr->h;
	struct straight st = { NULL, NULL, NULL };
	int any = 0;

	st.pt = sch_alloc((n + 1) * sizeof *st.pt);
	for (size_t g = 0; g < dr->ngroups; g++) {
		const struct group *gr = &dr->groups[g];
		int more = 1;

		for (size_t t = 0; more && t < gr->nedge; t++) {
			more = 0;
			for (size_t i = 0; !more && i < 2 * gr->nedge; i++) {
				int e = gr->edge[i / 2];
				int a = (e / 2) +
					(i % 2 ? (e % 2 ? dr->w : 1) : 0);

				for (int d = 0; !more && d < 4; d++) {
					more = dr->pinnet[a] != -1 &&
					       (ways(dr, a, gr) & way_bit(d)) &&
					       reroute_at(dr, g, a, d, &st);
				}
			}
			any = any || more;
		}
	}
	free(st.pt);
	return any;
}

// Straightens the wires of each group: each piece from a pin or a
// junction to the next that bends, where a straight wire from one of
// its ends would join the tree in its place (straighten_at), until
// none is left.
static void straighten(struct draw *dr)
{
	size_t n = (size_t)dr->w * (size_t)dr->h;
	struct straight st = { NULL, NULL, NULL };

	st.pt = sch_alloc((n + 1) * sizeof *st.pt);
	st.stack = sch_alloc((n + 1) * sizeof *st.stack);
	st.side = sch_alloc(n);
	for (size_t g = 0; g < dr->ngroups; g++) {
		const struct group *gr = &dr->groups[g];
		size_t most = gr->nedge;
		int more = 1;

		for (size_t t = 0; more && t < most; t++) {
			more = 0;
			for (size_t i = 0; !more && i < 2 * gr->nedge; i++) {
				int e = gr->edge[i / 2];
				int a = (e / 2) +
					(i % 2 ? (e % 2 ? dr->w : 1) : 0);

				for (int d = 0; !more && d < 4; d++) {
					more = is_node(dr, a, gr) &&
					       (ways(dr, a, gr) & way_bit(d)) &&
					       straighten_at(dr, g, a, d, &st);
				}
			}
		}
	}
	free(st.pt);
	free(st.stack);
	free(st.side);
}

// Lays straight a notch of the piece of the wire of group g from the
// node a the way d0 to the next node: where it steps off its line, at
// most two units, along it at most two and back onto it (as
// look_notch_of has it, a run on the line before or after), and the
// line itself is free there: no wire, pin, body or text on it, and
// neither end a pin or taking that way already.  Returns whether it did.
static int unnotch_at(struct draw *dr, size_t g, int a, int d0,
		      struct straight *st)
{
	struct group *gr = &dr->groups[g];
	int n = 1;
	int ns = 0;
	int sd[4] = { 0, 0, 0, 0 }; // Of the runs: way, length, first point,
	int sl[4] = { 0, 0, 0, 0 };
	int sp[4] = { 0, 0, 0, 0 };

	st->pt[0] = a;
	for (int b = a, dd = d0;;) {
		unsigned bm = 0;
		int nd = 0;

		b += way_dx[dd] + (way_dy[dd] * dr->w);
		st->pt[n++] = b;
		if (b == a || is_node(dr, b, gr)) {
			break;
		}
		bm = ways(dr, b, gr);
		while (!(bm & way_bit(nd)) || nd == (dd + 2) % 4) {
			nd++;
		}
		dd = nd;
	}
	// The runs, four at a time: one on the line, then out, along, back,
	// or out, along, back, then one on the line.
	for (int i = 1; i < n; i++) {
		int w = way_to(dr, st->pt[i - 1], st->pt[i]);

		if (ns == 0 || sd[(ns - 1) % 4] != w) {
			if (ns >= 4) {
				for (int k = 0; k < 3; k++) {
					sd[k] = sd[k + 1];
					sl[k] = sl[k + 1];
					sp[k] = sp[k + 1];
				}
			}
			ns = ns >= 4 ? 4 : ns + 1;
			sd[ns - 1] = w;
			sl[ns - 1] = 0;
			sp[ns - 1] = i - 1;
		}
		sl[ns - 1]++;
		// The back run ends here: at the node, or the way turns.
		int ends = i + 1 == n ||
			   way_to(dr, st->pt[i], st->pt[i + 1]) != w;

		for (int f = 0; f < 2 && ns == 4; f++) {
			// f: whether the run on the line stands before the
			// notch, which ends here, or after it.
			int o = f ? 1 : 0; // The run out.
			int v = sd[o + 1];
			int p0 = 0;
			int p1 = 0;
			int ok = 1;

			if ((f && !ends) || sd[o + 2] != (sd[o] + 2) % 4 ||
			    sl[o] != sl[o + 2] || sl[o] > 2 || sl[o + 1] > 2 ||
			    (f ? sd[0] != v : sd[3] != v)) {
				continue;
			}
			p0 = st->pt[sp[o]];
			p1 = st->pt[sp[o + 2] + sl[o + 2]];
			if (dr->pinnet[p0] != -1 || dr->pinnet[p1] != -1 ||
			    (ways(dr, p0, gr) & way_bit(v)) ||
			    (ways(dr, p1, gr) & way_bit((v + 2) % 4))) {
				continue;
			}
			for (int k = 0, q = p0; ok && k < sl[o + 1]; k++) {
				int e = edge(dr, (struct gstep){ q, v });

				q += way_dx[v] + (way_dy[v] * dr->w);
				ok = dr->eown[e] == -1 && !dr->etext[e] &&
				     (q == p1 ||
				      (!dr->blocked[q] && dr->pinnet[q] == -1 &&
				       !ways(dr, q, NULL)));
			}
			if (!ok) {
				continue;
			}
			for (int k = sp[o]; k < sp[o + 2] + sl[o + 2]; k++) {
				dr->eown[edge(dr,
					      (struct gstep){
						      st->pt[k],
						      way_to(dr, st->pt[k],
							     st->pt[k + 1]) })] =
					-1;
			}
			for (int k = 0, q = p0; k < sl[o + 1]; k++) {
				dr->eown[edge(dr, (struct gstep){ q, v })] =
					(int)g;
				q += way_dx[v] + (way_dy[v] * dr->w);
			}
			gr->nedge = 0;
			for (int e = 0; e < 2 * dr->w * dr->h; e++) {
				if (dr->eown[e] == (int)g) {
					gr->edge[gr->nedge++] = e;
				}
			}
			gr->cost -= (2 * STEP * sl[o]) + (2 * BEND);
			return 1;
		}
	}
	return 0;
}

// Lays straight each notch of the wires of each group (unnotch_at),
// until none is left that may be.
static void unnotch(struct draw *dr)
{
	size_t n = (size_t)dr->w * (size_t)dr->h;
	struct straight st = { NULL, NULL, NULL };

	st.pt = sch_alloc((n + 1) * sizeof *st.pt);
	for (size_t g = 0; g < dr->ngroups; g++) {
		const struct group *gr = &dr->groups[g];
		size_t most = gr->nedge;
		int more = 1;

		for (size_t t = 0; more && t < most; t++) {
			more = 0;
			for (size_t i = 0; !more && i < 2 * gr->nedge; i++) {
				int e = gr->edge[i / 2];
				int a = (e / 2) +
					(i % 2 ? (e % 2 ? dr->w : 1) : 0);

				for (int d = 0; !more && d < 4; d++) {
					more = is_node(dr, a, gr) &&
					       (ways(dr, a, gr) & way_bit(d)) &&
					       unnotch_at(dr, g, a, d, &st);
				}
			}
		}
	}
	free(st.pt);
}

// Routes all groups: in order, the one that fails put first and all
// again; then each ripped up and routed again among the rest, and each
// two that cross routed again together; then their bends straightened.
static void route_all(struct draw *dr)
{
	size_t *order = sch_alloc((dr->ngroups + 1) * sizeof *order);
	int n = dr->w * dr->h * 4;

	dr->heap = sch_alloc((size_t)n * 4 * sizeof *dr->heap);
	dr->cost = sch_alloc((size_t)n * sizeof *dr->cost);
	dr->from = sch_alloc((size_t)n * sizeof *dr->from);
	warn_sides(dr);
	sort_groups(dr, order);
	if (!route_tries(dr, order)) {
		// The rest is drawn, the groups with no way without wires.
		route_what_goes(dr, order);
	}
	for (int pass = 0; pass < PASSES; pass++) {
		for (size_t o = 0; o < dr->ngroups; o++) {
			reroute(dr, order[o]);
		}
	}
	reroute_crossings(dr);
	straighten(dr);
	if (reroute_pieces(dr)) {
		straighten(dr);
	}
	unnotch(dr);
	free(order);
}

// Turns the wires of each group into polylines, from node to node: a
// node is a pin, an end, or a junction.
// Room for a polyline being traced, the edges traced, and the group.
struct tracer {
	int *xy;
	unsigned char *seen;
	size_t g;
};

// Traces the wire of group tr->g from the step st on, up to the next
// node, into tr->xy; returns its number of points.
static size_t trace_from(struct draw *dr, struct tracer *tr, struct gstep st)
{
	const struct group *gr = &dr->groups[tr->g];
	int *xy = tr->xy;
	int a = st.a;
	int b = a;
	int dd = st.d;
	size_t n = 1;

	xy[0] = (a % dr->w) + dr->x0;
	xy[1] = (a / dr->w) + dr->y0;
	for (;;) {
		unsigned bm = 0;
		int nd = 0;

		tr->seen[edge(dr, (struct gstep){ b, dd })] = 1;
		b += way_dx[dd] + (way_dy[dd] * dr->w);
		bm = ways(dr, b, gr);
		if (bits(bm) != 2 || dr->pinnet[b] != -1 || b == a) {
			break;
		}
		while (!(bm & way_bit(nd)) || nd == (dd + 2) % 4) {
			nd++;
		}
		if (nd != dd) {
			xy[2 * n] = (b % dr->w) + dr->x0;
			xy[(2 * n) + 1] = (b / dr->w) + dr->y0;
			n++;
		}
		dd = nd;
	}
	xy[2 * n] = (b % dr->w) + dr->x0;
	xy[(2 * n) + 1] = (b / dr->w) + dr->y0;
	return n + 1;
}

// Traces the wires of group tr->g from the nodes, those of a pin or an
// end or a junction on the first pass, any left (loops) on the second.
static void trace_group(struct draw *dr, struct tracer *tr)
{
	const struct group *gr = &dr->groups[tr->g];

	for (int pass = 0; pass < 2; pass++) {
		for (int a = 0; a < dr->w * dr->h; a++) {
			unsigned m = ways(dr, a, gr);

			if (!m || (pass == 0 && bits(m) == 2 &&
				   dr->pinnet[a] == -1)) {
				continue;
			}
			for (int d = 0; d < 4; d++) {
				struct gstep st = { a, d };
				struct poly p = { tr->xy, 0, gr->net, 0 };

				if (!(m & way_bit(d)) ||
				    tr->seen[edge(dr, st)]) {
					continue;
				}
				p.n = trace_from(dr, tr, st);
				add_poly(dr, &p);
			}
		}
	}
}

static void trace(struct draw *dr)
{
	struct tracer tr = { NULL, NULL, 0 };

	tr.xy = sch_alloc(2 * ((size_t)dr->w * (size_t)dr->h + 2) *
			  sizeof *tr.xy);
	tr.seen = sch_alloc(2 * (size_t)dr->w * (size_t)dr->h);
	for (size_t g = 0; g < dr->ngroups; g++) {
		tr.g = g;
		trace_group(dr, &tr);
	}
	free(tr.seen);
	free(tr.xy);
}

// Whether (x, y) lies on the segment from (ax, ay) to (bx, by).
static int on_seg(int x, int y, int ax, int ay, int bx, int by)
{
	if (ax == bx) {
		return x == ax && y >= (ay < by ? ay : by) &&
		       y <= (ay > by ? ay : by);
	}
	return y == ay && x >= (ax < bx ? ax : bx) && x <= (ax > bx ? ax : bx);
}

// Whether (x, y) lies on polyline i; on an end counts.
static int on_poly(const struct poly *p, int x, int y)
{
	for (size_t j = 1; j < p->n; j++) {
		if (on_seg(x, y, p->xy[(2 * j) - 2], p->xy[(2 * j) - 1],
			   p->xy[2 * j], p->xy[(2 * j) + 1])) {
			return 1;
		}
	}
	return 0;
}

// Whether the lead of a pin ends at (x, y), as the parts stand now: of
// a part, not a flag, which stands on its wire.
static int pin_end_at(const struct draw *dr, int x, int y)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];

		for (size_t p = 0;
		     !q->dev->shape->flag && p < q->dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(q, p);

			if (at.x == x && at.y == y) {
				return 1;
			}
		}
	}
	return 0;
}

// The number of wire arms at (x, y): one for each wire ending there, two
// for each running through, and one for the lead of a pin there, which
// a wire ends at or, of a part placed across, passes.
static int arms(struct draw *dr, int x, int y)
{
	int n = pin_end_at(dr, x, y);

	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];
		int ends = (p->xy[0] == x && p->xy[1] == y) +
			   (p->xy[(2 * p->n) - 2] == x &&
			    p->xy[(2 * p->n) - 1] == y);

		if (ends) {
			n += ends;
		} else if (on_poly(p, x, y)) {
			n += 2;
		}
	}
	return n;
}

// Whether a dot belongs at (x, y): three arms or more.
static int dot_at(struct draw *dr, int x, int y)
{
	return arms(dr, x, y) >= 3;
}

// Adds a run to line l of the label.
static void add_run(struct label *b, int l, const char *s, double size)
{
	struct run *r = &b->run[l][b->nrun[l]++];

	r->s = sch_strdup(s);
	r->size = size;
}

static void measure(struct label *b)
{
	b->w = 0;
	for (int l = 0; l < b->nline; l++) {
		double w = 0;

		for (int r = 0; r < b->nrun[l]; r++) {
			w += sch_text_width(b->run[l][r].s, b->run[l][r].size);
		}
		b->w = fmax(b->w, w);
	}
	b->h = DESCENT + TEXT + (b->nline - 1) * LEAD;
}

// Whether the flag q is a supply on a pin across, which underlines its
// name (sch_underlines).
static int underlines(const struct sch_part *q, double l[4])
{
	return sch_underlines(q, l);
}

// The box of the text of a flag, in points, and where its text goes,
// into *ta: beyond its end, the way out from the part; over the line
// that underlines it, as a name over its wire, if it has one, from the
// pin it hangs from once hang_flags has told.  Returns 0 for a flag
// without text.
static int flag_box(const struct draw *dr, const struct sch_part *q,
		    double b[4], struct text_at *ta)
{
	size_t i = (size_t)(q - dr->sch.part);
	long h = dr->hang ? dr->hang[i] : -1;
	double at[2];

	if (!sch_flag_text(q, h < 0 ? 0 : dr->back[i],
			   h < 0 ? sch_name_descent(q->text) : dr->descent[h],
			   b, at, &ta->align)) {
		return 0;
	}
	ta->x = at[0];
	ta->y = at[1];
	ta->up = q->turn;
	return 1;
}

// Where the number of pin p of a part with a pin table, or of a shape
// that numbers its pins, goes, and its alignment, into *ta; returns 0
// for a part whose pins have no numbers drawn.
static int pin_number_at(const struct sch_part *q, size_t p, struct text_at *ta)
{
	struct sch_at pin_at = sch_pin_at(q, p);
	int d = pin_at.dir;

	if (!q->dev->shape->numbers &&
	    q->dev->pnum[0] == q->dev->shape->pin[0].name) {
		return 0;
	}
	ta->x = pin_at.x * GRID - way_dx[d] * PINNUM_IN * GRID;
	ta->y = pin_at.y * GRID - way_dy[d] * PINNUM_IN * GRID;
	if (d == SCH_L || d == SCH_R) {
		ta->y += PINNUM_UP;
		ta->align = 1;
	} else {
		ta->x += PINNUM_RIGHT;
		ta->y -= PINNUM / 2;
		ta->align = 0;
	}
	return 1;
}

// How much the boxes a and b overlap: their common area and COVER_ANY,
// or 0.
static double cover(const double a[4], const double b[4])
{
	double ox = fmin(a[2], b[2]) - fmax(a[0], b[0]);
	double oy = fmin(a[3], b[3]) - fmax(a[1], b[1]);

	return ox > 0 && oy > 0 ? (ox * oy) + COVER_ANY : 0;
}

// Whether the piece of a wire of the net from p to q, in points, is of
// the wire the name n sits on: of its net, on the line of its pin.
static int under_name(const struct draw *dr, size_t n, size_t net,
		      const double *p, const double *q)
{
	const struct sch_netname *nn = &dr->sch.netname[n];
	const struct name_text *t = &dr->names[n];
	struct sch_at at = sch_pin_at(&dr->sch.part[nn->part], nn->pin);

	if ((int)net != t->net) {
		return 0;
	}
	if (t->up) {
		double x = (at.x + t->line) * GRID;

		return p[0] == x && q[0] == x;
	}
	return p[1] == (at.y + t->line) * GRID &&
	       q[1] == (at.y + t->line) * GRID;
}

// How much of the box a (points) the wires take, with the room round
// them; a wire that runs right across the box, not only through that
// room, takes far more, so a text that cannot keep its room from all
// stands near a wire rather than across one.  The wire the name n sits
// on takes none of the box of its text (n is -1 for no name).
static double wires_clash(const struct draw *dr, const double a[4], long n)
{
	double c = 0;
	double b[4];

	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 1; j < p->n; j++) {
			double ax = p->xy[(2 * j) - 2] * GRID;
			double ay = p->xy[(2 * j) - 1] * GRID;
			double bx = p->xy[2 * j] * GRID;
			double by = p->xy[(2 * j) + 1] * GRID;
			const double pa[2] = { ax, ay };
			const double pb[2] = { bx, by };

			if (n >= 0 &&
			    under_name(dr, (size_t)n, p->net, pa, pb)) {
				continue;
			}
			b[0] = fmin(ax, bx) - dr->sch.clear_text;
			b[1] = fmin(ay, by) - dr->sch.clear_text;
			b[2] = fmax(ax, bx) + dr->sch.clear_text;
			b[3] = fmax(ay, by) + dr->sch.clear_text;
			c += cover(a, b);
			if (fmax(ax, bx) > a[0] && fmin(ax, bx) < a[2] &&
			    fmax(ay, by) > a[1] && fmin(ay, by) < a[3]) {
				c += COVER_CROSS;
			}
		}
	}
	return c;
}

// The box of the number of pin p of part q, in points, into b; returns
// 0 for a part whose pins have no numbers drawn.
static int pin_number_box(const struct sch_part *q, size_t p, double b[4])
{
	struct text_at ta = { NAN, NAN, 0, 0 };
	double w = NAN;

	if (!pin_number_at(q, p, &ta)) {
		return 0;
	}
	w = sch_text_width(sch_pnum(q->dev, p), PINNUM);
	b[0] = ta.x - (w * ta.align / 2);
	b[1] = ta.y;
	b[2] = b[0] + w;
	b[3] = ta.y + PINNUM;
	return 1;
}

// The box of the name of pin p of part q, in points, into b, for a
// shape that names its pins: inside the box of the body where the lead
// of the pin meets it, in from the edge, the middle of its height on
// the line of the lead; of a pin that points left or right flat, from
// the edge on; of one that points up or down turned to read upward.
// Returns 0 for a part whose pins have no names drawn.
static int pin_name_box(const struct sch_part *q, size_t p, double b[4])
{
	struct sch_at at = sch_pin_at(q, p);
	double w = sch_text_width(q->dev->shape->pin[p].name, PINNUM);
	int up = at.dir == SCH_U || at.dir == SCH_D;
	double e[4];

	if (!q->dev->shape->names) {
		return 0;
	}
	sch_box(q, e);
	// Along the lead from the edge the pin stands at, then across.
	if (at.dir == SCH_L || at.dir == SCH_D) {
		b[up] = e[up] * GRID + PINNAME_IN;
		b[up + 2] = b[up] + w;
	} else {
		b[up + 2] = e[up + 2] * GRID - PINNAME_IN;
		b[up] = b[up + 2] - w;
	}
	b[!up] = (up ? at.x : at.y) * GRID - PINNUM / 2;
	b[!up + 2] = b[!up] + PINNUM;
	return 1;
}

// Grows the box b by m on every side.
static void grow(double b[4], double m)
{
	b[0] -= m;
	b[1] -= m;
	b[2] += m;
	b[3] += m;
}

// The clash c and how much of the box a the pin numbers and the pin
// names of part q, and the room round them, take.
static double numbers_clash(const struct draw *dr, const struct sch_part *q,
			    const double a[4], double c)
{
	double b[4];

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		if (pin_number_box(q, p, b)) {
			grow(b, dr->sch.clear_text);
			c += cover(a, b);
		}
		if (pin_name_box(q, p, b)) {
			grow(b, dr->sch.clear_text);
			c += cover(a, b);
		}
	}
	return c;
}

static int name_box(const struct draw *dr, size_t n, double b[4]);

// How much of the box a (points) the drawing already takes: wires,
// bodies, the text of flags, pin numbers, the labels placed before, but
// that of part self, and the names placed before, but the name n (-1
// for none), each with the room round it; the wire the name n sits on
// takes none.
static double clash_but(const struct draw *dr, const double a[4], size_t self,
			long n)
{
	double c = wires_clash(dr, a, n);
	double b[4];
	double ul[4];

	for (size_t k = 0; k < dr->sch.nnetname; k++) {
		if ((long)k != n && name_box(dr, k, b)) {
			grow(b, dr->sch.clear_text);
			c += cover(a, b);
		}
	}

	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		struct text_at ta = { NAN, NAN, 0, 0 };
		double m = q->dev->shape->flag ? dr->sch.clear_flag :
						 dr->sch.clear_text;

		sch_box(q, b);
		for (int k = 0; k < 4; k++) {
			b[k] = b[k] * GRID + (k < 2 ? -m : m);
		}
		// But a flag that underlines: its body is a point on its wire.
		if (!q->dev->shape->flag || !underlines(q, ul)) {
			c += cover(a, b);
		}
		if (q->dev->shape->flag) {
			if (flag_box(dr, q, b, &ta)) {
				grow(b, dr->sch.clear_text);
				c += cover(a, b);
			}
			continue;
		}
		c = numbers_clash(dr, q, a, c);
		if (i != self && dr->labels[i].nline &&
		    dr->labels[i].side >= 0) {
			const struct label *l = &dr->labels[i];

			b[0] = l->x - dr->sch.clear_text;
			b[1] = l->y - dr->sch.clear_text;
			b[2] = l->x + l->w + dr->sch.clear_text;
			b[3] = l->y + l->h + dr->sch.clear_text;
			c += cover(a, b);
		}
	}
	return c;
}

static double clash(const struct draw *dr, const double a[4], size_t self)
{
	return clash_but(dr, a, self, -1);
}

// The box of line l of the label b standing in the box at, on side s
// of its part, as label_lines writes it, into c.
static void label_line_box(const struct label *b, const double at[4], int s,
			   int l, double c[4])
{
	double w = 0;
	double y = at[1] + b->h - TEXT - (l * LEAD);

	for (int r = 0; r < b->nrun[l]; r++) {
		w += sch_text_width(b->run[l][r].s, b->run[l][r].size);
	}
	c[0] = at[0];
	if (s == SCH_U || s == SCH_D) {
		c[0] += (b->w - w) / 2;
	} else if (s == SCH_L) {
		c[0] += b->w - w;
	}
	c[1] = y - DESCENT;
	c[2] = c[0] + w;
	c[3] = y + TEXT;
}

// Whether the text in the box c stands too near a line of the label b
// in the box at, on side s, as sch_too_near has it.
static int level_near(const struct label *b, const double at[4], int s,
		      const double c[4])
{
	for (int l = 0; l < b->nline; l++) {
		double t[4];

		label_line_box(b, at, s, l, t);
		if (sch_too_near(t, c)) {
			return 1;
		}
	}
	return 0;
}

// Whether the label of part self in the box b, on side s, stands too
// near the text of a flag, a name or a line of another label, as
// level_near has it.
static int label_near(const struct draw *dr, const double b[4], int s,
		      size_t self)
{
	const struct label *lb = &dr->labels[self];
	double c[4];
	struct text_at ta = { NAN, NAN, 0, 0 };

	for (size_t k = 0; k < dr->sch.nnetname; k++) {
		if (name_box(dr, k, c) && level_near(lb, b, s, c)) {
			return 1;
		}
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		const struct label *l = &dr->labels[i];
		double at[4];

		if (q->dev->shape->flag) {
			if (flag_box(dr, q, c, &ta) &&
			    level_near(lb, b, s, c)) {
				return 1;
			}
			continue;
		}
		if (i == self || !l->nline || l->side < 0) {
			continue;
		}
		at[0] = l->x;
		at[1] = l->y;
		at[2] = l->x + l->w;
		at[3] = l->y + l->h;
		for (int n = 0; n < l->nline; n++) {
			label_line_box(l, at, l->side, n, c);
			if (level_near(lb, b, s, c)) {
				return 1;
			}
		}
	}
	return 0;
}

// A place for a label to try: on side s, out from the side and slid t
// along it.
struct label_try {
	int s;
	double out, t;
};

// Where the label of part q stands at the try lt, into x and y.
static void label_spot(const struct draw *dr, const struct sch_part *q,
		       const struct label_try *lt, double *xy)
{
	const struct label *b = &dr->labels[q - dr->sch.part];

	sch_label_spot(&dr->sch, q, lt->s, b->w, b->h, lt->out, lt->t, xy);
}

struct mark;
static struct mark *marks_now(struct draw *dr, const double r[4], size_t *n);
static int label_fits(const struct draw *dr, size_t i, const double b[4],
		      const struct mark *m, size_t n);

// The gap between the boxes a and b, in points: 0 if they meet.
static double box_gap(const double a[4], const double b[4])
{
	double dx = fmax(fmax(b[0] - a[2], a[0] - b[2]), 0);
	double dy = fmax(fmax(b[1] - a[3], a[1] - b[3]), 0);

	return hypot(dx, dy);
}

// The part, not a flag nor a drawing, whose body stands nearer the
// box b, in points, than that of part self, the nearest; -1 if none.
static long nearer_body(const struct draw *dr, const double b[4], size_t self)
{
	double c[4];
	double own = NAN;
	long by = -1;

	sch_box(&dr->sch.part[self], c);
	for (int k = 0; k < 4; k++) {
		c[k] *= GRID;
	}
	own = box_gap(b, c);
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		double g = NAN;

		if (i == self || q->dev->shape->flag ||
		    q->dev->shape->drawing) {
			continue;
		}
		sch_box(q, c);
		for (int k = 0; k < 4; k++) {
			c[k] *= GRID;
		}
		g = box_gap(b, c);
		if (g < own) {
			own = g;
			by = (long)i;
		}
	}
	return by;
}

// Places the label of part i: on each side of the part, its own side
// first, slid along the side and moved out from it, at the place of
// least clash, near its middle and its own side rather than not; a
// place the checks of the drawing would tell too near clashes.
static void place_label(struct draw *dr, size_t i)
{
	const struct sch_part *q = &dr->sch.part[i];
	struct label *b = &dr->labels[i];
	double bx[4];
	double best = BEST_NONE;
	int side = q->side >= 0 ? q->side : sch_own_side(q);
	int order[4];
	size_t nm = 0;
	struct mark *m = NULL;
	double reach[4];

	order[0] = side;
	order[1] = (side + 2) % 4;
	order[2] = (side + 1) % 4;
	order[3] = (side + 3) % 4;
	sch_box(q, bx);
	for (int k = 0; k < 4; k++) {
		bx[k] *= GRID;
		reach[k] = bx[k];
	}
	// As far as any place tried, and the room the checks keep past it.
	grow(reach, b->w + b->h + dr->sch.clear_label + LABEL_ABOVE +
			    (LABEL_OUT * LABEL_OUTS) +
			    (2 * dr->sch.clear_text) + NOTE_ROOM + 1);
	m = marks_now(dr, reach, &nm);
	for (int r = 0; r < 4; r++) {
		int s = order[r];
		double span = s % 2 ? (bx[2] - bx[0] + b->w) / 2 :
				      (bx[3] - bx[1] + b->h) / 2;
		// The slides each way from the middle, which is tried.
		int nslide = (int)floor((span / LABEL_SLIDE) + STEP_SLACK);

		for (int k = 0; k <= LABEL_OUTS; k++) {
			// Out from the middle, right or up of a pair first.
			for (int j = 0; j <= 2 * nslide; j++) {
				struct label_try lt = {
					s, LABEL_OUT * k,
					LABEL_SLIDE * ((j + 1) / 2) *
						(j % 2 ? 1 : -1)
				};
				double xy[2];
				double box[4];
				double c = NAN;

				label_spot(dr, q, &lt, xy);
				box[0] = xy[0];
				box[1] = xy[1];
				box[2] = xy[0] + b->w;
				box[3] = xy[1] + b->h;
				// Room round text is a rule: a place that
				// keeps it wins over any that does not.
				c = clash(dr, box, i);
				c = (c > 0 ? CLASH_RULE + c : 0) +
				    r * SIDE_COST + fabs(lt.t) * SLIDE_COST +
				    lt.out +
				    label_near(dr, box, s, i) * SPACE_COST +
				    (nearer_body(dr, box, i) >= 0) * OWN_COST;
				// Only a place that would win is checked.
				if (c < best && c < CLASH_RULE &&
				    !label_fits(dr, i, box, m, nm)) {
					c += 2 * CLASH_RULE;
				}
				if (c < best) {
					best = c;
					b->x = xy[0];
					b->y = xy[1];
					b->side = s;
				}
			}
		}
	}
	free(m);
	{
		double box[4] = { b->x, b->y, b->x + b->w, b->y + b->h };
		long o = nearer_body(dr, box, i);

		if (o >= 0 && dr->seek_near) {
			double *rb = NULL;

			dr->read_part = xrealloc((void *)dr->read_part,
						 (dr->nread + 1) *
							 sizeof *dr->read_part);
			dr->read_box = xrealloc((void *)dr->read_box,
						(dr->nread + 1) *
							sizeof *dr->read_box);
			dr->read_part[dr->nread] = sch_strdup(q->name);
			rb = dr->read_box[dr->nread++];
			rb[0] = (box[0] / GRID) - q->x;
			rb[1] = (box[1] / GRID) - q->y;
			rb[2] = (box[2] / GRID) - q->x;
			rb[3] = (box[3] / GRID) - q->y;
		}
		if (o >= 0) {
			sch_warn("%s:%d: warning: page %d: the text of %s "
				 "stands nearer the body of %s (line %d) than "
				 "its own, so it reads as that part's; move "
				 "one of them",
				 dr->sch.file, q->line, dr->sch.page, q->name,
				 dr->sch.part[o].name, dr->sch.part[o].line);
		}
	}
	// The side said still shaped the drawing: the parts placed kept
	// clear of the text there, and its place was sought there first.
	if (q->said_side && b->side != q->side) {
		static const char *const sides[] = { "on the right", "above",
						     "on the left", "below" };

		sch_warn(
			"%s:%d: warning: no room for the text of %s %s, so "
			"it stands %s; the parts placed after it keep clear of "
			"it %s",
			dr->sch.file, q->line, q->name, sides[q->side],
			sides[b->side], sides[q->side]);
	}
}

// Makes the label of each part, its lines measured.
static void make_labels(struct draw *dr)
{
	dr->labels = sch_alloc(dr->sch.npart * sizeof *dr->labels);
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		struct label *b = &dr->labels[i];
		char *v[SCH_LINES - 1];
		size_t n = 0;

		b->side = -1;
		if (q->dev->shape->flag || q->dev->shape->drawing) {
			continue;
		}
		v[0] = sch_designator(q);
		add_run(b, b->nline++, v[0], TEXT);
		free(v[0]);
		n = sch_value_lines(q, v);
		for (size_t l = 0; l < n; l++) {
			add_run(b, b->nline++, v[l], TEXT);
			free(v[l]);
		}
		measure(b);
	}
}

// The box of the text of the name n, in points, into b; 0 if it found
// no place.
static int name_box(const struct draw *dr, size_t n, double b[4])
{
	const struct sch_netname *nn = &dr->sch.netname[n];
	struct sch_at at;

	if (!dr->names || !dr->names[n].placed) {
		return 0;
	}
	at = sch_pin_at(&dr->sch.part[nn->part], nn->pin);
	for (int k = 0; k < 4; k++) {
		b[k] = dr->names[n].rel[k] + ((k % 2 ? at.y : at.x) * GRID);
	}
	return 1;
}

// Marks in into the polylines of the wire of the name n: those of its
// net joined to its pin, through one another; returns how many.
static size_t name_wire(const struct draw *dr, size_t n, struct sch_at at,
			unsigned char *in)
{
	int net = dr->names[n].net;
	size_t count = 0;

	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < dr->npolys; i++) {
			const struct poly *p = &dr->polys[i];
			int touch = 0;

			if (in[i] || (int)p->net != net || p->n < 2) {
				continue;
			}
			touch = on_poly(p, at.x, at.y);
			for (size_t k = 0; !touch && k < dr->npolys; k++) {
				const struct poly *o = &dr->polys[k];
				size_t e = (2 * o->n) - 2;
				size_t f = (2 * p->n) - 2;

				touch = in[k] &&
					(on_poly(p, o->xy[0], o->xy[1]) ||
					 on_poly(p, o->xy[e], o->xy[e + 1]) ||
					 on_poly(o, p->xy[0], p->xy[1]) ||
					 on_poly(o, p->xy[f], p->xy[f + 1]));
			}
			if (touch) {
				in[i] = 1;
				count++;
				more = 1;
			}
		}
	}
	return count;
}

// Whether the text of the name n, in the box b, passes the checks
// against the n marks m and the wires: none would tell it too near.
static int name_fits(const struct draw *dr, size_t n, const double b[4],
		     const struct mark *m, size_t nm);

// The box of the text of a name, wt[0] long and wt[1] high, from
// lv[1] along the piece of wire on the line at lv[0] (points), which runs up or
// across, on side s of it: above or on the left (0), below or on the
// right (1).
static void name_spot(int up, int s, const double lv[2], const double wt[2],
		      double r[4])
{
	double cl = (s == 0) != up ? NAME_GAP : -(NAME_GAP + wt[1]);

	r[up] = lv[1];
	r[up + 2] = lv[1] + wt[0];
	r[!up] = lv[0] + cl;
	r[!up + 2] = lv[0] + cl + wt[1];
}

// What the junction dots on the line at l (grid units), which runs up
// or across, under the text of a name in the box b cost: as much as an
// overlap each, for the text stands nearer its wire than a dot reaches.
static double dots_under(struct draw *dr, int up, int l, const double b[4])
{
	double c = 0;

	for (int v = hi(b[up] / GRID); v <= lo(b[up + 2] / GRID); v++) {
		if (dot_at(dr, up ? l : v, up ? v : l)) {
			c += COVER_ANY;
		}
	}
	return c;
}

// Whether the text of a name in the box b, whose box widened a space
// along its wire is a, stands near the text in the box c: with crowd,
// level with it nearer than a space, or within the room of text of it
// any way, as the checks of the page warn of; else less than a space
// along the wire off it.
static int name_near(const struct draw *dr, const double a[4],
		     const double b[4], const double c[4], int crowd)
{
	if (crowd) {
		double gx = fmax(0, fmax(c[0] - b[2], b[0] - c[2]));
		double gy = fmax(0, fmax(c[1] - b[3], b[1] - c[3]));

		// Level, side by side, nearer than a space: they read as one.
		return (gy <= 0 &&
			gx < FLAG_TEXT * STROKE_ADVANCE / STROKE_HEIGHT) ||
		       box_gap(b, c) < dr->sch.clear_text;
	}
	return cover(a, c) > 0;
}

// Whether the text of a name in the box b, along a wire that runs up
// or across, stands near (name_near) the text of a flag, a label or
// another name n.
static int text_near(const struct draw *dr, int up, const double b[4], long n,
		     int crowd)
{
	double a[4] = { b[0], b[1], b[2], b[3] };
	double c[4];
	struct text_at ta = { NAN, NAN, 0, 0 };

	a[up] -= FLAG_TEXT;
	a[up + 2] += FLAG_TEXT;
	for (size_t k = 0; k < dr->sch.nnetname; k++) {
		if ((long)k != n && name_box(dr, k, c) &&
		    name_near(dr, a, b, c, crowd)) {
			return 1;
		}
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		const struct label *l = &dr->labels[i];

		if (q->dev->shape->flag) {
			if (flag_box(dr, q, c, &ta) &&
			    name_near(dr, a, b, c, crowd)) {
				return 1;
			}
			continue;
		}
		if (l->nline && l->side >= 0) {
			c[0] = l->x;
			c[1] = l->y;
			c[2] = l->x + l->w;
			c[3] = l->y + l->h;
			if (name_near(dr, a, b, c, crowd)) {
				return 1;
			}
		}
	}
	return 0;
}

// A place tried for the text of a name: its cost, and of the best so
// far, the box and the line it sits on.
struct name_try {
	double best, box[4];
	int up, line;
};

// Tries the text of the name n, wt[0] long and wt[1] high, at each
// place along the piece of wire from a to b, both sides of it, keeping
// the best in *nt.
static void name_piece(struct draw *dr, size_t n, const int *a, const int *b,
		       const double wt[2], struct name_try *nt,
		       const struct mark *m, size_t nm)
{
	const struct sch_netname *nn = &dr->sch.netname[n];
	struct name_text *t = &dr->names[n];
	struct sch_at at = sch_pin_at(&dr->sch.part[nn->part], nn->pin);
	int up = a[0] == b[0];
	double first = fmin(a[up], b[up]) * GRID;
	double last = fmax(a[up], b[up]) * GRID;
	double from = fmin(first + NAME_PAD, last - NAME_PAD - wt[0]);
	double to = fmax(first + NAME_PAD, last - NAME_PAD - wt[0]);
	int nslide = steps_upto(to - from, LABEL_SLIDE);
	double over =
		fmax(0, wt[0] + (2 * NAME_PAD) - (last - first)) * OVER_COST;
	double px = at.x * GRID;
	double py = at.y * GRID;

	if (a[0] == b[0] && a[1] == b[1]) {
		return;
	}
	t->up = up;
	t->line = a[!up] - (up ? at.x : at.y);
	for (int s = 0; s < 2; s++) {
		for (int j = 0; j < nslide; j++) {
			const double lv[2] = { a[!up] * GRID,
					       from + (LABEL_SLIDE * j) };
			double box[4];
			double c = NAN;

			name_spot(up, s, lv, wt, box);
			c = clash_but(dr, box, (size_t)-1, (long)n) +
			    dots_under(dr, up, a[!up], box);
			c = (c > 0 ? CLASH_RULE + c : 0) + s * UNDER_COST +
			    text_near(dr, up, box, (long)n, 0) * SPACE_COST +
			    text_near(dr, up, box, (long)n, 1) * CROWD_COST +
			    over +
			    hypot(fmax(0, fmax(box[0] - px, px - box[2])),
				  fmax(0, fmax(box[1] - py, py - box[3]))) *
				    SLIDE_COST;
			if (c < nt->best && c < CLASH_RULE &&
			    !name_fits(dr, n, box, m, nm)) {
				c += 2 * CLASH_RULE;
			}
			if (c < nt->best) {
				nt->best = c;
				memcpy(nt->box, box, sizeof nt->box);
				nt->up = up;
				nt->line = t->line;
			}
		}
	}
}

// Places the text of the name n on the wire of its net that leaves its
// pin: over a piece of it, or else, if no place over one is clear, under
// it (left of one that runs up, else right of it), anywhere along the
// wire, at the place of least clash, a space off other text, near the
// pin and within the ends of the piece rather than not;
// a place the checks of the
// drawing would tell too near clashes.
static void place_name(struct draw *dr, size_t n)
{
	const struct sch_netname *nn = &dr->sch.netname[n];
	struct name_text *t = &dr->names[n];
	struct sch_at at = sch_pin_at(&dr->sch.part[nn->part], nn->pin);
	const double wt[2] = { sch_text_width(nn->text, FLAG_TEXT),
			       FLAG_TEXT + dr->descent[nn->part] };
	struct name_try nt = { BEST_NONE, { 0, 0, 0, 0 }, 0, 0 };
	unsigned char *in = sch_alloc(dr->npolys + 1);
	double reach[4] = { FAR_PT, FAR_PT, -FAR_PT, -FAR_PT };
	struct mark *m = NULL;
	size_t nm = 0;

	t->net = net_of(dr, nn->part, nn->pin);
	if (t->net < 0) {
		free(in); // The reader told it: no wire at the pin.
		return;
	}
	if (!name_wire(dr, n, at, in)) {
		draw_fault(NAN, NAN,
			   "%s:%d: no wire leaves the pin of %s %s, page %d",
			   dr->sch.file, nn->line, nn->note ? "text" : "name",
			   nn->text, dr->sch.page);
		dr->failed = 1;
		free(in);
		return;
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		for (size_t j = 0; in[i] && j < dr->polys[i].n; j++) {
			for (int k = 0; k < 4; k++) {
				double v =
					dr->polys[i]
						.xy[(2 * j) + (size_t)(k % 2)] *
					GRID;

				reach[k] = k < 2 ? fmin(reach[k], v) :
						   fmax(reach[k], v);
			}
		}
	}
	grow(reach, wt[0] + wt[1] + NAME_GAP + (2 * dr->sch.clear_text) + 1);
	m = marks_now(dr, reach, &nm);
	for (size_t i = 0; i < dr->npolys; i++) {
		for (size_t j = 1; in[i] && j < dr->polys[i].n; j++) {
			name_piece(dr, n, &dr->polys[i].xy[(2 * j) - 2],
				   &dr->polys[i].xy[2 * j], wt, &nt, m, nm);
		}
	}
	free(m);
	free(in);
	t->up = nt.up;
	t->line = nt.line;
	for (int k = 0; k < 4; k++) {
		t->rel[k] = nt.box[k] - ((k % 2 ? at.y : at.x) * GRID);
	}
	t->placed = 1;
}

// The part of net net whose pin stands at a, facing the way d, or -1.
static long pin_part(const struct draw *dr, int net, struct gpt a, int d)
{
	const struct sch_net *t = &dr->sch.net[net];

	for (size_t j = 0; j < t->nend; j++) {
		const struct sch_part *q = &dr->sch.part[t->end[j].part];
		struct sch_at at = sch_pin_at(q, t->end[j].pin);

		if (!q->dev->shape->flag && at.x == a.x && at.y == a.y &&
		    at.dir == d) {
			return (long)t->end[j].part;
		}
	}
	return -1;
}

// How far out from the end of pin p of part h (points) the names on
// the column of its pins that p stands in start: NAME_PAD, and past
// each pin number of the column by the room of text.  Sets *named if
// a name statement is on a pin of the column.
static double column_start(const struct draw *dr, size_t h, struct sch_at p,
			   int *named)
{
	const struct sch_part *q = &dr->sch.part[h];
	int sideways = p.dir % 2 == 0;
	double start = NAME_PAD;

	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		const struct sch_netname *nn = &dr->sch.netname[n];

		if (nn->part == h) {
			struct sch_at a = sch_pin_at(q, nn->pin);

			*named = *named ||
				 (a.dir == p.dir &&
				  (sideways ? a.x == p.x : a.y == p.y));
		}
	}
	for (size_t k = 0; k < q->dev->shape->npin; k++) {
		struct sch_at a = sch_pin_at(q, k);
		double b[4];
		double reach = 0;

		if (a.dir != p.dir || (sideways ? a.x != p.x : a.y != p.y) ||
		    !pin_number_box(q, k, b)) {
			continue;
		}
		reach = sideways ? (way_dx[p.dir] > 0 ? b[2] - (p.x * GRID) :
							(p.x * GRID) - b[0]) :
				   (way_dy[p.dir] > 0 ? b[3] - (p.y * GRID) :
							(p.y * GRID) - b[1]);
		start = fmax(start, reach + dr->sch.clear_text);
	}
	return start;
}

// Hangs the text of each flag q that underlines its name from the pin
// it stands out from in line, where its own wire runs straight from
// the pin to it and on under the text with nothing joining or crossing
// it: to start where the names of the pin's column do, if it has any,
// else to end short of its line by the pad of a name, but past the pin
// numbers of the column by the room of text.  Then gives each
// part the deepest descent of the names and such flags on its pins.
static void hang_flags(struct draw *dr)
{
	size_t n = dr->sch.npart;

	dr->back = sch_alloc((n + 1) * sizeof *dr->back);
	dr->hang = sch_alloc((n + 1) * sizeof *dr->hang);
	dr->descent = sch_alloc((n + 1) * sizeof *dr->descent);
	for (size_t i = 0; i < n; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		double l[4];
		struct sch_at f = { 0, 0, 0 };
		int net = 0;
		int k = 1;
		int ok = 1;
		int span = 0;

		dr->hang[i] = -1;
		if (!q->dev->shape->flag || !underlines(q, l)) {
			continue;
		}
		f = sch_pin_at(q, 0);
		net = net_of(dr, i, 0);
		for (; ok && net >= 0; k++) {
			int x = f.x + (way_dx[f.dir] * k);
			int y = f.y + (way_dy[f.dir] * k);
			int e = 0;

			if (!inside(dr, x, y)) {
				ok = 0;
				break;
			}
			e = edge(dr, (struct gstep){ idx(dr, x, y),
						     (f.dir + 2) % 4 });
			ok = e >= 0 && dr->eown[e] >= 0 &&
			     (int)dr->groups[dr->eown[e]].net == net;
			if (dr->pinnet[idx(dr, x, y)] != -1) {
				break;
			}
			ok = ok && ways(dr, idx(dr, x, y), NULL) == WAYS_X;
		}
		if (!ok || net < 0) {
			continue;
		}
		dr->hang[i] =
			pin_part(dr, net,
				 (struct gpt){ f.x + (way_dx[f.dir] * k),
					       f.y + (way_dy[f.dir] * k) },
				 (f.dir + 2) % 4);
		span = hi((NAME_PAD + sch_text_width(q->text, FLAG_TEXT)) /
			  GRID) -
		       k;
		for (int j = 0; dr->hang[i] >= 0 && j <= span; j++) {
			int x = f.x - (way_dx[f.dir] * j);
			int y = f.y - (way_dy[f.dir] * j);

			if (!inside(dr, x, y) ||
			    (ways(dr, idx(dr, x, y), NULL) &
			     ~(unsigned)WAYS_X)) {
				dr->hang[i] = -1;
			}
		}
		if (dr->hang[i] >= 0) {
			struct sch_at p = { f.x + (way_dx[f.dir] * k),
					    f.y + (way_dy[f.dir] * k),
					    (f.dir + 2) % 4 };
			int named = 0;
			double st = column_start(dr, (size_t)dr->hang[i], p,
						 &named);

			dr->back[i] = (k * GRID) + NAME_PAD - st;
			dr->back[i] = named ? dr->back[i] :
					      fmin(0, dr->back[i]);
		}
	}
	for (size_t i = 0; i < dr->sch.nnetname; i++) {
		size_t k = dr->sch.netname[i].part;

		dr->descent[k] =
			fmax(dr->descent[k],
			     sch_name_descent(dr->sch.netname[i].text));
	}
	for (size_t i = 0; i < n; i++) {
		long h = dr->hang[i];

		if (h >= 0) {
			dr->descent[h] =
				fmax(dr->descent[h],
				     sch_name_descent(dr->sch.part[i].text));
		}
	}
}

// Places the text of each name statement of the page on its wire.
static void names_all(struct draw *dr)
{
	dr->names = sch_alloc((dr->sch.nnetname + 1) * sizeof *dr->names);
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		dr->names[n].net = -1;
	}
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		place_name(dr, n);
	}
}

// Writes the text of each name on net k: over its wire, or turned to
// read upward beside it.
static void net_names(const struct draw *dr, size_t k)
{
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		double b[4];

		if (dr->names[n].net != (int)k || !name_box(dr, n, b)) {
			continue;
		}
		printf("text %.3f %d 0 %.3f %.3f %s\n", FLAG_TEXT * dr->sc,
		       dr->names[n].up ? TURN : 0,
		       dr->ox + ((dr->names[n].up ? b[0] + FLAG_TEXT : b[0]) *
				 dr->sc),
		       dr->oy + ((dr->names[n].up ?
					  b[1] :
					  b[1] + dr->descent[dr->sch.netname[n]
								     .part]) *
				 dr->sc),
		       dr->sch.netname[n].text);
	}
}

static void labels_all(struct draw *dr)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		if (dr->labels[i].nline) {
			place_label(dr, i);
		}
	}
}

// Writes a text record of a run, from (x, y) of the drawing, flush left,
// reading upward if up.
static void text_run(const struct draw *dr, const struct run *r, double x,
		     double y, int up)
{
	printf("text %.3f %d 0 %.3f %.3f %s\n", r->size * dr->sc, up ? TURN : 0,
	       dr->ox + (x * dr->sc), dr->oy + (y * dr->sc), r->s);
}

// Writes runs from the point of at, by its alignment.
static void text_runs(const struct draw *dr, const struct run *r, int n,
		      struct text_at at)
{
	double w = 0;
	double x = at.x;
	double y = at.y;
	int align = at.align;

	for (int i = 0; i < n; i++) {
		w += sch_text_width(r[i].s, r[i].size);
	}
	if (at.up) {
		y -= w * align / 2;
	} else {
		x -= w * align / 2;
	}
	for (int i = 0; i < n; i++) {
		double a = sch_text_width(r[i].s, r[i].size);

		text_run(dr, &r[i], x, y, at.up);
		x += at.up ? 0 : a;
		y += at.up ? a : 0;
	}
}

// Writes the points of a line or polygon, from the drawing, as the page.
static void points(const struct draw *dr, const double *xy, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		printf(" %.3f %.3f", dr->ox + (xy[2 * i] * dr->sc),
		       dr->oy + (xy[(2 * i) + 1] * dr->sc));
	}
	printf("\n");
}

// The text of a field, by its name after a $.
static const char *field(struct draw *dr, const char *name);

// The line of the statement of a field, by its name; 0 for one made.
static int field_line(const struct draw *dr, const char *name)
{
	for (size_t i = 0; i < dr->sch.nfield; i++) {
		if (strcmp(dr->sch.field[i][0], name) == 0) {
			return dr->sch.field_line[i];
		}
	}
	return 0;
}

// Reads up to n numbers from s into v as sscanf's %lf would, each
// after the blanks before it; returns how many, *end past the last.
static int read_numbers(const char *s, double *v, int n, const char **end)
{
	int k = 0;

	for (; k < n; k++) {
		char *e = NULL;
		double d = strtod(s, &e);

		if (e == s) {
			break;
		}
		v[k] = d;
		s = e;
	}
	*end = s;
	return k;
}

// Writes the record text SIZE ANGLE ALIGN X Y TEXT of a sheet, if it is
// one, its field filled in for a text $NAME.
static void sheet_text(struct draw *dr, const char *buf)
{
	double v[TEXT_NUMBERS];
	const char *t = buf + strlen("text");
	char *e = NULL;
	long tj = 0;
	int line = 0;

	if (strncmp(buf, "text", strlen("text")) != 0 ||
	    read_numbers(t, v, 2, &t) != 2) {
		return;
	}
	tj = strtol(t, &e, DECIMAL);
	if (e == t || read_numbers(e, v + 2, 2, &t) != 2) {
		return;
	}
	while (isspace((unsigned char)*t)) {
		t++;
	}
	if (*t == '$') {
		line = field_line(dr, t + 1);
		t = field(dr, t + 1);
	}
	if (*t && line) {
		printf("source %s:%d\n", dr->sch.file, line);
	}
	if (*t) {
		printf("text %.3f %g %d %g %g %s\n", v[0], v[1], (int)tj, v[2],
		       v[3], t);
	}
	if (*t && line) {
		printf("source\n");
	}
}

// Grows the box b by the points of the line record s.
static void line_box(double b[4], const char *s)
{
	double v[2] = { 0, 0 };
	const char *end = s;

	while (read_numbers(end, v, 2, &end) == 2) {
		b[0] = fmin(b[0], v[0]);
		b[1] = fmin(b[1], v[1]);
		b[2] = fmax(b[2], v[0]);
		b[3] = fmax(b[3], v[1]);
	}
}

// Whether s, a poly record after its word, is rings of three points or
// more, a word hole before each but the first, then maybe a comment.
static int poly_rings(const char *s)
{
	for (;;) {
		double v[2];
		int n = 0;
		int k = 0;

		while ((k = read_numbers(s, v, 2, &s)) == 2) {
			n++;
		}
		while (isspace((unsigned char)*s)) {
			s++;
		}
		if (k == 1 || n < 3) {
			return 0;
		}
		if (!*s || *s == '#') {
			return 1;
		}
		if (strncmp(s, "hole", strlen("hole")) != 0 ||
		    !isspace((unsigned char)s[strlen("hole")])) {
			return 0;
		}
		s += strlen("hole");
	}
}

// Writes the poly record s of a sheet, after its word: its first ring
// filled, each ring after a hole clear.
static void sheet_poly(const char *s)
{
	double v[2];
	int holes = 0;

	printf("poly");
	for (;;) {
		while (read_numbers(s, v, 2, &s) == 2) {
			printf(" %.3f %.3f", v[0], v[1]);
		}
		while (isspace((unsigned char)*s)) {
			s++;
		}
		if (strncmp(s, "hole", strlen("hole")) != 0) {
			break;
		}
		s += strlen("hole");
		printf("\nclear\npoly");
		holes = 1;
	}
	printf(holes ? "\ndark\n" : "\n");
}

// Grows the box b by the points of the line record s but the tips of
// its ticks, the points it goes out to and comes straight back from;
// only if it is closed, its last point its first, for closed set.
// Returns whether it is closed.
static int tip_box(double b[4], const char *s, int closed_only)
{
	double v[2] = { 0, 0 };
	double *p = NULL;
	const char *end = s;
	size_t n = 0;
	int closed = 0;

	while (read_numbers(end, v, 2, &end) == 2) {
		p = xrealloc(p, (n + 1) * 2 * sizeof *p);
		p[2 * n] = v[0];
		p[(2 * n) + 1] = v[1];
		n++;
	}
	closed = n > 3 && p[0] == p[(2 * n) - 2] && p[1] == p[(2 * n) - 1];
	for (size_t i = 0; (closed || !closed_only) && i < n; i++) {
		if (i > 0 && i + 1 < n && p[(2 * i) - 2] == p[(2 * i) + 2] &&
		    p[(2 * i) - 1] == p[(2 * i) + 3]) {
			continue;
		}
		b[0] = fmin(b[0], p[2 * i]);
		b[1] = fmin(b[1], p[(2 * i) + 1]);
		b[2] = fmax(b[2], p[2 * i]);
		b[3] = fmax(b[3], p[(2 * i) + 1]);
	}
	free(p);
	return closed;
}

// Grows the title block by the line record s, if it reaches into the
// frame, unless it spans the width or the height of the frame, a line
// of the border.
static void title_line(struct draw *dr, const char *s)
{
	double b[4] = { FAR_PT, FAR_PT, -FAR_PT, -FAR_PT };
	const double *f = dr->frame;

	(void)tip_box(b, s, 0);
	if (b[2] - b[0] < f[2] - f[0] && b[3] - b[1] < f[3] - f[1] &&
	    b[0] < f[2] && b[2] > f[0] && b[1] < f[3] && b[3] > f[1]) {
		line_box(dr->title, s);
	}
}

// Whether the sheet record buf is drawn on this schematic: a record
// with the word one before it only on a schematic of one page, with
// many only on one of more; the word is taken off buf.  Only a drawn
// record takes the word.
static int drawn_here(const struct draw *dr, char *buf, const char *path)
{
	size_t one = strncmp(buf, "one ", strlen("one ")) ? 0 : strlen("one ");
	size_t many = strncmp(buf, "many ", strlen("many ")) ? 0 :
							       strlen("many ");
	size_t n = one + many;
	static const char *const kept[] = { "paper", "room", "foot", "clear" };

	if (!n) {
		return 1;
	}
	memmove(buf, buf + n, strlen(buf + n) + 1);
	for (size_t i = 0; i < sizeof kept / sizeof *kept; i++) {
		if (!strncmp(buf, kept[i], strlen(kept[i]))) {
			sch_die("%s: a %s record is not drawn, so takes "
				"no one or many",
				path, kept[i]);
		}
	}
	return (dr->sch.npages == 1) == (one > 0);
}

// Reads the sheet TEMPLATE.sheet and, if print is set, writes it, its
// fields filled in: the paper and the room for the drawing come back.
static void sheet(struct draw *dr, double room[4], double paper[2], int print)
{
	char *path = sch_sheet_path(&dr->sch);
	char *buf = NULL;
	size_t cap = 0;
	FILE *f = NULL;
	double closed[4] = { FAR_PT, FAR_PT, -FAR_PT, -FAR_PT };
	int any = 0;

	room[0] = room[1] = room[2] = room[3] = 0;
	dr->foot[0] = dr->foot[1] = dr->foot[2] = dr->foot[3] = 0;
	dr->frame[0] = dr->frame[1] = dr->title[0] = dr->title[1] = FAR_PT;
	dr->frame[2] = dr->frame[3] = dr->title[2] = dr->title[3] = -FAR_PT;
	paper[0] = paper[1] = 0;
	if (!path) {
		sch_die("%s: no sheet %s in the library", dr->sch.file,
			dr->sch.sheet);
	}
	f = fopen(path, "r");
	if (!f) {
		sch_die("%s: cannot read", path);
	}
	while (get_line(&buf, &cap, f) > 0) {
		const char *end = NULL;

		buf[strcspn(buf, "\n")] = 0;
		if (!drawn_here(dr, buf, path)) {
			continue;
		}
		if (!strncmp(buf, "line ", strlen("line "))) {
			(void)tip_box(dr->frame, buf + strlen("line"), 0);
			any = tip_box(closed, buf + strlen("line"), 1) || any;
		}
		if (!strncmp(buf, "poly ", strlen("poly ")) &&
		    !poly_rings(buf + strlen("poly"))) {
			sch_die("%s: a poly needs rings of three points or "
				"more, a hole before each but the first",
				path);
		}
		if (!strncmp(buf, "paper", strlen("paper")) &&
		    read_numbers(buf + strlen("paper"), paper, 2, &end) == 2) {
			if (print) {
				printf("page %.0f %.0f %d %s\n", paper[0],
				       paper[1], dr->sch.page,
				       field(dr, "Title"));
			}
		} else if ((!strncmp(buf, "room", strlen("room")) &&
			    read_numbers(buf + strlen("room"), room, 4, &end) ==
				    4) ||
			   (!strncmp(buf, "foot", strlen("foot")) &&
			    read_numbers(buf + strlen("foot"), dr->foot, 4,
					 &end) == 4) ||
			   !print) {
		} else if (!strncmp(buf, "line ", strlen("line "))) {
			printf("line %.2f%s\n", LW, buf + 4);
		} else if (!strncmp(buf, "poly ", strlen("poly "))) {
			sheet_poly(buf + strlen("poly"));
		} else {
			sheet_text(dr, buf);
		}
	}
	if (any) {
		memcpy(dr->frame, closed, sizeof closed);
	}
	rewind(f);
	while (get_line(&buf, &cap, f) > 0) {
		if (drawn_here(dr, buf, path) &&
		    !strncmp(buf, "line ", strlen("line "))) {
			title_line(dr, buf + strlen("line"));
		}
	}
	(void)fclose(f);
	free(buf);
	if (!(paper[0] > 0) || !(room[2] > room[0])) {
		sch_die("%s: no paper or room", path);
	}
	free(path);
}

// Writes the circle d, its center at c, as a line.
static void circle(const struct draw *dr, const struct sch_draw *d,
		   const double *c)
{
	double r = d->xy[2];
	double *xy = sch_alloc(2 * (size_t)(CIRCLE_STEPS + 1) * sizeof *xy);

	for (int k = 0; k <= CIRCLE_STEPS; k++) {
		size_t i = (size_t)k;

		xy[2 * i] = c[0] + r * cos(2 * PI * k / CIRCLE_STEPS);
		xy[(2 * i) + 1] = c[1] + r * sin(2 * PI * k / CIRCLE_STEPS);
	}
	printf("line %.3f", d->w * dr->sc);
	points(dr, xy, CIRCLE_STEPS + 1);
	free(xy);
}

// The points of the drawing d of part q, turned and placed as the part,
// into xy.
static void symbol_points(const struct sch_part *q, const struct sch_draw *d,
			  size_t np, double *xy)
{
	double c = (double)(q->rot == 0) - (double)(q->rot == 2);
	double sn = (double)(q->rot == 1) - (double)(q->rot == 3);

	for (size_t k = 0; k < np; k++) {
		double x = q->mirror ? -d->xy[2 * k] : d->xy[2 * k];
		double y = d->xy[(2 * k) + 1];

		xy[2 * k] = q->x * GRID + x * c - y * sn;
		xy[(2 * k) + 1] = q->y * GRID + x * sn + y * c;
	}
}

// Writes the records of a part's shape, turned and placed as the part.
static void symbol(const struct draw *dr, const struct sch_part *q)
{
	const struct sch_shape *sh = q->dev->shape;

	for (size_t i = 0; i < sh->ndraw; i++) {
		const struct sch_draw *d = &sh->draw[i];
		size_t np = d->kind >= SCH_CIRCLE ? 1 : d->n / 2;
		double *xy = sch_alloc(2 * (np + 1) * sizeof *xy);

		if ((d->when == 1 && !q->flip) || (d->when == 2 && q->flip)) {
			free(xy);
			continue;
		}
		symbol_points(q, d, np, xy);
		if (d->kind == SCH_LINE || d->kind == SCH_LOOP) {
			if (d->kind == SCH_LOOP) {
				xy[2 * np] = xy[0];
				xy[(2 * np) + 1] = xy[1];
				np++;
			}
			printf("line %.3f", d->w * dr->sc);
			points(dr, xy, np);
		} else if (d->kind == SCH_FILL || d->kind == SCH_BLANK) {
			printf("%spoly", d->kind == SCH_BLANK ? "clear\n" : "");
			points(dr, xy, np);
			if (d->kind == SCH_BLANK) {
				printf("dark\n");
			}
		} else if (d->kind == SCH_DISK) {
			printf("disk %.3f %.3f %.3f\n",
			       dr->ox + (xy[0] * dr->sc),
			       dr->oy + (xy[1] * dr->sc), d->xy[2] * dr->sc);
		} else {
			circle(dr, d, xy);
		}
		free(xy);
	}
}

// The text of a field: from the source, or made.
static const char *field(struct draw *dr, const char *name)
{
	for (size_t i = 0; i < dr->sch.nfield; i++) {
		if (strcmp(dr->sch.field[i][0], name) == 0) {
			return dr->sch.field[i][1];
		}
	}
	if (strcmp(name, "Title") == 0) {
		return dr->sch.name;
	}
	if (strcmp(name, "Page") == 0) {
		static char page[PAGE_LEN];

		(void)snprintf(page, sizeof page, "%d", dr->sch.page);
		return page;
	}
	if (strcmp(name, "Pages") == 0) {
		static char pages[PAGE_LEN];

		(void)snprintf(pages, sizeof pages, "%zu", dr->sch.npages);
		return pages;
	}
	if (strcmp(name, "File") == 0) {
		const char *base = strrchr(dr->sch.file, '/');

		return base ? base + 1 : dr->sch.file;
	}
	return "";
}

// Whether part i, or wire i, is of the row at the bottom: a part placed
// there or its flag, or a wire wholly under the top of the row when it
// was found.
static int in_row(const struct draw *dr, int wire, size_t i)
{
	int in = dr->row_top > ROW_FLOOR;

	return in && (wire ? dr->polys[i].row : dr->sch.part[i].bottom);
}

enum { MARGIN_X = 3, MARGIN_Y = 2 }; // Round the drawing, in grid units.
// Between a block in a corner of the sheet and the frame, in grid units.
enum { CORNER_GAP = 2 };

// The corner of the block wire i is of (find_corner), or 0.
static int wire_corner(const struct draw *dr, size_t i)
{
	return i < dr->nwire_corner ? dr->wire_corner[i] : 0;
}

// Whether part i, or wire i, is of a block in a corner of the room of
// the sheet, which moves there apart from the rest (corner_stand).
static int in_corner(const struct draw *dr, int wire, size_t i)
{
	return !dr->corner_held &&
	       (wire ? wire_corner(dr, i) : dr->sch.part[i].corner) != 0;
}

// The extent of the drawing in grid units, the row at the bottom and
// the blocks in the corners left out.
static void extent(struct draw *dr, double e[4])
{
	e[0] = e[1] = FAR_GRID;
	e[2] = e[3] = -FAR_GRID;
	for (size_t i = 0; i < dr->sch.npart; i++) {
		double b[4];

		if (in_row(dr, 0, i) || in_corner(dr, 0, i)) {
			continue;
		}
		sch_box(&dr->sch.part[i], b);
		e[0] = fmin(e[0], b[0]);
		e[1] = fmin(e[1], b[1]);
		e[2] = fmax(e[2], b[2]);
		e[3] = fmax(e[3], b[3]);
		if (dr->labels[i].nline) {
			e[0] = fmin(e[0], dr->labels[i].x / GRID);
			e[1] = fmin(e[1], dr->labels[i].y / GRID);
			e[2] = fmax(e[2],
				    (dr->labels[i].x + dr->labels[i].w) / GRID);
			e[3] = fmax(e[3],
				    (dr->labels[i].y + dr->labels[i].h) / GRID);
		}
	}
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		double b[4];

		if (!in_row(dr, 0, dr->sch.netname[n].part) &&
		    !in_corner(dr, 0, dr->sch.netname[n].part) &&
		    name_box(dr, n, b)) {
			for (int k = 0; k < 4; k++) {
				e[k] = k < 2 ? fmin(e[k], b[k] / GRID) :
					       fmax(e[k], b[k] / GRID);
			}
		}
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		for (size_t j = 0; !in_row(dr, 1, i) && !in_corner(dr, 1, i) &&
				   j < dr->polys[i].n;
		     j++) {
			e[0] = fmin(e[0], dr->polys[i].xy[2 * j]);
			e[1] = fmin(e[1], dr->polys[i].xy[(2 * j) + 1]);
			e[2] = fmax(e[2], dr->polys[i].xy[2 * j]);
			e[3] = fmax(e[3], dr->polys[i].xy[(2 * j) + 1]);
		}
	}
	e[0] -= MARGIN_X;
	e[2] += MARGIN_X;
	e[1] -= MARGIN_Y;
	e[3] += MARGIN_Y;
}

// The text of a flag: the name of its net beyond its end; of a port,
// its name and each piece of its list of pages a text of its own (BUF,
// (, 1, ",", 2, )), so a reader finds where each page number stands.
// Whether a wire of its net runs on under the name of flag q, all the
// way its line would: the line is the wire's.
static int wire_under(struct draw *dr, const struct sch_part *q)
{
	struct sch_at at = sch_pin_at(q, 0);
	int out = (at.dir + 2) % 4;
	int run = under_units(q);
	int net = net_of(dr, (size_t)(q - dr->sch.part), 0);

	for (size_t i = 0; run && i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		if ((int)p->net == net &&
		    on_poly(p, at.x + way_dx[out], at.y + way_dy[out]) &&
		    on_poly(p, at.x + (way_dx[out] * run),
			    at.y + (way_dy[out] * run))) {
			return 1;
		}
	}
	return 0;
}

static void flag_text(struct draw *dr, const struct sch_part *q)
{
	double b[4];
	struct text_at ta = { NAN, NAN, 0, 0 };
	int n = 1;
	size_t len = strlen(q->name);
	struct run r[RUNS_MOST];
	char piece[RUNS_MOST][PIECE_LEN];
	const char *t = q->text + (strncmp(q->text, q->name, len) ? 0 : len);

	if (!flag_box(dr, q, b, &ta)) {
		return;
	}
	if (underlines(q, b) && !wire_under(dr, q)) {
		printf("line %.3f %.3f %.3f %.3f %.3f\n", LW * dr->sc,
		       dr->ox + (b[0] * dr->sc), dr->oy + (b[1] * dr->sc),
		       dr->ox + (b[2] * dr->sc), dr->oy + (b[3] * dr->sc));
	}
	r[0].s = q->name;
	r[0].size = FLAG_TEXT;
	if (t == q->text) {
		r[0].s = q->text;
		t = "";
	}
	while (*t && n < RUNS_MOST) {
		size_t k = isdigit((unsigned char)*t) ?
				   strspn(t, "0123456789") :
				   1;

		k = k < sizeof piece[0] ? k : sizeof piece[0] - 1;
		memcpy(piece[n], t, k);
		piece[n][k] = 0;
		r[n] = r[0];
		r[n].s = piece[n];
		n++;
		t += k;
	}
	text_runs(dr, r, n, ta);
}

// The pin numbers of a part with a pin table, or of a shape that
// numbers its pins, by its leads.
static void pin_numbers(const struct draw *dr, const struct sch_part *q)
{
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct text_at ta = { NAN, NAN, 0, 0 };
		struct run r = { q->dev->pnum[p], PINNUM };

		if (pin_number_at(q, p, &ta)) {
			text_runs(dr, &r, 1, ta);
		}
	}
}

// The pin names of a shape that names its pins, in its box: flat, or
// turned to read upward, from the lower left corner of each one's box.
static void pin_names(const struct draw *dr, const struct sch_part *q)
{
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		int d = sch_pin_at(q, p).dir;
		int up = d == SCH_U || d == SCH_D;
		double b[4];

		if (pin_name_box(q, p, b)) {
			printf("text %.3f %d 0 %.3f %.3f %s\n", PINNUM * dr->sc,
			       up ? TURN : 0, dr->ox + (b[up ? 2 : 0] * dr->sc),
			       dr->oy + (b[1] * dr->sc),
			       q->dev->shape->pin[p].name);
		}
	}
}

// Where each pin of a part meets its wire, by its designator and number
// (pin R401.2 X Y), or a flag's, by its net and whether it is a port of
// the sheet, a label, or a global (a ground, a supply, a global): flag
// GND X Y global.
static void pin_ends(const struct draw *dr, const struct sch_part *q)
{
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		int x = 0;
		int y = 0;

		{
			struct sch_at pin_at = sch_pin_at(q, p);
			x = pin_at.x;
			y = pin_at.y;
		}
		if (q->dev->shape->flag) {
			const char *fl = q->dev->shape->flag;

			printf("flag %s", q->name);
			printf(" %.3f %.3f %s\n", dr->ox + (x * GRID * dr->sc),
			       dr->oy + (y * GRID * dr->sc),
			       !strcmp(fl, "port") || !strcmp(fl, "label") ?
				       fl :
				       "global");
			continue;
		}
		if (q->dev->shape->drawing) {
			continue; // No part: no pin of the netlist.
		}
		printf("pin %s.%s", q->ref, sch_pnum(q->dev, p));

		printf(" %.3f %.3f\n", dr->ox + (x * GRID * dr->sc),
		       dr->oy + (y * GRID * dr->sc));
	}
}

static int body(struct draw *dr, size_t i, double b[4]);

static int boxes_meet(const double *a, const double *b)
{
	return a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3];
}

// Whether the box b (points of the drawing) meets a wire or a dot.
static int meets_wires(const struct draw *dr, const double b[4])
{
	double c[4];

	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 0; j < p->n; j++) {
			size_t k = j + 1 < p->n ? j + 1 : j;

			c[0] = fmin(p->xy[2 * j], p->xy[2 * k]) * GRID - DOT_R;
			c[1] = fmin(p->xy[(2 * j) + 1], p->xy[(2 * k) + 1]) *
				       GRID -
			       DOT_R;
			c[2] = fmax(p->xy[2 * j], p->xy[2 * k]) * GRID + DOT_R;
			c[3] = fmax(p->xy[(2 * j) + 1], p->xy[(2 * k) + 1]) *
				       GRID +
			       DOT_R;
			if (boxes_meet(b, c)) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the box b meets part i: its body, its flag's text, its label,
// its pin numbers or its pin names.
static int meets_part(struct draw *dr, size_t i, const double b[4])
{
	const struct sch_part *q = &dr->sch.part[i];
	const struct label *l = &dr->labels[i];
	struct text_at ta = { NAN, NAN, 0, 0 };
	double c[4];

	body(dr, i, c);
	if (boxes_meet(b, c)) {
		return 1;
	}
	if (q->dev->shape->flag && flag_box(dr, q, c, &ta) &&
	    boxes_meet(b, c)) {
		return 1;
	}
	if (l->nline) {
		const double t[4] = { l->x, l->y, l->x + l->w, l->y + l->h };

		if (boxes_meet(b, t)) {
			return 1;
		}
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		if ((pin_number_box(q, p, c) && boxes_meet(b, c)) ||
		    (pin_name_box(q, p, c) && boxes_meet(b, c))) {
			return 1;
		}
	}
	return 0;
}

// A row of note boxes being placed: the room, the box of the group, the
// first box of the row among those placed, the boxes, and their side.
struct note_row {
	const double *r;
	double e[4];
	size_t first, n;
	double side;
	int foot; // Whether all the group's parts stand in the row at the foot.
	int way; // The side a badge statement says (SCH_R ...), or -1.
};

// Whether a note's box of the row nr, in points of the drawing, is
// clear of all that is drawn, room apart, and inside the room of the
// row (in points of the drawing), or the foot of the sheet if its
// group stands there, and off the title block (and off the foot if its
// group does not stand there): the wires and dots, the bodies of the parts and
// the flags, all their text, and the other notes' boxes; the boxes of
// its own row, which stand side by side, a point apart whatever the
// room.
static int note_clear(struct draw *dr, const double nb[4],
		      const struct note_row *nr, double room)
{
	const double *r = nr->r;
	int foot = nr->foot;
	double b[4] = { nb[0] - room, nb[1] - room, nb[2] + room,
			nb[3] + room };
	const double own[4] = { nb[0] - NOTE_ROOM, nb[1] - NOTE_ROOM,
				nb[2] + NOTE_ROOM, nb[3] + NOTE_ROOM };
	// The foot of the sheet, in points of the drawing: the row's room.
	const double f[4] = { (dr->foot[0] - dr->ox) / dr->sc,
			      (dr->foot[1] - dr->oy) / dr->sc,
			      (dr->foot[2] - dr->ox) / dr->sc,
			      (dr->foot[3] - dr->oy) / dr->sc };
	const double t[4] = { (dr->title[0] - dr->ox) / dr->sc,
			      (dr->title[1] - dr->oy) / dr->sc,
			      (dr->title[2] - dr->ox) / dr->sc,
			      (dr->title[3] - dr->oy) / dr->sc };

	if (boxes_meet(nb, t) ||
	    (!foot && dr->foot[2] > dr->foot[0] && boxes_meet(nb, f))) {
		return 0;
	}
	if ((nb[0] < r[0] || nb[1] < r[1] || nb[2] > r[2] || nb[3] > r[3]) &&
	    (!foot || nb[0] < f[0] || nb[1] < f[1] || nb[2] > f[2] ||
	     nb[3] > f[3])) {
		return 0;
	}
	if (meets_wires(dr, b)) {
		return 0;
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		if (meets_part(dr, i, b)) {
			return 0;
		}
	}
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		double c[4];

		if (name_box(dr, n, c) && boxes_meet(b, c)) {
			return 0;
		}
	}
	for (size_t i = 0; i < dr->nnote_box; i++) {
		if (boxes_meet(i < nr->first ? b : own, dr->note_box[i])) {
			return 0;
		}
	}
	return 1;
}

// Whether the group h of a note is g (both NULL outside any group).
static int same_group(const char *g, const char *h)
{
	if (g) {
		return h && !strcmp(g, h);
	}
	return !h;
}

// Widens the box e to the body of the part of the name, if it is on
// the page.
static void add_body(struct draw *dr, const char *name, double e[4])
{
	double c[4];

	for (size_t k = 0; k < dr->sch.npart; k++) {
		if (!strcmp(dr->sch.part[k].name, name) && body(dr, k, c)) {
			e[0] = fmin(e[0], c[0]);
			e[1] = fmin(e[1], c[1]);
			e[2] = fmax(e[2], c[2]);
			e[3] = fmax(e[3], c[3]);
		}
	}
}

// The box of the bodies of the parts of group g (of all parts for NULL)
// into e; of a group with no part of its own, of the parts its about
// statements name; of a group with a badge statement that names parts,
// bd, of those parts alone; the middle of the room r if none.
static void group_box(struct draw *dr, const char *g, const double r[4],
		      double e[4], const struct sch_badge *bd)
{
	size_t gl = g ? strlen(g) : 0;
	double c[4];
	int got = 0;

	e[0] = e[1] = BEST_NONE;
	e[2] = e[3] = -BEST_NONE;
	for (size_t k = 0; bd && k < bd->npart; k++) {
		add_body(dr, bd->part[k], e);
	}
	got = e[2] >= e[0];
	for (size_t k = 0; !got && k < dr->sch.npart; k++) {
		if (dr->sch.part[k].dev->shape->flag ||
		    (g && (strncmp(dr->sch.part[k].name, g, gl) != 0 ||
			   dr->sch.part[k].name[gl] != '.'))) {
			continue;
		}
		body(dr, k, c);
		e[0] = fmin(e[0], c[0]);
		e[1] = fmin(e[1], c[1]);
		e[2] = fmax(e[2], c[2]);
		e[3] = fmax(e[3], c[3]);
	}
	got = e[2] >= e[0];
	for (size_t i = 0; g && !got && i < dr->sch.nabout; i++) {
		if (!strcmp(dr->sch.about[i].group, g)) {
			add_body(dr, dr->sch.about[i].part, e);
		}
	}
	if (e[2] < e[0]) {
		e[0] = e[2] = (r[0] + r[2]) / 2;
		e[1] = e[3] = (r[1] + r[3]) / 2;
	}
}

// Whether group g has parts, and all of them stand in the row at the
// bottom.
static int all_in_row(const struct draw *dr, const char *g)
{
	size_t gl = g ? strlen(g) : 0;
	int any = 0;

	for (size_t k = 0; g && k < dr->sch.npart; k++) {
		if (dr->sch.part[k].dev->shape->flag ||
		    strncmp(dr->sch.part[k].name, g, gl) != 0 ||
		    dr->sch.part[k].name[gl] != '.') {
			continue;
		}
		if (!in_row(dr, 0, k)) {
			return 0;
		}
		any = 1;
	}
	return any;
}

// A corner of the box of a group, k, and the steps out along its
// diagonal; or ABOVE, half a unit over the top of the box, from as far
// left of its left end, and the steps to the right from there.
enum { ABOVE = 4 };
struct corner {
	int k, step;
};

// Places the row of note boxes at the corner co of its group's box;
// returns whether all are clear there, room apart.
static int row_at(struct draw *dr, const struct note_row *nr, struct corner co,
		  double room)
{
	int k = co.k;
	int step = co.step;
	int right = k % 2;
	int up = k < 2;
	double side = nr->side;
	double d = step * GRID / 2;
	double x = right ? nr->e[2] + d : nr->e[0] - d - side;
	double y = up ? nr->e[3] + d : nr->e[1] - d - side;
	int ok = 1;

	if (k == ABOVE) {
		x = nr->e[0] - side - (GRID / 2) + d;
		y = nr->e[3] + (GRID / 2);
		right = 1;
	}

	dr->nnote_box = nr->first;
	for (size_t m = 0; ok && m < nr->n; m++) {
		double bx = x + ((right ? 1 : -1) * (double)m * (side + 2));
		double *nb = dr->note_box[dr->nnote_box];

		nb[0] = bx;
		nb[1] = y;
		nb[2] = bx + side;
		nb[3] = y + side;
		ok = note_clear(dr, nb, nr, room);
		dr->nnote_box += ok ? 1 : 0;
	}
	return ok;
}

// Places the row of note boxes beside the box of its group on the side
// its badge statement says, step half units of the grid out from where
// they are NOTE_ROOM off the box: stacked along that side, 2 apart, the
// stack centered on the box across the way, the first note on top or
// at the left.  Returns whether all are clear there.
static int row_beside(struct draw *dr, const struct note_row *nr, int step)
{
	const double *e = nr->e;
	double side = nr->side;
	double len = ((double)nr->n * (side + 2)) - 2;
	double d = NOTE_ROOM + (step * GRID / 2);
	int flat = nr->way == SCH_U || nr->way == SCH_D; // A row, not a pile.
	double x = flat		    ? ((e[0] + e[2]) / 2) - (len / 2) :
		   nr->way == SCH_R ? e[2] + d :
				      e[0] - d - side;
	double y = !flat	    ? ((e[1] + e[3]) / 2) + (len / 2) - side :
		   nr->way == SCH_U ? e[3] + d :
				      e[1] - d - side;
	int ok = 1;

	dr->nnote_box = nr->first;
	for (size_t m = 0; ok && m < nr->n; m++) {
		double *nb = dr->note_box[dr->nnote_box];

		nb[0] = x + (flat ? (double)m * (side + 2) : 0);
		nb[1] = y - (flat ? 0 : (double)m * (side + 2));
		nb[2] = nb[0] + side;
		nb[3] = nb[1] + side;
		ok = note_clear(dr, nb, nr, NOTE_ROOM);
		dr->nnote_box += ok ? 1 : 0;
	}
	return ok;
}

// Places the row of note boxes: each corner in turn, a step further out
// each round: the upper left, the upper right, the lower left, the
// lower right, the row going out from the box.  In a first pass a
// place is taken only with NOTE_WIDE of room round the row, so a side
// with free room is taken before a tight spot, and no farther out than
// NOTE_WIDE_STEPS, so the row stays by its group; if no place has
// that, a second pass takes the first with NOTE_ROOM.  Of a group whose parts
// all stand in the row at the foot, the one place is above its parts
// at their left end: off the upper left corner, a step further right
// each round, with NOTE_ROOM alone, so the badges of such groups stand
// alike.
// Returns 0 if there is no room.
static int place_row(struct draw *dr, const struct note_row *nr)
{
	static const double rooms[2] = { NOTE_WIDE, NOTE_ROOM };
	static const int steps[2] = { NOTE_WIDE_STEPS, NOTE_STEPS };

	for (int step = 0; nr->way >= 0 && step < NOTE_STEPS; step++) {
		if (row_beside(dr, nr, step)) {
			return 1;
		}
	}
	if (nr->way >= 0) {
		return 0;
	}
	for (int pass = nr->foot ? 1 : 0; pass < 2; pass++) {
		for (int step = 0; step < steps[pass]; step++) {
			for (int k = nr->foot ? ABOVE : 0;
			     k < (nr->foot ? ABOVE + 1 : 4); k++) {
				if (row_at(dr, nr, (struct corner){ k, step },
					   rooms[pass])) {
					return 1;
				}
			}
		}
	}
	return 0;
}

// Tells that the notes of group g from note i on have no room, and
// marks them done.
static void no_room(const struct draw *dr, size_t i, const char *g, char *done)
{
	for (size_t j = i; j < dr->sch.nnote; j++) {
		if (!done[j] && same_group(g, dr->sch.note[j].group)) {
			done[j] = 1;
			(void)fprintf(stderr,
				      "%s:%d: warning: no room for the "
				      "note box of %s\n",
				      dr->sch.file, dr->sch.note[j].line,
				      g ? g : "-");
		}
	}
}

// Writes an about record for each group with about statements: about
// GROUP PART..., the parts outside it that its notes speak of.
static void about_records(const struct draw *dr)
{
	for (size_t i = 0; i < dr->sch.nabout; i++) {
		const char *g = dr->sch.about[i].group;
		int first = 1;

		for (size_t j = 0; j < i && first; j++) {
			first = strcmp(dr->sch.about[j].group, g) != 0;
		}
		if (!first) {
			continue;
		}
		printf("about %s", g);
		for (size_t j = i; j < dr->sch.nabout; j++) {
			if (!strcmp(dr->sch.about[j].group, g)) {
				printf(" %s", dr->sch.about[j].part);
			}
		}
		printf("\n");
	}
}

// Writes the note records of the notes of group g from note i on, at
// the boxes from first on, the notes for the reader first and then the
// layout notes (layout records), and marks them done.
static void put_notes(struct draw *dr, size_t i, size_t first, char *done)
{
	const char *g = dr->sch.note[i].group;
	size_t m = first;

	for (int lay = 0; lay < 2; lay++) {
		for (size_t j = i; j < dr->sch.nnote; j++) {
			const double *nb = NULL;

			if (done[j] || !same_group(g, dr->sch.note[j].group) ||
			    dr->sch.note[j].layout != lay) {
				continue;
			}
			done[j] = 1;
			dr->note_of[m] = j;
			nb = dr->note_box[m++];
			printf("%s %.3f %.3f %s %s\n", lay ? "layout" : "note",
			       dr->ox + ((nb[0] + nb[2]) / 2 * dr->sc),
			       dr->oy + ((nb[1] + nb[3]) / 2 * dr->sc),
			       g ? g : "-", dr->sch.note[j].text);
		}
	}
}

// Writes a note record for each note of the page (a layout record for
// a layout note), its box placed by its group: at a corner of the box of the bodies of the group's parts (of
// all parts, for a note outside any group), stepped out along the
// diagonal until it is clear of all the drawing, the frame and the
// title block (the room, in points of the page); the notes of one group
// side by side.  The record gives the box's center; it is NOTE_BOX
// units square, for the viewers alone.  A group's notes without room
// are left out of the view.
static void write_notes(struct draw *dr, const double room[4])
{
	const double r[4] = { (room[0] - dr->ox) / dr->sc,
			      (room[1] - dr->oy) / dr->sc,
			      (room[2] - dr->ox) / dr->sc,
			      (room[3] - dr->oy) / dr->sc };
	char *done = sch_alloc(dr->sch.nnote + 1);

	dr->nnote_box = 0;
	dr->note_box = sch_alloc((dr->sch.nnote + 1) * sizeof *dr->note_box);
	dr->note_of = sch_alloc((dr->sch.nnote + 1) * sizeof *dr->note_of);
	for (size_t i = 0; i < dr->sch.nnote; i++) {
		const char *g = dr->sch.note[i].group;
		struct note_row nr = { r, { 0, 0, 0, 0 },    dr->nnote_box,
				       0, NOTE_BOX / dr->sc, 0,
				       -1 };
		const struct sch_badge *bd = NULL;

		if (done[i]) {
			continue;
		}
		for (size_t j = 0; g && j < dr->sch.nbadge; j++) {
			if (!strcmp(dr->sch.badge[j].group, g)) {
				bd = &dr->sch.badge[j];
				nr.way = bd->way;
			}
		}
		group_box(dr, g, r, nr.e, bd);
		nr.foot = all_in_row(dr, g);
		for (size_t j = i; j < dr->sch.nnote; j++) {
			nr.n += !done[j] &&
				same_group(g, dr->sch.note[j].group);
		}
		if (!place_row(dr, &nr)) {
			dr->nnote_box = nr.first;
			no_room(dr, i, g, done);
			continue;
		}
		put_notes(dr, i, nr.first, done);
	}
	free(done);
	about_records(dr);
}

// The box of the bodies and labels of the parts of group g, and of the
// flags they stand on, in points of the drawing, into e: the labels
// where they stand, or before they are placed (said), on their side.
static void title_group_box(struct draw *dr, const char *g, int said,
			    double e[4])
{
	size_t len = strlen(g);

	e[0] = e[1] = BEST_NONE;
	e[2] = e[3] = -BEST_NONE;
	for (size_t k = 0; k < dr->sch.npart; k++) {
		const struct sch_part *q = &dr->sch.part[k];
		const struct sch_part *o = q->dev->shape->flag && q->hung >= 0 ?
						   &dr->sch.part[q->hung] :
						   q;
		const struct label *l = &dr->labels[k];
		struct label_try lt = { q->side, 0, 0 };
		struct text_at ta;
		double c[4];

		if ((q->dev->shape->flag && q->hung < 0) ||
		    strncmp(o->name, g, len) != 0 || o->name[len] != '.' ||
		    in_row(dr, 0, (size_t)(o - dr->sch.part))) {
			continue;
		}
		sch_box(q, c);
		e[0] = fmin(e[0], c[0] * GRID);
		e[1] = fmin(e[1], c[1] * GRID);
		e[2] = fmax(e[2], c[2] * GRID);
		e[3] = fmax(e[3], c[3] * GRID);
		if (l->nline) {
			double xy[2] = { l->x, l->y };

			if (said) {
				label_spot(dr, q, &lt, xy);
			}
			e[0] = fmin(e[0], xy[0]);
			e[1] = fmin(e[1], xy[1]);
			e[2] = fmax(e[2], xy[0] + l->w);
			e[3] = fmax(e[3], xy[1] + l->h);
		}
		if (q->dev->shape->flag && flag_box(dr, q, c, &ta)) {
			e[0] = fmin(e[0], c[0]);
			e[1] = fmin(e[1], c[1]);
			e[2] = fmax(e[2], c[2]);
			e[3] = fmax(e[3], c[3]);
		}
	}
}

// The box of the title of text statement t, in points of the drawing,
// step half units past TITLE_GAP out from the box of its group's parts
// (title_group_box, said as there), on the side its badge statement
// says, else above, centred on it, and slid slide half units along it,
// into b; returns that side, SCH_R ..., or -1 if slid past an end of
// the box.
static int title_spot(struct draw *dr, const struct sch_text *t, int said,
		      int step, int slide, double b[4])
{
	double e[4];
	double w = sch_text_width(t->text, TEXT);
	double h = TEXT + DESCENT;
	double d = (TITLE_GAP * GRID) + (step * GRID / 2);
	int way = SCH_U;
	int flat = 0;

	for (size_t j = 0; j < dr->sch.nbadge; j++) {
		if (!strcmp(dr->sch.badge[j].group, t->group)) {
			way = dr->sch.badge[j].way;
		}
	}
	flat = way == SCH_U || way == SCH_D;
	title_group_box(dr, t->group, said, e);
	b[0] = flat	    ? (e[0] + e[2] - w) / 2 :
	       way == SCH_R ? e[2] + d :
			      e[0] - d - w;
	b[1] = !flat	    ? (e[1] + e[3] - h) / 2 :
	       way == SCH_U ? e[3] + d :
			      e[1] - d - h;
	b[0 + !flat] += slide * GRID / 2;
	b[2] = b[0] + w;
	b[3] = b[1] + h;
	// Slid off its group's span, it is no place.
	if (slide && (b[!flat] < e[!flat] || b[2 + !flat] > e[2 + !flat])) {
		return -1;
	}
	return way;
}

static void text_box_edges(struct draw *dr, const double b[4],
			   struct sch_at pt);

// Marks the edges of the grid within the room of the title of each text
// statement of a group, TITLE_LINE further out than where the placing
// kept it first (title_spot), so the router keeps off it and has room
// for a line between it and the group.
static void title_edges(struct draw *dr)
{
	const struct sch_at none = { INT_MIN, INT_MIN, 0 };

	for (size_t i = 0; i < dr->sch.ntext; i++) {
		double b[4];

		(void)title_spot(dr, &dr->sch.text[i], 1, TITLE_LINE, 0, b);
		text_box_edges(dr, b, none);
	}
}

// Writes the text of each text statement of a group, its title, by
// the group's parts, where the placing kept it room: TITLE_GAP out from
// the box of their bodies and labels, on the side its badge statement
// says, else above, centred on it, or slid along it a half unit at a
// time within its span, or so a half unit further out, at most
// TITLE_STEPS, where it is clear of all that is drawn, the notes' boxes
// and the titles before it (note_clear); never further, a warning
// telling it.
static void write_titles(struct draw *dr, const double room[4])
{
	const double r[4] = { (room[0] - dr->ox) / dr->sc,
			      (room[1] - dr->oy) / dr->sc,
			      (room[2] - dr->ox) / dr->sc,
			      (room[3] - dr->oy) / dr->sc };
	size_t first = dr->nnote_box;

	dr->note_box = xrealloc(dr->note_box, (dr->nnote_box + dr->sch.ntext +
					       1) * sizeof *dr->note_box);
	for (size_t i = 0; i < dr->sch.ntext; i++) {
		const struct sch_text *t = &dr->sch.text[i];
		struct note_row nr = { r, { 0, 0, 0, 0 }, dr->nnote_box, 1, 0,
				       0, SCH_U };
		int ok = 0;

		title_group_box(dr, t->group, 0, nr.e);
		nr.foot = all_in_row(dr, t->group);
		for (int step = 0; !ok && step <= TITLE_STEPS; step++) {
			int way = 0;

			// From the middle out, while within the span.
			for (int j = 0; !ok && way >= 0; j++) {
				double *b = dr->note_box[dr->nnote_box];

				way = title_spot(
					dr, t, 0, step,
					((j + 1) / 2) * (j % 2 ? 1 : -1), b);
				nr.way = way;
				ok = way >= 0 &&
				     note_clear(dr, b, &nr, NOTE_ROOM);
			}
		}
		if (!ok) {
			(void)fprintf(stderr,
				      "%s:%d: warning: no room for the text "
				      "of %s by its parts\n",
				      dr->sch.file, t->line, t->group);
			continue;
		}
		{
			const double *b = dr->note_box[dr->nnote_box++];

			printf("source %s:%d\n", dr->sch.file, t->line);
			printf("text %.3f 0 1 %.3f %.3f %s\n", TEXT * dr->sc,
			       dr->ox + ((b[0] + b[2]) / 2 * dr->sc),
			       dr->oy + ((b[1] + DESCENT) * dr->sc), t->text);
			printf("source\n");
		}
	}
	// The titles are no notes: the boxes after first are let go.
	dr->nnote_box = first;
}

// Opens the records of the net of the name: net NAME, and the class the
// page gives it, if any.
static void net_record(const struct draw *dr, const char *name)
{
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		if (!strcmp(dr->sch.net[k].name, name) &&
		    dr->sch.net[k].klass) {
			printf("net %s class %s\n", name, dr->sch.net[k].klass);
			return;
		}
	}
	printf("net %s\n", name);
}

// Writes the wires of net k, as lines, opening its records if it has
// any; returns whether it did.
static int net_wires(struct draw *dr, size_t k)
{
	int any = 0;

	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];
		double *xy = NULL;

		if (p->net != k || p->n < 2) {
			continue;
		}
		if (!any) {
			net_record(dr, dr->sch.net[k].name);
			any = 1;
		}
		xy = sch_alloc(2 * p->n * sizeof *xy);
		for (size_t j = 0; j < 2 * p->n; j++) {
			xy[j] = p->xy[j] * GRID;
		}
		printf("line %.3f", LW * dr->sc);
		points(dr, xy, p->n);
		free(xy);
	}
	return any;
}

// An end of a polyline: the polyline and its point.
struct poly_end {
	size_t i, j;
};

// Whether the end pe is an end of a polyline before its own, or the last
// end of it its first.
static int end_told(const struct draw *dr, struct poly_end pe)
{
	size_t i = pe.i;
	size_t j = pe.j;
	const struct poly *p = &dr->polys[i];
	int x = p->xy[2 * j];
	int y = p->xy[(2 * j) + 1];

	for (size_t m = 0; m < i; m++) {
		const struct poly *o = &dr->polys[m];

		if ((o->xy[0] == x && o->xy[1] == y) ||
		    (o->xy[(2 * o->n) - 2] == x &&
		     o->xy[(2 * o->n) - 1] == y)) {
			return 1;
		}
	}
	return j > 0 && p->n > 1 && p->xy[0] == x && p->xy[1] == y;
}

// Whether a junction dot is drawn at the end pe of a polyline: once at
// each point of three arms or more.
static int dot_drawn(struct draw *dr, struct poly_end pe)
{
	const struct poly *p = &dr->polys[pe.i];

	return !end_told(dr, pe) &&
	       dot_at(dr, p->xy[2 * pe.j], p->xy[(2 * pe.j) + 1]);
}

// Writes the junction dots of net k, once each, at the ends of its
// polylines, and where they run across the pin of a part placed across.
static void net_dots(struct draw *dr, size_t k)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];

		for (size_t p = 0; q->across && p < q->dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(q, p);
			int end = 0;

			for (size_t m = 0; m < dr->npolys && !end; m++) {
				const struct poly *o = &dr->polys[m];

				end = (o->xy[0] == at.x && o->xy[1] == at.y) ||
				      (o->xy[(2 * o->n) - 2] == at.x &&
				       o->xy[(2 * o->n) - 1] == at.y);
			}
			if (net_of(dr, i, p) == (int)k && !end &&
			    dot_at(dr, at.x, at.y)) {
				printf("disk %.3f %.3f %.3f\n",
				       dr->ox + (at.x * GRID * dr->sc),
				       dr->oy + (at.y * GRID * dr->sc),
				       DOT_R * dr->sc);
			}
		}
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 0; p->net == k && j < p->n; j += p->n - 1) {
			int x = p->xy[2 * j];
			int y = p->xy[(2 * j) + 1];

			if (dot_drawn(dr, (struct poly_end){ i, j })) {
				printf("disk %.3f %.3f %.3f\n",
				       dr->ox + (x * GRID * dr->sc),
				       dr->oy + (y * GRID * dr->sc),
				       DOT_R * dr->sc);
			}
			if (p->n == 1) {
				break;
			}
		}
	}
}

// The lines of the source, each without the blanks round it: line n is
// text[n - 1].
struct source {
	char **text;
	size_t n;
};

static void read_source(const char *path, struct source *src)
{
	FILE *f = fopen(path, "r");
	char *buf = NULL;
	size_t cap = 0;

	src->text = NULL;
	src->n = 0;
	while (f && get_line(&buf, &cap, f) > 0) {
		char *s = buf + strspn(buf, " \t");
		size_t n = strlen(s);

		while (n && isspace((unsigned char)s[n - 1])) {
			s[--n] = 0;
		}
		src->text = xrealloc((void *)src->text,
				     (src->n + 1) * sizeof *src->text);
		src->text[src->n++] = xstrdup(s);
	}
	free(buf);
	if (f) {
		(void)fclose(f);
	}
}

static void free_source(struct source *src)
{
	for (size_t i = 0; i < src->n; i++) {
		free(src->text[i]);
	}
	free((void *)src->text);
}

// The wires of a net as the points of the grid they pass, in order,
// each joined to its neighbours along them: those of point i are
// adj[first[i]] to adj[first[i + 1]].
struct wire_graph {
	struct gpt *pt;
	size_t npt, *first, *adj;
};

static int gpt_cmp(const void *a, const void *b)
{
	const struct gpt *p = a;
	const struct gpt *q = b;

	return p->x != q->x ? (p->x > q->x) - (p->x < q->x) :
			      (p->y > q->y) - (p->y < q->y);
}

// The index of point (x, y) in g, or npt if no wire passes it.
static size_t gpt_find(const struct wire_graph *g, int x, int y)
{
	struct gpt k = { x, y };
	const struct gpt *at =
		g->npt ? bsearch(&k, g->pt, g->npt, sizeof k, gpt_cmp) : NULL;

	return at ? (size_t)(at - g->pt) : g->npt;
}

// The graph of the wires of net k: a straight piece of wire a step of
// the grid at a time, a slanted one whole.
static void wire_graph(const struct draw *dr, size_t k, struct wire_graph *g)
{
	struct gpt *e = NULL;
	size_t ne = 0;
	size_t *deg = NULL;

	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 0; p->net == k && j + 1 < p->n; j++) {
			struct gpt a = { p->xy[2 * j], p->xy[(2 * j) + 1] };
			struct gpt b = { p->xy[(2 * j) + 2],
					 p->xy[(2 * j) + 3] };
			int dx = (b.x > a.x) - (b.x < a.x);
			int dy = (b.y > a.y) - (b.y < a.y);
			int straight = !dx || !dy;

			while (a.x != b.x || a.y != b.y) {
				struct gpt c =
					straight ? (struct gpt){ a.x + dx,
								 a.y + dy } :
						   b;

				e = xrealloc(e, (ne + 2) * sizeof *e);
				e[ne++] = a;
				e[ne++] = c;
				a = c;
			}
		}
	}
	g->pt = xmalloc((ne + 1) * sizeof *g->pt);
	if (ne) {
		memcpy(g->pt, e, ne * sizeof *e);
		qsort(g->pt, ne, sizeof *g->pt, gpt_cmp);
	}
	g->npt = 0;
	for (size_t i = 0; i < ne; i++) {
		if (!g->npt || gpt_cmp(&g->pt[g->npt - 1], &g->pt[i])) {
			g->pt[g->npt++] = g->pt[i];
		}
	}
	deg = xcalloc(g->npt + 1, sizeof *deg);
	g->first = xcalloc(g->npt + 1, sizeof *g->first);
	g->adj = xmalloc((ne + 1) * sizeof *g->adj);
	for (size_t i = 0; i < ne; i++) {
		deg[gpt_find(g, e[i].x, e[i].y)]++;
	}
	for (size_t i = 0; i < g->npt; i++) {
		g->first[i + 1] = g->first[i] + deg[i];
		deg[i] = g->first[i];
	}
	for (size_t i = 0; i < ne; i += 2) {
		size_t a = gpt_find(g, e[i].x, e[i].y);
		size_t b = gpt_find(g, e[i + 1].x, e[i + 1].y);

		g->adj[deg[a]++] = b;
		g->adj[deg[b]++] = a;
	}
	free(deg);
	free(e);
}

static void free_wire_graph(struct wire_graph *g)
{
	free(g->pt);
	free(g->first);
	free(g->adj);
}

// The corners of the way along the wires of g from from to to, the
// fewest steps, its ends with them, into a new array; their number into
// *n, the first point alone if no way joins them.
static struct gpt *way_corners(const struct wire_graph *g, struct gpt from,
			       struct gpt to, size_t *n)
{
	size_t a = gpt_find(g, from.x, from.y);
	size_t b = gpt_find(g, to.x, to.y);
	size_t *prev = xmalloc((g->npt + 1) * sizeof *prev);
	size_t *queue = xmalloc((g->npt + 1) * sizeof *queue);
	struct gpt *c = xmalloc((g->npt + 2) * sizeof *c);
	size_t head = 0;
	size_t tail = 0;
	struct gpt last = from;

	for (size_t i = 0; i <= g->npt; i++) {
		prev[i] = g->npt;
	}
	if (a < g->npt && b < g->npt) {
		prev[b] = b;
		queue[tail++] = b;
	}
	// From b, so the way back from a runs a to b.
	while (head < tail && prev[a] == g->npt) {
		size_t i = queue[head++];

		for (size_t m = g->first[i]; m < g->first[i + 1]; m++) {
			if (prev[g->adj[m]] == g->npt) {
				prev[g->adj[m]] = i;
				queue[tail++] = g->adj[m];
			}
		}
	}
	*n = 0;
	c[(*n)++] = from;
	for (size_t i = a; a < g->npt && prev[a] != g->npt && i != b;) {
		size_t m = prev[i];
		struct gpt p = g->pt[m];
		struct gpt q = m == b ? p : g->pt[prev[m]];
		long turn = ((long)(p.x - last.x) * (q.y - p.y)) -
			    ((long)(p.y - last.y) * (q.x - p.x));

		if (m == b || turn) {
			c[(*n)++] = p;
			last = p;
		}
		i = m;
	}
	free(prev);
	free(queue);
	return c;
}

// Writes the points of the way along the wires of g from from to to,
// the fewest steps, its corners alone; the first point alone if no way
// joins them.
static void wire_way(const struct draw *dr, const struct wire_graph *g,
		     struct gpt from, struct gpt to)
{
	size_t n = 0;
	struct gpt *c = way_corners(g, from, to, &n);

	printf("path");
	for (size_t i = 0; i < n; i++) {
		printf(" %.3f %.3f", dr->ox + (c[i].x * GRID * dr->sc),
		       dr->oy + (c[i].y * GRID * dr->sc));
	}
	printf("\n");
	free(c);
}

static const char *ref_of(struct draw *dr, size_t k);

// The state of least_turns at (x, y), come the way d, on a grid w wide.
static size_t turn_state(int x, int y, int w, int d)
{
	return (size_t)((((y * w) + x) * 4) + d);
}

// The fewest turns of a path on the grid, nothing in its way, out of
// pin a the way it points and into pin b from the way b points.
static int least_turns(struct sch_at a, struct sch_at b)
{
	int x0 = (a.x < b.x ? a.x : b.x) - 2;
	int y0 = (a.y < b.y ? a.y : b.y) - 2;
	int w = abs(a.x - b.x) + 5;
	int h = abs(a.y - b.y) + 5;
	size_t n = (size_t)w * (size_t)h * 4;
	int *cost = xmalloc(n * sizeof *cost);
	size_t *dq = xmalloc((2 * n + 1) * sizeof *dq);
	size_t head = n;
	size_t tail = n;
	int best = INT_MAX;

	for (size_t i = 0; i < n; i++) {
		cost[i] = INT_MAX;
	}
	// A state: its point and the way it came, (y * w + x) * 4 + d.
	cost[turn_state(a.x - x0, a.y - y0, w, a.dir)] = 0;
	dq[tail++] = turn_state(a.x - x0, a.y - y0, w, a.dir);
	while (head < tail) {
		size_t i = dq[head++];
		int d = (int)(i % 4);
		int x = (int)((i / 4) % (size_t)w);
		int y = (int)((i / 4) / (size_t)w);

		if (x + x0 == b.x && y + y0 == b.y && cost[i] < best &&
		    d == (b.dir + 2) % 4 && (x + x0 != a.x || y + y0 != a.y)) {
			best = cost[i];
		}
		for (int t = 0; t < 4; t++) {
			int nd = (d + t) % 4;
			int nx = x + way_dx[nd];
			int ny = y + way_dy[nd];
			int c = cost[i] + (t != 0);
			size_t j = 0;

			if (t == 2 || nx < 0 || ny < 0 || nx >= w || ny >= h) {
				continue;
			}
			j = turn_state(nx, ny, w, nd);
			if (c < cost[j]) {
				cost[j] = c;
				// A turn goes to the back, a step on to the
				// front (a 0-1 search).
				if (t) {
					dq[tail++] = j;
				} else {
					dq[--head] = j;
				}
			}
		}
	}
	free(cost);
	free(dq);
	return best;
}

// Warns of each wire said straight that, as drawn, leaves either of its
// pins off the way the pin points, or turns more than the fewest turns
// a path between them may (least_turns).
static void look_said_straight(struct draw *dr)
{
	for (size_t h = 0; h < dr->sch.nhint; h++) {
		const struct sch_hint *hn = &dr->sch.hint[h];
		int k = net_of(dr, hn->part[0], hn->pin[0]);
		struct sch_at at[2];
		struct wire_graph g = { NULL, 0, NULL, NULL };
		struct gpt *c = NULL;
		size_t n = 0;
		int off = -1;

		if (hn->line <= 0 || !hn->straight || k < 0) {
			continue;
		}
		for (int e = 0; e < 2; e++) {
			at[e] = sch_pin_at(&dr->sch.part[hn->part[e]],
					   hn->pin[e]);
		}
		wire_graph(dr, (size_t)k, &g);
		c = way_corners(&g, (struct gpt){ at[0].x, at[0].y },
				(struct gpt){ at[1].x, at[1].y }, &n);
		for (int e = 0; n >= 2 && off < 0 && e < 2; e++) {
			struct gpt p = c[e ? n - 1 : 0];
			struct gpt q = c[e ? n - 2 : 1];

			if ((q.x - p.x) * way_dx[at[e].dir] <= 0 &&
			    (q.y - p.y) * way_dy[at[e].dir] <= 0) {
				off = e;
			}
		}
		if (n >= 2 &&
		    (off >= 0 || (int)n - 2 > least_turns(at[0], at[1]))) {
			char pin[2][NAME_LEN];

			for (int e = 0; e < 2; e++) {
				(void)snprintf(
					pin[e], sizeof pin[e], "%s.%s",
					ref_of(dr, hn->part[e]),
					sch_pnum(dr->sch.part[hn->part[e]].dev,
						 hn->pin[e]));
			}
			if (off >= 0) {
				sch_warn("%s:%d: warning: page %d: the wire "
					 "said straight from %s to %s leaves "
					 "%s off the way it points",
					 dr->sch.file, hn->line, dr->sch.page,
					 pin[0], pin[1], pin[off]);
			} else {
				sch_warn("%s:%d: warning: page %d: the wire "
					 "said straight from %s to %s turns "
					 "%zu times",
					 dr->sch.file, hn->line, dr->sch.page,
					 pin[0], pin[1], n - 2);
			}
		}
		free(c);
		free_wire_graph(&g);
	}
}

// The name of pin p of part q as a wire's end: REF.PIN, a flag as its
// kind and net (global:GND, port:IN, label:CLK), a drawing -.
static void end_name(const struct sch_part *q, size_t p, char *s, size_t n)
{
	const char *fl = q->dev->shape->flag;

	if (fl) {
		(void)snprintf(s, n, "%s:%s",
			       !strcmp(fl, "port") || !strcmp(fl, "label") ?
				       fl :
				       "global",
			       q->name);
	} else if (q->dev->shape->drawing || !q->ref) {
		(void)snprintf(s, n, "-");
	} else {
		(void)snprintf(s, n, "%s.%s", q->ref, sch_pnum(q->dev, p));
	}
}

// Writes the wire of each join of net k: wire FILE:LINE END END TEXT,
// a flag's end second, then path X Y ... along the wires from the first
// end to the second; opens the net's records first if open is 0.
// Returns whether they are open.
static int net_joins(struct draw *dr, size_t k, const struct source *src,
		     int open)
{
	struct wire_graph g = { NULL, 0, NULL, NULL };
	int made = 0;

	for (size_t j = 0; j < dr->sch.njoin; j++) {
		const struct sch_join *jn = &dr->sch.join[j];
		int s = dr->sch.part[jn->part[0]].dev->shape->flag != NULL;
		const struct sch_part *q[2] = { &dr->sch.part[jn->part[s]],
						&dr->sch.part[jn->part[1 - s]] };
		const size_t pin[2] = { jn->pin[s], jn->pin[1 - s] };
		int n = net_of(dr, jn->part[0], jn->pin[0]);
		const struct sch_at at[2] = { sch_pin_at(q[0], pin[0]),
					      sch_pin_at(q[1], pin[1]) };
		char end[2][NAME_LEN];

		n = n < 0 ? net_of(dr, jn->part[1], jn->pin[1]) : n;
		if (n < 0 || (size_t)n != k) {
			continue;
		}
		if (!open) {
			net_record(dr, dr->sch.net[k].name);
			open = 1;
		}
		if (!made) {
			wire_graph(dr, k, &g);
			made = 1;
		}
		end_name(q[0], pin[0], end[0], sizeof end[0]);
		end_name(q[1], pin[1], end[1], sizeof end[1]);
		printf("wire %s:%d %s %s %s\n", dr->sch.file, jn->line, end[0],
		       end[1],
		       jn->line > 0 && (size_t)jn->line <= src->n ?
			       src->text[jn->line - 1] :
			       "");
		wire_way(dr, &g, (struct gpt){ at[0].x, at[0].y },
			 (struct gpt){ at[1].x, at[1].y });
	}
	if (made) {
		free_wire_graph(&g);
	}
	return open;
}

static double body_weight(const struct sch_shape *s);
#define DNP_WEIGHT 0.75 // The weight of a cross of no body's, in points.
#define BODY_EPS 1e-6 // Points closer than this to a box are in it.
enum { CROSS_ENDS = 4 }; // The ends of a cross's two diagonals.

// Grows the extent e (x0 y0 x1 y1) of a body, its box bx in points, by
// the point (x, y) of a drawing if it lies in the box.
static void body_extent(const double bx[4], double x, double y, double e[4])
{
	if (x < bx[0] - BODY_EPS || x > bx[2] + BODY_EPS ||
	    y < bx[1] - BODY_EPS || y > bx[3] + BODY_EPS) {
		return;
	}
	e[0] = fmin(e[0], x);
	e[1] = fmin(e[1], y);
	e[2] = fmax(e[2], x);
	e[3] = fmax(e[3], y);
}

// Writes the cross over the body of part q not fitted (dnp): the two
// diagonals of its box, cut along an axis its leads run on to the extent
// of the shape's drawing inside the box (a two-pin part's box reaches
// past its body along its leads); at the weight of its block outline, or
// DNP_WEIGHT.
static void dnp_cross(const struct draw *dr, const struct sch_part *q)
{
	const struct sch_shape *sh = q->dev->shape;
	double bx[4];
	double e[4] = { HUGE_VAL, HUGE_VAL, -HUGE_VAL, -HUGE_VAL };
	double w = body_weight(sh);
	// The ends of the diagonals, x0 y0 to x1 y1 and x0 y1 to x1 y0, as
	// indices of e.
	static const int end[CROSS_ENDS][2] = {
		{ 0, 1 }, { 2, 3 }, { 0, 3 }, { 2, 1 }
	};
	double c[2 * CROSS_ENDS];
	double xy[2 * CROSS_ENDS];
	struct sch_draw d = { SCH_LINE, 0, 0, c, (size_t)2 * CROSS_ENDS };

	if (!q->dnp) {
		return;
	}
	for (int k = 0; k < 4; k++) {
		bx[k] = sh->box[k] * GRID;
	}
	for (size_t i = 0; i < sh->ndraw; i++) {
		const struct sch_draw *g = &sh->draw[i];
		size_t np = g->kind >= SCH_CIRCLE ? 1 : g->n / 2;

		for (size_t k = 0; k < np; k++) {
			double r = g->kind >= SCH_CIRCLE ? g->xy[2] : 0;

			body_extent(bx, g->xy[2 * k] - r,
				    g->xy[(2 * k) + 1] - r, e);
			body_extent(bx, g->xy[2 * k] + r,
				    g->xy[(2 * k) + 1] + r, e);
		}
	}
	// Along an axis no lead runs on, and one the drawing spans none of,
	// the box.
	for (int a = 0; a < 2; a++) {
		int lead = 0;

		for (size_t p = 0; p < sh->npin; p++) {
			lead = lead || sh->pin[p].dir % 2 == a;
		}
		if (!lead || !(e[a + 2] - e[a] > BODY_EPS)) {
			e[a] = bx[a];
			e[a + 2] = bx[a + 2];
		}
	}
	for (size_t k = 0; k < CROSS_ENDS; k++) {
		c[2 * k] = e[end[k][0]];
		c[(2 * k) + 1] = e[end[k][1]];
	}
	symbol_points(q, &d, CROSS_ENDS, xy);
	w = w > 0 ? w : DNP_WEIGHT;
	// Gray, a mark over the drawing (vec(5)).
	printf("gray\nline %.3f", w * dr->sc);
	points(dr, xy, 2);
	printf("line %.3f", w * dr->sc);
	points(dr, xy + CROSS_ENDS, 2);
	printf("ink\n");
}

// Writes the small cross at the end of each pin of q left unconnected on
// purpose.
static void nc_crosses(const struct draw *dr, const struct sch_part *q)
{
	for (size_t p = 0; q->nc && p < q->dev->shape->npin; p++) {
		struct sch_at pin_at = sch_pin_at(q, p);
		double cx = dr->ox + (pin_at.x * GRID * dr->sc);
		double cy = dr->oy + (pin_at.y * GRID * dr->sc);
		double r = NC_R;

		if (!q->nc[p]) {
			continue;
		}
		printf("line %.3f %.3f %.3f %.3f %.3f\n", LW * dr->sc,
		       cx - (r * dr->sc), cy - (r * dr->sc), cx + (r * dr->sc),
		       cy + (r * dr->sc));
		printf("line %.3f %.3f %.3f %.3f %.3f\n", LW * dr->sc,
		       cx - (r * dr->sc), cy + (r * dr->sc), cx + (r * dr->sc),
		       cy - (r * dr->sc));
	}
}

// Writes the lines of the label b, aligned to the part: to the left of
// it flush right, above or below it centered, else flush left.
static void label_lines(const struct draw *dr, const struct label *b)
{
	for (int l = 0; l < b->nline; l++) {
		struct text_at at = { b->x, b->y + b->h - TEXT - (l * LEAD), 0,
				      0 };

		if (b->side == SCH_U || b->side == SCH_D) {
			at.x = b->x + (b->w / 2);
			at.align = 1;
		} else if (b->side == SCH_L) {
			at.x = b->x + b->w;
			at.align = 2;
		}
		text_runs(dr, b->run[l], b->nrun[l], at);
	}
}

// Writes the field records of part q: what it is, for the viewer.
static void part_fields(const struct draw *dr, const struct sch_part *q)
{
	if (q->value && *q->value) {
		printf("field %s value %s\n", q->name, q->value);
	}
	printf("field %s symbol %s\nfield %s page %d\n", q->name, q->dev->name,
	       q->name, dr->sch.page);
	for (size_t i = 0; i < q->nfield; i++) {
		if (*q->field[(2 * i) + 1]) {
			printf("field %s %s %s\n", q->name, q->field[2 * i],
			       q->field[(2 * i) + 1]);
		}
	}
	if (q->dnp) {
		printf("field %s dnp yes\n", q->name);
	}
	if (q->nobom) {
		printf("field %s bom no\n", q->name);
	}
}

// Writes part q: a flag, of its net, drawn lit with it; else its name,
// fields, symbol, pins and label b.
static void write_part(struct draw *dr, const struct sch_part *q,
		       const struct label *b)
{
	double bx[4];

	if (q->dev->shape->flag) {
		net_record(dr, q->name);
		symbol(dr, q);
		flag_text(dr, q);
		pin_ends(dr, q);
		printf("net\n");
		return;
	}
	sch_box(q, bx);
	printf("part %s%s%s\nname %s %.3f %.3f %.3f %.3f\n", q->name,
	       q->ref ? " " : "", q->ref ? q->ref : "", q->name,
	       dr->ox + ((bx[0] * GRID - 2) * dr->sc),
	       dr->oy + ((bx[1] * GRID - 2) * dr->sc),
	       dr->ox + ((bx[2] * GRID + 2) * dr->sc),
	       dr->oy + ((bx[3] * GRID + 2) * dr->sc));
	part_fields(dr, q);
	symbol(dr, q);
	pin_numbers(dr, q);
	pin_names(dr, q);
	pin_ends(dr, q);
	nc_crosses(dr, q);
	dnp_cross(dr, q);
	label_lines(dr, b);
	printf("part\n");
}

static void to_foot(struct draw *dr);
static void find_corner(struct draw *dr);
static void clear_title(struct draw *dr, const double room[4],
			const double e[4]);

// Warns if the drawing, with the margin extent gives it, is longer on
// axis a than the room of the sheet, both in points: it is centered in
// the room and so reaches past it at both ends, toward the frame.  No
// fault: what stands out of the frame is told by the check.
static void over_room(const struct draw *dr, size_t a, double len, double room)
{
	double unit = GRID * dr->sc;

	// Past by less than the tenth of a unit it tells is not past.
	if (len - room < unit / 20) {
		return;
	}
	(void)fprintf(stderr,
		      "%s: warning: page %d: the drawing with its margin is "
		      "%.0f units %s and the room of the sheet %.0f, so it "
		      "reaches %.1f units past the room %s; a larger sheet, "
		      "a smaller scale or fewer blocks %s give it room\n",
		      dr->sch.file, dr->sch.page, len / unit,
		      a ? "tall" : "wide", room / unit,
		      (len - room) / (2 * unit),
		      a ? "at the top and the bottom" : "on either side",
		      a ? "one above another" : "side by side");
}

// Writes the sheet as vec(5): the template, then each net's wires and
// dots and the wires of the joins of its pins, then each part, its
// symbol and its text, and the flags.
static void stand_in_room(struct draw *dr, const double room[4], double e[4]);
static void keep_off_foot(struct draw *dr, const double room[4], double e[4]);
static void centre_blocks(struct draw *dr, const double room[4], double e[4]);
static void corners_clear(struct draw *dr, const double room[4], double e[4]);

static void write_vec(struct draw *dr)
{
	double room[4];
	double paper[2];
	double e[4];
	struct source src;

	sheet(dr, room, paper, 1);
	dr->sc = dr->sch.scale;
	stand_in_room(dr, room, e);
	keep_off_foot(dr, room, e);
	centre_blocks(dr, room, e);
	corners_clear(dr, room, e);
	for (size_t a = 0; a < 2; a++) {
		over_room(dr, a, (e[a + 2] - e[a]) * GRID * dr->sc,
			  room[a + 2] - room[a]);
	}
	to_foot(dr);
	read_source(dr->sch.file, &src);
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		int any = net_wires(dr, k);

		net_dots(dr, k);
		if (any) {
			net_names(dr, k);
		}
		if (net_joins(dr, k, &src, any)) {
			printf("net\n");
		}
	}
	free_source(&src);
	for (size_t i = 0; i < dr->sch.npart; i++) {
		write_part(dr, &dr->sch.part[i], &dr->labels[i]);
	}
	write_notes(dr, room);
	write_titles(dr, room);
}

// The distance between two boxes, x0 y0 x1 y1.
static double apart(const double *a, const double *b)
{
	return hypot(fmax(0, fmax(b[0] - a[2], a[0] - b[2])),
		     fmax(0, fmax(b[1] - a[3], a[1] - b[3])));
}

// The box of a part's body, or of its label, in points.
static int body(struct draw *dr, size_t i, double b[4])
{
	sch_box(&dr->sch.part[i], b);
	for (int k = 0; k < 4; k++) {
		b[k] *= GRID;
	}
	return !dr->sch.part[i].dev->shape->flag;
}

static int label(struct draw *dr, size_t i, double b[4])
{
	const struct label *l = &dr->labels[i];

	b[0] = l->x;
	b[1] = l->y;
	b[2] = l->x + l->w;
	b[3] = l->y + l->h;
	return l->nline && l->side >= 0;
}

// The designator of part k for a message, or the kind of a flag.
static const char *ref_of(struct draw *dr, size_t k)
{
	return dr->sch.part[k].ref ? dr->sch.part[k].ref :
				     dr->sch.part[k].dev->shape->name;
}

// Tells as a fault each wire said whose two pins no group wires
// together, so that it would not be drawn.
static void check_said(struct draw *dr)
{
	for (size_t h = 0; h < dr->sch.nhint; h++) {
		const struct sch_hint *hn = &dr->sch.hint[h];
		int in = 0;

		for (size_t g = 0; hn->line > 0 && !in && g < dr->ngroups;
		     g++) {
			in = hint_pin(dr, &dr->groups[g], hn, 0) >= 0 &&
			     hint_pin(dr, &dr->groups[g], hn, 1) >= 0;
		}
		if (hn->line > 0 && !in) {
			dr->failed = 1;
			draw_fault(NAN, NAN,
				   "%s:%d: the wire said from %s.%s to %s.%s "
				   "is not drawn: its pins are not wired "
				   "together",
				   dr->sch.file, hn->line,
				   ref_of(dr, hn->part[0]),
				   sch_pnum(dr->sch.part[hn->part[0]].dev,
					    hn->pin[0]),
				   ref_of(dr, hn->part[1]),
				   sch_pnum(dr->sch.part[hn->part[1]].dev,
					    hn->pin[1]));
		}
	}
}

// Whether a pin of part k is on net.
static int part_on_net(const struct draw *dr, size_t k, size_t net)
{
	for (size_t r = 0; r < dr->sch.part[k].dev->shape->npin; r++) {
		if (net_of(dr, k, r) == (int)net) {
			return 1;
		}
	}
	return 0;
}

// Measures the room the wire w (a box in points) of polyline p keeps
// from the bodies of parts not on its net.
static void check_wire(struct draw *dr, const struct poly *p, const double w[4])
{
	double b[4];

	for (size_t k = 0; k < dr->sch.npart; k++) {
		if (!part_on_net(dr, k, p->net) && body(dr, k, b) &&
		    apart(w, b) < dr->sch.clear_body - ROOM_SLACK) {
			draw_fault(
				dr->ox +
					((fmax(w[0], b[0]) + fmin(w[2], b[2])) /
					 2 * dr->sc),
				dr->oy +
					((fmax(w[1], b[1]) + fmin(w[3], b[3])) /
					 2 * dr->sc),
				"%s:%d: a wire of %s runs %.1f pt from %s (%s)",
				dr->sch.file, dr->sch.part[k].line,
				dr->sch.net[p->net].name, apart(w, b),
				dr->sch.part[k].name, ref_of(dr, k));
			dr->failed = 1;
		}
	}
}

// The distance from the point (x, y) to the box b.
static double point_box(double x, double y, const double b[4])
{
	return hypot(fmax(0, fmax(b[0] - x, x - b[2])),
		     fmax(0, fmax(b[1] - y, y - b[3])));
}

// The distance from the point c to the segment from p to q.
static double point_seg(const double *c, const double *p, const double *q)
{
	double dx = q[0] - p[0];
	double dy = q[1] - p[1];
	double len2 = (dx * dx) + (dy * dy);
	double t = 0;

	if (len2 > 0) {
		t = (((c[0] - p[0]) * dx) + ((c[1] - p[1]) * dy)) / len2;
		t = fmax(0, fmin(1, t));
	}
	return hypot(p[0] + (t * dx) - c[0], p[1] + (t * dy) - c[1]);
}

// Whether the segment from p to q meets the box b: clipped to it by
// the method of Liang and Barsky, something of it is left.
static int seg_meets_box(const double b[4], const double *p, const double *q)
{
	const double d[2] = { q[0] - p[0], q[1] - p[1] };
	double t0 = 0;
	double t1 = 1;

	for (int k = 0; k < 4; k++) {
		int a = k % 2;
		double num = k < 2 ? p[a] - b[a] : b[a + 2] - p[a];
		double den = k < 2 ? -d[a] : d[a];

		if (den == 0) {
			if (num < 0) {
				return 0;
			}
		} else if (den < 0) {
			t0 = fmax(t0, num / den);
		} else {
			t1 = fmin(t1, num / den);
		}
	}
	return t0 <= t1;
}

// The distance from the box b to the segment from p to q.
static double box_seg(const double b[4], const double *p, const double *q)
{
	double d = NAN;

	if (seg_meets_box(b, p, q)) {
		return 0;
	}
	d = fmin(point_box(p[0], p[1], b), point_box(q[0], q[1], b));
	for (int k = 0; k < 4; k++) {
		const double c[2] = { b[k % 2 ? 2 : 0], b[k < 2 ? 1 : 3] };

		d = fmin(d, point_seg(c, p, q));
	}
	return d;
}

// Whether the point c lies inside the polygon of the n points xy.
static int in_polygon(const double *c, const double *xy, size_t n)
{
	int in = 0;

	for (size_t i = 0, j = n - 1; i < n; j = i++) {
		const double *a = &xy[2 * i];
		const double *b = &xy[2 * j];

		if ((a[1] > c[1]) != (b[1] > c[1]) &&
		    c[0] < a[0] + ((b[0] - a[0]) * (c[1] - a[1]) /
				   (b[1] - a[1]))) {
			in = !in;
		}
	}
	return in;
}

// The distance from the box b to the record d of a symbol, its np
// points placed at xy: to the middle lines of its strokes, as the
// placer measures a wire, or 0 for a box whose middle lies inside a
// closed record.
static double box_draw(const double b[4], const struct sch_draw *d,
		       const double *xy, size_t np)
{
	const double c[2] = { (b[0] + b[2]) / 2, (b[1] + b[3]) / 2 };
	size_t closed = d->kind != SCH_LINE;
	double dist = BEST_NONE;

	if (d->kind == SCH_CIRCLE || d->kind == SCH_DISK) {
		dist = point_box(xy[0], xy[1], b) - d->xy[2];
		return fmax(0, dist);
	}
	if (closed && np > 2 && in_polygon(c, xy, np)) {
		return 0;
	}
	for (size_t k = 1; k < np + closed; k++) {
		const double *p = &xy[2 * (k - 1)];
		const double *q = &xy[2 * (k % np)];

		dist = fmin(dist, box_seg(b, p, q));
	}
	return dist;
}

// The distance from the box b to the symbol of part q, as it is drawn.
static double box_symbol(const struct sch_part *q, const double b[4])
{
	const struct sch_shape *sh = q->dev->shape;
	double dist = BEST_NONE;

	for (size_t i = 0; i < sh->ndraw; i++) {
		const struct sch_draw *d = &sh->draw[i];
		size_t np = d->kind >= SCH_CIRCLE ? 1 : d->n / 2;
		double *xy = NULL;

		if ((d->when == 1 && !q->flip) || (d->when == 2 && q->flip) ||
		    !np) {
			continue;
		}
		xy = sch_alloc(2 * np * sizeof *xy);
		symbol_points(q, d, np, xy);
		dist = fmin(dist, box_draw(b, d, xy, np));
		free(xy);
	}
	return dist;
}

// The box of the drawing records of part q, in points; 0 if it has
// none.
static int draw_extent(const struct sch_part *q, double e[4])
{
	const struct sch_shape *sh = q->dev->shape;
	int any = 0;

	e[0] = e[1] = FAR_PT;
	e[2] = e[3] = -FAR_PT;
	for (size_t i = 0; i < sh->ndraw; i++) {
		const struct sch_draw *d = &sh->draw[i];
		size_t np = d->kind >= SCH_CIRCLE ? 1 : d->n / 2;
		double r = d->kind >= SCH_CIRCLE ? d->xy[2] : 0;
		double *xy = NULL;

		if ((d->when == 1 && !q->flip) || (d->when == 2 && q->flip) ||
		    !np) {
			continue;
		}
		xy = sch_alloc(2 * np * sizeof *xy);
		symbol_points(q, d, np, xy);
		for (size_t k = 0; k < np; k++) {
			e[0] = fmin(e[0], xy[2 * k] - r - d->w);
			e[1] = fmin(e[1], xy[(2 * k) + 1] - r - d->w);
			e[2] = fmax(e[2], xy[2 * k] + r + d->w);
			e[3] = fmax(e[3], xy[(2 * k) + 1] + r + d->w);
		}
		any = 1;
		free(xy);
	}
	return any;
}

// Whether the straight piece of wire from p to r, in points, touches a
// drawing record of part q: comes nearer it than half their two weights.
static int piece_draw_touch(const struct sch_part *q, const double *p,
			    const double *r)
{
	const struct sch_shape *sh = q->dev->shape;
	double b[4] = { fmin(p[0], r[0]), fmin(p[1], r[1]), fmax(p[0], r[0]),
			fmax(p[1], r[1]) };
	int hit = 0;

	for (size_t i = 0; !hit && i < sh->ndraw; i++) {
		const struct sch_draw *d = &sh->draw[i];
		size_t np = d->kind >= SCH_CIRCLE ? 1 : d->n / 2;
		double *xy = NULL;

		if ((d->when == 1 && !q->flip) || (d->when == 2 && q->flip) ||
		    !np) {
			continue;
		}
		xy = sch_alloc(2 * np * sizeof *xy);
		symbol_points(q, d, np, xy);
		hit = box_draw(b, d, xy, np) < ((LW + d->w) / 2) - ROOM_SLACK;
		free(xy);
	}
	return hit;
}

// Whether the wire from the point a to the point b of the grid, on one
// line, touches the drawing of part q (piece_draw_touch), but where
// it meets a pin of q's: there, PIN_TRIM either way, it may touch the
// pin's lead, or whatever its drawing has at the pin's end.
// Where it touches, into at, in points.
static int wire_draw_touch(const struct sch_part *q, const int *a, const int *b,
			   double at[2])
{
	double trim = PIN_TRIM;
	double len = (abs(b[0] - a[0]) + abs(b[1] - a[1])) * GRID;
	double *t = sch_alloc((q->dev->shape->npin + 1) * sizeof *t);
	size_t nt = 0;
	double pos = 0;
	int hit = 0;

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at pa = sch_pin_at(q, p);
		size_t j = nt++;

		if (!on_seg(pa.x, pa.y, a[0], a[1], b[0], b[1])) {
			nt--;
			continue;
		}
		t[j] = (abs(pa.x - a[0]) + abs(pa.y - a[1])) * GRID;
		for (; j > 0 && t[j - 1] > t[j]; j--) {
			double u = t[j];

			t[j] = t[j - 1];
			t[j - 1] = u;
		}
	}
	t[nt++] = len + trim;
	for (size_t i = 0; !hit && i < nt; i++) {
		double high = fmin(t[i] - trim, len);

		if (high > pos) {
			double fs = pos / len;
			double fe = high / len;
			const double s[2] = {
				(a[0] + ((b[0] - a[0]) * fs)) * GRID,
				(a[1] + ((b[1] - a[1]) * fs)) * GRID
			};
			const double e[2] = {
				(a[0] + ((b[0] - a[0]) * fe)) * GRID,
				(a[1] + ((b[1] - a[1]) * fe)) * GRID
			};

			hit = piece_draw_touch(q, s, e);
			at[0] = (s[0] + e[0]) / 2;
			at[1] = (s[1] + e[1]) / 2;
		}
		pos = fmax(pos, t[i] + trim);
	}
	free(t);
	return hit;
}

// Marks the edges of the grid from (x, y), right and up, that come
// within the room of text of the box b, but those that end at the
// point pt of the pin of the text: the wire that leaves the pin a
// number stands by.
static void text_edges_at(struct draw *dr, const double b[4], int x, int y,
			  const int pt[2])
{
	const double p[2] = { x * GRID, y * GRID };

	for (int d = 0; d < 2; d++) {
		const double q[2] = { (x + way_dx[d]) * GRID,
				      (y + way_dy[d]) * GRID };
		int at = (x == pt[0] && y == pt[1]) ||
			 (x + way_dx[d] == pt[0] && y + way_dy[d] == pt[1]);
		int e = 0;

		if (!inside(dr, x, y) ||
		    !inside(dr, x + way_dx[d], y + way_dy[d]) || at) {
			continue;
		}
		e = edge(dr, (struct gstep){ idx(dr, x, y), d });
		if (box_seg(b, p, q) < dr->sch.clear_text - ROOM_SLACK) {
			dr->etext[e] = 1;
		}
	}
}

// Marks the edges that come within the room of text of the box b, in
// points, of the text of the pin at pt.
static void text_box_edges(struct draw *dr, const double b[4], struct sch_at pt)
{
	const int at[2] = { pt.x, pt.y };
	double m = dr->sch.clear_text;

	for (int y = lo((b[1] - m) / GRID); y <= hi((b[3] + m) / GRID); y++) {
		for (int x = lo((b[0] - m) / GRID); x <= hi((b[2] + m) / GRID);
		     x++) {
			text_edges_at(dr, b, x, y, at);
		}
	}
}

// Marks the edges of the grid within the room of the label of part i,
// on the side its source says.
static void said_label_edges(struct draw *dr, size_t i)
{
	const struct sch_part *q = &dr->sch.part[i];
	const struct sch_at none = { INT_MIN, INT_MIN, 0 };
	struct label_try lt = { q->side, 0, 0 };
	double b[4];
	double xy[2];

	label_spot(dr, q, &lt, xy);
	b[0] = xy[0];
	b[1] = xy[1];
	b[2] = xy[0] + dr->labels[i].w;
	b[3] = xy[1] + dr->labels[i].h;
	text_box_edges(dr, b, none);
}

// Whether a pin of part q ends at (x, y).
static int own_pin_at(const struct sch_part *q, int x, int y)
{
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at at = sch_pin_at(q, p);

		if (at.x == x && at.y == y) {
			return 1;
		}
	}
	return 0;
}

// Marks the edges of the grid that run along a side of the body of part
// i, beside it, nearer its box than two bodies keep apart (twice
// SCH_CLEAR_PAD): a wire there runs pressed against the body.  Edges at
// its own pins are left out.
static void body_side_edges(struct draw *dr, size_t i)
{
	const struct sch_part *q = &dr->sch.part[i];
	const double r = (2 * SCH_CLEAR_PAD) - (ROOM_SLACK / GRID);
	double b[4];

	sch_box(q, b);
	for (int y = lo(b[1] - r) - 1; y <= hi(b[3] + r); y++) {
		for (int x = lo(b[0] - r) - 1; x <= hi(b[2] + r); x++) {
			for (int d = 0; d < 2; d++) {
				// Across the edge, and along it, from
				// its start to its end.
				double c = d ? x : y;
				double s0 = d ? y : x;
				double lo_b = d ? b[0] : b[1];
				double hi_b = d ? b[2] : b[3];
				double s_lo = d ? b[1] : b[0];
				double s_hi = d ? b[3] : b[2];
				int a = 0;
				int e = 0;

				if (!inside(dr, x, y) ||
				    !inside(dr, x + way_dx[d], y + way_dy[d]) ||
				    !(s0 < s_hi && s0 + 1 > s_lo) ||
				    !((c < lo_b && lo_b - c < r) ||
				      (c > hi_b && c - hi_b < r))) {
					continue;
				}
				a = idx(dr, x, y);
				e = edge(dr, (struct gstep){ a, d });
				if (!own_pin_at(q, x, y) &&
				    !own_pin_at(q, x + way_dx[d],
						y + way_dy[d])) {
					dr->etext[e] = 1;
				}
			}
		}
	}
}

// Marks the edges of the grid within the room of the texts known before
// the wires: the text of each flag, the number of each pin, the label
// of each part slid along its lead so its text fits on the side its
// source says, there, and the title of each group (title_edges), and
// those along the side of a body (body_side_edges); the router keeps off them at a cost, the labels
// keep off the wires.  Those of parts skip and skip2 are left out.
static void text_edges_but(struct draw *dr, long skip, long skip2)
{
	free(dr->etext);
	dr->etext = sch_alloc(2 * (size_t)dr->w * (size_t)dr->h);
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];
		struct text_at ta = { NAN, NAN, 0, 0 };
		double b[4];

		if ((long)i == skip || (long)i == skip2) {
			continue;
		}

		if (q->text_slid && dr->labels[i].nline) {
			said_label_edges(dr, i);
		}
		for (size_t k = 0; !dr->seek_near && k < dr->nnear; k++) {
			if (dr->near_part[k] == i) {
				const double *o = dr->near_box[k];
				const struct sch_at none = { INT_MIN, INT_MIN,
							     0 };
				double nb[4] = { o[0] + (q->x * GRID),
						 o[1] + (q->y * GRID),
						 o[2] + (q->x * GRID),
						 o[3] + (q->y * GRID) };

				text_box_edges(dr, nb, none);
			}
		}

		if (q->dev->shape->flag && flag_box(dr, q, b, &ta)) {
			text_box_edges(dr, b, sch_pin_at(q, 0));
		}
		for (size_t p = 0; p < q->dev->shape->npin; p++) {
			if (pin_number_box(q, p, b)) {
				text_box_edges(dr, b, sch_pin_at(q, p));
			}
		}
		if (!q->dev->shape->flag) {
			body_side_edges(dr, i);
		}
	}
	title_edges(dr);
}

static void text_edges(struct draw *dr)
{
	text_edges_but(dr, -1, -1);
}

// The things of the drawing that keep room from one another, each a
// box in points of the drawing: the body of a part or a flag, the label
// of a part, the text of a flag, the number of a pin, the name of a pin
// the badge of a note and the text of a name statement.  Of each, the
// part (or the note, or the name) and the pin.
enum {
	MARK_BODY,
	MARK_LABEL,
	MARK_FLAG,
	MARK_PINNUM,
	MARK_PINNAME,
	MARK_NOTE,
	MARK_NAME
};
struct mark {
	double b[4];
	int kind;
	size_t i, pin;
};

// The marks of a page.
struct marks {
	struct mark *m;
	size_t n, size;
};

static void add_mark(struct marks *ms, struct mark mk)
{
	if (ms->n == ms->size) {
		ms->size = 2 * ms->size + 1;
		ms->m = xrealloc(ms->m, ms->size * sizeof *ms->m);
	}
	ms->m[ms->n++] = mk;
}

// Adds the marks of part i: its body, its label or the text of its flag,
// its pin numbers and its pin names.
static void part_marks(struct draw *dr, size_t i, struct marks *ms)
{
	const struct sch_part *q = &dr->sch.part[i];
	struct mark mk = { { 0, 0, 0, 0 }, MARK_BODY, i, 0 };
	struct text_at ta = { NAN, NAN, 0, 0 };

	body(dr, i, mk.b);
	add_mark(ms, mk);
	mk.kind = MARK_LABEL;
	if (label(dr, i, mk.b)) {
		add_mark(ms, mk);
	}
	mk.kind = MARK_FLAG;
	if (q->dev->shape->flag && flag_box(dr, q, mk.b, &ta)) {
		add_mark(ms, mk);
	}
	mk.kind = MARK_PINNUM;
	for (mk.pin = 0; mk.pin < q->dev->shape->npin; mk.pin++) {
		if (pin_number_box(q, mk.pin, mk.b)) {
			add_mark(ms, mk);
		}
	}
	mk.kind = MARK_PINNAME;
	for (mk.pin = 0; mk.pin < q->dev->shape->npin; mk.pin++) {
		if (pin_name_box(q, mk.pin, mk.b)) {
			add_mark(ms, mk);
		}
	}
}

// The marks of the page: of each part, then the badges of the notes,
// then the names placed.
static void page_marks(struct draw *dr, struct marks *ms)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		part_marks(dr, i, ms);
	}
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		struct mark mk = { { 0, 0, 0, 0 }, MARK_NAME, n, 0 };

		if (name_box(dr, n, mk.b)) {
			add_mark(ms, mk);
		}
	}
	for (size_t k = 0; k < dr->nnote_box; k++) {
		struct mark mk = {
			{ 0, 0, 0, 0 }, MARK_NOTE, dr->note_of[k], 0
		};

		memcpy(mk.b, dr->note_box[k], sizeof mk.b);
		add_mark(ms, mk);
	}
}

// The box of piece j of the polyline p, from its point j - 1, in points
// of the drawing.
static void seg_box(const struct poly *p, size_t j, double w[4])
{
	const int *a = &p->xy[(2 * j) - 2];
	const int *b = &p->xy[2 * j];

	w[0] = fmin(a[0], b[0]) * GRID;
	w[1] = fmin(a[1], b[1]) * GRID;
	w[2] = fmax(a[0], b[0]) * GRID;
	w[3] = fmax(a[1], b[1]) * GRID;
}

// Whether the mark m is of the row at the bottom: of a part or a name
// of a part there, or the badge of a note of a group all there.
static int mark_in_row(const struct draw *dr, const struct mark *m)
{
	if (m->kind == MARK_NOTE) {
		return all_in_row(dr, dr->sch.note[m->i].group);
	}
	return in_row(dr, 0,
		      m->kind == MARK_NAME ? dr->sch.netname[m->i].part : m->i);
}

// Whether the sheet has a foot, and a title block.
static int has_foot(const struct draw *dr)
{
	return dr->foot[2] > dr->foot[0];
}

static int has_title(const struct draw *dr)
{
	return dr->title[2] > dr->title[0];
}

// Grows need, the shifts left, down, right and up that take the box b
// of the drawing (in its points), with the margin of extent, out of the
// box t of the sheet (the title block or the foot), in points; returns
// whether b needs one.
static int box_need(const struct draw *dr, const double t[4], const double b[4],
		    double need[4])
{
	double mx = 3 * GRID * dr->sc;
	double my = 2 * GRID * dr->sc;
	const double g[4] = { dr->ox + (b[0] * dr->sc) - mx,
			      dr->oy + (b[1] * dr->sc) - my,
			      dr->ox + (b[2] * dr->sc) + mx,
			      dr->oy + (b[3] * dr->sc) + my };
	int sideways = g[0] < t[2] && t[0] < g[2];
	int up = g[1] < t[3] && t[1] < g[3];

	if (up) {
		need[0] = fmax(need[0], g[2] - t[0]);
		need[2] = fmax(need[2], t[2] - g[0]);
	}
	if (sideways) {
		need[1] = fmax(need[1], g[3] - t[1]);
		need[3] = fmax(need[3], t[3] - g[1]);
	}
	return sideways && up;
}

// Grows need by the shifts that take the box b of the drawing out of
// the title block and the foot of the sheet; returns whether b needs
// one.
static int title_need(const struct draw *dr, const double b[4], double need[4])
{
	int in = has_title(dr) && box_need(dr, dr->title, b, need);

	return (has_foot(dr) && box_need(dr, dr->foot, b, need)) || in;
}

// Moves the drawing, of extent e in grid units, the least way left,
// down, right or up that takes all of it but the row at the bottom,
// with its margin, out of the title block and the foot and keeps it in
// the room; if no way does, it stays, and the check tells what crosses
// them.
static void clear_title(struct draw *dr, const double room[4],
			const double e[4])
{
	struct marks ms = { NULL, 0, 0 };
	double need[4] = { 0, 0, 0, 0 };
	double u = GRID * dr->sc;
	double fit[4] = { dr->ox + (e[0] * u) - room[0],
			  dr->oy + (e[1] * u) - room[1],
			  room[2] - dr->ox - (e[2] * u),
			  room[3] - dr->oy - (e[3] * u) };
	int in = 0;
	int best = -1;

	if (!has_title(dr) && !has_foot(dr)) {
		return;
	}
	page_marks(dr, &ms);
	for (size_t k = 0; k < ms.n; k++) {
		if (!mark_in_row(dr, &ms.m[k])) {
			in |= title_need(dr, ms.m[k].b, need);
		}
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		for (size_t j = 1; !in_row(dr, 1, i) && j < dr->polys[i].n;
		     j++) {
			double w[4];

			seg_box(&dr->polys[i], j, w);
			in |= title_need(dr, w, need);
		}
	}
	for (int k = 0; in && k < 4; k++) {
		if (need[k] <= fit[k] + ROOM_SLACK &&
		    (best < 0 || need[k] < need[best])) {
			best = k;
		}
	}
	if (best >= 0) {
		double d = best < 2 ? -need[best] : need[best];

		*(best % 2 ? &dr->oy : &dr->ox) += d;
	}
	free(ms.m);
}

static int is_flag(const struct draw *dr, const struct mark *m)
{
	return m->kind != MARK_NOTE && m->kind != MARK_NAME &&
	       dr->sch.part[m->i].dev->shape->flag;
}

// Whether the flag f stands at the end of the pin of the mark m.
static int flag_on_pin(const struct draw *dr, const struct mark *f,
		       const struct mark *m)
{
	struct sch_at fa = sch_pin_at(&dr->sch.part[f->i], 0);
	struct sch_at pa = sch_pin_at(&dr->sch.part[m->i], m->pin);

	return fa.x == pa.x && fa.y == pa.y;
}

// The source line of the mark m.
static int mark_line(const struct draw *dr, const struct mark *m)
{
	if (m->kind == MARK_NAME) {
		return dr->sch.netname[m->i].line;
	}
	return m->kind == MARK_NOTE ? dr->sch.note[m->i].line :
				      dr->sch.part[m->i].line;
}

// Names the mark m for a message, into s of size n: R401's body as
// outputs.ch1.rf (R401), a flag's as the supply -12V; the label of
// outputs.ch1.rf (R401); the text of the supply -12V; the number of pin
// outputs.ch1.amp.out (U401.6); the badge of a note of outputs.ch1.
static void mark_name(const struct draw *dr, const struct mark *m, char *s,
		      size_t n)
{
	const struct sch_part *q =
		&dr->sch.part[m->kind == MARK_NOTE || m->kind == MARK_NAME ?
				      0 :
				      m->i];
	const char *g = NULL;

	switch (m->kind) {
	case MARK_BODY:
		if (is_flag(dr, m)) {
			(void)snprintf(s, n, "the %s %s", q->dev->shape->flag,
				       q->name);
		} else {
			(void)snprintf(s, n, "the body of %s (%s)", q->name,
				       q->ref ? q->ref : q->dev->shape->name);
		}
		break;
	case MARK_LABEL:
		(void)snprintf(s, n, "the label of %s (%s)", q->name, q->ref);
		break;
	case MARK_FLAG:
		(void)snprintf(s, n, "the text of the %s %s",
			       q->dev->shape->flag, q->name);
		break;
	case MARK_PINNUM:
	case MARK_PINNAME:
		(void)snprintf(s, n, "the %s of pin %s.%s (%s.%s)",
			       m->kind == MARK_PINNUM ? "number" : "name",
			       q->name, q->dev->shape->pin[m->pin].name, q->ref,
			       sch_pnum(q->dev, m->pin));
		break;
	case MARK_NAME:
		(void)snprintf(s, n, "the %s %s",
			       dr->sch.netname[m->i].note ? "text" : "name",
			       dr->sch.netname[m->i].text);
		break;
	default:
		g = dr->sch.note[m->i].group;
		(void)snprintf(s, n, "the badge of a %snote of %s",
			       dr->sch.note[m->i].layout ? "layout " : "",
			       g ? g : "the page");
		break;
	}
}

// Tells that the marks a and b keep too little room, d apart, by the
// line of a: what each is, how near, the line of b, and where on the page, the
// middle between the two in points of the page.
static void too_near(struct draw *dr, const struct mark *a,
		     const struct mark *b, double d)
{
	char na[NAME_LEN];
	char nb[NAME_LEN];
	char how[NAME_LEN];
	double x = (fmax(a->b[0], b->b[0]) + fmin(a->b[2], b->b[2])) / 2;
	double y = (fmax(a->b[1], b->b[1]) + fmin(a->b[3], b->b[3])) / 2;

	mark_name(dr, a, na, sizeof na);
	mark_name(dr, b, nb, sizeof nb);
	if (d <= 0) {
		(void)snprintf(how, sizeof how, "overlaps");
	} else {
		(void)snprintf(how, sizeof how, "is %.1f pt from", d);
	}
	draw_fault(dr->ox + (x * dr->sc), dr->oy + (y * dr->sc),
		   "%s:%d: %s %s %s (line %d), at %.0f %.0f of page %d",
		   dr->sch.file, mark_line(dr, a), na, how, nb,
		   mark_line(dr, b), dr->ox + (x * dr->sc),
		   dr->oy + (y * dr->sc), dr->sch.page);
	dr->failed = 1;
}

// Whether the text of mark t keeps too little room from the body of
// mark b, how near into d: from the strokes of its symbol as drawn, so
// a text in an empty corner of the box of a body is clear of it, and a
// label of another part from the box of a part too, as the label placer
// keeps it.  A text of the body's own pins or of its own flag keeps
// none, nor the number of a pin from the flag standing on the pin.
static int body_text_near(const struct draw *dr, const struct mark *b,
			  const struct mark *t, double *d)
{
	double room = dr->sch.clear_text - ROOM_SLACK;

	if ((b->i == t->i && t->kind != MARK_LABEL && t->kind != MARK_NAME) ||
	    (t->kind == MARK_PINNUM && is_flag(dr, b) &&
	     flag_on_pin(dr, b, t))) {
		return 0;
	}
	*d = box_symbol(&dr->sch.part[b->i], t->b);
	if (*d >= room && t->kind == MARK_LABEL && b->i != t->i &&
	    !is_flag(dr, b)) {
		*d = apart(b->b, t->b);
	}
	return *d < room;
}

// Whether the marks a and b keep too little room, how near into d: a
// body from a body, the room of bodies; a text from a body,
// body_text_near; a badge of a note from anything, the room it is placed
// with; a text from a text, the room of text.
static int pair_near(const struct draw *dr, const struct mark *a,
		     const struct mark *b, double *d)
{
	double room = dr->sch.clear_text;

	*d = apart(a->b, b->b);
	if (a->kind == MARK_NOTE || b->kind == MARK_NOTE) {
		room = NOTE_ROOM;
	} else if (a->kind == MARK_BODY && b->kind == MARK_BODY) {
		room = is_flag(dr, a) || is_flag(dr, b) ? -1 :
							  dr->sch.clear_body;
	} else if (a->kind == MARK_BODY) {
		return body_text_near(dr, a, b, d);
	} else if (b->kind == MARK_BODY) {
		return body_text_near(dr, b, a, d);
	}
	return *d < room - ROOM_SLACK;
}

// Measures the room the marks a and b keep, a before b in the drawing,
// and tells it if too little (pair_near): a text by a body first.
static void check_pair(struct draw *dr, const struct mark *a,
		       const struct mark *b)
{
	double d = NAN;

	if (!pair_near(dr, a, b, &d)) {
		return;
	}
	if (a->kind == MARK_BODY && b->kind != MARK_BODY) {
		too_near(dr, b, a, d);
	} else {
		too_near(dr, a, b, d);
	}
}

// Measures the room each pair of marks keeps; each too near is a fault.
static void check_marks(struct draw *dr, const struct marks *ms)
{
	for (size_t i = 0; i < ms->n; i++) {
		for (size_t k = i + 1; k < ms->n; k++) {
			check_pair(dr, &ms->m[i], &ms->m[k]);
		}
	}
}

// A piece of a wire: from p to q, in points of the drawing, of the net.
struct piece {
	double p[2], q[2];
	size_t net;
};

// Whether the piece w of a wire ends at the pin of the mark t (a pin
// number), or at the flag of the text of the mark t: the wire the text
// stands at the end of.
static int piece_ends_at(const struct draw *dr, const struct piece *w,
			 const struct mark *t)
{
	struct sch_at at = sch_pin_at(&dr->sch.part[t->i], t->pin);
	double x = at.x * GRID;
	double y = at.y * GRID;

	return (w->p[0] == x && w->p[1] == y) || (w->q[0] == x && w->q[1] == y);
}

// How far the piece w of a wire is from the text of the mark t, and the
// middle between them into xy; BEST_NONE for the wire that ends at the
// pin of a pin's number or at the flag of a flag's text, which keeps
// no room from them, and for a wire of a name's own net that does not
// cross its text: a name stands on its net's wires.
static double piece_apart(const struct draw *dr, const struct piece *w,
			  const struct mark *t, double xy[2])
{
	const double *b = t->b;
	double d = 0;

	if (t->kind == MARK_NAME) {
		if (under_name(dr, t->i, w->net, w->p, w->q)) {
			return BEST_NONE;
		}
	} else if (t->kind != MARK_LABEL && piece_ends_at(dr, w, t)) {
		return BEST_NONE;
	}
	xy[0] = (fmax(b[0], fmin(w->p[0], w->q[0])) +
		 fmin(b[2], fmax(w->p[0], w->q[0]))) /
		2;
	xy[1] = (fmax(b[1], fmin(w->p[1], w->q[1])) +
		 fmin(b[3], fmax(w->p[1], w->q[1]))) /
		2;
	d = box_seg(b, w->p, w->q);
	if (t->kind == MARK_NAME && (int)w->net == dr->names[t->i].net &&
	    d > 0) {
		return BEST_NONE;
	}
	return d;
}

// Whether the polyline p keeps too little room from the text of the
// mark t, at the nearest of its pieces: crosses it, or runs nearer than
// the room of text; how near into *d, and where into at.
static int poly_text_near(const struct draw *dr, const struct poly *p,
			  const struct mark *t, double *d, double at[2])
{
	*d = BEST_NONE;
	for (size_t j = 1; j < p->n; j++) {
		const int *a = &p->xy[(2 * j) - 2];
		const int *b = &p->xy[2 * j];
		struct piece pc = { { a[0] * GRID, a[1] * GRID },
				    { b[0] * GRID, b[1] * GRID },
				    p->net };
		double xy[2] = { 0, 0 };
		double dj = piece_apart(dr, &pc, t, xy);

		if (dj < *d) {
			*d = dj;
			at[0] = xy[0];
			at[1] = xy[1];
		}
	}
	return *d < dr->sch.clear_text - ROOM_SLACK;
}

// Measures the room the polyline p keeps from the text of the mark t: a
// wire across a text is a fault, and one nearer than the room of text.
static void check_poly_text(struct draw *dr, const struct poly *p,
			    const struct mark *t)
{
	char name[NAME_LEN];
	char how[NAME_LEN];
	double d = BEST_NONE;
	double at[2] = { 0, 0 };

	if (!poly_text_near(dr, p, t, &d, at)) {
		return;
	}
	if (t->kind == MARK_LABEL && dr->seek_near) {
		const struct sch_part *q = &dr->sch.part[t->i];
		double *b = NULL;

		dr->near_part = xrealloc(
			dr->near_part, (dr->nnear + 1) * sizeof *dr->near_part);
		dr->near_box = xrealloc((void *)dr->near_box,
					(dr->nnear + 1) * sizeof *dr->near_box);
		dr->near_part[dr->nnear] = t->i;
		b = dr->near_box[dr->nnear++];
		b[0] = t->b[0] - (q->x * GRID);
		b[1] = t->b[1] - (q->y * GRID);
		b[2] = t->b[2] - (q->x * GRID);
		b[3] = t->b[3] - (q->y * GRID);
	}
	mark_name(dr, t, name, sizeof name);
	if (d <= 0) {
		(void)snprintf(how, sizeof how, "crosses");
	} else {
		(void)snprintf(how, sizeof how, "runs %.1f pt from", d);
	}
	draw_fault(dr->ox + (at[0] * dr->sc), dr->oy + (at[1] * dr->sc),
		   "%s:%d: a wire of %s %s %s, at %.0f %.0f of page %d",
		   dr->sch.file, mark_line(dr, t), dr->sch.net[p->net].name,
		   how, name, dr->ox + (at[0] * dr->sc),
		   dr->oy + (at[1] * dr->sc), dr->sch.page);
	dr->failed = 1;
}

// The marks of the page now that reach into the box r: a count into n,
// the array malloc'd.
static struct mark *marks_now(struct draw *dr, const double r[4], size_t *n)
{
	struct marks ms = { NULL, 0, 0 };

	page_marks(dr, &ms);
	*n = 0;
	for (size_t k = 0; k < ms.n; k++) {
		const double *b = ms.m[k].b;

		if (b[0] <= r[2] && b[2] >= r[0] && b[1] <= r[3] &&
		    b[3] >= r[1]) {
			ms.m[(*n)++] = ms.m[k];
		}
	}
	return ms.m;
}

// Whether the label of part i, in the box b, passes the checks against
// the n marks m and the wires: none would tell it too near.
static int label_fits(const struct draw *dr, size_t i, const double b[4],
		      const struct mark *m, size_t n)
{
	struct mark t = { { b[0], b[1], b[2], b[3] }, MARK_LABEL, i, 0 };
	double d = NAN;
	double at[2] = { 0, 0 };

	for (size_t k = 0; k < n; k++) {
		if ((m[k].kind != MARK_LABEL || m[k].i != i) &&
		    pair_near(dr, &m[k], &t, &d)) {
			return 0;
		}
	}
	for (size_t k = 0; k < dr->npolys; k++) {
		if (poly_text_near(dr, &dr->polys[k], &t, &d, at)) {
			return 0;
		}
	}
	return 1;
}

static int name_fits(const struct draw *dr, size_t n, const double b[4],
		     const struct mark *m, size_t nm)
{
	struct mark t = { { b[0], b[1], b[2], b[3] }, MARK_NAME, n, 0 };
	double d = NAN;
	double at[2] = { 0, 0 };

	for (size_t k = 0; k < nm; k++) {
		if (pair_near(dr, &m[k], &t, &d)) {
			return 0;
		}
	}
	for (size_t k = 0; k < dr->npolys; k++) {
		if (poly_text_near(dr, &dr->polys[k], &t, &d, at)) {
			return 0;
		}
	}
	return 1;
}

// Measures the room the polyline p keeps from every text.
static void check_texts(struct draw *dr, const struct marks *ms,
			const struct poly *p)
{
	for (size_t k = 0; k < ms->n; k++) {
		int kind = ms->m[k].kind;

		if (kind == MARK_LABEL || kind == MARK_FLAG ||
		    kind == MARK_PINNUM || kind == MARK_PINNAME ||
		    kind == MARK_NAME) {
			check_poly_text(dr, p, &ms->m[k]);
		}
	}
}

// Whether the box b of the drawing, in its points, stands out of the
// frame of the sheet, on the page; where, into xy.
static int out_of_frame(const struct draw *dr, const double b[4], double xy[2])
{
	double p[4] = { dr->ox + (b[0] * dr->sc), dr->oy + (b[1] * dr->sc),
			dr->ox + (b[2] * dr->sc), dr->oy + (b[3] * dr->sc) };
	const double *f = dr->frame;

	xy[0] = p[0] < f[0] ? p[0] : p[2] > f[2] ? p[2] : (p[0] + p[2]) / 2;
	xy[1] = p[1] < f[1] ? p[1] : p[3] > f[3] ? p[3] : (p[1] + p[3]) / 2;
	return f[2] > f[0] &&
	       (p[0] < f[0] - ROOM_SLACK || p[1] < f[1] - ROOM_SLACK ||
		p[2] > f[2] + ROOM_SLACK || p[3] > f[3] + ROOM_SLACK);
}

// Whether the box b of the drawing, in its points, crosses the box t of
// the sheet (the title block or the foot), on the page; where, into xy.
static int on_box(const struct draw *dr, const double t[4], const double b[4],
		  double xy[2])
{
	const double p[4] = { fmax(t[0] + ROOM_SLACK, dr->ox + (b[0] * dr->sc)),
			      fmax(t[1] + ROOM_SLACK, dr->oy + (b[1] * dr->sc)),
			      fmin(t[2] - ROOM_SLACK, dr->ox + (b[2] * dr->sc)),
			      fmin(t[3] - ROOM_SLACK,
				   dr->oy + (b[3] * dr->sc)) };

	xy[0] = (p[0] + p[2]) / 2;
	xy[1] = (p[1] + p[3]) / 2;
	return p[2] >= p[0] && p[3] >= p[1];
}

// What a mark or a wire does wrong: stands out of the frame, crosses
// the title block, or, not of the row at the bottom, crosses the foot.
static const char *const frame_fault[] = { NULL, "stands out of the frame",
					   "crosses the title block",
					   "crosses the foot of the sheet" };

// The fault of the box b of the drawing (frame_fault), of the row at
// the bottom if row is set; where, into xy.
static int frame_box(const struct draw *dr, const double b[4], int row,
		     double xy[2])
{
	if (out_of_frame(dr, b, xy)) {
		return 1;
	}
	if (on_box(dr, dr->title, b, xy)) {
		return 2;
	}
	return !row && has_foot(dr) && on_box(dr, dr->foot, b, xy) ? 3 : 0;
}

// Tells each mark, and each wire, that stands out of the frame of the
// sheet, crosses its title block or, not of the row at the bottom, its
// foot: a fault.
static void check_frame(struct draw *dr, const struct marks *ms)
{
	char name[NAME_LEN];
	double xy[2] = { 0, 0 };

	for (size_t k = 0; k < ms->n; k++) {
		int f = frame_box(dr, ms->m[k].b, mark_in_row(dr, &ms->m[k]),
				  xy);

		if (!f) {
			continue;
		}
		mark_name(dr, &ms->m[k], name, sizeof name);
		draw_fault(xy[0], xy[1],
			   "%s:%d: %s %s, at %.0f %.0f of page %d",
			   dr->sch.file, mark_line(dr, &ms->m[k]), name,
			   frame_fault[f], xy[0], xy[1], dr->sch.page);
		dr->failed = 1;
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];
		double b[4] = { FAR_PT, FAR_PT, -FAR_PT, -FAR_PT };

		for (size_t j = 0; j < p->n; j++) {
			b[0] = fmin(b[0], p->xy[2 * j] * GRID);
			b[1] = fmin(b[1], p->xy[(2 * j) + 1] * GRID);
			b[2] = fmax(b[2], p->xy[2 * j] * GRID);
			b[3] = fmax(b[3], p->xy[(2 * j) + 1] * GRID);
		}
		int out = p->n && out_of_frame(dr, b, xy);

		for (size_t j = 1; !out && j < p->n; j++) {
			seg_box(p, j, b);
			out = frame_box(dr, b, in_row(dr, 1, i), xy);
		}
		if (out) {
			draw_fault(
				xy[0], xy[1],
				"%s: a wire of %s %s, at %.0f %.0f of page %d",
				dr->sch.file, dr->sch.net[p->net].name,
				frame_fault[out], xy[0], xy[1], dr->sch.page);
			dr->failed = 1;
		}
	}
}

// Measures the room the drawing keeps: a wire from the bodies of parts
// not on its net and from every text, and the room each pair of marks
// keeps (check_marks); each pair too close is a fault.
// Tells each part whose drawing the piece j of polyline p touches
// (wire_draw_touch), whatever its net, but one check_wire told of: the
// box of each part's drawing in ext, of none where has is 0.
static void check_wire_draw(struct draw *dr, const struct poly *p, size_t j,
			    const double *ext, const unsigned char *has)
{
	const int *a = &p->xy[(2 * j) - 2];
	const int *b = &p->xy[2 * j];
	double w[4];

	seg_box(p, j, w);
	for (size_t k = 0; k < dr->sch.npart; k++) {
		double bx[4];
		double at[2];

		if (!has[k] || apart(w, &ext[4 * k]) > 0 ||
		    (!part_on_net(dr, k, p->net) && body(dr, k, bx) &&
		     apart(w, bx) < dr->sch.clear_body - ROOM_SLACK) ||
		    !wire_draw_touch(&dr->sch.part[k], a, b, at)) {
			continue;
		}
		draw_fault(dr->ox + (at[0] * dr->sc), dr->oy + (at[1] * dr->sc),
			   "%s:%d: a wire of %s runs over the drawing of %s "
			   "(%s), at %.0f %.0f of page %d",
			   dr->sch.file, dr->sch.part[k].line,
			   dr->sch.net[p->net].name, dr->sch.part[k].name,
			   ref_of(dr, k), dr->ox + (at[0] * dr->sc),
			   dr->oy + (at[1] * dr->sc), dr->sch.page);
		dr->failed = 1;
	}
}

static void check_room(struct draw *dr)
{
	struct marks ms = { NULL, 0, 0 };
	double *ext = sch_alloc((dr->sch.npart + 1) * 4 * sizeof *ext);
	unsigned char *has = sch_alloc(dr->sch.npart + 1);

	for (size_t k = 0; k < dr->sch.npart; k++) {
		has[k] = (unsigned char)draw_extent(&dr->sch.part[k],
						    &ext[4 * k]);
	}
	page_marks(dr, &ms);
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 1; j < p->n; j++) {
			double w[4];

			seg_box(p, j, w);
			check_wire(dr, p, w);
			check_wire_draw(dr, p, j, ext, has);
		}
		check_texts(dr, &ms, p);
	}
	check_marks(dr, &ms);
	check_frame(dr, &ms);
	free(ext);
	free(has);
	free(ms.m);
}

// What the drawing joins, read from its geometry alone (check_joins): a
// piece of a wire from point a to point b, or the end of a pin or the
// point of a flag, a piece of no length; on the grid.  Its net is the
// netlist's, -1 for a pin on none: the drawing is checked against it,
// not read from it.  Of a pin or a flag, the part and the pin; of a
// wire, its polyline.
enum { JOINT_WIRE, JOINT_PIN, JOINT_FLAG };

struct joint {
	int a[2], b[2];
	int kind, net;
	size_t part, pin, poly;
};

struct joints {
	struct joint *j;
	size_t n, *up;
	int *told; // The pairs of nets told touching, two to a pair,
	size_t ntold; // and how many.
};

static void add_joint(struct joints *js, struct joint jt)
{
	js->j = xrealloc(js->j, (js->n + 1) * sizeof *js->j);
	js->j[js->n++] = jt;
}

static size_t joint_root(struct joints *js, size_t i)
{
	while (js->up[i] != i) {
		js->up[i] = js->up[js->up[i]];
		i = js->up[i];
	}
	return i;
}

// Whether the point xy lies on the joint t, an end of it too.
static int joint_on(const struct joint *t, const int *xy)
{
	return on_seg(xy[0], xy[1], t->a[0], t->a[1], t->b[0], t->b[1]);
}

// Whether the joints s and t touch: an end of one lies on the other;
// where, into xy.  Two wires that cross touch nowhere.
static int joints_touch(const struct joint *s, const struct joint *t, int xy[2])
{
	const int *e[4] = { s->a, s->b, t->a, t->b };

	for (int k = 0; k < 4; k++) {
		if (joint_on(k < 2 ? t : s, e[k])) {
			xy[0] = e[k][0];
			xy[1] = e[k][1];
			return 1;
		}
	}
	return 0;
}

// The name of joint t, as a fault tells it: the pin outputs.ch1.amp.out
// (U401.6), the supply -12V, the gndsolid ps.g5, a wire of ocxo.ref.
static void joint_name(const struct draw *dr, const struct joint *t, char *s,
		       size_t n)
{
	const struct sch_part *q = &dr->sch.part[t->part];

	if (t->kind == JOINT_PIN && q->dev->shape->drawing) {
		(void)snprintf(s, n, "the %s %s", q->dev->shape->name, q->name);
	} else if (t->kind == JOINT_PIN) {
		(void)snprintf(s, n, "the pin %s.%s (%s.%s)", q->name,
			       q->dev->shape->pin[t->pin].name, q->ref,
			       sch_pnum(q->dev, t->pin));
	} else if (t->kind == JOINT_FLAG) {
		(void)snprintf(s, n, "the %s %s", q->dev->shape->flag, q->name);
	} else {
		(void)snprintf(s, n, "a wire of %s", dr->sch.net[t->net].name);
	}
}

// The line of the source a fault on joint t is told by: of its part, or
// of its net.
static int joint_line(const struct draw *dr, const struct joint *t)
{
	return t->kind == JOINT_WIRE ? dr->sch.net[t->net].line :
				       dr->sch.part[t->part].line;
}

// Tells a fault of the check of what the drawing joins: by the line of
// joint t, what, and where, xy on the grid.
static void join_fault(struct draw *dr, const struct joint *t, const char *what,
		       const int xy[2])
{
	draw_fault(dr->ox + (xy[0] * GRID * dr->sc),
		   dr->oy + (xy[1] * GRID * dr->sc),
		   "%s:%d: %s, at %.0f %.0f of page %d", dr->sch.file,
		   joint_line(dr, t), what, dr->ox + (xy[0] * GRID * dr->sc),
		   dr->oy + (xy[1] * GRID * dr->sc), dr->sch.page);
	dr->failed = 1;
}

// The joints of the drawing: each piece of each wire, the end of each
// pin of a part or of a drawing, and the point of each flag.
static void make_joints(struct draw *dr, struct joints *js)
{
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 1; j < p->n; j++) {
			struct joint jt = {
				{ p->xy[(2 * j) - 2], p->xy[(2 * j) - 1] },
				{ p->xy[2 * j], p->xy[(2 * j) + 1] },
				JOINT_WIRE,
				(int)p->net,
				0,
				0,
				i
			};

			add_joint(js, jt);
		}
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];

		for (size_t p = 0; p < q->dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(q, p);
			struct joint jt = { { at.x, at.y },
					    { at.x, at.y },
					    q->dev->shape->flag ? JOINT_FLAG :
								  JOINT_PIN,
					    net_of(dr, i, p),
					    i,
					    p,
					    0 };

			add_joint(js, jt);
		}
	}
}

// Whether the touch of nets a and b is told already; marks it told.
static int touch_told(struct joints *js, int a, int b)
{
	int lo_net = a < b ? a : b;
	int hi_net = a < b ? b : a;

	for (size_t k = 0; k < js->ntold; k++) {
		if (js->told[2 * k] == lo_net &&
		    js->told[(2 * k) + 1] == hi_net) {
			return 1;
		}
	}
	js->told = xrealloc(js->told, 2 * (js->ntold + 1) * sizeof *js->told);
	js->told[2 * js->ntold] = lo_net;
	js->told[(2 * js->ntold) + 1] = hi_net;
	js->ntold++;
	return 0;
}

// Tells that the joints i and k, of two nets, or one or both a pin of
// none, touch at xy: once for each pair of nets, and for each pin of no
// net once for each net.
static void tell_touch(struct draw *dr, struct joints *js, size_t i, size_t k,
		       const int xy[2])
{
	const struct joint *s = &js->j[i];
	const struct joint *t = &js->j[k];
	char ns[NAME_LEN];
	char nt[NAME_LEN];
	char what[3 * NAME_LEN];

	if (t->net < 0 && s->net >= 0) {
		s = &js->j[k];
		t = &js->j[i];
	}
	if (touch_told(js, s->net < 0 ? -2 - (int)(s - js->j) : s->net,
		       t->net)) {
		return;
	}
	joint_name(dr, s, ns, sizeof ns);
	joint_name(dr, t, nt, sizeof nt);
	if (s->net < 0) {
		(void)snprintf(what, sizeof what, "%s, on no net, touches %s",
			       ns, nt);
	} else {
		(void)snprintf(what, sizeof what,
			       "nets %s and %s touch: %s meets %s",
			       dr->sch.net[s->net].name,
			       dr->sch.net[t->net].name, ns, nt);
	}
	join_fault(dr, s, what, xy);
}

// Joins the joints that touch, and those of the flags of one name;
// tells each touch of two nets, and of a pin of no net with anything.
static void join_joints(struct draw *dr, struct joints *js)
{
	for (size_t i = 0; i < js->n; i++) {
		for (size_t k = i + 1; k < js->n; k++) {
			const struct joint *s = &js->j[i];
			const struct joint *t = &js->j[k];
			int xy[2] = { 0, 0 };
			int named = s->kind == JOINT_FLAG &&
				    t->kind == JOINT_FLAG &&
				    !strcmp(dr->sch.part[s->part].name,
					    dr->sch.part[t->part].name);

			if (!named && !joints_touch(s, t, xy)) {
				continue;
			}
			if (!named && (s->net != t->net || s->net < 0)) {
				tell_touch(dr, js, i, k, xy);
			}
			js->up[joint_root(js, i)] = joint_root(js, k);
		}
	}
}

// Whether joint t is the pin of the name n, or a flag of its text.
static int name_joint(const struct draw *dr, const struct joint *t, size_t n)
{
	const struct sch_netname *nn = &dr->sch.netname[n];

	if (t->kind == JOINT_FLAG) {
		return !strcmp(dr->sch.part[t->part].name, nn->text);
	}
	return t->kind == JOINT_PIN && t->part == nn->part && t->pin == nn->pin;
}

// Joins the pins of the names of one text drawn, and the flags of that
// name: the names join them as flags of one name do.
static void join_names(struct draw *dr, struct joints *js)
{
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		size_t first = js->n;
		double b[4];

		if (dr->sch.netname[n].note || !name_box(dr, n, b)) {
			continue;
		}
		for (size_t i = 0; i < js->n; i++) {
			int same = 0;

			for (size_t m = 0; m < dr->sch.nnetname; m++) {
				same = same ||
				       (!dr->sch.netname[m].note &&
					!strcmp(dr->sch.netname[m].text,
						dr->sch.netname[n].text) &&
					name_box(dr, m, b) &&
					name_joint(dr, &js->j[i], m));
			}
			if (!same && !name_joint(dr, &js->j[i], n)) {
				continue;
			}
			if (first == js->n) {
				first = i;
			}
			js->up[joint_root(js, i)] = joint_root(js, first);
		}
	}
}

// Whether joints s and t are copies of one pin common to the units of a
// part: one pin of the package.
static int unit_copies(const struct draw *dr, const struct joint *s,
		       const struct joint *t)
{
	const struct sch_part *p = &dr->sch.part[s->part];
	const struct sch_part *q = &dr->sch.part[t->part];

	return s->kind == JOINT_PIN && t->kind == JOINT_PIN &&
	       s->part != t->part && p->first_unit >= 0 &&
	       p->first_unit == q->first_unit &&
	       p->dev->shape->common[s->pin] &&
	       !strcmp(p->dev->shape->pin[s->pin].name,
		       q->dev->shape->pin[t->pin].name);
}

// Joins the copies of each pin common to the units of a part, as the
// one pin they are.
static void join_units(const struct draw *dr, struct joints *js)
{
	for (size_t i = 0; i < js->n; i++) {
		for (size_t k = i + 1; k < js->n; k++) {
			if (unit_copies(dr, &js->j[i], &js->j[k])) {
				js->up[joint_root(js, i)] = joint_root(js, k);
			}
		}
	}
}

// Tells each pin and flag of a net that is not on the wires of the net,
// and each wire of a net that joins none of its pins: all but those of
// the piece of the drawing that holds the most pins and flags of the
// net.  count is room for a count for each joint.
static void tell_apart(struct draw *dr, struct joints *js, size_t *count)
{
	char *told = sch_alloc(js->n + 1);

	for (size_t k = 0; k < dr->sch.nnet; k++) {
		size_t best = js->n;

		memset(count, 0, js->n * sizeof *count);
		memset(told, 0, js->n);
		for (size_t i = 0; i < js->n; i++) {
			if (js->j[i].net == (int)k &&
			    js->j[i].kind != JOINT_WIRE) {
				count[joint_root(js, i)]++;
			}
		}
		for (size_t i = 0; i < js->n; i++) {
			size_t r = joint_root(js, i);

			if (count[r] &&
			    (best == js->n || count[r] > count[best])) {
				best = r;
			}
		}
		for (size_t i = 0; best < js->n && i < js->n; i++) {
			const struct joint *t = &js->j[i];
			size_t r = joint_root(js, i);
			char nt[NAME_LEN];
			char what[2 * NAME_LEN];

			if (t->net != (int)k || r == best ||
			    (t->kind == JOINT_WIRE && told[r]) ||
			    (t->kind != JOINT_WIRE && dr->noway &&
			     dr->noway[k])) {
				continue;
			}
			told[r] = 1;
			joint_name(dr, t, nt, sizeof nt);
			if (t->kind == JOINT_WIRE) {
				(void)snprintf(what, sizeof what,
					       "%s joins none of its pins", nt);
			} else {
				(void)snprintf(what, sizeof what,
					       "%s is not on the wires of its "
					       "net %s",
					       nt, dr->sch.net[k].name);
			}
			join_fault(dr, t, what, t->a);
		}
	}
	free(told);
}

// The arms of joint t at the point xy on it: one if a wire ends there,
// two if it runs through, two for a pin or a flag, which a wire ends at.
static int joint_arms(const struct joint *t, const int *xy)
{
	int end = (xy[0] == t->a[0] && xy[1] == t->a[1]) ||
		  (xy[0] == t->b[0] && xy[1] == t->b[1]);

	return t->kind == JOINT_WIRE && end ? 1 : 2;
}

// Tells each junction dot drawn on a joint of another net, and each end
// of a wire that touches nothing: no other wire and no pin or flag.
static void tell_ends(struct draw *dr, struct joints *js)
{
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];
		struct joint jt = { { 0, 0 }, { 0, 0 }, JOINT_WIRE, 0, 0, 0, 0 };

		jt.net = (int)p->net;
		jt.poly = i;
		for (size_t j = 0; p->n > 1 && j < p->n; j += p->n - 1) {
			const int *xy = &p->xy[2 * j];
			int dot = dot_drawn(dr, (struct poly_end){ i, j });
			int arms_here = 0;
			char what[2 * NAME_LEN];

			for (size_t k = 0; k < js->n; k++) {
				const struct joint *t = &js->j[k];

				if (!joint_on(t, xy)) {
					continue;
				}
				arms_here += joint_arms(t, xy);
				if (dot && t->net != (int)p->net) {
					char nt[NAME_LEN];

					joint_name(dr, t, nt, sizeof nt);
					(void)snprintf(what, sizeof what,
						       "a junction dot of %s "
						       "stands on %s",
						       dr->sch.net[p->net].name,
						       nt);
					join_fault(dr, &jt, what, xy);
					dot = 0;
				}
			}
			if (arms_here < 2) {
				(void)snprintf(what, sizeof what,
					       "a wire of %s ends in mid-air",
					       dr->sch.net[p->net].name);
				join_fault(dr, &jt, what, xy);
			}
		}
	}
}

// Checks that the drawing joins what the netlist joins, from what is
// drawn alone: a pin or a flag is on each wire that runs through or ends
// at it, two wires join where the end of one lies on the other (a dot
// where three arms or more meet), pins at one point join, and flags of
// one name join, and so do the names of one text drawn on wires and the
// flags of that name, and the copies of a pin common to the units of a
// part.  Each touch of two nets is a fault, so are a pin or a
// flag not on the wires of its net, a wire that joins none of its net's
// pins, a junction dot on a wire of another net and a wire that ends in
// mid-air.
static void check_joins(struct draw *dr)
{
	struct joints js = { NULL, 0, NULL, NULL, 0 };
	size_t *count = NULL;

	make_joints(dr, &js);
	js.up = sch_alloc((js.n + 1) * sizeof *js.up);
	count = sch_alloc((js.n + 1) * sizeof *count);
	for (size_t i = 0; i < js.n; i++) {
		js.up[i] = i;
	}
	join_joints(dr, &js);
	join_names(dr, &js);
	join_units(dr, &js);
	tell_apart(dr, &js, count);
	tell_ends(dr, &js);
	free(count);
	free(js.up);
	free(js.told);
	free(js.j);
}

// A thing of the drawing on one axis: its span, in grid units, the
// part (with its label and the text of its flag) or the wire it is,
// whether it is a flag, and the block it falls in.
struct span {
	double lo, hi;
	size_t i;
	int wire, flag, block;
};

static int by_lo(const void *lhs, const void *rhs)
{
	const struct span *p = lhs;
	const struct span *q = rhs;
	int f = (p->flag > q->flag) - (p->flag < q->flag);

	return f ? f : (p->lo > q->lo) - (p->lo < q->lo);
}

// The spans of the parts, with their pins, and of the wires of the
// drawing on axis a, the flags last; their number comes back.
static size_t spans(struct draw *dr, size_t a, struct span *sp)
{
	size_t n = 0;

	for (size_t i = 0; i < dr->sch.npart; i++) {
		double b[4];
		double t[4];
		struct text_at ta = { NAN, NAN, 0, 0 };
		int flag = dr->sch.part[i].dev->shape->flag != NULL;

		body(dr, i, b);
		for (size_t p = 0; p < dr->sch.part[i].dev->shape->npin; p++) {
			int px = 0;
			int py = 0;

			{
				struct sch_at pin_at =
					sch_pin_at(&dr->sch.part[i], p);
				px = pin_at.x;
				py = pin_at.y;
			}
			b[0] = fmin(b[0], px * GRID);
			b[1] = fmin(b[1], py * GRID);
			b[2] = fmax(b[2], px * GRID);
			b[3] = fmax(b[3], py * GRID);
		}
		if (label(dr, i, t) ||
		    (flag && flag_box(dr, &dr->sch.part[i], t, &ta))) {
			b[0] = fmin(b[0], t[0]);
			b[1] = fmin(b[1], t[1]);
			b[2] = fmax(b[2], t[2]);
			b[3] = fmax(b[3], t[3]);
		}
		for (size_t k = 0; k < dr->sch.nnetname; k++) {
			if (dr->sch.netname[k].part == i &&
			    name_box(dr, k, t)) {
				b[0] = fmin(b[0], t[0]);
				b[1] = fmin(b[1], t[1]);
				b[2] = fmax(b[2], t[2]);
				b[3] = fmax(b[3], t[3]);
			}
		}
		sp[n++] = (struct span){ b[a] / GRID, b[a + 2] / GRID,
					 i,	      0,
					 flag,	      0 };
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		struct span w = { FAR_GRID, -FAR_GRID, i, 1, 0, 0 };

		for (size_t j = 0; j < dr->polys[i].n; j++) {
			w.lo = fmin(w.lo, dr->polys[i].xy[(2 * j) + a]);
			w.hi = fmax(w.hi, dr->polys[i].xy[(2 * j) + a]);
		}
		sp[n++] = w;
	}
	qsort(sp, n, sizeof *sp, by_lo);
	return n;
}

// Moves thing s by d grid units along axis a.
static void move_span(struct draw *dr, size_t a, const struct span *s, int d)
{
	if (s->wire) {
		for (size_t j = 0; j < dr->polys[s->i].n; j++) {
			dr->polys[s->i].xy[(2 * j) + a] += d;
		}
	} else {
		*(a ? &dr->sch.part[s->i].y : &dr->sch.part[s->i].x) += d;
		*(a ? &dr->labels[s->i].y : &dr->labels[s->i].x) += d * GRID;
	}
}

// Spreads the blocks of the drawing along axis a (0 across, 1 up): the
// runs of parts and wires that nothing else of the drawing overlaps on
// that axis.  A flag (a ground, a supply or a port) makes no block of
// its own: it goes with the block it overlaps, or else the nearest.  The
// free length of the room of the sheet is shared equally by the two
// margins and the gaps between the blocks, a gap wider than its share
// closing up to it, if the share is SPREAD_MIN or more.  No wire runs
// across a gap, so the blocks move whole.  The drawing is centered in
// the room later, so the margins come out as wide as the gaps.
// The blocks of the spans: where each starts and ends, and their number.
struct blocks {
	double *lo, *end;
	size_t n;
};

// Gathers the spans sp[0] .. sp[n-1] but the flags (which come last, as
// they are sorted) into blocks that overlap none of the others.
static void make_blocks(struct span *sp, size_t n, struct blocks *bl)
{
	double high = -FAR_GRID;

	for (size_t k = 0; k < n && !sp[k].flag; k++) {
		if (sp[k].lo > high) {
			bl->lo[bl->n++] = sp[k].lo;
		}
		sp[k].block = (int)bl->n - 1;
		high = fmax(high, sp[k].hi);
		bl->end[bl->n - 1] = high;
	}
}

// How far the flag span f lies outside block m, -1 if it overlaps it.
static double block_dist(const struct span *f, const struct blocks *bl,
			 size_t m)
{
	double mid = (f->lo + f->hi) / 2;

	if (f->hi < bl->lo[m]) {
		return bl->lo[m] - mid;
	}
	if (f->lo > bl->end[m]) {
		return mid - bl->end[m];
	}
	return -1;
}

// Puts each flag span in the block nearest it, and widens the blocks to
// their spans.
static void place_flags(struct span *sp, size_t n, struct blocks *bl)
{
	for (size_t k = 0; k < n; k++) {
		double best = FAR_GRID;

		for (size_t m = 0; sp[k].flag && m < bl->n; m++) {
			double d = block_dist(&sp[k], bl, m);

			if (d < best) {
				best = d;
				sp[k].block = (int)m;
			}
		}
	}
	for (size_t k = 0; k < n; k++) {
		bl->lo[sp[k].block] = fmin(bl->lo[sp[k].block], sp[k].lo);
		bl->end[sp[k].block] = fmax(bl->end[sp[k].block], sp[k].hi);
	}
}

// Makes one block of the blocks from that of each part tied to another
// (a unit placed of a part, or a part an align statement lines up with
// another) to that of the other, and all between, so the spread keeps
// the two at the room they were placed at.
static void tie_blocks(const struct draw *dr, struct span *sp, size_t n,
		       struct blocks *bl)
{
	int *of = sch_alloc((dr->sch.npart + 1) * sizeof *of);
	int *to = sch_alloc((bl->n + 1) * sizeof *to);
	size_t m = 0;

	for (size_t i = 0; i < dr->sch.npart; i++) {
		of[i] = -1;
	}
	for (size_t k = 0; k < n; k++) {
		if (!sp[k].wire) {
			of[sp[k].i] = sp[k].block;
		}
	}
	for (size_t b = 0; b < bl->n; b++) {
		to[b] = (int)b;
	}
	for (size_t j = 0; j < 2 * dr->sch.npart; j++) {
		size_t i = j % dr->sch.npart;
		long t = j < dr->sch.npart ? dr->sch.part[i].tie :
					     dr->sch.part[i].aligned;
		int low = 0;
		int high = 0;

		if (t < 0 || of[i] < 0 || of[t] < 0) {
			continue;
		}
		low = of[i] < of[t] ? of[i] : of[t];
		high = of[i] < of[t] ? of[t] : of[i];
		for (int b = low + 1; b <= high; b++) {
			to[b] = to[low];
		}
	}
	// The blocks that stand, in order, each from its first to its last.
	for (size_t b = 0; b < bl->n; b++) {
		if (to[b] == (int)b) {
			bl->lo[m] = bl->lo[b];
			bl->end[m] = bl->end[b];
			to[b] = (int)m++;
		} else {
			to[b] = to[to[b]];
			bl->end[to[b]] = fmax(bl->end[to[b]], bl->end[b]);
		}
	}
	bl->n = m;
	for (size_t k = 0; k < n; k++) {
		sp[k].block = to[sp[k].block];
	}
	free(of);
	free(to);
}

// Moves the blocks of the spans so that the gaps between them are gap.
static void move_blocks(struct draw *dr, size_t a, const struct span *sp,
			size_t n, const struct blocks *bl, double gap)
{
	int *shift = sch_alloc((bl->n + 1) * sizeof *shift);

	for (size_t m = 1; m < bl->n; m++) {
		shift[m] = shift[m - 1] +
			   (int)floor(gap - (bl->lo[m] - bl->end[m - 1]));
	}
	for (size_t k = 0; k < n; k++) {
		move_span(dr, a, &sp[k], shift[sp[k].block]);
	}
	free(shift);
}

// Leaves the row at the bottom and the blocks in the corners out of the
// spans sp[0] .. sp[n-1], which keep their order; their number comes
// back.
static size_t row_out(const struct draw *dr, struct span *sp, size_t n)
{
	size_t m = 0;

	for (size_t k = 0; k < n; k++) {
		if (!in_row(dr, sp[k].wire, sp[k].i) &&
		    !in_corner(dr, sp[k].wire, sp[k].i)) {
			sp[m++] = sp[k];
		}
	}
	return m;
}

static void spread(struct draw *dr, size_t a)
{
	double room[4];
	double paper[2];
	double sum = 0;
	double gap = NAN;
	size_t n = 0;
	struct span *sp =
		sch_alloc((dr->sch.npart + dr->npolys + 1) * sizeof *sp);
	struct blocks bl = { NULL, NULL, 0 };
	int ok = 1;

	sheet(dr, room, paper, 0);
	n = row_out(dr, sp, spans(dr, a, sp));
	bl.lo = sch_alloc((n + 1) * sizeof *bl.lo);
	bl.end = sch_alloc((n + 1) * sizeof *bl.end);
	make_blocks(sp, n, &bl);
	if (bl.n) {
		place_flags(sp, n, &bl);
		tie_blocks(dr, sp, n, &bl);
	}
	for (size_t m = 0; m < bl.n; m++) {
		sum += bl.end[m] - bl.lo[m];
		ok = ok && (m == 0 || bl.lo[m] > bl.end[m - 1]);
	}
	gap = ((room[a + 2] - room[a]) / (GRID * dr->sch.scale) - sum) /
	      (double)(bl.n + 1);
	if (ok && bl.n > 1 && gap >= SPREAD_MIN) {
		move_blocks(dr, a, sp, n, &bl, gap);
		if (dr->verbose) {
			(void)fprintf(stderr,
				      "%s: %zu blocks %s, %.0f grid apart\n",
				      dr->sch.file, bl.n,
				      a ? "up the sheet" : "across the sheet",
				      gap);
		}
	}
	free(sp);
	free(bl.lo);
	free(bl.end);
}

// Whether a part marked in in is lined up with part i on axis a by an
// align statement.
static int lined_by(const struct draw *dr, int a, const char *in, size_t i)
{
	for (size_t k = 0; a >= 0 && k < dr->sch.npart; k++) {
		if (in[k] && dr->sch.part[k].align_to[a] == (long)i) {
			return 1;
		}
	}
	return 0;
}

// Marks in in the parts of the group of part i but flags and the row at
// the bottom, those not marked yet with 1.
static void group_in(const struct draw *dr, size_t i, char *in)
{
	const char *name = dr->sch.part[i].name;
	const char *dot = strrchr(name, '.');
	size_t len = dot ? (size_t)(dot - name) + 1 : 0;

	for (size_t k = 0; k < dr->sch.npart; k++) {
		const struct sch_part *q = &dr->sch.part[k];

		if (!in[k] && !in_row(dr, 0, k) && !q->dev->shape->flag &&
		    !strncmp(q->name, name, len) &&
		    !strchr(q->name + len, '.')) {
			in[k] = 1;
		}
	}
	in[i] = (char)(in[i] ? in[i] : 1);
}

// Whether part i is of a group other than that of centre statement c
// and the groups round it: a part of another group tied to the group
// stays, its group's place its own.
static int other_group(const struct draw *dr, const struct sch_centre *c,
		       size_t i)
{
	const char *name = dr->sch.part[i].name;
	const char *dot = strrchr(name, '.');
	size_t len = dot ? (size_t)(dot - name) : 0;

	return len && strncmp(name, c->group, len) != 0 &&
	       strncmp(name, c->group, strlen(c->group)) != 0;
}

// Marks in in the parts of the block of the group of centre statement
// c: the group's parts (2), and the parts tied to one of them (1), but
// none for a group standing over another, and for one standing low only
// those standing below (or left of) the middle of its own on its axis,
// on the side it moves to, with
// the parts of the group of a part an align statement lines up with one
// of them on the axis of c, so the line holds; no flags.
static void centre_parts(const struct draw *dr, const struct sch_centre *c,
			 char *in)
{
	size_t len = strlen(c->group);
	int more = 1;
	int low = INT_MAX;
	int high = INT_MIN;

	for (size_t i = 0; i < dr->sch.npart; i++) {
		const struct sch_part *q = &dr->sch.part[i];

		in[i] = (char)(!in_row(dr, 0, i) && !q->dev->shape->flag &&
					       !strncmp(q->name, c->group,
							len) &&
					       q->name[len] == '.' ?
				       2 :
				       0);
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		int v = c->axis == 0 ? dr->sch.part[i].x : dr->sch.part[i].y;

		low = in[i] == 2 && v < low ? v : low;
		high = in[i] == 2 && v > high ? v : high;
	}
	low = low < high ? low + ((high - low) / 2) : low;
	while (more) {
		more = 0;
		for (size_t i = 0; i < dr->sch.npart; i++) {
			long t = dr->sch.part[i].tie;
			long l = c->axis >= 0 ?
					 dr->sch.part[i].align_to[c->axis] :
					 -1;

			if (in[i] || in_row(dr, 0, i) ||
			    dr->sch.part[i].dev->shape->flag) {
				continue;
			}
			if (t >= 0 && in[t] && !c->over &&
			    !other_group(dr, c, i) &&
			    (!c->low ||
			     (c->axis == 0 ? dr->sch.part[i].x :
					     dr->sch.part[i].y) < low)) {
				in[i] = 1;
				more = 1;
			}
			if ((l >= 0 && in[l]) || lined_by(dr, c->axis, in, i)) {
				group_in(dr, i, in);
				more = 1;
			}
		}
	}
}

// Takes out of the block marked in in each part tied to it that a group
// of wired pins joins to a part outside it, with what is tied to it,
// until none is left; returns a part of the group's own (2) so wired,
// which cannot be taken out, or -1.  Flags count for neither.
static long wired_out(const struct draw *dr, char *in)
{
	int more = 1;

	while (more) {
		more = 0;
		for (size_t g = 0; g < dr->ngroups; g++) {
			const struct group *gr = &dr->groups[g];
			const struct sch_net *t = &dr->sch.net[gr->net];
			int any_in = 0;
			int any_out = 0;

			for (size_t j = 0; j < gr->nend; j++) {
				size_t k = t->end[gr->end[j]].part;

				if (!dr->sch.part[k].dev->shape->flag) {
					any_in = any_in || in[k];
					any_out = any_out || !in[k];
				}
			}
			for (size_t j = 0; any_in && any_out && j < gr->nend;
			     j++) {
				size_t k = t->end[gr->end[j]].part;

				if (in[k] == 2) {
					return (long)k;
				}
				more = more || in[k];
				in[k] = 0;
			}
		}
		for (size_t i = 0; i < dr->sch.npart; i++) {
			long t = dr->sch.part[i].tie;

			if (in[i] == 1 && t >= 0 && !in[t]) {
				in[i] = 0;
				more = 1;
			}
		}
	}
	return -1;
}

// Marks in in the flags of the parts marked: each on a pin of one, or
// wired with its pins alone.
static void centre_flags(const struct draw *dr, char *in)
{
	for (size_t g = 0; g < dr->ngroups; g++) {
		const struct group *gr = &dr->groups[g];
		const struct sch_net *t = &dr->sch.net[gr->net];
		int any_in = 0;
		int any_out = 0;

		for (size_t j = 0; j < gr->nend; j++) {
			size_t k = t->end[gr->end[j]].part;

			if (!dr->sch.part[k].dev->shape->flag) {
				any_in = any_in || in[k];
				any_out = any_out || !in[k];
			}
		}
		for (size_t j = 0; any_in && !any_out && j < gr->nend; j++) {
			size_t k = t->end[gr->end[j]].part;

			in[k] = (char)(in[k] ? in[k] : 1);
		}
	}
	for (size_t f = 0; f < dr->sch.npart; f++) {
		struct sch_at fa;

		if (!dr->sch.part[f].dev->shape->flag ||
		    !dr->sch.part[f].dev->shape->npin) {
			continue;
		}
		fa = sch_pin_at(&dr->sch.part[f], 0);
		for (size_t k = 0; !in[f] && k < dr->sch.npart; k++) {
			for (size_t p = 0;
			     in[k] && !dr->sch.part[k].dev->shape->flag &&
			     p < dr->sch.part[k].dev->shape->npin;
			     p++) {
				struct sch_at at =
					sch_pin_at(&dr->sch.part[k], p);

				if (at.x == fa.x && at.y == fa.y) {
					in[f] = 1;
				}
			}
		}
	}
}

// Whether wire i is of the block marked in in: of a net all of whose
// pins are of it, or on a pin of one of its parts.
static int wire_in(const struct draw *dr, size_t i, const char *in)
{
	const struct sch_net *t = &dr->sch.net[dr->polys[i].net];
	int all = 1;

	for (size_t j = 0; j < t->nend; j++) {
		all = all && in[t->end[j].part];
	}
	for (size_t k = 0; !all && k < dr->sch.npart; k++) {
		for (size_t q = 0;
		     in[k] && q < dr->sch.part[k].dev->shape->npin; q++) {
			struct sch_at at = sch_pin_at(&dr->sch.part[k], q);

			all = on_poly(&dr->polys[i], at.x, at.y);
			if (all) {
				break;
			}
		}
	}
	return all;
}

// Whether wires i and j of one net meet end to end, as the pieces of
// a tree do at its junctions and bends.
static int wires_meet(const struct draw *dr, size_t i, size_t j)
{
	const struct poly *p = &dr->polys[i];
	const struct poly *q = &dr->polys[j];

	if (p->net != q->net || !p->n || !q->n) {
		return 0;
	}
	for (int a = 0; a < 2; a++) {
		const int *e = &p->xy[a ? 2 * (p->n - 1) : 0];

		for (int b = 0; b < 2; b++) {
			const int *f = &q->xy[b ? 2 * (q->n - 1) : 0];

			if (e[0] == f[0] && e[1] == f[1]) {
				return 1;
			}
		}
	}
	return 0;
}

// Marks in win the wires of the block marked in in: each wire_in, and
// each of a tree of wires joined end to end that meets pins of parts of
// the block and of no part outside it (flags count for neither), as a
// piece between two junctions of the block's own net.
static void block_wires(const struct draw *dr, const char *in, char *win)
{
	size_t n = dr->npolys;
	size_t *tree = sch_alloc((n + 1) * sizeof *tree);
	char *within = sch_alloc(n + 1);
	char *outside = sch_alloc(n + 1);

	for (size_t i = 0; i < n; i++) {
		tree[i] = i;
	}
	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < n; i++) {
			for (size_t j = 0; j < n; j++) {
				if (tree[j] < tree[i] && wires_meet(dr, i, j)) {
					tree[i] = tree[j];
					more = 1;
				}
			}
		}
	}
	for (size_t k = 0; k < dr->sch.npart; k++) {
		const struct sch_part *q = &dr->sch.part[k];

		for (size_t p = 0;
		     !q->dev->shape->flag && p < q->dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(q, p);

			for (size_t i = 0; i < n; i++) {
				if (on_poly(&dr->polys[i], at.x, at.y)) {
					within[tree[i]] |= (char)(in[k] != 0);
					outside[tree[i]] |= (char)(in[k] == 0);
				}
			}
		}
	}
	for (size_t i = 0; i < n; i++) {
		win[i] = (char)(!in_row(dr, 1, i) &&
				(wire_in(dr, i, in) ||
				 (within[tree[i]] && !outside[tree[i]])));
	}
	free(tree);
	free(within);
	free(outside);
}

// The box of wire i in points.
static void wire_box(const struct draw *dr, size_t i, double b[4])
{
	b[0] = b[1] = FAR_PT;
	b[2] = b[3] = -FAR_PT;
	for (size_t j = 0; j < dr->polys[i].n; j++) {
		for (size_t x = 0; x < 2; x++) {
			double v = dr->polys[i].xy[(2 * j) + x] * GRID;

			b[x] = fmin(b[x], v);
			b[x + 2] = fmax(b[x + 2], v);
		}
	}
}

// The box of thing i in points: of the parts, the body with its pins
// and the text of a flag (i), then the labels (npart + i), then the
// wires; empty for a part with no label.
static void any_box(struct draw *dr, size_t i, double b[4])
{
	size_t np = dr->sch.npart;

	if (i >= 2 * np) {
		wire_box(dr, i - (2 * np), b);
	} else if (i >= np) {
		if (!label(dr, i - np, b)) {
			b[0] = b[1] = FAR_PT;
			b[2] = b[3] = -FAR_PT;
		}
	} else {
		struct text_at ta = { NAN, NAN, 0, 0 };
		double t[4];

		body(dr, i, b);
		for (size_t p = 0; p < dr->sch.part[i].dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(&dr->sch.part[i], p);

			b[0] = fmin(b[0], at.x * GRID);
			b[1] = fmin(b[1], at.y * GRID);
			b[2] = fmax(b[2], at.x * GRID);
			b[3] = fmax(b[3], at.y * GRID);
		}
		if (dr->sch.part[i].dev->shape->flag &&
		    flag_box(dr, &dr->sch.part[i], t, &ta)) {
			b[0] = fmin(b[0], t[0]);
			b[1] = fmin(b[1], t[1]);
			b[2] = fmax(b[2], t[2]);
			b[3] = fmax(b[3], t[3]);
		}
	}
}

// What ends the free room of a block (free_room) on a side: a thing,
// as any_box numbers them, or the edge of the room, the title block or
// the foot.
enum { WHO_ROOM = -1, WHO_TITLE = -2, WHO_FOOT = -3 };

// Takes v as the free room on side s, ended by w, if it is less.
static void room_end(double r[2], long who[2], int s, double v, long w)
{
	if (v < r[s]) {
		r[s] = v;
		who[s] = w;
	}
}

// The name of thing i of any_box, into s (NAME_LEN): a part or a flag,
// the label of a part, or a wire of a net.
static void thing_name(const struct draw *dr, size_t i, char *s)
{
	size_t np = dr->sch.npart;

	if (i >= 2 * np) {
		(void)snprintf(s, NAME_LEN, "a wire of %s",
			       dr->sch.net[dr->polys[i - (2 * np)].net].name);
	} else if (i >= np) {
		(void)snprintf(s, NAME_LEN, "the label of %s",
			       dr->sch.part[i - np].name);
	} else if (dr->sch.part[i].dev->shape->flag) {
		(void)snprintf(s, NAME_LEN, "the %s %s",
			       dr->sch.part[i].dev->shape->flag,
			       dr->sch.part[i].text ? dr->sch.part[i].text :
						      "");
	} else {
		(void)snprintf(s, NAME_LEN, "%s", dr->sch.part[i].name);
	}
}

// The free room on axis a, in points of the page, before (r[0]) and
// past (r[1]) the block of the parts marked in in and the wires marked
// in win: the least, over the things of the block, between each and
// the nearest thing outside it level with it on the other axis, or
// the edge of the room of the sheet, or of the title block or the foot
// level with it; what ends it on each side into who_out, if not NULL.
// Returns 0 if a thing outside stands on one of the block's, and the
// two, outside first, into way, if not NULL.
static int free_room(struct draw *dr, size_t a, const double room[4],
		     const char *in, const char *win, double r[2],
		     long who_out[2], size_t way[2])
{
	long who[2] = { WHO_ROOM, WHO_ROOM };
	size_t o = 1 - a;
	size_t np = dr->sch.npart;
	size_t nseg = 0;
	size_t n = 2 * np;
	double u = GRID * dr->sc;
	const double org[2] = { dr->ox, dr->oy };
	double *bx = NULL;
	char *mine = NULL;
	size_t *of = NULL; // The wire of each thing past the labels.
	int ok = 1;

	for (size_t i = 0; i < dr->npolys; i++) {
		nseg += dr->polys[i].n ? dr->polys[i].n - 1 : 0;
	}
	n += nseg;
	bx = sch_alloc((4 * n + 1) * sizeof *bx);
	mine = sch_alloc(n + 1);
	of = sch_alloc((nseg + 1) * sizeof *of);
	nseg = 0;
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		// Each piece of a wire is a thing of its own, so what
		// stands in a bend of it does not stand on it.
		for (size_t j = 0; j + 1 < p->n; j++) {
			double *b = &bx[4 * ((2 * np) + nseg)];

			for (size_t x = 0; x < 2; x++) {
				b[x] = fmin(p->xy[(2 * j) + x],
					    p->xy[(2 * j) + 2 + x]) *
				       GRID;
				b[x + 2] = fmax(p->xy[(2 * j) + x],
						p->xy[(2 * j) + 2 + x]) *
					   GRID;
			}
			of[nseg++] = i;
		}
	}
	r[0] = r[1] = FAR_PT;
	for (size_t i = 0; i < n; i++) {
		int wire = i >= 2 * np;
		size_t k = wire ? of[i - (2 * np)] : i % np;

		if (!wire) {
			any_box(dr, i, &bx[4 * i]);
		}
		for (size_t x = 0; x < 4; x++) {
			bx[(4 * i) + x] =
				org[x % 2] + (bx[(4 * i) + x] / GRID * u);
		}
		mine[i] = (char)(wire ? win[k] : in[k] != 0);
	}
	for (size_t i = 0; ok && i < n; i++) {
		const double *m = &bx[4 * i];

		if (!mine[i] || m[2] < m[0]) {
			continue;
		}
		room_end(r, who, 0, m[a] - room[a], WHO_ROOM);
		room_end(r, who, 1, room[a + 2] - m[a + 2], WHO_ROOM);
		for (int f = 0; f < 2; f++) {
			const double *t = f ? dr->foot : dr->title;
			long w = f ? WHO_FOOT : WHO_TITLE;

			if (t[2] <= t[0] || t[o] >= m[o + 2] ||
			    t[o + 2] <= m[o]) {
				continue;
			}
			if (t[a] >= m[a + 2]) {
				room_end(r, who, 1, t[a] - m[a + 2], w);
			} else if (t[a + 2] <= m[a]) {
				room_end(r, who, 0, m[a] - t[a + 2], w);
			}
		}
		for (size_t j = 0; ok && j < n; j++) {
			const double *c = &bx[4 * j];
			int wire = j >= 2 * np;

			if (mine[j] || c[2] < c[0] ||
			    in_row(dr, wire,
				   wire ? of[j - (2 * np)] : j % np) ||
			    c[o] >= m[o + 2] || c[o + 2] <= m[o]) {
				continue;
			}
			if (c[a + 2] <= m[a]) {
				room_end(
					r, who, 0, m[a] - c[a + 2],
					(long)(j < 2 * np ?
						       j :
						       (2 *
							np) + of[j - (2 * np)]));
			} else if (c[a] >= m[a + 2]) {
				room_end(
					r, who, 1, c[a] - m[a + 2],
					(long)(j < 2 * np ?
						       j :
						       (2 *
							np) + of[j - (2 * np)]));
			} else {
				ok = 0;
				if (way) {
					way[0] =
						j < 2 * np ?
							j :
							(2 *
							 np) + of[j - (2 * np)];
					way[1] =
						i < 2 * np ?
							i :
							(2 *
							 np) + of[i - (2 * np)];
				}
			}
		}
	}
	free(bx);
	free(mine);
	free(of);
	if (who_out) {
		who_out[0] = who[0];
		who_out[1] = who[1];
	}
	return ok;
}

// Moves the parts marked in in and the wires marked in win by d grid
// units along axis a.
static void move_marked(struct draw *dr, size_t a, const char *in,
			const char *win, int d)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		struct span sp = { 0, 0, i, 0, 0, 0 };

		if (in[i]) {
			move_span(dr, a, &sp, d);
		}
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		struct span sp = { 0, 0, i, 1, 0, 0 };

		if (win[i]) {
			move_span(dr, a, &sp, d);
		}
	}
}

// Marks in in the parts of the block in corner c of the room of the
// sheet (SCH_CORNER_LEFT or SCH_CORNER_RIGHT), and in win its wires;
// returns whether it has any.
static int corner_marks(const struct draw *dr, int c, char *in, char *win)
{
	int any = 0;

	for (size_t i = 0; i < dr->sch.npart; i++) {
		in[i] = (char)(dr->sch.part[i].corner == c);
		any |= in[i];
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		win[i] = (char)(wire_corner(dr, i) == c);
	}
	return any;
}

// Moves the things marked in in and win by d grid units on axis a, as
// the block in corner c, and counts it.
static void corner_move(struct draw *dr, int c, size_t a, const char *in,
			const char *win, int d)
{
	move_marked(dr, a, in, win, d);
	dr->corner_moved[c][a] += d;
}

// The box, in points of the page, the blocks in the corners of the
// sheet stand tucked into: the frame's inner line, CORNER_GAP units
// inside it, or with no frame the room with the drawing's margin
// (extent) inside it; the bottom is the room's.
static void corner_box(const struct draw *dr, const double room[4],
		       double cb[4])
{
	double u = GRID * dr->sc;
	int framed = dr->frame[2] > dr->frame[0] && dr->frame[3] > dr->frame[1];

	cb[0] = framed ? dr->frame[0] + (CORNER_GAP * u) :
			 room[0] + (MARGIN_X * u);
	cb[1] = room[1];
	cb[2] = framed ? dr->frame[2] - (CORNER_GAP * u) :
			 room[2] - (MARGIN_X * u);
	cb[3] = framed ? dr->frame[3] - (CORNER_GAP * u) :
			 room[3] - (MARGIN_Y * u);
}

// Stands each block in a corner of the room of the sheet there, at the
// top, the box of its bodies and text flush with the corner of
// corner_box, unless the blocks are held.
static void corner_stand(struct draw *dr, const double room[4])
{
	size_t np = dr->sch.npart;
	char *in = sch_alloc(np + 1);
	char *win = sch_alloc(dr->npolys + 1);
	double u = GRID * dr->sc;
	double cb[4];

	corner_box(dr, room, cb);
	for (int c = SCH_CORNER_LEFT; !dr->corner_held && c <= SCH_CORNER_RIGHT;
	     c++) {
		double g[4] = { FAR_GRID, FAR_GRID, -FAR_GRID, -FAR_GRID };
		int d = 0;

		if (!corner_marks(dr, c, in, win)) {
			continue;
		}
		for (size_t i = 0; i < (2 * np) + dr->npolys; i++) {
			double b[4];

			if (i < 2 * np ? !in[i % np] : !win[i - (2 * np)]) {
				continue;
			}
			any_box(dr, i, b);
			if (b[2] < b[0]) {
				continue;
			}
			for (int k = 0; k < 4; k++) {
				g[k] = k < 2 ? fmin(g[k], b[k] / GRID) :
					       fmax(g[k], b[k] / GRID);
			}
		}
		if (c == SCH_CORNER_RIGHT) {
			d = (int)floor(((cb[2] - dr->ox) / u) - g[2]);
		} else {
			d = (int)ceil(((cb[0] - dr->ox) / u) - g[0]);
		}
		corner_move(dr, c, 0, in, win, d);
		d = (int)floor(((cb[3] - dr->oy) / u) - g[3]);
		corner_move(dr, c, 1, in, win, d);
	}
	free(in);
	free(win);
}

// Marks the wires of the blocks in the corners of the room of the
// sheet, those wholly of their parts (block_wires).
static void find_corner(struct draw *dr)
{
	char *in = sch_alloc(dr->sch.npart + 1);
	char *win = sch_alloc(dr->npolys + 1);

	free(dr->wire_corner);
	dr->wire_corner = sch_alloc((dr->npolys + 1) * sizeof *dr->wire_corner);
	dr->nwire_corner = dr->npolys;
	for (int c = SCH_CORNER_LEFT; c <= SCH_CORNER_RIGHT; c++) {
		for (size_t i = 0; i < dr->sch.npart; i++) {
			in[i] = (char)(dr->sch.part[i].corner == c);
		}
		block_wires(dr, in, win);
		for (size_t i = 0; i < dr->npolys; i++) {
			if (win[i]) {
				dr->wire_corner[i] = c;
			}
		}
	}
	free(in);
	free(win);
}

// Whether the block in corner c, marked in in and win, keeps the
// margin of the drawing (extent) from the rest: below it, and toward
// the middle of the sheet.
static int corner_clear(struct draw *dr, int c, const double room[4],
			const char *in, const char *win)
{
	double u = GRID * dr->sc;
	double r[2];
	long who[2];
	size_t way[2];

	if (!free_room(dr, 1, room, in, win, r, who, way) ||
	    r[0] < (MARGIN_Y * u) - (u / 20)) {
		return 0;
	}
	return free_room(dr, 0, room, in, win, r, who, way) &&
	       r[c == SCH_CORNER_LEFT ? 1 : 0] >= (MARGIN_X * u) - (u / 20);
}

static void room_who(const struct draw *dr, long w, char *t, size_t n);

// Once all stands, if a block in a corner of the room of the sheet does
// not stand clear of the rest there (corner_clear), the blocks are held
// where the reader placed them, over all the rest, and the drawing
// stands in the room again with them; then each moves up and out to
// its corner as far as its free room lets it, short of the margin of
// the drawing from what is in its way, or of corner_box, with a warning naming what is in its way if that is
// short of the corner.
static void corners_clear(struct draw *dr, const double room[4], double e[4])
{
	size_t np = dr->sch.npart;
	char *in = sch_alloc(np + 1);
	char *win = sch_alloc(dr->npolys + 1);
	double u = GRID * dr->sc;
	double cr[4];
	int bad = 0;

	for (int c = SCH_CORNER_LEFT; c <= SCH_CORNER_RIGHT; c++) {
		bad |= corner_marks(dr, c, in, win) &&
		       !corner_clear(dr, c, room, in, win);
	}
	for (int c = SCH_CORNER_LEFT; bad && c <= SCH_CORNER_RIGHT; c++) {
		if (corner_marks(dr, c, in, win)) {
			for (size_t a = 0; a < 2; a++) {
				corner_move(dr, c, a, in, win,
					    -dr->corner_moved[c][a]);
			}
		}
	}
	if (bad) {
		dr->corner_held = 1;
		stand_in_room(dr, room, e);
		keep_off_foot(dr, room, e);
	}
	corner_box(dr, room, cr);
	cr[0] -= MARGIN_X * u;
	cr[2] += MARGIN_X * u;
	cr[3] += MARGIN_Y * u;
	for (int c = SCH_CORNER_LEFT; bad && c <= SCH_CORNER_RIGHT; c++) {
		int s = c == SCH_CORNER_LEFT ? 0 : 1;
		long who[2] = { WHO_ROOM, WHO_ROOM };
		long w[2] = { WHO_ROOM, WHO_ROOM };
		double r[2];
		size_t way[2];
		int d = 0;
		size_t k = 0;
		char t[NAME_LEN];

		if (!corner_marks(dr, c, in, win)) {
			continue;
		}
		(void)free_room(dr, 1, cr, in, win, r, w, way);
		who[1] = w[1];
		d = (int)floor((r[1] / u) - MARGIN_Y);
		corner_move(dr, c, 1, in, win, d > 0 ? d : 0);
		(void)free_room(dr, 0, cr, in, win, r, w, way);
		who[0] = w[s];
		d = (int)floor((r[s] / u) - MARGIN_X);
		corner_move(dr, c, 0, in, win, d <= 0 ? 0 : s ? d : -d);
		for (int a = 1; a >= 0; a--) {
			if (who[a] == WHO_ROOM) {
				continue;
			}
			while (!in[k]) {
				k++;
			}
			room_who(dr, who[a], t, sizeof t);
			(void)fprintf(
				stderr,
				"%s:%d: warning: the block of %s stands "
				"short of the top %s corner of the room of "
				"the sheet: %s is in its way\n",
				dr->sch.file, dr->sch.part[k].line,
				dr->sch.part[k].name, s ? "right" : "left", t);
			break;
		}
	}
	free(in);
	free(win);
}

// Stands the drawing in the room: its middle on the room's, then off
// the title block (clear_title), and the blocks in the corners of the
// room there (corner_stand); its extent into e.
static void stand_in_room(struct draw *dr, const double room[4], double e[4])
{
	extent(dr, e);
	dr->ox = (room[0] + room[2]) / 2 - (e[0] + e[2]) / 2 * GRID * dr->sc;
	dr->oy = (room[1] + room[3]) / 2 - (e[1] + e[3]) / 2 * GRID * dr->sc;
	clear_title(dr, room, e);
	corner_stand(dr, room);
}

// The middle on axis a, in points of the page, of the things marked in
// in (parts, with their labels) and win (wires; NULL for none); NAN if
// there are none.
static double marked_middle(struct draw *dr, size_t a, const char *in,
			    const char *win)
{
	size_t np = dr->sch.npart;
	double org = a ? dr->oy : dr->ox;
	double low = FAR_PT;
	double high = -FAR_PT;

	for (size_t i = 0; i < (2 * np) + dr->npolys; i++) {
		double b[4];
		int wire = i >= 2 * np;

		if (wire ? !win || !win[i - (2 * np)] : !in[i % np]) {
			continue;
		}
		any_box(dr, i, b);
		if (b[2] >= b[0]) {
			low = fmin(low, b[a]);
			high = fmax(high, b[a + 2]);
		}
	}
	return high < low ? NAN : org + ((low + high) / 2 * dr->sc);
}

// Names thing w of free_room, into t of size n.
static void room_who(const struct draw *dr, long w, char *t, size_t n)
{
	size_t np = dr->sch.npart;

	if (w == WHO_ROOM) {
		(void)snprintf(t, n, "the edge of the room of the sheet");
	} else if (w == WHO_TITLE) {
		(void)snprintf(t, n, "the title block");
	} else if (w == WHO_FOOT) {
		(void)snprintf(t, n, "the foot of the sheet");
	} else if ((size_t)w < 2 * np) {
		const struct sch_part *q = &dr->sch.part[(size_t)w % np];

		(void)snprintf(t, n, "%s%s (line %d)",
			       (size_t)w < np ? "" : "the label of ", q->name,
			       q->line);
	} else {
		(void)snprintf(
			t, n, "a wire of %s",
			dr->sch.net[dr->polys[(size_t)w - (2 * np)].net].name);
	}
}

// How far, in grid units, the block of centre statement ce, marked in
// in and win, moves on its axis now: to the middle of its free room r;
// low, to its bottom, CENTRE_GAP short; over a group, to its middle,
// short of either end of r by CENTRE_GAP at the most, and *short_by
// set to the side it stops short on (-1 for none).
static int centre_step(struct draw *dr, const struct sch_centre *ce,
		       const double r[2], const char *in, const char *win,
		       char *tin, int *short_by)
{
	double u = GRID * dr->sc;
	size_t a = (size_t)ce->axis;
	int low = -(int)floor((r[0] / u) - CENTRE_GAP);
	int high = (int)floor((r[1] / u) - CENTRE_GAP);
	struct sch_centre tc = { ce->over, NULL, -1, ce->line, 0 };
	double want = NAN;
	int d = 0;

	*short_by = -1;
	if (!ce->low && !ce->over) {
		return (int)lround((r[1] - r[0]) / 2 / u);
	}
	if (ce->low) {
		return low < 0 ? low : 0;
	}
	centre_parts(dr, &tc, tin);
	for (size_t i = 0; i < dr->sch.npart; i++) {
		tin[i] = (char)(tin[i] == 2);
	}
	want = marked_middle(dr, a, tin, NULL) - marked_middle(dr, a, in, win);
	if (isnan(want)) {
		return 0;
	}
	d = (int)lround(want / u);
	if (d < 0 && d < low) {
		*short_by = 0;
		d = low < 0 ? low : 0;
	} else if (d > 0 && d > high) {
		*short_by = 1;
		d = high > 0 ? high : 0;
	}
	return d;
}

// A part an align statement lines up on axis a with a part marked in
// in, not marked itself, so that moving the marked parts would break
// the line; -1 if none.
static long off_line(const struct draw *dr, int a, const char *in)
{
	for (size_t i = 0; a >= 0 && i < dr->sch.npart; i++) {
		long l = dr->sch.part[i].align_to[a];

		if (l >= 0 && !in[i] != !in[l]) {
			return in[i] ? l : (long)i;
		}
	}
	return -1;
}

// Stands the block of the group of centre statement ce in the free room
// beside it on its axis (free_room), as centre_blocks has it.
// Stands the drawing in the room again after a block moved, as
// stand_in_room does; or, once a block stands low or over another
// (keep), where it stands, only off the title block, so the block keeps
// its place on the sheet.
static void restand(struct draw *dr, const double room[4], double e[4],
		    int keep)
{
	if (!keep) {
		stand_in_room(dr, room, e);
		return;
	}
	extent(dr, e);
	clear_title(dr, room, e);
	corner_stand(dr, room);
}

static int centre_block(struct draw *dr, const struct sch_centre *ce,
			const double room[4], double e[4], char *in, char *win,
			char *tin, int *fixed, int *total, int tell)
{
	size_t a = (size_t)ce->axis;
	double r[2];
	long who[2] = { WHO_ROOM, WHO_ROOM };
	long out = -1;
	long line = -1;
	int moved = 0;
	int short_by = -1;
	int ok = 1;

	size_t way[2] = { SIZE_MAX, SIZE_MAX };
	size_t back[2] = { SIZE_MAX, SIZE_MAX };
	char what[2][NAME_LEN];
	double u = GRID * dr->sc;

	centre_parts(dr, ce, in);
	if (!memchr(in, 2, dr->sch.npart)) {
		// No part of the group stands on the sheet (none was placed):
		// there is no block to stand.
		return 0;
	}
	out = wired_out(dr, in);
	centre_flags(dr, in);
	block_wires(dr, in, win);
	line = out < 0 ? off_line(dr, ce->axis, in) : -1;
	ok = out < 0 && line < 0 &&
	     free_room(dr, a, room, in, win, r, who, way);
	for (int k = 0; ok && k < CENTRE_TRIES; k++) {
		int d = centre_step(dr, ce, r, in, win, tin, &short_by);

		if (!d) {
			break;
		}
		move_marked(dr, a, in, win, d);
		restand(dr, room, e, *fixed || ce->low || ce->over);
		if (!free_room(dr, a, room, in, win, r, who, back)) {
			move_marked(dr, a, in, win, -d);
			restand(dr, room, e, *fixed || ce->low || ce->over);
			(void)free_room(dr, a, room, in, win, r, who, NULL);
			break;
		}
		moved += d;
	}
	if (ok && ce->over) {
		(void)centre_step(dr, ce, r, in, win, tin, &short_by);
	}
	*fixed = *fixed || ((ce->low || ce->over) && moved);
	*total += moved;
	if (!tell) {
		return moved;
	}
	if (ok && !ce->low && !ce->over && !*total && back[0] != SIZE_MAX) {
		thing_name(dr, back[0], what[0]);
		thing_name(dr, back[1], what[1]);
		(void)fprintf(stderr,
			      "%s:%d: warning: group %s stays: moved to the "
			      "middle of its free room, %s would stand on %s "
			      "of its block\n",
			      dr->sch.file, ce->line, ce->group, what[0],
			      what[1]);
	} else if (ok && !ce->low && !ce->over && !*total &&
		   r[0] + r[1] < 2 * u) {
		char t[2][NAME_LEN];

		room_who(dr, who[0], t[0], sizeof t[0]);
		room_who(dr, who[1], t[1], sizeof t[1]);
		(void)fprintf(stderr,
			      "%s:%d: warning: group %s stays: it has no free "
			      "room %s, between %s and %s\n",
			      dr->sch.file, ce->line, ce->group,
			      a ? "up or down" : "across", t[0], t[1]);
	}
	if (ok && ce->low && !*total) {
		char t[NAME_LEN];

		room_who(dr, who[0], t, sizeof t);
		(void)fprintf(stderr,
			      "%s:%d: warning: group %s stands as low as it "
			      "can already: %s is in its way\n",
			      dr->sch.file, ce->line, ce->group, t);
	}
	if (line >= 0) {
		(void)fprintf(stderr,
			      "%s:%d: warning: group %s stays: it is lined up "
			      "with %s (line %d), which cannot move with it\n",
			      dr->sch.file, ce->line, ce->group,
			      dr->sch.part[line].name, dr->sch.part[line].line);
		return moved;
	}
	if (!ok) {
		const char *how = ce->low  ? "low" :
				  ce->over ? "over another" :
					     "centred";

		if (out >= 0) {
			draw_fault(NAN, NAN,
				   "%s:%d: group %s cannot stand %s: %s is "
				   "wired to a part outside it",
				   dr->sch.file, ce->line, ce->group, how,
				   dr->sch.part[out].name);
		} else {
			thing_name(dr, way[0], what[0]);
			thing_name(dr, way[1], what[1]);
			draw_fault(NAN, NAN,
				   "%s:%d: group %s cannot stand %s: %s "
				   "stands on %s of its block",
				   dr->sch.file, ce->line, ce->group, how,
				   what[0], what[1]);
		}
		dr->failed = 1;
		return moved;
	}
	if (short_by >= 0) {
		char t[NAME_LEN];

		room_who(dr, who[short_by], t, sizeof t);
		(void)fprintf(stderr,
			      "%s:%d: warning: group %s stands short of the "
			      "middle of %s, as near it as its free room "
			      "lets it: %s is in its way\n",
			      dr->sch.file, ce->line, ce->group, ce->over, t);
	}
	if (dr->verbose) {
		(void)fprintf(stderr, "%s:%d: %s moved %d grid %s\n",
			      dr->sch.file, ce->line, ce->group, *total,
			      a ? "up" : "across");
	}
	return moved;
}

// The pass of the centre statements centre statement ce comes in: 0 for
// one of a group with no centre over another, 1 for a centre over
// another, 2 for the other centre of a group that has one.
static int centre_pass(const struct draw *dr, const struct sch_centre *ce)
{
	int over = 0;

	for (size_t o = 0; o < dr->sch.ncentre; o++) {
		over = over || (dr->sch.centre[o].over &&
				!strcmp(dr->sch.centre[o].group, ce->group));
	}
	return ce->over ? 1 : over ? 2 : 0;
}

// Stands the block of the group of each centre statement in the free
// room beside it on its axis (free_room): midway, low (at the bottom,
// CENTRE_GAP above what ends it) or over a group (its middle over the
// group's, as near as its room lets it, CENTRE_GAP short of what is in
// its way, with a warning), as the drawing stands in the room, its
// wires with it, the drawing standing in the room again each time it
// moves.  The statements over a group come after the others, and the
// other statements of their groups after them, each in source order,
// round after round till they settle, at most CENTRE_ROUNDS more.
// Parts tied to the group whose wires join parts outside stay.
// A group wired to a part outside it, or with something standing across
// it, is a fault and stays.
static void centre_blocks(struct draw *dr, const double room[4], double e[4])
{
	char *in = sch_alloc(dr->sch.npart + 1);
	char *tin = sch_alloc(dr->sch.npart + 1);
	int fixed = 0;
	char *win = sch_alloc(dr->npolys + 1);

	int *total = sch_alloc((dr->sch.ncentre + 1) * sizeof *total);
	int any = 1;

	// Round after round till none moves, so that blocks sharing their
	// room share it evenly; the last round tells.
	for (int round = 0; round <= CENTRE_ROUNDS; round++) {
		int tell = !any || round == CENTRE_ROUNDS;

		any = 0;
		for (int pass = 0; pass < 3; pass++) {
			for (size_t c = 0; c < dr->sch.ncentre; c++) {
				const struct sch_centre *ce =
					&dr->sch.centre[c];

				if (ce->axis >= 0 &&
				    centre_pass(dr, ce) == pass) {
					any |= centre_block(dr, ce, room, e, in,
							    win, tin, &fixed,
							    &total[c],
							    tell) != 0;
				}
			}
		}
		if (tell) {
			break;
		}
	}
	free(total);
	free(in);
	free(tin);
	free(win);
}

// The root of part i in the sets of parts of island.
static size_t island_root(size_t *set, size_t i)
{
	while (set[i] != i) {
		set[i] = set[set[i]];
		i = set[i];
	}
	return i;
}

// Marks in in the parts of the island of part k: the parts joined to it
// by wires and flags, and those an align statement lines up with them,
// not of the row at the bottom; and in win its wires.
static void island(struct draw *dr, size_t k, char *in, char *win)
{
	size_t np = dr->sch.npart;
	size_t *set = sch_alloc((np + 1) * sizeof *set);

	for (size_t i = 0; i < np; i++) {
		set[i] = i;
	}
	for (size_t g = 0; g < dr->ngroups; g++) {
		const struct group *gr = &dr->groups[g];
		const struct sch_net *t = &dr->sch.net[gr->net];

		for (size_t j = 1; j < gr->nend; j++) {
			set[island_root(set, t->end[gr->end[j]].part)] =
				island_root(set, t->end[gr->end[0]].part);
		}
	}
	for (size_t i = 0; i < np; i++) {
		long t = dr->sch.part[i].aligned;

		if (t >= 0 && !in_row(dr, 0, i) && !in_row(dr, 0, (size_t)t)) {
			set[island_root(set, i)] = island_root(set, (size_t)t);
		}
	}
	for (size_t i = 0; i < np; i++) {
		in[i] = (char)(!in_row(dr, 0, i) &&
			       island_root(set, i) == island_root(set, k));
	}
	centre_flags(dr, in);
	block_wires(dr, in, win);
	free(set);
}

// The part of thing w of free_room: a part, the part of a label, or a
// part with a pin on a wire; -1 for none.
static long thing_part(const struct draw *dr, long w)
{
	size_t np = dr->sch.npart;

	if (w < 0) {
		return -1;
	}
	if ((size_t)w < 2 * np) {
		return (long)((size_t)w % np);
	}
	for (size_t k = 0; k < np; k++) {
		for (size_t p = 0; p < dr->sch.part[k].dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(&dr->sch.part[k], p);

			if (on_poly(&dr->polys[(size_t)w - (2 * np)], at.x,
				    at.y)) {
				return (long)k;
			}
		}
	}
	return -1;
}

// Lifts one island (island) of the drawing that stands over the foot of
// the sheet, with the margin of the drawing, up off it, if its free room
// above (free_room) lets it, CENTRE_GAP short of what ends that room;
// the islands in its way rise with it, while the room above them all
// lets them.
// Returns 1 if one was lifted, 0 if none stands over the foot, and -1 if
// one cannot rise so far: what is in its way into *who, the island's
// part into *k and the units it lacks into *lack.
static int lift_island(struct draw *dr, const double room[4], long *who,
		       size_t *k, int *lack)
{
	struct marks ms = { NULL, 0, 0 };
	char *in = sch_alloc(dr->sch.npart + 1);
	char *win = sch_alloc(dr->npolys + 1);
	char *oin = sch_alloc(dr->sch.npart + 1);
	char *owin = sch_alloc(dr->npolys + 1);
	double u = GRID * dr->sc;
	double my = 2 * GRID * dr->sc;
	long first = -1;
	double need = 0;
	long by[2] = { WHO_ROOM, WHO_ROOM };
	int ret = 0;

	page_marks(dr, &ms);
	for (size_t j = 0; first < 0 && j < ms.n; j++) {
		double nd[4] = { 0, 0, 0, 0 };

		if (ms.m[j].kind != MARK_NOTE && ms.m[j].kind != MARK_NAME &&
		    !mark_in_row(dr, &ms.m[j]) &&
		    box_need(dr, dr->foot, ms.m[j].b, nd)) {
			first = (long)ms.m[j].i;
		}
	}
	if (first >= 0) {
		island(dr, (size_t)first, in, win);
		for (size_t j = 0; j < ms.n; j++) {
			double nd[4] = { 0, 0, 0, 0 };

			if (ms.m[j].kind != MARK_NOTE &&
			    ms.m[j].kind != MARK_NAME && in[ms.m[j].i] &&
			    box_need(dr, dr->foot, ms.m[j].b, nd)) {
				need = fmax(need,
					    dr->foot[3] + my -
						    (dr->oy +
						     (ms.m[j].b[1] * dr->sc)));
			}
		}
		ret = -1;
		*k = (size_t)first;
		for (size_t n = 0; ret < 0 && n <= dr->sch.npart; n++) {
			int d = (int)ceil(need / u);
			int can = 0;
			long o = -1;
			double r[2];

			if (!free_room(dr, 1, room, in, win, r, by, NULL)) {
				*lack = d;
				*who = WHO_ROOM;
				break;
			}
			can = (int)floor((r[1] / u) - CENTRE_GAP);
			if (d <= can) {
				move_marked(dr, 1, in, win, d);
				ret = 1;
				break;
			}
			*lack = d - can;
			*who = by[1];
			o = thing_part(dr, by[1]);
			if (o < 0 || in[o]) {
				break;
			}
			// What is in the way rises with it.
			island(dr, (size_t)o, oin, owin);
			for (size_t i = 0; i < dr->sch.npart; i++) {
				in[i] = (char)(in[i] || oin[i]);
			}
			for (size_t i = 0; i < dr->npolys; i++) {
				win[i] = (char)(win[i] || owin[i]);
			}
		}
	}
	free(ms.m);
	free(in);
	free(win);
	free(oin);
	free(owin);
	return ret;
}

// Whether anything of the drawing but the row at the bottom crosses
// the foot of the sheet, as the check has it, with no margin.
static int crosses_foot(struct draw *dr)
{
	struct marks ms = { NULL, 0, 0 };
	double xy[2];
	int in = 0;

	page_marks(dr, &ms);
	for (size_t j = 0; !in && j < ms.n; j++) {
		in = !mark_in_row(dr, &ms.m[j]) &&
		     on_box(dr, dr->foot, ms.m[j].b, xy);
	}
	free(ms.m);
	return in;
}

// Keeps the blocks off the foot of the sheet: while some of the drawing
// but the row at the bottom stands over the foot, with the margin of
// the drawing, its island is lifted off it (lift_island) and the
// drawing stands in the room again; one that cannot rise and so crosses
// the foot is told in a warning, with what is in its way.
static void keep_off_foot(struct draw *dr, const double room[4], double e[4])
{
	for (size_t n = 0; has_foot(dr) && n <= dr->sch.npart; n++) {
		long who = WHO_ROOM;
		size_t k = 0;
		int lack = 0;
		int r = lift_island(dr, room, &who, &k, &lack);

		if (r > 0) {
			stand_in_room(dr, room, e);
			continue;
		}
		if (r < 0 && crosses_foot(dr)) {
			char t[NAME_LEN];

			room_who(dr, who, t, sizeof t);
			(void)fprintf(
				stderr,
				"%s:%d: warning: %s and what is joined to it "
				"stand over the foot of the sheet, %d units "
				"short of room above them to clear it: %s is "
				"in the way; a larger sheet, a smaller scale or "
				"fewer blocks above them give it room\n",
				dr->sch.file, dr->sch.part[k].line,
				dr->sch.part[k].name, lack, t);
		}
		break;
	}
}

// Finds the top of the row at the bottom, if the sheet has a foot for
// it: of its parts, their labels and the text of their flags.
static void find_row(struct draw *dr)
{
	double room[4];
	double paper[2];
	struct span *sp =
		sch_alloc((dr->sch.npart + dr->npolys + 1) * sizeof *sp);
	size_t n = spans(dr, 1, sp);

	sheet(dr, room, paper, 0);
	dr->row_top = NO_ROW;
	for (size_t k = 0; dr->foot[2] > dr->foot[0] && k < n; k++) {
		if (!sp[k].wire && dr->sch.part[sp[k].i].bottom) {
			dr->row_top = fmax(dr->row_top, sp[k].hi);
		}
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		dr->polys[i].row = dr->row_top > ROW_FLOOR;
		for (size_t j = 0; dr->polys[i].row && j < dr->polys[i].n;
		     j++) {
			dr->polys[i].row = dr->polys[i].xy[(2 * j) + 1] <=
					   dr->row_top;
		}
	}
	free(sp);
}

// How far the row at the bottom moves on axis a, from where it stands,
// from first to last: its left end to the left of the foot of the
// sheet, its middle to the middle of the foot's height; in grid units.
// If a group with a note stands in the row, the row leaves room at its
// left end for the badge off the upper left corner of its first part.
static int foot_shift(const struct draw *dr, size_t a, double first,
		      double last)
{
	double unit = GRID * dr->sc;
	double mid = (dr->foot[1] + dr->foot[3]) / 2;

	for (size_t i = 0; !a && i < dr->sch.nnote; i++) {
		if (all_in_row(dr, dr->sch.note[i].group)) {
			first -= (NOTE_BOX / unit) + 1;
			break;
		}
	}

	if (a) {
		return (int)round(((mid - dr->oy) / unit) -
				  ((first + last) / 2));
	}
	return hi(((dr->foot[0] - dr->ox) / unit) - first);
}

// The room for the row at the bottom across the foot of the sheet, in
// grid units: its width, less that of the badge foot_shift leaves.
static double foot_width(const struct draw *dr)
{
	double unit = GRID * dr->sc;
	double w = (dr->foot[2] - dr->foot[0]) / unit;

	for (size_t i = 0; i < dr->sch.nnote; i++) {
		if (all_in_row(dr, dr->sch.note[i].group)) {
			return w - ((NOTE_BOX / unit) + 1);
		}
	}
	return w;
}

// The number of the part placed bottom that wire i of the row at the
// bottom came with: that of a part of the row with a pin on it, else 1.
static int wire_unit(const struct draw *dr, size_t i)
{
	const struct poly *p = &dr->polys[i];

	for (size_t k = 0; k < dr->sch.npart; k++) {
		const struct sch_part *q = &dr->sch.part[k];

		for (size_t n = 0; q->bottom && n < q->dev->shape->npin; n++) {
			struct sch_at at = sch_pin_at(q, n);

			for (size_t j = 0; j < p->n; j++) {
				if (p->xy[2 * j] == at.x &&
				    p->xy[(2 * j) + 1] == at.y) {
					return q->bottom;
				}
			}
		}
	}
	return 1;
}

// Where across the sheet the first part (not a flag) numbered u of the
// row at the bottom stands, so the rows the row wraps into line up.
static int unit_x(const struct draw *dr, int u)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		if (dr->sch.part[i].bottom == u &&
		    !dr->sch.part[i].dev->shape->flag) {
			return dr->sch.part[i].x;
		}
	}
	return 0;
}

// Sets lo[0] and end[0] to the ends across the sheet of the units c to
// c + k - 1 of the row at the bottom, of lo[u] and end[u] each.
static void row_ends(double *lo, double *end, size_t c, size_t k, size_t units)
{
	lo[0] = FAR_GRID;
	end[0] = -FAR_GRID;
	for (size_t u = c; u < c + k && u <= units; u++) {
		lo[0] = fmin(lo[0], lo[u]);
		end[0] = fmax(end[0], end[u]);
	}
}

// Wraps the row at the bottom, if it is wider than the foot of the
// sheet, into as few rows as fit it: its parts placed bottom, each with
// what came with it, in source order, the same number in each row but
// the last, which may have fewer, each row under the one before, its
// first part under the first of the row.
static void wrap_row(struct draw *dr)
{
	struct span *sp =
		sch_alloc((dr->sch.npart + dr->npolys + 1) * sizeof *sp);
	size_t n = spans(dr, 1, sp);
	size_t m = 0;
	size_t units = 0;
	double first = FAR_GRID;
	double last = -FAR_GRID;
	double w = foot_width(dr);
	double *low = NULL;
	double *end = NULL;
	size_t r = 1;
	size_t k = 0;
	int pitch = 0;

	dr->row_rows = 0;
	for (size_t j = 0; j < n; j++) {
		if (in_row(dr, sp[j].wire, sp[j].i)) {
			first = fmin(first, sp[j].lo);
			last = fmax(last, sp[j].hi);
		}
	}
	pitch = hi(last - first) + ROW_GAP;
	n = spans(dr, 0, sp);
	for (size_t j = 0; j < n; j++) {
		if (in_row(dr, sp[j].wire, sp[j].i)) {
			sp[m] = sp[j];
			sp[m].block = sp[j].wire ? wire_unit(dr, sp[j].i) :
						   dr->sch.part[sp[j].i].bottom;
			if ((size_t)sp[m].block > units) {
				units = (size_t)sp[m].block;
			}
			m++;
		}
	}
	low = sch_alloc((units + 1) * sizeof *low);
	end = sch_alloc((units + 1) * sizeof *end);
	for (size_t u = 0; u <= units; u++) {
		low[u] = FAR_GRID;
		end[u] = -FAR_GRID;
	}
	for (size_t j = 0; j < m; j++) {
		low[sp[j].block] = fmin(low[sp[j].block], sp[j].lo);
		end[sp[j].block] = fmax(end[sp[j].block], sp[j].hi);
	}
	// The fewest rows, of k units each, in which every row fits.
	for (r = 1; r <= units; r++) {
		int fits = 1;

		k = (units + r - 1) / r;
		for (size_t c = 1; fits && c <= units; c += k) {
			row_ends(low, end, c, k, units);
			fits = end[0] - low[0] <= w + (ROOM_SLACK / GRID);
		}
		if (fits) {
			break;
		}
	}
	if (r > units) {
		k = 1;
	}
	for (size_t u = 1; k && k < units && u <= units; u++) {
		// Each unit's shift across, before any moves: in low.
		low[u] = unit_x(dr, 1) -
			 unit_x(dr, (int)(((u - 1) / k * k) + 1));
	}
	for (size_t j = 0; k && k < units && j < m; j++) {
		size_t row = (size_t)(sp[j].block - 1) / k;

		move_span(dr, 0, &sp[j], (int)low[sp[j].block]);
		move_span(dr, 1, &sp[j], -(int)row * pitch);
	}
	if (k && k < units) {
		dr->row_rows = (units + k - 1) / k;
		dr->row_units = k;
	}
	if (dr->verbose && k && k < units) {
		(void)fprintf(stderr,
			      "%s: the row at the bottom wraps into %zu rows "
			      "of %zu, page %d\n",
			      dr->sch.file, (units + k - 1) / k, k,
			      dr->sch.page);
	}
	free(sp);
	free(low);
	free(end);
}

// Tells it, a fault, if the row at the bottom, from first to last on
// axis a in grid units, is taller (or wider) than the foot of the
// sheet: at the line of its first part, of n spans sp.
static void row_fits(struct draw *dr, size_t a, const struct span *sp, size_t n,
		     double first, double last)
{
	double tall = (last - first) * GRID * dr->sc;
	double room = a ? dr->foot[3] - dr->foot[1] :
			  foot_width(dr) * GRID * dr->sc;
	int line = 0;

	if (tall <= room + ROOM_SLACK) {
		return;
	}
	for (size_t k = 0; k < n; k++) {
		if (!sp[k].wire && in_row(dr, 0, sp[k].i) &&
		    (!line || dr->sch.part[sp[k].i].line < line)) {
			line = dr->sch.part[sp[k].i].line;
		}
	}
	if (a && dr->row_rows > 1) {
		draw_fault(NAN, NAN,
			   "%s:%d: the row at the bottom stands %.0f pt "
			   "tall, over the %.0f pt of the foot of the "
			   "sheet, page %d: it wraps into %zu rows of %zu "
			   "parts to fit the foot's %.0f pt width; a "
			   "smaller scale, a sheet with a larger foot or "
			   "fewer parts placed bottom fit it",
			   dr->sch.file, line, tall, room, dr->sch.page,
			   dr->row_rows, dr->row_units,
			   foot_width(dr) * GRID * dr->sc);
	} else {
		draw_fault(NAN, NAN,
			   "%s:%d: the row at the bottom stands %.0f pt "
			   "%s, over the %.0f pt of the foot of the sheet, "
			   "page %d: a smaller scale or a sheet with a "
			   "larger foot fits it",
			   dr->sch.file, line, tall, a ? "tall" : "wide", room,
			   dr->sch.page);
	}
	dr->failed = 1;
}

// Moves the row at the bottom, wrapped to the width of the foot of the
// sheet, its wires with it, to the left end of the foot, in the middle
// of its height.
static void to_foot(struct draw *dr)
{
	struct span *sp =
		sch_alloc((dr->sch.npart + dr->npolys + 1) * sizeof *sp);

	if (dr->row_top > ROW_FLOOR) {
		wrap_row(dr);
	}
	for (size_t a = 0; dr->row_top > ROW_FLOOR && a < 2; a++) {
		size_t n = spans(dr, a, sp);
		double first = FAR_GRID;
		double last = -FAR_GRID;
		int d = 0;

		for (size_t k = 0; k < n; k++) {
			if (in_row(dr, sp[k].wire, sp[k].i)) {
				first = fmin(first, sp[k].lo);
				last = fmax(last, sp[k].hi);
			}
		}
		row_fits(dr, a, sp, n, first, last);
		d = foot_shift(dr, a, first, last);
		for (size_t k = 0; k < n; k++) {
			if (in_row(dr, sp[k].wire, sp[k].i)) {
				move_span(dr, a, &sp[k], d);
			}
		}
	}
	free(sp);
}

// Leaves out of the drawing the parts that found no place (the reader
// told why), and their pins out of the nets and the wires.
static void drop_unplaced(struct draw *dr)
{
	size_t *to = sch_alloc((dr->sch.npart + 1) * sizeof *to);
	size_t n = 0;
	size_t m = 0;

	for (size_t i = 0; i < dr->sch.npart; i++) {
		to[i] = dr->sch.part[i].placed ? n : (size_t)-1;
		if (dr->sch.part[i].placed) {
			dr->sch.part[n++] = dr->sch.part[i];
		}
	}
	dr->sch.npart = n;
	for (size_t i = 0; i < n; i++) {
		long t = dr->sch.part[i].tie;
		long al = dr->sch.part[i].aligned;

		dr->sch.part[i].tie = t >= 0 ? (long)to[t] : -1;
		if (dr->sch.part[i].tie == (long)(size_t)-1) {
			dr->sch.part[i].tie = -1;
		}
		dr->sch.part[i].aligned = al >= 0 ? (long)to[al] : -1;
		if (dr->sch.part[i].aligned == (long)(size_t)-1) {
			dr->sch.part[i].aligned = -1;
		}
		if (dr->sch.part[i].first_unit >= 0) {
			long f = (long)to[dr->sch.part[i].first_unit];

			dr->sch.part[i].first_unit =
				f == (long)(size_t)-1 ? (long)i : f;
		}
		for (int a = 0; a < 2; a++) {
			long *at = &dr->sch.part[i].align_to[a];

			*at = *at >= 0 ? (long)to[*at] : -1;
			if (*at == (long)(size_t)-1) {
				*at = -1;
			}
		}
	}
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		struct sch_net *t = &dr->sch.net[k];

		m = 0;
		for (size_t j = 0; j < t->nend; j++) {
			if (to[t->end[j].part] != (size_t)-1) {
				t->end[m] = t->end[j];
				t->end[m++].part = to[t->end[j].part];
			}
		}
		t->nend = m;
	}
	m = 0;
	for (size_t h = 0; h < dr->sch.nhint; h++) {
		struct sch_hint hn = dr->sch.hint[h];

		if (to[hn.part[0]] != (size_t)-1 &&
		    to[hn.part[1]] != (size_t)-1) {
			hn.part[0] = to[hn.part[0]];
			hn.part[1] = to[hn.part[1]];
			dr->sch.hint[m++] = hn;
		}
	}
	dr->sch.nhint = m;
	m = 0;
	for (size_t j = 0; j < dr->sch.njoin; j++) {
		struct sch_join jn = dr->sch.join[j];

		if (to[jn.part[0]] != (size_t)-1 &&
		    to[jn.part[1]] != (size_t)-1) {
			jn.part[0] = to[jn.part[0]];
			jn.part[1] = to[jn.part[1]];
			dr->sch.join[m++] = jn;
		}
	}
	dr->sch.njoin = m;
	m = 0;
	for (size_t k = 0; k < dr->sch.nnetname; k++) {
		struct sch_netname nn = dr->sch.netname[k];

		if (to[nn.part] != (size_t)-1) {
			nn.part = to[nn.part];
			dr->sch.netname[m++] = nn;
		}
	}
	dr->sch.nnetname = m;
	free(to);
}

// Whether page pg has the port of the name.
static int page_has_port(const struct sch_page *pg, const char *name)
{
	for (size_t j = 0; j < pg->nport; j++) {
		if (!strcmp(pg->port[j], name)) {
			return 1;
		}
	}
	return 0;
}

// Gives each port of the sheet the pages it is on, its own too, by
// number, after its name, in brackets: BUF(1,2); a port on one page
// alone has none.
static void cross_refs(struct draw *dr)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		struct sch_part *q = &dr->sch.part[i];
		size_t name_len = strlen(q->name);
		size_t size = name_len + 2 + (PAGE_LEN * dr->sch.npages);
		size_t len = name_len;
		char *t = NULL;
		int any = 0;

		if (!q->dev->shape->flag ||
		    strcmp(q->dev->shape->flag, "port") != 0) {
			continue;
		}
		t = sch_alloc(size);
		memcpy(t, q->name, name_len + 1);
		for (size_t p = 0; p < dr->sch.npages; p++) {
			const struct sch_page *pg = &dr->sch.pages[p];

			if (page_has_port(pg, q->name)) {
				int k = snprintf(t + len, size - len, "%c%d",
						 any ? ',' : '(', pg->num);

				any++;
				len += k > 0 ? (size_t)k : 0;
			}
		}
		if (any > 1) {
			t[len++] = ')';
			t[len] = 0;
		} else {
			t[name_len] = 0;
		}
		q->text = t;
	}
}

// Frees the drawing of a page, for the next.
static void clear_page(struct draw *dr)
{
	for (size_t i = 0; i < dr->npolys; i++) {
		free(dr->polys[i].xy);
	}
	for (size_t g = 0; g < dr->ngroups; g++) {
		free(dr->groups[g].end);
		free(dr->groups[g].edge);
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		for (int l = 0; l < dr->labels[i].nline; l++) {
			for (int r = 0; r < dr->labels[i].nrun[l]; r++) {
				free(dr->labels[i].run[l][r].s);
			}
		}
	}
	free(dr->polys);
	free(dr->wire_corner);
	dr->wire_corner = NULL;
	dr->nwire_corner = 0;
	free(dr->groups);
	free(dr->labels);
	free(dr->names);
	dr->names = NULL;
	free(dr->back);
	free(dr->hang);
	free(dr->descent);
	dr->back = NULL;
	dr->hang = NULL;
	dr->descent = NULL;
	free(dr->blocked);
	free(dr->noway);
	dr->noway = NULL;
	free(dr->lead);
	free(dr->namerun);
	free(dr->tee);
	free(dr->thru);
	free(dr->etext);
	free(dr->pinnet);
	free(dr->eown);
	free(dr->erun);
	free(dr->bus_row);
	free(dr->bus_why);
	dr->bus_row = NULL;
	dr->bus_why = NULL;
	free(dr->heap);
	free(dr->cost);
	free(dr->from);
	free(dr->note_box);
	free(dr->note_of);
	dr->note_box = NULL;
	dr->note_of = NULL;
	dr->nnote_box = 0;
	dr->polys = NULL;
	dr->groups = NULL;
	dr->labels = NULL;
	dr->blocked = NULL;
	dr->lead = NULL;
	dr->namerun = NULL;
	dr->tee = NULL;
	dr->thru = NULL;
	dr->etext = NULL;
	dr->pinnet = dr->eown = dr->erun = NULL;
	dr->heap = dr->cost = dr->from = NULL;
	dr->npolys = dr->ngroups = dr->nheap = 0;
}

#define BLOCK_WEIGHT 0.75 // The weight of a block's outline, in points.
enum { BLOCK_CORNERS = 8 }; // The most corners of a block's outline.

// The bodies seen so far: of each shape a part is drawn with, its name
// and the weight of its body's outline.
struct bodies {
	char **name;
	double *w;
	size_t n;
};

// The weight of a shape's block outline: of its loops drawn always,
// straight-sided (BLOCK_CORNERS corners at most, so not a bead's round
// outline) and covered by no fill of the same points (a diode's solid
// triangle is no outline), the largest in area; -1 for a shape with
// none, a flag, a drawing, or a shape with no pin (a picture of the
// bill of materials).
static double body_weight(const struct sch_shape *s)
{
	double best = 0;
	double w = -1;

	if (s->flag || s->drawing || !s->npin) {
		return -1;
	}
	for (size_t i = 0; i < s->ndraw; i++) {
		const struct sch_draw *d = &s->draw[i];
		double a = 0;
		int filled = 0;

		if (d->kind != SCH_LOOP || d->when ||
		    d->n > 2 * BLOCK_CORNERS) {
			continue;
		}
		for (size_t j = 0; j < s->ndraw; j++) {
			const struct sch_draw *f = &s->draw[j];

			filled |= f->kind == SCH_FILL && f->n == d->n &&
				  !memcmp(f->xy, d->xy, d->n * sizeof *d->xy);
		}
		for (size_t k = 0; k < d->n; k += 2) {
			size_t m = (k + 2) % d->n;

			a += d->xy[k] * d->xy[m + 1] - d->xy[m] * d->xy[k + 1];
		}
		a = fabs(a) / 2;
		if (!filled && a > best) {
			best = a;
			w = d->w;
		}
	}
	return w;
}

// Notes the bodies of the parts of a page, each shape once.
static void note_bodies(struct bodies *b, const struct sch *s)
{
	for (size_t i = 0; i < s->npart; i++) {
		const struct sch_shape *sh = s->part[i].dev->shape;
		double w = body_weight(sh);
		size_t k = 0;

		while (k < b->n && strcmp(b->name[k], sh->name)) {
			k++;
		}
		if (w < 0 || k < b->n) {
			continue;
		}
		b->name = (char **)xrealloc((void *)b->name,
					    (b->n + 1) * sizeof *b->name);
		b->w = xrealloc(b->w, (b->n + 1) * sizeof *b->w);
		b->name[b->n] = sch_strdup(sh->name);
		b->w[b->n++] = w;
	}
}

// Warns of each block not outlined at BLOCK_WEIGHT, the weight of the
// book's blocks (The Art of Electronics, 3rd ed.: op-amps and boxes at
// 0.75 pt, wires, coils and plates at 0.5).
static void check_bodies(struct bodies *b, const char *file)
{
	for (size_t i = 0; i < b->n; i++) {
		if (fabs(b->w[i] - BLOCK_WEIGHT) >= 1e-6) {
			sch_warn(
				"%s: warning: the body of %s is outlined %g pt, "
				"not %g pt",
				file, b->name[i], b->w[i], BLOCK_WEIGHT);
		}
		free(b->name[i]);
	}
	free((void *)b->name);
	free(b->w);
}

// The look of the drawing (look_over): what a reader would stop at,
// though the room of the template is kept, told as warnings, with no
// fault: two texts of different things crowding each other, a wire
// that bends where a straight one would run clear, a group of parts
// far off the middle of the free room it stands in, and a part pressed
// against a neighbour with room free on its other side.

// How near a body to the room of bodies from another is pressed
// against it, in points; the room, in grid units, free on the other
// side of a part pressed that tells it; and round a group off the
// middle of its room, at least LOOK_ROOM on each side, the more
// LOOK_ODD times the less and LOOK_ODD_UNITS more.
#define LOOK_SNUG 0.5
#define LOOK_FREE 2.0
#define LOOK_ROOM 2.0
#define LOOK_ODD 3.0
#define LOOK_ODD_UNITS 4.0

// A text as drawn: the box of its strokes, the width of the pen
// included, in points of the drawing; its size; what it is (LOOK_REF
// a designator, LOOK_VALUE a value line, then a pin number, a pin
// name, the text of a flag and the text of a name statement); the
// part, or the name statement, and the pin; whether it reads upward.
enum { LOOK_REF, LOOK_VALUE, LOOK_PINNUM, LOOK_PINNAME, LOOK_FLAG, LOOK_NAME };
struct look_text {
	double b[4], size;
	int kind, up;
	size_t i, pin;
};

// The texts of a page.
struct look_texts {
	struct look_text *t;
	size_t n;
};

// Widens the box b to the strokes of the text s of size h, from the
// left end of its baseline at (x, y), turned to read upward if up.
static void ink_add(double b[4], const char *s, double h, double x, double y,
		    int up)
{
	double *seg = NULL;
	size_t n = stroke_text(s, h, &seg);
	double pen = STROKE_PEN * h / 2;

	for (size_t j = 0; j < 2 * n; j++) {
		double sx = seg[2 * j];
		double sy = seg[(2 * j) + 1];
		double px = up ? x - sy : x + sx;
		double py = up ? y + sx : y + sy;

		b[0] = fmin(b[0], px - pen);
		b[1] = fmin(b[1], py - pen);
		b[2] = fmax(b[2], px + pen);
		b[3] = fmax(b[3], py + pen);
	}
	free(seg);
}

// Adds the text t with the box of its strokes, if it has any.
static void look_add(struct look_texts *ts, struct look_text t)
{
	if (t.b[2] < t.b[0]) {
		return;
	}
	ts->t = xrealloc(ts->t, (ts->n + 1) * sizeof *ts->t);
	ts->t[ts->n++] = t;
}

// A text not yet drawn: its box empty.
static struct look_text look_blank(int kind, size_t i, size_t pin, double size)
{
	struct look_text t = {
		{ FAR_PT, FAR_PT, -FAR_PT, -FAR_PT }, size, kind, 0, i, pin
	};

	return t;
}

// The length of the piece of the text of a flag at t that is drawn as
// one run, as flag_text cuts it: a number whole, else one character.
static size_t look_piece(const char *t)
{
	size_t k = isdigit((unsigned char)*t) ? strspn(t, "0123456789") : 1;

	return k < PIECE_LEN ? k : PIECE_LEN - 1;
}

// Adds the text of the flag i as flag_text draws it: its name, then
// each piece of the rest (a list of pages) as a run of its own.
static void look_flag(const struct draw *dr, size_t i, struct look_texts *ts)
{
	const struct sch_part *q = &dr->sch.part[i];
	struct look_text t = look_blank(LOOK_FLAG, i, 0, FLAG_TEXT);
	struct text_at ta = { NAN, NAN, 0, 0 };
	size_t len = strlen(q->name);
	const char *rest = q->text + (strncmp(q->text, q->name, len) ? 0 : len);
	const char *first = rest == q->text ? q->text : q->name;
	char piece[PIECE_LEN];
	double w = sch_text_width(first, FLAG_TEXT);
	double x = NAN;
	int n = 1;

	if (rest == q->text) {
		rest = "";
	}
	if (!flag_box(dr, q, t.b, &ta)) {
		return;
	}
	t.b[0] = t.b[1] = FAR_PT;
	t.b[2] = t.b[3] = -FAR_PT;
	for (const char *s = rest; *s && n < RUNS_MOST; n++) {
		size_t k = look_piece(s);

		memcpy(piece, s, k);
		piece[k] = 0;
		w += sch_text_width(piece, FLAG_TEXT);
		s += k;
	}
	t.up = ta.up;
	x = (ta.up ? ta.y : ta.x) - (w * ta.align / 2);
	ink_add(t.b, first, FLAG_TEXT, ta.up ? ta.x : x, ta.up ? x : ta.y,
		ta.up);
	x += sch_text_width(first, FLAG_TEXT);
	n = 1;
	for (const char *s = rest; *s && n < RUNS_MOST; n++) {
		size_t k = look_piece(s);

		memcpy(piece, s, k);
		piece[k] = 0;
		ink_add(t.b, piece, FLAG_TEXT, ta.up ? ta.x : x,
			ta.up ? x : ta.y, ta.up);
		x += sch_text_width(piece, FLAG_TEXT);
		s += k;
	}
	look_add(ts, t);
}

// Adds the texts of part i: each line of its label, its pin numbers and
// its pin names, or the text of its flag.
static void look_part(const struct draw *dr, size_t i, struct look_texts *ts)
{
	const struct sch_part *q = &dr->sch.part[i];
	const struct label *l = &dr->labels[i];

	if (q->dev->shape->flag) {
		look_flag(dr, i, ts);
		return;
	}
	for (int k = 0; l->side >= 0 && k < l->nline; k++) {
		struct look_text t = look_blank(k ? LOOK_VALUE : LOOK_REF, i,
						(size_t)k, TEXT);
		double y = l->y + l->h - TEXT - (k * LEAD);
		double x = l->x;
		double w = 0;

		for (int r = 0; r < l->nrun[k]; r++) {
			w += sch_text_width(l->run[k][r].s, l->run[k][r].size);
		}
		if (l->side == SCH_U || l->side == SCH_D) {
			x = l->x + ((l->w - w) / 2);
		} else if (l->side == SCH_L) {
			x = l->x + l->w - w;
		}
		for (int r = 0; r < l->nrun[k]; r++) {
			ink_add(t.b, l->run[k][r].s, l->run[k][r].size, x, y,
				0);
			x += sch_text_width(l->run[k][r].s, l->run[k][r].size);
		}
		look_add(ts, t);
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct look_text t = look_blank(LOOK_PINNUM, i, p, PINNUM);
		struct text_at ta = { NAN, NAN, 0, 0 };
		const char *s = sch_pnum(q->dev, p);
		double b[4];

		if (pin_number_at(q, p, &ta)) {
			ink_add(t.b, s, PINNUM,
				ta.x - (sch_text_width(s, PINNUM) * ta.align /
					2),
				ta.y, 0);
			look_add(ts, t);
		}
		t = look_blank(LOOK_PINNAME, i, p, PINNUM);
		if (pin_name_box(q, p, b)) {
			int d = sch_pin_at(q, p).dir;
			int up = d == SCH_U || d == SCH_D;

			t.up = up;
			ink_add(t.b, q->dev->shape->pin[p].name, PINNUM,
				b[up ? 2 : 0], b[1], up);
			look_add(ts, t);
		}
	}
}

// The texts of the page, as drawn.
static void look_texts(const struct draw *dr, struct look_texts *ts)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		look_part(dr, i, ts);
	}
	for (size_t n = 0; n < dr->sch.nnetname; n++) {
		struct look_text t = look_blank(LOOK_NAME, n, 0, FLAG_TEXT);
		double b[4];
		int up = dr->names[n].up;

		if (!name_box(dr, n, b)) {
			continue;
		}
		t.up = up;
		ink_add(t.b, dr->sch.netname[n].text, FLAG_TEXT,
			up ? b[0] + FLAG_TEXT : b[0],
			up ? b[1] : b[1] + dr->descent[dr->sch.netname[n].part],
			up);
		look_add(ts, t);
	}
}

// The owner of the text t: its part, or past the parts its name
// statement.
static size_t look_owner(const struct draw *dr, const struct look_text *t)
{
	return t->kind == LOOK_NAME ? dr->sch.npart + t->i : t->i;
}

// The pin of a part (not a flag) on net nearest the point (x, y) of
// the grid, other than one at it: its part into *on, its pin into *pin;
// 0 if none.
static int look_near_pin(const struct draw *dr, int net, int x, int y,
			 size_t *on, size_t *pin)
{
	double best = BEST_NONE;

	for (size_t j = 0; net >= 0 && j < dr->sch.net[net].nend; j++) {
		const struct sch_end *en = &dr->sch.net[net].end[j];
		const struct sch_part *q = &dr->sch.part[en->part];
		struct sch_at at = sch_pin_at(q, en->pin);
		double d = hypot(at.x - x, at.y - y);

		if (!q->dev->shape->flag && d < best) {
			best = d;
			*on = en->part;
			*pin = en->pin;
		}
	}
	return best < BEST_NONE;
}

// The pin of a part on the net of the flag i nearest it, its part into
// *on and the pin into *pin; 0 if none.
static int flag_by(struct draw *dr, size_t i, size_t *on, size_t *pin)
{
	struct sch_at fa = sch_pin_at(&dr->sch.part[i], 0);

	return look_near_pin(dr, net_of(dr, i, 0), fa.x, fa.y, on, pin);
}

// Names the text t for a warning, into s of size n: the designator of
// R401, the value of R401 (10K), the number of pin U401.6, the name of
// pin U401.6 (OUT), the name of the supply -12V by U401.4 (the pin of
// its net nearest it), the name statement OUT.
static void look_name(struct draw *dr, const struct look_text *t, char *s,
		      size_t n)
{
	const struct sch_part *q =
		&dr->sch.part[t->kind == LOOK_NAME ? 0 : t->i];
	size_t on = 0;
	size_t pin = 0;

	switch (t->kind) {
	case LOOK_REF:
		(void)snprintf(s, n, "the designator of %s", ref_of(dr, t->i));
		break;
	case LOOK_VALUE:
		(void)snprintf(
			s, n, "the %s of %s (%s)",
			t->pin > 1 || (!q->dnp && (!q->value || q->novalue)) ?
				"field" :
				"value",
			ref_of(dr, t->i), dr->labels[t->i].run[t->pin][0].s);
		break;
	case LOOK_PINNUM:
	case LOOK_PINNAME:
		(void)snprintf(s, n, "the %s of pin %s.%s",
			       t->kind == LOOK_PINNUM ? "number" : "name",
			       ref_of(dr, t->i), sch_pnum(q->dev, t->pin));
		if (t->kind == LOOK_PINNAME) {
			size_t m = strlen(s);

			(void)snprintf(s + m, n - m, " (%s)",
				       q->dev->shape->pin[t->pin].name);
		}
		break;
	case LOOK_FLAG:
		if (flag_by(dr, t->i, &on, &pin)) {
			(void)snprintf(s, n, "the name of the %s %s by %s.%s",
				       q->dev->shape->flag, q->text,
				       ref_of(dr, on),
				       sch_pnum(dr->sch.part[on].dev, pin));
		} else {
			(void)snprintf(s, n, "the name of the %s %s",
				       q->dev->shape->flag, q->text);
		}
		break;
	default:
		(void)snprintf(s, n, "the name statement %s",
			       dr->sch.netname[t->i].text);
		break;
	}
}

// How far apart the boxes a and b are along x and y, into dx and dy: 0
// along an axis they overlap on.
static void look_gaps(const double *a, const double *b, double *dx, double *dy)
{
	*dx = fmax(0, fmax(b[0] - a[2], a[0] - b[2]));
	*dy = fmax(0, fmax(b[1] - a[3], a[1] - b[3]));
}

// Whether the texts a and b of different owners crowd each other,
// how near into *d: side by side on one line, nearer than a space (the
// advance of a character of the larger), so they read as one; else
// nearer than the room of text, the strokes not the boxes measured.  An
// overlap is left to the check.
static int look_crowds(const struct draw *dr, const struct look_text *a,
		       const struct look_text *b, double *d)
{
	int r = a->up && b->up;
	double g[2];

	look_gaps(a->b, b->b, &g[0], &g[1]);
	*d = hypot(g[0], g[1]);
	if (*d <= 0) {
		return 0;
	}
	if (g[!r] <= 0) {
		return g[r] <
		       fmax(a->size, b->size) * STROKE_ADVANCE / STROKE_HEIGHT;
	}
	return *d < dr->sch.clear_text - ROOM_SLACK;
}

// Warns of each two texts of different owners that crowd each other.
static void look_crowd(struct draw *dr, const struct look_texts *ts)
{
	char na[NAME_LEN];
	char nb[NAME_LEN];
	double d = 0;

	for (size_t j = 0; j < ts->n; j++) {
		for (size_t k = j + 1; k < ts->n; k++) {
			const struct look_text *a = &ts->t[j];
			const struct look_text *b = &ts->t[k];

			if (look_owner(dr, a) == look_owner(dr, b) ||
			    !look_crowds(dr, a, b, &d)) {
				continue;
			}
			look_name(dr, a, na, sizeof na);
			look_name(dr, b, nb, sizeof nb);
			sch_warn("%s: warning: page %d: %s is %.1f pt from %s",
				 dr->sch.file, dr->sch.page, na, d * dr->sc,
				 nb);
		}
	}
}

// The points of the wires and the pins of a page, on the grid, for the
// look of its wires: at each point a wire runs through or ends at, the
// polyline (-2 for wires of two nets, -1 none); at each pin's end, 1.
struct look_grid {
	int x0, y0, w, h;
	long *poly;
	unsigned char *pin;
};

// The index of the point (x, y) in g, or -1 off it.
static long look_at(const struct look_grid *g, int x, int y)
{
	if (x < g->x0 || y < g->y0 || x >= g->x0 + g->w || y >= g->y0 + g->h) {
		return -1;
	}
	return ((long)(y - g->y0) * g->w) + (x - g->x0);
}

// Widens the range lo .. hi of a grid to the point (x, y).
static void look_span(int r[4], int x, int y)
{
	r[0] = x < r[0] ? x : r[0];
	r[1] = y < r[1] ? y : r[1];
	r[2] = x > r[2] ? x : r[2];
	r[3] = y > r[3] ? y : r[3];
}

static void look_grid(const struct draw *dr, struct look_grid *g)
{
	int r[4] = { INT_MAX, INT_MAX, INT_MIN, INT_MIN };

	for (size_t i = 0; i < dr->npolys; i++) {
		for (size_t j = 0; j < dr->polys[i].n; j++) {
			look_span(r, dr->polys[i].xy[2 * j],
				  dr->polys[i].xy[(2 * j) + 1]);
		}
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		for (size_t p = 0; p < dr->sch.part[i].dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(&dr->sch.part[i], p);

			look_span(r, at.x, at.y);
		}
	}
	if (r[2] < r[0]) {
		r[0] = r[1] = r[2] = r[3] = 0;
	}
	g->x0 = r[0] - 1;
	g->y0 = r[1] - 1;
	g->w = r[2] - r[0] + 3;
	g->h = r[3] - r[1] + 3;
	g->poly = sch_alloc((size_t)g->w * (size_t)g->h * sizeof *g->poly);
	g->pin = sch_alloc((size_t)g->w * (size_t)g->h);
	for (long k = 0; k < (long)g->w * g->h; k++) {
		g->poly[k] = -1;
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (size_t j = 1; j < p->n; j++) {
			const int *a = &p->xy[(2 * j) - 2];
			const int *b = &p->xy[2 * j];
			int dx = (b[0] > a[0]) - (b[0] < a[0]);
			int dy = (b[1] > a[1]) - (b[1] < a[1]);

			for (int x = a[0], y = a[1];; x += dx, y += dy) {
				long k = look_at(g, x, y);
				long o = g->poly[k];

				if (o == -1 ||
				    (o >= 0 && dr->polys[o].net == p->net)) {
					g->poly[k] = (long)i;
				} else {
					g->poly[k] = -2;
				}
				if (x == b[0] && y == b[1]) {
					break;
				}
			}
		}
	}
	for (size_t i = 0; i < dr->sch.npart; i++) {
		for (size_t p = 0; p < dr->sch.part[i].dev->shape->npin; p++) {
			struct sch_at at = sch_pin_at(&dr->sch.part[i], p);

			g->pin[look_at(g, at.x, at.y)] = 1;
		}
	}
}

// The way (SCH_R ... SCH_D) from the point a to the point b on one line
// with it.
static int look_way(const int *a, const int *b)
{
	if (b[1] == a[1]) {
		return b[0] > a[0] ? SCH_R : SCH_L;
	}
	return b[1] > a[1] ? SCH_U : SCH_D;
}

// The length of the polyline p, in grid units.
static int look_len(const struct poly *p)
{
	int n = 0;

	for (size_t j = 1; j < p->n; j++) {
		n += abs(p->xy[2 * j] - p->xy[(2 * j) - 2]) +
		     abs(p->xy[(2 * j) + 1] - p->xy[(2 * j) - 1]);
	}
	return n;
}

// Whether the polyline o is joined to the point e through polylines of
// the net of polyline i, but i: so to that end of i, if e is one.
static int look_reach(const struct draw *dr, size_t i, size_t o, const int *e)
{
	size_t *stack = sch_alloc((dr->npolys + 1) * sizeof *stack);
	unsigned char *seen = sch_alloc(dr->npolys + 1);
	size_t net = dr->polys[i].net;
	size_t n = 0;
	int got = 0;

	for (size_t k = 0; k < dr->npolys; k++) {
		const struct poly *p = &dr->polys[k];

		if (k != i && p->net == net && on_poly(p, e[0], e[1])) {
			seen[k] = 1;
			stack[n++] = k;
		}
	}
	while (n && !got) {
		const struct poly *p = &dr->polys[stack[--n]];

		got = stack[n] == o;
		for (size_t k = 0; k < dr->npolys; k++) {
			const struct poly *q = &dr->polys[k];

			if (seen[k] || k == i || q->net != net) {
				continue;
			}
			if (on_poly(p, q->xy[0], q->xy[1]) ||
			    on_poly(p, q->xy[(2 * q->n) - 2],
				    q->xy[(2 * q->n) - 1])) {
				seen[k] = 1;
				stack[n++] = k;
			}
		}
	}
	free(stack);
	free(seen);
	return got;
}

// Whether a straight wire of the net of polyline i from the point a to
// the point s runs clear: through no body, as far from the bodies of
// other nets as their room, and as far from every text as its room.
static int look_clear(struct draw *dr, size_t i, const int *a, const int *s,
		      const struct marks *ms)
{
	int xy[4] = { a[0], a[1], s[0], s[1] };
	struct poly p = { xy, 2, dr->polys[i].net, 0 };
	double w[4];
	double d = 0;
	double at[2];

	seg_box(&p, 1, w);
	for (size_t k = 0; k < dr->sch.npart; k++) {
		double b[4];
		int own = part_on_net(dr, k, p.net);

		body(dr, k, b);
		if (own || dr->sch.part[k].dev->shape->flag) {
			grow(b, -ROOM_SLACK);
			if (apart(w, b) <= 0) {
				return 0;
			}
		} else if (apart(w, b) < dr->sch.clear_body - ROOM_SLACK) {
			return 0;
		}
	}
	for (size_t k = 0; k < ms->n; k++) {
		int kind = ms->m[k].kind;

		if ((kind == MARK_LABEL || kind == MARK_FLAG ||
		     kind == MARK_PINNUM || kind == MARK_PINNAME ||
		     kind == MARK_NAME) &&
		    poly_text_near(dr, &p, &ms->m[k], &d, at)) {
			return 0;
		}
	}
	return 1;
}

// Whether a wire of the net of polyline i, but i, leaves the point a the
// way d.
static int look_taken(const struct draw *dr, size_t i, const int *a, int d);

// Whether a wire of the net of polyline i coming the way d may end at
// the point s, a pin of the net, as a T (pin_tee): one wire, not i, runs
// straight on from its lead, d runs across it, and no junction stands
// next to it.
static int look_pin_tee(struct draw *dr, size_t i, const int *s, int d)
{
	const struct sch_net *t = &dr->sch.net[dr->polys[i].net];

	for (int k = 0; k < 4; k++) {
		if (dot_at(dr, s[0] + way_dx[k], s[1] + way_dy[k])) {
			return 0;
		}
	}

	for (size_t j = 0; j < t->nend; j++) {
		const struct sch_end *en = &t->end[j];
		const struct sch_part *q = &dr->sch.part[en->part];
		struct sch_at at = sch_pin_at(q, en->pin);

		if (at.x == s[0] && at.y == s[1]) {
			return !q->across && at.dir % 2 != d % 2 &&
			       arms(dr, s[0], s[1]) == 2 &&
			       look_taken(dr, i, s, at.dir);
		}
	}
	return 0;
}

// Whether polyline o runs through the point q along the line of the way
// d, and whether q is one of its ends (*end).
static int look_along(const struct draw *dr, size_t o, const int *q, int d,
		      int *end)
{
	const struct poly *p = &dr->polys[o];
	int on = 0;

	*end = (p->xy[0] == q[0] && p->xy[1] == q[1]) ||
	       (p->xy[(2 * p->n) - 2] == q[0] && p->xy[(2 * p->n) - 1] == q[1]);
	for (size_t j = 1; j < p->n; j++) {
		const int *a = &p->xy[(2 * j) - 2];
		const int *b = &p->xy[2 * j];
		int k = 1 - (d % 2);

		if (a[k] == b[k] && a[k] == q[k] &&
		    q[1 - k] >= (a[1 - k] < b[1 - k] ? a[1 - k] : b[1 - k]) &&
		    q[1 - k] <= (a[1 - k] > b[1 - k] ? a[1 - k] : b[1 - k])) {
			on = 1;
		}
	}
	return on;
}

// The polyline of another net than net that runs on along the line from
// the point q the way d, met there by a wire of net from the point a;
// -1 for none, or if that wire comes near a body.  With *end whether
// it ends where it is met.
static long look_end_met(struct draw *dr, size_t net, const int *a,
			 const int *q, int d, int *end)
{
	int xy[4] = { a[0], a[1], q[0], q[1] };
	struct poly gp = { xy, 2, net, 0 };
	double w[4];

	seg_box(&gp, 1, w);
	for (size_t m = 0; m < dr->sch.npart; m++) {
		double bb[4];

		body(dr, m, bb);
		grow(bb, -ROOM_SLACK);
		if (apart(w, bb) <= 0) {
			return -1;
		}
	}
	for (size_t m = 0; m < dr->npolys; m++) {
		if (dr->polys[m].net != net && look_along(dr, m, q, d, end)) {
			return (long)m;
		}
	}
	return -1;
}

// The polyline of another net than net that runs on along the line from
// the point a the way d, END_GAP units or less on, past no pin and no
// body, as the wire of net would if it ended at a; -1 for none.  With
// *end whether it ends where it is met.
static long look_end_on(struct draw *dr, const struct look_grid *g, size_t net,
			const int *a, int d, int *end)
{
	int q[2] = { a[0], a[1] };

	for (int u = 1; u <= END_GAP; u++) {
		long k = 0;
		long o = 0;

		q[0] += way_dx[d];
		q[1] += way_dy[d];
		k = look_at(g, q[0], q[1]);
		if (k < 0 || g->pin[k]) {
			return -1;
		}
		o = g->poly[k];
		if (o == -1) {
			continue;
		}
		return look_end_met(dr, net, a, q, d, end);
	}
	return -1;
}

// Whether a straight wire from the end e of polyline i, the way d, would
// join its net in place of i: it meets no pin (but one of its net it
// may end at as a T, look_pin_tee) and no wire of another net on its
// way; the first wire of its net it meets is on the side of the other
// end of i, not of this one, with room for a junction (or is
// that end itself, met along the way its wire leaves it); it is no
// longer than i; and it runs clear (look_clear).
static int look_straight(struct draw *dr, const struct look_grid *g, size_t i,
			 int e, int d, const struct marks *ms)
{
	const struct poly *p = &dr->polys[i];
	const int *a = &p->xy[e ? (2 * p->n) - 2 : 0];
	const int *f = &p->xy[e ? 0 : (2 * p->n) - 2];
	const int *fn = &p->xy[e ? 2 : (2 * p->n) - 4];
	int len = look_len(p);
	int s[2] = { a[0], a[1] };
	int end = 0;

	for (int n = 1; n <= len; n++) {
		long k = 0;
		long o = 0;

		s[0] += way_dx[d];
		s[1] += way_dy[d];
		k = look_at(g, s[0], s[1]);
		o = k < 0 ? -1 : g->poly[k];
		if (s[0] == f[0] && s[1] == f[1]) {
			return look_way(f, fn) == (d + 2) % 4 &&
			       look_clear(dr, i, a, s, ms) &&
			       look_end_on(dr, g, p->net, s, d, &end) < 0;
		}
		if (k < 0 || o == -2 ||
		    (g->pin[k] && !look_pin_tee(dr, i, s, d))) {
			return 0;
		}
		if (o < 0 || (size_t)o == i) {
			continue;
		}
		return dr->polys[o].net == p->net &&
		       arms(dr, s[0], s[1]) <= 2 &&
		       look_reach(dr, i, (size_t)o, f) &&
		       !look_reach(dr, i, (size_t)o, a) &&
		       look_clear(dr, i, a, s, ms) &&
		       look_end_on(dr, g, p->net, s, d, &end) < 0;
	}
	return 0;
}

// Whether a wire of the net of polyline i, but i, leaves the point a the
// way d.
static int look_taken(const struct draw *dr, size_t i, const int *a, int d)
{
	for (size_t k = 0; k < dr->npolys; k++) {
		const struct poly *q = &dr->polys[k];

		if (k != i && q->net == dr->polys[i].net &&
		    on_poly(q, a[0], a[1]) &&
		    on_poly(q, a[0] + way_dx[d], a[1] + way_dy[d])) {
			return 1;
		}
	}
	return 0;
}

// Names the point a of a wire of net for a warning, into s of size n:
// pin U401.6, the supply -12V, the junction by U401.6 (the pin of the
// net nearest it).
static void look_point(struct draw *dr, size_t net, const int *a, char *s,
		       size_t n)
{
	size_t on = 0;
	size_t pin = 0;

	for (size_t j = 0; j < dr->sch.net[net].nend; j++) {
		const struct sch_end *en = &dr->sch.net[net].end[j];
		const struct sch_part *q = &dr->sch.part[en->part];
		struct sch_at at = sch_pin_at(q, en->pin);

		if (at.x != a[0] || at.y != a[1]) {
			continue;
		}
		if (q->dev->shape->flag) {
			(void)snprintf(s, n, "the %s %s", q->dev->shape->flag,
				       q->text);
		} else {
			(void)snprintf(s, n, "pin %s.%s", ref_of(dr, en->part),
				       sch_pnum(q->dev, en->pin));
		}
		return;
	}
	if (look_near_pin(dr, (int)net, a[0], a[1], &on, &pin)) {
		(void)snprintf(s, n, "the junction by %s.%s", ref_of(dr, on),
			       sch_pnum(dr->sch.part[on].dev, pin));
	} else {
		(void)snprintf(s, n, "a junction");
	}
}

// A notch of a wire: the line it leaves and comes back to, from the
// point a the way d for n units, and how far out it steps (out).
struct look_notch {
	int a[2], d, n, out;
};

// Names into s of size n the first thing a straight wire of the net of
// polyline i along the notch k would meet, in place of the notch: a
// wire of another net, a pin (one of its net at an end only if no T
// may stand there), a body, or a text nearer than its room; "nothing"
// if none.
static void look_notch_why(struct draw *dr, const struct look_grid *g, size_t i,
			   const struct look_notch *k, const struct marks *ms,
			   char *s, size_t n)
{
	size_t net = dr->polys[i].net;
	int xy[4] = { k->a[0], k->a[1], k->a[0] + (way_dx[k->d] * k->n),
		      k->a[1] + (way_dy[k->d] * k->n) };
	struct poly p = { xy, 2, net, 0 };
	double w[4];
	double d = 0;
	double at[2];

	for (int m = 0; m <= k->n; m++) {
		const int pt[2] = { k->a[0] + (way_dx[k->d] * m),
				    k->a[1] + (way_dy[k->d] * m) };
		long o = g->poly[look_at(g, pt[0], pt[1])];

		int end = m == 0 || m == k->n;

		for (size_t j = 0; o != -1 && j < dr->npolys; j++) {
			int mine = dr->polys[j].net == net;

			// A straight wire ending where the notched one does
			// takes the place of its arm there; one ending on
			// another wire adds an arm.
			if (j == i || !on_poly(&dr->polys[j], pt[0], pt[1]) ||
			    (mine && end &&
			     arms(dr, pt[0], pt[1]) + !on_poly(&dr->polys[i],
							       pt[0], pt[1]) <
				     4)) {
				continue;
			}
			if (mine && end) {
				look_point(dr, net, pt, s, n);
				(void)strncat(s, ", which would join four ways",
					      n - strlen(s) - 1);
			} else {
				(void)snprintf(
					s, n, "a wire of %s",
					dr->sch.net[dr->polys[j].net].name);
			}
			return;
		}
		for (size_t q = 0; q < dr->sch.npart; q++) {
			const struct sch_part *pq = &dr->sch.part[q];

			for (size_t pn = 0; pn < pq->dev->shape->npin; pn++) {
				struct sch_at pa = sch_pin_at(pq, pn);

				if (pa.x != pt[0] || pa.y != pt[1] ||
				    (end && net_of(dr, q, pn) == (int)net &&
				     (pa.dir % 2 == k->d % 2 ||
				      look_pin_tee(dr, i, pt, k->d)))) {
					continue;
				}
				(void)snprintf(s, n, "the end of pin %s.%s",
					       ref_of(dr, q),
					       sch_pnum(pq->dev, pn));
				return;
			}
		}
	}
	for (int m = 0; m < 2; m++) {
		int end = 0;
		long o = look_end_on(dr, g, net, &xy[2 * (1 - m)],
				     m ? (k->d + 2) % 4 : k->d, &end);

		if (o >= 0) {
			(void)snprintf(s, n,
				       "a wire of %s, on along the line "
				       "with no gap to tell them apart",
				       dr->sch.net[dr->polys[o].net].name);
			return;
		}
	}
	seg_box(&p, 1, w);
	for (size_t j = 0; j < ms->n; j++) {
		const struct mark *mk = &ms->m[j];
		int hit = 0;

		if (mk->kind == MARK_BODY) {
			double b[4] = { mk->b[0], mk->b[1], mk->b[2],
					mk->b[3] };

			if (part_on_net(dr, mk->i, net) || is_flag(dr, mk)) {
				grow(b, -ROOM_SLACK);
				hit = apart(w, b) <= 0;
			} else {
				hit = apart(w, b) <
				      dr->sch.clear_body - ROOM_SLACK;
			}
		} else if (mk->kind != MARK_NOTE) {
			hit = poly_text_near(dr, &p, mk, &d, at);
		}
		if (hit) {
			mark_name(dr, mk, s, n);
			return;
		}
	}
	(void)snprintf(s, n, "nothing");
}

// Whether the polyline i has a notch (look_notch): a wire that runs on
// a line steps off it and back, each step at most two units: three of
// its pieces out, across and back, with a piece along the line before
// or after them, or, from an end of it on another wire of its net,
// across and back over that wire, then on along the line.  The first
// into *k.
static int look_notch_of(const struct draw *dr, size_t i, struct look_notch *k)
{
	const struct poly *p = &dr->polys[i];
	const int *xy = p->xy;

	for (size_t j = 1; j + 2 < p->n; j++) {
		const int *a = &xy[(2 * j) - 2];
		const int *b = &xy[2 * j];
		const int *c = &xy[(2 * j) + 2];
		const int *e = &xy[(2 * j) + 4];
		int l1 = abs(b[0] - a[0]) + abs(b[1] - a[1]);
		int l2 = abs(c[0] - b[0]) + abs(c[1] - b[1]);
		int l3 = abs(e[0] - c[0]) + abs(e[1] - c[1]);

		int v = look_way(b, c);
		int on = (j >= 2 && look_way(&xy[(2 * j) - 4], a) == v) ||
			 (j + 3 < p->n && look_way(e, &xy[(2 * j) + 6]) == v);

		if (look_way(c, e) == (look_way(a, b) + 2) % 4 && l1 <= 2 &&
		    l2 <= 2 && l3 <= 2 && on) {
			*k = (struct look_notch){
				{ a[0], a[1] }, v, l2, l1 < l3 ? l1 : l3
			};
			return 1;
		}
	}
	for (int t = 0; p->n > 3 && t < 2; t++) {
		const int *a = &xy[t ? (2 * p->n) - 2 : 0];
		const int *b = &xy[t ? (2 * p->n) - 4 : 2];
		const int *c = &xy[t ? (2 * p->n) - 6 : 4];
		const int *f = &xy[t ? (2 * p->n) - 8 : 6];
		int l1 = abs(b[0] - a[0]) + abs(b[1] - a[1]);
		int l2 = abs(c[0] - b[0]) + abs(c[1] - b[1]);
		int u = look_way(b, c);

		if (l1 <= 2 && l2 <= 2 && look_way(c, f) == look_way(a, b) &&
		    look_taken(dr, i, a, u)) {
			*k = (struct look_notch){ { a[0] + (way_dx[u] * l2),
						    a[1] + (way_dy[u] * l2) },
						  look_way(a, b),
						  l1,
						  l2 };
			return 1;
		}
	}
	return 0;
}

// Warns of each wire that steps off its line and back, two units or
// less each way (look_notch_of), naming what a straight wire there
// would meet.
static void look_notches(struct draw *dr, const struct marks *ms)
{
	struct look_grid g = { 0, 0, 0, 0, NULL, NULL };
	char why[NAME_LEN];
	char by[NAME_LEN];

	look_grid(dr, &g);
	for (size_t i = 0; i < dr->npolys; i++) {
		struct look_notch k = { { 0, 0 }, 0, 0, 0 };
		size_t on = 0;
		size_t pin = 0;

		if (!look_notch_of(dr, i, &k)) {
			continue;
		}
		look_notch_why(dr, &g, i, &k, ms, why, sizeof why);
		by[0] = '\0';
		if (look_near_pin(dr, (int)dr->polys[i].net, k.a[0], k.a[1],
				  &on, &pin)) {
			(void)snprintf(by, sizeof by, " by %s.%s",
				       ref_of(dr, on),
				       sch_pnum(dr->sch.part[on].dev, pin));
		}
		sch_warn("%s: warning: page %d: a wire of %s%s steps %d "
			 "unit%s off its line and back, round %s",
			 dr->sch.file, dr->sch.page,
			 dr->sch.net[dr->polys[i].net].name, by, k.out,
			 k.out == 1 ? "" : "s", why);
	}
	free(g.poly);
	free(g.pin);
}

// Warns of each wire that ends, past no pin and no body, END_GAP units
// or less short of a wire of another net running on along its line: the
// two read as one line.
static void look_ends(struct draw *dr)
{
	struct look_grid g = { 0, 0, 0, 0, NULL, NULL };
	char by[NAME_LEN];

	look_grid(dr, &g);
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];

		for (int e = 0; e < 2 && p->n > 1; e++) {
			const int *a = e ? &p->xy[(2 * p->n) - 2] : p->xy;
			const int *b = e ? &p->xy[(2 * p->n) - 4] : &p->xy[2];
			int d = look_way(b, a);
			int joint = g.pin[look_at(&g, a[0], a[1])];
			int end = 0;
			long o = -1;
			size_t on = 0;
			size_t pin = 0;
			int u = 0;

			// An end at a pin, or where a wire of its net runs on
			// along its line, is no end of the line.
			for (size_t m = 0; !joint && m < dr->npolys; m++) {
				joint = m != i && dr->polys[m].net == p->net &&
					look_along(dr, m, a, d, &end);
			}
			o = joint ? -1 :
				    look_end_on(dr, &g, p->net, a, d, &end);
			if (o < 0 || (end && (size_t)o < i)) {
				continue;
			}
			for (int q[2] = { a[0], a[1] };
			     !look_along(dr, (size_t)o, q, d, &end); u++) {
				q[0] += way_dx[d];
				q[1] += way_dy[d];
			}
			by[0] = '\0';
			if (look_near_pin(dr, (int)p->net, a[0], a[1], &on,
					  &pin)) {
				(void)snprintf(by, sizeof by, " by %s.%s",
					       ref_of(dr, on),
					       sch_pnum(dr->sch.part[on].dev,
							pin));
			}
			sch_warn("%s: warning: page %d: a wire of %s%s ends %d "
				 "unit%s short of a wire of %s on its line, "
				 "and reads as one with it",
				 dr->sch.file, dr->sch.page,
				 dr->sch.net[p->net].name, by, u,
				 u == 1 ? "" : "s",
				 dr->sch.net[dr->polys[o].net].name);
		}
	}
	free(g.poly);
	free(g.pin);
}

// Warns of each wire that bends where a straight one from one of its
// ends would join its net clear: from a pin, along the way its wire
// leaves it; from a junction, any way no other wire takes.
static void look_bends(struct draw *dr, const struct marks *ms)
{
	static const char *const way[4] = { "right", "up", "left", "down" };
	struct look_grid g = { 0, 0, 0, 0, NULL, NULL };
	char name[NAME_LEN];

	look_grid(dr, &g);
	for (size_t i = 0; i < dr->npolys; i++) {
		const struct poly *p = &dr->polys[i];
		int told = 0;

		for (int e = 0; p->n > 2 && e < 2 && !told; e++) {
			const int *a = &p->xy[e ? (2 * p->n) - 2 : 0];
			const int *an = &p->xy[e ? (2 * p->n) - 4 : 2];
			int pin = g.pin[look_at(&g, a[0], a[1])];

			for (int d = 0; d < 4 && !told; d++) {
				if ((pin && d != look_way(a, an)) ||
				    (!pin && look_taken(dr, i, a, d)) ||
				    !look_straight(dr, &g, i, e, d, ms)) {
					continue;
				}
				look_point(dr, p->net, a, name, sizeof name);
				sch_warn("%s: warning: page %d: a wire of %s "
					 "from %s bends, where one straight %s "
					 "from there would join it clear",
					 dr->sch.file, dr->sch.page,
					 dr->sch.net[p->net].name, name,
					 way[d]);
				told = 1;
			}
		}
	}
	free(g.poly);
	free(g.pin);
}

// What a thing of the drawing is to a group or a part whose room is
// measured: of it (LOOK_IN), so its box widens theirs; joined to it
// and so no matter (LOOK_OFF), as a wire of one of its nets or a flag
// of one standing elsewhere; or a thing in the way (LOOK_WAY).
enum { LOOK_IN, LOOK_OFF, LOOK_WAY };

// A thing that takes room, for the room round a group or a part: its
// box in points; a mark of the page (its index into the marks, mark),
// a piece of a wire (of polyline poly, net), or an edge of the frame,
// the title block or the foot (edge 0 to 6: the frame's left, bottom,
// right and top, the title block and the foot); whose it is, the part
// (of a flag the part of the pin of its net nearest it, of a name
// statement its part), -1 none; and the net of a flag, -1 none.
struct look_ob {
	double b[4];
	long mark, poly, edge, part, net, flagnet;
};

// The things of the page that take room.
struct look_obs {
	struct look_ob *o;
	size_t n;
};

static void look_ob_add(struct look_obs *os, struct look_ob o)
{
	os->o = xrealloc(os->o, (os->n + 1) * sizeof *os->o);
	os->o[os->n++] = o;
}

// Adds the box b of the sheet, in points of the page, as an edge.
static void look_edge(const struct draw *dr, struct look_obs *os, long edge,
		      const double b[4])
{
	struct look_ob o = { { 0, 0, 0, 0 }, -1, -1, edge, -1, -1, -1 };

	for (int k = 0; k < 4; k++) {
		o.b[k] = (b[k] - (k % 2 ? dr->oy : dr->ox)) / dr->sc;
	}
	look_ob_add(os, o);
}

// The things of the page that take room: its marks, the pieces of its
// wires, and the frame, the title block and the foot.
static void look_obs(struct draw *dr, const struct marks *ms,
		     struct look_obs *os)
{
	const double *f = dr->frame;

	for (size_t k = 0; k < ms->n; k++) {
		const struct mark *m = &ms->m[k];
		struct look_ob o = { { m->b[0], m->b[1], m->b[2], m->b[3] },
				     (long)k,
				     -1,
				     -1,
				     -1,
				     -1,
				     -1 };
		size_t on = 0;
		size_t pin = 0;

		if (m->kind == MARK_NAME) {
			o.part = (long)dr->sch.netname[m->i].part;
		} else if (m->kind != MARK_NOTE && is_flag(dr, m)) {
			o.flagnet = net_of(dr, m->i, 0);
			if (flag_by(dr, m->i, &on, &pin)) {
				o.part = (long)on;
			}
		} else if (m->kind != MARK_NOTE) {
			o.part = (long)m->i;
		}
		look_ob_add(os, o);
	}
	for (size_t i = 0; i < dr->npolys; i++) {
		for (size_t j = 1; j < dr->polys[i].n; j++) {
			struct look_ob o = {
				{ 0, 0, 0, 0 },		-1, (long)i, -1, -1,
				(long)dr->polys[i].net, -1
			};

			seg_box(&dr->polys[i], j, o.b);
			look_ob_add(os, o);
		}
	}
	if (f[2] > f[0]) {
		const double e[4][4] = { { -FAR_PT, -FAR_PT, f[0], FAR_PT },
					 { -FAR_PT, -FAR_PT, FAR_PT, f[1] },
					 { f[2], -FAR_PT, FAR_PT, FAR_PT },
					 { -FAR_PT, f[3], FAR_PT, FAR_PT } };

		for (long k = 0; k < 4; k++) {
			look_edge(dr, os, k, e[k]);
		}
	}
	if (has_title(dr)) {
		look_edge(dr, os, 4, dr->title);
	}
	if (has_foot(dr)) {
		look_edge(dr, os, 5, dr->foot);
	}
}

// Whose the things of the page are, for the room of a group (g, a path
// of the source, of length gl) or of a part (g NULL, the part gl): of
// each net, whether a part of it has a pin on it (mine).
struct look_who {
	const char *g;
	size_t gl;
	unsigned char *mine;
};

// Whether part i is of the group or the part.
static int look_of(const struct draw *dr, const struct look_who *w, long i)
{
	const char *name = NULL;

	if (i < 0) {
		return 0;
	}
	if (!w->g) {
		return (size_t)i == w->gl;
	}
	name = dr->sch.part[i].name;
	return !dr->sch.part[i].dev->shape->flag &&
	       !strncmp(name, w->g, w->gl) && name[w->gl] == '.';
}

// What the thing o is to the group or the part (LOOK_IN ... LOOK_WAY).
static int look_whose(const struct draw *dr, const struct look_who *w,
		      const struct marks *ms, const struct look_ob *o)
{
	if (o->mark >= 0 && ms->m[o->mark].kind == MARK_NOTE) {
		const char *g = dr->sch.note[ms->m[o->mark].i].group;

		return w->g && g && !strncmp(g, w->g, w->gl) &&
				       (g[w->gl] == '.' || !g[w->gl]) ?
			       LOOK_OFF :
			       LOOK_WAY;
	}
	if (look_of(dr, w, o->part)) {
		return LOOK_IN;
	}
	if ((o->net >= 0 && w->mine[o->net]) ||
	    (o->flagnet >= 0 && w->mine[o->flagnet])) {
		return LOOK_OFF;
	}
	return LOOK_WAY;
}

// Sets up w for the group g of length gl (or the part gl, g NULL): the
// nets its parts are on.
static void look_who(const struct draw *dr, struct look_who *w, const char *g,
		     size_t gl)
{
	w->g = g;
	w->gl = gl;
	memset(w->mine, 0, dr->sch.nnet + 1);
	for (size_t k = 0; k < dr->sch.nnet; k++) {
		for (size_t j = 0; j < dr->sch.net[k].nend; j++) {
			if (look_of(dr, w, (long)dr->sch.net[k].end[j].part)) {
				w->mine[k] = 1;
			}
		}
	}
}

// The box of the group or the part, its things all, into e; 0 if none.
static int look_box(const struct draw *dr, const struct look_who *w,
		    const struct marks *ms, const struct look_obs *os,
		    double e[4])
{
	e[0] = e[1] = FAR_PT;
	e[2] = e[3] = -FAR_PT;
	for (size_t k = 0; k < os->n; k++) {
		if (look_whose(dr, w, ms, &os->o[k]) == LOOK_IN) {
			const double *b = os->o[k].b;

			e[0] = fmin(e[0], b[0]);
			e[1] = fmin(e[1], b[1]);
			e[2] = fmax(e[2], b[2]);
			e[3] = fmax(e[3], b[3]);
		}
	}
	return e[2] >= e[0];
}

// The free room on axis a from the box e of the group or the part, to
// its low side (s 0) or its high side (s 1): how far the nearest thing
// in the way stands, which into *who; -1 if a thing in the way reaches
// into e.
static double look_free(const struct draw *dr, const struct look_who *w,
			const struct marks *ms, const struct look_obs *os,
			const double e[4], int a, int s, long *who)
{
	double best = FAR_PT;
	int c = !a;

	*who = -1;
	for (size_t k = 0; k < os->n; k++) {
		const double *b = os->o[k].b;
		double d = NAN;

		if (b[c] >= e[c + 2] - ROOM_SLACK ||
		    b[c + 2] <= e[c] + ROOM_SLACK ||
		    look_whose(dr, w, ms, &os->o[k]) != LOOK_WAY) {
			continue;
		}
		d = s ? b[a] - e[a + 2] : e[a] - b[a + 2];
		if (d < 0 && (s ? b[a + 2] > e[a] : b[a] < e[a + 2])) {
			return -1;
		}
		if (d >= 0 && d < best) {
			best = d;
			*who = (long)k;
		}
	}
	return best;
}

// Names the thing o for a warning, into s of size n.
static void look_ob_name(const struct draw *dr, const struct marks *ms,
			 const struct look_ob *o, char *s, size_t n)
{
	static const char *const rims[] = { "the frame",       "the frame",
					    "the frame",       "the frame",
					    "the title block", "the foot" };

	if (o->mark >= 0) {
		mark_name(dr, &ms->m[o->mark], s, n);
	} else if (o->poly >= 0) {
		(void)snprintf(s, n, "a wire of %s", dr->sch.net[o->net].name);
	} else {
		(void)snprintf(s, n, "%s", rims[o->edge]);
	}
}

// Whether part i, not of the group or the part, has a pin on one of
// its nets, wired: a pin that carries a flag of its own is joined by
// the flag, not wired.
static int look_joined(struct draw *dr, const struct look_who *w, long i)
{
	for (size_t p = 0; i >= 0 && p < dr->sch.part[i].dev->shape->npin;
	     p++) {
		int net = net_of(dr, (size_t)i, p);
		int flagged = 0;

		if (net < 0 || !w->mine[net]) {
			continue;
		}
		for (size_t f = 0; f < dr->sch.npart && !flagged; f++) {
			size_t on = 0;
			size_t pin = 0;

			flagged = dr->sch.part[f].dev->shape->flag &&
				  net_of(dr, f, 0) == net &&
				  flag_by(dr, f, &on, &pin) &&
				  on == (size_t)i && pin == p;
		}
		if (!flagged) {
			return 1;
		}
	}
	return 0;
}

// Warns of each group of parts (those of one path of the source, its
// subgroups too) that stands, on an axis, between two parts it is wired
// to, the nearest things on either side, far off the middle of the
// free room between them: LOOK_ROOM free on each side, one side
// LOOK_ODD times the other and LOOK_ODD_UNITS more.
static void look_groups(struct draw *dr, const struct marks *ms,
			const struct look_obs *os)
{
	static const char *const side[2][2] = { { "left", "right" },
						{ "below", "above" } };
	struct look_who w = { NULL, 0, sch_alloc(dr->sch.nnet + 1) };
	char low[NAME_LEN];
	char high[NAME_LEN];

	for (size_t i = 0; i < dr->sch.npart; i++) {
		const char *name = dr->sch.part[i].name;
		const char *dot = strrchr(name, '.');
		size_t gl = dot ? (size_t)(dot - name) : 0;
		int seen = 0;
		double e[4];

		for (size_t k = 0; gl && k < i && !seen; k++) {
			const char *other = dr->sch.part[k].name;

			seen = !dr->sch.part[k].dev->shape->flag &&
			       strrchr(other, '.') == other + gl &&
			       !strncmp(other, name, gl);
		}
		if (!gl || seen || dr->sch.part[i].dev->shape->flag ||
		    in_row(dr, 0, i)) {
			continue;
		}
		look_who(dr, &w, name, gl);
		if (!look_box(dr, &w, ms, os, e)) {
			continue;
		}
		for (int a = 0; a < 2; a++) {
			long wl = -1;
			long wh = -1;
			double fl = look_free(dr, &w, ms, os, e, a, 0, &wl);
			double fh = look_free(dr, &w, ms, os, e, a, 1, &wh);

			if (fl < 0 || fh < 0 || wl < 0 || wh < 0 ||
			    !look_joined(dr, &w, os->o[wl].part) ||
			    !look_joined(dr, &w, os->o[wh].part)) {
				continue;
			}
			fl /= GRID;
			fh /= GRID;
			if (fmin(fl, fh) < LOOK_ROOM ||
			    fmax(fl, fh) < LOOK_ODD * fmin(fl, fh) ||
			    fabs(fh - fl) < LOOK_ODD_UNITS) {
				continue;
			}
			look_ob_name(dr, ms, &os->o[wl], low, sizeof low);
			look_ob_name(dr, ms, &os->o[wh], high, sizeof high);
			sch_warn(
				"%s: warning: page %d: the group %.*s stands "
				"%.0f units from %s on its %s and %.0f from %s "
				"on its %s",
				dr->sch.file, dr->sch.page, (int)gl, name,
				floor(fl), low, side[a][0], floor(fh), high,
				side[a][1]);
		}
	}
	free(w.mine);
}

// The side of the box a the box b stands on, clear of it: its axis into
// *a and the side (0 low, 1 high) into *s.
static void look_side(const double *ba, const double *bb, int *a, int *s)
{
	double g[2];

	look_gaps(ba, bb, &g[0], &g[1]);
	*a = g[1] > g[0];
	*s = bb[*a] >= ba[*a + 2];
}

// Whether part i is pressed against something: a text of it crowds
// another's (look_crowds), but the text of a flag of one of its nets
// (mine), or its body stands at the room of bodies from another's,
// within LOOK_SNUG; the side into *a and *s, what it is pressed against
// into by, of size n, and how near into *d.
static int look_press(struct draw *dr, size_t i, const unsigned char *mine,
		      const struct marks *ms, const struct look_texts *ts,
		      int *a, int *s, char *by, size_t n, double *d)
{
	for (size_t j = 0; j < ts->n; j++) {
		const struct look_text *t = &ts->t[j];

		for (size_t k = 0;
		     t->kind != LOOK_NAME && t->i == i && k < ts->n; k++) {
			const struct look_text *u = &ts->t[k];
			int net = u->kind == LOOK_FLAG ? net_of(dr, u->i, 0) :
							 -1;

			if (look_owner(dr, u) != i && (net < 0 || !mine[net]) &&
			    look_crowds(dr, t, u, d)) {
				look_side(t->b, u->b, a, s);
				look_name(dr, u, by, n);
				return 1;
			}
		}
	}
	for (size_t j = 0; j < ms->n; j++) {
		const struct mark *m = &ms->m[j];

		for (size_t k = 0;
		     m->kind == MARK_BODY && m->i == i && k < ms->n; k++) {
			const struct mark *o = &ms->m[k];

			*d = apart(m->b, o->b);
			if (o->kind == MARK_BODY && o->i != i &&
			    !is_flag(dr, o) && *d > 0 &&
			    *d < dr->sch.clear_body + LOOK_SNUG) {
				look_side(m->b, o->b, a, s);
				mark_name(dr, o, by, n);
				return 1;
			}
		}
	}
	return 0;
}

// Warns of each part pressed against something on one side (look_press)
// with LOOK_FREE free on the other.
static void look_pressed(struct draw *dr, const struct marks *ms,
			 const struct look_obs *os, const struct look_texts *ts)
{
	static const char *const side[2][2] = { { "left", "right" },
						{ "below", "above" } };
	struct look_who w = { NULL, 0, sch_alloc(dr->sch.nnet + 1) };
	char by[NAME_LEN];

	for (size_t i = 0; i < dr->sch.npart; i++) {
		double e[4];
		double d = 0;
		double f = 0;
		long wf = -1;
		int a = 0;
		int s = 0;

		if (dr->sch.part[i].dev->shape->flag ||
		    dr->sch.part[i].dev->shape->drawing || in_row(dr, 0, i)) {
			continue;
		}
		look_who(dr, &w, NULL, i);
		if (!look_press(dr, i, w.mine, ms, ts, &a, &s, by, sizeof by,
				&d) ||
		    !look_box(dr, &w, ms, os, e)) {
			continue;
		}
		f = look_free(dr, &w, ms, os, e, a, !s, &wf);
		if (f < LOOK_FREE * GRID) {
			continue;
		}
		sch_warn("%s: warning: page %d: %s is pressed %.1f pt from %s "
			 "on its %s, with %.0f units free on its %s",
			 dr->sch.file, dr->sch.page, ref_of(dr, i), d * dr->sc,
			 by, side[a][s], floor(f / GRID), side[a][!s]);
	}
	free(w.mine);
}

// Tells what of the drawing of the page reads badly (see above).
static void look_over(struct draw *dr)
{
	struct look_texts ts = { NULL, 0 };
	struct marks ms = { NULL, 0, 0 };
	struct look_obs os = { NULL, 0 };

	page_marks(dr, &ms);
	look_texts(dr, &ts);
	look_crowd(dr, &ts);
	look_bends(dr, &ms);
	look_notches(dr, &ms);
	look_said_straight(dr);
	look_ends(dr);
	look_obs(dr, &ms, &os);
	look_groups(dr, &ms, &os);
	look_pressed(dr, &ms, &os, &ts);
	free(os.o);
	free(ts.t);
	free(ms.m);
}

// Sets up the grid, the labels and the edges of the texts again, after
// a flag moved.
static void regrid(struct draw *dr)
{
	for (size_t i = 0; i < dr->sch.npart; i++) {
		for (int l = 0; l < SCH_LINES; l++) {
			for (int r = 0; r < dr->labels[i].nrun[l]; r++) {
				free(dr->labels[i].run[l][r].s);
			}
		}
	}
	free(dr->labels);
	free(dr->blocked);
	free(dr->lead);
	free(dr->namerun);
	free(dr->tee);
	free(dr->thru);
	free(dr->etext);
	dr->etext = NULL;
	free(dr->pinnet);
	free(dr->eown);
	free(dr->erun);
	grid(dr);
	make_labels(dr);
	text_edges(dr);
}

// Draws page k of the source read into ctx->pages[k].
static void draw_page(struct draw *ctx, size_t k)
{
	ctx->sch = ctx->pages[k];
	ctx->corner_held = 0;
	memset(ctx->corner_moved, 0, sizeof ctx->corner_moved);
	cross_refs(ctx);
	drop_unplaced(ctx);
	grid(ctx);
	make_labels(ctx);
	text_edges(ctx);
	if (bus_flags(ctx)) {
		regrid(ctx);
	}
	make_groups(ctx);
	check_said(ctx);
	check_buses(ctx);
	route_all(ctx);
	warn_buses(ctx);
	trace(ctx);
	hang_flags(ctx);
	names_all(ctx);
	labels_all(ctx);
	find_row(ctx);
	find_corner(ctx);
	spread(ctx, 0);
	spread(ctx, 1);
	write_vec(ctx);
	check_joins(ctx);
	check_room(ctx);
	look_over(ctx);
}

// Writes a fault record of each fault told from the n-th on, after the
// records of its page.
static void fault_records(size_t n)
{
	const struct sch_said *said = NULL;
	size_t m = sch_faults(&said);

	for (; n < m; n++) {
		if (isnan(said[n].x)) {
			printf("fault - - %s\n", said[n].text);
		} else {
			printf("fault %.3f %.3f %s\n", said[n].x, said[n].y,
			       said[n].text);
		}
	}
}

// What stdout and stderr write while held: files aside, the streams
// they stand for, and the descriptors of the streams on the files.
struct held {
	FILE *f[2];
	int fd[2];
	int on[2];
};

// What is held now, if anything: written on if schdraw dies holding.
static struct held *holding;

// Holds what stdout and stderr write, aside, until let go.
static void hold(struct held *h)
{
	holding = h;
	(void)fflush(stdout);
	(void)fflush(stderr);
	for (int k = 0; k < 2; k++) {
		h->f[k] = tmpfile();
		h->fd[k] = dup(k + 1);
		h->on[k] = h->f[k] && h->fd[k] >= 0 ?
				   dup2(fileno(h->f[k]), k + 1) :
				   -1;
		if (h->on[k] < 0) {
			sch_die("schdraw: cannot hold its output");
		}
	}
}

// Lets go what was held: written on, if keep, else dropped.
static void let_go(struct held *h, int keep)
{
	char buf[BUFSIZ];

	holding = NULL;
	(void)fflush(stdout);
	(void)fflush(stderr);
	for (int k = 0; k < 2; k++) {
		size_t n = 0;

		if (dup2(h->fd[k], h->on[k]) < 0) {
			sch_die("schdraw: cannot let go its output");
		}
		(void)close(h->fd[k]);
		rewind(h->f[k]);
		while (keep && (n = fread(buf, 1, sizeof buf, h->f[k])) > 0) {
			(void)fwrite(buf, 1, n, k ? stderr : stdout);
		}
		(void)fclose(h->f[k]);
	}
	(void)fflush(stdout);
	(void)fflush(stderr);
}

// Writes on what is held when schdraw dies holding it, so that its
// fault is told.
static void let_go_at_exit(void)
{
	if (holding) {
		let_go(holding, 1);
	}
}

int main(int argc, char **argv)
{
	struct bodies bodies = { NULL, NULL, 0 };
	struct sch_lib sl = { NULL, 0, NULL, 0, NULL, 0, 0, NULL, NULL, 0 };
	struct draw ctx;
	char **lib = NULL;
	size_t nlib = 0;
	size_t npage = 0;
	int i = 1;
	int faults = 0;

	memset(&ctx, 0, sizeof ctx);
	if (atexit(let_go_at_exit) != 0) {
		sch_die("schdraw: cannot register its exit");
	}
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (strcmp(argv[i], "-v") == 0) {
			ctx.verbose = 1;
		} else if (strcmp(argv[i], "-L") == 0 && i + 1 < argc) {
			size_t n = strlen(argv[i + 1]) + sizeof "/symbols";

			lib = (char **)xrealloc((void *)lib,
						(nlib + 1) * sizeof *lib);
			lib[nlib] = sch_alloc(n);
			(void)snprintf(lib[nlib++], n, "%s/symbols", argv[++i]);
		} else {
			sch_die("usage: schdraw [-v] [-L LIB]... sheet.sch > sheet.vec");
		}
	}
	if (i != argc - 1) {
		sch_die("usage: schdraw [-v] [-L LIB]... sheet.sch > sheet.vec");
	}
	if (!nlib) {
		lib = (char **)sch_alloc(sizeof *lib);
		lib[0] = sch_default_lib(argv[0]);
		nlib = 1;
	}
	ctx.pages = sch_alloc(sizeof *ctx.pages);
	sl.dir = lib;
	sl.ndir = nlib;
	sl.verbose = ctx.verbose;
	faults = sch_read(&ctx.pages[0], argv[i], 0, &sl);
	npage = ctx.pages[0].npages ? ctx.pages[0].npages : 1;
	ctx.pages = xrealloc(ctx.pages, npage * sizeof *ctx.pages);
	printf("# vec of %s, by schdraw\n", argv[i]);
	for (size_t k = 0; k < npage; k++) {
		int failed = ctx.failed;
		const struct sch_said *said = NULL;
		size_t from = k ? sch_faults(&said) : 0;
		int pf = k ? sch_read(&ctx.pages[k], argv[i], k, &sl) : 0;
		size_t read = sch_faults(&said);
		struct held h;

		// Drawn once aside: if a wire runs too near a label, drawn
		// anew with the router keeping off those labels.
		hold(&h);
		ctx.seek_near = 1;
		draw_page(&ctx, k);
		ctx.seek_near = 0;
		if (!ctx.nnear && !ctx.nread) {
			let_go(&h, 1);
		} else {
			let_go(&h, 0);
			clear_page(&ctx);
			ctx.failed = failed;
			// Read again, its faults told already, the parts off
			// the texts that read as theirs.
			sl.read_part = ctx.read_part;
			sl.read_box = ctx.read_box;
			sl.nread = ctx.nread;
			hold(&h);
			(void)sch_read(&ctx.pages[k], argv[i], k, &sl);
			let_go(&h, 0);
			sl.read_part = NULL;
			sl.read_box = NULL;
			sl.nread = 0;
			sch_faults_keep(read);
			draw_page(&ctx, k);
			free(ctx.near_part);
			free((void *)ctx.near_box);
			ctx.near_part = NULL;
			ctx.near_box = NULL;
			ctx.nnear = 0;
		}
		for (size_t r = 0; r < ctx.nread; r++) {
			free(ctx.read_part[r]);
		}
		free((void *)ctx.read_part);
		free((void *)ctx.read_box);
		ctx.read_part = NULL;
		ctx.read_box = NULL;
		ctx.nread = 0;
		free(ctx.bus_kept);
		ctx.bus_kept = NULL;
		ctx.nbus_kept = 0;
		faults += pf;
		fault_records(from);
		note_bodies(&bodies, &ctx.sch);
		clear_page(&ctx);
	}
	check_bodies(&bodies, argv[i]);
	for (size_t k = 0; k < nlib; k++) {
		free(lib[k]);
	}
	free((void *)lib);
	return ctx.failed || faults;
}
