// SPDX-License-Identifier: GPL-3.0-only
// pcbroute.c -- Route the copper of a board as its source says
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbroute [-v] [-L LIB]... GROUP board.pcb [LAYOUT] > new.layout
//
// Reads the source (pcb(5)), its netlist and footprints, and a layout with
// the parts placed (from pcbplace), and writes the layout with the copper.
// The copper is kept by connection, from a pad to a pad, to its via, or
// to the copper of its net (a tee): a connection keeps its copper if the
// statements about its net, its pads and its width are as the layout says
// they were made from, and its copper is clear of the pads as they now
// stand and keeps the edge rule, its via the via gap from the pads of
// its net and the mask web, a tee only with the copper it ends on;
// any other is made anew, among the copper kept, which nothing moves.  A
// net whose tracks in the layout run side by side, doubled, is made anew.
// So an edit makes anew only the connections it touches.  Routing is
// best effort: the same source and layout need not give the same copper.
// When a net finds no way, its pads and where it got stuck are named.
//
// The statements:
//   width NET W [min M]    its tracks W mm wide (its class's width, else
//                          rule track, by default); with no way at W,
//                          as narrow as needs, down to M (neck_widths)
//   width PIN PIN W        the copper between two pins of one net
//   class CLASS width W    the tracks of the nets of the class W mm wide
//   path NET PIN PIN...    its pins wired in this order, one to the next
//   fork NET PIN to PIN PIN  the two last joined, the first to the
//                          middle of their copper
//   pair NET NET [GAP]     the second net's two pads farthest apart
//                          joined by one track beside the first net's
//                          longest, GAP (rule clearance) apart
//   pass NET WAY of THING [to THING]  no track of the net passes the
//                          cutout, part, group or pin on the side
//                          opposite WAY (up to the second thing)
//   clear PART|GROUP       no track of a net with no pad on the part
//                          in its courtyard, a group's parts'
//   via PIN WAY            the via of a pin goes that way
//   on LAYER NET           its tracks run on that signal layer
//   on LAYER PIN PIN       the two pins joined by a track on that layer
//   hop NET under NET2... [on LAYER], hop PIN PIN under NET2... [on
//   LAYER]                 the connection crosses the tracks of the nets
//                          named by one run on the other layer, from a
//                          via before the first to a via after the last
//   track PIN PIN [on LAYER] [width W] poly X Y [via X Y]... of PART
//                          the two pins joined by a track through the
//                          points of the part's frame, laid exactly
// A net of a plane layer gets a via by each of its pads, on a neck
// track square out of the pad (pcb_neck_path), the nearest place clear
// of all else straight out of the pad or the way a via statement says;
// with no statement and none clear there, the nearest straight along x
// or y another way, and no other; the via joins the pad to the plane.  A pad on the top
// with no room for one (its capacitor right at it) joins, by a track
// as wide as its neck, routed as any connection to the copper of its
// net, the nearest copper of its net that has a via: a pad with one,
// its neck, or the via; one with neither room nor way is a fault naming
// what is in the way.  Holes join every layer.  A decoupling capacitor
// that stands at its supply pin, of a plane's net, is joined to the pin
// first of all, pad to pad, by a track of their own as wide as its neck
// (decap_tracks); each has its way to the plane besides.  A net with
// pins on parts not placed yet (unplaced GROUP) waits whole: none of it is routed, and its copper leaves the
// layout; a plane net still gets its vias.  So does a net with a pad on a
// part with no place (no_place), a fault told once.  Every
// other net is routed, each connection on its layer (pcb_on_layer: of
// an on statement, else of its pads; a pad not on it by a via,
// end_spot), as a tree of connections from a
// pad's center to another's, or to the copper of the net laid already:
// the pins of its forks first (the two last pins joined, then the first
// pin to the middle of that copper, a point met any way), then those of
// its paths, each next pin to the pad of the one before, then the
// pins of its widths, pad to pad, then the connection of a pair it is
// the second net of (pair_net), then the nearest pad not yet joined
// to the copper of the nearest joined, ending on whichever of its pads,
// points of its tracks or vias makes the cheapest path (a track a cell
// dearer than a pad); each by the cheapest path over a grid of 0.05 mm
// in eight ways laid through the center of its first pad, by A*
// (Dijkstra's method led by the octile distance), from the narrower of
// two pads, its grid through that pad's center, keeping its clearance
// from all copper of other nets, a run between two cells as well as
// the cells, and from the edge; a bend costs a little more than its
// length.  Every run is along x or y or at 45 degrees, and the track
// leaves and enters each pad square (pcb_track_square): across its
// edge along its axis (of a long pad, its length, or across it where
// three times as wide as the track and the track clear of its ends:
// pcb_exit_axes), straight on for the
// track's width past it (mark_square); inside the pad, legs along x
// and y join the grid to the pad's point (end_legs).  So pads in line
// are joined by one straight track.  A long pad (twice as long as wide
// or more) is joined at any point of the line between its ends
// (pcb_pad_ends), never at a point where the track would break the
// edge rule.  The search keeps to one
// fixed window of 256 by 256 cells (12.8 mm) laid about the middle of
// what it joins; a connection whose ends do not fit is routed in
// sections, each in the window.  Their joints are points of the way
// found first in one window over both ends, in cells as coarse as
// makes it fit, so a jog, a cutout or a field of parts between the
// ends is gone round as a whole; if that finds no way, points of the
// straight line between the ends, each slid sideways off copper if
// need be.  The nets are routed once, the fewest and nearest pads
// first; a connection with no way is a fault, and all the rest is
// routed and written.
// A round lays, in order: the copper kept; the tracks of decoupling
// capacitors at their pins; the vias of the plane nets' pads, keeping
// off the copper of the track statements not laid yet (reserve); the
// tracks the statements ask for, of all nets in the order of the
// source, those of the track statements first (stmt_tracks), each pad
// of an on statement off its layer getting its via as its turn comes
// (end_spot), a statement
// naming a block's pin and parts fixed outside it in that block's round
// (pcb_stmt_home), a track statement again in a round round it whose kept
// copper the block's track came too near; the other connections; the joins of pads with no room
// for a via.  With -v each connection and via is told on stderr, and
// the CPU time and steps of the round and the time of each stage.
//
// A run routes one round: GROUP names the group of a block statement,
// or board the board's round, in its section of the layout (the layout from
// LAYOUT, or stdin; a file not there is nothing laid out yet).  A group is
// routed alone, as pcbplace laid it out:
// its nets whose pads are all of it (a net to a port waits for the
// layout round it), and the vias of its pads, with no outline; of a
// group with a fixed part, laid out on the board, with the outline and
// the cutouts, and, of one in no other block, its nets to parts fixed
// outside it of no block too.
// The
// copper of a block (block GROUP) is its section's, moved with its
// parts, and kept as it is, but for a connection that breaks the edge
// rule on the board (a group alone has no outline) or whose via has no
// room among the parts round the block: that is made anew, and kept in
// place of the block's while the block's cannot stay (twins).
// A copy (block GROUP as SRC) is not routed: its sections are SRC's,
// renamed part for part and net for net (pcb_round).

#include "pcbgeom.h"
#include "pcbsrc.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define CELL 0.05 // The grid of the router.
// The work a round may do, in search steps (about 2 s of CPU): a round
// is to take milliseconds, and one past this stops (pcbroute(1)).
// Work, not time, so that a round gives the same whatever the load.
// Nothing raises it.
#define ROUND_STEPS 7000000UL
// The tries of a round whose connections find no way (tries).
#define TRIES 4
// How far past the box of an on statement's pins its track may run, for
// a fault naming it (on_across).
#define SPAN_NEAR 1.0
// The narrowings a connection of a net with a least width tries.
#define NECK_TRIES 3
#define BEND 0.5 // The cost of a turn of 45 degrees, in cells.
// What ending on a track costs more than ending on a pad, in cells: a
// pad as near is taken.
#define TEE_COST 1.0
// What a step along a track a join to a pin may tee onto (clip_aims), its
// copper on that track's, costs more, in cells: so it comes into the
// track, not along.
#define HUG_COST 1.0
// What a hop's way pays for each cell it takes on a track it crosses,
// in cells: so it crosses them square, and runs beside them no more
// than it must.
#define CROSS_COST 4.0
// What leaving or entering a long pad across its length (pcb(5) Shape)
// costs more than along it, in mm: so a track crosses a long side only
// where that is the shorter way by more.
#define SIDE_COST 1.0
// What a right angle costs more where the stub out of a pad leaves no
// room for its cut (nocut), in track widths: more than the run moved
// out by the shortest legs (MITER_SHORT) lengthens the track.
#define NOCUT_COST 1.0
enum {
	WIN = 256, // The side of the window of the router, in cells: 12.8 mm.
	MARGIN = 24, // Cells between a section's ends and the window's sides.
	SLIDE = 30, // How far a section's end slides sideways, in cells.
	// How far apart the ends of a section are at most, in cells.
	SPAN = WIN - (2 * MARGIN) - (2 * SLIDE)
};
#define ROOM 1.5 // The window of the way round, in distances of the ends.
enum {
	WAYS = 8, // The ways a cell is entered.
	FORK_WORDS = 6, // The words of fork NET PIN to PIN PIN.
	VIA_WAYS = 4, // The ways a via is looked for from its pad,
	VIA_HALF = VIA_WAYS / 2, // of a half turn.
	WHY_LEN = 1024, // Room for why a via is in a keep-out.
	PATH_START = 16, // The first room for the corners of a section.
	LAYS = 5, // The ways the window of the way round is laid,
	WINDOWS = LAYS + 2, // and all its windows, the two wider too.
	PAIR_LEAST = 20, // The least run of a pair, in cells.
	PAIR_DEEP = 8, // The most pairs one beside the next.
	PAIR_BACK = 5, // The most mm an end of a pair's run moves in.
	PAIR_TRIES = 4 // The most times a pair's first net makes room.
};
#define NS (WIN * WIN * WAYS) // The states: a cell and the way it is entered.
#define SAME 1e-6 // Points this near are one, in mm.
#define NECK_STEP 1e-3 // The steps a neck narrows by, in mm.
#define FAR 1e300 // Beyond any length.
#define STEP_SLACK 1e-9 // What a count of steps lets go of rounding.
#define BIG 1e9 // Beyond the board, in mm.
#define LAYOUT_UNITS 1e4 // The steps of the layout in a mm: 0.1 um.
#define NEAR_FAR 1e299 // A score below this is of a place found.
#define VIA_FROM 0.3 // How far from its pad a via is looked for first,
#define VIA_TO 3.0 // and last, in mm (of a large pad, VIA_TO - VIA_FROM on).
#define VIA_PAD_MAX 20.0 // The largest pad a via is looked for past, mm.
#define OUT_SHARE 0.3 // What going out from the part weighs, in mm.
// What a cell keeps from copper beyond the clearance: a run between two
// cells passes a corner nearer than either by up to half a diagonal
// step, and the layout rounds each point to 0.1 um.
#define SNAP 2e-4

// The link of the copper of the rounds round this one, an obstacle
// never written (as PCB_FOREIGN).
#define OUTER (-3)
// The link of the copper a track statement states, not laid yet, that
// the vias a round places keep off (reserve).
#define RESERVED (-4)

#define NEAR_SQ 1e-9 // Squares this near, relatively, may differ by hypot.
#define PI 3.14159265358979323846
#define HALF_DIAG 0.70710678 // Half the diagonal of a cell, in cells.
#define DIAG 1.41421356 // The diagonal of a cell, in cells.
#define TOUCH 1e-9 // Lengths closer than this are one, in mm.
#define TEE_ON 1e-3 // A tee's point this near copper is on it, in mm.
// The legs of the cut of a corner at 45 degrees (miter): the longest,
// the shortest and how near the longest that fits is found, in track
// widths.
#define MITER_LONG 3.0
#define MITER_SHORT 0.25
#define MITER_STEP 0.05
// What the cosine of the angle of two runs at a corner cut may be off.
#define MITER_SQUARE 1e-3
// How much longer, in legs of its cut, a track may get by a run moved
// out to cut a corner it leaves square (push_cut): the most a move
// takes, of a run turning back.
#define MITER_PUSH 1.42
// What a leg of a cut tried shrinks by, when a longer one does not fit
// with a run moved (push_cut).
#define MITER_SHRINK 0.7
// How far, past the room the two tracks take, the corner of a track
// beside one being cut may stand to be cut alike (concentric_leg), in
// widths of the track.
#define MITER_BESIDE 10.0
// The most passes cutting corners anew concentric with those inside
// them (recut_track): the tracks of a bus, from the inside out.
#define MITER_PASSES 16
// The most runs of a track laid anew at once with fewer
// (straighten_track).
#define STRAIGHT_RUNS 8
// The most ways round a jog tried (pcb_jog_ways).
#define JOG_WAYS 32
// The share of the round's budget past which no copper is tidied, and
// the steps a connection tidied counts for (about 1 ms of CPU).
#define TIDY_SHARE 0.75
#define TIDY_STEPS 3500UL
enum {
	LABEL_LEN = 1100, // Room for a part's label,
	PAD_LABEL_LEN = 1200, // for a pad's,
	VIA_WHERE_LEN = 160, // for where a via was looked for,
	VIA_TRY_LEN = 400, // for the ways a via fits,
	STUCK_LEN = 6000, // and for where a connection got stuck.
	WHO_STEPS =
		40 // The cells out a stuck track looks for what is in its way.
};

// What lasts over all passes: whether to tell what is done.
struct across {
	int verbose;
	char **told; // The parts with no place told of.
	size_t ntold;
	int *trk; // The lines of the track statements told not laid.
	size_t ntrk;
	// Of a try again (tries): the nets laid first, before the rest,
	// and the nets laid anew, their copper not kept.
	char **first;
	size_t nfirst;
	char **anew;
	size_t nanew;
	// The lines of the hints (pass, path, on) a try lays without, in
	// the way of a connection with no way in a try before.
	char **loose;
	size_t nloose;
	// Where a try writes the lines of the hints in the way of what
	// found no way (hinted); NULL, none.
	FILE *hinted;
	// The pads (PART.PAD) a connection found no way from in a try
	// before: of an area's net, given a via of their own (area_vias).
	char **stitch;
	size_t nstitch;
};

// What a connection may end on, of the copper of its net joined so far:
// a pad (e, its spot s), a segment g of a track, or a via (its center
// g.a), of the connection link; p the point a run straight to it ends
// at.
enum { AIM_PAD, AIM_SEG, AIM_VIA };
struct aim {
	int kind;
	struct pcb_end e;
	struct pcb_spot s;
	struct pcb_seg g;
	long link;
	double p[2];
	// Of a run of a track (AIM_SEG): ends nearer than sq to pad ps
	// that track leaves (sq 0: none) come into it square alone.
	struct pcb_spot ps;
	double sq;
};

// The aims of a connection to the copper of the group of pad to: n of
// them at a, and near, the one nearest the pad the connection leaves.
struct aims {
	struct aim *a;
	size_t n;
	size_t near;
	const struct pcb_end *to;
};

// A pad of part q, pad k, whose spokes to region r a way starved.
struct guard {
	size_t q, k, r;
};

// A connection of net net laid w wide, narrowed from its width full:
// its links first to last (not past), and where it found no way at
// its width (was, the fault).
struct neck {
	size_t first, last;
	int net;
	double w, full;
	char *was;
};

// A pass under way: what lasts over the passes; the board and the
// library of its footprints; the group routed alone, or NULL; the net of
// each pad of each part, worked out once; and the search.
struct router {
	struct across *all;
	struct pcb b;
	struct pcb_lib *lib;
	const char *scope;
	int **padnet;
	// Of each pad of a part placed, where it stands (pcb_spot), as the
	// parts stand the whole round.
	struct pcb_spot **spot;
	// Of each pad, the on or path statement whose track joins it
	// (pcb_on_table), or NULL.
	const struct pcb_stmt ***onfrom;
	// The via PIN by PIN2 statements, nby of them; the pins joined by a
	// statement's track from pad to pad, in pairs, nline pairs
	// (stmt_lines).
	const struct pcb_stmt **by;
	size_t nby;
	struct pcb_end *line;
	size_t nline;
	// The window: cell (i, j) is at ((x0 + i) cell + ox, (y0 + j) cell +
	// oy), the grid laid through the center of the pad a connection
	// leaves, the window about the middle of the section routed; every
	// search stays inside it.  A cell is CELL wide, but for the way
	// round (way_round), which looks for it in cells coarser.
	int x0, y0;
	double ox, oy;
	double cell;
	// Cells the net now routed may not take: 1 by copper, which its own
	// pads at the ends may override, 2 by the edge, which nothing
	// overrides.
	unsigned char bad[WIN * WIN];
	// Cells on a track the search passes through, at a cost (hop_net).
	unsigned char cross[WIN * WIN];
	unsigned char inp[WIN * WIN]; // In the pads at the ends.
	unsigned char inq[WIN * WIN];
	// Of the pads at the ends, square out (pcb_track_square): of a cell
	// in one, the ways a track may cross it by (a bit of each way, 0
	// for any); and the cells about one, nearer than the track's width
	// past its edge, where a track runs straight on.
	unsigned char okway[WIN * WIN];
	unsigned char side[WIN * WIN]; // Of okway, the ways across a length.
	unsigned char stub[WIN * WIN];
	// The cells past those of stub, nearer than the shortest legs of a
	// cut on (MITER_SHORT widths), where a right angle has no room for
	// its cut but by a longer track (pcb(5) Shape): what a right angle
	// there costs more, in cells (NOCUT_COST).
	unsigned char nocut[WIN * WIN];
	// The cells a connection may leave its first end at and end at its
	// second: a point, or along a long pad.
	unsigned char ga[WIN * WIN];
	unsigned char gb[WIN * WIN];
	// Of a join to a pin that may tee onto tracks to it (clip_aims),
	// the cells whose track would lie on such a track: the ways along
	// it, a bit each (aim_seg), which cost HUG_COST more.
	unsigned char hug[WIN * WIN];
	// Of a connection to its net's copper: its aims (NULL for a pad),
	// the aim each cell of gb ends on, the aim the search ended on, and
	// room to mark a pad's cells.
	const struct aims *aims;
	int aim_of[WIN * WIN];
	int hit;
	unsigned char gt[WIN * WIN];
	// Of each state: its cost, the way the state before it was entered,
	// its place in the heap (-1 once taken off), valid while its stamp
	// is the search's; and of each place in the heap its state's key,
	// set as the state's cost is.
	float cost[NS];
	unsigned char back[NS];
	int place[NS];
	int heap[NS];
	double heapk[NS];
	// The cells a search may reach at all, and their queue (can_reach).
	unsigned char seen[WIN * WIN];
	int flood[WIN * WIN];
	int nheap;
	unsigned char stamp[NS];
	unsigned char search; // Set anew when search wraps.
	int tb[4]; // The box of the target's cells, for the estimate.
	char stuck[STUCK_LEN]; // Where the last connection found no way,
	double stuck_cell; // and the cells its way round was looked for
	// in, in mm (0: it fit one window).
	int *kept; // Of each connection: read from the layout and kept.
	size_t nkept;
	// Of each connection read: its net, as read; and, its copper
	// dropped for a rule it breaks (keep_legal), the words of what it
	// came too near, else NULL.
	int *was;
	char **why;
	// Of each connection of a block's (from ours on), its block
	// statement.
	long *owner;
	size_t ours; // The first connection of the blocks'.
	// Of each connection the layout had of a block, the block's own
	// (twin, -1 none); and whether it would be kept on its own, as it
	// is while its twin is not (revived, 2 once it is).
	long *twin;
	int *own;
	// The copper of the connections set aside while their twins are
	// kept.
	struct pcb_track *aside_track;
	size_t naside_track;
	struct pcb_via *aside_via;
	size_t naside_via;
	// The copper of the rounds round this one (outer_copper), while a
	// via its statement places exactly is sought.
	struct pcb_track *outer_track;
	size_t nouter_track;
	struct pcb_via *outer_via;
	size_t nouter_via;
	// Of each connection kept: 1 if its copper keeps every rule but
	// its shape (reshape).
	unsigned char *square;
	// The copper of a connection being laid anew (save_old).
	struct pcb_track *old_track;
	size_t nold_track;
	struct pcb_via *old_via;
	size_t nold_via;
	// The way the search must leave its start by, plus 1, turning no
	// more than a quarter from it; 0 for any way.
	int lead;
	// Whether the vias of the plane nets go only where a statement
	// says exactly (plane_vias); whether they are only taken, then,
	// into pend, of npend: the places of those vias, before any is
	// laid, so a neck laid first keeps clear of a via laid after it.
	int exact_only;
	// Giving a pad a stitch via (area_vias): none in the pour of its own
	// layer, and no fault for want of room.
	int stitching;
	// Of a plane net's vias (vias): whether a pad whose neck crosses a
	// pad of its net with no via yet waits, for a second sweep; the
	// pad it waits for (crossed), and in the second sweep the one the
	// pad waited for (cross_to), their index in the net's ends, or -1.
	int wait_crossed;
	long crossed;
	long cross_to;
	int collect;
	struct pcb_via *pend;
	size_t npend;
	// The way a track comes into the start of a section that is not
	// its first, plus 1 (0 none): it goes on that way at a start where
	// it may not turn (mark_square).
	int dir;
	int *told; // Of each statement: its fault told already.
	// Of each statement of tracks, the block whose round lays it
	// (pcb_stmt_home): homed[s] 0 not told yet, 1 told, into home[s].
	const char **home;
	int *homed;
	int pairs; // The pairs being routed, one for the next.
	// Of each net: routed, 1, and with a connection lost, 2; and the
	// connections of its statements that found no way (stmt_tracks).
	unsigned char *done;
	int *slost;
	// Of each net, the pads that the areas of its net join, poured
	// before the free connections (zone_joins): of each end of the
	// net, an end of its group, the least once found (zone_find); NULL
	// for a net no area poured joins.  And the CPU time the pours took
	// (told with -v): the pours do no steps, so are not of the budget.
	size_t **zg;
	double poured;
	// The areas poured for zg, by region (zone_joins), or NULL; the
	// connections there were then; and whether copper of one has been
	// taken off since.
	char *zneed;
	size_t zlink;
	int zripped;
	// Of each net, whether the search passes through its tracks
	// (hop_net); NULL for none.
	unsigned char *thru;
	// Of each net, whether a try again lays it first (tries), 1, and
	// lays its copper anew, a block's too, 2.
	unsigned char *first;
	// Of each statement, a hint the round lays its net without (hints_off):
	// its first word, else NULL.
	char **hint_w0;
	// The pads of the connection tried last (connect, connect_to), and
	// those of each connection told lost or with no way (told_way,
	// lost_faults), two by two: the hints in their way (hinted).
	struct pcb_end last[2];
	struct pcb_end *failed_at;
	size_t nfailed_at;
	// A net is routed on trial (pair_room): its first fault ends it,
	// and is not told, nor the net done.
	int trial;
	// The CPU time the round began at (told with -v only); the work done
	// (steps: the searches' steps, and TIDY_STEPS a connection tidied);
	// whether it is past its budget, and then stops; its stage, and the
	// stage it was in then; the connections made; and the two that took
	// the most steps, their steps and what they are.
	double t0;
	unsigned long steps;
	int over;
	const char *stage, *over_in;
	size_t made;
	// The connections and hops tried, and the steps they took in all.
	size_t tried;
	unsigned long tried_n;
	unsigned long slow_n[2];
	char slow[2][STUCK_LEN / 4];
	// The pads a way of another net starved of spokes (starves): their
	// reliefs are closed to the tracks of other nets for the rest of
	// the round (window_guards); guarded is set when one is added, so
	// the connection is searched again (connect_guarded).
	struct guard *guard;
	size_t nguard;
	int guarded;
	// The connections laid narrowed (tell_neck), widened again where
	// they may once the round's copper is tidied (widen_necks).
	struct neck *neck;
	size_t nneck;
};

// The CPU time of the process, in seconds.
static double cpu(void)
{
	struct timespec ts;

	(void)clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
	return (double)ts.tv_sec + ((double)ts.tv_nsec * 1e-9);
}

// Whether the round is past its budget of work: then it stops.
static int spent(struct router *rt)
{
	if (!rt->over && rt->steps > ROUND_STEPS) {
		rt->over = 1;
		rt->over_in = rt->stage;
	}
	return rt->over;
}

// Notes that the connection of net n from pad a, told by its label, to
// what (the words after "to") took t steps, if it is of the two that
// took the most so far; with what NULL, a is the statement whose copper
// took that many.
static void note_slow(struct router *rt, int n, const char *a, const char *what,
		      unsigned long t)
{
	int k = t > rt->slow_n[0] ? 0 : 1;

	if (t <= rt->slow_n[1]) {
		return;
	}
	if (!k) {
		rt->slow_n[1] = rt->slow_n[0];
		memcpy(rt->slow[1], rt->slow[0], sizeof rt->slow[1]);
	}
	rt->slow_n[k] = t;
	if (!what) {
		(void)snprintf(rt->slow[k], sizeof rt->slow[k],
			       "%s, its statement %.400s,", rt->b.net[n].name,
			       a);
		return;
	}
	(void)snprintf(rt->slow[k], sizeof rt->slow[k], "%s %.200s to %.300s",
		       rt->b.net[n].name, a, what);
}

static int of_group(const char *name, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(name, group, n) && name[n] == '.';
}

// Whether net n is routed here (pcb_net_routed).
static int net_in_scope(struct router *rt, size_t n)
{
	return pcb_net_routed(&rt->b, rt->scope, n);
}

// Whether the group routed is laid out alone, with no outline: a group
// with no part fixed.
static int alone(const struct router *rt)
{
	return rt->scope && !rt->b.onboard;
}

// Whether net n waits whole for parts not placed: of no plane, whose
// vias each join it on their own.
static int net_waits(struct router *rt, size_t n)
{
	return rt->b.net[n].waits && rt->b.net[n].plane < 0;
}

// Whether net n has a pad here.
static int net_here(const struct router *rt, size_t n)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		if (!rt->scope ||
		    of_group(rt->b.part[rt->b.net[n].end[j].part].name,
			     rt->scope)) {
			return 1;
		}
	}
	return 0;
}

static const int way_di[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int way_dj[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };

// The number of steps from 0 by step to len, len itself if it is one
// (to within STEP_SLACK of a step).
static int steps_upto(double len, double step)
{
	return (int)floor((len / step) + STEP_SLACK) + 1;
}

// The number of steps from 0 by step short of len.
static int steps_below(double len, double step)
{
	return (int)ceil((len / step) - STEP_SLACK);
}

// The whole number at or under, and at or over, v.
static int down_int(double v)
{
	double f = floor(v);

	return (int)f;
}

static int up_int(double v)
{
	double c = ceil(v);

	return (int)c;
}

static double cx(const struct router *rt, int i)
{
	return ((rt->x0 + i) * rt->cell) + rt->ox;
}

static double cy(const struct router *rt, int j)
{
	return ((rt->y0 + j) * rt->cell) + rt->oy;
}

// A part for a message: NAME (REF).
static int inside_spot(const struct pcb_spot *s, double x, double y,
		       double grow)
{
	if (s->shape == PAD_CIRCLE) {
		return hypot(x - s->x, y - s->y) <= s->w / 2 + grow;
	}
	if (s->shape == PAD_OVAL) {
		return pcb_spot_dist(s, x, y) <= grow;
	}
	return fabs(x - s->x) <= s->w / 2 + grow &&
	       fabs(y - s->y) <= s->h / 2 + grow;
}

// A disk of copper: its center and radius, its layer (-1 all) and its
// net.
struct disk_on {
	double x, y, r;
	int layer;
	int net;
};

// Whether disk d keeps every rule of copper (pcb_piece_legal): of a
// track (a layer), its clearance from all copper not of its net, the
// edge rule and the boxes closed to its net; of a via (layer -1), the
// rules of a via besides.  Sets *who to what is hit, in a buffer the
// next call overwrites.
static int free_at(const struct router *rt, const struct disk_on *d,
		   const char **who)
{
	static struct pcb_breach br;
	struct pcb_seg s = { { d->x, d->y }, { d->x, d->y } };
	struct pcb_piece p = pcb_new_piece(d->net, d->layer, s, 2 * d->r);

	if (pcb_piece_legal(&rt->b, &p, !alone(rt), &br)) {
		return 1;
	}
	*who = br.who;
	return 0;
}

// What to mark bad: the cells within d of a box (a rectangle or, with
// round, a disk in it).
struct mark {
	double box[4];
	int round;
	double d;
};

// Whether hypot(dx, dy) < d, by the squares where they are not too
// near to tell, else by hypot itself: the same answer, sooner.
static int within(double dx, double dy, double d)
{
	double q = (dx * dx) + (dy * dy);
	double dd = d * d;

	if (q < dd * (1 - NEAR_SQ)) {
		return 1;
	}
	if (q > dd * (1 + NEAR_SQ)) {
		return 0;
	}
	return hypot(dx, dy) < d;
}

// Marks bad the cells of mk.
static void mark_box(struct router *rt, const struct mark *mk)
{
	const double *b = mk->box;
	double d = mk->d;
	int i0 = down_int((b[0] - d - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((b[2] + d - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((b[1] - d - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((b[3] + d - rt->oy) / rt->cell) - rt->y0;
	double mx = (b[0] + b[2]) / 2;
	double my = (b[1] + b[3]) / 2;
	double r = (b[2] - b[0]) / 2;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			double dx = NAN;
			double dy = NAN;

			if (mk->round) {
				if (within(x - mx, y - my, r + d)) {
					rt->bad[(j * WIN) + i] = 1;
				}
				continue;
			}
			dx = fmax(fmax(b[0] - x, x - b[2]), 0);
			dy = fmax(fmax(b[1] - y, y - b[3]), 0);
			if (within(dx, dy, d)) {
				rt->bad[(j * WIN) + i] = 1;
			}
		}
	}
}

// Marks in g (bad, or cross) the cells within d of the segment s
// (pcb_seg_dist).
static void mark_seg(const struct router *rt, unsigned char *g,
		     struct pcb_seg s, double d)
{
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double l = (dx * dx) + (dy * dy);

	int i0 =
		down_int((fmin(s.a.x, s.b.x) - d - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((fmax(s.a.x, s.b.x) + d - rt->ox) / rt->cell) - rt->x0;
	int j0 =
		down_int((fmin(s.a.y, s.b.y) - d - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((fmax(s.a.y, s.b.y) + d - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			double t =
				l > 0 ? ((x - s.a.x) * dx + (y - s.a.y) * dy) /
						l :
					0;

			t = t < 0 ? 0 : t > 1 ? 1 : t;
			if (within(x - (s.a.x + t * dx), y - (s.a.y + t * dy),
				   d)) {
				g[(j * WIN) + i] = 1;
			}
		}
	}
}

// A connection under way: its net, the width of its track, and the
// layer it runs on (the top, unless said).
struct conn {
	int net;
	double w;
	int layer;
};

// The window of a connection about the point mid: the reach of what is
// marked in it, the clearance round the track, and half a diagonal step.
struct win_of {
	struct pcb_pt mid;
	double r, d, h;
};

// How far from a hole's wall the cells are marked for the track of cn:
// rule holegap past its edge, to the rule and not past, so a run may
// pass a hole at it; a diagonal step between two cells clear of it that
// cuts nearer breaks the rule, and the test of the track's copper
// finds it.
static double hole_mark(const struct router *rt, const struct conn *cn)
{
	return (cn->w / 2) + rt->b.holegap - PCB_SLACK;
}

// Marks the pads not of the net of cn, on its layer or of holes, in
// the window wo: their copper grown by the clearance, a plated hole's
// wall besides by rule holegap (pad_legal).
static void window_pads(struct router *rt, const struct conn *cn,
			const struct win_of *wo)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			const struct pcb_spot sp = rt->spot[q][k];
			struct mark mk;

			if ((rt->padnet[q][k] == cn->net && cn->net >= 0) ||
			    (sp.layer >= 0 && sp.layer != cn->layer) ||
			    fabs(sp.x - wo->mid.x) > wo->r + (sp.w / 2) ||
			    fabs(sp.y - wo->mid.y) > wo->r + (sp.h / 2)) {
				continue;
			}
			mk.box[0] = sp.x - (sp.w / 2);
			mk.box[1] = sp.y - (sp.h / 2);
			mk.box[2] = sp.x + (sp.w / 2);
			mk.box[3] = sp.y + (sp.h / 2);
			mk.round = sp.shape == PAD_CIRCLE;
			mk.d = hypot(wo->d, wo->h) + SNAP;
			mark_box(rt, &mk);
			if (sp.drill > 0) {
				double hr = sp.drill / 2;
				struct mark hole = { { sp.x - hr, sp.y - hr,
						       sp.x + hr, sp.y + hr },
						     1,
						     hole_mark(rt, cn) };

				mark_box(rt, &hole);
			}
		}
	}
}

// Marks, on an outer layer (the top or the bottom), the keep-out of each
// hole not of the net of cn in the window wo: no track of another net
// runs under a screw's head or washer (pcbfp(5)).
static void window_keepouts(struct router *rt, const struct conn *cn,
			    const struct win_of *wo)
{
	if (cn->layer != 0 && cn->layer + 1 != (int)rt->b.nlayer) {
		return;
	}
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_disk d;
			struct mark mk;

			if (!pcb_keepout(&rt->b, p, k, &d) ||
			    rt->padnet[q][k] == cn->net ||
			    fabs(d.x - wo->mid.x) > wo->r + d.r ||
			    fabs(d.y - wo->mid.y) > wo->r + d.r) {
				continue;
			}
			mk.box[0] = d.x - d.r;
			mk.box[1] = d.y - d.r;
			mk.box[2] = d.x + d.r;
			mk.box[3] = d.y + d.r;
			mk.round = 1;
			mk.d = hypot(cn->w / 2, wo->h) + SNAP;
			mark_box(rt, &mk);
		}
	}
}

// Marks the unplated holes in the window wo, on every layer, whatever
// the net of cn: their walls grown by rule holegap, or on an outer
// layer their keep-outs where larger.
static void window_npth(struct router *rt, const struct conn *cn,
			const struct win_of *wo)
{
	int outer = cn->layer == 0 || cn->layer + 1 == (int)rt->b.nlayer;

	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_disk d;
			struct pcb_disk e;
			struct mark mk;

			pcb_npth_at(p, k, &d);
			mk.d = hole_mark(rt, cn);
			if (outer && pcb_npth_keepout(p, k, &e) &&
			    e.r + hypot(cn->w / 2, wo->h) > d.r + mk.d) {
				d.r = e.r;
				mk.d = hypot(cn->w / 2, wo->h) + SNAP;
			}
			if (fabs(d.x - wo->mid.x) > wo->r + d.r ||
			    fabs(d.y - wo->mid.y) > wo->r + d.r) {
				continue;
			}
			mk.box[0] = d.x - d.r;
			mk.box[1] = d.y - d.r;
			mk.box[2] = d.x + d.r;
			mk.box[3] = d.y + d.r;
			mk.round = 1;
			mark_box(rt, &mk);
		}
	}
}

// Marks the tracks of the layer of cn and the vias, of every layer, not
// of its net in the window wo: a via's copper grown by the clearance,
// its hole's wall by rule holegap, whichever reaches farther.
static void window_copper(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	double mx = wo->mid.x;
	double my = wo->mid.y;
	double r = wo->r;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		unsigned char *g = rt->thru && rt->thru[t->net] ? rt->cross :
								  rt->bad;

		if (t->net == cn->net || t->layer != cn->layer) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			const double *e = &t->xy[(2 * j) - 2];
			struct pcb_seg s = { { e[0], e[1] }, { e[2], e[3] } };

			if (fmin(e[0], e[2]) > mx + r ||
			    fmax(e[0], e[2]) < mx - r ||
			    fmin(e[1], e[3]) > my + r ||
			    fmax(e[1], e[3]) < my - r) {
				continue;
			}
			mark_seg(rt, g, s,
				 hypot(wo->d + (t->w / 2), wo->h) + SNAP);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		if (v->net != cn->net && fabs(v->x - mx) < r + v->dia &&
		    fabs(v->y - my) < r + v->dia) {
			double hg =
				hole_mark(rt, cn) - ((v->dia - v->drill) / 2);
			struct mark mk = {
				{ v->x - (v->dia / 2), v->y - (v->dia / 2),
				  v->x + (v->dia / 2), v->y + (v->dia / 2) },
				1,
				fmax(hypot(wo->d, wo->h) + SNAP, hg)
			};

			mark_box(rt, &mk);
		}
	}
}

// Marks the boxes closed to the net of cn (pcb_closed), for its track.
static void window_closed(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	for (size_t i = 0; i < rt->b.nclosed; i++) {
		const struct pcb_closed *c = &rt->b.closed[i];
		struct mark mk = { { 0 }, 0, hypot(cn->w / 2, wo->h) + SNAP };

		// One in the window, before whose nets it is closed to.
		if (c->box[0] - mk.d < cx(rt, WIN) &&
		    c->box[2] + mk.d > cx(rt, 0) &&
		    c->box[1] - mk.d < cy(rt, WIN) &&
		    c->box[3] + mk.d > cy(rt, 0) &&
		    (c->layer < 0 || c->layer == cn->layer) &&
		    pcb_closed_to(&rt->b, c, cn->net)) {
			pcb_closed_box(c, cn->w / 2, mk.box);
			mark_box(rt, &mk);
		}
	}
}

// The box of the relief of pad k of part q, its spokes and the copper
// they reach: the pad's box grown by rule thermalgap and twice rule
// spokewidth.
static void relief_box(const struct pcb *b, size_t q, size_t k, double box[4])
{
	struct pcb_spot s;
	double m = 0;

	pcb_spot(b, &b->part[q], k, &s);
	m = (fmax(s.w, s.h) / 2) + b->thermalgap + (2 * b->spokewidth);
	box[0] = s.x - m;
	box[1] = s.y - m;
	box[2] = s.x + m;
	box[3] = s.y + m;
}

// Marks the reliefs of the pads guarded (struct router: guard) on the
// layer of cn, of a zone of another net, kept clear of its track.
static void window_guards(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	for (size_t i = 0; i < rt->nguard; i++) {
		const struct guard *g = &rt->guard[i];
		const struct pcb_region *r = &rt->b.region[g->r];
		struct mark mk = { { 0 },
				   0,
				   hypot(cn->w / 2, wo->h) + rt->b.clearance +
					   SNAP };

		if (r->net == cn->net || r->layer != cn->layer) {
			continue;
		}
		relief_box(&rt->b, g->q, g->k, mk.box);
		mark_box(rt, &mk);
	}
}

// Marks the rule areas forbidding the track of cn (pcb_in_rulearea),
// but the ways in through them to the pads of its net.
static void window_ruleareas(struct router *rt, const struct conn *cn,
			     const struct win_of *wo)
{
	double d = hypot(cn->w / 2, wo->h) + SNAP;

	for (size_t i = 0; i < rt->b.nrulearea; i++) {
		const struct pcb_rulearea *a = &rt->b.rulearea[i];
		const double *b = a->box;
		double *way = NULL;
		size_t nway = 0;
		int i0 = down_int((b[0] - d - rt->ox) / rt->cell) - rt->x0;
		int i1 = up_int((b[2] + d - rt->ox) / rt->cell) - rt->x0;
		int j0 = down_int((b[1] - d - rt->oy) / rt->cell) - rt->y0;
		int j1 = up_int((b[3] + d - rt->oy) / rt->cell) - rt->y0;

		if (!(a->forbid & PCB_KEEP_TRACKS) ||
		    (a->layer >= 0 && a->layer != cn->layer) || i1 < 0 ||
		    j1 < 0 || i0 >= WIN || j0 >= WIN) {
			continue;
		}
		nway = pcb_rulearea_ways(&rt->b, a, cn->net, cn->layer,
					 cn->w / 2, &way);
		for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
			for (int k = i0 < 0 ? 0 : i0; k <= i1 && k < WIN; k++) {
				double x = cx(rt, k);
				double y = cy(rt, j);
				const double at[4] = { x, y, x, y };
				double near[2];
				int in = 0;

				for (size_t w = 0; !in && w < nway; w++) {
					const double *c = &way[4 * w];

					in = x >= c[0] && x <= c[2] &&
					     y >= c[1] && y <= c[3];
				}
				if (!in && pcb_rulearea_dist(a, at, near) < d) {
					rt->bad[(j * WIN) + k] = 1;
				}
			}
		}
		free(way);
	}
}

// Marks the edge, cell by cell, where the window comes near it, for a
// track of width w.
static void window_edge(struct router *rt, double w)
{
	const double win[4] = { cx(rt, 0), cy(rt, 0), cx(rt, WIN - 1),
				cy(rt, WIN - 1) };

	if (alone(rt) ||
	    pcb_edge_dist(&rt->b, 1, win, 0, NULL) > rt->b.edge + w) {
		return;
	}
	for (int j = 0; j < WIN; j++) {
		for (int i = 0; i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			const double at[4] = { x, y, x, y };
			const double *o = rt->b.board;
			double d = fmin(fmin(x - o[0], o[2] - x),
					fmin(y - o[1], o[3] - y)) -
				   (w / 2);

			// Too near the outline is too near the edge, whatever
			// the cutouts (pcb_edge_dist, the least of them).
			if (d < rt->b.edge) {
				rt->bad[(j * WIN) + i] |= 2U;
				continue;
			}
			d = pcb_edge_dist(&rt->b, 0, at, w / 2, NULL);
			if (d < rt->b.edge) {
				rt->bad[(j * WIN) + i] |= 2U;
			} else {
				// A cell this far off the edge: so are those
				// nearer it than the rest.
				i += (int)((d - rt->b.edge) / rt->cell);
			}
		}
	}
}

// Sets up the window for the connection cn about mid, its grid through
// grid: the cells its track may not take, each obstacle in the window
// marked in the cells round it.
static void window(struct router *rt, const struct conn *cn, struct pcb_pt mid,
		   struct pcb_pt grid)
{
	struct win_of wo;

	wo.mid = mid;
	wo.d = (cn->w / 2) + rt->b.clearance;
	wo.r = (WIN * rt->cell / 2) + wo.d + 1;
	wo.h = CELL * HALF_DIAG; // Half a diagonal step.
	rt->ox = fmod(grid.x, rt->cell);
	rt->oy = fmod(grid.y, rt->cell);
	rt->x0 = (int)lround((mid.x - rt->ox) / rt->cell) - (WIN / 2);
	rt->y0 = (int)lround((mid.y - rt->oy) / rt->cell) - (WIN / 2);
	memset(rt->bad, 0, sizeof rt->bad);
	memset(rt->cross, 0, sizeof rt->cross);
	window_pads(rt, cn, &wo);
	window_keepouts(rt, cn, &wo);
	window_npth(rt, cn, &wo);
	window_copper(rt, cn, &wo);
	window_closed(rt, cn, &wo);
	window_guards(rt, cn, &wo);
	window_ruleareas(rt, cn, &wo);
	window_edge(rt, cn->w);
}

// A span of cells, from lo to hi.
struct span {
	int lo, hi;
};

// How far v is outside the span s, 0 inside.
static int off_span(int v, struct span s)
{
	if (s.lo > v) {
		return s.lo - v;
	}
	return v > s.hi ? v - s.hi : 0;
}

// The least the path from cell c to the target can cost: the octile
// distance to the box of its cells (A*).
static double estimate(const struct router *rt, int c)
{
	int i = c % WIN;
	int j = c / WIN;
	int dx = off_span(i, (struct span){ rt->tb[0], rt->tb[2] });
	int dy = off_span(j, (struct span){ rt->tb[1], rt->tb[3] });
	int lo = dx < dy ? dx : dy;
	int hi = dx < dy ? dy : dx;

	return hi - lo + (lo * DIAG);
}

// The order of the heap: the cost and the estimate.
static double key(struct router *rt, int s)
{
	return rt->cost[s] + estimate(rt, s / WAYS);
}

static void swap_at(struct router *rt, int i, int j)
{
	int t = rt->heap[i];
	double k = rt->heapk[i];

	rt->heap[i] = rt->heap[j];
	rt->heap[j] = t;
	rt->heapk[i] = rt->heapk[j];
	rt->heapk[j] = k;
	rt->place[rt->heap[i]] = i;
	rt->place[rt->heap[j]] = j;
}

// Moves the state at place i of the heap up to its place by its key.
static void sift_up(struct router *rt, int i)
{
	while (i > 0 && i < rt->nheap &&
	       rt->heapk[(i - 1) / 2] > rt->heapk[i]) {
		swap_at(rt, i, (i - 1) / 2);
		i = (i - 1) / 2;
	}
}

// Takes the state of least key off the heap.
static int pop(struct router *rt)
{
	int top = rt->heap[0];
	int i = 0;

	rt->place[top] = -1;
	if (--rt->nheap > 0) {
		rt->heap[0] = rt->heap[rt->nheap];
		rt->heapk[0] = rt->heapk[rt->nheap];
		rt->place[rt->heap[0]] = 0;
	}
	for (;;) {
		int l = (2 * i) + 1;
		int r = l + 1;
		int m = i;

		if (l < rt->nheap && rt->heapk[l] < rt->heapk[m]) {
			m = l;
		}
		if (r < rt->nheap && rt->heapk[r] < rt->heapk[m]) {
			m = r;
		}
		if (m == i) {
			return top;
		}
		swap_at(rt, i, m);
		i = m;
	}
}

// A step of the search: to state s, at its cost, from a state entered
// the way d.
struct step {
	int s;
	double c;
	int d;
};

// Reaches the state of st: new, or cheaper than it was and not yet taken
// off the heap.
static void reach(struct router *rt, struct step st)
{
	int s = st.s;
	double c = st.c;
	int d = st.d;

	if (rt->stamp[s] != rt->search) {
		rt->stamp[s] = rt->search;
		rt->cost[s] = (float)c;
		rt->back[s] = (unsigned char)d;
		// Each state comes on the heap once a search: it has room.
		int at = rt->nheap++;

		rt->place[s] = at;
		rt->heapk[at] = key(rt, s);
		rt->heap[at] = s;
		sift_up(rt, at);
	} else if (rt->place[s] >= 0 && c < rt->cost[s]) {
		rt->cost[s] = (float)c;
		rt->back[s] = (unsigned char)d;
		rt->heapk[rt->place[s]] = key(rt, s);
		sift_up(rt, rt->place[s]);
	}
}

// The cell nearest p, or -1 off the window.
static int cell_at(const struct router *rt, const double p[2])
{
	long i = lround((p[0] - rt->ox) / rt->cell) - rt->x0;
	long j = lround((p[1] - rt->oy) / rt->cell) - rt->y0;

	if (i < 0 || j < 0 || i >= WIN || j >= WIN) {
		return -1;
	}
	return (int)((j * WIN) + i);
}

// The connections of the -v trace, and of the messages: PART.PAD (REF).
static const char *pad_label(struct router *rt, const struct pcb_end *e)
{
	static char buf[2][PAD_LABEL_LEN];
	static int k;
	const struct pcb_part *q = &rt->b.part[e->part];
	char *s = buf[k++ % 2];

	(void)snprintf(s, sizeof buf[0], "%s.%s (%s)", q->name,
		       q->fp->pad[e->pad].name, pcb_ref(q));
	return s;
}

// Whether a track of width w ending at p keeps the edge rule.
static int off_edge(const struct router *rt, const double p[2], double w)
{
	const double at[4] = { p[0], p[1], p[0], p[1] };

	return alone(rt) ||
	       pcb_edge_dist(&rt->b, 0, at, w / 2, NULL) >= rt->b.edge;
}

// The point of the line between the ends of long pad s (pcb_pad_ends)
// nearest to, to p.
static void on_line(const struct pcb_spot *s, const double to[2], double p[2])
{
	double x = to[0];
	double y = to[1];
	double e[2][2];
	double dx = NAN;
	double dy = NAN;
	double l = NAN;
	double t = NAN;

	pcb_pad_ends(s, e);
	dx = e[1][0] - e[0][0];
	dy = e[1][1] - e[0][1];
	l = (dx * dx) + (dy * dy);
	t = (((x - e[0][0]) * dx) + ((y - e[0][1]) * dy)) / l;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	p[0] = e[0][0] + (t * dx);
	p[1] = e[0][1] + (t * dy);
}

// The point of pad s a track of width w joins it at, toward (x, y): its
// center, or of a long pad the point of the line between its ends
// nearest (x, y), so a pad met from its side is joined there; but of
// the points of that line where the track keeps the edge rule, the
// nearest to that one, if any does.
static void pad_point(const struct router *rt, const struct pcb_spot *s,
		      const double to[2], double w, double p[2])
{
	double e[2][2];
	double q[2];
	double l = NAN;

	if (pcb_pad_ends(s, e) < 2) {
		memcpy(p, e[0], 2 * sizeof *p);
		return;
	}
	on_line(s, to, p);
	l = hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]);
	for (int k = 0; k <= 2 * (int)ceil(l / CELL); k++) {
		int half = (k + 1) / 2;
		double t = (k % 2 ? 1 : -1) * (double)half * CELL / l;
		const double at[2] = { p[0] + ((e[1][0] - e[0][0]) * t),
				       p[1] + ((e[1][1] - e[0][1]) * t) };

		on_line(s, at, q);
		if (off_edge(rt, q, w)) {
			memcpy(p, q, sizeof q);
			return;
		}
	}
}

// Whether a track of width w runs in pad s at q, whatever is about it:
// inside the pad by half that width, or on the row or column of cells
// through its center, as a track leaves a pad narrower than it.
static int in_pad(const struct router *rt, const struct pcb_spot *s,
		  const double q[2], double w)
{
	return inside_spot(s, q[0], q[1], 0) &&
	       (inside_spot(s, q[0], q[1], -w / 2) ||
		fabs(q[0] - s->x) <= rt->cell / 2 ||
		fabs(q[1] - s->y) <= rt->cell / 2);
}

// Marks the cells of the window in pad s (NULL: none) where a track of
// width w runs in it (in_pad), besides those marked.
static void mark_pad(const struct router *rt, unsigned char *in,
		     const struct pcb_spot *s, double w)
{
	int i0 = 0;
	int i1 = 0;
	int j0 = 0;
	int j1 = 0;

	if (!s) {
		return;
	}
	i0 = down_int((s->x - s->w / 2 - rt->ox) / rt->cell) - rt->x0;
	i1 = up_int((s->x + s->w / 2 - rt->ox) / rt->cell) - rt->x0;
	j0 = down_int((s->y - s->h / 2 - rt->oy) / rt->cell) - rt->y0;
	j1 = up_int((s->y + s->h / 2 - rt->oy) / rt->cell) - rt->y0;
	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			const double q[2] = { cx(rt, i), cy(rt, j) };

			in[(j * WIN) + i] |= (unsigned char)in_pad(rt, s, q, w);
		}
	}
}

// Marks pad s (NULL: none) of an end of a track w wide for its square
// way out (pcb_track_square): in okway the ways along its axes
// (pcb_exit_axes, of each cell) in its cells, in side those of them
// across a long pad's length, and in stub the cells
// nearer than w past its edge, where the track may not turn: so the
// run that crosses its edge goes along an axis and on straight past it
// by w; inside the pad, legs join its end to the pad's point
// (end_legs); and in nocut the cells past those by MITER_SHORT w, with
// the cost of a right angle there.
static void mark_square(struct router *rt, const struct pcb_spot *s, double w)
{
	double r = w - (PCB_SQUARE / 2);
	double rc = r + (MITER_SHORT * w); // Past the band of nocut.

	if (!s) {
		return;
	}
	int i0 =
		down_int((s->x - (s->w / 2) - rc - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((s->x + (s->w / 2) + rc - rt->ox) / rt->cell) - rt->x0;
	int j0 =
		down_int((s->y - (s->h / 2) - rc - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((s->y + (s->h / 2) + rc - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double q[2] = { cx(rt, i), cy(rt, j) };
			double d = pcb_spot_dist(s, q[0], q[1]);

			if (d <= 0) {
				// Of a long pad, its length alone (no track
				// is three times as wide), and the ways besides.
				int axes = pcb_exit_axes(s, w, q);
				int along = pcb_exit_axes(s, INFINITY, q);
				unsigned ways = (axes & 1) ? 0x11U : 0;
				unsigned len = (along & 1) ? 0x11U : 0;

				ways |= (axes & 2) ? 0x44U : 0;
				len |= (along & 2) ? 0x44U : 0;
				rt->okway[c] |= (unsigned char)ways;
				rt->side[c] |= (unsigned char)(ways & ~len);
			}
			if (d < r) {
				rt->stub[c] = 1;
			} else if (d < rc) {
				rt->nocut[c] = (unsigned char)fmin(
					ceil(NOCUT_COST * w / rt->cell), 255);
			}
		}
	}
}

// Marks 2 in g the cells along long pad s whose nearest point of the
// line between its ends keeps the edge rule for a track of width w.
static void mark_line(const struct router *rt, unsigned char *g,
		      const struct pcb_spot *s, double w)
{
	double e[2][2];
	double l = NAN;

	if (!s || pcb_pad_ends(s, e) != 2) {
		return;
	}
	l = hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]);
	int n = steps_upto(l, rt->cell / 2);

	for (int k = 0; k < n; k++) {
		double t = k * (rt->cell / 2);
		const double at[2] = { e[0][0] + ((e[1][0] - e[0][0]) * t / l),
				       e[0][1] +
					       ((e[1][1] - e[0][1]) * t / l) };
		int c = cell_at(rt, at);
		double q[2];
		double u = NAN;

		if (c < 0 || g[c]) {
			continue;
		}
		// The cell's own point of the line, not past its ends.
		{
			const double cp[2] = { cx(rt, c % WIN),
					       cy(rt, c / WIN) };

			u = (((cp[0] - e[0][0]) * (e[1][0] - e[0][0])) +
			     ((cp[1] - e[0][1]) * (e[1][1] - e[0][1]))) /
			    l;
			on_line(s, cp, q);
		}
		if (u >= -TOUCH && u <= l + TOUCH && off_edge(rt, q, w)) {
			g[c] = 2;
		}
	}
}

// Marks 1 in g, with aim k in aim_of (k < 0: none), the cells not
// marked yet where a track of width w may end in pad s (NULL: none), as
// it runs there (in_pad): legs inside the pad join it to the pad's
// point (end_legs).
static void mark_inside(struct router *rt, unsigned char *g,
			const struct pcb_spot *s, double w, int k)
{
	if (!s) {
		return;
	}
	int i0 = down_int((s->x - (s->w / 2) - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((s->x + (s->w / 2) - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((s->y - (s->h / 2) - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((s->y + (s->h / 2) - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double q[2] = { cx(rt, i), cy(rt, j) };

			if (!g[c] && in_pad(rt, s, q, w) &&
			    off_edge(rt, q, w)) {
				g[c] = 1;
				if (k >= 0) {
					rt->aim_of[c] = k;
				}
			}
		}
	}
}

// Marks in g the cells of the window a track of width w may end at on
// pad s (NULL: none) for point p: 2 the cells along a long pad whose
// nearest point of the line between its ends keeps the edge rule, then
// 1 the cell of p, if p keeps it, and the cells inside the pad where
// the track may end (mark_inside).  The box of the cells grows box
// (NULL: none).  Returns the number of cells.
static int mark_ends(struct router *rt, unsigned char *g,
		     const struct pcb_spot *s, const double p[2], double w,
		     int *box)
{
	int c = 0;
	int count = 0;

	mark_line(rt, g, s, w);
	c = cell_at(rt, p);
	if (c >= 0 && off_edge(rt, p, w)) {
		g[c] = 1;
	}
	mark_inside(rt, g, s, w, -1);
	for (c = 0; c < WIN * WIN; c++) {
		if (!g[c]) {
			continue;
		}
		count++;
		if (box) {
			box[0] = c % WIN < box[0] ? c % WIN : box[0];
			box[1] = c / WIN < box[1] ? c / WIN : box[1];
			box[2] = c % WIN > box[2] ? c % WIN : box[2];
			box[3] = c / WIN > box[3] ? c / WIN : box[3];
		}
	}
	return count;
}

// The point a track ending in cell c of g (mark_ends) joins at: p, or
// the point of the line of long pad s nearest the cell.
static void end_at(const struct router *rt, const unsigned char *g,
		   const struct pcb_spot *s, const double p[2], int c,
		   double q[2])
{
	if (g[c] == 2) {
		const double cp[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };

		on_line(s, cp, q);
	} else {
		memcpy(q, p, 2 * sizeof *q);
	}
}

// The point of segment g nearest to, into p.
static void seg_point(struct pcb_seg g, const double to[2], double p[2])
{
	double dx = g.b.x - g.a.x;
	double dy = g.b.y - g.a.y;
	double l = (dx * dx) + (dy * dy);
	double t =
		l > 0 ? (((to[0] - g.a.x) * dx) + ((to[1] - g.a.y) * dy)) / l :
			0;

	t = fmin(fmax(t, 0), 1);
	p[0] = g.a.x + (t * dx);
	p[1] = g.a.y + (t * dy);
}

// Whether (x, y) is in a pad of the aims am: copper a track joins at
// the pad's point, as any pad, not on a track through it.
static int in_pad_of(const struct aims *am, double x, double y)
{
	for (size_t k = 0; k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD &&
		    inside_spot(&am->a[k].s, x, y, 0)) {
			return 1;
		}
	}
	return 0;
}

// Whether cell c is in a pad of the aims (in_pad_of).
static int in_aim_pad(const struct router *rt, int c)
{
	return in_pad_of(rt->aims, cx(rt, c % WIN), cy(rt, c / WIN));
}

// Marks in gb the cell of p an end at aim k, 1, if p keeps the edge
// rule for a track of width w (and, on a track or via, is not bad, nor
// in a pad of the aims).
static void aim_point(struct router *rt, int k, const double p[2], double w)
{
	int c = cell_at(rt, p);

	if (c < 0 || !off_edge(rt, p, w) ||
	    (rt->aims->a[k].kind != AIM_PAD &&
	     (rt->bad[c] || in_aim_pad(rt, c)))) {
		return;
	}
	rt->gb[c] = 1;
	rt->aim_of[c] = k;
}

// Marks in gb the cells along the line of the pad of aim k (mark_line)
// not marked yet, then the cell of its point.
static void aim_pad(struct router *rt, int k, double w)
{
	const struct aim *am = &rt->aims->a[k];

	memset(rt->gt, 0, sizeof rt->gt);
	mark_line(rt, rt->gt, &am->s, w);
	for (int c = 0; c < WIN * WIN; c++) {
		if (rt->gt[c] && !rt->gb[c]) {
			rt->gb[c] = rt->gt[c];
			rt->aim_of[c] = k;
		}
	}
	aim_point(rt, k, am->p, w);
	mark_inside(rt, rt->gb, &am->s, w, k);
}

// Marks 3 in gb the cells on the segment of aim k, a track's, not
// marked yet nor bad nor in a pad of the aims, whose nearest point of it
// keeps the edge rule for a track of width w and lies square of the
// cell (a run along x or y or at 45 degrees to it); and, of a track to
// a pin that a join may tee onto (clip_aims), in hug the ways along it
// of the cells nearer it than w, where a track w wide would lie on it.
static void aim_seg(struct router *rt, int k, double w)
{
	struct pcb_seg g = rt->aims->a[k].g;
	double r = rt->cell * HALF_DIAG;
	double box = fmax(r, w);
	int i0 = down_int((fmin(g.a.x, g.b.x) - box - rt->ox) / rt->cell) -
		 rt->x0;
	int i1 =
		up_int((fmax(g.a.x, g.b.x) + box - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((fmin(g.a.y, g.b.y) - box - rt->oy) / rt->cell) -
		 rt->y0;
	int j1 =
		up_int((fmax(g.a.y, g.b.y) + box - rt->oy) / rt->cell) - rt->y0;
	unsigned along = 0;

	for (int d = 0; d < WAYS; d++) {
		double cr = ((g.b.x - g.a.x) * way_dj[d]) -
			    ((g.b.y - g.a.y) * way_di[d]);

		if (fabs(cr) < SAME * hypot(g.b.x - g.a.x, g.b.y - g.a.y)) {
			along |= 1U << d;
		}
	}
	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double cp[2] = { cx(rt, i), cy(rt, j) };
			struct pcb_pt pt = { cp[0], cp[1] };
			double q[2];

			if (pcb_seg_dist(pt, g) < w - TOUCH) {
				rt->hug[c] |= (unsigned char)along;
			}
			if (rt->gb[c] || rt->bad[c] ||
			    pcb_seg_dist(pt, g) > r + TOUCH) {
				continue;
			}
			seg_point(g, cp, q);
			// The run from the cell to the point is square: past
			// an end of the segment it may not be.
			if (off_edge(rt, q, w) && !in_aim_pad(rt, c) &&
			    pcb_square_run(q[0] - cp[0], q[1] - cp[1])) {
				rt->gb[c] = 3;
				rt->aim_of[c] = k;
			}
		}
	}
}

// Marks in gb the cells a track of width w may end at on the aims of
// the connection: along their pads and tracks and at their points, the
// point of the nearest last, so a run straight to it ends there; their
// box into tb.  Returns the number of cells.
static int mark_aims(struct router *rt, double w)
{
	const struct aims *am = rt->aims;
	int count = 0;

	for (size_t k = 0; k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD) {
			aim_pad(rt, (int)k, w);
		} else if (am->a[k].kind == AIM_SEG) {
			aim_seg(rt, (int)k, w);
		} else {
			aim_point(rt, (int)k, am->a[k].p, w);
		}
	}
	aim_point(rt, (int)am->near, am->a[am->near].p, w);
	for (int c = 0; c < WIN * WIN; c++) {
		if (!rt->gb[c]) {
			continue;
		}
		count++;
		rt->tb[0] = c % WIN < rt->tb[0] ? c % WIN : rt->tb[0];
		rt->tb[1] = c / WIN < rt->tb[1] ? c / WIN : rt->tb[1];
		rt->tb[2] = c % WIN > rt->tb[2] ? c % WIN : rt->tb[2];
		rt->tb[3] = c / WIN > rt->tb[3] ? c / WIN : rt->tb[3];
	}
	return count;
}

// The point a track ending in cell c of gb, marked by mark_aims, joins
// at: the point of its aim, or the point of the line of the aim's long
// pad, or of the aim's segment, nearest the cell.
static void aim_end(const struct router *rt, int c, double q[2])
{
	const struct aim *am = &rt->aims->a[rt->aim_of[c]];
	const double cp[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };

	if (rt->gb[c] == 1) {
		memcpy(q, am->p, 2 * sizeof *q);
	} else if (rt->gb[c] == 2) {
		on_line(&am->s, cp, q);
	} else {
		seg_point(am->g, cp, q);
	}
}

// Marks the cells of the pads of the aims in inq, and for a track w
// wide square into them (mark_square).
static void aim_pads(struct router *rt, double w)
{
	for (size_t k = 0; k < rt->aims->n; k++) {
		if (rt->aims->a[k].kind == AIM_PAD) {
			mark_pad(rt, rt->inq, &rt->aims->a[k].s, w);
			mark_square(rt, &rt->aims->a[k].s, w);
		}
	}
}

// The ends of a section: points a and b, each in its pad (sa, sb), or
// NULL for a point between; or b on the copper of aims (NULL: none);
// and the way it leaves a by, plus 1, or 0 for any (lead of the router).
// Of the whole connection, its end pads (ea, eb) and the copper it may
// end on (ends), which every section crosses square (mark_square); and
// the way the track comes into a, plus 1, or 0 (dir of the router).
struct sect {
	int lead;
	const double *a;
	const struct pcb_spot *sa;
	const double *b;
	const struct pcb_spot *sb;
	const struct aims *aims;
	const struct pcb_spot *ea;
	const struct pcb_spot *eb;
	const struct aims *ends;
	int dir;
};

// The corners of a track: n points at xy.
struct path {
	double *xy;
	size_t n;
};

// Clears the ends and the states of the search for a new one.
static void new_search(struct router *rt)
{
	memset(rt->inp, 0, sizeof rt->inp);
	memset(rt->inq, 0, sizeof rt->inq);
	memset(rt->ga, 0, sizeof rt->ga);
	memset(rt->gb, 0, sizeof rt->gb);
	memset(rt->hug, 0, sizeof rt->hug);
	memset(rt->okway, 0, sizeof rt->okway);
	memset(rt->side, 0, sizeof rt->side);
	memset(rt->stub, 0, sizeof rt->stub);
	memset(rt->nocut, 0, sizeof rt->nocut);
	rt->tb[0] = rt->tb[1] = WIN;
	rt->tb[2] = rt->tb[3] = -1;
	rt->aims = NULL;
	rt->lead = 0;
	rt->dir = 0;
	if (++rt->search == 0) {
		memset(rt->stamp, 0, sizeof rt->stamp);
		rt->search = 1;
	}
	rt->nheap = 0;
}

// Lays the window for the section sc of the connection cn and marks its
// ends; returns 0 if an end is off it or breaks the edge rule.
static int section_window(struct router *rt, const struct conn *cn,
			  const struct sect *sc, int ce[2])
{
	const double *a = sc->a;
	const double *b = sc->b;
	struct pcb_pt mid = { (a[0] + b[0]) / 2, (a[1] + b[1]) / 2 };
	struct pcb_pt grid = { a[0], a[1] };

	window(rt, cn, mid, grid);
	ce[0] = cell_at(rt, a);
	ce[1] = cell_at(rt, b);
	new_search(rt);
	rt->aims = sc->aims;
	// Nothing overrides the edge, not even at the ends.
	if (ce[0] < 0 || ce[1] < 0 ||
	    !mark_ends(rt, rt->ga, sc->sa, a, cn->w, NULL) ||
	    !(sc->aims ? mark_aims(rt, cn->w) :
			 mark_ends(rt, rt->gb, sc->sb, b, cn->w, rt->tb))) {
		return 0;
	}
	mark_pad(rt, rt->inp, sc->sa, cn->w);
	mark_pad(rt, rt->inq, sc->sb, cn->w);
	mark_square(rt, sc->sa, cn->w);
	mark_square(rt, sc->sb, cn->w);
	mark_square(rt, sc->ea, cn->w);
	mark_square(rt, sc->eb, cn->w);
	if (sc->aims) {
		aim_pads(rt, cn->w);
	}
	for (size_t k = 0; !sc->aims && sc->ends && k < sc->ends->n; k++) {
		if (sc->ends->a[k].kind == AIM_PAD) {
			mark_square(rt, &sc->ends->a[k].s, cn->w);
		}
	}
	return 1;
}

// Whether the search may leave its start cell c the way d: within a
// quarter of the lead, and where a track may not turn (mark_square),
// on the way it comes in by.
static int start_ok(const struct router *rt, int c, int d)
{
	if (rt->lead && abs(d - rt->lead + 1) > 2 &&
	    abs(d - rt->lead + 1) < WAYS - 2) {
		return 0;
	}
	return !rt->dir || (!rt->stub[c] && !rt->okway[c]) || d == rt->dir - 1;
}

// Whether a track may cross cell c the way d: any way but in a pad at
// an end, along its axes there (mark_square).
static int way_ok(const struct router *rt, int c, int d)
{
	return !rt->okway[c] || ((rt->okway[c] >> d) & 1U);
}

// Whether way d of cell c crosses a long pad's side (mark_square).
static int side_way(const struct router *rt, int c, int d)
{
	return (rt->side[c] >> d) & 1;
}

// In line: the section sc from cell ca to cell cb as one straight track,
// into out, if it is clear; returns whether it is.  In line are ends
// along x or y, and two joints, in no pad, on a diagonal.
static int straight(struct router *rt, const struct sect *sc, const int ce[2],
		    struct path *out)
{
	int ca = ce[0];
	int cb = ce[1];
	int ni = (cb % WIN) - (ca % WIN);
	int nj = (cb / WIN) - (ca / WIN);
	int di = (ni > 0) - (ni < 0);
	int dj = (nj > 0) - (nj < 0);
	int d = 0;
	int clear = 1;

	if (rt->ga[ca] != 1 || rt->gb[cb] != 1 ||
	    (fabs(sc->a[0] - sc->b[0]) >= SAME &&
	     fabs(sc->a[1] - sc->b[1]) >= SAME &&
	     (sc->sa || sc->sb || sc->aims || abs(ni) != abs(nj)))) {
		return 0;
	}
	for (int c = ca; clear && c != cb; c += (dj * WIN) + di) {
		clear = !(rt->bad[c] & 2U) &&
			(!rt->bad[c] || rt->inp[c] || rt->inq[c]);
	}
	while (d < WAYS && (way_di[d] != di || way_dj[d] != dj)) {
		d++;
	}
	if (!clear || d == WAYS || !way_ok(rt, ca, d) || !way_ok(rt, cb, d) ||
	    !start_ok(rt, ca, d)) {
		return 0;
	}
	out->xy = pcb_alloc(4 * sizeof *out->xy);
	memcpy(out->xy, sc->a, 2 * sizeof *out->xy);
	memcpy(out->xy + 2, sc->b, 2 * sizeof *out->xy);
	out->n = 2;
	return 1;
}

// Where the line through o along u meets segment g: the point into m
// and its place along the line (o + t u) into t; returns 0 where it
// meets none of g (the line along g).
static int line_meets(const double o[2], double ux, double uy, struct pcb_seg g,
		      double m[2], double *t)
{
	double vx = g.b.x - g.a.x;
	double vy = g.b.y - g.a.y;
	double den = (ux * vy) - (uy * vx);
	double s = 0;

	if (fabs(den) < SAME * hypot(ux, uy) * hypot(vx, vy) ||
	    fabs(den) < TOUCH) {
		return 0;
	}
	*t = (((g.a.x - o[0]) * vy) - ((g.a.y - o[1]) * vx)) / den;
	s = (((g.a.x - o[0]) * uy) - ((g.a.y - o[1]) * ux)) / den;
	if (s < -TOUCH || s > 1 + TOUCH) {
		return 0;
	}
	m[0] = o[0] + (*t * ux);
	m[1] = o[1] + (*t * uy);
	return 1;
}

// The most a run into a track is laid on or back to meet it (seg_meet),
// in cells.
#define MEET_CELLS (2 * HALF_DIAG)

// Whether the way found to state s is one straight run from its start.
static int straight_run(const struct router *rt, int s)
{
	int d = s % WAYS;

	for (int c = s / WAYS;; c -= (way_dj[d] * WIN) + way_di[d]) {
		int pd = rt->back[(c * WAYS) + d];

		if (pd == WAYS) {
			return 1;
		}
		if (pd != d) {
			return 0;
		}
	}
}

// Whether a track coming into state s, of a cell of gb, may end there:
// on a track (aim_seg, or the point of one), only where its run, on or
// back by no more than MEET_CELLS, meets it; where that is nearer than
// sq to the pad the track leaves (clip_aims), only a run straight from
// its start, square to it.
static int meets(const struct router *rt, int s)
{
	int c = s / WAYS;
	int d = s % WAYS;
	const struct aim *a = NULL;
	const double o[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };
	double m[2];
	double t = 0;

	if (!rt->aims || !rt->gb[c] || rt->gb[c] == 2) {
		return 1;
	}
	a = &rt->aims->a[rt->aim_of[c]];
	if (a->kind != AIM_SEG) {
		return 1;
	}
	if (!line_meets(o, way_di[d], way_dj[d], a->g, m, &t) ||
	    fabs(t) * hypot(way_di[d], way_dj[d]) > MEET_CELLS * rt->cell) {
		return 0;
	}
	return a->sq <= 0 || pcb_spot_dist(&a->ps, m[0], m[1]) >= a->sq ||
	       (straight_run(rt, s) &&
		fabs(((a->g.b.x - a->g.a.x) * way_di[d]) +
		     ((a->g.b.y - a->g.a.y) * way_dj[d])) <
			SAME * hypot(a->g.b.x - a->g.a.x, a->g.b.y - a->g.a.y));
}

// What ending in cell c costs more than a step: TEE_COST at an end on a
// track or via, none elsewhere.
static double tee_cost(const struct router *rt, int c)
{
	if (!rt->gb[c] || !rt->aims ||
	    rt->aims->a[rt->aim_of[c]].kind == AIM_PAD) {
		return 0;
	}
	return TEE_COST;
}

// Reaches from state s the states round its cell: straight while in a
// pad, never into a cell bad unless in a pad of an end (or the target),
// and no sharp turns.
static void expand(struct router *rt, int s)
{
	int c = s / WAYS;
	int d = s % WAYS;
	int i = c % WIN;
	int j = c / WIN;

	for (int nd = 0; nd < WAYS; nd++) {
		int ni = i + way_di[nd];
		int nj = j + way_dj[nd];
		int nc = 0;
		int turn = 0;
		struct step to;

		// Straight while in a pad, or by one at an end (mark_square).
		if ((rt->inp[c] || rt->inq[c] || rt->stub[c]) && nd != d) {
			continue;
		}
		if (ni < 0 || nj < 0 || ni >= WIN || nj >= WIN) {
			continue;
		}
		nc = (nj * WIN) + ni;
		if (!way_ok(rt, nc, nd)) {
			continue;
		}
		if (!rt->gb[nc] &&
		    ((rt->bad[nc] & 2U) ||
		     (rt->bad[nc] && !rt->inq[nc] && !rt->inp[nc]))) {
			continue;
		}
		turn = abs(nd - d);
		turn = turn > 4 ? WAYS - turn : turn;
		if (turn > 2) {
			continue; // No sharp turns.
		}
		to.s = (nc * WAYS) + nd;
		to.c = rt->cost[s] + (nd % 2 ? DIAG : 1) + (turn * BEND) +
		       tee_cost(rt, nc);
		if (rt->cross[nc]) {
			to.c += CROSS_COST;
		}
		if (((unsigned)rt->hug[nc] & (1U << nd)) != 0) {
			to.c += HUG_COST;
		}
		// A right angle with no room for its cut (nocut): as dear
		// as the way round by legs that fit.
		if (turn == 2 && rt->nocut[c]) {
			to.c += rt->nocut[c];
		}
		// Across a long pad's side, out of it or into it.
		if ((side_way(rt, c, nd) && !rt->okway[nc]) ||
		    (side_way(rt, nc, nd) && !rt->okway[c])) {
			to.c += SIDE_COST / rt->cell;
		}
		to.d = d;
		reach(rt, to);
	}
}

// Whether the search from the start cells may reach the target's at
// all: a flood of the cells, each step as the search takes it but for
// its turns and its way out of a pad, so of more cells than the search
// reaches.  If not, the cell of it nearest the target into *best, as
// the search would tell it.
static int can_reach(struct router *rt, int *best)
{
	double near = estimate(rt, *best);
	int n = 0;

	memset(rt->seen, 0, sizeof rt->seen);
	for (int c = 0; c < WIN * WIN; c++) {
		if (rt->ga[c]) {
			rt->seen[c] = 1;
			rt->flood[n++] = c;
		}
	}
	for (int k = 0; k < n; k++) {
		int c = rt->flood[k];
		double e = estimate(rt, c);

		if (e < near) {
			near = e;
			*best = c;
		}
		for (int nd = 0; nd < WAYS; nd++) {
			int ni = (c % WIN) + way_di[nd];
			int nj = (c / WIN) + way_dj[nd];
			int nc = (nj * WIN) + ni;

			if (ni < 0 || nj < 0 || ni >= WIN || nj >= WIN) {
				continue;
			}
			if (rt->gb[nc]) {
				return 1;
			}
			if (rt->seen[nc] || (rt->bad[nc] & 2U) ||
			    (rt->bad[nc] && !rt->inq[nc] && !rt->inp[nc])) {
				continue;
			}
			rt->seen[nc] = 1;
			rt->flood[n++] = nc;
		}
	}
	return 0;
}

// The search from the start cells to the target's: the state reached
// there, or -1, the cell nearest the target in *best.
static int search_to(struct router *rt, int *best)
{
	double near = estimate(rt, *best);
	if (!can_reach(rt, best)) {
		return -1;
	}

	for (int c = 0; c < WIN * WIN; c++) {
		for (int d = 0; rt->ga[c] && d < WAYS; d++) {
			struct step to = { (c * WAYS) + d, 0, WAYS };

			if (!start_ok(rt, c, d) || !way_ok(rt, c, d)) {
				continue;
			}

			rt->inp[c] = 1;
			reach(rt, to);
		}
	}
	while (rt->nheap) {
		int s = pop(rt);
		int c = s / WAYS;
		double e = estimate(rt, c);

		if (!(++rt->steps & 0xfffUL) && spent(rt)) {
			return -1;
		}
		if (rt->gb[c] && rt->cost[s] > 0 && meets(rt, s)) {
			return s;
		}
		if (e < near) {
			near = e;
			*best = c;
		}
		expand(rt, s);
	}
	return -1;
}

// The corners of the way found from state goal back to its start, into
// out, from b to a; returns the start cell.
static int trace(struct router *rt, int goal, struct path *out)
{
	size_t m = 0;
	size_t cap = PATH_START;
	int start = -1;

	out->xy = pcb_alloc(2 * cap * sizeof *out->xy);
	for (int st = goal, last = -1;;) {
		int d = st % WAYS;
		int c = st / WAYS;
		int pd = rt->back[st];

		if (m + 1 >= cap) {
			double *more = NULL;

			cap *= 2;
			more = realloc(out->xy, 2 * cap * sizeof *out->xy);
			if (!more) {
				pcb_die("out of memory");
			}
			out->xy = more;
		}
		if (last < 0 || d != last || pd == WAYS) {
			out->xy[2 * m] = cx(rt, c % WIN);
			out->xy[(2 * m) + 1] = cy(rt, c / WIN);
			m++;
		}
		if (pd == WAYS) {
			start = c;
			break;
		}
		last = d;
		st = ((c - (way_dj[d] * WIN) - way_di[d]) * WAYS) + pd;
	}
	out->n = m;
	return start;
}

// Puts the first corner of p, a point of the grid, at q, the point
// it joins, by legs along x and y no longer than half a cell's
// diagonal, inside the copper it joins: the run to it goes on (or back)
// to q along its way if that is x or y, then a leg square to it; else
// a leg along x, then one along y.  So every run stays along x or y or
// at 45 degrees, and the run that crosses a pad's edge is the search's.
static void end_legs(struct path *p, const double q[2])
{
	double *xy = p->xy;
	double dx = q[0] - xy[0];
	double dy = q[1] - xy[1];
	int run_x = p->n >= 2 && fabs(xy[1] - xy[3]) < SAME;
	int run_y = p->n >= 2 && fabs(xy[0] - xy[2]) < SAME;
	double corner[2][2];
	size_t k = 0;

	if (run_x && !run_y) {
		xy[0] = q[0];
	} else if (run_y && !run_x) {
		xy[1] = q[1];
	} else if (fabs(dx) >= SAME && fabs(dy) >= SAME) {
		corner[k][0] = q[0];
		corner[k++][1] = xy[1];
	}
	if (fabs(q[0] - xy[0]) < SAME && fabs(q[1] - xy[1]) < SAME) {
		xy[0] = q[0];
		xy[1] = q[1];
		return;
	}
	corner[k][0] = q[0];
	corner[k++][1] = q[1];
	p->xy = pcb_grow(p->xy, (2 * (p->n + k)) - 1, sizeof *p->xy);
	memmove(p->xy + (2 * k), p->xy, 2 * p->n * sizeof *p->xy);
	for (size_t i = 0; i < k; i++) {
		p->xy[2 * i] = corner[k - 1 - i][0];
		p->xy[(2 * i) + 1] = corner[k - 1 - i][1];
	}
	p->n += k;
}

// Of a track ending on the segment g of an aim (meets): the point where
// the line of the last run of p (from b, its first corner) meets g,
// into q, where it is past the run's other end and at most MEET_CELLS
// from its own; returns 0 where there is none, q left alone.
static int seg_meet(const struct router *rt, const struct path *p,
		    struct pcb_seg g, double q[2])
{
	const double *xy = p->xy;
	double m[2];
	double t = 0;

	if (p->n < 2 ||
	    !line_meets(xy + 2, xy[0] - xy[2], xy[1] - xy[3], g, m, &t) ||
	    t <= 0 ||
	    hypot(m[0] - xy[0], m[1] - xy[1]) > MEET_CELLS * rt->cell) {
		return 0;
	}
	memcpy(q, m, sizeof m);
	return 1;
}

// Puts the ends of the corners of out, from b to a, where they join
// (qb, qa) by legs (end_legs), then turns them round, from a to b.
static void exact_ends(struct path *out, const double qa[2], const double qb[2])
{
	double *xy = NULL;
	size_t m = 0;

	end_legs(out, qb);
	xy = out->xy;
	m = out->n;
	for (size_t i = 0; i < m / 2; i++) {
		for (size_t k = 0; k < 2; k++) {
			double t = xy[(2 * i) + k];

			xy[(2 * i) + k] = xy[(2 * (m - 1 - i)) + k];
			xy[(2 * (m - 1 - i)) + k] = t;
		}
	}
	end_legs(out, qa);
}

// Routes the section sc of the connection cn, both ends in the window
// laid about their middle, straight while in the pad of either; a long
// pad is left or met at any point of the line between its ends.  Its
// corners, from a to b, go to out; returns 0 if there is no way, and
// where it got nearest goes to near.
static int section(struct router *rt, const struct conn *cn,
		   const struct sect *sc, struct path *out, double near[2])
{
	int ce[2] = { 0, 0 };
	int goal = -1;
	int best = 0;
	int start = -1;
	double qa[2];
	double qb[2];

	near[0] = sc->a[0];
	near[1] = sc->a[1];
	if (!section_window(rt, cn, sc, ce)) {
		return 0;
	}
	rt->lead = sc->lead;
	rt->dir = sc->dir;
	best = ce[0];
	// Straight to b only where b is the point of the aim marked there.
	if ((!sc->aims || rt->aim_of[ce[1]] == (int)sc->aims->near) &&
	    straight(rt, sc, ce, out)) {
		rt->hit = sc->aims ? rt->aim_of[ce[1]] : -1;
		return 1;
	}
	goal = search_to(rt, &best);
	if (goal < 0) {
		near[0] = cx(rt, best % WIN);
		near[1] = cy(rt, best / WIN);
		return 0;
	}
	start = trace(rt, goal, out);
	if (sc->aims) {
		int k = rt->aim_of[goal / WAYS];

		aim_end(rt, goal / WAYS, qb);
		rt->hit = k;
		// On a track the last run goes on, or back, to meet it.
		if (rt->aims->a[k].kind == AIM_SEG &&
		    seg_meet(rt, out, rt->aims->a[k].g, qb)) {
			out->xy[0] = qb[0];
			out->xy[1] = qb[1];
		}
	} else {
		end_at(rt, rt->gb, sc->sb, sc->b, goal / WAYS, qb);
	}
	end_at(rt, rt->ga, sc->sa, sc->a, start, qa);
	exact_ends(out, qa, qb);
	return 1;
}

// A point between the sections of the connection cn: on the grid of
// the first pad, the straight line's point p, or slid sideways (u the
// way across) off copper and out of cutouts, as near as it is clear;
// returns 0 if none is.
static int midpoint(const struct router *rt, const struct conn *cn,
		    const double *p, const double *u, double q[2])
{
	const char *who = NULL;

	for (int k = 0; k <= 2 * SLIDE; k++) {
		int half = (k + 1) / 2;
		double t = (k % 2 ? 1 : -1) * (double)half * CELL;
		struct disk_on d = { 0, 0, cn->w / 2, cn->layer, cn->net };

		q[0] = rt->ox +
		       ((double)lround((p[0] + (u[0] * t) - rt->ox) / CELL) *
			CELL);
		q[1] = rt->oy +
		       ((double)lround((p[1] + (u[1] * t) - rt->oy) / CELL) *
			CELL);
		d.x = q[0];
		d.y = q[1];
		if (free_at(rt, &d, &who)) {
			return 1;
		}
	}
	return 0;
}

// A connection being routed in sections: from pa to pb, in its pads s0
// and s1 (NULL for a point), or pb on the copper of aims (NULL: none),
// in k sections, their joints the points of joint; the corners so far,
// and where it got stuck; lead, the way it leaves pa by, plus 1, or 0;
// dir, the way a track comes into pa, plus 1, or 0 (struct sect).
struct sections {
	int lead;
	int dir;
	double pa[2];
	double pb[2];
	const struct pcb_spot *s0;
	const struct pcb_spot *s1;
	const struct aims *aims;
	int k;
	double *joint;
	struct path all;
	double near[2];
};

// Whether the run from a through b to c goes straight on.
static int straight_on(const double a[2], const double b[2], const double c[2])
{
	double ux = b[0] - a[0];
	double uy = b[1] - a[1];
	double vx = c[0] - b[0];
	double vy = c[1] - b[1];

	return fabs((ux * vy) - (uy * vx)) < SAME * hypot(ux, uy) &&
	       (ux * vx) + (uy * vy) > 0;
}

// The way of the eight the last run of p goes, plus 1; 0 if none.
static int run_dir(const struct path *p)
{
	const double *e = p->xy + (2 * p->n) - 4;
	int di = 0;
	int dj = 0;

	if (p->n < 2) {
		return 0;
	}
	di = (e[2] - e[0] > SAME) - (e[2] - e[0] < -SAME);
	dj = (e[3] - e[1] > SAME) - (e[3] - e[1] < -SAME);
	for (int d = 0; d < WAYS; d++) {
		if (way_di[d] == di && way_dj[d] == dj && (di || dj)) {
			return d + 1;
		}
	}
	return 0;
}

// Routes section i of sn of the connection cn, and adds its corners;
// returns 0 if there is no way.
static int add_section(struct router *rt, const struct conn *cn,
		       struct sections *sn, int i)
{
	double from[2];
	double to[2];
	struct path out = { NULL, 0 };
	struct sect sc;
	size_t nall = sn->all.n;
	int ok = 0;

	if (!i) {
		memcpy(from, sn->pa, sizeof from);
	} else {
		memcpy(from, sn->all.xy + (2 * nall) - 2, sizeof from);
	}
	memcpy(to, i == sn->k - 1 ? sn->pb : sn->joint + (2 * i), sizeof to);
	sc.a = from;
	sc.sa = i ? NULL : sn->s0;
	sc.b = to;
	sc.sb = i == sn->k - 1 ? sn->s1 : NULL;
	sc.aims = i == sn->k - 1 ? sn->aims : NULL;
	sc.lead = i ? 0 : sn->lead;
	sc.ea = sn->s0;
	sc.eb = sn->s1;
	sc.ends = sn->aims;
	sc.dir = i ? run_dir(&sn->all) : sn->dir;
	ok = section(rt, cn, &sc, &out, sn->near);
	// The sections end to end, each joint once, and none a corner of
	// a track that runs straight on through it.
	for (size_t j = nall ? 1 : 0; ok && j < out.n; j++) {
		const double *e = sn->all.xy;

		if (sn->all.n >= 2 && j == 1 &&
		    straight_on(e + (2 * sn->all.n) - 4,
				e + (2 * sn->all.n) - 2, out.xy + 2)) {
			sn->all.n--;
		}
		sn->all.xy = pcb_grow(sn->all.xy, (2 * sn->all.n) + 1,
				      sizeof *sn->all.xy);
		sn->all.xy[2 * sn->all.n] = out.xy[2 * j];
		sn->all.xy[(2 * sn->all.n) + 1] = out.xy[(2 * j) + 1];
		sn->all.n++;
	}
	free(out.xy);
	return ok;
}

// The ends of the connection cn from pad a to pad b into sn: of a long
// pad, the point of the line between its ends nearest the other pad;
// or, with at, from the point at to a.
static void connect_ends(const struct router *rt, const struct conn *cn,
			 const struct pcb_spot sp[2], const double *at,
			 struct sections *sn)
{
	pad_point(rt, &sp[0], (const double[2]){ sp[1].x, sp[1].y }, cn->w,
		  sn->pa);
	pad_point(rt, &sp[1], sn->pa, cn->w, sn->pb);
	pad_point(rt, &sp[0], sn->pb, cn->w, sn->pa);
	sn->s0 = &sp[0];
	sn->s1 = &sp[1];
	if (at) {
		// From the point to the pad, so the point is on the grid.
		pad_point(rt, &sp[0], at, cn->w, sn->pb);
		memcpy(sn->pa, at, sizeof sn->pa);
		sn->s0 = NULL;
		sn->s1 = &sp[0];
	}
}

static void rip(struct router *rt, int n, long l);

// The pin of a pad's key, its place among the pads of the pin cut off
// (j.2/1 is pin j.2), into buf of n.
static const char *key_pin(const char *key, char *buf, size_t n)
{
	const char *slash = strchr(key, '/');

	(void)snprintf(buf, n, "%.*s",
		       (int)(slash ? (size_t)(slash - key) : strlen(key)), key);
	return buf;
}

// Tells in stuck that the copper of the connection cn from the pad of
// key ka to that of kb breaks a rule (br), so it is not laid; and the
// statement that usually answers it: a width narrow enough by the
// distance it lacks, or moving the part.
static void tell_illegal(struct router *rt, const struct conn *cn,
			 const char *ka, const char *kb,
			 const struct pcb_breach *br)
{
	char text[STUCK_LEN / 2];
	char pa[STUCK_LEN / 8];
	char pb[STUCK_LEN / 8];
	char fix[STUCK_LEN / 2] = "move the part or what is in the way";
	double w = floor((cn->w - (2 * (br->limit - br->d))) * 1000) / 1000;

	pcb_breach_text(br, text, sizeof text);
	if ((!strcmp(br->rule, "clearance") || !strcmp(br->rule, "edge")) &&
	    w > 0) {
		(void)snprintf(fix, sizeof fix,
			       "width %s %s %.3f, or move the part or what is "
			       "in the way",
			       key_pin(ka, pa, sizeof pa),
			       key_pin(kb, pb, sizeof pb), w);
	}
	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "the copper from %s to %s on %s, %.3f wide, is not "
		       "laid: it %.1500s; try: %.1500s",
		       ka, kb, rt->b.layer[cn->layer].name, cn->w, text, fix);
	rt->stuck_cell = 0;
}

// Adds the track of corners all of the connection cn named by the pads
// of keys ka and kb, and the connection, if its copper is legal
// (pcb_link_legal, as pcbcheck(1) holds it); returns it, or -1, and the
// fault in stuck, if it is not.
// Takes off each segment of a connection's track, of this round, that
// lies on a zone of its net as laid (pcb_track_zoned): the zone joins
// the copper on either side of it, which ends in the zone, so the
// segment would double it; the rest of the track stays, in pieces.
// Whether track t is of this round's copper: a block's is as its
// section has it.
static int ours_track(const struct router *rt, const struct pcb_track *t)
{
	return t->link >= 0 &&
	       ((size_t)t->link < rt->ours || (size_t)t->link >= rt->nkept);
}

static void unzone(struct router *rt)
{
	char *need = pcb_alloc(rt->b.nregion + 1);
	struct pcb_area *a = NULL;
	size_t k = 0;
	int any = 0;

	// Only the areas a track of the round could lie on are laid
	// (pcb_track_zoned looks at no other): none, often.
	memset(need, 0, rt->b.nregion + 1);
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t l = 0; ours_track(rt, t) && l < rt->b.nregion;
		     l++) {
			const struct pcb_region *r = &rt->b.region[l];

			need[l] |= (char)(r->area && r->net == t->net &&
					  r->layer == t->layer);
			any |= need[l];
		}
	}
	a = any ? pcb_areas_of(&rt->b, 0, need) : NULL;
	free(need);
	for (size_t i = 0; a && i < rt->b.ntrack; i++) {
		struct pcb_track *t = &rt->b.track_[i];
		struct pcb_track rest = *t;
		size_t j = 0;

		if (!ours_track(rt, t) || !pcb_track_zoned(&rt->b, a, t, &j)) {
			continue;
		}
		// Segment j goes: the points after it make a track of their
		// own, looked at in its turn.
		rest.n = t->n - j;
		rest.xy = pcb_alloc(2 * rest.n * sizeof *rest.xy);
		memcpy(rest.xy, t->xy + (2 * j), 2 * rest.n * sizeof *rest.xy);
		t->n = j;
		rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
					sizeof *rt->b.track_);
		rt->b.track_[rt->b.ntrack++] = rest;
		i--;
	}
	// The pieces of fewer than two points go.
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].n < 2) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	pcb_index_stale(&rt->b);
	pcb_free_areas(&rt->b, a);
}

// Whether track t of connection l starves pad g->k of part g->q of
// spokes to region g->r (starves).
static int starves_pad(struct router *rt, long l, const struct pcb_track *t,
		       const struct guard *g)
{
	struct pcb *b = &rt->b;
	const struct pcb_region *r = &b->region[g->r];
	double box[4];
	double m = (t->w / 2) + b->clearance;
	int near = 0;
	int all = 0;
	int was = 0;

	if (!pcb_spoked(b, r, g->q, g->k)) {
		return 0;
	}
	relief_box(b, g->q, g->k, box);
	for (size_t j = 1; !near && j < t->n; j++) {
		const double *a = t->xy + (2 * j) - 2;

		near = fmin(a[0], a[2]) - m < box[2] &&
		       fmax(a[0], a[2]) + m > box[0] &&
		       fmin(a[1], a[3]) - m < box[3] &&
		       fmax(a[1], a[3]) + m > box[1];
	}
	if (!near ||
	    pcb_spokes_joined(b, r, NULL, g->q, g->k, &all) >= b->spokes ||
	    all < 0) {
		return 0;
	}
	// The copper of l on no layer: as it was without it.
	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == l) {
			b->track_[i].layer += (int)b->nlayer;
		}
	}
	was = pcb_spokes_joined(b, r, NULL, g->q, g->k, &all);
	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == l) {
			b->track_[i].layer -= (int)b->nlayer;
		}
	}
	return was >= b->spokes;
}

// Whether the copper of connection l starves a pad of a zone of another
// net on its layer of spokes, as pcbcheck(1) finds a starved thermal
// (pcb_spokes_joined, of the zone poured round the pad): fewer than
// rule spokes join it, and as many joined without the copper.  The
// first such pad, and its zone, into *g.
static int starves(struct router *rt, long l, struct guard *g)
{
	struct pcb *b = &rt->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t ri = 0; t->link == l && ri < b->nregion; ri++) {
			const struct pcb_region *r = &b->region[ri];

			if (r->open || r->net < 0 || r->net == t->net ||
			    r->layer != t->layer) {
				continue;
			}
			for (size_t q = 0; q < b->npart; q++) {
				const struct pcb_part *p = &b->part[q];

				for (size_t k = 0;
				     p->placed && p->fp && k < p->fp->npad;
				     k++) {
					*g = (struct guard){ q, k, ri };
					if (starves_pad(rt, l, t, g)) {
						return 1;
					}
				}
			}
		}
	}
	return 0;
}

// Tells in stuck that the copper of the connection cn from the pad of
// key ka to that of kb starves pad g of spokes (starves), so it is not
// laid.
static void tell_starved(struct router *rt, const struct conn *cn,
			 const char *ka, const char *kb, const struct guard *g)
{
	const struct pcb_part *p = &rt->b.part[g->q];

	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "the copper from %s to %s on %s, %.3f wide, is not "
		       "laid: it starves the thermal of pad %s.%s (%s) to %s "
		       "of spokes, fewer than rule spokes %d; try: move the "
		       "part or what is in the way",
		       ka, kb, rt->b.layer[cn->layer].name, cn->w, p->name,
		       p->fp->pad[g->k].name, pcb_ref(p), rt->b.region[g->r].by,
		       rt->b.spokes);
	rt->stuck_cell = 0;
}

// Guards pad g (struct router: guard), if it is not yet, and marks the
// connection to be searched again.
static void guard(struct router *rt, const struct guard *g)
{
	for (size_t i = 0; i < rt->nguard; i++) {
		if (rt->guard[i].q == g->q && rt->guard[i].k == g->k &&
		    rt->guard[i].r == g->r) {
			return;
		}
	}
	rt->guard = pcb_grow(rt->guard, rt->nguard, sizeof *rt->guard);
	rt->guard[rt->nguard++] = *g;
	rt->guarded = 1;
}

static int add_link_track(struct router *rt, const struct conn *cn,
			  const char *ka, const char *kb, struct path all)
{
	struct guard g;
	int l = pcb_add_link(&rt->b, cn->net, ka, kb, cn->w);
	struct pcb_track t;
	struct pcb_breach br;

	t.net = cn->net;
	t.layer = cn->layer;
	t.link = l;
	t.w = cn->w;
	t.n = all.n;
	t.xy = all.xy;
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
	if (!pcb_link_legal(&rt->b, l, !alone(rt), &br)) {
		tell_illegal(rt, cn, ka, kb, &br);
		rip(rt, cn->net, l);
		return -1;
	}
	if (starves(rt, l, &g)) {
		tell_starved(rt, cn, ka, kb, &g);
		rip(rt, cn->net, l);
		guard(rt, &g);
		return -1;
	}
	return l;
}

// How far p is from q along x or y, the farther.
static double apart(const double p[2], const double q[2])
{
	return fmax(fabs(p[0] - q[0]), fabs(p[1] - q[1]));
}

// Whether q lies within w of the copper sn's last section ends on: pad
// s1, or the pads, vias and runs of its aims.
static int near_end(const struct sections *sn, const double q[2], double w)
{
	const struct aims *am = sn->aims;

	if (sn->s1 && inside_spot(sn->s1, q[0], q[1], w)) {
		return 1;
	}
	for (size_t k = 0; am && k < am->n; k++) {
		const struct aim *a = &am->a[k];
		struct pcb_seg st[2] = { a->g,
					 { { q[0], q[1] }, { q[0], q[1] } } };

		if (a->kind == AIM_SEG ? pcb_seg_seg(st) <= w :
					 inside_spot(&a->s, q[0], q[1], w)) {
			return 1;
		}
	}
	return 0;
}

// The joints of the way round of sn, of the corners p of its search,
// from pb to pa, in cells of the coarse grid: each corner, and the cells
// along a run that keep two joints no more than SPAN cells apart, but
// none within MARGIN cells of an end, which a section reaches.  The
// first within a track's width w of the copper the way ends on (near_end)
// ends them, where the last section from the joint before fits: it goes
// on to that copper, not round it to a joint on it and back.
static void joints(const struct router *rt, struct sections *sn, struct path p,
		   double w)
{
	const double *last = sn->pa;
	size_t nj = 0;

	sn->joint = pcb_alloc(2 * sizeof *sn->joint);
	for (size_t c = p.n - 1; c > 0; c--) {
		const double *a = &p.xy[2 * c];
		const double *b = &p.xy[(2 * c) - 2];
		int n = (int)lround(apart(a, b) / rt->cell);

		for (int s = 1; s <= n; s++) {
			const double q[2] = { a[0] + ((b[0] - a[0]) * s / n),
					      a[1] + ((b[1] - a[1]) * s / n) };

			if ((s < n && apart(q, last) < SPAN * CELL) ||
			    apart(q, sn->pa) <= MARGIN * CELL ||
			    apart(q, sn->pb) <= MARGIN * CELL ||
			    (c == 1 && s == n)) {
				continue;
			}
			if (near_end(sn, q, w) &&
			    apart(last, sn->pb) < SPAN * CELL) {
				sn->k = (int)nj + 1;
				return;
			}
			sn->joint = pcb_grow(sn->joint, (2 * nj) + 1,
					     sizeof *sn->joint);
			memcpy(sn->joint + (2 * nj), q, sizeof q);
			last = sn->joint + (2 * nj++);
		}
	}
	sn->k = (int)nj + 1;
}

// The cells of the way round of ends far apart along x or y, in a
// window of room times that: as coarse as makes it fit, in mm.
static double coarse_cell(double far, double room)
{
	return ceil(far * room / ((WIN - 1) * CELL)) * CELL;
}

// The way of the connection cn of sn, too long for one window, round
// whatever lies between its ends: one window laid over both, with room
// round them, its cells as coarse as makes it fit, searched from pa to
// pb as any window is.  A cell need only be clear itself, as a cell of
// the grid is: the sections find the way from one to the next, and
// fail where a wall thinner than the cells let the search through.
// A gap is seen only where the center of a cell falls in it: one with
// less room to spare than a cell is found by chance, and the way goes
// round it or is none (the fault says so, told_way).
// With no way in that window (a cutout to go round the far way, as a
// pass statement asks) it is looked for in the window laid as far up,
// down, left and right of there as keeps both ends MARGIN cells in it,
// then in one of 2 and of 4 times the room.  The points of the way
// found are the joints of sn; returns 0 if there is none.
static int way_round(struct router *rt, const struct conn *cn,
		     struct sections *sn)
{
	static const signed char lay[WINDOWS][2] = {
		{ 0, 0 }, { 0, 1 }, { 0, -1 }, { -1, 0 }, { 1, 0 }
	};
	struct pcb_pt grid = { sn->pa[0], sn->pa[1] };
	struct path p = { NULL, 0 };
	int ca = 0;
	int goal = -1;

	for (int k = 0; goal < 0 && k < WINDOWS; k++) {
		double far = apart(sn->pa, sn->pb);
		double room = k < LAYS ? ROOM : ROOM * 2 * (k - LAYS + 1);
		double slack = NAN;
		struct pcb_pt mid;

		rt->cell = coarse_cell(far, room);
		slack = (((WIN / 2) - MARGIN) * rt->cell) - (far / 2);
		mid.x = ((sn->pa[0] + sn->pb[0]) / 2) + (lay[k][0] * slack);
		mid.y = ((sn->pa[1] + sn->pb[1]) / 2) + (lay[k][1] * slack);
		window(rt, cn, mid, grid);
		new_search(rt);
		ca = cell_at(rt, sn->pa);
		int cb = cell_at(rt, sn->pb);

		rt->ga[ca] = rt->gb[cb] = 1;
		rt->tb[0] = rt->tb[2] = cb % WIN;
		rt->tb[1] = rt->tb[3] = cb / WIN;
		goal = search_to(rt, &ca);
	}
	sn->joint = NULL;
	if (goal < 0) {
		sn->near[0] = cx(rt, ca % WIN);
		sn->near[1] = cy(rt, ca / WIN);
	} else {
		trace(rt, goal, &p);
		joints(rt, sn, p, cn->w);
		free(p.xy);
	}
	rt->cell = CELL;
	return goal >= 0;
}

// The joints of the straight way of the connection cn of sn: as few
// sections as keep each within the window, their joints points of the
// straight line from pa to pb on the grid, each slid across the line
// off copper if need be (midpoint); returns 0 if one finds no clear
// place.
static int straight_way(struct router *rt, const struct conn *cn,
			struct sections *sn)
{
	double dx = sn->pb[0] - sn->pa[0];
	double dy = sn->pb[1] - sn->pa[1];
	double len = hypot(dx, dy);
	const double u[2] = { len > 0 ? -dy / len : 0, len > 0 ? dx / len : 1 };

	sn->k = (int)ceil(apart(sn->pa, sn->pb) / (SPAN * CELL));
	sn->k = sn->k < 1 ? 1 : sn->k;
	sn->joint = pcb_alloc((size_t)(2 * sn->k) * sizeof *sn->joint);
	rt->ox = fmod(sn->pa[0], CELL);
	rt->oy = fmod(sn->pa[1], CELL);
	for (int i = 1; i < sn->k; i++) {
		const double p[2] = { sn->pa[0] + (dx * i / sn->k),
				      sn->pa[1] + (dy * i / sn->k) };

		if (!midpoint(rt, cn, p, u, sn->joint + (2 * i) - 2)) {
			memcpy(sn->near, p, sizeof p);
			return 0;
		}
	}
	return 1;
}

static int end_spot(struct router *rt, const struct conn *cn,
		    const struct pcb_end *e, struct pcb_spot *s, char *why);

// What stands nearest the point p in the way of the connection cn, for
// a fault: what a disk about p as wide as its track, grown a cell at a
// time, first is not clear of.
static const char *in_way(const struct router *rt, const struct conn *cn,
			  const double p[2])
{
	const char *who = NULL;

	for (int k = 0; k < WHO_STEPS; k++) {
		struct disk_on d = { p[0], p[1], (cn->w / 2) + (k * CELL),
				     cn->layer, cn->net };

		if (!free_at(rt, &d, &who)) {
			return who;
		}
	}
	return "nothing near";
}

// The part that who, what is in the way, names (its label, NAME
// (REF)), or "THING" if it names none.
static const char *way_part(const struct router *rt, const char *who)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const char *n = rt->b.part[q].name;
		size_t len = strlen(n);

		if (!strncmp(who, n, len) && !strncmp(who + len, " (", 2)) {
			return n;
		}
	}
	return "THING";
}

static int net_of_name(const struct router *rt, const char *name);

// Whether net n has copper this round laid, not kept.
static int laid_here(const struct router *rt, int n)
{
	for (size_t l = rt->nkept; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// The block statement whose round laid copper of net n kept here, or
// -1.
static long laid_by_block(const struct router *rt, int n)
{
	for (size_t l = rt->ours; n >= 0 && l < rt->nkept; l++) {
		if (rt->b.link[l].net == n && rt->owner[l - rt->ours] >= 0) {
			return rt->owner[l - rt->ours];
		}
	}
	return -1;
}

// Tells in stuck where the connection cn from pad a to pad b (to, the
// words between them) found no way: the point near, what is in the way
// there, and the answers, the plainest first: move what is in the way
// or its part; pass, to take the other side of it; last, if the board
// has another signal layer, the statement that moves the connection
// there, at the price of two vias.
static void tell_stuck(struct router *rt, const struct conn *cn,
		       const struct pcb_end *a, const struct pcb_end *b,
		       const char *to, const double near[2])
{
	const struct pcb_part *pa = &rt->b.part[a->part];
	const struct pcb_part *pb = &rt->b.part[b->part];
	const char *who = in_way(rt, cn, near);
	char what[STUCK_LEN / 4];
	char on[STUCK_LEN / 2] = "";
	size_t len = 0;
	int layers = 0;

	// who may be the label of a part, kept in a buffer of its own.
	(void)snprintf(what, sizeof what, "%s", who);
	if (net_of_name(rt, what) >= 0 && net_of_name(rt, what) != cn->net) {
		// A track of another net: hop crosses it.
		char pin_a[PAD_LABEL_LEN];

		if (rt->b.net[cn->net].nend == 2) {
			(void)snprintf(pin_a, sizeof pin_a, "%s",
				       rt->b.net[cn->net].name);
		} else {
			(void)snprintf(pin_a, sizeof pin_a, "%s.%s %s.%s",
				       pa->name, pa->fp->pad[a->pad].name,
				       pb->name, pb->fp->pad[b->pad].name);
		}
		len = (size_t)snprintf(on, sizeof on,
				       "; or hop %s under %s crosses its track "
				       "by a via each side of it",
				       pin_a, what);
		if (laid_here(rt, net_of_name(rt, what))) {
			// Laid before it in this round: the order walls it.
			len += (size_t)snprintf(
				on + len, sizeof on - len,
				"; %s, laid before %s in this round, walls "
				"it in: statements lay their tracks first, in "
				"source order, so a path of %s before any of "
				"%s lays it first",
				what, rt->b.net[cn->net].name,
				rt->b.net[cn->net].name, what);
		} else if (laid_by_block(rt, net_of_name(rt, what)) >= 0) {
			long g = laid_by_block(rt, net_of_name(rt, what));

			len += (size_t)snprintf(
				on + len, sizeof on - len,
				"; %s, laid by the round of block %s before "
				"this round, walls it in: a path of %s between "
				"pins of that block lays it in that round, in "
				"source order with its statements",
				what, rt->b.stmt[g].w[1],
				rt->b.net[cn->net].name);
		}
	}
	for (size_t l = 0; l < rt->b.nlayer && len + 1 < sizeof on; l++) {
		if (rt->b.layer[l].kind == LAYER_SIGNAL &&
		    (int)l != cn->layer) {
			len += (size_t)snprintf(on + len, sizeof on - len,
						"%s%s",
						layers++ ? "|" : "; last, on ",
						rt->b.layer[l].name);
		}
	}
	if (layers && len + 1 < sizeof on) {
		(void)snprintf(on + len, sizeof on - len,
			       " %s.%s %s.%s moves the connection to that "
			       "layer at the price of a via at each end: use "
			       "it for a crossing that cannot be undone on "
			       "this layer",
			       pa->name, pa->fp->pad[a->pad].name, pb->name,
			       pb->fp->pad[b->pad].name);
	}
	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "no way from %s %s %s on %s, stuck at %.3f %.3f; in "
		       "the way: %s; "
		       "move it or its part to open the way, or pass %s WAY "
		       "of %s takes the other side of it%s",
		       pad_label(rt, a), to, pad_label(rt, b),
		       rt->b.layer[cn->layer].name, near[0], near[1], what,
		       rt->b.net[cn->net].name, way_part(rt, what), on);
}

// Routes the connection cn of sn from sn->pa to sn->pb in sections,
// each within the window, on a grid laid through pa: one too long for
// one window along the way round (way_round), whose joints lie on a
// way that is there; if that finds none (it wants more room than the
// sections), or of a short one, along the straight line between its
// ends (straight_way).  Returns 0 if there is no way, and notes how
// coarse the cells of its way round.
static int run_sections(struct router *rt, const struct conn *cn,
			struct sections *sn)
{
	double far = apart(sn->pa, sn->pb);

	for (int line = 0; line < 2; line++) {
		int ok = line ? straight_way(rt, cn, sn) :
				far > SPAN * CELL && way_round(rt, cn, sn);

		sn->all.n = 0;
		for (int i = 0; ok && i < sn->k; i++) {
			ok = add_section(rt, cn, sn, i);
		}
		free(sn->joint);
		sn->joint = NULL;
		if (ok) {
			return 1;
		}
	}
	rt->stuck_cell = far > SPAN * CELL ? coarse_cell(far, ROOM) : 0;
	return 0;
}

// Turns the corners of p round.
static void turn_round(struct path *p)
{
	for (size_t i = 0; i < p->n / 2; i++) {
		for (size_t k = 0; k < 2; k++) {
			double t = p->xy[(2 * i) + k];

			p->xy[(2 * i) + k] = p->xy[(2 * (p->n - 1 - i)) + k];
			p->xy[(2 * (p->n - 1 - i)) + k] = t;
		}
	}
}

// Routes sn, of the connection cn, as run_sections; of two pads (both),
// from the narrower, so the grid is laid through the center of the pad
// with the least room to enter square, and with no way so, from the
// other; the corners go from pa to pb all the same.
static int pad_sections(struct router *rt, const struct conn *cn,
			struct sections *sn, int both)
{
	struct sections rv = *sn;
	int back = both && sn->s0 && sn->s1 &&
		   fmin(sn->s1->w, sn->s1->h) < fmin(sn->s0->w, sn->s0->h);

	memcpy(rv.pa, sn->pb, sizeof rv.pa);
	memcpy(rv.pb, sn->pa, sizeof rv.pb);
	rv.s0 = sn->s1;
	rv.s1 = sn->s0;
	for (int k = 0; k < (both ? 2 : 1); k++, back = !back) {
		struct sections *u = back ? &rv : sn;

		u->all.xy = NULL;
		u->all.n = 0;
		if (run_sections(rt, cn, u)) {
			if (back) {
				turn_round(&rv.all);
				sn->all = rv.all;
				sn->k = rv.k;
			}
			return 1;
		}
		memcpy(sn->near, u->near, sizeof sn->near);
		free(u->all.xy);
		u->all.xy = NULL;
	}
	sn->all.xy = NULL;
	return 0;
}

// Takes back the connections from first on, the vias that the ends of a
// connection that found no way made: they join nothing.
static int unmade(struct router *rt, size_t first)
{
	for (size_t l = first; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net >= 0) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	return 0;
}

// Of pads a and c, the one that is the pin a decoupling capacitor at
// the other decouples (pcb_decap): 1 c, 2 a; 0 if neither.
static int decap_pin(const struct router *rt, const struct pcb_end *a,
		     const struct pcb_end *c)
{
	for (int k = 0; k < 2; k++) {
		const struct pcb_end *p = k ? c : a;
		const struct pcb_end *o = k ? a : c;
		struct pcb_decap dc;

		if (pcb_decap_any(&rt->b, p->part, &dc) && dc.pad == p->pad &&
		    dc.pin.part == o->part && dc.pin.pad == o->pad) {
			return k ? 2 : 1;
		}
	}
	return 0;
}

// The most copper a decoupling capacitor's pad a may have to its pin c,
// or c to a: L of a statement decap naming the two, else rule decap
// (pcb(5)).
static double decap_room(const struct router *rt, const struct pcb_end *a,
			 const struct pcb_end *c)
{
	for (size_t i = 0; i < rt->b.nown; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end e[2];
		char *end = NULL;
		double l = 0;

		if (st->n != 4 || strcmp(st->w[0], "decap") != 0 ||
		    !pcb_pin(&rt->b, st->w[1], &e[0]) ||
		    !pcb_pin(&rt->b, st->w[2], &e[1])) {
			continue;
		}
		l = strtod(st->w[3], &end);
		for (int k = 0; *end == '\0' && l > 0 && k < 2; k++) {
			const struct pcb_end *x = k ? c : a;
			const struct pcb_end *y = k ? a : c;

			if (e[0].part == x->part && e[0].pad == x->pad &&
			    e[1].part == y->part && e[1].pad == y->pad) {
				return l;
			}
		}
	}
	return rt->b.decap;
}

// The join from point p of pad s to point q, w wide, square out of s
// along its axis ax (1 x, 2 y) for its stub and on (pcb_stub), then one
// run at 45 degrees to q, into xy; returns 0 if there is none such.
static int bend_path(const struct pcb_spot *s, const double p[2],
		     const double q[2], double w, int ax, double xy[6])
{
	double dx = q[0] - p[0];
	double dy = q[1] - p[1];
	double ux = ax == 1 ? (dx < 0 ? -1 : 1) : 0;
	double uy = ax == 2 ? (dy < 0 ? -1 : 1) : 0;
	double run = ((dx * ux) + (dy * uy)) - fabs(ax == 1 ? dy : dx);

	if (fabs(ax == 1 ? dy : dx) < PCB_SQUARE ||
	    run < pcb_stub(s, p, ux, uy, w) - PCB_SQUARE) {
		return 0;
	}
	xy[0] = p[0];
	xy[1] = p[1];
	xy[2] = p[0] + (run * ux);
	xy[3] = p[1] + (run * uy);
	xy[4] = q[0];
	xy[5] = q[1];
	return 1;
}

// Where no square join of a decoupling capacitor to its pin fits (the
// capacitor at a pin of a fine pitch, in front of others): the join of
// pads a and b of cn, spots sp, at the points of sn: of centers in line
// along x or y, one straight run; else square out of the pin, or else
// of the capacitor's pad, and one run at 45 degrees into the other
// (pcb_decap_bend), as the first of those that is legal;
// returns its connection, or -1.
static int decap_bend(struct router *rt, const struct conn *cn,
		      const struct pcb_end *a, const struct pcb_end *b,
		      const struct pcb_spot sp[2], const struct sections *sn,
		      const char *ka, const char *kb)
{
	int pin = decap_pin(rt, a, b);

	// The two centers in line along x or y: one straight run.
	if (pin && (fabs(sp[0].x - sp[1].x) < PCB_SLACK ||
		    fabs(sp[0].y - sp[1].y) < PCB_SLACK)) {
		struct path all = { NULL, 2 };
		int l = -1;

		all.xy = pcb_alloc(4 * sizeof *all.xy);
		all.xy[0] = sp[0].x;
		all.xy[1] = sp[0].y;
		all.xy[2] = sp[1].x;
		all.xy[3] = sp[1].y;
		l = add_link_track(rt, cn, ka, kb, all);
		if (l >= 0) {
			return l;
		}
	}
	for (int k = 0; pin && k < 2; k++) {
		// From the pin first.
		int from = (pin == 1) == !k ? 1 : 0;
		const double *p = from ? sn->pb : sn->pa;
		const double *q = from ? sn->pa : sn->pb;
		int axes = pcb_exit_axes(&sp[from], cn->w, p);

		for (int ax = 1; ax <= 2; ax++) {
			double xy[6];
			struct path all = { NULL, 3 };

			if (!(axes & ax) ||
			    !bend_path(&sp[from], p, q, cn->w, ax, xy)) {
				continue;
			}
			all.xy = pcb_alloc(sizeof xy);
			for (size_t i = 0; i < 3; i++) {
				size_t j = from ? 2 - i : i;

				all.xy[2 * i] = xy[2 * j];
				all.xy[(2 * i) + 1] = xy[(2 * j) + 1];
			}
			int l = add_link_track(rt, cn, ka, kb, all);

			if (l >= 0) {
				return l;
			}
		}
	}
	return -1;
}

// Of pads sp of cn that face each other across a gap (pcb_bridge): the
// one straight run between their centers, if it is legal, the fault
// of none in stuck as it was; returns its connection, or -1.
static int bridge(struct router *rt, const struct conn *cn,
		  const struct pcb_spot sp[2], const char *ka, const char *kb)
{
	double xy[4] = { sp[0].x, sp[0].y, sp[1].x, sp[1].y };
	struct pcb_track t = { cn->net, cn->layer, -1, cn->w, xy, 2 };
	struct path all = { NULL, 2 };
	char *was = NULL;
	int l = -1;

	if (!pcb_bridge(&rt->b, &t)) {
		return -1;
	}
	was = pcb_alloc(sizeof rt->stuck);
	memcpy(was, rt->stuck, sizeof rt->stuck);
	all.xy = pcb_alloc(sizeof xy);
	memcpy(all.xy, xy, sizeof xy);
	l = add_link_track(rt, cn, ka, kb, all);
	if (l < 0) {
		memcpy(rt->stuck, was, sizeof rt->stuck);
	}
	free(was);
	return l;
}

static double path_len(const struct path *p);

// Joins pad a to pad b by the connection cn, on its layer: from the
// center of a to the center of b (of a long pad, from any point of the
// line between its ends, the nearest the other pad first; of a pad not
// on the layer, from its via, end_spot), in sections (run_sections),
// each within the window; or, with at, from the point at on copper of
// the net, left any way, to a, on a grid laid through at, the
// connection named by a and b all the same.  Pads facing each other
// across a gap are joined straight, where that is legal (bridge).  A
// decoupling capacitor and its pin with no square way joined, or none
// within the copper decap_room allows, are joined as decap_bend says.
// Returns 0 if there is no way, and stuck says where.
static int connect_once(struct router *rt, const struct conn *cn,
			const struct pcb_end *a, const struct pcb_end *b,
			const double *at)
{
	struct pcb_spot sp[2];
	struct sections sn;
	char *ka = NULL;
	char *kb = NULL;
	char why[STUCK_LEN / 2] = "";
	size_t first = rt->b.nlink;
	int l = 0;

	memset(&sn, 0, sizeof sn);
	if (!end_spot(rt, cn, a, &sp[0], why) ||
	    !end_spot(rt, cn, b, &sp[1], why)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "no way from %s to %s on %s: %s",
			       pad_label(rt, a), pad_label(rt, b),
			       rt->b.layer[cn->layer].name, why);
		rt->stuck_cell = 0;
		return unmade(rt, first);
	}
	connect_ends(rt, cn, sp, at, &sn);
	ka = pcb_pad_key(&rt->b, a->part, a->pad);
	kb = pcb_pad_key(&rt->b, b->part, b->pad);
	l = at ? -1 : bridge(rt, cn, sp, ka, kb);
	if (l >= 0) {
		if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, a bridge\n",
				      rt->b.net[cn->net].name, pad_label(rt, a),
				      pad_label(rt, b), cn->w);
		}
		free(ka);
		free(kb);
		return 1;
	}
	if (!pad_sections(rt, cn, &sn, !at)) {
		tell_stuck(rt, cn, a, b, "to", sn.near);
		free(sn.all.xy);
	} else if (!at && decap_pin(rt, a, b) &&
		   path_len(&sn.all) > decap_room(rt, a, b) + PCB_SLACK) {
		// A way round, longer than the decoupling join may be: the
		// straight run or the stub and the run at 45 degrees, if one
		// fits, else it.
		l = decap_bend(rt, cn, a, b, sp, &sn, ka, kb);
		if (l < 0) {
			l = add_link_track(rt, cn, ka, kb, sn.all);
		} else {
			free(sn.all.xy);
			if (rt->all->verbose) {
				(void)fprintf(stderr,
					      "%s: %s to %s, %.3f wide, laid "
					      "straight or as a stub and one "
					      "run at 45 degrees\n",
					      rt->b.net[cn->net].name,
					      pad_label(rt, a),
					      pad_label(rt, b), cn->w);
			}
			free(ka);
			free(kb);
			return 1;
		}
	} else {
		l = add_link_track(rt, cn, ka, kb, sn.all);
	}
	if (l < 0 && !at && decap_pin(rt, a, b)) {
		char *was = pcb_alloc(sizeof rt->stuck);

		memcpy(was, rt->stuck, sizeof rt->stuck);
		l = decap_bend(rt, cn, a, b, sp, &sn, ka, kb);
		if (l < 0) {
			memcpy(rt->stuck, was, sizeof rt->stuck);
		} else if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, laid straight "
				      "or as a stub and one run at 45 "
				      "degrees\n",
				      rt->b.net[cn->net].name, pad_label(rt, a),
				      pad_label(rt, b), cn->w);
		}
		free(was);
		free(ka);
		free(kb);
		return l < 0 ? unmade(rt, first) : 1;
	}
	free(ka);
	free(kb);
	if (l < 0) {
		return unmade(rt, first);
	}
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: %s to %s%s, %.3f wide, %d sections\n",
			      rt->b.net[cn->net].name, pad_label(rt, a),
			      at ? "the middle of " : "", pad_label(rt, b),
			      cn->w, sn.k);
	}
	return 1;
}

// The widths a connection of width w of net n narrows to, one by one,
// where it finds no way at w (width NET W min M): of a net with a
// least width, as wide as the net, NECK_TRIES steps down to the least
// width; else none (0).
static int neck_widths(const struct router *rt, const struct conn *cn,
		       double w[NECK_TRIES])
{
	const struct pcb_net *n = &rt->b.net[cn->net];
	double step = NAN;

	if (n->minwidth <= 0 || fabs(cn->w - n->width) > SAME ||
	    cn->w <= n->minwidth + SAME) {
		return 0;
	}
	step = (cn->w - n->minwidth) / NECK_TRIES;
	for (int i = 0; i < NECK_TRIES; i++) {
		w[i] = cn->w - (step * (i + 1));
	}
	w[NECK_TRIES - 1] = n->minwidth;
	return NECK_TRIES;
}

// The tracks of connection l as they were laid narrowed (widen_runs),
// and of each run whether it is laid at the connection's width.
struct necked {
	struct pcb_track *t;
	size_t nt;
	char **wide;
};

// Lays the copper of connection l anew from nk: each track split into
// tracks where its width steps, a run marked wide w wide, the rest as
// narrowed; the pieces join end to end.
static void lay_necked(struct router *rt, long l, const struct necked *nk,
		       double w)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	for (size_t i = 0; i < nk->nt; i++) {
		const struct pcb_track *o = &nk->t[i];

		for (size_t a = 0; a + 1 < o->n;) {
			size_t c = a + 1;
			struct pcb_track t = *o;

			while (c + 1 < o->n &&
			       nk->wide[i][c] == nk->wide[i][a]) {
				c++;
			}
			t.n = c - a + 1;
			t.w = nk->wide[i][a] ? w : o->w;
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			memcpy(t.xy, o->xy + (2 * a), 2 * t.n * sizeof *t.xy);
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = t;
			a = c;
		}
	}
	pcb_index_stale(&rt->b);
}

// Of connection l of a net with a least width, laid narrowed: each run,
// in order, laid at the connection's width w again where the copper of
// the connection then keeps every rule (pcb_link_legal), each track
// square, and starves no pad of spokes (starves); the rest stays
// narrowed.  Returns the runs left narrowed,
// adds its runs to all, and puts where the first narrowed starts in at.
static size_t widen_runs(struct router *rt, long l, double w, size_t *all,
			 double at[2])
{
	struct necked nk = { NULL, 0, NULL };
	struct guard g;
	size_t narrow = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];

		if (t.link != l) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		nk.t = pcb_grow(nk.t, nk.nt, sizeof *nk.t);
		nk.wide = pcb_grow(nk.wide, nk.nt, sizeof *nk.wide);
		nk.wide[nk.nt] = pcb_alloc(t.n);
		memset(nk.wide[nk.nt], 0, t.n);
		nk.t[nk.nt++] = t;
	}
	for (size_t i = 0; i < nk.nt; i++) {
		for (size_t r = 0; r + 1 < nk.t[i].n; r++) {
			nk.wide[i][r] = 1;
			lay_necked(rt, l, &nk, w);
			if (!pcb_link_legal(&rt->b, l, !alone(rt), NULL) ||
			    starves(rt, l, &g)) {
				nk.wide[i][r] = 0;
			}
		}
	}
	lay_necked(rt, l, &nk, w);
	for (size_t i = 0; i < nk.nt; i++) {
		for (size_t r = 0; r + 1 < nk.t[i].n; r++) {
			if (!nk.wide[i][r] && !narrow++) {
				at[0] = nk.t[i].xy[2 * r];
				at[1] = nk.t[i].xy[(2 * r) + 1];
			}
			++*all;
		}
		free(nk.t[i].xy);
		free(nk.wide[i]);
	}
	free(nk.t);
	free(nk.wide);
	return narrow;
}

// Keeps the connection of cn's net just laid w wide, under its width,
// its links from first on, for widen_necks, with where it found no way
// at its width (was, the fault).
static void tell_neck(struct router *rt, const struct conn *cn, double w,
		      size_t first, const char *was)
{
	rt->neck = pcb_grow(rt->neck, rt->nneck, sizeof *rt->neck);
	rt->neck[rt->nneck++] = (struct neck){ first,	rt->b.nlink,
					       cn->net, w,
					       cn->w,	pcb_strdup(was) };
}

// Of each connection laid narrowed (tell_neck), the copper as it
// stands, tidied: the runs where its width fits laid so again
// (widen_runs), and, of one left narrowed anywhere, a note of the runs
// so, where the first starts, and where it found no way at its width.
static void widen_necks(struct router *rt)
{
	for (size_t k = 0; k < rt->nneck; k++) {
		const struct neck *nk = &rt->neck[k];
		size_t narrow = 0;
		size_t all = 0;
		double at[2] = { NAN, NAN };

		for (size_t l = nk->first; l < nk->last; l++) {
			size_t n = 0;
			double a[2] = { NAN, NAN };

			if (rt->b.link[l].net != nk->net) {
				continue;
			}
			n = widen_runs(rt, (long)l, nk->full, &all, a);
			if (n && !narrow) {
				at[0] = a[0];
				at[1] = a[1];
			}
			narrow += n;
		}
		if (narrow) {
			(void)fprintf(stderr,
				      "%s: note: net %s: a connection laid "
				      "%.3f mm wide, narrowed from %.3f (min "
				      "%.3f) along %zu of its %zu runs, from "
				      "%.3f %.3f: at %.3f, %s\n",
				      rt->b.file, rt->b.net[nk->net].name,
				      nk->w, nk->full,
				      rt->b.net[nk->net].minwidth, narrow, all,
				      at[0], at[1], nk->full, nk->was);
		}
		free(nk->was);
	}
	free(rt->neck);
	rt->neck = NULL;
	rt->nneck = 0;
}

// The most times a connection is searched again round the pads its ways
// starved (connect_guarded).
#define GUARD_TRIES 8

// Joins pad a to pad b as connect_once, searched again while a way
// found starves a pad newly guarded (starves), GUARD_TRIES times at
// most.
static int connect_guarded(struct router *rt, const struct conn *cn,
			   const struct pcb_end *a, const struct pcb_end *b,
			   const double *at)
{
	int ok = 0;

	for (int i = 0; !ok && i < GUARD_TRIES; i++) {
		rt->guarded = 0;
		ok = connect_once(rt, cn, a, b, at);
		if (!rt->guarded) {
			break;
		}
	}
	rt->guarded = 0;
	return ok;
}

// Joins pad a to pad b, as connect_once, at the widest of the
// connection's width and its narrowings (neck_widths) that finds a way,
// noting the narrowing; none once the round is past its budget; the
// steps it takes are noted (note_slow).
static int connect(struct router *rt, const struct conn *cn,
		   const struct pcb_end *a, const struct pcb_end *b,
		   const double *at)
{
	unsigned long t = rt->steps;
	int ok = 0;
	char la[PAD_LABEL_LEN];
	double nw[NECK_TRIES];
	int nn = 0;

	rt->last[0] = *a;
	rt->last[1] = *b;
	if (spent(rt)) {
		return 0;
	}
	ok = connect_guarded(rt, cn, a, b, at);
	nn = ok ? 0 : neck_widths(rt, cn, nw);
	if (nn) {
		char *was = pcb_strdup(rt->stuck);

		for (int i = 0; !ok && i < nn && !spent(rt); i++) {
			struct conn c = *cn;
			size_t first = rt->b.nlink;

			c.w = nw[i];
			ok = connect_guarded(rt, &c, a, b, at);
			if (ok) {
				tell_neck(rt, cn, nw[i], first, was);
			}
		}
		if (!ok) {
			memcpy(rt->stuck, was, strlen(was) + 1);
		}
		free(was);
	}
	rt->made += (size_t)ok;
	rt->tried++;
	rt->tried_n += rt->steps - t;
	(void)snprintf(la, sizeof la, "%s", pad_label(rt, a));
	note_slow(rt, cn->net, la, pad_label(rt, b), rt->steps - t);
	return ok;
}

// The point of each aim of am toward to, for a track of width w (of a
// pad, pad_point; of a segment, its nearest point; of a via, its
// center), and the nearest of them, of those not in a pad of am (where
// mark_aims marks no end of a track or via).
static void aim_points(const struct router *rt, struct aims *am,
		       const double to[2], double w)
{
	double best = FAR;

	for (size_t k = 0; k < am->n; k++) {
		struct aim *a = &am->a[k];
		double d = NAN;

		if (a->kind == AIM_PAD) {
			pad_point(rt, &a->s, to, w, a->p);
		} else if (a->kind == AIM_SEG) {
			seg_point(a->g, to, a->p);
		} else {
			a->p[0] = a->g.a.x;
			a->p[1] = a->g.a.y;
		}
		d = hypot(a->p[0] - to[0], a->p[1] - to[1]);
		// A point of a track in a pad is no end: the pad's point is.
		if (d < best - TOUCH &&
		    (a->kind == AIM_PAD || !in_pad_of(am, a->p[0], a->p[1]))) {
			best = d;
			am->near = k;
		}
	}
}

// Whether q is the point a track joins pad s at: its center, or of a
// long pad a point of the line between its ends.
static int at_pad_point(const struct pcb_spot *s, const double q[2])
{
	double e[2][2];
	struct pcb_pt p = { q[0], q[1] };
	struct pcb_seg line;

	if (pcb_pad_ends(s, e) < 2) {
		return hypot(q[0] - e[0][0], q[1] - e[0][1]) < SAME;
	}
	line.a = (struct pcb_pt){ e[0][0], e[0][1] };
	line.b = (struct pcb_pt){ e[1][0], e[1][1] };
	return pcb_seg_dist(p, line) < SAME;
}

// The aim the track of corners all ends on: the aim the search ended
// on, or, a track's end there, the pad of am whose point it is.
static const struct aim *aim_hit(const struct router *rt, const struct aims *am,
				 struct path all)
{
	const double *q = &all.xy[(2 * all.n) - 2];

	for (size_t k = 0; am->a[rt->hit].kind != AIM_PAD && k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD && at_pad_point(&am->a[k].s, q)) {
			return &am->a[k];
		}
	}
	return &am->a[rt->hit];
}

// Adds the track of corners all of the connection cn from pad a to the
// aim it ends on, and the connection: to the aim's pad, or, a tee, to
// the end of all on the copper of the connection of the aim, named by
// its first pad.  Returns 0 if its copper is not legal (add_link_track).
static int add_tee(struct router *rt, const struct conn *cn,
		   const struct pcb_end *a, const struct aims *am,
		   struct path all)
{
	const struct aim *h = aim_hit(rt, am, all);
	char *ka = pcb_pad_key(&rt->b, a->part, a->pad);
	char *kb = h->kind == AIM_PAD ?
			   pcb_pad_key(&rt->b, h->e.part, h->e.pad) :
			   pcb_strdup(rt->b.link[h->link].a);
	int l = add_link_track(rt, cn, ka, kb, all);

	if (l >= 0 && h->kind != AIM_PAD) {
		rt->b.link[l].tee = 1;
		rt->b.link[l].at.x = all.xy[(2 * all.n) - 2];
		rt->b.link[l].at.y = all.xy[(2 * all.n) - 1];
	}
	free(ka);
	free(kb);
	return l >= 0;
}

// Joins pad a to the copper of am by the connection cn: from the
// center of a (of a long pad, any point of its line) to whichever of
// its pads, or point of its tracks or vias, makes the cheapest path, in
// sections along the straight line to the nearest, each within the
// window, the last ending on any of them in its window.  Returns 0 if
// there is no way, and stuck says where.
static int connect_to_once(struct router *rt, const struct conn *cn,
			   const struct pcb_end *a, struct aims *am)
{
	struct pcb_spot s0;
	struct sections sn;
	double c0[2] = { 0, 0 };
	char why[STUCK_LEN / 2] = "";
	size_t first = rt->b.nlink;

	memset(&sn, 0, sizeof sn);
	if (!end_spot(rt, cn, a, &s0, why)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "no way from %s to the copper of %s on %s: %s",
			       pad_label(rt, a), pad_label(rt, am->to),
			       rt->b.layer[cn->layer].name, why);
		rt->stuck_cell = 0;
		return unmade(rt, first);
	}
	c0[0] = s0.x;
	c0[1] = s0.y;
	aim_points(rt, am, c0, cn->w);
	pad_point(rt, &s0, am->a[am->near].p, cn->w, sn.pa);
	aim_points(rt, am, sn.pa, cn->w);
	memcpy(sn.pb, am->a[am->near].p, sizeof sn.pb);
	sn.s0 = &s0;
	sn.aims = am;
	if (!run_sections(rt, cn, &sn)) {
		tell_stuck(rt, cn, a, am->to, "to the copper of", sn.near);
		free(sn.all.xy);
		return unmade(rt, first);
	}
	if (!add_tee(rt, cn, a, am, sn.all)) {
		return unmade(rt, first);
	}
	if (rt->all->verbose) {
		const struct pcb_link *l = &rt->b.link[rt->b.nlink - 1];

		(void)fprintf(stderr, "%s: %s to %s%s", rt->b.net[cn->net].name,
			      pad_label(rt, a), l->tee ? "the copper of " : "",
			      l->b);
		if (l->tee) {
			(void)fprintf(stderr, " at %.3f %.3f", l->at.x,
				      l->at.y);
		}
		(void)fprintf(stderr, ", %.3f wide, %d sections\n", cn->w,
			      sn.k);
	}
	return 1;
}

// Joins pad a to the copper of am as connect_to_once, searched again
// while a way found starves a pad newly guarded, as connect_guarded.
static int connect_to_guarded(struct router *rt, const struct conn *cn,
			      const struct pcb_end *a, struct aims *am)
{
	int ok = 0;

	for (int i = 0; !ok && i < GUARD_TRIES; i++) {
		rt->guarded = 0;
		ok = connect_to_once(rt, cn, a, am);
		if (!rt->guarded) {
			break;
		}
	}
	rt->guarded = 0;
	return ok;
}

// Joins pad a to the copper of am, as connect_to_once, but not once the
// round is past its budget; the steps it takes are noted (note_slow).
static int connect_to(struct router *rt, const struct conn *cn,
		      const struct pcb_end *a, struct aims *am)
{
	unsigned long t = rt->steps;
	int ok = 0;
	char la[PAD_LABEL_LEN];
	char to[PAD_LABEL_LEN + 20];
	double nw[NECK_TRIES];
	int nn = 0;

	rt->last[0] = *a;
	rt->last[1] = am->to ? *am->to : *a;
	if (spent(rt)) {
		return 0;
	}
	ok = connect_to_guarded(rt, cn, a, am);
	nn = ok ? 0 : neck_widths(rt, cn, nw);
	if (nn) {
		char *was = pcb_strdup(rt->stuck);

		for (int i = 0; !ok && i < nn && !spent(rt); i++) {
			struct conn c = *cn;
			size_t first = rt->b.nlink;

			c.w = nw[i];
			ok = connect_to_guarded(rt, &c, a, am);
			if (ok) {
				tell_neck(rt, cn, nw[i], first, was);
			}
		}
		if (!ok) {
			memcpy(rt->stuck, was, strlen(was) + 1);
		}
		free(was);
	}
	rt->made += (size_t)ok;
	rt->tried++;
	rt->tried_n += rt->steps - t;
	(void)snprintf(la, sizeof la, "%s", pad_label(rt, a));
	(void)snprintf(to, sizeof to, "the copper of %s",
		       pad_label(rt, am->to));
	note_slow(rt, cn->net, la, to, rt->steps - t);
	return ok;
}

// The ends of net n to route: its pads placed, of every layer.
static size_t top_ends(struct router *rt, int n, struct pcb_end **ends)
{
	size_t m = 0;

	*ends = pcb_alloc((rt->b.net[n].nend + 1) * sizeof **ends);
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];

		if (!rt->b.part[e->part].placed) {
			continue;
		}
		(*ends)[m++] = *e;
	}
	return m;
}

// The ends of a net routed: its net, its m pads, and the group of each.
struct net_ends {
	int net;
	struct pcb_end *e;
	size_t m;
	size_t *g;
	int lost; // Its connections that found no way.
	char **held; // Where the next fault is kept, not told, or NULL.
	// Whether its pads an area joins (zone_joins) are of one group:
	// for the free connections.
	int zoned;
};

// Keeps pads a and b of a connection told lost or with no way.
static void failed_at(struct router *rt, struct pcb_end a, struct pcb_end b)
{
	rt->failed_at =
		pcb_grow(rt->failed_at, rt->nfailed_at, sizeof *rt->failed_at);
	rt->failed_at[rt->nfailed_at++] = a;
	rt->failed_at =
		pcb_grow(rt->failed_at, rt->nfailed_at, sizeof *rt->failed_at);
	rt->failed_at[rt->nfailed_at++] = b;
}

// Tells the fault of a connection of the net of ne that found no way
// (ok 0): its pads, where it got stuck (stuck) and, routed in sections,
// the cells its way was looked for in; counts it.  A fault held is kept
// for its pad, neither told nor counted yet, but on trial.  Returns ok.
static int told_way(struct router *rt, struct net_ends *ne, int ok)
{
	char cells[STUCK_LEN] = "";

	if (ok) {
		return 1;
	}
	if (rt->trial || rt->over) {
		ne->lost++;
		return 0;
	}
	failed_at(rt, rt->last[0], rt->last[1]);
	if (rt->stuck_cell > 0) {
		(void)snprintf(cells, sizeof cells,
			       "; its way was looked for in cells of %.2f mm, "
			       "and a gap with less room to spare is found "
			       "only by chance",
			       rt->stuck_cell);
	}
	if (ne->held) {
		size_t len = strlen(rt->stuck) + strlen(cells) + 1;

		free(*ne->held);
		*ne->held = pcb_alloc(len);
		(void)snprintf(*ne->held, len, "%s%s", rt->stuck, cells);
		return 0;
	}
	ne->lost++;
	pcb_error(&rt->b, 0, "net %s: %s%s", rt->b.net[ne->net].name, rt->stuck,
		  cells);
	return 0;
}

// Whether pads a and c are two of one pin of one part (a tab and a lead
// of one number).
static int one_pin(const struct router *rt, struct pcb_end a, struct pcb_end c)
{
	const struct fp *f = rt->b.part[a.part].fp;

	return a.part == c.part && a.pad != c.pad &&
	       !strcmp(f->pad[a.pad].name, f->pad[c.pad].name);
}

// Merges the groups of ends x and y of ne, joined by a connection.
static int merge(struct net_ends *ne, size_t x, size_t y)
{
	size_t *g = ne->g;
	size_t lo = g[x] < g[y] ? g[x] : g[y];
	size_t hi = g[x] < g[y] ? g[y] : g[x];

	if (g[x] == g[y]) {
		return 0;
	}
	for (size_t j = 0; j < ne->m; j++) {
		g[j] = g[j] == hi ? lo : g[j];
	}
	return 1;
}

// The end of the group of end k in zg (zone_joins).
static size_t zone_find(size_t *zg, size_t k)
{
	while (zg[k] != k) {
		zg[k] = zg[zg[k]];
		k = zg[k];
	}
	return k;
}

// Joins the groups of ends x and y in zg.
static void zone_join(size_t *zg, size_t x, size_t y)
{
	x = zone_find(zg, x);
	y = zone_find(zg, y);
	if (x != y) {
		zg[x > y ? x : y] = x < y ? x : y;
	}
}

// The index of pad e among the ends of net n, or its count.
static size_t net_end(const struct router *rt, int n, struct pcb_end e)
{
	const struct pcb_net *nt = &rt->b.net[n];

	for (size_t j = 0; j < nt->nend; j++) {
		if (nt->end[j].part == e.part && nt->end[j].pad == e.pad) {
			return j;
		}
	}
	return nt->nend;
}

// Merges, with ne zoned, the groups of the ends of ne an area of their
// net joins (zone_joins).
static void zone_groups(const struct router *rt, struct net_ends *ne)
{
	size_t *zg = ne->zoned && rt->zg ? rt->zg[ne->net] : NULL;
	size_t nend = rt->b.net[ne->net].nend;
	size_t *mark = NULL;

	if (!zg) {
		return;
	}
	mark = pcb_alloc((ne->m + 1) * sizeof *mark);
	for (size_t j = 0; j < ne->m; j++) {
		size_t k = net_end(rt, ne->net, ne->e[j]);

		mark[j] = k < nend ? zone_find(zg, k) : nend + j;
	}
	for (size_t j = 0; j < ne->m; j++) {
		for (size_t i = 0; i < j; i++) {
			if (mark[i] == mark[j]) {
				(void)merge(ne, i, j);
			}
		}
	}
	free(mark);
}

// The group of each end of ne, joined by the connections there are, and
// with ne zoned by the areas (zone_groups): the end of the least index
// of its group.
static void groups(const struct router *rt, struct net_ends *ne)
{
	size_t m = ne->m;
	char **keys = (char **)pcb_alloc((m + 1) * sizeof *keys);

	for (size_t j = 0; j < m; j++) {
		ne->g[j] = j;
		keys[j] = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	}
	// The pads of one pin join inside the part (pcbfp(5)).
	for (size_t j = 0; j < m; j++) {
		for (size_t i = 0; i < j; i++) {
			if (one_pin(rt, ne->e[i], ne->e[j])) {
				(void)merge(ne, i, j);
			}
		}
	}
	for (int changed = 1; changed;) {
		changed = 0;
		for (size_t l = 0; l < rt->b.nlink; l++) {
			size_t x = m;
			size_t y = m;

			if (rt->b.link[l].net != ne->net) {
				continue;
			}
			for (size_t j = 0; j < m; j++) {
				x = !strcmp(keys[j], rt->b.link[l].a) ? j : x;
				y = !strcmp(keys[j], rt->b.link[l].b) ? j : y;
			}
			if (x < m && y < m && merge(ne, x, y)) {
				changed = 1;
			}
		}
	}
	zone_groups(rt, ne);
	for (size_t j = 0; j < m; j++) {
		free(keys[j]);
	}
	free((void *)keys);
}

// The end of a pin among the ends of ne, or m.
static size_t end_of(const struct router *rt, const char *pin,
		     const struct net_ends *ne)
{
	struct pcb_end at = { 0, 0 };

	for (size_t j = 0; pcb_pin(&rt->b, pin, &at) && j < ne->m; j++) {
		if (ne->e[j].part == at.part && ne->e[j].pad == at.pad) {
			return j;
		}
	}
	return ne->m;
}

static int connect_pin(struct router *rt, const struct conn *cn,
		       const struct pcb_end *a, const struct pcb_end *b);

// Joins ends i and j of ne, if not joined yet.
static int join(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	if (i >= ne->m || j >= ne->m || ne->g[i] == ne->g[j]) {
		return 1;
	}
	ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
	kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	cn.w = pcb_pads_width(&rt->b, ne->net, ne->e[i], ka, kb);
	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	free(ka);
	free(kb);
	ok = told_way(rt, ne, connect_pin(rt, &cn, &ne->e[i], &ne->e[j]));
	if (ok) {
		groups(rt, ne);
	}
	return ok;
}

// Whether end j of ne is alone in its group: no copper joins it yet.
static int lone(const struct net_ends *ne, size_t j)
{
	size_t count = 0;

	for (size_t k = 0; k < ne->m; k++) {
		count += ne->g[k] == ne->g[j];
	}
	return count == 1;
}

// An aim of a kind, of connection l, all else 0.
static struct aim new_aim(int kind, long l)
{
	struct aim a;

	memset(&a, 0, sizeof a);
	a.kind = kind;
	a.link = l;
	return a;
}

// Adds an aim to am.
static void add_aim(struct aims *am, struct aim a)
{
	am->a = pcb_grow(am->a, am->n, sizeof *am->a);
	am->a[am->n++] = a;
}

// Adds to am the segments of the tracks on layer ly and the vias of
// connection l.
static void link_aims(const struct router *rt, long l, struct aims *am, int ly)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t j = 1; t->link == l && t->layer == ly && j < t->n;
		     j++) {
			struct aim a = new_aim(AIM_SEG, l);

			a.g.a.x = t->xy[(2 * j) - 2];
			a.g.a.y = t->xy[(2 * j) - 1];
			a.g.b.x = t->xy[2 * j];
			a.g.b.y = t->xy[(2 * j) + 1];
			add_aim(am, a);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		struct aim a = new_aim(AIM_VIA, l);

		if (v->link == l) {
			a.g.a.x = a.g.b.x = v->x;
			a.g.a.y = a.g.b.y = v->y;
			add_aim(am, a);
		}
	}
}

// The aims of a connection on layer ly to the copper of the group of
// end j of ne, into am: its pads on the layer and its holes, and the
// copper of its connections there.
static void gather_aims(const struct router *rt, const struct net_ends *ne,
			size_t j, struct aims *am, int ly)
{
	char **keys = (char **)pcb_alloc((ne->m + 1) * sizeof *keys);

	for (size_t k = 0; k < ne->m; k++) {
		struct aim a = new_aim(AIM_PAD, -1);

		a.e = ne->e[k];
		keys[k] = pcb_pad_key(&rt->b, ne->e[k].part, ne->e[k].pad);
		pcb_spot(&rt->b, &rt->b.part[a.e.part], a.e.pad, &a.s);
		if (ne->g[k] == ne->g[j] &&
		    (a.s.layer < 0 || a.s.layer == ly)) {
			add_aim(am, a);
		}
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		size_t x = ne->m;

		for (size_t k = 0; rt->b.link[l].net == ne->net && k < ne->m;
		     k++) {
			x = !strcmp(keys[k], rt->b.link[l].a) ? k : x;
		}
		if (x < ne->m && ne->g[x] == ne->g[j]) {
			link_aims(rt, (long)l, am, ly);
		}
	}
	for (size_t k = 0; k < ne->m; k++) {
		free(keys[k]);
	}
	free((void *)keys);
	am->to = &ne->e[j];
}

// Joins end i of ne to the copper of the group of end j, if not joined
// yet, on the layer of the connection (pcb_on_layer): at whichever of
// its pads or point of its tracks on that layer, or of its vias, makes
// the cheapest path; a connection named by pad i and pad j, its width
// theirs.  To pad j alone as join does, while no copper joins it, or
// none on that layer.
static int join_to(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	struct aims am = { NULL, 0, 0, NULL };
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	if (i >= ne->m || j >= ne->m || ne->g[i] == ne->g[j]) {
		return 1;
	}
	if (lone(ne, j)) {
		return join(rt, ne, i, j);
	}
	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	gather_aims(rt, ne, j, &am, cn.layer);
	if (!am.n) {
		// No copper of the group on the layer: to the pad, by its via.
		free(am.a);
		return join(rt, ne, i, j);
	}
	ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
	kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
	free(ka);
	free(kb);
	ok = told_way(rt, ne, connect_to(rt, &cn, &ne->e[i], &am));
	free(am.a);
	if (ok) {
		groups(rt, ne);
	}
	return ok;
}

// Whether statement st is a fork of net n: fork NET PIN to PIN PIN.
static int is_fork(const struct router *rt, const struct pcb_stmt *st, int n)
{
	return !strcmp(st->w[0], "fork") && st->n == FORK_WORDS &&
	       !strcmp(st->w[3], "to") && !strcmp(st->w[1], rt->b.net[n].name);
}

// The connection of net n between the pads of keys ka and kb, named
// either way, or -1.
static long link_of(const struct router *rt, int n, const char *ka,
		    const char *kb)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net == n && ((!strcmp(k->a, ka) && !strcmp(k->b, kb)) ||
				    (!strcmp(k->a, kb) && !strcmp(k->b, ka)))) {
			return (long)l;
		}
	}
	return -1;
}

// The key of the pad of a pin (PART.PIN), or NULL.
static char *pin_key(const struct router *rt, const char *pin)
{
	struct pcb_end at = { 0, 0 };

	return pcb_pin(&rt->b, pin, &at) ?
		       pcb_pad_key(&rt->b, at.part, at.pad) :
		       NULL;
}

// The middle of the copper of connection l, by its length.
static void middle(const struct router *rt, long l, double p[2])
{
	const struct pcb_track *t = NULL;
	double len = 0;
	double f = NAN;

	for (size_t i = 0; !t && i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l && rt->b.track_[i].n) {
			t = &rt->b.track_[i];
		}
	}
	if (!t) {
		p[0] = p[1] = 0;
		return;
	}
	for (size_t j = 1; j < t->n; j++) {
		len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
			     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
	}
	f = len / 2;
	p[0] = t->xy[(2 * t->n) - 2];
	p[1] = t->xy[(2 * t->n) - 1];
	for (size_t j = 1; j < t->n; j++) {
		const double *e = &t->xy[(2 * j) - 2];
		double d = hypot(e[2] - e[0], e[3] - e[1]);

		if (f <= d) {
			p[0] = d > 0 ? e[0] + ((e[2] - e[0]) * f / d) : e[0];
			p[1] = d > 0 ? e[1] + ((e[3] - e[1]) * f / d) : e[1];
			return;
		}
		f -= d;
	}
}

// Joins the first pin p of the fork st to the middle of the copper
// joining its pin a to the next, a connection named by p and a.
static void fork_stem(struct router *rt, struct net_ends *ne,
		      const struct pcb_stmt *st, const size_t pa[2])
{
	char *ka = pin_key(rt, st->w[FORK_WORDS - 2]);
	char *kb = pin_key(rt, st->w[FORK_WORDS - 1]);
	char *kp = pin_key(rt, st->w[2]);
	long l = link_of(rt, ne->net, ka, kb);

	if (l < 0) {
		pcb_error(&rt->b, st->line, "fork: %s and %s joined otherwise",
			  st->w[FORK_WORDS - 2], st->w[FORK_WORDS - 1]);
	} else if (ne->g[pa[0]] != ne->g[pa[1]]) {
		double mid[2];
		struct conn cn = { ne->net,
				   pcb_link_width(&rt->b, ne->net, kp, ka), 0 };

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			if (rt->b.track_[i].link == l) {
				cn.layer = rt->b.track_[i].layer;
			}
		}
		middle(rt, l, mid);
		if (told_way(rt, ne,
			     connect(rt, &cn, &ne->e[pa[0]], &ne->e[pa[1]],
				     mid))) {
			groups(rt, ne);
		}
	}
	free(ka);
	free(kb);
	free(kp);
}

// Carries out statement st, a fork of the net of ne: joins its two last
// pins by one connection, then its first pin to the middle of that
// copper, a connection named by the first pin and the second.
static void fork_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st)
{
	size_t p = end_of(rt, st->w[2], ne);
	size_t a = end_of(rt, st->w[FORK_WORDS - 2], ne);
	size_t b = end_of(rt, st->w[FORK_WORDS - 1], ne);
	size_t m = ne->m;
	const size_t pa[2] = { p, a };

	if (p == m || a == m || b == m || p == a || p == b || a == b) {
		pcb_error(&rt->b, st->line,
			  "fork NET PIN to PIN PIN, three pins of the net");
	} else if (join(rt, ne, a, b)) {
		fork_stem(rt, ne, st, pa);
	}
}

// The words of the segment of the runs of track statement t nearest the
// point at, by its points: the pads named by their pins, the points of
// the statement by their number and in its part's frame, into buf.
static void track_near(const struct pcb_stmt *st, const struct pcb_trackst *t,
		       const struct pcb_trackrun *run, size_t nrun,
		       const double at[2], char *buf, size_t len)
{
	struct pcb_pt p = { at[0], at[1] };
	double best = FAR;
	size_t from = 0;
	size_t k = 0; // The point of the statement a run's point is.

	for (size_t r = 0; r < nrun; r++) {
		for (size_t j = 1; j < run[r].n; j++, k++) {
			const double *e = &run[r].xy[(2 * j) - 2];
			struct pcb_seg sg = { { e[0], e[1] }, { e[2], e[3] } };
			double d = pcb_seg_dist(p, sg);

			if (d < best) {
				best = d;
				from = k;
			}
		}
	}
	for (int e = 0; e < 2; e++) {
		size_t i = from + (size_t)e; // 0 the first pad, n + 1 the last.
		size_t used = strlen(buf);

		if (i == 0 || i > t->n) {
			(void)snprintf(buf + used, len - used, "%s%s",
				       e ? " to " : "from ", st->w[i ? 2 : 1]);
		} else {
			(void)snprintf(buf + used, len - used,
				       "%spoint %zu (%.4g %.4g)",
				       e ? " to " : "from ", i,
				       t->xy[2 * (i - 1)], t->xy[(2 * i) - 1]);
		}
	}
}

// Whether track statement st was told not laid in a round of this run
// before this one: its pins are then joined by no connection, and it is
// not told again.
static int track_told(const struct router *rt, const struct pcb_stmt *st)
{
	for (size_t i = 0; i < rt->all->ntrk; i++) {
		if (rt->all->trk[i] == st->line) {
			return 1;
		}
	}
	return 0;
}

// Notes track statement st (number si of the source) told not laid.
static void track_mark(struct router *rt, const struct pcb_stmt *st, size_t si)
{
	struct across *all = rt->all;

	rt->told[si] = 1;
	all->trk = pcb_grow(all->trk, all->ntrk, sizeof *all->trk);
	all->trk[all->ntrk++] = st->line;
}

// Tells that track statement st (number si of the source) is not laid,
// and why: once in the run.
static void track_fault(struct router *rt, const struct pcb_stmt *st, size_t si,
			const char *why)
{
	track_mark(rt, st, si);
	pcb_error(&rt->b, st->line, "track %s %s is not laid: %s", st->w[1],
		  st->w[2], why);
}

// Lays the track statement st of the net of ne (pcb(5): track PIN PIN
// [on LAYER] [width W] poly X Y [via X Y]... of PART) exactly as it
// says, if its pins are not joined yet: one connection, its runs on
// their layers and a via at each via point, tested with the checker's
// rules (pcb_link_legal) among the copper laid before it, the copper
// kept first, before it is kept; one that breaks a rule is not laid,
// and is a fault naming what it comes too near, by how much, where and
// between which points, as is one the round has no time left for.  One
// told so before, in this round or one before it, is not laid again.
// Nothing is searched.
static void track_stmt(struct router *rt, struct net_ends *ne,
		       const struct pcb_stmt *st)
{
	size_t si = (size_t)(st - rt->b.stmt);
	struct pcb *b = &rt->b;
	struct pcb_trackst t;
	struct pcb_trackrun *run = NULL;
	struct pcb_breach br;
	size_t nrun = 0;
	char why[STUCK_LEN / 2] = "";
	char *ka = NULL;
	char *kb = NULL;
	unsigned long t0 = rt->steps;
	double w = NAN;
	int ok = 0;
	long l = -1;

	if (!pcb_trackst(b, st, &t, NULL, 0)) {
		return; // Told by the reader.
	}
	size_t a = end_of(rt, st->w[1], ne);
	size_t c = end_of(rt, st->w[2], ne);

	if (t.net != ne->net || a >= ne->m || c >= ne->m ||
	    ne->g[a] == ne->g[c] || (!rt->told[si] && track_told(rt, st))) {
		pcb_free_trackst(&t);
		return;
	}
	if (rt->told[si] || !b->part[t.part].placed || spent(rt)) {
		if (rt->told[si]) {
			// Told in this round already.
		} else if (!b->part[t.part].placed) {
			(void)snprintf(why, sizeof why,
				       "its part %s has no place",
				       st->w[st->n - 1]);
			track_fault(rt, st, si, why);
		} else {
			(void)snprintf(why, sizeof why,
				       "the round was past its budget of "
				       "%lu steps before it (pcbroute(1))",
				       ROUND_STEPS);
			track_fault(rt, st, si, why);
		}
		ne->lost++;
		pcb_free_trackst(&t);
		return;
	}
	run = pcb_alloc((t.n + 1) * sizeof *run);
	if (!pcb_trackst_runs(b, &t, run, &nrun, why, sizeof why)) {
		track_mark(rt, st, si);
		pcb_error(b, st->line, "%s", why);
		ne->lost++;
		free(run);
		pcb_free_trackst(&t);
		return;
	}
	ka = pcb_pad_key(b, ne->e[a].part, ne->e[a].pad);
	kb = pcb_pad_key(b, ne->e[c].part, ne->e[c].pad);
	w = pcb_link_width(b, ne->net, ka, kb);
	l = pcb_add_link(b, ne->net, ka, kb, w);
	for (size_t r = 0; r < nrun; r++) {
		struct pcb_track tr = { ne->net, run[r].layer, (int)l,
					w,	 run[r].xy,    run[r].n };

		b->track_ = pcb_grow(b->track_, b->ntrack, sizeof *b->track_);
		b->track_[b->ntrack++] = tr;
		if (r + 1 < nrun) {
			struct pcb_via v = { ne->net,
					     (int)l,
					     run[r].xy[(2 * run[r].n) - 2],
					     run[r].xy[(2 * run[r].n) - 1],
					     b->via_dia,
					     b->via_drill };

			b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
			b->via[b->nvia++] = v;
		}
	}
	ok = pcb_link_legal(b, l, !alone(rt), &br);
	if (!ok) {
		char text[STUCK_LEN / 2];
		char seg[STUCK_LEN / 4] = "";
		char words[STUCK_LEN];

		pcb_breach_text(&br, text, sizeof text);
		track_near(st, &t, run, nrun, br.at, seg, sizeof seg);
		(void)snprintf(words, sizeof words,
			       "it %s, on its piece %s of %s", text, seg,
			       st->w[st->n - 1]);
		track_fault(rt, st, si, words);
		rip(rt, ne->net, l); // Frees the runs' points.
	} else {
		rt->made++;
		groups(rt, ne);
		if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, as line %d "
				      "says, %zu points, %zu vias\n",
				      b->net[ne->net].name,
				      pad_label(rt, &ne->e[a]),
				      pad_label(rt, &ne->e[c]), w, st->line,
				      t.n, nrun - 1);
		}
	}
	ne->lost += !ok;
	rt->tried++;
	rt->tried_n += rt->steps - t0;
	note_slow(rt, ne->net, ka, kb, rt->steps - t0);
	free(ka);
	free(kb);
	free(run);
	pcb_free_trackst(&t);
}

// Carries out statement st of the net of ne, a path, a width or an on
// of two pins: joins the pins it names.
static void path_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st)
{
	size_t m = ne->m;

	if (!strcmp(st->w[0], "path") && st->n >= 4 &&
	    !strcmp(st->w[1], rt->b.net[ne->net].name)) {
		for (int k = 3; k < st->n; k++) {
			size_t a = end_of(rt, st->w[k - 1], ne);
			size_t b = end_of(rt, st->w[k], ne);

			if (a == m || b == m) {
				pcb_error(&rt->b, st->line,
					  "no pin %s of the net",
					  st->w[a == m ? k - 1 : k]);
				continue;
			}
			// The next pin joins the pad of the one before, never
			// its other copper: the pins in their order.
			(void)join(rt, ne, a, b);
		}
	} else if ((!strcmp(st->w[0], "width") || !strcmp(st->w[0], "on")) &&
		   st->n == 4) {
		int k = !strcmp(st->w[0], "on") ? 2 : 1;
		size_t a = end_of(rt, st->w[k], ne);
		size_t b = end_of(rt, st->w[k + 1], ne);

		if (a < m && b < m) {
			(void)join(rt, ne, a, b);
		}
	}
}

// The nearest pad of ne not joined to the group of the first, nor out
// (it found no way), and the nearest joined, into ij; returns 0 if
// there is none.
static int nearest_pair(const struct router *rt, const struct net_ends *ne,
			const unsigned char *out, size_t ij[2])
{
	size_t m = ne->m;
	double bd = FAR;

	ij[0] = ij[1] = m;
	for (size_t i = 0; i < m; i++) {
		struct pcb_spot a;

		if (ne->g[i] == ne->g[0] || out[i]) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[ne->e[i].part], ne->e[i].pad, &a);
		for (size_t j = 0; j < m; j++) {
			struct pcb_spot o;
			double d = NAN;

			if (ne->g[j] != ne->g[0]) {
				continue;
			}
			pcb_spot(&rt->b, &rt->b.part[ne->e[j].part],
				 ne->e[j].pad, &o);
			d = hypot(a.x - o.x, a.y - o.y);
			if (d < bd - TOUCH) {
				bd = d;
				ij[0] = i;
				ij[1] = j;
			}
		}
	}
	return ij[0] != m;
}

// The nearest pad to end i of ne of a group neither its own nor the
// first's, or m.
static size_t nearest_other(const struct router *rt, const struct net_ends *ne,
			    size_t i)
{
	struct pcb_spot a;
	size_t best = ne->m;
	double bd = FAR;

	pcb_spot(&rt->b, &rt->b.part[ne->e[i].part], ne->e[i].pad, &a);
	for (size_t j = 0; j < ne->m; j++) {
		struct pcb_spot o;

		if (ne->g[j] == ne->g[i] || ne->g[j] == ne->g[0]) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[ne->e[j].part], ne->e[j].pad, &o);
		if (hypot(a.x - o.x, a.y - o.y) < bd - TOUCH) {
			bd = hypot(a.x - o.x, a.y - o.y);
			best = j;
		}
	}
	return best;
}

// The pads of ne left out, the n of left in their order, join each
// other where they can: each is tried once toward the copper of the
// nearest group that is neither its own nor the first's, and no fault
// is told of it.  Then one fault is told for each group still apart
// from the first's (a pad left out may have joined it since, by
// another of its group), that of its first pad left out (why, by end),
// and counted.
static void join_left(struct router *rt, struct net_ends *ne,
		      const size_t *left, size_t n, char **why)
{
	char *scrap = NULL;

	ne->held = &scrap;
	for (size_t k = 0; k < n; k++) {
		(void)join_to(rt, ne, left[k], nearest_other(rt, ne, left[k]));
	}
	ne->held = NULL;
	free(scrap);
	for (size_t k = 0; k < n; k++) {
		size_t first = 0;

		while (ne->g[left[first]] != ne->g[left[k]]) {
			first++;
		}
		if (first == k && ne->g[left[k]] != ne->g[0] && !rt->over) {
			ne->lost++;
			pcb_error(&rt->b, 0, "net %s: %s",
				  rt->b.net[ne->net].name, why[left[k]]);
		}
	}
}

// Whether statement st is a pair with net n its second: pair NET NET
// [GAP].
static int is_pair(const struct router *rt, const struct pcb_stmt *st, int n)
{
	return !strcmp(st->w[0], "pair") && (st->n == 3 || st->n == 4) &&
	       !strcmp(st->w[2], rt->b.net[n].name);
}

// The net of a name, or -1.
static int net_of_name(const struct router *rt, const char *name)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (!strcmp(rt->b.net[k].name, name)) {
			return (int)k;
		}
	}
	return -1;
}

// The longest track of net n on the top, or NULL.
static const struct pcb_track *long_track(const struct router *rt, int n)
{
	const struct pcb_track *best = NULL;
	double most = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		double len = 0;

		for (size_t j = 1; t->net == n && t->layer == 0 && j < t->n;
		     j++) {
			len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
				     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
		}
		if (len > most) {
			most = len;
			best = t;
		}
	}
	return best;
}

// A straight line: a point of it and its way, of length 1.
struct line {
	double o[2];
	double u[2];
};

// Where lines a and b cross; of two in line, the point of b.
static void cross_at(const struct line *a, const struct line *b, double p[2])
{
	double c = (a->u[0] * b->u[1]) - (a->u[1] * b->u[0]);
	double t = 0;

	if (fabs(c) < SAME) {
		memcpy(p, b->o, 2 * sizeof *p);
		return;
	}
	t = (((b->o[0] - a->o[0]) * b->u[1]) -
	     ((b->o[1] - a->o[1]) * b->u[0])) /
	    c;
	p[0] = a->o[0] + (t * a->u[0]);
	p[1] = a->o[1] + (t * a->u[1]);
}

// The run beside track t, d to its left (d under 0: to its right), into
// q: each of its segments moved over by d, met corner for corner; a
// segment too short to be left on the inside of two turns is left out,
// the two round it met instead.
static void beside(const struct pcb_track *t, double d, struct path *q)
{
	struct line *ln = pcb_alloc((t->n + 1) * sizeof *ln);
	double end[2] = { 0, 0 };
	size_t m = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *e = &t->xy[(2 * j) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (len < SAME) {
			continue;
		}
		ln[m].u[0] = (e[2] - e[0]) / len;
		ln[m].u[1] = (e[3] - e[1]) / len;
		ln[m].o[0] = e[0] - (d * ln[m].u[1]);
		ln[m].o[1] = e[1] + (d * ln[m].u[0]);
		end[0] = e[2] - (d * ln[m].u[1]);
		end[1] = e[3] + (d * ln[m].u[0]);
		m++;
	}
	q->xy = pcb_alloc((2 * (m + 2)) * sizeof *q->xy);
	q->n = 0;
	for (size_t k = 0; k < m;) {
		double *v = q->xy;

		// The corners of the lines left: the first one's point,
		// each crossing, and the end.
		memcpy(v, ln[0].o, 2 * sizeof *v);
		for (size_t i = 1; i < m; i++) {
			cross_at(&ln[i - 1], &ln[i], v + (2 * i));
		}
		memcpy(v + (2 * m), end, sizeof end);
		q->n = m + 1;
		// The first segment that runs backward is left out.
		for (k = 0; k < m; k++) {
			if (((v[(2 * k) + 2] - v[2 * k]) * ln[k].u[0]) +
				    ((v[(2 * k) + 3] - v[(2 * k) + 1]) *
				     ln[k].u[1]) <
			    -TOUCH) {
				break;
			}
		}
		if (k < m) {
			if (k == m - 1) {
				// The end, on the line now last.
				memcpy(end, v + (2 * k), sizeof end);
			}
			memmove(ln + k, ln + k + 1, (m - k - 1) * sizeof *ln);
			m--;
			k = 0;
			q->n = 0;
		}
	}
	free(ln);
}

// The point of the run q at length s along it.
static void run_at(const struct path *q, double s, double p[2])
{
	for (size_t k = 1; k < q->n; k++) {
		const double *e = &q->xy[(2 * k) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (s <= len || k == q->n - 1) {
			double f = len > 0 ? fmin(s / len, 1) : 0;

			p[0] = e[0] + ((e[2] - e[0]) * f);
			p[1] = e[1] + ((e[3] - e[1]) * f);
			return;
		}
		s -= len;
	}
}

// A pair under way: the second net's connection cn between its ends e
// (of ne), beside the first net's track, a copy of its corners at p,
// their centers d apart; and why the side tried last failed.
struct pair {
	struct conn cn;
	size_t e[2];
	struct path p;
	double d;
	char why[STUCK_LEN];
	double shut[4]; // The box of the place its run found no room.
	const struct pcb_end *cut; // The pad its piece found no way to.
};

// How far along the run q its point nearest pad end e is.
static double run_near(const struct router *rt, const struct path *q,
		       const struct pcb_end *e)
{
	struct pcb_spot s;
	double best = 0;
	double bd = FAR;
	double len = 0;

	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &s);
	for (size_t k = 1; k < q->n; k++) {
		const double *c = &q->xy[(2 * k) - 2];
		struct pcb_seg g = { { c[0], c[1] }, { c[2], c[3] } };
		const double to[2] = { s.x, s.y };
		double p[2];

		seg_point(g, to, p);
		if (hypot(p[0] - s.x, p[1] - s.y) < bd) {
			bd = hypot(p[0] - s.x, p[1] - s.y);
			best = len + hypot(p[0] - c[0], p[1] - c[1]);
		}
		len += hypot(c[2] - c[0], c[3] - c[1]);
	}
	return best;
}

// The way of the eight nearest the run q's own at s mm along it, plus
// 1; turned about if back.
static int run_way(const struct path *q, double s, int back)
{
	double a[2];
	double b[2];
	double turn = NAN;

	run_at(q, s > SNAP ? s - SNAP : 0, a);
	run_at(q, s > SNAP ? s : SNAP, b);
	turn = atan2(b[1] - a[1], b[0] - a[0]) / (PI / 4);
	return 1 +
	       ((((int)lround(turn) + (back ? WAYS / 2 : 0)) + WAYS) % WAYS);
}

// Whether the track of pr is clear s mm along the run q; if not, where
// and of what into pr.
static int run_clear(const struct router *rt, struct pair *pr,
		     const struct path *q, double s)
{
	struct disk_on d = { 0, 0, pr->cn.w / 2, 0, pr->cn.net };
	const char *who = "";
	double at[2];

	run_at(q, s, at);
	d.x = at[0];
	d.y = at[1];
	if (free_at(rt, &d, &who)) {
		return 1;
	}
	(void)snprintf(pr->why, sizeof pr->why,
		       "no room at %.3f %.3f, in the way: %s", at[0], at[1],
		       who);
	return 0;
}

// The longest clear stretch of the run q of pr between its steps i[0]
// and i[1], into i; returns 0 if it is shorter than PAIR_LEAST or than
// half the way between the two, why (the place it ends at, on its
// longer side, and what is in the way there) in pr.
static int run_stretch(const struct router *rt, struct pair *pr,
		       const struct path *q, long i[2])
{
	long best[2] = { i[0], i[0] - 1 };
	long from = i[0];
	long at = 0;

	for (long k = i[0]; k <= i[1] + 1; k++) {
		if (k <= i[1] && run_clear(rt, pr, q, (double)k * CELL)) {
			continue;
		}
		if (k - 1 - from > best[1] - best[0]) {
			best[0] = from;
			best[1] = k - 1;
		}
		from = k + 1;
	}
	if (best[1] - best[0] >= PAIR_LEAST &&
	    2 * (best[1] - best[0]) >= i[1] - i[0]) {
		i[0] = best[0];
		i[1] = best[1];
		return 1;
	}
	at = best[0] - i[0] > i[1] - best[1] ? best[0] - 1 : best[1] + 1;
	at = at < i[0] ? i[0] : at;
	at = at > i[1] ? i[1] : at;
	// The place with no room: from there on, away from the stretch.
	for (long k = at;
	     k >= i[0] && k <= i[1] && !run_clear(rt, pr, q, (double)k * CELL);
	     k += at < best[0] ? -1 : 1) {
		double p[2];

		run_at(q, (double)k * CELL, p);
		pr->shut[0] = fmin(pr->shut[0], p[0]);
		pr->shut[1] = fmin(pr->shut[1], p[1]);
		pr->shut[2] = fmax(pr->shut[2], p[0]);
		pr->shut[3] = fmax(pr->shut[3], p[1]);
	}
	if (run_clear(rt, pr, q, (double)at * CELL)) {
		double p[2];

		run_at(q, (double)at * CELL, p);
		(void)snprintf(pr->why, sizeof pr->why,
			       "its ends too near, at %.3f %.3f", p[0], p[1]);
	}
	return 0;
}

// The piece from an end of the run q of pr, s mm along it, to pad end e
// of its connection, routed as any connection from a point of its
// net's copper to a pad, but that it leaves the run onward or sideways,
// never back along it (back: the run's first end); if there is no way,
// from the point 1 mm further in, and so on, PAIR_BACK times at most
// and never past stop.  Its corners go to out, from the run to the pad,
// and where it leaves the run to *s.  Returns 0 if there is no way, why
// in pr.
static int run_stub(struct router *rt, struct pair *pr, const struct path *q,
		    double *s, double stop, const struct pcb_end *e,
		    struct path *out)
{
	int back = stop > *s;
	struct pcb_spot sp;

	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &sp);
	for (int k = 0; k < PAIR_BACK; k++) {
		struct sections sn;
		double at = *s + (back ? k : -k);

		if (k && (fabs(stop - at) < PAIR_LEAST * CELL ||
			  (stop > at) != back || !run_clear(rt, pr, q, at))) {
			break;
		}
		memset(&sn, 0, sizeof sn);
		run_at(q, at, sn.pa);
		pad_point(rt, &sp, sn.pa, pr->cn.w, sn.pb);
		sn.s1 = &sp;
		sn.lead = run_way(q, at, back);
		sn.dir = sn.lead;
		if (run_sections(rt, &pr->cn, &sn)) {
			*out = sn.all;
			*s = at;
			return 1;
		}
		if (!k) {
			pr->cut = e;
			(void)snprintf(pr->why, sizeof pr->why,
				       "no way from its run at %.3f %.3f to "
				       "%s, stuck at %.3f %.3f",
				       sn.pa[0], sn.pa[1], pad_label(rt, e),
				       sn.near[0], sn.near[1]);
		}
		free(sn.all.xy);
	}
	return 0;
}

// Adds point p to the corners of all, unless it is its last.
static void add_corner(struct path *all, const double p[2])
{
	if (all->n && hypot(p[0] - all->xy[(2 * all->n) - 2],
			    p[1] - all->xy[(2 * all->n) - 1]) < SAME) {
		return;
	}
	all->xy = pcb_grow(all->xy, (2 * all->n) + 1, sizeof *all->xy);
	all->xy[2 * all->n] = p[0];
	all->xy[(2 * all->n) + 1] = p[1];
	all->n++;
}

// Lays the connection of pr on one side of the first net's track (side
// 1 its left, -1 its right): the run beside it, the longest clear
// stretch between its steps nearest the two ends of the second net
// (run_stretch); then a piece from each end of the run to its pad.
// Returns 0 if there is no such run, or a piece finds no way: why in
// pr.
static int pair_side(struct router *rt, const struct net_ends *ne,
		     struct pair *pr, int side)
{
	struct pcb_track t = { 0 };
	struct path q = { NULL, 0 };
	struct path stub[2] = { { NULL, 0 }, { NULL, 0 } };
	struct path all = { NULL, 0 };
	size_t e[2] = { pr->e[0], pr->e[1] };
	double near[2] = { 0, 0 };
	double s[2] = { 0, 0 };
	long i[2] = { 0, 0 };
	int ok = 0;

	t.n = pr->p.n;
	t.xy = pr->p.xy;
	pr->shut[0] = pr->shut[1] = FAR;
	pr->shut[2] = pr->shut[3] = -FAR;
	pr->cut = NULL;
	beside(&t, side * pr->d, &q);
	if (q.n < 2) {
		(void)snprintf(pr->why, sizeof pr->why, "no run beside it");
		free(q.xy);
		return 0;
	}
	near[0] = run_near(rt, &q, &ne->e[e[0]]);
	near[1] = run_near(rt, &q, &ne->e[e[1]]);
	if (near[0] > near[1]) {
		double far = near[0];

		near[0] = near[1];
		near[1] = far;
		e[0] = pr->e[1];
		e[1] = pr->e[0];
	}
	i[0] = (long)ceil(near[0] / CELL);
	i[1] = (long)floor(near[1] / CELL);
	if (run_stretch(rt, pr, &q, i)) {
		// An end not moved in: at the very point nearest its pad.
		s[0] = (double)i[0] * CELL;
		s[1] = (double)i[1] * CELL;
		if (s[0] - near[0] < CELL && run_clear(rt, pr, &q, near[0])) {
			s[0] = near[0];
		}
		if (near[1] - s[1] < CELL && run_clear(rt, pr, &q, near[1])) {
			s[1] = near[1];
		}
		ok = run_stub(rt, pr, &q, &s[0], s[1], &ne->e[e[0]],
			      &stub[0]) &&
		     run_stub(rt, pr, &q, &s[1], s[0], &ne->e[e[1]], &stub[1]);
	}
	if (ok) {
		char *ka =
			pcb_pad_key(&rt->b, ne->e[e[0]].part, ne->e[e[0]].pad);
		char *kb =
			pcb_pad_key(&rt->b, ne->e[e[1]].part, ne->e[e[1]].pad);
		double len = 0;

		// The piece of the first end backward, the run corner for
		// corner, and the piece of the second end.
		for (size_t k = stub[0].n; k > 0; k--) {
			add_corner(&all, stub[0].xy + (2 * k) - 2);
		}
		for (size_t k = 1; k + 1 < q.n; k++) {
			len += hypot(q.xy[2 * k] - q.xy[(2 * k) - 2],
				     q.xy[(2 * k) + 1] - q.xy[(2 * k) - 1]);
			if (len > s[0] && len < s[1]) {
				add_corner(&all, q.xy + (2 * k));
			}
		}
		for (size_t k = 0; k < stub[1].n; k++) {
			add_corner(&all, stub[1].xy + (2 * k));
		}
		if (add_link_track(rt, &pr->cn, ka, kb, all) < 0) {
			(void)snprintf(pr->why, sizeof pr->why, "%s",
				       rt->stuck);
			ok = 0;
		} else if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, beside its "
				      "pair for %.3f mm\n",
				      rt->b.net[pr->cn.net].name, ka, kb,
				      pr->cn.w, s[1] - s[0]);
		}
		free(ka);
		free(kb);
	}
	free(stub[0].xy);
	free(stub[1].xy);
	free(q.xy);
	return ok;
}

// The side of the track of pr that end e of ne lies on: 1 its left, -1
// its right, by the segment nearest it.
static int pair_way(const struct router *rt, const struct net_ends *ne,
		    const struct pair *pr, size_t e)
{
	struct pcb_spot s;
	double bd = FAR;
	int side = 1;

	pcb_spot(&rt->b, &rt->b.part[ne->e[e].part], ne->e[e].pad, &s);
	for (size_t k = 1; k < pr->p.n; k++) {
		const double *c = &pr->p.xy[(2 * k) - 2];
		struct pcb_seg g = { { c[0], c[1] }, { c[2], c[3] } };
		double d = pcb_seg_dist((struct pcb_pt){ s.x, s.y }, g);

		if (d < bd) {
			bd = d;
			side = ((c[2] - c[0]) * (s.y - c[1])) - ((c[3] - c[1]) *
								 (s.x - c[0])) <
					       0 ?
				       -1 :
				       1;
		}
	}
	return side;
}

static int route_net(struct router *rt, int n, int stmts);
static void rip(struct router *rt, int n, long l);

// Whether connection l is of the layout, and kept.
static int was_kept(const struct router *rt, size_t l)
{
	return l < rt->nkept && rt->kept[l];
}

// Makes room for the second net of a pair: routes its first net a
// again, clear of where one, laid beside it, failed, which is closed to
// it for the rest of the pass: the place its run found no room, grown
// by the pair's offset; else, of the pad its piece found no way to, the
// strip from the pad out on the side the first net passes it, so that
// it passes on the other.  Its connections the layout keeps stay.
// Returns 0 if a keeps its copper: there is no such place, the layout
// keeps all of it, or it finds no way clear of the place.
static int pair_room(struct router *rt, int a, const struct pair *one)
{
	struct pcb *b = &rt->b;
	const double *x = one->shut;
	struct pcb_closed c = { { x[0] - one->d, x[1] - one->d, x[2] + one->d,
				  x[3] + one->d },
				a,
				0,
				NULL,
				0,
				0,
				0,
				0,
				0 };
	static const char by[] = "the room of its pair";
	int trial = rt->trial;
	int ok = 0;

	for (size_t l = 0; l < b->nlink; l++) {
		ok = ok || (b->link[l].net == a && !was_kept(rt, l));
	}
	if (!ok || (x[2] < x[0] && !one->cut)) {
		return 0;
	}
	if (x[2] < x[0]) {
		struct pcb_spot sp;
		double at[2] = { 0, 0 };
		double bd = FAR;

		pcb_spot(b, &b->part[one->cut->part], one->cut->pad, &sp);
		for (size_t k = 1; k < one->p.n; k++) {
			const double *e = &one->p.xy[(2 * k) - 2];
			struct pcb_seg g = { { e[0], e[1] }, { e[2], e[3] } };
			const double to[2] = { sp.x, sp.y };
			double p[2];

			seg_point(g, to, p);
			if (hypot(p[0] - sp.x, p[1] - sp.y) < bd) {
				bd = hypot(p[0] - sp.x, p[1] - sp.y);
				at[0] = p[0] - sp.x;
				at[1] = p[1] - sp.y;
			}
		}
		c.box[0] = sp.x - (sp.w / 2);
		c.box[1] = sp.y - (sp.h / 2);
		c.box[2] = sp.x + (sp.w / 2);
		c.box[3] = sp.y + (sp.h / 2);
		if (fabs(at[0]) >= fabs(at[1])) {
			pcb_strip(c.box, at[0] > 0 ? 2 : 0);
		} else {
			pcb_strip(c.box, at[1] > 0 ? 3 : 1);
		}
	}
	b->closed = pcb_grow(b->closed, b->nclosed, sizeof *b->closed);
	c.by = pcb_strdup(by);
	b->closed[b->nclosed++] = c;
	for (int with = 1; with >= 0; with--) {
		for (size_t l = 0; l < b->nlink; l++) {
			if (b->link[l].net == a && !was_kept(rt, l)) {
				rip(rt, a, (long)l);
			}
		}
		rt->pairs++;
		rt->done[a] = 0;
		rt->trial = trial || with; // Clear of the place: on trial.
		ok = route_net(rt, a, 1);
		rt->trial = trial;
		rt->pairs--;
		if (ok) {
			return with;
		}
		b->nclosed -= (size_t)with; // No way clear of it: as it was.
	}
	return 0;
}

// Carries out statement st (number si of the source), a pair with the
// net of ne its second: the first net is routed (if not yet), then the
// second net's two pads farthest apart are joined by one connection
// that runs beside the first net's longest track, their copper GAP
// apart (rule clearance by default), on the side its ends lie on, or
// else the other (pair_side).  With no run on either side it is a
// fault, told once, and the net is routed as any other, as it is when
// the first net lost a connection.
static void pair_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st, size_t si)
{
	int a = net_of_name(rt, st->w[1]);
	struct pair pr;
	struct pair one;
	double gap = st->n == 4 ? strtod(st->w[3], NULL) : rt->b.clearance;
	double far = -1;
	char *ka = NULL;
	char *kb = NULL;
	int ok = 0;

	if (a < 0 || a == ne->net || rt->b.net[a].plane >= 0 ||
	    gap < rt->b.clearance || rt->pairs > PAIR_DEEP) {
		if (!rt->told[si]) {
			pcb_error(&rt->b, st->line,
				  "pair NET NET [GAP], two nets routed on "
				  "the top, GAP no less than the clearance");
		}
		rt->told[si] = 1;
		return;
	}
	memset(&pr, 0, sizeof pr);
	for (size_t i = 0; i < ne->m; i++) {
		for (size_t j = i + 1; j < ne->m; j++) {
			struct pcb_spot x;
			struct pcb_spot y;

			pcb_spot(&rt->b, &rt->b.part[ne->e[i].part],
				 ne->e[i].pad, &x);
			pcb_spot(&rt->b, &rt->b.part[ne->e[j].part],
				 ne->e[j].pad, &y);
			if (hypot(x.x - y.x, x.y - y.y) > far) {
				far = hypot(x.x - y.x, x.y - y.y);
				pr.e[0] = i;
				pr.e[1] = j;
			}
		}
	}
	if (far < 0 || ne->g[pr.e[0]] == ne->g[pr.e[1]]) {
		return;
	}
	if (!net_waits(rt, (size_t)a) && net_in_scope(rt, (size_t)a)) {
		rt->pairs++;
		ok = route_net(rt, a, 0);
		rt->pairs--;
		if (!ok) {
			return;
		}
	}
	ka = pcb_pad_key(&rt->b, ne->e[pr.e[0]].part, ne->e[pr.e[0]].pad);
	kb = pcb_pad_key(&rt->b, ne->e[pr.e[1]].part, ne->e[pr.e[1]].pad);
	pr.cn.net = ne->net;
	pr.cn.layer = 0;
	pr.cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
	free(ka);
	free(kb);
	// Beside the first net's track; with no room there, beside the
	// track it makes clear of that place (pair_room).
	ok = 0;
	for (int tries = 0; !ok; tries++) {
		const struct pcb_track *t = long_track(rt, a);

		if (!t) {
			return; // Nothing to run beside yet.
		}
		pr.d = (t->w / 2) + gap + (pr.cn.w / 2) + SNAP;
		pr.p.n = t->n;
		pr.p.xy = pcb_alloc((2 * t->n) * sizeof *pr.p.xy);
		memcpy(pr.p.xy, t->xy, (2 * t->n) * sizeof *pr.p.xy);
		int lean = pair_way(rt, ne, &pr, pr.e[0]) +
			   pair_way(rt, ne, &pr, pr.e[1]);
		int side = lean < 0 ? -1 : 1;

		ok = pair_side(rt, ne, &pr, side);
		one = pr;
		ok = ok || pair_side(rt, ne, &pr, -side);
		int again = !ok && tries < PAIR_TRIES && pair_room(rt, a, &one);

		free(pr.p.xy);
		if (!again) {
			break;
		}
	}
	if (ok) {
		groups(rt, ne);
	} else if (!rt->told[si]) {
		pcb_error(&rt->b, st->line,
			  "pair: %s beside %s: %s; on its other side: %s",
			  rt->b.net[ne->net].name, rt->b.net[a].name, one.why,
			  pr.why);
		rt->told[si] = 1;
	}
}

// Leaves out the first pin of statement st, on LAYER PIN PIN of the net
// of ne, if its track found no way (its fault told): the pin is joined
// by no other connection, never tried twice; of a track statement not
// laid, both its pins.
static void on_out(const struct router *rt, const struct net_ends *ne,
		   const struct pcb_stmt *st, unsigned char *out)
{
	int k = !strcmp(st->w[0], "track") ? 1 : 2;

	if ((strcmp(st->w[0], "on") != 0 || st->n != 4) &&
	    (k != 1 || st->n < 3)) {
		return;
	}
	size_t a = end_of(rt, st->w[k], ne);
	size_t b = end_of(rt, st->w[k + 1], ne);

	if (a < ne->m && b < ne->m && ne->g[a] != ne->g[b]) {
		out[a] = 1;
		// A track statement's two pins alike, as a hop's.
		out[b] = out[b] || k == 1;
	}
}

// The word "under" of statement st, a hop (hop NET under NET2...
// [on LAYER], or hop PIN PIN under NET2... [on LAYER]), or 0.
static int hop_under(const struct pcb_stmt *st)
{
	int u = 0;

	if (strcmp(st->w[0], "hop") != 0 || st->n < 4) {
		return 0;
	}
	u = !strcmp(st->w[2], "under") ? 2 : !strcmp(st->w[3], "under") ? 3 : 0;
	for (int k = u + 1; u && k < st->n; k++) {
		if (!strcmp(st->w[k], "on") && (k == u + 1 || k + 2 != st->n)) {
			return 0;
		}
	}
	return u && st->n >= u + 2 ? u : 0;
}

// One past the last net a hop st crosses, its word "under" u.
static int hop_end(const struct pcb_stmt *st, int u)
{
	return st->n >= u + 4 && !strcmp(st->w[st->n - 2], "on") ? st->n - 2 :
								   st->n;
}

// The two ends, in ne, of the connection hop st joins, its word "under"
// u, into e; returns 0 if they are not two pads of its net.
static int hop_ends(const struct router *rt, const struct net_ends *ne,
		    const struct pcb_stmt *st, int u, size_t e[2])
{
	e[0] = 0;
	e[1] = 1;
	if (u == 3) {
		e[0] = end_of(rt, st->w[1], ne);
		e[1] = end_of(rt, st->w[2], ne);
	}
	return e[0] < ne->m && e[1] < ne->m && e[0] != e[1] &&
	       (u != 2 || ne->m == 2);
}

// Where the segment p0 p1 crosses the segment q0 q1, as the share t of
// the way from p0; -1 if it does not.
static double cross_share(const double p[4], const double q[4])
{
	double rx = p[2] - p[0];
	double ry = p[3] - p[1];
	double sx = q[2] - q[0];
	double sy = q[3] - q[1];
	double d = (rx * sy) - (ry * sx);
	double t = NAN;
	double u = NAN;

	if (fabs(d) < TOUCH) {
		return -1;
	}
	t = (((q[0] - p[0]) * sy) - ((q[1] - p[1]) * sx)) / d;
	u = (((q[0] - p[0]) * ry) - ((q[1] - p[1]) * rx)) / d;
	return t >= 0 && t <= 1 && u >= 0 && u <= 1 ? t : -1;
}

// The point at the length d along the path p into q.
static void path_at(const struct path *p, double d, double q[2])
{
	q[0] = p->xy[0];
	q[1] = p->xy[1];
	for (size_t j = 1; j < p->n; j++) {
		const double *e = &p->xy[(2 * j) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (d <= len) {
			q[0] = e[0] + (len > 0 ? (e[2] - e[0]) * d / len : 0);
			q[1] = e[1] + (len > 0 ? (e[3] - e[1]) * d / len : 0);
			return;
		}
		d -= len;
		q[0] = e[2];
		q[1] = e[3];
	}
}

// The length of the path p.
static double path_len(const struct path *p)
{
	double len = 0;

	for (size_t j = 1; j < p->n; j++) {
		len += hypot(p->xy[2 * j] - p->xy[(2 * j) - 2],
			     p->xy[(2 * j) + 1] - p->xy[(2 * j) - 1]);
	}
	return len;
}

// A hop's via of net n beside the crossing at the length s of the path
// p, the way dir (-1 back, 1 on) along it: the nearest place clear of
// all copper, into v; returns 0 if there is none (to the path's end),
// what is in the way at the first place off the crossed track's
// clearance (clear, along the path) into who, of PAD_LABEL_LEN.
static int hop_via(const struct router *rt, int n, const struct path *p,
		   double s, int dir, double clear, double v[2], char *who)
{
	double end = dir < 0 ? s : path_len(p) - s;
	int told = 0;

	(void)snprintf(who, PAD_LABEL_LEN, "nothing near");
	for (double t = 0; t <= end; t += CELL) {
		struct disk_on d = { 0, 0, rt->b.via_dia / 2, -1, n };
		const char *by = "";
		double q[2];

		path_at(p, s + (dir * t), q);
		d.x = q[0];
		d.y = q[1];
		if (free_at(rt, &d, &by)) {
			v[0] = d.x;
			v[1] = d.y;
			return 1;
		}
		if (!told && t >= clear) {
			(void)snprintf(who, PAD_LABEL_LEN, "%s", by);
			told = 1;
		}
	}
	return 0;
}

// The route of the piece of a hop on layer of cn from the spot a to the
// spot b into p; returns 0 if it finds no way.
static int hop_piece(struct router *rt, const struct conn *cn,
		     const struct pcb_spot *a, const struct pcb_spot *b,
		     struct path *p)
{
	struct pcb_spot sp[2] = { *a, *b };
	struct sections sn;

	memset(&sn, 0, sizeof sn);
	connect_ends(rt, cn, sp, NULL, &sn);
	if (!run_sections(rt, cn, &sn)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "stuck at %.3f %.3f on %s; in the way: %s",
			       sn.near[0], sn.near[1],
			       rt->b.layer[cn->layer].name,
			       in_way(rt, cn, sn.near));
		free(sn.all.xy);
		return 0;
	}
	*p = sn.all;
	return 1;
}

// The net of statement st, a hop, or -1.
static int hop_of(const struct router *rt, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int u = hop_under(st);

	if (u == 2) {
		return net_of_name(rt, st->w[1]);
	}
	return u == 3 && pcb_pin(&rt->b, st->w[1], &at) ?
		       pcb_net_of(&rt->b, at.part, at.pad) :
		       -1;
}

// The first and last crossing of the path way, on layer, with the
// tracks of the nets of rt->thru: their lengths along it into s, the
// room a via keeps from each track there (along the way) into clear,
// and the points into x; returns 0 if it crosses none.
static int hop_crossings(const struct router *rt, const struct path *way,
			 int layer, double s[2], double clear[2],
			 double x[2][2])
{
	const struct pcb *b = &rt->b;
	double at = 0;

	s[0] = FAR;
	s[1] = -1;
	for (size_t j = 1; j < way->n; j++) {
		const double *w = &way->xy[(2 * j) - 2];
		double len = hypot(w[2] - w[0], w[3] - w[1]);

		for (size_t i = 0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];

			for (size_t k = 1;
			     rt->thru[t->net] && t->layer == layer && k < t->n;
			     k++) {
				const double *q = &t->xy[(2 * k) - 2];
				double f = cross_share(w, q);
				double gl = hypot(q[2] - q[0], q[3] - q[1]);
				double sn = len > 0 && gl > 0 ?
						    fabs(((w[2] - w[0]) *
							  (q[3] - q[1])) -
							 ((w[3] - w[1]) *
							  (q[2] - q[0]))) /
							    (len * gl) :
						    1;
				double d = at + (f * len);

				for (int h = 0; f >= 0 && h < 2; h++) {
					if (h ? d <= s[1] : d >= s[0]) {
						continue;
					}
					s[h] = d;
					clear[h] = ((t->w / 2) + b->clearance +
						    (b->via_dia / 2)) /
						   fmax(sn, TOUCH);
					x[h][0] = w[0] + (f * (w[2] - w[0]));
					x[h][1] = w[1] + (f * (w[3] - w[1]));
				}
			}
		}
		at += len;
	}
	return s[1] >= 0;
}

// Carries out statement st of the net of ne, a hop: its connection
// between its two pins (its net's two pads) stays on its layer and
// crosses the tracks of the nets it names there, one run on the other
// layer (the bottom, of a connection on the top, else the top; or
// LAYER) from a via just before the first of those tracks its way
// crosses to a via just after the last, as near them as the via rules
// allow; its way is found as if the tracks of those nets were not
// there.  A pin of a hole is that end of the run, with no via.  A fault
// says what is in the way; two hops of one connection are one.
static void hop_net(struct router *rt, struct net_ends *ne,
		    const struct pcb_stmt *st, unsigned char *out)
{
	struct pcb *b = &rt->b;
	int u = hop_under(st);
	int end = u ? hop_end(st, u) : 0;
	size_t e[2] = { 0, 1 };
	struct conn cn = { ne->net, NAN, 0 };
	struct pcb_spot sp[2];
	struct pcb_spot via[2];
	struct path p[3] = { { NULL, 0 }, { NULL, 0 }, { NULL, 0 } };
	struct path way = { NULL, 0 };
	double x[2][2] = { { 0, 0 }, { 0, 0 } };
	double cs[2] = { 0, 0 };
	double clear[2] = { 0, 0 };
	int other = -1;
	char who[PAD_LABEL_LEN];
	char nets[STUCK_LEN / 4] = "";
	char *ka = NULL;
	char *kb = NULL;
	unsigned long t0 = 0;
	int ok = u && hop_ends(rt, ne, st, u, e);

	for (int k = u + 1; ok && k < end; k++) {
		int n2 = net_of_name(rt, st->w[k]);
		size_t len = strlen(nets);

		ok = n2 >= 0 && n2 != ne->net;
		(void)snprintf(nets + len, sizeof nets - len, "%s%s",
			       k > u + 1 ? " " : "", st->w[k]);
	}
	if (!ok) {
		pcb_error(b, st->line,
			  "hop NET under NET2... [on LAYER], of a net of two "
			  "pads, or hop PIN PIN under NET2... [on LAYER], two "
			  "pins of a net, NET2... other nets");
		return;
	}
	// Two hops of one connection: the first is the hop.
	for (const struct pcb_stmt *o = b->stmt; o < st; o++) {
		size_t f[2];
		int v = hop_of(rt, o) == ne->net ? hop_under(o) : 0;

		if (v && hop_ends(rt, ne, o, v, f) &&
		    ((f[0] == e[0] && f[1] == e[1]) ||
		     (f[0] == e[1] && f[1] == e[0]))) {
			pcb_error(b, st->line,
				  "hop: %s to %s has a hop already, line %d: "
				  "write one hop under both",
				  pad_label(rt, &ne->e[e[0]]),
				  pad_label(rt, &ne->e[e[1]]), o->line);
			return;
		}
	}
	if (ne->g[e[0]] == ne->g[e[1]]) {
		return; // Joined, kept.
	}
	out[e[0]] = out[e[1]] = 1; // Joined by no other connection.
	for (int k = u + 1; k < end; k++) {
		int n2 = net_of_name(rt, st->w[k]);

		if (rt->b.net[n2].plane < 0 && !net_waits(rt, (size_t)n2) &&
		    net_in_scope(rt, (size_t)n2) && rt->pairs <= PAIR_DEEP) {
			rt->pairs++;
			(void)route_net(rt, n2, 0);
			rt->pairs--;
		}
	}
	if (spent(rt)) {
		return;
	}
	// Counted from here, the crossed nets' own connections told by
	// themselves.
	t0 = rt->steps;
	ka = pcb_pad_key(b, ne->e[e[0]].part, ne->e[e[0]].pad);
	kb = pcb_pad_key(b, ne->e[e[1]].part, ne->e[e[1]].pad);
	cn.w = pcb_pads_width(b, ne->net, ne->e[e[0]], ka, kb);
	cn.layer = pcb_on_layer(b, ne->net, ne->e[e[0]], ne->e[e[1]]);
	other = end < st->n   ? pcb_layer(b, st->w[st->n - 1]) :
		cn.layer == 0 ? (int)b->nlayer - 1 :
				0;
	for (int k = 0; k < 2; k++) {
		pcb_spot(b, &b->part[ne->e[e[k]].part], ne->e[e[k]].pad,
			 &sp[k]);
	}
	if (other < 0 || other == cn.layer ||
	    b->layer[other].kind != LAYER_SIGNAL) {
		pcb_error(b, st->line,
			  "hop: no other signal layer to cross on; name one: "
			  "on LAYER");
		ok = 0;
	}
	// The connection's way, through the tracks of the nets crossed.
	rt->thru = pcb_alloc(b->nnet + 1);
	memset(rt->thru, 0, b->nnet + 1);
	for (int k = u + 1; k < end; k++) {
		rt->thru[net_of_name(rt, st->w[k])] = 1;
	}
	ok = ok && hop_piece(rt, &cn, &sp[0], &sp[1], &way);
	if (ok && !hop_crossings(rt, &way, cn.layer, cs, clear, x)) {
		pcb_error(b, st->line,
			  "hop: the way from %s to %s crosses no track of %s "
			  "on %s; route the connection as any other",
			  pad_label(rt, &ne->e[e[0]]),
			  pad_label(rt, &ne->e[e[1]]), nets,
			  b->layer[cn.layer].name);
		ok = 0;
	} else if (!ok && other >= 0 && other != cn.layer &&
		   b->layer[other].kind == LAYER_SIGNAL) {
		const char *in = strstr(rt->stuck, "in the way: ");
		int n3 = in ? net_of_name(rt, in + strlen("in the way: ")) : -1;
		char more[STUCK_LEN / 2] = "";

		// The track of another net in the way: one hop crosses both.
		if (n3 >= 0 && n3 != ne->net && !rt->thru[n3]) {
			(void)snprintf(more, sizeof more,
				       "; a track of %s in the way: name it "
				       "too, hop ... under %s %s",
				       b->net[n3].name, nets, b->net[n3].name);
		}
		pcb_error(b, st->line,
			  "hop: %s to %s finds no way even across %s: %s%s",
			  pad_label(rt, &ne->e[e[0]]),
			  pad_label(rt, &ne->e[e[1]]), nets, rt->stuck, more);
	}
	free(rt->thru);
	rt->thru = NULL;
	for (int k = 0; ok && k < 2; k++) {
		double v[2];

		via[k] = sp[k];
		if (sp[k].layer < 0) {
			continue; // A hole is that end of the run.
		}
		if (!hop_via(rt, ne->net, &way, cs[k], k ? 1 : -1, clear[k], v,
			     who)) {
			pcb_error(b, st->line,
				  "hop: no room for the via on the side of %s "
				  "of the tracks of %s at %.3f %.3f; in the "
				  "way: %s",
				  pad_label(rt, &ne->e[e[k]]), nets, x[k][0],
				  x[k][1], who);
			ok = 0;
			break;
		}
		via[k].x = v[0];
		via[k].y = v[1];
		via[k].w = via[k].h = b->via_dia;
		via[k].shape = PAD_CIRCLE;
		via[k].layer = -1;
	}
	free(way.xy);
	if (ok) {
		struct conn co = cn;

		co.layer = other;
		ok = (sp[0].layer < 0 ||
		      hop_piece(rt, &cn, &sp[0], &via[0], &p[0])) &&
		     hop_piece(rt, &co, &via[0], &via[1], &p[1]) &&
		     (sp[1].layer < 0 ||
		      hop_piece(rt, &cn, &via[1], &sp[1], &p[2]));
		if (!ok) {
			pcb_error(b, st->line,
				  "hop: %s to %s by vias at %.3f %.3f and "
				  "%.3f %.3f finds no way: %s",
				  pad_label(rt, &ne->e[e[0]]),
				  pad_label(rt, &ne->e[e[1]]), via[0].x,
				  via[0].y, via[1].x, via[1].y, rt->stuck);
		}
	}
	if (ok) {
		int l = pcb_add_link(b, ne->net, ka, kb, cn.w);
		struct pcb_breach br;

		for (int k = 0; k < 3; k++) {
			struct pcb_track t = {
				ne->net, k == 1 ? other : cn.layer,
				l,	 cn.w,
				p[k].xy, p[k].n
			};

			if (!p[k].n) {
				continue;
			}
			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = t;
			p[k].xy = NULL;
		}
		for (int k = 0; k < 2; k++) {
			struct pcb_via v = {
				ne->net,  l,	      via[k].x,
				via[k].y, b->via_dia, b->via_drill
			};

			if (sp[k].layer >= 0) {
				b->via = pcb_grow(b->via, b->nvia,
						  sizeof *b->via);
				b->via[b->nvia++] = v;
			}
		}
		ok = pcb_link_legal(b, l, !alone(rt), &br);
		if (!ok) {
			tell_illegal(rt, &cn, ka, kb, &br);
			pcb_error(b, st->line, "hop: %s", rt->stuck);
			rip(rt, ne->net, l);
		} else {
			rt->made++;
			out[e[0]] = out[e[1]] = 0;
			groups(rt, ne);
			if (rt->all->verbose) {
				(void)fprintf(stderr,
					      "%s: %s to %s, hopping %s from "
					      "%.3f %.3f to %.3f %.3f\n",
					      b->net[ne->net].name,
					      pad_label(rt, &ne->e[e[0]]),
					      pad_label(rt, &ne->e[e[1]]), nets,
					      x[0][0], x[0][1], x[1][0],
					      x[1][1]);
			}
		}
	}
	for (int k = 0; k < 3; k++) {
		free(p[k].xy);
	}
	ne->lost += !ok;
	free(ka);
	free(kb);
	{
		char words[STUCK_LEN / 4] = "";

		for (int k = 0; k < st->n; k++) {
			size_t len = strlen(words);

			(void)snprintf(words + len, sizeof words - len, "%s%s",
				       k ? " " : "", st->w[k]);
		}
		note_slow(rt, ne->net, words, NULL, rt->steps - t0);
		rt->tried++;
		rt->tried_n += rt->steps - t0;
	}
}

// Whether the routing of the net of ne goes on: a fault ends a trial
// only.
static int goes_on(const struct router *rt, const struct net_ends *ne)
{
	return (!rt->trial || !ne->lost) && !rt->over;
}

// Joins each decoupling capacitor's pad of ne (pcb_decap_any) to the
// pin it decouples, of ne too, no farther than rule decap from it and
// apart from it yet, pad to pad first; one that finds no way is left to
// the nearest pairs, untold.
static void decap_joins(struct router *rt, struct net_ends *ne)
{
	for (size_t i = 0; goes_on(rt, ne) && i < ne->m; i++) {
		struct pcb_decap dc;
		struct conn cn = { ne->net, NAN, 0 };
		char *ka = NULL;
		char *kb = NULL;
		size_t j = 0;

		memset(&dc, 0, sizeof dc);
		if (!pcb_decap_any(&rt->b, ne->e[i].part, &dc) ||
		    dc.pad != ne->e[i].pad || dc.far > rt->b.decap) {
			continue;
		}
		while (j < ne->m && (ne->e[j].part != dc.pin.part ||
				     ne->e[j].pad != dc.pin.pad)) {
			j++;
		}
		if (j == ne->m || ne->g[i] == ne->g[j]) {
			continue;
		}
		ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
		kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
		cn.w = pcb_pads_width(&rt->b, ne->net, ne->e[i], ka, kb);
		cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
		free(ka);
		free(kb);
		if (connect(rt, &cn, &ne->e[i], &ne->e[j], NULL)) {
			groups(rt, ne);
		}
	}
}

// Joins the groups of the pads of ne, of a signal net, that are apart
// yet, the pads an area of the net joins taken as joined (ne zoned):
// each decoupling capacitor to its pin first (decap_joins), then
// the nearest pad not joined to the nearest joined, the pads out
// left out, as are those that find no way, which then join each other
// where they can (join_left).
static void free_pairs(struct router *rt, struct net_ends *ne,
		       unsigned char *out)
{
	size_t *left = pcb_alloc((ne->m + 1) * sizeof *left);
	char **why = (char **)pcb_alloc((ne->m + 1) * sizeof *why);
	size_t nleft = 0;
	size_t ij[2] = { 0, 0 };

	ne->zoned = 1;
	groups(rt, ne);
	decap_joins(rt, ne);
	while (goes_on(rt, ne) && nearest_pair(rt, ne, out, ij)) {
		ne->held = &why[ij[0]];
		out[ij[0]] = !join_to(rt, ne, ij[0], ij[1]);
		ne->held = NULL;
		if (out[ij[0]]) {
			left[nleft++] = ij[0];
		}
	}
	if (!rt->trial) {
		join_left(rt, ne, left, nleft, why);
	}
	for (size_t j = 0; j < ne->m; j++) {
		free(why[j]);
	}
	free((void *)why);
	free(left);
}

// Routes net n, once in a pass: joins its groups of pads by
// connections, with stmts those its forks name first, then those of its
// paths, widths and on statements of two pins (else they are made
// already, stmt_tracks), then that of a pair it is the second of, then
// the nearest pad not joined to the nearest joined; of a plane's net,
// those of its on and path statements alone.  A
// connection with no way is a fault (told_way) and the others are made
// all the same: a pad that found no way is left out, and the rest of
// the net is joined; then the pads left out join each other where they
// can, and a fault is told for each piece still apart (join_left); then
// each pass statement of the net the net routes whole without is
// named (pass_blocks).  Returns 0 if a connection
// found no way.
static int route_net(struct router *rt, int n, int stmts);

// Whether pass strip i of net n is in the way of what it found no way
// for: the net, its copper laid so far kept, joins whole without it,
// tried in a process of its own, on trial, so the round's copper stays.
static int pass_blocks(struct router *rt, int n, size_t i)
{
	pid_t pid = 0;
	int ws = 0;

	(void)fflush(stdout);
	(void)fflush(stderr);
	pid = fork();
	if (pid < 0) {
		return 1;
	}
	if (pid == 0) {
		rt->b.mute = 1;
		// On no layer: the strip is gone.
		rt->b.closed[i].layer = (int)rt->b.nlayer;
		rt->done[n] = 0;
		rt->trial = 1;
		_exit(route_net(rt, n, 1) ? 0 : 1);
	}
	return waitpid(pid, &ws, 0) == pid && WIFEXITED(ws) &&
	       WEXITSTATUS(ws) == 0;
}

static int route_net(struct router *rt, int n, int stmts)
{
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 0 };
	unsigned char *out = NULL;
	int plane = rt->b.net[n].plane >= 0;

	if (rt->done[n]) {
		return rt->done[n] == 1;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	out = pcb_alloc(ne.m + 1);
	groups(rt, &ne);
	ne.lost = stmts ? 0 : rt->slost[n];
	for (size_t i = 0;
	     stmts && goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (!strcmp(rt->b.stmt[i].w[0], "track")) {
			track_stmt(rt, &ne, &rt->b.stmt[i]);
		}
	}
	for (size_t i = 0;
	     stmts && goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (is_fork(rt, &rt->b.stmt[i], n)) {
			fork_net(rt, &ne, &rt->b.stmt[i]);
		}
	}
	// Of a plane's net, the tracks of its on and path statements alone.
	for (size_t i = 0; goes_on(rt, &ne) && i < rt->b.nstmt; i++) {
		if (!plane || !strcmp(rt->b.stmt[i].w[0], "on") ||
		    !strcmp(rt->b.stmt[i].w[0], "path")) {
			if (stmts) {
				path_net(rt, &ne, &rt->b.stmt[i]);
			}
			on_out(rt, &ne, &rt->b.stmt[i], out);
		}
	}
	for (size_t i = 0; goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (is_pair(rt, &rt->b.stmt[i], n)) {
			pair_net(rt, &ne, &rt->b.stmt[i], i);
		}
	}
	for (size_t i = 0; goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (hop_of(rt, &rt->b.stmt[i]) == n) {
			hop_net(rt, &ne, &rt->b.stmt[i], out);
		}
	}
	if (!plane) {
		free_pairs(rt, &ne, out);
	}
	for (size_t i = 0;
	     ne.lost && !rt->trial && !rt->over && i < rt->b.nclosed; i++) {
		const struct pcb_closed *c = &rt->b.closed[i];

		if (c->net == n && pass_blocks(rt, n, i)) {
			pcb_error(&rt->b, c->line,
				  "%s: the net finds no way with it", c->by);
		}
	}
	if (goes_on(rt, &ne)) {
		rt->done[n] = ne.lost ? 2 : 1;
	}
	free(ne.e);
	free(ne.g);
	free(out);
	return !ne.lost;
}

// The word of way i of the four.
static const char *way_name(int i)
{
	static const char *const w[] = { "right", "up", "left", "down" };

	return w[i];
}

static int way_word(const char *s)
{
	for (int i = 0; i < 4; i++) {
		if (!strcmp(s, way_name(i))) {
			return i;
		}
	}
	return -1;
}

// Adds a track like t (its net, connection, layer and width) along s.
static void add_track(struct router *rt, struct pcb_track t, struct pcb_seg s)
{
	t.n = 2;
	t.xy = pcb_alloc(4 * sizeof *t.xy);
	t.xy[0] = s.a.x;
	t.xy[1] = s.a.y;
	t.xy[2] = s.b.x;
	t.xy[3] = s.b.y;
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
}

// The neck of pad s of part q on its plane's layer, a track like t: out
// of the pad along its longer side, away from the middle of the part,
// past the clearance of the pour, so the pad joins its plane by the neck
// alone.
static void neck(struct router *rt, struct pcb_track t,
		 const struct pcb_part *q, const struct pcb_spot *s)
{
	int along_x = s->w >= s->h;
	double ox = s->x - q->x;
	double oy = s->y - q->y;
	double ux = 0;
	double uy = 0;
	double len =
		((along_x ? s->w : s->h) / 2) + rt->b.clearance + (2 * t.w);
	struct pcb_seg sg;

	if (along_x) {
		ux = ox < 0 ? -1 : 1;
	} else {
		uy = oy < 0 ? -1 : 1;
	}
	sg.a = (struct pcb_pt){ s->x, s->y };
	sg.b = (struct pcb_pt){ s->x + (ux * len), s->y + (uy * len) };
	t.layer = s->layer;
	add_track(rt, t, sg);
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: neck of %s (%s) on its plane\n",
			      rt->b.net[t.net].name, q->name, pcb_ref(q));
	}
}

// The part of a pad's key on net n, or -1; its pad in *pad, if pad.
static long part_of_key(const struct router *rt, int n, const char *key,
			size_t *pad)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		char *k = pcb_pad_key(&rt->b, rt->b.net[n].end[j].part,
				      rt->b.net[n].end[j].pad);
		int same = !strcmp(k, key);

		free(k);
		if (same) {
			if (pad) {
				*pad = rt->b.net[n].end[j].pad;
			}
			return (long)rt->b.net[n].end[j].part;
		}
	}
	return -1;
}

// Whether part q is a decoupling capacitor that stands at its supply pin
// (pcb_decap: no farther from it than its own length), the two on one
// layer and of a plane's net: they are joined by a track of their own.
// The capacitor's pad and the pin go to e.
static int decap_at_pin(const struct router *rt, size_t q, struct pcb_end e[2])
{
	struct pcb_decap dc;
	struct pcb_spot s;
	int lay = -1;

	memset(&dc, 0, sizeof dc);
	if (rt->b.part[q].outside || !pcb_decap(&rt->b, q, &dc) ||
	    dc.far > dc.len || rt->b.net[dc.net].plane < 0 ||
	    rt->b.part[dc.pin.part].outside) {
		return 0;
	}
	e[0].part = q;
	e[0].pad = dc.pad;
	e[1] = dc.pin;
	for (int k = 0; k < 2; k++) {
		pcb_spot(&rt->b, &rt->b.part[e[k].part], e[k].pad, &s);
		if (s.layer >= 0 && lay >= 0 && s.layer != lay) {
			return 0;
		}
		lay = s.layer >= 0 ? s.layer : lay;
	}
	return 1;
}

// Whether connection l is the track of a decoupling capacitor to its
// pin (decap_tracks): from the capacitor's pad to the pad of the pin.
// It is no way to the plane for either.
static int decap_link(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	struct pcb_end e[2];
	size_t pad = 0;
	long q = k->tee ? -1 : part_of_key(rt, k->net, k->a, &pad);
	char *pin = NULL;
	int same = 0;

	if (q < 0 || !decap_at_pin(rt, (size_t)q, e) || e[0].pad != pad) {
		return 0;
	}
	pin = pcb_pad_key(&rt->b, e[1].part, e[1].pad);
	same = !strcmp(pin, k->b);
	free(pin);
	return same;
}

// Whether connection l, of a plane's net, ends on a pad that has no
// via of its own, joined by the track of an on or path statement
// (pcb_on_table): then it is that pad's way to the plane, not its first
// pad's, whose via the pad shares.
static int to_viafree(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t pad = 0;
	long q = k->tee || rt->b.net[k->net].plane < 0 ?
			 -1 :
			 part_of_key(rt, k->net, k->b, &pad);

	return q >= 0 && rt->onfrom[q][pad] != NULL;
}

// Whether a connection of net n from pad key to its via, its plane or
// its net's copper is there; with decap, the track of a decoupling
// capacitor to its pin instead, which is no way to the plane.
static int has_link(const struct router *rt, int n, const char *key, int decap)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].a, key) &&
		    decap_link(rt, l) == decap && !to_viafree(rt, l)) {
			return 1;
		}
	}
	return 0;
}

// Whether pad key of net n, a pin, has the track of a decoupling
// capacitor to it, and the capacitor its own way to the plane.
static int decap_way(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].b, key) &&
		    decap_link(rt, l) && has_link(rt, n, rt->b.link[l].a, 0)) {
			return 1;
		}
	}
	return 0;
}

// Whether a decoupling capacitor of a block not routed here, placed,
// decouples pad e of net n: the round of its block joins them, and
// the capacitor's via is the pad's way to the plane.
static int decap_later(const struct router *rt, int n, const struct pcb_end *e)
{
	for (size_t q = 0; rt->scope && q < rt->b.npart; q++) {
		struct pcb_decap dc;

		if (rt->b.part[q].placed &&
		    !of_group(rt->b.part[q].name, rt->scope) &&
		    pcb_decap_any(&rt->b, q, &dc) && dc.net == n &&
		    dc.pin.part == e->part && dc.pin.pad == e->pad) {
			return 1;
		}
	}
	return 0;
}

// A pad of a plane net that wants a via: its end, its spot, its part,
// the width of its neck, the way the source says (-1 for none) and the
// distance it says (NAN for none); of via PIN at DX DY of PART, its
// statement, else NULL, and the place it says; whether its neck may be
// narrowed to pass straight (neck_narrow).
struct via_pad {
	const struct pcb_end *e;
	struct pcb_spot s;
	const struct pcb_part *q;
	double w;
	int want;
	int net;
	double dist;
	const struct pcb_stmt *at;
	struct pcb_pt pt;
	int narrow;
	int got; // The way its via was found, or -1.
	// Whether its neck keeps off the necks of its net too, not only
	// its other tracks (neck_ok).
	int apart;
	const struct pcb_stmt *bare; // Its statement via PIN, if so.
};

// Whether the pad of vp has a pin with a hole too, which needs no via.
static int holed(const struct via_pad *vp)
{
	const struct fp *f = vp->q->fp;

	for (size_t p = 0; p < f->npad; p++) {
		if (f->pad[p].hole &&
		    !strcmp(f->pad[p].name, f->pad[vp->e->pad].name)) {
			return 1;
		}
	}
	return 0;
}

// The way a via statement says the via of the pad of vp goes, or -1;
// its distance, if it says one, into vp->dist, else NAN; of via PIN at
// DX DY of PART, the statement into vp->at and its place into vp->pt.
static int via_way(const struct router *rt, struct via_pad *vp)
{
	int want = -1;

	vp->dist = NAN;
	vp->at = NULL;
	vp->bare = NULL;
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };

		if (pcb_is_via(st) && pcb_pin(&rt->b, st->w[1], &at) &&
		    at.part == vp->e->part &&
		    (pcb_one_pad(st->w[1]) ?
			     at.pad == vp->e->pad :
			     !strcmp(vp->q->fp->pad[at.pad].name,
				     vp->q->fp->pad[vp->e->pad].name))) {
			int exactly = pcb_via_point(&rt->b, st, &vp->pt);

			want = exactly || st->n < 3 ? -1 : way_word(st->w[2]);
			vp->dist = st->n == 4 ? pcb_via_dist(st) : NAN;
			vp->at = exactly ? st : NULL;
			vp->bare = st->n == 2 ? st : NULL;
		}
	}
	return want;
}

// Whether the neck from the pad of vp to a via at (x, y) keeps clear,
// and doubles no track of its net (pcb_side_by_side: a neck along the
// track of a capacitor to its pin, which the next run would make anew
// as copper laid twice).
// Whether neck t of the pad of vp runs along the line from that pad to
// another pad on its layer that a statement joins it to by a track laid
// after the vias (rt->line: on LAYER PIN PIN, path, via PIN by PIN2):
// the neck would double that track.
static int along_line(const struct router *rt, const struct via_pad *vp,
		      const struct pcb_track *t)
{
	const struct fp *f = vp->q->fp;

	for (size_t i = 0; i < 2 * rt->nline; i++) {
		struct pcb_end p = rt->line[i];
		struct pcb_end o = rt->line[i ^ 1U];
		struct pcb_spot sp;

		if (p.part != vp->e->part ||
		    strcmp(f->pad[p.pad].name, f->pad[vp->e->pad].name) != 0 ||
		    !rt->b.part[o.part].placed) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[o.part], o.pad, &sp);
		double xy[4] = { sp.x, sp.y, vp->s.x, vp->s.y };
		struct pcb_track u = { vp->net, vp->s.layer, -1, vp->w, xy, 2 };

		if (sp.layer == vp->s.layer && pcb_side_by_side(t, &u, NULL)) {
			return 1;
		}
	}
	return 0;
}

// Takes into rt->line the pair of a decoupling capacitor that stands
// at its supply pin (as decap_at_pin) and that pin, one of them a part
// of this round and the other outside it: the round round both lays
// their track, after this round's vias, so no neck here doubles it.
static void decap_lines(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		struct pcb_decap dc;
		struct pcb_spot s[2];
		const struct pcb_part *p = &rt->b.part[q];

		memset(&dc, 0, sizeof dc);
		if (!p->placed || !pcb_decap(&rt->b, q, &dc) ||
		    dc.far > dc.len || rt->b.net[dc.net].plane < 0 ||
		    !p->outside == !rt->b.part[dc.pin.part].outside) {
			continue;
		}
		pcb_spot(&rt->b, p, dc.pad, &s[0]);
		pcb_spot(&rt->b, &rt->b.part[dc.pin.part], dc.pin.pad, &s[1]);
		if (s[0].layer >= 0 && s[1].layer >= 0 &&
		    s[0].layer != s[1].layer) {
			continue;
		}
		rt->line[2 * rt->nline].part = q;
		rt->line[2 * rt->nline].pad = dc.pad;
		rt->line[(2 * rt->nline) + 1] = dc.pin;
		rt->nline++;
	}
}

// Takes into rt->line the pairs of pins joined by a track a statement
// lays from pad to pad after the vias: on LAYER PIN PIN, path (each pin
// and the next), via PIN by PIN2; rt->by the via PIN by PIN2; and the
// decoupling joins a round round lays (decap_lines).
static void stmt_lines(struct router *rt)
{
	size_t room = 1 + rt->b.npart;

	for (size_t i = 0; i < rt->b.nstmt; i++) {
		room += (size_t)rt->b.stmt[i].n;
	}
	rt->line = pcb_alloc(2 * room * sizeof *rt->line);
	rt->by = (const struct pcb_stmt **)pcb_alloc((rt->b.nstmt + 1) *
						     sizeof *rt->by);
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int by = pcb_is_via_by(st);
		int from = by ? 1 : 2;
		int step = by ? 2 : 1;

		if (by) {
			rt->by[rt->nby++] = st;
		} else if (!(!strcmp(st->w[0], "on") && st->n == 4) &&
			   !(!strcmp(st->w[0], "path") && st->n >= 4)) {
			continue;
		}
		for (int j = from; j + step < st->n; j += step) {
			struct pcb_end a = { 0, 0 };
			struct pcb_end c = { 0, 0 };

			if (pcb_pin(&rt->b, st->w[j], &a) &&
			    pcb_pin(&rt->b, st->w[j + step], &c)) {
				rt->line[2 * rt->nline] = a;
				rt->line[(2 * rt->nline) + 1] = c;
				rt->nline++;
			}
			if (by) {
				break;
			}
		}
	}
	decap_lines(rt);
}

// The neck of the pad of vp to a via at at, square out of the pad
// (pcb_neck_path), its jog by the pad or else by the via, into t, its
// corners at xy (room for 4); returns 0 if there is no such neck.
static int neck_track(const struct router *rt, const struct via_pad *vp,
		      const double at[2], int jog, double xy[8],
		      struct pcb_track *t)
{
	const double p[2] = { vp->s.x, vp->s.y };

	*t = (struct pcb_track){ vp->net, vp->s.layer, -1, vp->w, xy, 0 };
	t->n = pcb_neck_path(&vp->s, p, at, vp->w, rt->b.via_dia, jog, xy);
	return t->n > 0;
}

// Whether a neck t of the pad of vp keeps clear: each run keeps every
// rule of copper (pcb_piece_legal, the rule broken into br), and it
// doubles no track of its net (pcb_side_by_side: a neck along the
// track of a capacitor to its pin, which the next run would make anew
// as copper laid twice; the neck of another pad beside it, each square
// out of its pad, is none), nor a statement's (along_line); else 0,
// what is in the way into *who.
static int neck_ok(const struct router *rt, const struct via_pad *vp,
		   const struct pcb_track *t, const char **who,
		   struct pcb_breach *br)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];

		if (u->net == vp->net && u->layer == vp->s.layer &&
		    (vp->apart || !pcb_is_neck(&rt->b, u->link)) &&
		    pcb_side_by_side(t, u, NULL)) {
			*who = "a track of its own net, which it would double";
			return 0;
		}
	}
	if (along_line(rt, vp, t)) {
		*who = "the track a statement lays to another pin, which it "
		       "would double";
		return 0;
	}
	for (size_t j = 1; j < t->n; j++) {
		struct pcb_piece p = pcb_seg_piece(&rt->b, t, j);

		if (!pcb_piece_legal(&rt->b, &p, !alone(rt), br)) {
			*who = br->who;
			return 0;
		}
		for (size_t i = 0; i < rt->npend; i++) {
			const struct pcb_via *v = &rt->pend[i];
			struct pcb_piece o = pcb_via_piece(&rt->b, v);

			if (v->net != vp->net &&
			    (pcb_gap(&p, &o) < rt->b.clearance - PCB_SLACK ||
			     pcb_hole_gap(&rt->b, &p, &o) <
				     rt->b.holegap - PCB_SLACK)) {
				*who = "the via a statement places beside it";
				return 0;
			}
		}
	}
	return 1;
}

// Whether neck t of the pad of vp, one straight run that does not keep
// clear at its width, does narrowed (pcb(5) Widths): the widest of
// steps of NECK_STEP down from its width to rule track that keeps
// clear (neck_ok), into t->w.
static int neck_narrow(const struct router *rt, const struct via_pad *vp,
		       struct pcb_track *t)
{
	const char *by = NULL;
	struct pcb_breach br;
	double w = t->w;
	double lo = rt->b.track;
	int k0 = 0;
	int k1 = 0;

	if (t->n != 2 || lo >= w - NECK_STEP) {
		return 0;
	}
	// Steps above lo: k0 keeps clear, k1 does not.
	k1 = (int)floor(((w - lo) / NECK_STEP) + SAME);
	t->w = lo;
	if (!neck_ok(rt, vp, t, &by, &br)) {
		t->w = w;
		return 0;
	}
	while (k1 - k0 > 1) {
		int k = (k0 + k1) / 2;

		t->w = lo + (k * NECK_STEP);
		if (neck_ok(rt, vp, t, &by, &br)) {
			k0 = k;
		} else {
			k1 = k;
		}
	}
	t->w = lo + (k0 * NECK_STEP);
	return 1;
}

// Whether a neck of the pad of vp to a via at at keeps clear (neck_ok):
// of the shapes of neck_track, the first that does into t over xy, else
// with vp->narrow the straight one narrowed (neck_narrow); else 0, what
// is in the way of the first into *who, and br the rule it breaks (its
// rule NULL for none).
static int neck_shape(const struct router *rt, const struct via_pad *vp,
		      const double at[2], double xy[8], struct pcb_track *t,
		      const char **who, struct pcb_breach *br)
{
	static struct pcb_breach first;
	const char *by = NULL;

	*who = NULL;
	br->rule = NULL;
	for (int jog = 0; jog < 2; jog++) {
		if (!neck_track(rt, vp, at, jog, xy, t)) {
			continue;
		}
		first.rule = NULL;
		if (neck_ok(rt, vp, t, &by, &first)) {
			return 1;
		}
		if (!*who) {
			*who = by;
			*br = first;
		}
	}
	if (vp->narrow && neck_track(rt, vp, at, 0, xy, t) &&
	    neck_narrow(rt, vp, t)) {
		return 1;
	}
	if (!*who) {
		*who = "the pad's edge: no neck square out of the pad reaches "
		       "it";
	}
	return 0;
}

// Whether a neck of the pad of vp to a via at at keeps clear
// (neck_shape); else 0, what is in the way into *who.
static int neck_clear(const struct router *rt, const struct via_pad *vp,
		      const double at[2], const char **who)
{
	static struct pcb_breach br;
	double xy[8];
	struct pcb_track t;

	return neck_shape(rt, vp, at, xy, &t, who, &br);
}

// The score of the first place clear along the way d (0 right, 1 up, 2
// left, 3 down) from the pad of vp (out from the part rather than over it), its place into at;
// FAR if none is, and what is in the way at the first of them the via
// gap off the pad, where a designer looks first, copied into who (of
// PAD_LABEL_LEN, if not NULL: a label is a buffer the next overwrites).
// The places run VIA_TO - VIA_FROM long from the first the via gap off
// the pad's edge along the way, however large the pad (a D2PAK's tab),
// but never nearer its center than VIA_FROM.
static double via_along(const struct router *rt, const struct via_pad *vp,
			int d, double at[2], char *who)
{
	const struct pcb_spot *s = &vp->s;
	double a = d * PI / VIA_HALF;
	double ux = cos(a);
	double uy = sin(a);
	double ox = s->x - vp->q->x;
	double oy = s->y - vp->q->y;
	double out = 1;

	if (hypot(ox, oy) > TOUCH) {
		out = ((ux * ox) + (uy * oy)) / hypot(ox, oy);
	}
	int n = steps_below(VIA_TO - VIA_FROM, CELL);
	int k0 = 0;
	int told = 0;

	while (k0 < steps_below(VIA_PAD_MAX, CELL) &&
	       pcb_spot_dist(s, s->x + (ux * (VIA_FROM + (k0 * CELL))),
			     s->y + (uy * (VIA_FROM + (k0 * CELL)))) <
		       (rt->b.via_dia / 2) + rt->b.viagap - TOUCH) {
		k0++;
	}
	at[0] = s->x; // The pad's, should no place be tried.
	at[1] = s->y;
	for (int k = k0; k < k0 + n; k++) {
		double t = VIA_FROM + (k * CELL);
		struct disk_on v = { s->x + (ux * t), s->y + (uy * t),
				     rt->b.via_dia / 2, -1, vp->net };
		const char *by = "";

		at[0] = v.x;
		at[1] = v.y;
		if (free_at(rt, &v, &by) && neck_clear(rt, vp, at, &by)) {
			return t - (out * OUT_SHARE);
		}
		if (who && !told &&
		    pcb_spot_dist(s, v.x, v.y) > v.r + rt->b.viagap - TOUCH) {
			(void)snprintf(who, PAD_LABEL_LEN, "%s",
				       *by ? by : "the pad itself");
			told = 1;
		}
	}
	return FAR;
}

// Whether a straight neck from the pad of vp to a via at at keeps clear
// (neck_ok): the neck to a via a statement places where no square one
// reaches, the source's own (pcb_link_stated).
static int straight_neck(const struct router *rt, const struct via_pad *vp,
			 const double at[2])
{
	double xy[4] = { vp->s.x, vp->s.y, at[0], at[1] };
	struct pcb_track t = { vp->net, vp->s.layer, -1, vp->w, xy, 2 };
	struct pcb_breach br;
	const char *by = NULL;

	br.rule = NULL;
	return neck_ok(rt, vp, &t, &by, &br);
}

// Whether the via at (x, y) of the pad of vp, and its neck square out
// of the pad (neck_track), or with none clear straight from it
// (straight_neck), keep every rule (as free_at and neck_clear
// hold them);
// else 0, the rule broken, by how much and where into who, of
// PAD_LABEL_LEN.
static int via_here(const struct router *rt, const struct via_pad *vp,
		    const double at[2], char *who)
{
	struct pcb_breach br;
	struct pcb_seg dot = { { at[0], at[1] }, { at[0], at[1] } };
	struct pcb_piece v = pcb_new_piece(vp->net, -1, dot, rt->b.via_dia);
	double xy[8];
	struct pcb_track t;
	const char *by = "";
	char text[PAD_LABEL_LEN];

	memset(&br, 0, sizeof br);
	if (!pcb_piece_legal(&rt->b, &v, !alone(rt), &br)) {
		pcb_breach_text(&br, text, sizeof text);
		(void)snprintf(who, PAD_LABEL_LEN, "it %.1100s", text);
		return 0;
	}
	if (!neck_shape(rt, vp, at, xy, &t, &by, &br) &&
	    !straight_neck(rt, vp, at)) {
		if (br.rule) {
			pcb_breach_text(&br, text, sizeof text);
			(void)snprintf(who, PAD_LABEL_LEN, "it %.1100s", text);
		} else {
			(void)snprintf(who, PAD_LABEL_LEN, "%s", by);
		}
		return 0;
	}
	return 1;
}

// The place a via statement says for the via of the pad of vp, exactly
// (exact): at the distance it says out along its way, or at the point
// it says; into at.
static void exact_place(const struct via_pad *vp, double at[2])
{
	double a = vp->want * PI / VIA_HALF;

	if (vp->at) {
		at[0] = vp->pt.x;
		at[1] = vp->pt.y;
	} else {
		at[0] = vp->s.x + (cos(a) * vp->dist);
		at[1] = vp->s.y + (sin(a) * vp->dist);
	}
}

// Takes into rt->pend the via of the pad of vp at the place its
// statement says (exact_place).
static void pend_via(struct router *rt, const struct via_pad *vp)
{
	double at[2];

	exact_place(vp, at);
	rt->pend = pcb_grow(rt->pend, rt->npend, sizeof *rt->pend);
	rt->pend[rt->npend++] = (struct pcb_via){
		vp->net, -1, at[0], at[1], rt->b.via_dia, rt->b.via_drill
	};
}

// The place of the via of the pad of vp at the distance its via
// statement says, out along its way, or at the point it says, into at,
// if it is clear there; else 0, what is in the way there into who, of
// PAD_LABEL_LEN.
static int via_at(const struct router *rt, const struct via_pad *vp,
		  double at[2], char *who)
{
	struct disk_on v = { 0, 0, rt->b.via_dia / 2, -1, vp->net };
	const char *by = "";

	exact_place(vp, at);
	if (vp->at) {
		return via_here(rt, vp, at, who);
	}
	v.x = at[0];
	v.y = at[1];
	if (free_at(rt, &v, &by) && neck_clear(rt, vp, at, &by)) {
		return 1;
	}
	(void)snprintf(who, PAD_LABEL_LEN, "%s", *by ? by : "the pad itself");
	return 0;
}

// Whether the via statement of the pad of vp says where its via stands.
static int exact(const struct via_pad *vp)
{
	return vp->at || (vp->want >= 0 && isfinite(vp->dist));
}

static int pad_way(const struct via_pad *vp);

// The words of where the via of vp was looked for, the way (and the
// distance its statement says) of the pad, or the point it says, into
// buf of VIA_WHERE_LEN.
static const char *via_where(const struct via_pad *vp, char *buf)
{
	const char *way = way_name(vp->want >= 0 ? vp->want : pad_way(vp));

	if (vp->at) {
		(void)snprintf(buf, VIA_WHERE_LEN,
			       "at %.3f %.3f (%.20s %.20s "
			       "of the frame of %.40s)",
			       vp->pt.x, vp->pt.y, vp->at->w[3], vp->at->w[4],
			       vp->at->w[6]);
	} else if (exact(vp)) {
		(void)snprintf(buf, VIA_WHERE_LEN, "%s at %.3f mm of the pad",
			       way, vp->dist);
	} else {
		(void)snprintf(buf, VIA_WHERE_LEN, "%s of the pad", way);
	}
	return buf;
}

// Notes the way via PIN, saying none, found for the via of vp at at.
static void via_chosen(const struct router *rt, const struct via_pad *vp,
		       const double at[2])
{
	if (!vp->bare || vp->got < 0) {
		return;
	}
	(void)fflush(stdout);
	(void)fprintf(stderr,
		      "%s:%d: note: via %s: %s, its via %.3f mm from the "
		      "pad's center, the shortest neck that fits\n",
		      rt->b.file, vp->bare->line, vp->bare->w[1],
		      way_name(vp->got),
		      hypot(at[0] - vp->s.x, at[1] - vp->s.y));
}

// The words a fault of no room for the via of vp tries, into buf of
// VIA_TRY_LEN: of a via its statement places exactly, another place;
// else the ways (via PIN WAY) whose via fits, each measured from the
// pad's center, or that none does.
static const char *via_try(const struct router *rt, const struct via_pad *vp,
			   char *buf)
{
	size_t n = 0;

	if (vp->at) {
		return "try: via PIN at DX DY of PART, another point, or move "
		       "the part or what is in the way";
	}
	if (exact(vp)) {
		return "try: via PIN WAY DIST, another way or distance";
	}
	buf[0] = 0;
	for (int d = 0; d < VIA_WAYS; d++) {
		double here[2];

		if (d == vp->want ||
		    via_along(rt, vp, d, here, NULL) > NEAR_FAR) {
			continue;
		}
		n += (size_t)snprintf(
			buf + n, VIA_TRY_LEN - n, "%svia %s.%s %s (at %.3f mm)",
			n ? ", " : "the ways that fit: ", vp->q->name,
			vp->q->fp->pad[vp->e->pad].name, way_name(d),
			hypot(here[0] - vp->s.x, here[1] - vp->s.y));
		n = n < VIA_TRY_LEN ? n : VIA_TRY_LEN - 1;
	}
	return n ? buf :
		   "no way of the pad fits a via: move the part or what is "
		   "in the way";
}

// The way straight out of the pad of vp, of right, up, left and down,
// away from the middle of its part: along a long pad (pcb_pad_ends), a
// lead's; of any other, along x or y, as the pad stands farther out.
static int pad_way(const struct via_pad *vp)
{
	const struct pcb_spot *s = &vp->s;
	double e[2][2];
	double ox = s->x - vp->q->x;
	double oy = s->y - vp->q->y;
	int along_x = pcb_pad_ends(s, e) == 2 ? s->w > s->h :
						fabs(ox) >= fabs(oy);

	if (along_x) {
		return ox < 0 ? 2 : 0;
	}
	return oy < 0 ? 3 : 1;
}

// The place for the via of the pad of vp, into at: where its statement
// says exactly, its neck narrowed if it must be (via_at); else the
// nearest clear straight out of the pad (pad_way), or the way the
// source says; with no statement and none clear there, the best of the
// other ways along x and y (via_along), and no other.  Returns 0 if
// none is, what is in the way straight out (or the way the source says)
// into who, of PAD_LABEL_LEN.
static int via_spot_once(const struct router *rt, struct via_pad *vp,
			 double at[2], char *who)
{
	vp->narrow = exact(vp);
	vp->got = -1;
	if (vp->narrow) {
		return via_at(rt, vp, at, who);
	}
	int out = vp->want >= 0 ? vp->want : pad_way(vp);
	double best = via_along(rt, vp, out, at, who);

	vp->got = out;
	// Of no way said, the way of the shortest neck that fits, the first
	// of right, up, left, down if two tie; the pad's own way first.
	for (int d = 0;
	     vp->want < 0 && (best > NEAR_FAR || vp->bare) && d < VIA_WAYS;
	     d++) {
		double here[2];
		double score = d == out ? FAR :
					  via_along(rt, vp, d, here, NULL);

		if (score < best - TOUCH) {
			best = score;
			vp->got = d;
			at[0] = here[0];
			at[1] = here[1];
		}
	}
	return best <= NEAR_FAR;
}

// The place for the via of the pad of vp, as via_spot_once: but for
// one its statement places exactly, first one whose neck keeps off the
// necks of its net too (apart), else any.
static int via_spot(const struct router *rt, struct via_pad *vp, double at[2],
		    char *who)
{
	vp->apart = !exact(vp);
	if (vp->apart && via_spot_once(rt, vp, at, NULL)) {
		return 1;
	}
	vp->apart = 0;
	return via_spot_once(rt, vp, at, who);
}

// Takes the copper of the rounds round this one off the board (on 0)
// or puts it back (on 1).
static void outer_set(struct router *rt, int on)
{
	size_t k = 0;

	if (on) {
		for (size_t i = 0; i < rt->nouter_track; i++) {
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = rt->outer_track[i];
		}
		for (size_t i = 0; i < rt->nouter_via; i++) {
			rt->b.via = pcb_grow(rt->b.via, rt->b.nvia,
					     sizeof *rt->b.via);
			rt->b.via[rt->b.nvia++] = rt->outer_via[i];
		}
		rt->nouter_track = rt->nouter_via = 0;
		return;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == OUTER) {
			rt->outer_track = pcb_grow(rt->outer_track,
						   rt->nouter_track,
						   sizeof *rt->outer_track);
			rt->outer_track[rt->nouter_track++] = rt->b.track_[i];
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	k = 0;
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].link == OUTER) {
			rt->outer_via = pcb_grow(rt->outer_via, rt->nouter_via,
						 sizeof *rt->outer_via);
			rt->outer_via[rt->nouter_via++] = rt->b.via[i];
		} else {
			rt->b.via[k++] = rt->b.via[i];
		}
	}
	rt->b.nvia = k;
}

// Finds the place of the via of vp (via_spot); one its statement places
// exactly takes its place whatever copper of the rounds round this one
// is there, which their rounds then lay anew round it.
static int place_via(struct router *rt, struct via_pad *vp, double at[2],
		     char *who)
{
	int ok = 0;

	if (!exact(vp)) {
		return via_spot(rt, vp, at, who);
	}
	outer_set(rt, 0);
	ok = via_spot(rt, vp, at, who);
	outer_set(rt, 1);
	return ok;
}

// Adds the via at to the pad of vp, of key, on a neck track, narrowed
// if it must be (neck_shape) to a via its statement places exactly.
static void add_via(struct router *rt, const struct via_pad *vp,
		    const char *key, const double at[2])
{
	int n = vp->net;
	int l = pcb_add_link(&rt->b, n, key, "via", vp->w);
	struct pcb_via v = {
		n, l, at[0], at[1], rt->b.via_dia, rt->b.via_drill
	};
	struct via_pad np = *vp;
	struct pcb_track t;
	double xy[8];

	rt->b.via = pcb_grow(rt->b.via, rt->b.nvia, sizeof *rt->b.via);
	rt->b.via[rt->b.nvia++] = v;
	const char *by = NULL;
	struct pcb_breach br;

	np.narrow = exact(vp);
	if (!neck_shape(rt, &np, at, xy, &t, &by, &br)) {
		// None square is clear (via_here holds the via a statement
		// places): straight, the source's own (pcb_link_stated).
		t = (struct pcb_track){ n, vp->s.layer, l, vp->w, xy, 2 };
		xy[0] = vp->s.x;
		xy[1] = vp->s.y;
		xy[2] = at[0];
		xy[3] = at[1];
	}
	rt->b.link[l].w = t.w;
	t.link = l;
	t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
	memcpy(t.xy, xy, 2 * t.n * sizeof *t.xy);
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: via of %s.%s (%s) at %.3f %.3f\n",
			      rt->b.net[n].name, vp->q->name,
			      vp->q->fp->pad[vp->e->pad].name, pcb_ref(vp->q),
			      at[0], at[1]);
	}
}

// The via of the pad of key of net n, of its own connection to it, or
// NULL.
static const struct pcb_via *own_via(const struct router *rt, int n,
				     const char *key)
{
	for (size_t i = 0; i < rt->b.nvia; i++) {
		long l = rt->b.via[i].link;

		if (l >= 0 && rt->b.link[l].net == n &&
		    !strcmp(rt->b.link[l].a, key) &&
		    !strcmp(rt->b.link[l].b, "via")) {
			return &rt->b.via[i];
		}
	}
	return NULL;
}

// Where a track of the connection cn ends for pad e, into s: the pad,
// on the layer of cn or a hole; else the via of the pad, as a round pad
// of every layer: the one it has, or one made now by the rule of a
// plane's via (via_spot), on its neck (pcb_neck_width).  Returns 0 if the
// via finds no room, and why says so as the fault of a plane's pad
// does, into why of STUCK_LEN / 2.
static int end_spot(struct router *rt, const struct conn *cn,
		    const struct pcb_end *e, struct pcb_spot *s, char *why)
{
	int n = cn->net;
	struct via_pad vp;
	const struct pcb_via *v = NULL;
	char *pkey = NULL;
	double at[2] = { 0, 0 };
	int ok = 1;

	vp.e = e;
	vp.q = &rt->b.part[e->part];
	vp.net = n;
	vp.narrow = 0;
	vp.apart = 0;
	pcb_spot(&rt->b, vp.q, e->pad, &vp.s);
	*s = vp.s;
	if (vp.s.layer < 0 || vp.s.layer == cn->layer) {
		return 1;
	}
	pkey = pcb_pad_key(&rt->b, e->part, e->pad);
	v = own_via(rt, n, pkey);
	if (v) {
		at[0] = v->x;
		at[1] = v->y;
	} else {
		char who[PAD_LABEL_LEN] = "";

		vp.w = pcb_neck_width(&rt->b, e->part, e->pad, n);
		vp.want = via_way(rt, &vp);
		ok = place_via(rt, &vp, at, who);
		if (ok) {
			add_via(rt, &vp, pkey, at);
		} else {
			char where[VIA_WHERE_LEN];
			char try[VIA_TRY_LEN];

			(void)snprintf(why, STUCK_LEN / 2,
				       "no room for the via of %s.%s (%s), not "
				       "on that layer; in the way %s: %s; %s",
				       vp.q->name, vp.q->fp->pad[e->pad].name,
				       pcb_ref(vp.q), via_where(&vp, where),
				       who, via_try(rt, &vp, try));
		}
	}
	free(pkey);
	s->x = at[0];
	s->y = at[1];
	s->w = s->h = rt->b.via_dia;
	s->shape = PAD_CIRCLE;
	s->layer = -1;
	return ok;
}

// Tells each via and each plated hole of a plane's net that stands in
// no region of the plane, and so joins nothing there; but for a pad
// that the track of an on statement joins (pcb_on_table).
static void region_faults(struct router *rt)
{
	for (size_t i = 0; !rt->scope && i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		const char *net = rt->b.net[v->net].name;
		size_t k = 0;
		long q = v->link < 0 ? -1 :
				       part_of_key(rt, v->net,
						   rt->b.link[v->link].a, &k);

		if (q < 0 || rt->b.net[v->net].plane < 0 || rt->onfrom[q][k] ||
		    pcb_region_at(&rt->b, v->net, -1, v->x, v->y,
				  (v->dia / 2) - SNAP)) {
			continue;
		}
		pcb_error(&rt->b, 0,
			  "net %s: the via of %s.%s (%s) at %.3f %.3f stands "
			  "in no region of its plane; name a thing there in a "
			  "statement layer NAME plane %s over THING..., turn "
			  "the via (via PIN WAY), or join the pin by a track "
			  "to one that has a region: on LAYER PIN PIN",
			  net, rt->b.part[q].name,
			  rt->b.part[q].fp->pad[k].name,
			  pcb_ref(&rt->b.part[q]), v->x, v->y, net);
	}
	for (size_t q = 0; !rt->scope && q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			int n = rt->padnet[q][k];
			struct pcb_spot sp;

			pcb_spot(&rt->b, p, k, &sp);
			if (n < 0 || rt->b.net[n].plane < 0 || sp.layer >= 0 ||
			    rt->onfrom[q][k] ||
			    pcb_region_at(&rt->b, n, -1, sp.x, sp.y,
					  (sp.w / 2) - SNAP)) {
				continue;
			}
			pcb_error(&rt->b, 0,
				  "net %s: the hole of %s.%s (%s) at %.3f %.3f "
				  "stands in no region of its plane; name its "
				  "part in a statement layer NAME plane %s "
				  "over THING..., or join the pin by a track "
				  "to one that has a region: on LAYER PIN PIN",
				  rt->b.net[n].name, p->name,
				  p->fp->pad[k].name, pcb_ref(p), sp.x, sp.y,
				  rt->b.net[n].name);
		}
	}
}

// Whether a track w wide may end on pad key of net n, or on the copper
// of its connection: not on the pad of a small part of two pins on a
// plane whose other pad is on none, if wider than that pad's neck
// (pcbcheck(1): the pads heat alike).
static int heats_alike(const struct router *rt, int n, const char *key,
		       double w)
{
	size_t k = 0;
	long q = part_of_key(rt, n, key, &k);
	int o = q >= 0 ? pcb_net_of(&rt->b, (size_t)q, 1 - k) : -1;

	return q < 0 || !pcb_small_two_pin(&rt->b.part[q]) || o < 0 ||
	       rt->b.net[o].plane >= 0 ||
	       w <= pcb_neck_width(&rt->b, (size_t)q, k, n) + SNAP;
}

// Joins the pad of vp, of key, on its layer, by a track as wide as its
// neck, to the nearest copper of its net that reaches the plane: a pad
// with a via or a hole, or the copper of a via's connection, as a
// connection to the copper of a net is routed (connect_to); returns 0
// if there is none, or no way to it.
static int join_plane(struct router *rt, const struct via_pad *vp,
		      const char *key)
{
	int n = vp->net;
	struct aims am = { NULL, 0, 0, vp->e };
	struct conn cn = { n, vp->w, vp->s.layer };
	int ok = 0;

	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];
		struct aim a = new_aim(AIM_PAD, -1);
		char *k = NULL;

		// A part of another block the round sees is an obstacle,
		// never joined.
		if (!rt->b.part[e->part].placed ||
		    rt->b.part[e->part].outside == PCB_FOREIGN_PART) {
			continue;
		}
		k = pcb_pad_key(&rt->b, e->part, e->pad);
		a.e = *e;
		pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &a.s);
		if (strcmp(k, key) != 0 && heats_alike(rt, n, k, cn.w) &&
		    (a.s.layer < 0 ||
		     (a.s.layer == cn.layer && has_link(rt, n, k, 0)))) {
			add_aim(&am, a);
		}
		free(k);
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !decap_link(rt, l) &&
		    heats_alike(rt, n, rt->b.link[l].a, cn.w)) {
			link_aims(rt, (long)l, &am, cn.layer);
		}
	}
	if (am.n) {
		ok = connect_to(rt, &cn, vp->e, &am);
	}
	free(am.a);
	return ok;
}

static long top_block_of(const struct router *rt, const char *name);

// Whether pad key of net n, of part q, is a pad of a block inside the
// round whose section did not join it to its plane: its via is the
// block's, so the round makes none for it.  A block's pad its section
// joined, whose copper the round dropped (it breaks a rule here), is
// joined anew.
static int blocks_pad(const struct router *rt, int n, const char *key,
		      const struct pcb_part *q)
{
	long s = top_block_of(rt, q->name);
	const char *t = NULL;
	size_t kn = strlen(key);
	size_t nn = strlen(rt->b.net[n].name);

	if (s < 0 || (rt->scope && !strcmp(rt->b.stmt[s].w[1], rt->scope))) {
		return 0;
	}
	t = pcb_section(&rt->b, rt->b.stmt[s].w[1]);
	while (t && *t) {
		const char *nl = strchr(t, '\n');

		if (!strncmp(t, "link ", 5) &&
		    !strncmp(t + 5, rt->b.net[n].name, nn) &&
		    t[5 + nn] == ' ' && !strncmp(t + 6 + nn, key, kn) &&
		    t[6 + nn + kn] == ' ') {
			return 0;
		}
		t = nl ? nl + 1 : NULL;
	}
	return 1;
}

static int pin_on_plane(const struct router *rt, int n, struct pcb_end p);

// Whether pad key of net n has its via: a connection of it to one.
static int has_via_link(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].a, key) &&
		    !strcmp(rt->b.link[l].b, "via")) {
			return 1;
		}
	}
	return 0;
}

// The step, in mm, a neck is walked in for pads it crosses.
#define CROSS_STEP 0.01

// The first other pad of the net of vp on its layer that its neck to a
// via at at crosses: its index in the net's ends, or -1.
static long crossed_pad(const struct router *rt, const struct via_pad *vp,
			const double at[2])
{
	int n = vp->net;
	double dx = at[0] - vp->s.x;
	double dy = at[1] - vp->s.y;
	int k = steps_upto(hypot(dx, dy), CROSS_STEP);

	for (int i = 1; i <= k; i++) {
		double t = (double)i / k;
		double x = vp->s.x + (t * dx);
		double y = vp->s.y + (t * dy);

		for (size_t j = 0; j < rt->b.net[n].nend; j++) {
			const struct pcb_end *e = &rt->b.net[n].end[j];
			const struct pcb_part *q = &rt->b.part[e->part];
			struct pcb_spot s;

			if ((e->part == vp->e->part && e->pad == vp->e->pad) ||
			    !q->placed || q->outside) {
				continue;
			}
			pcb_spot(&rt->b, q, e->pad, &s);
			if (s.layer == vp->s.layer &&
			    pcb_spot_dist(&s, x, y) <= 0) {
				return (long)j;
			}
		}
	}
	return -1;
}

// Joins the pad of vp (key) to pad j of its net, which has its via, in
// the stead of a via of its own: a run straight on along the axis
// toward that pad, to the line through its middle, then within it to
// its middle.  Not where the track breaks a rule.  Returns whether it
// did.
static int join_pad(struct router *rt, const struct via_pad *vp,
		    const char *key, long j)
{
	int n = vp->net;
	const struct pcb_end *e = &rt->b.net[n].end[j];
	struct pcb_spot s;
	struct conn cn = { n, vp->w, vp->s.layer };
	struct path all = { NULL, 0 };
	char *kb = pcb_pad_key(&rt->b, e->part, e->pad);
	int alx = 0;
	int l = -1;

	if (!has_via_link(rt, n, kb)) {
		free(kb);
		return 0;
	}
	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &s);
	alx = fabs(s.x - vp->s.x) >= fabs(s.y - vp->s.y);
	all.xy = pcb_alloc(6 * sizeof *all.xy);
	all.xy[0] = vp->s.x;
	all.xy[1] = vp->s.y;
	all.xy[2] = alx ? s.x : vp->s.x;
	all.xy[3] = alx ? vp->s.y : s.y;
	all.xy[4] = s.x;
	all.xy[5] = s.y;
	all.n = hypot(all.xy[4] - all.xy[2], all.xy[5] - all.xy[3]) < SAME ? 2 :
									     3;
	l = add_link_track(rt, &cn, key, kb, all);
	free(kb);
	return l >= 0;
}

// Gives pad e of plane net n its via, or on the plane's own layer its
// neck if it needs one; with no room for the via, if join, joins it to
// its net's copper that has one (join_plane).  Returns 0 if it finds
// neither, which with join is a fault naming what is in the way.
static int pad_via(struct router *rt, int n, const struct pcb_end *e, int join)
{
	struct via_pad vp;
	char *pkey = NULL;
	int ok = 1;
	// Of an area's net: a via its statement asks for, joining no other
	// copper in its stead.
	int area = rt->b.net[n].plane < 0;

	vp.e = e;
	vp.q = &rt->b.part[e->part];
	vp.net = n;
	vp.narrow = 0;
	vp.apart = 0;
	if (!vp.q->placed || vp.q->outside) {
		return 1;
	}
	pcb_spot(&rt->b, vp.q, e->pad, &vp.s);
	if (vp.s.layer < 0 || rt->onfrom[e->part][e->pad]) {
		// A hole is on the plane already; the first pin of an on
		// statement is joined by its track.
		return 1;
	}
	pkey = pcb_pad_key(&rt->b, e->part, e->pad);
	vp.w = pcb_neck_width(&rt->b, e->part, e->pad, n);
	// A stitch via is the round's own, at a block's pad too: the round
	// joins the pad to its area.
	if ((area ? has_via_link(rt, n, pkey) : has_link(rt, n, pkey, 0)) ||
	    (!rt->stitching && blocks_pad(rt, n, pkey, vp.q))) {
		free(pkey);
		return 1; // Kept, or a block's.
	}
	if (rt->stitching) {
		join = 0;
	}
	if (!rt->stitching &&
	    pcb_region_at(&rt->b, n, vp.s.layer, vp.s.x, vp.s.y, 0)) {
		if (pcb_relieved(&rt->b, e->part, e->pad)) {
			struct pcb_track t = { 0 };

			t.net = n;
			t.link = pcb_add_link(&rt->b, n, pkey, "plane", vp.w);
			t.w = vp.w;
			neck(rt, t, vp.q, &vp.s);
		}
	} else if (!holed(&vp)) {
		char who[PAD_LABEL_LEN] = "";
		double at[2] = { 0, 0 };

		vp.want = via_way(rt, &vp);
		if (rt->exact_only != exact(&vp)) {
			// Its pass is the other.
			free(pkey);
			return 1;
		}
		if (rt->collect) {
			pend_via(rt, &vp);
			free(pkey);
			return 1;
		}
		// A neck over a pad of its net ends there (vias): in the
		// second sweep at the pad it waited for, which has its via by
		// then, if it joins it.
		long over = area || vp.at || vp.bare ? -1 : rt->cross_to;

		if (over >= 0 && join_pad(rt, &vp, pkey, over)) {
			free(pkey);
			return 1;
		}
		if (place_via(rt, &vp, at, who)) {
			over = area || vp.at || vp.bare ?
				       -1 :
				       crossed_pad(rt, &vp, at);
			if (over >= 0 && join_pad(rt, &vp, pkey, over)) {
				free(pkey);
				return 1;
			}
			if (over >= 0 && rt->wait_crossed) {
				rt->crossed = over;
				free(pkey);
				return 1;
			}
			add_via(rt, &vp, pkey, at);
			via_chosen(rt, &vp, at);
		} else if (exact(&vp)) {
			ok = 0; // The place its statement says, or none.
		} else if (area) {
			ok = 0;
		} else if (has_link(rt, n, pkey, 1) ||
			   (join && (decap_way(rt, n, pkey) ||
				     decap_later(rt, n, e)))) {
			// The track of a capacitor to its pin is the way of
			// the one of them with no room.
			ok = 1;
		} else if (pin_on_plane(rt, n, *e)) {
			// Another pad of its pin reaches the plane, joined to
			// it inside the part.
			ok = 1;
		} else if (!join) {
			ok = 0;
		} else if (!join_plane(rt, &vp, pkey)) {
			ok = 0;
		}
		// A via at the point its statement says is told in either
		// pass, once: it joins no copper in its place.
		if (!ok && vp.at) {
			size_t si = (size_t)(vp.at - rt->b.stmt);

			join = !rt->told[si];
			rt->told[si] = 1;
		}
		if (!ok && join) {
			char where[VIA_WHERE_LEN];
			char try[VIA_TRY_LEN];

			pcb_error(&rt->b, 0,
				  "net %s: no room for the via of %s.%s (%s); "
				  "in the way %s: %s; %s",
				  rt->b.net[n].name, vp.q->name,
				  vp.q->fp->pad[e->pad].name, pcb_ref(vp.q),
				  via_where(&vp, where), who,
				  via_try(rt, &vp, try));
		}
	}
	free(pkey);
	return ok;
}

// Whether a via statement names the pin of pad e (via_way's test).
static int via_stated(const struct router *rt, const struct pcb_end *e)
{
	const struct fp *f = rt->b.part[e->part].fp;

	for (size_t i = 0; f && i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };

		if (pcb_is_via(st) && pcb_pin(&rt->b, st->w[1], &at) &&
		    at.part == e->part &&
		    (pcb_one_pad(st->w[1]) ? at.pad == e->pad :
					     !strcmp(f->pad[at.pad].name,
						     f->pad[e->pad].name))) {
			return 1;
		}
	}
	return 0;
}

static int named(char **list, size_t n, const char *name);

// Whether pad e of area net n found no way in a try before (across)
// and the box of an area of its net on another layer holds it (its pour
// tells whether the via joins it): it is given a via
// of its own (area_vias).
static int stitched(const struct router *rt, int n, const struct pcb_end *e)
{
	const struct pcb_part *q = &rt->b.part[e->part];
	char name[PAD_LABEL_LEN];
	struct pcb_spot sp;
	int found = 0;

	if (!q->fp || q->outside) {
		return 0;
	}
	(void)snprintf(name, sizeof name, "%s.%s", q->name,
		       q->fp->pad[e->pad].name);
	if (!named(rt->all->stitch, rt->all->nstitch, name)) {
		return 0;
	}
	pcb_spot(&rt->b, q, e->pad, &sp);
	for (size_t l = 0; !found && sp.layer >= 0 && l < rt->b.nregion; l++) {
		const struct pcb_region *r = &rt->b.region[l];

		found = r->area && r->net == n && r->layer != sp.layer &&
			sp.x >= r->box[0] && sp.x <= r->box[2] &&
			sp.y >= r->box[1] && sp.y <= r->box[3];
	}
	return found;
}

// Gives each pad of net n, of no plane but of an area, that a via
// statement names its via, on a neck, as pad_via gives a plane pad's:
// the via joins the net's areas on the other layers.
static void area_vias(struct router *rt, int n, int join)
{
	for (size_t j = 0; j < rt->b.net[n].nend && !spent(rt); j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];

		if (!rt->b.part[e->part].placed) {
			continue;
		}
		if (via_stated(rt, e)) {
			pad_via(rt, n, e, join);
		} else if (!rt->collect && stitched(rt, n, e)) {
			char *pkey = pcb_pad_key(&rt->b, e->part, e->pad);
			int had = has_via_link(rt, n, pkey);

			rt->stitching = 1;
			(void)pad_via(rt, n, e, 0);
			rt->stitching = 0;
			if (!had && has_via_link(rt, n, pkey) && !rt->b.mute) {
				(void)fprintf(stderr,
					      "%s: note: net %s: %s found no "
					      "way on its own layer, and a via "
					      "of its own joins it to its area "
					      "on another\n",
					      rt->b.file, rt->b.net[n].name,
					      pad_label(rt, e));
			}
			free(pkey);
		}
	}
}

// Gives each pad of plane net n a via, on a neck track: the nearest
// place clear of all else, the via gap from the pads of its net and the
// mask web from every opening, out the way the source says or, else,
// straight out of the pad, another way only with no place clear there
// (via_spot); with join, a pad with no room for
// one joins its net's copper that has one.  A pad on its plane's own
// layer needs none: it is in the pour, or, a pad of a small part of two
// pins, joined to it by a neck.
static void vias(struct router *rt, int n, int join)
{
	long *wait = pcb_alloc((2 * rt->b.net[n].nend + 1) * sizeof *wait);
	size_t nwait = 0;

	// A pad whose neck crosses a pad of its net with no via yet waits
	// for the second sweep: by then that pad has its via, or it gets
	// one of its own.
	for (int sweep = 0; sweep < 2; sweep++) {
		size_t m = sweep ? nwait : rt->b.net[n].nend;

		rt->wait_crossed = !sweep;
		for (size_t i = 0; i < m && !spent(rt); i++) {
			size_t j = sweep ? (size_t)wait[2 * i] : i;
			const struct pcb_end *e = &rt->b.net[n].end[j];
			char la[PAD_LABEL_LEN];
			unsigned long t = rt->steps;

			rt->crossed = -1;
			rt->cross_to = sweep ? wait[(2 * i) + 1] : -1;
			pad_via(rt, n, e, join);
			if (rt->crossed >= 0) {
				wait[2 * nwait] = (long)j;
				wait[(2 * nwait) + 1] = rt->crossed;
				nwait++;
			}
			(void)snprintf(la, sizeof la, "%s",
				       rt->b.part[e->part].placed ?
					       pad_label(rt, e) :
					       "");
			note_slow(rt, n, la, "its via", rt->steps - t);
		}
	}
	rt->wait_crossed = 0;
	rt->crossed = -1;
	rt->cross_to = -1;
	free(wait);
}

// Whether a pad of the pin of p, of plane net n, reaches its plane
// itself: a hole, a pad in the pour, or a pad with a via of its own; the
// pads of one pin join inside the part (pcbfp(5)), so PIN/N reaches it
// by any pad of its pin.  A pin of a part not placed, or of another
// block, is not told.
static int pin_on_plane(const struct router *rt, int n, struct pcb_end p)
{
	const struct pcb_part *q = &rt->b.part[p.part];
	int on = 0;

	if (!q->placed || q->outside) {
		return 1;
	}
	for (size_t k = 0; !on && k < q->fp->npad; k++) {
		struct pcb_spot sp;
		char *pkey = NULL;

		if (strcmp(q->fp->pad[k].name, q->fp->pad[p.pad].name) != 0) {
			continue;
		}
		pcb_spot(&rt->b, q, k, &sp);
		pkey = pcb_pad_key(&rt->b, p.part, k);
		on = sp.layer < 0 || own_via(rt, n, pkey) ||
		     blocks_pad(rt, n, pkey, q) ||
		     pcb_region_at(&rt->b, n, sp.layer, sp.x, sp.y, 0);
		free(pkey);
	}
	return on;
}

// Tells each via PIN by PIN2 whose PIN2 ends with no via to the plane:
// PIN then has none either.
static void by_faults(struct router *rt)
{
	for (size_t i = 0; i < rt->nby; i++) {
		const struct pcb_stmt *st = rt->by[i];
		struct pcb_end p = { 0, 0 };
		int n = -1;

		if (!pcb_pin(&rt->b, st->w[3], &p)) {
			continue;
		}
		n = pcb_net_of(&rt->b, p.part, p.pad);
		if (n < 0 || rt->b.net[n].plane < 0 || pin_on_plane(rt, n, p)) {
			continue;
		}
		pcb_error(&rt->b, st->line,
			  "via %s by %s: %s has no via to the plane; give it "
			  "one (via %s WAY) or name a pin that has one",
			  st->w[1], st->w[3], st->w[3], st->w[3]);
	}
}

// Takes the copper of connection l off the board, or, l -1, the copper
// of net n of no connection; a connection taken off is of no net.
static void rip(struct router *rt, int n, long l)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].net == n && rt->b.track_[i].link == l) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	pcb_index_stale(&rt->b);
	k = 0;
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].net != n || rt->b.via[i].link != l) {
			rt->b.via[k++] = rt->b.via[i];
		}
	}
	rt->b.nvia = k;
	if (l >= 0) {
		rt->b.link[l].net = -1;
	}
	rt->zripped = rt->zneed != NULL;
}

// The line of a pad by its key among lines (the layout's, or the pads'
// as they stand), or NULL.
static const char *pad_line(char **lines, size_t n, const char *key)
{
	size_t len = strlen(key);

	for (size_t i = 0; i < n; i++) {
		if (!strncmp(lines[i], key, len) && lines[i][len] == ' ') {
			return lines[i];
		}
	}
	return NULL;
}

// Whether the vias of connection l, of a plane's net, each stand in a
// region of the plane still; the via of a pad that the track of an on
// statement joins need not.
static int link_in_region(const struct router *rt, long l)
{
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		size_t k = 0;
		long q = v->link == l ?
				 part_of_key(rt, v->net, rt->b.link[l].a, &k) :
				 -1;

		if (q >= 0 && rt->b.net[v->net].plane >= 0 &&
		    !rt->onfrom[q][k] &&
		    !pcb_region_at(&rt->b, v->net, -1, v->x, v->y,
				   (v->dia / 2) - SNAP)) {
			return 0;
		}
	}
	return 1;
}

// Whether connection l, a neck, is laid narrower than its width w as it
// may be (pcb_neck_narrowed), as wide as its connection says.
static int kept_narrowed(const struct router *rt, long l, double w)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link == l) {
			return fabs(t->w - rt->b.link[l].w) < SAME &&
			       pcb_neck_narrowed(&rt->b, t, w, !alone(rt));
		}
	}
	return 0;
}

// Whether connection l of net n may be kept: its pads where they stood
// (now, as the layout tells them) and its width what the statements give
// now, of a neck or narrowed as it may be (kept_narrowed).
static int keep_link(struct router *rt, long l, char **now, size_t nnow)
{
	const struct pcb_link *k = &rt->b.link[l];
	int n = k->net;
	int to_pad = !pcb_is_neck(&rt->b, l);
	const char *a0 = pad_line(rt->b.netpad[n], rt->b.nnetpad[n], k->a);
	const char *a1 = pad_line(now, nnow, k->a);
	size_t pad = 0;
	long q = part_of_key(rt, n, k->a, &pad);
	struct pcb_end e = { 0, 0 };
	double w = NAN;

	if (!a0 || !a1 || strcmp(a0, a1) != 0 || q < 0) {
		return 0;
	}
	if (to_pad) {
		const char *b0 =
			pad_line(rt->b.netpad[n], rt->b.nnetpad[n], k->b);
		const char *b1 = pad_line(now, nnow, k->b);

		if (!b0 || !b1 || strcmp(b0, b1) != 0) {
			return 0;
		}
	}
	e.part = (size_t)q;
	e.pad = pad;
	w = to_pad ? pcb_pads_width(&rt->b, n, e, k->a, k->b) :
		     pcb_neck_width(&rt->b, e.part, e.pad, n);
	return fabs(w - k->w) < SAME || (!to_pad && kept_narrowed(rt, l, w));
}

// The size of a net, to order them: its pads and their spread.
static double size_of(const struct router *rt, int n)
{
	double x0 = BIG;
	double y0 = BIG;
	double x1 = -BIG;
	double y1 = -BIG;

	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		struct pcb_spot s;

		pcb_spot(&rt->b, &rt->b.part[rt->b.net[n].end[j].part],
			 rt->b.net[n].end[j].pad, &s);
		x0 = fmin(x0, s.x);
		y0 = fmin(y0, s.y);
		x1 = fmax(x1, s.x);
		y1 = fmax(y1, s.y);
	}
	return (x1 - x0) + (y1 - y0) + (double)rt->b.net[n].nend;
}

// Whether block statement s is in scope and held by no other block.
static int top_block(const struct router *rt, size_t s)
{
	const struct pcb_stmt *st = &rt->b.stmt[s];

	if (st->n != 2 || strcmp(st->w[0], "block") != 0 ||
	    (rt->scope && !of_group(st->w[1], rt->scope))) {
		return 0;
	}
	for (size_t o = 0; o < rt->b.nstmt; o++) {
		const struct pcb_stmt *ot = &rt->b.stmt[o];

		if (o != s && !strcmp(ot->w[0], "block") && ot->n == 2 &&
		    of_group(st->w[1], ot->w[1]) &&
		    (!rt->scope || of_group(ot->w[1], rt->scope))) {
			return 0;
		}
	}
	return 1;
}

// Whether signal net n is routed with the block of the group laid out
// on the board, in no other block: a pad of it on the group, the others
// on parts fixed outside it of no block.
static int routed_on_board(const struct router *rt, int n, const char *group)
{
	int own = 0;

	if (rt->b.net[n].plane >= 0 || !pcb_fixed_in(&rt->b, group) ||
	    pcb_block_stmt(&rt->b, group) >= 0) {
		return 0;
	}
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		size_t k = rt->b.net[n].end[j].part;
		const struct pcb_stmt *st = pcb_placed_by(&rt->b, k);

		if (of_group(rt->b.part[k].name, group)) {
			own = 1;
		} else if (!st || strcmp(st->w[0], "fix") != 0 ||
			   pcb_block_stmt(&rt->b, rt->b.part[k].name) >= 0) {
			return 0;
		}
	}
	return own;
}

// Whether net n has every pad on the group.
static int net_within(const struct router *rt, int n, const char *group)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		if (!of_group(rt->b.part[rt->b.net[n].end[j].part].name,
			      group)) {
			return 0;
		}
	}
	return 1;
}

// Whether connection l has a twin in the block's layout lk: of its net,
// from and to the same pads.
static int in_block_lock(const struct router *rt, const struct pcb *lk,
			 size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t j = 0; j < lk->nlink; j++) {
		const struct pcb_link *o = &lk->link[j];

		if (o->net == k->net && o->tee == k->tee &&
		    !strcmp(o->a, k->a) && !strcmp(o->b, k->b)) {
			return 1;
		}
	}
	return 0;
}

// Takes the connections before first that the layout had of the block of
// the group, lk its own layout, off the board: of a net it routes, whole
// on it or routed on the board, that its layout has no twin of.  One its
// layout has too (the via of a pad, a connection the round made in place
// of the block's) is its twin (twins), and goes only if the block's is
// kept.  A connection of a net to a port, between two of its pads, is
// routed in the round of the group round the block, and stays.
static void rip_block(struct router *rt, const struct pcb *lk,
		      const char *group, size_t first)
{
	for (size_t l = 0; l < first; l++) {
		int n = rt->b.link[l].net;

		if (n >= 0 &&
		    (routed_on_board(rt, n, group) ||
		     net_within(rt, n, group)) &&
		    !in_block_lock(rt, lk, l)) {
			rip(rt, n, (long)l);
		}
	}
}

// Takes in the copper of connection l of the block's layout lk, as
// connection nl, moved by mv.
static void copy_link(struct router *rt, const struct pcb *lk, size_t l,
		      struct pcb_pt mv)
{
	long nl = pcb_add_link(&rt->b, lk->link[l].net, lk->link[l].a,
			       lk->link[l].b, lk->link[l].w);

	rt->b.link[nl].tee = lk->link[l].tee;
	rt->b.link[nl].at.x = lk->link[l].at.x + mv.x;
	rt->b.link[nl].at.y = lk->link[l].at.y + mv.y;

	for (size_t i = 0; i < lk->ntrack; i++) {
		struct pcb_track t = lk->track_[i];

		if (t.link != (int)l) {
			continue;
		}
		t.link = (int)nl;
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		for (size_t j = 0; j < t.n; j++) {
			t.xy[2 * j] = lk->track_[i].xy[2 * j] + mv.x;
			t.xy[(2 * j) + 1] =
				lk->track_[i].xy[(2 * j) + 1] + mv.y;
		}
		rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
					sizeof *rt->b.track_);
		rt->b.track_[rt->b.ntrack++] = t;
	}
	for (size_t i = 0; i < lk->nvia; i++) {
		struct pcb_via v = lk->via[i];

		if (v.link != (int)l) {
			continue;
		}
		v.link = (int)nl;
		v.x += mv.x;
		v.y += mv.y;
		rt->b.via = pcb_grow(rt->b.via, rt->b.nvia, sizeof *rt->b.via);
		rt->b.via[rt->b.nvia++] = v;
	}
}

// Takes in the copper of the block of statement st, before first in
// the layout; its own layout read from its section.
static void take_block(struct router *rt, const struct pcb_stmt *st,
		       size_t first)
{
	struct pcb lk;
	const char *text = pcb_section(&rt->b, st->w[1]);
	FILE *f = text ? text_stream(text, strlen(text)) : NULL;
	long r = -1;
	struct pcb_pt mv = { NAN, NAN };

	if (!f) {
		pcb_error(&rt->b, st->line,
			  "block %s: no section of it in the layout; lay it "
			  "out first",
			  st->w[1]);
		return;
	}
	pcb_read(&lk, rt->b.file, rt->lib, f, NULL);
	(void)fclose(f);
	for (size_t q = 0; q < rt->b.npart && r < 0; q++) {
		if (of_group(rt->b.part[q].name, st->w[1]) &&
		    rt->b.part[q].placed && lk.part[q].placed) {
			r = (long)q;
		}
	}
	if (r < 0) {
		pcb_free(&lk);
		return;
	}
	mv.x = round((rt->b.part[r].x - lk.part[r].x) * LAYOUT_UNITS) /
	       LAYOUT_UNITS;
	mv.y = round((rt->b.part[r].y - lk.part[r].y) * LAYOUT_UNITS) /
	       LAYOUT_UNITS;
	// What the layout had of the block's copper goes.
	rip_block(rt, &lk, st->w[1], first);
	for (size_t l = 0; l < lk.nlink; l++) {
		if (lk.link[l].net >= 0) {
			copy_link(rt, &lk, l, mv);
		}
	}
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: the copper of block %s, moved %.4f %.4f\n",
			      rt->b.file, st->w[1], mv.x, mv.y);
	}
	pcb_free(&lk);
}

// Whether connection l of lk, the layout of a round round this one, is
// still there to stay: of a net, a pad of it on a part outside the group
// routed, each part of its pads placed here where lk has it, the round's
// layout holding no twin of it (of its net, from and to the same pads:
// the round's own copper, or its copy in the layout round it), and none
// of the round's connections from a pad of it on the group made anew:
// copper ending on what goes is laid anew round it too.
static int outer_stays(const struct router *rt, const struct pcb *lk, size_t l)
{
	const struct pcb_link *k = &lk->link[l];
	const char *keys[2] = { k->a, k->b };
	int ours[2] = { 0, 0 };
	int out = 0;

	if (k->net < 0 || (size_t)k->net >= rt->b.nnet) {
		return 0;
	}
	for (int e = 0; e < 2; e++) {
		long q = -1;
		const struct pcb_part *p = NULL;
		const struct pcb_part *o = NULL;

		if (!strcmp(keys[e], "via") || !strcmp(keys[e], "plane")) {
			continue;
		}
		q = part_of_key(rt, k->net, keys[e], NULL);
		p = q >= 0 ? &rt->b.part[q] : NULL;
		o = q >= 0 ? &lk->part[q] : NULL;
		if (!p || !p->placed || !o->placed || p->rot != o->rot ||
		    p->bottom != o->bottom || fabs(p->x - o->x) > SNAP ||
		    fabs(p->y - o->y) > SNAP) {
			return 0;
		}
		ours[e] = of_group(p->name, rt->scope);
		out = out || !ours[e];
	}
	for (size_t j = 0; out && j < rt->nkept; j++) {
		const struct pcb_link *o = &rt->b.link[j];

		if (rt->was[j] != k->net) {
			continue;
		}
		if (o->tee == k->tee && !strcmp(o->a, k->a) &&
		    !strcmp(o->b, k->b)) {
			return 0;
		}
		// Copper that ends on the round's own, which goes.
		for (int e = 0; e < 2 && !rt->kept[j]; e++) {
			if (ours[e] && (!strcmp(o->a, keys[e]) ||
					!strcmp(o->b, keys[e]))) {
				return 0;
			}
		}
	}
	return out;
}

// Takes in the copper of the section of group g (the board's, g NULL),
// a round round this one, as obstacles never written (OUTER): of
// each connection that stays (outer_stays).
static void take_outer(struct router *rt, const char *g)
{
	struct pcb lk;
	const char *text = pcb_section(&rt->b, g);
	FILE *f = text ? text_stream(text, strlen(text)) : NULL;

	if (!f) {
		return;
	}
	pcb_read(&lk, rt->b.file, rt->lib, f, NULL);
	(void)fclose(f);
	for (size_t l = 0; l < lk.nlink; l++) {
		if (!outer_stays(rt, &lk, l)) {
			continue;
		}
		for (size_t i = 0; i < lk.ntrack; i++) {
			struct pcb_track t = lk.track_[i];

			if (t.link != (int)l) {
				continue;
			}
			t.link = OUTER;
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			memcpy(t.xy, lk.track_[i].xy, 2 * t.n * sizeof *t.xy);
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = t;
		}
		for (size_t i = 0; i < lk.nvia; i++) {
			struct pcb_via v = lk.via[i];

			if (v.link != (int)l) {
				continue;
			}
			v.link = OUTER;
			rt->b.via = pcb_grow(rt->b.via, rt->b.nvia,
					     sizeof *rt->b.via);
			rt->b.via[rt->b.nvia++] = v;
		}
	}
	pcb_free(&lk);
}

// Takes in, as obstacles to the copper the round lays anew, the copper
// that stays of the rounds round it, as the layout has it: of the
// board's and of each block holding the group, of a round laid out on
// the board.  So a block laid out again leaves the copper round it where
// it is.
static void outer_copper(struct router *rt)
{
	if (!rt->scope || !rt->b.onboard) {
		return;
	}
	take_outer(rt, NULL);
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];

		if (st->n == 2 && !strcmp(st->w[0], "block") &&
		    of_group(rt->scope, st->w[1]) &&
		    pcb_fixed_in(&rt->b, st->w[1])) {
			take_outer(rt, st->w[1]);
		}
	}
}

// Takes in the copper of each block the layout is made of (the groups
// of block statements in scope that no other holds): its layout's, moved
// as pcbplace moved its parts (by its first part placed), in place of
// what the layout had of it; kept as it is.  Returns the first connection
// of the blocks': they are all those from it on.
static size_t block_copper(struct router *rt)
{
	size_t first = rt->b.nlink;

	rt->owner = NULL;
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		size_t from = rt->b.nlink;

		if (!top_block(rt, s)) {
			continue;
		}
		take_block(rt, &rt->b.stmt[s], first);
		for (size_t l = from; l < rt->b.nlink; l++) {
			rt->owner = pcb_grow(rt->owner, l - first,
					     sizeof *rt->owner);
			rt->owner[l - first] = (long)s;
		}
	}
	return first;
}

// Finds the twin of each connection before ours, the layout's: the
// connection of a block from ours on of its net, from and to the same
// pads (the via of a pad of the block, which the layout had either from
// the block or made in this round where the block's could not stay).
static void twins(struct router *rt, size_t ours)
{
	rt->twin = pcb_alloc((rt->b.nlink + 1) * sizeof *rt->twin);
	rt->own = pcb_alloc((rt->b.nlink + 1) * sizeof *rt->own);
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		rt->twin[l] = -1;
		rt->own[l] = 0;
		for (size_t j = ours; l < ours && k->net >= 0 &&
				      rt->twin[l] < 0 && j < rt->b.nlink;
		     j++) {
			const struct pcb_link *o = &rt->b.link[j];

			if (o->net == k->net && o->tee == k->tee &&
			    !strcmp(o->a, k->a) && !strcmp(o->b, k->b)) {
				rt->twin[l] = (long)j;
			}
		}
	}
}

// Moves the copper of connection l off the board to the copper set
// aside (back, 0), or back from it (back, 1).
static void set_aside(struct router *rt, long l, int back)
{
	struct pcb_track **from = back ? &rt->aside_track : &rt->b.track_;
	size_t *nfrom = back ? &rt->naside_track : &rt->b.ntrack;
	struct pcb_track **to = back ? &rt->b.track_ : &rt->aside_track;
	size_t *nto = back ? &rt->b.ntrack : &rt->naside_track;
	struct pcb_via **vfrom = back ? &rt->aside_via : &rt->b.via;
	size_t *nvfrom = back ? &rt->naside_via : &rt->b.nvia;
	struct pcb_via **vto = back ? &rt->b.via : &rt->aside_via;
	size_t *nvto = back ? &rt->b.nvia : &rt->naside_via;
	size_t k = 0;

	for (size_t i = 0; i < *nfrom; i++) {
		if ((*from)[i].link == l) {
			*to = pcb_grow(*to, *nto, sizeof **to);
			(*to)[(*nto)++] = (*from)[i];
		} else {
			(*from)[k++] = (*from)[i];
		}
	}
	*nfrom = k;
	k = 0;
	for (size_t i = 0; i < *nvfrom; i++) {
		if ((*vfrom)[i].link == l) {
			*vto = pcb_grow(*vto, *nvto, sizeof **vto);
			(*vto)[(*nvto)++] = (*vfrom)[i];
		} else {
			(*vfrom)[k++] = (*vfrom)[i];
		}
	}
	*nvfrom = k;
}

// Takes the copper set aside off for good: of each connection whose
// twin is kept.
static void drop_aside(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept; l++) {
		if (!rt->kept[l] && rt->b.link[l].net >= 0) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	for (size_t i = 0; i < rt->naside_track; i++) {
		free(rt->aside_track[i].xy);
	}
	free(rt->aside_track);
	free(rt->aside_via);
	rt->aside_track = NULL;
	rt->aside_via = NULL;
	rt->naside_track = rt->naside_via = 0;
}

// Gives way to twins: a connection whose twin is kept is not; one
// whose twin is no longer kept is again, once, if it was on its own
// and its copper is still there (rip_fresh leaves it while its twin is
// kept).  So the copper the round laid in place of a block's that
// could not stay is kept, and the block's is when it can.
static void twin_way(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept; l++) {
		long t = rt->twin[l];

		if (t < 0) {
			continue;
		}
		if (rt->kept[t] && rt->kept[l]) {
			rt->kept[l] = 0;
			set_aside(rt, (long)l, 0);
		} else if (!rt->kept[t] && rt->own[l] == 1) {
			rt->kept[l] = 1;
			rt->own[l] = 2;
			set_aside(rt, (long)l, 1);
		}
	}
}

// One pass: the copper of the group (the board, for NULL), from its
// section of the layout read from in; the whole layout written to out.
// Which connections keep their copper, into kept: of a net made by the
// same statements (not fresh), their pads where they were, their widths
// as they were and their copper clear of the pads; the connections from
// ours on, a block's, kept as its layout has them; none with a via that
// has lost its room.
static int stmt_net(const struct router *rt, const struct pcb_stmt *st);
static int stmt_here(struct router *rt, const struct pcb_stmt *st, int n);

// Whether a statement of tracks laid in this round (stmt_here) names
// both pins of connection l.
static int stmt_lays(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = 0;
		int c = 0;
		int n = stmt_net(rt, st);
		struct pcb_end at = { 0, 0 };

		// A track statement's net is that of its first pin.
		if (n < 0 && !strcmp(st->w[0], "track") && st->n >= 3 &&
		    pcb_pin(&rt->b, st->w[1], &at)) {
			n = pcb_net_of(&rt->b, at.part, at.pad);
		}
		if (n != k->net || !stmt_here(rt, st, k->net)) {
			continue;
		}
		for (int j = 1; j < st->n; j++) {
			char *pkey = pin_key(rt, st->w[j]);

			a |= pkey && !strcmp(pkey, k->a);
			c |= pkey && !strcmp(pkey, k->b);
			free(pkey);
		}
		if (a && c) {
			return 1;
		}
	}
	return 0;
}

// Whether a statement that lays a track in an order or a way (path,
// fork, on LAYER PIN PIN, track) names both pins of connection l: a
// block's such copper a try again does not lay anew (tries), as the
// round round the block does not lay its statements.
static int stmt_shapes(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = 0;
		int c = 0;

		if (strcmp(st->w[0], "path") != 0 &&
		    strcmp(st->w[0], "fork") != 0 &&
		    strcmp(st->w[0], "on") != 0 &&
		    strcmp(st->w[0], "track") != 0) {
			continue;
		}
		for (int j = 1; j < st->n; j++) {
			char *pkey = pin_key(rt, st->w[j]);

			a |= pkey && !strcmp(pkey, k->a);
			c |= pkey && !strcmp(pkey, k->b);
			free(pkey);
		}
		if (a && (c || pcb_is_neck(&rt->b, l))) {
			return 1;
		}
	}
	return 0;
}

// Whether the round's own connection l may stay as a connection of
// this round: of a net it routes, or between pads of its own parts, or
// laid by a statement of this round; else it is another round's now.
static int ours_still(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t n = rt->scope ? strlen(rt->scope) : 0;
	// A pad's key is PART.PAD: of a part of the group, GROUP.REST.PAD.
	int own_a = rt->scope && !strncmp(k->a, rt->scope, n) && k->a[n] == '.';
	int own_b =
		pcb_is_neck(&rt->b, l) ||
		(rt->scope && !strncmp(k->b, rt->scope, n) && k->b[n] == '.');

	return !rt->scope || (own_a && own_b) ||
	       net_in_scope(rt, (size_t)k->net) || stmt_lays(rt, l);
}

static void keep_links(struct router *rt, const int *fresh, size_t ours)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		int k = rt->b.link[l].net;
		size_t np = 0;
		char **now = NULL;

		if (k < 0) {
			continue;
		}
		if (spent(rt)) {
			// Past the budget: kept as the layout has it.
			rt->kept[l] = rt->own[l] = 1;
			continue;
		}
		now = pcb_net_pads(&rt->b, (size_t)k, &np);
		// A block's copper is kept as its layout has it, but for a via
		// in no region of its plane, and copper not legal in this
		// round (keep_legal); a net that waits keeps none.  The
		// round's own via in no region, laid so by this round, is
		// kept as it laid it, and told (region_faults).
		rt->kept[l] =
			!net_waits(rt, (size_t)k) &&
			(l >= ours ? link_in_region(rt, (long)l) &&
					     (!(rt->first[k] & 2) ||
					      stmt_shapes(rt, (long)l)) :
				     !fresh[k] && now &&
					     keep_link(rt, (long)l, now, np) &&
					     ours_still(rt, (long)l));
		rt->own[l] = rt->kept[l];
		for (size_t j = 0; now && j < np; j++) {
			free(now[j]);
		}
		free((void *)now);
	}
}

// Whether connection l is kept, or stands for its twin that is.
static int held(const struct router *rt, long l)
{
	return rt->kept[l] || ((size_t)l < rt->nkept && rt->twin[l] >= 0 &&
			       rt->kept[rt->twin[l]]);
}

static void keep_forks(struct router *rt)
{
	// A fork's first connection, to the middle of its second, is kept
	// only with it.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		for (size_t s = 0; s < rt->b.nstmt; s++) {
			const struct pcb_stmt *st = &rt->b.stmt[s];
			char *kp = NULL;
			char *ka = NULL;
			char *kb = NULL;
			long stem = 0;
			long trunk = 0;

			if (!is_fork(rt, st, (int)k)) {
				continue;
			}
			kp = pin_key(rt, st->w[2]);
			ka = pin_key(rt, st->w[FORK_WORDS - 2]);
			kb = pin_key(rt, st->w[FORK_WORDS - 1]);
			stem = kp && ka ? link_of(rt, (int)k, kp, ka) : -1;
			trunk = ka && kb ? link_of(rt, (int)k, ka, kb) : -1;
			if (stem >= 0 && (trunk < 0 || !held(rt, trunk))) {
				rt->kept[stem] = 0;
			}
			free(kp);
			free(ka);
			free(kb);
		}
	}
}

// The copper of the second net of a pair is kept only with the first
// net's: with all of it there and kept, or with none of it while the
// round routes none (the first net waits, or is another round's), as
// the second was laid alone and is laid alone again.
static void keep_pairs(struct router *rt)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = -1;
		int b = -1;
		int kept = 0;

		if (strcmp(st->w[0], "pair") != 0 || st->n < 3) {
			continue;
		}
		a = net_of_name(rt, st->w[1]);
		b = net_of_name(rt, st->w[2]);
		for (size_t l = 0; l < rt->nkept; l++) {
			if (rt->b.link[l].net == a && a >= 0) {
				kept = kept < 0 || !held(rt, (long)l) ? -1 : 1;
			}
		}
		if (!kept && (a < 0 || net_waits(rt, (size_t)a) ||
			      !net_in_scope(rt, (size_t)a))) {
			continue;
		}
		for (size_t l = 0; kept <= 0 && l < rt->nkept; l++) {
			if (rt->b.link[l].net == b && b >= 0) {
				rt->kept[l] = 0;
			}
		}
	}
}

// Whether the point of tee l lies on the copper of another connection
// of its net kept: a segment of its tracks, or a via.
static int on_kept(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != k->net || t->link < 0 || (size_t)t->link == l ||
		    (size_t)t->link >= rt->nkept || !rt->kept[t->link]) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			struct pcb_seg s = {
				{ t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] }
			};

			if (pcb_seg_dist(k->at, s) < TEE_ON) {
				return 1;
			}
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		if (v->net == k->net && v->link >= 0 && (size_t)v->link != l &&
		    (size_t)v->link < rt->nkept && rt->kept[v->link] &&
		    hypot(v->x - k->at.x, v->y - k->at.y) < TEE_ON) {
			return 1;
		}
	}
	return 0;
}

// Whether a via of net n of a connection kept, or of connection l,
// stands at p.
static int kept_via_at(const struct router *rt, int n, long l, const double *p)
{
	for (size_t j = 0; j < rt->b.nvia; j++) {
		const struct pcb_via *v = &rt->b.via[j];

		if (v->net == n && v->link >= 0 &&
		    (v->link == l ||
		     ((size_t)v->link < rt->nkept && rt->kept[v->link])) &&
		    hypot(v->x - p[0], v->y - p[1]) < TEE_ON) {
			return 1;
		}
	}
	return 0;
}

// Drops each connection kept with a track that ends at a via of another
// connection of its net that is not kept: the via of a pad not on the
// track's layer.  A via kept stands there too, the twin of the one not
// kept (the layout's copy of a block's), and the track stays.  Returns
// whether it dropped any.
static int via_lost(struct router *rt)
{
	int changed = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link < 0 || (size_t)t->link >= rt->nkept ||
		    !rt->kept[t->link] || !t->n) {
			continue;
		}
		for (size_t j = 0; rt->kept[t->link] && j < rt->b.nvia; j++) {
			const struct pcb_via *v = &rt->b.via[j];
			const double *p = t->xy;
			const double *q = t->xy + (2 * t->n) - 2;
			int at_p = hypot(v->x - p[0], v->y - p[1]) < TEE_ON;
			int at_q = hypot(v->x - q[0], v->y - q[1]) < TEE_ON;

			if (v->net == t->net && v->link >= 0 &&
			    v->link != t->link && (size_t)v->link < rt->nkept &&
			    !rt->kept[v->link] &&
			    ((at_p && !kept_via_at(rt, t->net, t->link, p)) ||
			     (at_q && !kept_via_at(rt, t->net, t->link, q)))) {
				rt->kept[t->link] = 0;
				changed = 1;
			}
		}
	}
	return changed;
}

// A tee is kept only with the copper it ends on, a tee of a tee too;
// and a connection that ends at the via of a pad only with that via.
static void keep_tees(struct router *rt)
{
	for (int changed = 1; changed;) {
		changed = via_lost(rt);
		for (size_t l = 0; l < rt->nkept; l++) {
			if (rt->kept[l] && rt->b.link[l].tee &&
			    rt->b.link[l].net >= 0 && !on_kept(rt, l)) {
				rt->kept[l] = 0;
				changed = 1;
			}
		}
	}
}

// Whether track t, of a connection before ours, is the layout's copy of
// a track of its twin, a block's: the same layer, width and points.
static int block_track(const struct router *rt, const struct pcb_track *t)
{
	long j = rt->twin[t->link];

	for (size_t i = 0; j >= 0 && i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];
		int same = u->link == j && u->layer == t->layer &&
			   u->n == t->n && fabs(u->w - t->w) < SAME;

		for (size_t k = 0; same && k < 2 * t->n; k++) {
			same = fabs(u->xy[k] - t->xy[k]) < SNAP;
		}
		if (same) {
			return 1;
		}
	}
	return 0;
}

static int stmt_net(const struct router *rt, const struct pcb_stmt *st);

// Whether connection l is one the round lays from pad to pad, never to
// its net's copper: of two pins a statement names one after the other
// (on LAYER PIN PIN, width PIN PIN, path, a fork's second connection),
// or the track of a decoupling capacitor to its pin.
static int pad_to_pad(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	int found = !k->tee && decap_link(rt, l);

	for (size_t s = 0; !k->tee && !found && s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		char *kp = NULL;

		if (stmt_net(rt, st) != k->net) {
			continue;
		}
		for (int i = 1; !found && i < st->n; i++) {
			char *kq = pin_key(rt, st->w[i]);

			found = kp && kq &&
				((!strcmp(kp, k->a) && !strcmp(kq, k->b)) ||
				 (!strcmp(kp, k->b) && !strcmp(kq, k->a)));
			free(kp);
			kp = kq;
		}
		free(kp);
	}
	return found;
}

// Whether track t is of a tee that ends on the copper of the
// connection of track u: a tee routed in sections runs beside that
// copper until its last section, the only one that may end on it.
static int tee_beside(const struct router *rt, const struct pcb_track *t,
		      const struct pcb_track *u)
{
	const struct pcb_link *a = &rt->b.link[t->link];
	const struct pcb_link *b = &rt->b.link[u->link];

	return a->tee && !strcmp(a->b, b->a);
}

// Marks fresh each net two of whose tracks the layout made (of its
// connections before ours, not a block's, nor the layout's copy of a
// block's) run side by side, the one doubling the other
// (pcb_side_by_side): copper made before a connection could end on its
// net's copper, made anew whole.  The round's track beside a block's is
// no such copper: the block's was there first; nor are two tracks the
// round lays from pad to pad (pad_to_pad), as it lays them again, nor
// a tee beside the copper it ends on (tee_beside), nor a neck or two
// tracks out of one pad (pcb_doubles).
static void doubled_nets(const struct router *rt, int *fresh, size_t ours)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link < 0 || (size_t)t->link >= ours || fresh[t->net]) {
			continue;
		}
		for (size_t j = i + 1; !fresh[t->net] && j < rt->b.ntrack;
		     j++) {
			const struct pcb_track *u = &rt->b.track_[j];

			fresh[t->net] =
				u->net == t->net && u->layer == t->layer &&
				u->link >= 0 && (size_t)u->link < ours &&
				pcb_doubles(&rt->b, t, u, NULL) &&
				!block_track(rt, t) && !block_track(rt, u) &&
				!(pad_to_pad(rt, (size_t)t->link) &&
				  pad_to_pad(rt, (size_t)u->link)) &&
				!tee_beside(rt, t, u) && !tee_beside(rt, u, t);
		}
	}
}

// Rips the copper not kept, and the copper of no connection.
static void rip_fresh(struct router *rt)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (!rt->kept[l] && rt->b.link[l].net >= 0 &&
		    !(l < rt->nkept && rt->own[l] == 1 && rt->twin[l] >= 0 &&
		      rt->kept[rt->twin[l]])) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	// Copper of no connection in the section (of a layout not made here,
	// or by hand) is made anew, by connection: of every net, a plane's
	// too, whose vias the round makes for its pads, so none stays in
	// the way of the via of its own pad.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		rip(rt, (int)k, -1);
	}
}

// The block statement, in scope and held by no other block, whose
// group holds name (a part, a pad or a net of it); -1 for none.
static long top_block_of(const struct router *rt, const char *name)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		if (top_block(rt, s) && of_group(name, rt->b.stmt[s].w[1])) {
			return (long)s;
		}
	}
	return -1;
}

// Whether what is named, a part or the net of a track or via, is of the
// block of group g: a part of it, or a net whose pads are all its own; a
// net between blocks is the copper of the round round them.
static int blocks_copper(const struct router *rt, const char *who,
			 const char *g)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (strcmp(rt->b.net[k].name, who) != 0) {
			continue;
		}
		for (size_t j = 0; j < rt->b.net[k].nend; j++) {
			if (!of_group(rt->b.part[rt->b.net[k].end[j].part].name,
				      g)) {
				return 0;
			}
		}
		return 1;
	}
	return 1;
}

// Which of the rounds of blocks g and o sees the other (pcb_sees), in
// words, into s, n long.
static void block_seen(const struct router *rt, const char *g, const char *o,
		       char *s, size_t n)
{
	int a = pcb_sees(&rt->b, g, o);
	int c = pcb_sees(&rt->b, o, g);

	if (a && c) {
		(void)snprintf(s, n,
			       "the rounds of both see each other, as the "
			       "layout had them before (pcb(5), Blocks)");
	} else if (a || c) {
		(void)snprintf(s, n,
			       "the round of %s sees %s, as the layout had it "
			       "before, and that of %s does not see %s "
			       "(pcb(5), Blocks)",
			       a ? g : o, a ? o : g, a ? o : g, a ? g : o);
	} else {
		(void)snprintf(s, n,
			       "neither round sees the other: the place of %s "
			       "or %s is known to no round before the "
			       "board's (pcb(5), Blocks)",
			       g, o);
	}
}

// Whether the copper of connection l, a block's, not legal as br says,
// comes on another block's part or copper: then it stays, as all of a
// block's copper does, and the fault, told once for the block, says to
// move it.
static int block_on_block(struct router *rt, size_t l,
			  const struct pcb_breach *br)
{
	char who[sizeof br->who];
	char *cut = NULL;
	long own = rt->owner[l - rt->ours];
	long other = -1;

	(void)snprintf(who, sizeof who, "%s", br->who);
	cut = strstr(who, " (");
	if (cut) {
		*cut = '\0';
	}
	other = top_block_of(rt, who);
	if (own < 0 || other < 0 || other == own ||
	    !blocks_copper(rt, who, rt->b.stmt[other].w[1])) {
		return 0;
	}
	if (!rt->told[own]) {
		const struct pcb_stmt *st = &rt->b.stmt[own];
		const char *o = rt->b.stmt[other].w[1];
		char words[2 * sizeof br->who];
		char seen[2 * sizeof br->who];

		rt->told[own] = 1;
		pcb_breach_text(br, words, sizeof words);
		block_seen(rt, st->w[1], o, seen, sizeof seen);
		pcb_error(&rt->b, st->line,
			  "block %s stands too near block %s: its copper of "
			  "net %s, %s to %s, %s; a block's copper is kept as "
			  "its layout has it: move the block; %s",
			  st->w[1], o, rt->b.net[rt->b.link[l].net].name,
			  rt->b.link[l].a, rt->b.link[l].b, words, seen);
	}
	return 1;
}

// Sets the net of the copper of other blocks the round knows the place
// of (PCB_FOREIGN) to n, or back to its own from was (n -1), so a test
// of net n's copper passes it by; was is as long as the tracks and vias.
static void foreign_net(struct router *rt, int n, int *was)
{
	size_t m = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++, m++) {
		if (rt->b.track_[i].link == PCB_FOREIGN) {
			was[m] = n >= 0 ? rt->b.track_[i].net : was[m];
			rt->b.track_[i].net = n >= 0 ? n : was[m];
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++, m++) {
		if (rt->b.via[i].link == PCB_FOREIGN) {
			was[m] = n >= 0 ? rt->b.via[i].net : was[m];
			rt->b.via[i].net = n >= 0 ? n : was[m];
		}
	}
}

// Whether the copper of connection l, a block's, not legal as br says,
// comes on the copper of another block the round knows the place of
// (PCB_FOREIGN) alone: then it stays, a block's settled copper, and a
// warning says that copper is to be laid again in its own round.
static int block_on_foreign(struct router *rt, size_t l,
			    const struct pcb_breach *br)
{
	long own = rt->owner[l - rt->ours];
	int *was = NULL;
	int ok = 0;
	char words[2 * sizeof br->who];

	if (br->link != PCB_FOREIGN || own < 0) {
		return 0;
	}
	was = pcb_alloc((rt->b.ntrack + rt->b.nvia + 1) * sizeof *was);
	foreign_net(rt, rt->b.link[l].net, was);
	ok = pcb_link_legal(&rt->b, (long)l, !alone(rt), NULL);
	foreign_net(rt, -1, was);
	free(was);
	if (!ok) {
		return 0;
	}
	if (rt->b.mute) {
		return 1;
	}
	pcb_breach_text(br, words, sizeof words);
	(void)fprintf(stderr,
		      "%s:%d: warning: net %s: the connection from %s to %s, "
		      "laid by the round of block %s, stays, though its "
		      "copper %s, the copper of another block, laid before "
		      "this block stood here: lay that block's copper again "
		      "in its own round\n",
		      rt->b.file, rt->b.stmt[own].line,
		      rt->b.net[rt->b.link[l].net].name, rt->b.link[l].a,
		      rt->b.link[l].b, rt->b.stmt[own].w[1], words);
	return 1;
}

// Whose the thing a breach names is (its who, a part or a net), in
// words, into s, n long: a block's (a part of it, or a net whose pads
// are all its own), else this round's own; "" for another thing (the
// edge, a statement).
static void breach_whose(const struct router *rt, const struct pcb_breach *br,
			 char *s, size_t n)
{
	char who[sizeof br->who];
	char *cut = NULL;
	int net = 0;
	int part = 0;
	long b = -1;

	(void)snprintf(who, sizeof who, "%s", br->who);
	cut = strstr(who, " (");
	if (cut) {
		*cut = '\0';
	}
	net = net_of_name(rt, who) >= 0;
	for (size_t q = 0; !net && !part && q < rt->b.npart; q++) {
		part = !strcmp(rt->b.part[q].name, who);
	}
	b = net || part ? top_block_of(rt, who) : -1;
	if (!net && !part) {
		s[0] = '\0';
	} else if (net && br->link == PCB_FOREIGN) {
		(void)snprintf(s, n, ", the copper of another block");
	} else if (b >= 0 && blocks_copper(rt, who, rt->b.stmt[b].w[1])) {
		(void)snprintf(s, n, ", %s of block %s",
			       net ? "the copper" : "a part",
			       rt->b.stmt[b].w[1]);
	} else {
		(void)snprintf(s, n, ", this round's own %s",
			       net ? "copper" : "part");
	}
}

// The on LAYER PIN PIN statement that names both pins of connection l,
// or NULL.
static const struct pcb_stmt *on_of_link(const struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; l >= 0 && s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		char *a = NULL;
		char *c = NULL;
		int hit = 0;

		if (strcmp(st->w[0], "on") != 0 || st->n != 4) {
			continue;
		}
		a = pin_key(rt, st->w[2]);
		c = pin_key(rt, st->w[3]);
		hit = a && c &&
		      ((!strcmp(a, k->a) && !strcmp(c, k->b)) ||
		       (!strcmp(a, k->b) && !strcmp(c, k->a)));
		free(a);
		free(c);
		if (hit) {
			return st;
		}
	}
	return NULL;
}

// Adds to s, n long, the on statements of the net of another block's
// copper that breach br met (its who), on the layer of on statement s0,
// whose pins span the place it met: the statements whose tracks cross.
static void on_across(const struct router *rt, const struct pcb_stmt *s0,
		      const struct pcb_breach *br, char *s, size_t n)
{
	char who[sizeof br->who];
	int other = -1;
	int any = 0;
	size_t len = strlen(s);

	(void)snprintf(who, sizeof who, "%s", br->who);
	other = net_of_name(rt, who);
	for (size_t i = 0; other >= 0 && i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end e[2];
		struct pcb_spot sp[2];

		if (strcmp(st->w[0], "on") != 0 || st->n != 4 ||
		    strcmp(st->w[1], s0->w[1]) != 0 ||
		    !pcb_pin(&rt->b, st->w[2], &e[0]) ||
		    !pcb_pin(&rt->b, st->w[3], &e[1]) ||
		    pcb_net_of(&rt->b, e[0].part, e[0].pad) != other ||
		    !rt->b.part[e[0].part].placed ||
		    !rt->b.part[e[1].part].placed) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[e[0].part], e[0].pad, &sp[0]);
		pcb_spot(&rt->b, &rt->b.part[e[1].part], e[1].pad, &sp[1]);
		if (br->at[0] < fmin(sp[0].x, sp[1].x) - SPAN_NEAR ||
		    br->at[0] > fmax(sp[0].x, sp[1].x) + SPAN_NEAR ||
		    br->at[1] < fmin(sp[0].y, sp[1].y) - SPAN_NEAR ||
		    br->at[1] > fmax(sp[0].y, sp[1].y) + SPAN_NEAR) {
			continue;
		}
		if (!any) {
			len += (size_t)snprintf(s + len, len < n ? n - len : 0,
						"; line %d (on %s %s %s) lays "
						"a track that crosses that of",
						s0->line, s0->w[1], s0->w[2],
						s0->w[3]);
		}
		len += (size_t)snprintf(s + len, len < n ? n - len : 0,
					"%s line %d (on %s %s %s)",
					any ? " or" : "", st->line, st->w[1],
					st->w[2], st->w[3]);
		any = 1;
	}
}

// Keeps words and whose as why connection l's copper is dropped in this
// round.
static void keep_why(struct router *rt, size_t l, const char *words,
		     const char *whose)
{
	size_t len = strlen(words) + strlen(whose) + 1;

	rt->why[l] = pcb_alloc(len);
	(void)snprintf(rt->why[l], len, "%s%s", words, whose);
}

// Keeps the words of why connection l's copper is dropped in this round,
// as breach br says.
static void drop_why(struct router *rt, size_t l, const struct pcb_breach *br)
{
	char words[2 * sizeof br->who];
	char whose[(2 * sizeof br->who) + 64];

	if (l >= rt->nkept || rt->why[l]) {
		return;
	}
	const struct pcb_stmt *s0 = on_of_link(rt, (long)l);
	const struct pcb_stmt *s1 = NULL;

	if (br->link >= 0 && (size_t)br->link < rt->b.nlink) {
		s1 = on_of_link(rt, br->link);
	}

	pcb_breach_text(br, words, sizeof words);
	breach_whose(rt, br, whose, sizeof whose);
	if (s0 && s1 && s0 != s1) {
		// Two on statements whose tracks cross: both named.
		size_t n = strlen(whose);

		(void)snprintf(whose + n, sizeof whose - n,
			       "; lines %d (on %s %s %s) and %d (on "
			       "%s %s %s) lay tracks that cross",
			       s0->line, s0->w[1], s0->w[2], s0->w[3], s1->line,
			       s1->w[1], s1->w[2], s1->w[3]);
	} else if (s0 && br->link == PCB_FOREIGN) {
		on_across(rt, s0, br, whose, sizeof whose);
	}
	keep_why(rt, l, words, whose);
}

// Keeps the words of why connection l's copper is dropped in this round,
// a tee too wide to heat alike.
static void drop_hot_why(struct router *rt, size_t l)
{
	if (l >= rt->nkept || rt->why[l]) {
		return;
	}
	keep_why(rt, l,
		 "is wider than the neck of the pad whose copper it ends on, "
		 "which must heat alike",
		 "");
}

// Whether pad key of net n has a connection to its via, to its plane,
// or as a tee to its net's copper.
static int plane_way(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net == n && !strcmp(k->a, key) &&
		    (k->tee || !strcmp(k->b, "via") ||
		     !strcmp(k->b, "plane"))) {
			return 1;
		}
	}
	return 0;
}

// Whether connection l of net n, its copper dropped, is made again, or
// need not be: its pads of the net no longer, or not placed; to a via
// or a plane, its pad joined by the connections there are to a pad
// that has its way to the plane (plane_way), its own or another's, as
// a decoupling capacitor's; else its two pads (a tee's, its pad and the
// first pad of the copper it ends on) so joined, or by an area of the
// net (zone_joins).
static int made_again(struct router *rt, size_t l, int n)
{
	const struct pcb_link *k = &rt->b.link[l];
	int to_plane = !k->tee &&
		       (!strcmp(k->b, "via") || !strcmp(k->b, "plane"));
	long qa = part_of_key(rt, n, k->a, NULL);
	long qb = to_plane ? qa : part_of_key(rt, n, k->b, NULL);
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 1 };
	char **keys = NULL;
	size_t x = 0;
	size_t y = 0;
	int joined = 0;

	if (qa < 0 || qb < 0 || !rt->b.part[qa].placed ||
	    !rt->b.part[qb].placed) {
		return 1;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	keys = (char **)pcb_alloc((ne.m + 1) * sizeof *keys);
	groups(rt, &ne);
	x = y = ne.m;
	for (size_t j = 0; j < ne.m; j++) {
		keys[j] = pcb_pad_key(&rt->b, ne.e[j].part, ne.e[j].pad);
		x = !strcmp(keys[j], k->a) ? j : x;
		y = !to_plane && !strcmp(keys[j], k->b) ? j : y;
	}
	for (size_t j = 0; x < ne.m && j < ne.m && !joined; j++) {
		joined = to_plane ? ne.g[j] == ne.g[x] &&
					    plane_way(rt, n, keys[j]) :
				    j == y && ne.g[x] == ne.g[y];
	}
	for (size_t j = 0; j < ne.m; j++) {
		free(keys[j]);
	}
	free((void *)keys);
	free(ne.e);
	free(ne.g);
	return joined;
}

// Tells each connection the layout had, of a block or the round's own,
// whose copper went in the keep stage and that the round did not make
// again: dropped for a rule it breaks (keep_legal), or a block's that
// went with copper so dropped (a tee's, a fork's, a pair's, one ending
// at a via) or whose via stands in no region.  A signal net the round
// routes is routed anew whole, and its own faults tell what it could
// not join; a net that waits keeps none.  So no connection is lost
// untold.
static void lost_faults(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept && !rt->over; l++) {
		int n = rt->was[l];
		long own = l >= rt->ours ? rt->owner[l - rt->ours] : -1;
		const char *why = rt->why[l];
		char from[STUCK_LEN / 2];
		char in[STUCK_LEN / 4];

		if (n < 0 || rt->kept[l] || held(rt, (long)l) ||
		    (!why && own < 0) || net_waits(rt, (size_t)n) ||
		    (rt->b.net[n].plane < 0 && net_in_scope(rt, (size_t)n)) ||
		    made_again(rt, l, n)) {
			continue;
		}
		if (own >= 0) {
			(void)snprintf(from, sizeof from,
				       ", laid by the round of block %s,",
				       rt->b.stmt[own].w[1]);
		} else {
			from[0] = '\0';
		}
		if (rt->scope) {
			(void)snprintf(in, sizeof in, "the round of %s",
				       rt->scope);
		} else {
			(void)snprintf(in, sizeof in, "the board's round");
		}
		if (!why) {
			why = !link_in_region(rt, (long)l) ?
				      "has a via in no region of its plane" :
				      "goes with copper it is kept with that "
				      "did not stay";
		}
		{
			struct pcb_end ea = { 0, 0 };
			struct pcb_end eb = { 0, 0 };
			size_t pa = 0;
			size_t pb = 0;
			long qa = part_of_key(rt, n, rt->b.link[l].a, &pa);
			long qb = part_of_key(rt, n, rt->b.link[l].b, &pb);

			ea.part = qa >= 0 ? (size_t)qa : 0;
			ea.pad = pa;
			eb.part = qb >= 0 ? (size_t)qb : ea.part;
			eb.pad = qb >= 0 ? pb : pa;
			if (qa >= 0) {
				failed_at(rt, ea, eb);
			}
		}
		pcb_error(&rt->b, own >= 0 ? rt->b.stmt[own].line : 0,
			  "net %s: the connection from %s to %s%s is lost in "
			  "%s: its copper %s, and the round does not make it "
			  "again; move %s or what is in the way, or name the "
			  "way in a statement",
			  rt->b.net[n].name, rt->b.link[l].a, rt->b.link[l].b,
			  from, in, why, own >= 0 ? "the block" : "the part");
	}
}

// The neck of connection l kept, its pad's to its via, whose track is
// not square (pcb_track_square): laid anew square out of the pad to the
// via where it stands (pcb_neck_path), if that keeps every rule, so a
// via stays where it is while its neck changes shape.
static void square_neck(struct router *rt, long l)
{
	struct pcb_track *t = NULL;
	const struct pcb_via *v = NULL;
	const struct pcb_net *nt = &rt->b.net[rt->b.link[l].net];

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l) {
			if (t) {
				return;
			}
			t = &rt->b.track_[i];
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		v = rt->b.via[i].link == l ? &rt->b.via[i] : v;
	}
	if (strcmp(rt->b.link[l].b, "via") != 0 || !t || !v || t->n < 2 ||
	    pcb_track_square(&rt->b, t, NULL)) {
		return;
	}
	for (size_t j = 0; j < nt->nend; j++) {
		const struct pcb_part *q = &rt->b.part[nt->end[j].part];
		const double at[2] = { v->x, v->y };
		double *was = t->xy;
		size_t nwas = t->n;
		struct pcb_spot sp;
		double xy[8];

		if (!q->placed || !q->fp) {
			continue;
		}
		pcb_spot(&rt->b, q, nt->end[j].pad, &sp);
		if (hypot(sp.x - t->xy[0], sp.y - t->xy[1]) > SAME ||
		    (sp.layer >= 0 && sp.layer != t->layer)) {
			continue;
		}
		for (int jog = 0; jog < 2; jog++) {
			const double p[2] = { sp.x, sp.y };
			size_t n = pcb_neck_path(&sp, p, at, t->w, v->dia, jog,
						 xy);

			if (!n) {
				continue;
			}
			t->xy = pcb_alloc(2 * n * sizeof *t->xy);
			memcpy(t->xy, xy, 2 * n * sizeof *t->xy);
			t->n = n;
			pcb_index_stale(&rt->b);
			if (pcb_link_legal(&rt->b, l, !alone(rt), NULL)) {
				free(was);
				return;
			}
			free(t->xy);
			t->xy = was;
			t->n = nwas;
			pcb_index_stale(&rt->b);
		}
		return;
	}
}

// Copies the copper of connection l into the old copper of rt.
static void save_old(struct router *rt, long l)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];

		if (t.link != l) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		rt->old_track = pcb_grow(rt->old_track, rt->nold_track,
					 sizeof *rt->old_track);
		rt->old_track[rt->nold_track++] = t;
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].link == l) {
			rt->old_via = pcb_grow(rt->old_via, rt->nold_via,
					       sizeof *rt->old_via);
			rt->old_via[rt->nold_via++] = rt->b.via[i];
		}
	}
}

// Puts the copper of connection l of net n saved (save_old) back.
static void put_old(struct router *rt, long l, int n)
{
	rt->b.link[l].net = n;
	for (size_t k = 0; k < rt->nold_track; k++) {
		struct pcb_track t = rt->old_track[k];

		if (t.link == l) {
			t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
			memcpy(t.xy, rt->old_track[k].xy,
			       2 * t.n * sizeof *t.xy);
			rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
						sizeof *rt->b.track_);
			rt->b.track_[rt->b.ntrack++] = t;
		}
	}
	for (size_t k = 0; k < rt->nold_via; k++) {
		if (rt->old_via[k].link == l) {
			rt->b.via = pcb_grow(rt->b.via, rt->b.nvia,
					     sizeof *rt->b.via);
			rt->b.via[rt->b.nvia++] = rt->old_via[k];
		}
	}
	pcb_index_stale(&rt->b);
}

// Forgets the copper saved (save_old).
static void free_old(struct router *rt)
{
	for (size_t i = 0; i < rt->nold_track; i++) {
		free(rt->old_track[i].xy);
	}
	free(rt->old_track);
	free(rt->old_via);
	rt->old_track = NULL;
	rt->old_via = NULL;
	rt->nold_track = rt->nold_via = 0;
}

// The most tees a connection laid anew keeps (reshape).
enum { TEES = 8 };

// The pads of each net, as pcbcheck(1) has them (pcb_net_of), into
// pad[net] (npad[net] of them), for miter_track.
struct net_pads {
	struct pcb_piece **pad;
	size_t *npad;
};
static void net_pads(const struct pcb *b, struct net_pads *np);
static void free_net_pads(const struct pcb *b, struct net_pads *np);
static size_t straighten_track(struct router *rt, const struct net_pads *np,
			       size_t i, int edge);

// Straightens the tracks of connection j (straighten_track), so a tee
// on the old copper of a connection laid anew may find the new under
// it; lays them back as they were where that leaves the connection's
// copper not legal or starving a pad of spokes (starves).
static void straighten_link(struct router *rt, const struct net_pads *np,
			    size_t j)
{
	struct pcb_track *was = NULL;
	size_t nwas = 0;
	size_t did = 0;
	struct guard g;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];

		if (t.link != (long)j) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		was = pcb_grow(was, nwas, sizeof *was);
		was[nwas++] = t;
		did += straighten_track(rt, np, i, !alone(rt));
	}
	if (did && (!pcb_link_legal(&rt->b, (long)j, !alone(rt), NULL) ||
		    starves(rt, (long)j, &g))) {
		size_t k = 0;

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			struct pcb_track *t = &rt->b.track_[i];

			if (t->link == (long)j) {
				free(t->xy);
				*t = was[k];
				was[k++].xy = NULL;
			}
		}
		pcb_index_stale(&rt->b);
	}
	for (size_t k = 0; k < nwas; k++) {
		free(was[k].xy);
	}
	free(was);
}

// Whether point p is on a track of net n: of connection l (and off
// its ends, with mid), or with l < 0, of any connection but not.
static int on_track(const struct router *rt, int n, long l, long not,
		    struct pcb_pt p, int mid)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != n || (l >= 0 && t->link != l) || t->link == not) {
			continue;
		}
		if (mid && (hypot(p.x - t->xy[0], p.y - t->xy[1]) < PCB_ON ||
			    hypot(p.x - t->xy[2 * t->n - 2],
				  p.y - t->xy[2 * t->n - 1]) < PCB_ON)) {
			continue;
		}
		for (size_t k = 1; k < t->n; k++) {
			struct pcb_seg sg = {
				{ t->xy[2 * k - 2], t->xy[2 * k - 1] },
				{ t->xy[2 * k], t->xy[2 * k + 1] }
			};

			if (pcb_seg_dist(p, sg) < PCB_ON) {
				return 1;
			}
		}
	}
	return 0;
}

// The ends, up to max, of tracks of other connections of net n that
// meet the copper of connection l on its way (tees); their number.
static size_t tee_ends(const struct router *rt, int n, long l,
		       struct pcb_pt *at, long *by, size_t max)
{
	size_t m = 0;

	for (size_t j = 0; j < rt->b.ntrack; j++) {
		const struct pcb_track *u = &rt->b.track_[j];

		for (int e = 0; u->net == n && u->link != l && e < 2; e++) {
			const double *p = u->xy + (e ? 2 * u->n - 2 : 0);
			struct pcb_pt pt = { p[0], p[1] };

			if (on_track(rt, n, l, -1, pt, 1)) {
				if (m < max) {
					at[m] = pt;
					by[m] = u->link;
				}
				m++;
			}
		}
	}
	return m;
}

// Of each connection kept whose copper keeps every rule but its shape,
// or turns sharp (keep_legal), once the rest is routed: from pad to
// pad, it is laid anew, square, if the round finds a way that keeps the
// tees on it; else, and of a neck or a tee, the copper stays, its shape
// a fault of pcbcheck(1), so no connection is lost for its shape.
static void reshape(struct router *rt)
{
	struct net_pads np = { NULL, NULL };

	for (size_t l = 0; l < rt->nkept && !spent(rt); l++) {
		const struct pcb_link *k = &rt->b.link[l];
		int n = k->net;
		struct pcb_end e[2];
		size_t pad[2] = { 0, 0 };
		long q[2] = { -1, -1 };
		struct conn cn = { n, k->w, 0 };

		if (!rt->square[l] || !rt->kept[l] || n < 0 || k->tee ||
		    !strcmp(k->b, "via") || !strcmp(k->b, "plane")) {
			continue;
		}
		q[0] = part_of_key(rt, n, k->a, &pad[0]);
		q[1] = part_of_key(rt, n, k->b, &pad[1]);
		struct pcb_pt tee[TEES];
		long by[TEES];
		size_t ntee = 0;
		size_t nlink = rt->b.nlink;

		if (q[0] < 0 || q[1] < 0 ||
		    (ntee = tee_ends(rt, n, (long)l, tee, by, TEES)) > TEES) {
			continue;
		}
		e[0] = (struct pcb_end){ (size_t)q[0], pad[0] };
		e[1] = (struct pcb_end){ (size_t)q[1], pad[1] };
		cn.layer = pcb_on_layer(&rt->b, n, e[0], e[1]);
		save_old(rt, (long)l);
		rt->kept[l] = 0;
		rip(rt, n, (long)l);
		int ok = connect(rt, &cn, &e[0], &e[1], NULL);

		// A tee on the old copper must find the new under it, the new
		// laid with the fewest runs.
		if (ok && ntee && !np.pad) {
			net_pads(&rt->b, &np);
		}
		for (size_t j = l; ok && ntee && j < rt->b.nlink; j++) {
			if (j == l || (j >= nlink && rt->b.link[j].net == n)) {
				straighten_link(rt, &np, j);
			}
		}
		for (size_t j = 0; ok && j < ntee; j++) {
			ok = on_track(rt, n, -1, by[j], tee[j], 0);
		}
		if (!ok) {
			for (size_t j = nlink; j < rt->b.nlink; j++) {
				if (rt->b.link[j].net == n) {
					rip(rt, n, (long)j);
				}
			}
			rip(rt, n, (long)l);
			put_old(rt, (long)l, n);
			rt->kept[l] = 1;
		}
		// The links grow as it connects.
		k = &rt->b.link[l];
		if (rt->all->verbose) {
			(void)fprintf(stderr, "%s: %s to %s %s\n",
				      rt->b.net[n].name, k->a, k->b,
				      ok ? "laid anew, square" :
					   "keeps its copper, not square: no "
					   "square way is found");
		}
		free_old(rt);
	}
	if (np.pad) {
		free_net_pads(&rt->b, &np);
	}
}

// The copper of a net on a layer, besides a track's own, that tidying
// the track must keep joined (struct miter): its pads, its vias and the
// runs of its other tracks, each piece of a kind.
enum { OWN_PAD, OWN_VIA, OWN_RUN };

// A track being tidied (straighten_track, miter_track): it; its points
// as they stand (p, n of them); room for points laid anew (out, m of
// them) and to try them (try), each of 4n; the copper of its net on its
// layer not its own (own, nown of them, each of kind kind); the ends of
// the other tracks of its net there (end, nend of them); whether
// the edge holds; how much longer than the points it lays anew a span
// may be (span_ok); whether the points a span gives up may lie on
// other copper of its net, its joins kept all the same (snap: a run laid
// on its net's copper, a jog's way, a turn back); and whether a span
// may open no sliver or hole there (sliver).
struct miter {
	const struct pcb_track *t;
	const double *p;
	size_t n;
	double *out, *try;
	size_t m;
	struct pcb_piece *own;
	int *kind;
	size_t nown;
	struct pcb_pt *end;
	size_t nend;
	int edge;
	double slack;
	int snap, sliver;
};

// Whether net n is one of a pair statement's: its runs lie beside the
// other's.
static int in_pair(const struct router *rt, int n)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];

		if (!strcmp(st->w[0], "pair") && (st->n == 3 || st->n == 4) &&
		    (!strcmp(st->w[1], rt->b.net[n].name) ||
		     !strcmp(st->w[2], rt->b.net[n].name))) {
			return 1;
		}
	}
	return 0;
}

// Adds piece o of kind k to the copper of mt.
static void own_add(struct miter *mt, struct pcb_piece o, int k)
{
	mt->own = pcb_grow(mt->own, mt->nown, sizeof *mt->own);
	mt->kind = pcb_grow(mt->kind, mt->nown, sizeof *mt->kind);
	mt->own[mt->nown] = o;
	mt->kind[mt->nown++] = k;
}

// The copper of the net of the track of mt on its layer but its own,
// and the ends of its other tracks there, into mt.
static void own_copper(const struct router *rt, const struct net_pads *np,
		       struct miter *mt)
{
	const struct pcb_track *t = mt->t;

	for (size_t j = 0; j < np->npad[t->net]; j++) {
		const struct pcb_piece *o = &np->pad[t->net][j];

		if (o->layer < 0 || o->layer == t->layer) {
			own_add(mt, *o, OWN_PAD);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].net == t->net) {
			own_add(mt, pcb_via_piece(&rt->b, &rt->b.via[i]),
				OWN_VIA);
		}
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];

		if (u == t || u->net != t->net || u->layer != t->layer ||
		    !u->n) {
			continue;
		}
		for (size_t j = 1; j < u->n; j++) {
			own_add(mt, pcb_seg_piece(&rt->b, u, j), OWN_RUN);
		}
		for (int e = 0; e < 2; e++) {
			const double *q = u->xy + (e ? (2 * u->n) - 2 : 0);

			mt->end = pcb_grow(mt->end, mt->nend, sizeof *mt->end);
			mt->end[mt->nend++] = (struct pcb_pt){ q[0], q[1] };
		}
	}
}

// Sets mt up to tidy track t, its points p (n of them), copper kept to
// the edge or not.
static void miter_open(const struct router *rt, const struct net_pads *np,
		       struct miter *mt, const struct pcb_track *t, int edge)
{
	memset(mt, 0, sizeof *mt);
	mt->t = t;
	mt->p = t->xy;
	mt->n = t->n;
	mt->edge = edge;
	mt->out = pcb_alloc(4 * t->n * sizeof *mt->out);
	mt->try = pcb_alloc(4 * t->n * sizeof *mt->try);
	own_copper(rt, np, mt);
}

static void miter_close(struct miter *mt)
{
	free(mt->out);
	free(mt->try);
	free(mt->own);
	free(mt->kind);
	free(mt->end);
}

// The turn at point k of p (n points) of two runs at right angles,
// each along x or y or at 45 degrees: 1 left, -1 right; else 0.
static int right_turn(const double *p, size_t n, size_t k)
{
	const double *a = p + (2 * k) - 2;
	double d[4] = { 0, 0, 0, 0 };
	double l1 = 0;
	double l2 = 0;

	if (k < 1 || k + 1 >= n) {
		return 0;
	}
	d[0] = a[2] - a[0];
	d[1] = a[3] - a[1];
	d[2] = a[4] - a[2];
	d[3] = a[5] - a[3];
	l1 = hypot(d[0], d[1]);
	l2 = hypot(d[2], d[3]);
	if (l1 < SAME || l2 < SAME || !pcb_square_run(d[0], d[1]) ||
	    !pcb_square_run(d[2], d[3]) ||
	    fabs((d[0] * d[2]) + (d[1] * d[3])) > MITER_SQUARE * l1 * l2) {
		return 0;
	}
	return (d[0] * d[3]) - (d[1] * d[2]) > 0 ? 1 : -1;
}

// How much of the run from point k of p to its neighbor j (k - 1 or
// k + 1) a cut at k may take: all of it to an end of the track, else
// half, and a third where j turns the same way (a flat stays between
// the two cuts).
static double run_room(const double *p, size_t n, size_t k, size_t j)
{
	double len =
		hypot(p[2 * j] - p[2 * k], p[(2 * j) + 1] - p[(2 * k) + 1]);
	int tk = right_turn(p, n, k);

	if (j == 0 || j + 1 == n) {
		return len;
	}
	return tk && right_turn(p, n, j) == tk ? len / 3 : len / 2;
}

// Appends point q to the points xy (*m of them), unless it is the last.
static void put_point(double *xy, size_t *m, const double q[2])
{
	if (*m &&
	    hypot(xy[(2 * *m) - 2] - q[0], xy[(2 * *m) - 1] - q[1]) < SAME) {
		return;
	}
	xy[2 * *m] = q[0];
	xy[(2 * *m) + 1] = q[1];
	(*m)++;
}

// Whether an end of the track of mt is in piece o.
static int end_in(const struct miter *mt, const struct pcb_piece *o)
{
	for (int e = 0; e < 2; e++) {
		const double *q = mt->p + (e ? (2 * mt->n) - 2 : 0);
		struct pcb_seg qs = { { q[0], q[1] }, { q[0], q[1] } };
		struct pcb_piece qp =
			pcb_new_piece(mt->t->net, mt->t->layer, qs, 0);

		if (pcb_gap(&qp, o) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether point v of the track of mt may go (or move): it is in no pad
// or via of its net (but, with ends set, one an end of the track is in,
// which stays joined there), on no other track's run of its net (but,
// with ends set, in such a pad or via: the run touches what stays,
// keeps_joins), nor in an area of its net: copper is joined there.
static int point_free(const struct router *rt, const struct miter *mt,
		      const double v[2], int ends)
{
	const struct pcb_track *t = mt->t;
	struct pcb_seg at = { { v[0], v[1] }, { v[0], v[1] } };
	struct pcb_piece pt = pcb_new_piece(t->net, t->layer, at, 0);
	int in_end = 0;

	for (size_t j = 0; ends && j < mt->nown; j++) {
		in_end |= mt->kind[j] != OWN_RUN &&
			  pcb_gap(&pt, &mt->own[j]) < PCB_ON &&
			  end_in(mt, &mt->own[j]);
	}
	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];

		if (pcb_gap(&pt, o) >= PCB_ON ||
		    (in_end && (mt->kind[j] == OWN_RUN || end_in(mt, o)))) {
			continue;
		}
		return 0;
	}
	for (size_t l = 0; l < rt->b.nregion; l++) {
		const struct pcb_region *r = &rt->b.region[l];

		if (r->net == t->net && r->layer == t->layer &&
		    v[0] >= r->box[0] - t->w && v[1] >= r->box[1] - t->w &&
		    v[0] <= r->box[2] + t->w && v[1] <= r->box[3] + t->w) {
			return 0;
		}
	}
	return 1;
}

// Whether piece j of the copper of mt's net touches a pad or via of the
// net that the pieces s (ns of them) touch: joined through it.
static int stays_by(const struct miter *mt, size_t j, const struct pcb_piece *s,
		    size_t ns)
{
	for (size_t k = 0; k < mt->nown; k++) {
		const struct pcb_piece *o = &mt->own[k];

		if (k == j || mt->kind[k] == OWN_RUN ||
		    pcb_gap(&mt->own[j], o) >= PCB_TOUCH) {
			continue;
		}
		for (size_t i = 0; i < ns; i++) {
			if (pcb_gap(o, &s[i]) < PCB_TOUCH) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether point q is in a pad or via of the net of the track of mt.
static int in_own_pad(const struct miter *mt, struct pcb_pt q)
{
	struct pcb_seg qs = { q, q };
	struct pcb_piece qp = pcb_new_piece(mt->t->net, mt->t->layer, qs, 0);

	for (size_t k = 0; k < mt->nown; k++) {
		if (mt->kind[k] != OWN_RUN &&
		    pcb_gap(&qp, &mt->own[k]) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether the copper of the track of mt along the runs gone (ngone of
// them) may give way to that along the runs stay (nstay of them; the
// rest of the track stays as it is): no other track of its net ends on
// the copper gone (a tee) but on a run that stays, or in a pad or via
// of its net (joined there, as below), and each pad, via and run of
// its net that touches the copper gone touches what stays, itself or
// through a pad or via of its net (stays_by).
static int keeps_joins(const struct miter *mt, const struct pcb_seg *gone,
		       size_t ngone, const struct pcb_seg *stay, size_t nstay)
{
	const struct pcb_track *t = mt->t;
	struct pcb_piece g[STRAIGHT_RUNS], s[STRAIGHT_RUNS + 2];

	for (size_t i = 0; i < ngone; i++) {
		g[i] = pcb_new_piece(t->net, t->layer, gone[i], t->w);
	}
	for (size_t i = 0; i < nstay; i++) {
		s[i] = pcb_new_piece(t->net, t->layer, stay[i], t->w);
	}
	for (size_t j = 0; j < mt->nend; j++) {
		int on = 0;
		int kept = 0;

		for (size_t i = 0; i < ngone; i++) {
			on |= pcb_seg_dist(mt->end[j], gone[i]) <=
			      (t->w / 2) + PCB_ON;
		}
		for (size_t i = 0; on && i < nstay; i++) {
			kept |= pcb_seg_dist(mt->end[j], stay[i]) <= PCB_ON;
		}
		if (on && !kept && !in_own_pad(mt, mt->end[j])) {
			return 0;
		}
	}
	for (size_t j = 0; j < mt->nown; j++) {
		int on = 0;
		int kept = 0;

		for (size_t i = 0; i < ngone; i++) {
			on |= pcb_gap(&mt->own[j], &g[i]) < PCB_TOUCH;
		}
		for (size_t i = 0; on && i < nstay; i++) {
			kept |= pcb_gap(&mt->own[j], &s[i]) < PCB_TOUCH;
		}
		if (on && !kept && !stays_by(mt, j, s, nstay)) {
			return 0;
		}
	}
	return 1;
}

// Whether the runs along q (nq points) of the track of mt open a sliver
// of no copper between it and other copper of its net: they come nearer
// than the board's clearance without touching it, where the runs gone
// (ngone of them) touched it or came no nearer.
static int opens_sliver(const struct router *rt, const struct miter *mt,
			const struct pcb_seg *gone, size_t ngone,
			const double *q, size_t nq)
{
	const struct pcb_track *t = mt->t;
	double cl = rt->b.clearance - PCB_SLACK;

	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];
		double now = FAR;
		double was = FAR;

		for (size_t k = 1; k < nq; k++) {
			struct pcb_seg sg = { { q[(2 * k) - 2],
						q[(2 * k) - 1] },
					      { q[2 * k], q[(2 * k) + 1] } };
			struct pcb_piece p =
				pcb_new_piece(t->net, t->layer, sg, t->w);

			now = fmin(now, pcb_gap(&p, o));
		}
		if (now <= PCB_TOUCH || now >= cl) {
			continue;
		}
		for (size_t k = 0; k < ngone; k++) {
			struct pcb_piece p =
				pcb_new_piece(t->net, t->layer, gone[k], t->w);

			was = fmin(was, pcb_gap(&p, o));
		}
		if (was <= PCB_TOUCH || was >= cl) {
			return 1;
		}
	}
	return 0;
}

// Whether the run of the track of mt from a to c keeps every rule of
// copper (pcb_piece_legal).
static int run_legal(struct router *rt, const struct miter *mt,
		     const double a[2], const double c[2])
{
	double ac[4] = { a[0], a[1], c[0], c[1] };
	struct pcb_track run = *mt->t;
	struct pcb_piece pc;

	run.xy = ac;
	run.n = 2;
	pc = pcb_seg_piece(&rt->b, &run, 1);
	return pcb_piece_legal(&rt->b, &pc, mt->edge, NULL);
}

// Whether the track of mt laid along points xy (m of them) is square
// (pcb_track_square: of its runs out of its pads, the stubs).
static int track_square(const struct router *rt, const struct miter *mt,
			double *xy, size_t m)
{
	struct pcb_track run = *mt->t;

	run.xy = xy;
	run.n = m;
	return pcb_track_square(&rt->b, &run, NULL);
}

// The turns at right angles or sharp (pcb_sharp_turn) of the points xy
// (n of them): a sharp turn may give way to one at right angles
// (no_worse holds the sharp turns).
static size_t right_turns(const double *xy, size_t n)
{
	size_t r = 0;

	for (size_t k = 1; k + 1 < n; k++) {
		r += right_turn(xy, n, k) != 0 || pcb_sharp_turn(xy, k);
	}
	return r;
}

// The sharp turns (pcb_sharp_turn) of the points xy (n of them) into
// c[0], their short runs (pcb_short_run) into c[1].
static void unfair(const double *xy, size_t n, size_t c[2])
{
	c[0] = c[1] = 0;
	for (size_t k = 1; k < n; k++) {
		if (k + 1 < n && pcb_sharp_turn(xy, k)) {
			c[0]++;
		}
		if (pcb_short_run(xy[2 * k] - xy[(2 * k) - 2],
				  xy[(2 * k) + 1] - xy[(2 * k) - 1])) {
			c[1]++;
		}
	}
}

// Whether the points xy (n of them) turn sharp and run short no more
// often (unfair) than the points was (nwas of them).
static int no_worse(const double *xy, size_t n, const double *was, size_t nwas)
{
	size_t c[2], d[2];

	unfair(xy, n, c);
	unfair(was, nwas, d);
	return c[0] <= d[0] && c[1] <= d[1];
}

// The length of the points xy from point i to point j.
static double run_length(const double *xy, size_t i, size_t j)
{
	double len = 0;

	for (size_t k = i + 1; k <= j; k++) {
		len += hypot(xy[2 * k] - xy[(2 * k) - 2],
			     xy[(2 * k) + 1] - xy[(2 * k) - 1]);
	}
	return len;
}

// How far the track of mt runs from its end at point e (0 or n - 1)
// the way (ux, uy) before a bend, for the stub out of the pad of its
// net it ends in (pcb_stub), to the steps of the layout; 0 if it ends
// in none.
static double end_stub(const struct router *rt, const struct miter *mt,
		       size_t e, double ux, double uy)
{
	const double *q = mt->p + (2 * e);
	struct pcb_seg qs = { { q[0], q[1] }, { q[0], q[1] } };
	struct pcb_piece qp = pcb_new_piece(mt->t->net, mt->t->layer, qs, 0);

	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];
		struct pcb_spot sp;

		if (mt->kind[j] != OWN_PAD || pcb_gap(&qp, o) >= PCB_TOUCH) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[o->part], (size_t)o->pad, &sp);
		return ceil(pcb_stub(&sp, q, ux, uy, mt->t->w) * LAYOUT_UNITS) /
		       LAYOUT_UNITS;
	}
	return 0;
}

// Whether the run from a to c, at 45 degrees, lies in a pad of the net
// of the track of mt: legs in a pad go along x and y (pcb(5) Shape).
static int in_one_pad(const struct miter *mt, const double a[2],
		      const double c[2])
{
	struct pcb_seg sa = { { a[0], a[1] }, { a[0], a[1] } };
	struct pcb_seg sc = { { c[0], c[1] }, { c[0], c[1] } };
	struct pcb_piece pa = pcb_new_piece(mt->t->net, mt->t->layer, sa, 0);
	struct pcb_piece pc = pcb_new_piece(mt->t->net, mt->t->layer, sc, 0);

	if (fabs(c[0] - a[0]) < PCB_SQUARE || fabs(c[1] - a[1]) < PCB_SQUARE) {
		return 0;
	}
	for (size_t j = 0; j < mt->nown; j++) {
		if (mt->kind[j] == OWN_PAD &&
		    pcb_gap(&pa, &mt->own[j]) < PCB_TOUCH &&
		    pcb_gap(&pc, &mt->own[j]) < PCB_TOUCH) {
			return 1;
		}
	}
	return 0;
}

// How far off the line of run o of its net the run from a to c of a
// track w wide lies, where it runs along it (parallel, beside it for
// more than the narrower width, off by less than that width); else -1.
static double runs_along(const double a[2], const double c[2], double w,
			 const struct pcb_piece *o)
{
	const double d[2] = { c[0] - a[0], c[1] - a[1] };
	const double e[2] = { o->bx - o->ax, o->by - o->ay };
	double l = hypot(d[0], d[1]);
	double m = hypot(e[0], e[1]);
	double n = fmin(w, 2 * o->r);
	double off = 0;
	double r[2];

	if (l < PCB_SHORT_RUN || m < PCB_SHORT_RUN ||
	    fabs((d[0] * e[1]) - (d[1] * e[0])) > PCB_SQUARE * l * m) {
		return -1;
	}
	off = fabs(((o->ax - a[0]) * d[1]) - ((o->ay - a[1]) * d[0])) / l;
	r[0] = (((o->ax - a[0]) * d[0]) + ((o->ay - a[1]) * d[1])) / l;
	r[1] = (((o->bx - a[0]) * d[0]) + ((o->by - a[1]) * d[1])) / l;
	return off < n - PCB_SLACK && fmin(fmax(r[0], r[1]),
					   l) - fmax(fmin(r[0], r[1]), 0) >
					      n ?
		       off :
		       -1;
}

// Whether the run from a to c of a track w wide lies on run o of its
// net: parallel, their lines off by less than the narrower width but
// not one, beside each other for more than that width (pcbcheck(1)
// notes it: copper widened).
static int lies_on(const double a[2], const double c[2], double w,
		   const struct pcb_piece *o)
{
	return runs_along(a, c, w, o) >= PCB_SQUARE;
}

// Whether the runs along q (nq points) of the track of mt lie on a run
// of its net (lies_on) that none of the runs gone (ngone) lay on.
static int lays_on(const struct miter *mt, const struct pcb_seg *gone,
		   size_t ngone, const double *q, size_t nq)
{
	double w = mt->t->w;

	for (size_t j = 0; j < mt->nown; j++) {
		const struct pcb_piece *o = &mt->own[j];
		int now = 0;
		int was = 0;

		for (size_t k = 1; mt->kind[j] == OWN_RUN && !now && k < nq;
		     k++) {
			now = lies_on(q + (2 * k) - 2, q + (2 * k), w, o);
		}
		for (size_t k = 0; now && !was && k < ngone; k++) {
			const double ga[2] = { gone[k].a.x, gone[k].a.y };
			const double gc[2] = { gone[k].b.x, gone[k].b.y };

			was = lies_on(ga, gc, w, o);
		}
		if (now && !was) {
			return 1;
		}
	}
	return 0;
}

// The cell, in mm, the copper round a way is looked over in for holes.
#define HOLE_STEP 0.02

// Whether the track of mt laid along xy (np points) for points i to j
// (given way to q, nq of them) leaves more of no copper wholly enclosed
// by its net's copper (pcb_enclosed) near them than it did: an acid trap.
static int opens_hole(const struct router *rt, const struct miter *mt, size_t i,
		      size_t j, const double *q, size_t nq, const double *xy,
		      size_t np)
{
	const struct pcb_track *t = mt->t;
	double pad = (2 * t->w) + rt->b.clearance;
	double box[4] = { FAR, FAR, -FAR, -FAR };

	for (size_t k = 0; k < nq + (j + 1 - i); k++) {
		const double *a = k < nq ? q + (2 * k) :
					   mt->p + (2 * (i + k - nq));

		box[0] = fmin(box[0], a[0] - pad);
		box[1] = fmin(box[1], a[1] - pad);
		box[2] = fmax(box[2], a[0] + pad);
		box[3] = fmax(box[3], a[1] + pad);
	}
	return pcb_enclosed(mt->own, mt->nown, xy, np, t->net, t->layer, t->w,
			    box, HOLE_STEP) >
	       pcb_enclosed(mt->own, mt->nown, mt->p, mt->n, t->net, t->layer,
			    t->w, box, HOLE_STEP);
}

// Whether the points of the track of mt from i to j may give way to the
// points q (nq of them, q[0] point i and the last point j), the rest
// as they are: the points that go free (point_free), the copper joined
// as it was (keeps_joins), with mt->sliver no sliver or hole opened
// (opens_sliver, opens_hole) nor run laid on another of its net
// (lays_on), the runs no longer (but by mt->slack) and legal
// (run_legal), in no pad at 45 degrees (in_one_pad), the track square and with no
// more turns at right angles, sharp turns or short runs (no_worse); if
// so, lays it so in mt->p (from mt->try).
static int span_ok(struct router *rt, struct miter *mt, size_t i, size_t j,
		   const double *q, size_t nq)
{
	struct pcb_seg gone[STRAIGHT_RUNS], stay[STRAIGHT_RUNS + 2];
	size_t ngone = 0;
	size_t nstay = 0;
	size_t m = 0;
	double len = 0;

	for (size_t k = i + 1; !mt->snap && k < j; k++) {
		if (!point_free(rt, mt, mt->p + (2 * k), 1)) {
			return 0;
		}
	}
	for (size_t k = 1; k < nq; k++) {
		len += hypot(q[2 * k] - q[(2 * k) - 2],
			     q[(2 * k) + 1] - q[(2 * k) - 1]);
	}
	if (len > run_length(mt->p, i, j) + mt->slack + SAME) {
		return 0;
	}
	for (size_t k = 0; k < i; k++) {
		put_point(mt->try, &m, mt->p + (2 * k));
	}
	for (size_t k = 0; k < nq; k++) {
		put_point(mt->try, &m, q + (2 * k));
	}
	for (size_t k = j + 1; k < mt->n; k++) {
		put_point(mt->try, &m, mt->p + (2 * k));
	}
	if (right_turns(mt->try, m) > right_turns(mt->p, mt->n) ||
	    !no_worse(mt->try, m, mt->p, mt->n) ||
	    !track_square(rt, mt, mt->try, m)) {
		return 0;
	}
	for (size_t k = i + 1; k <= j; k++) {
		const double *a = mt->p + (2 * k) - 2;

		gone[ngone++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	if (i > 0) {
		const double *a = mt->p + (2 * i) - 2;

		stay[nstay++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	for (size_t k = 1; k < nq; k++) {
		const double *a = q + (2 * k) - 2;

		stay[nstay++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	if (j + 1 < mt->n) {
		const double *a = mt->p + (2 * j);

		stay[nstay++] =
			(struct pcb_seg){ { a[0], a[1] }, { a[2], a[3] } };
	}
	if (!keeps_joins(mt, gone, ngone, stay, nstay) ||
	    (mt->sliver && (opens_sliver(rt, mt, gone, ngone, q, nq) ||
			    lays_on(mt, gone, ngone, q, nq)))) {
		return 0;
	}
	for (size_t k = 1; k < nq; k++) {
		if (!run_legal(rt, mt, q + (2 * k) - 2, q + (2 * k)) ||
		    in_one_pad(mt, q + (2 * k) - 2, q + (2 * k))) {
			return 0;
		}
	}
	if (mt->sliver && opens_hole(rt, mt, i, j, q, nq, mt->try, m)) {
		return 0;
	}
	memcpy(mt->out, mt->try, 2 * m * sizeof *mt->out);
	mt->p = mt->out;
	mt->n = m;
	return 1;
}

// Lays points i to j of the track of mt anew with fewer runs, along x
// or y or at 45 degrees, no longer (span_ok): one run where it is
// straight, else a run along the longer of x and y and one at 45
// degrees, either way round, or the run along x or y in two, the cut
// at 45 degrees between them right past the stub out of the pad an end
// of the track is in (end_stub).  Returns whether it did.
static int straighten_span(struct router *rt, struct miter *mt, size_t i,
			   size_t j)
{
	const double *a = mt->p + (2 * i);
	const double *c = mt->p + (2 * j);
	double dx = c[0] - a[0];
	double dy = c[1] - a[1];
	int alx = fabs(dx) >= fabs(dy); // The longer along x.
	double lng = alx ? fabs(dx) : fabs(dy);
	double sht = alx ? fabs(dy) : fabs(dx);
	double ux = alx ? (dx < 0 ? -1 : 1) : 0;
	double uy = alx ? 0 : (dy < 0 ? -1 : 1);
	double s[4];
	size_t ns = 0;

	if (pcb_square_run(dx, dy)) {
		const double q[4] = { a[0], a[1], c[0], c[1] };

		return j - i > 1 && span_ok(rt, mt, i, j, q, 2);
	}
	if (j - i < 3) {
		// Two runs at least as they are: no fewer.
		return 0;
	}
	// The first run along x or y this long, then the cut, then the
	// rest along x or y.
	s[ns++] = lng - sht;
	s[ns++] = 0;
	if (i == 0) {
		s[ns++] = end_stub(rt, mt, 0, ux, uy);
	}
	if (j + 1 == mt->n) {
		s[ns++] = lng - sht - end_stub(rt, mt, j, -ux, -uy);
	}
	for (size_t k = 0; k < ns; k++) {
		double q[8];
		size_t nq = 0;
		double b1[2] = { a[0] + (s[k] * ux), a[1] + (s[k] * uy) };
		double b2[2] = { b1[0] + (alx ? sht * ux : dx),
				 b1[1] + (alx ? dy : sht * uy) };

		if (s[k] < -SAME || s[k] > lng - sht + SAME) {
			continue;
		}
		put_point(q, &nq, a);
		put_point(q, &nq, b1);
		put_point(q, &nq, b2);
		put_point(q, &nq, c);
		if (nq - 1 < j - i && span_ok(rt, mt, i, j, q, nq)) {
			return 1;
		}
	}
	return 0;
}

// Takes off each point where the track of mt turns right back on its
// line (0 degrees): the copper beyond the next point goes, and the
// point need not be free (point_free) where its joins are kept
// (span_ok, as mt->snap).
static void unturn(struct router *rt, struct miter *mt)
{
	for (size_t k = 1; k + 1 < mt->n; k++) {
		const double *a = mt->p + (2 * k) - 2;
		double ux = a[2] - a[0];
		double uy = a[3] - a[1];
		double vx = a[4] - a[2];
		double vy = a[5] - a[3];
		const double q[4] = { a[0], a[1], a[4], a[5] };
		int ok = 0;

		if (fabs((ux * vy) - (uy * vx)) >= SAME * hypot(ux, uy) ||
		    (ux * vx) + (uy * vy) >= 0) {
			continue;
		}
		mt->snap = 1;
		ok = span_ok(rt, mt, k - 1, k + 1, q, 2);
		mt->snap = 0;
		if (ok) {
			k = 0;
		}
	}
}

// Lays track i anew without its turns right back (unturn), then with
// the fewest runs that keep every rule, no longer (straighten_span over
// each stretch of up to STRAIGHT_RUNS runs, the longest first, again
// while it takes any off); returns the runs taken off.
static size_t straighten_track(struct router *rt, const struct net_pads *np,
			       size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t was = t->n;
	int more = 1;

	if (t->n < 3) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	mt.sliver = 1;
	unturn(rt, &mt);
	while (more) {
		more = 0;
		for (size_t a = 0; !more && a + 2 < mt.n; a++) {
			for (size_t c = a + STRAIGHT_RUNS < mt.n ?
						a + STRAIGHT_RUNS :
						mt.n - 1;
			     !more && c > a + 1; c--) {
				// mt.out holds the points once they
				// change: tried in mt.try.
				more = straighten_span(rt, &mt, a, c);
			}
		}
	}
	if (mt.n < was) {
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.n;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return was - t->n;
}

// Whether run k of the points xy of the track of mt is a jog: shorter
// than the track is wide, and short (under PCB_SHORT_RUN) or not in one
// pad or via of its net, whose copper it is.
static int is_jog(const struct miter *mt, const double *xy, size_t k)
{
	const double *a = xy + (2 * k);
	struct pcb_seg sa = { { a[0], a[1] }, { a[0], a[1] } };
	struct pcb_seg sc = { { a[2], a[3] }, { a[2], a[3] } };
	struct pcb_piece pa = pcb_new_piece(mt->t->net, mt->t->layer, sa, 0);
	struct pcb_piece pc = pcb_new_piece(mt->t->net, mt->t->layer, sc, 0);

	double len = hypot(a[2] - a[0], a[3] - a[1]);

	if (len >= mt->t->w - SAME) {
		return 0;
	}
	for (size_t j = 0; len >= PCB_SHORT_RUN && j < mt->nown; j++) {
		if (mt->kind[j] != OWN_RUN &&
		    pcb_gap(&pa, &mt->own[j]) < PCB_TOUCH &&
		    pcb_gap(&pc, &mt->own[j]) < PCB_TOUCH) {
			return 0;
		}
	}
	return 1;
}

// The jogs (is_jog) of the points xy (n of them) of the track of mt.
static size_t jogs(const struct miter *mt, const double *xy, size_t n)
{
	size_t c = 0;

	for (size_t k = 0; k + 1 < n; k++) {
		c += is_jog(mt, xy, k) != 0;
	}
	return c;
}

// Whether way w round a jog of the track of mt leaves it fewer jogs
// (jogs) and no more runs; laid in buf.
static int unjogs(const struct miter *mt, const struct pcb_jog_way *w,
		  double *buf)
{
	size_t m = 0;

	for (size_t k = 0; k < w->i; k++) {
		put_point(buf, &m, mt->p + (2 * k));
	}
	for (size_t k = 0; k < w->nq; k++) {
		put_point(buf, &m, w->q + (2 * k));
	}
	for (size_t k = w->j + 1; k < mt->n; k++) {
		put_point(buf, &m, mt->p + (2 * k));
	}
	return m <= mt->n && jogs(mt, buf, m) < jogs(mt, mt->p, mt->n);
}

// Lays track i anew without its jogs (is_jog), one at a time, by the
// first way round it (pcb_jog_ways) that leaves the track fewer jogs
// and no more runs (unjogs), and keeps every rule (span_ok), while one
// does; returns the jogs gone.
static size_t unjog_track(struct router *rt, const struct net_pads *np,
			  size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct pcb_jog_way way[JOG_WAYS];
	struct miter mt;
	double *buf = NULL;
	size_t had = 0;
	size_t now = 0;
	int more = 1;

	if (t->n < 3) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	mt.sliver = 1;
	had = jogs(&mt, mt.p, mt.n);
	buf = pcb_alloc(2 * (t->n + PCB_JOG_REACH + 3) * sizeof *buf);
	while (more && had) {
		more = 0;
		for (size_t k = 0; !more && k + 1 < mt.n; k++) {
			size_t nw = 0;

			if (!is_jog(&mt, mt.p, k)) {
				continue;
			}
			nw = pcb_jog_ways(mt.p, mt.n, k, way, JOG_WAYS);
			for (size_t w = 0; !more && w < nw; w++) {
				// mt.out holds the points once they
				// change: tried in mt.try.
				// The points given up may lie on other
				// copper of the net (at a tee): its
				// joins are kept all the same (span_ok).
				mt.snap = 1;
				more = unjogs(&mt, &way[w], buf) &&
				       span_ok(rt, &mt, way[w].i, way[w].j,
					       way[w].q, way[w].nq);
				mt.snap = 0;
			}
		}
	}
	free(buf);
	if (mt.p != t->xy) {
		size_t m = 1;

		// Runs a way leaves going on one way made one: the copper
		// as it is.
		for (size_t k = 1; k < mt.n; k++) {
			if (k + 1 < mt.n &&
			    straight_on(mt.out + (2 * m) - 2, mt.out + (2 * k),
					mt.out + (2 * k) + 2)) {
				continue;
			}
			mt.out[2 * m] = mt.out[2 * k];
			mt.out[(2 * m) + 1] = mt.out[(2 * k) + 1];
			m++;
		}
		mt.n = m;
		now = jogs(&mt, mt.p, mt.n);
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.n;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	} else {
		now = had;
	}
	miter_close(&mt);
	return had > now ? had - now : 0;
}

// Where the line through a the way d meets the line through b the way
// e, into x; whether they meet (not parallel).
static int lines_meet(const double a[2], const double d[2], const double b[2],
		      const double e[2], double x[2])
{
	double c = (d[0] * e[1]) - (d[1] * e[0]);
	double s = 0;

	if (fabs(c) < SAME * hypot(d[0], d[1]) * hypot(e[0], e[1])) {
		return 0;
	}
	s = (((b[0] - a[0]) * e[1]) - ((b[1] - a[1]) * e[0])) / c;
	x[0] = a[0] + (s * d[0]);
	x[1] = a[1] + (s * d[1]);
	return 1;
}

// Of run j (from point j - 1 to j) of the track of mt and run o of other
// copper of its net, parallel, their middle lines nearer than the
// narrower width but not one, side by side along a stretch: whether
// the run laid on o's line, its ends where the runs before and after it
// (their ways kept) meet that line, keeps every rule (span_ok, the
// points that go on o's copper, still joined there by it, the track no
// more than the offset longer).
static int snap_run(struct router *rt, struct miter *mt, size_t j,
		    const struct pcb_piece *o)
{
	const double *a = mt->p + (2 * j) - 2;
	const double d[2] = { a[2] - a[0], a[3] - a[1] };
	double e[2] = { o->bx - o->ax, o->by - o->ay };
	double oa[2] = { o->ax, o->ay };
	double l = hypot(d[0], d[1]);
	double m = hypot(e[0], e[1]);
	double off = 0;
	double r[2];
	double q[8];
	double x[2][2];
	size_t nq = 0;
	size_t i = j >= 2 ? j - 2 : 0;
	size_t k = j + 1 < mt->n ? j + 1 : j;
	int ok = 0;

	if (l < SAME || m < SAME ||
	    fabs((d[0] * e[1]) - (d[1] * e[0])) > PCB_SQUARE * l * m) {
		return 0;
	}
	off = fabs(((o->ax - a[0]) * d[1]) - ((o->ay - a[1]) * d[0])) / l;
	r[0] = (((o->ax - a[0]) * d[0]) + ((o->ay - a[1]) * d[1])) / l;
	r[1] = (((o->bx - a[0]) * d[0]) + ((o->by - a[1]) * d[1])) / l;
	if (off < PCB_SQUARE || off >= fmin(mt->t->w, 2 * o->r) - SAME ||
	    fmin(fmax(r[0], r[1]), l) - fmax(fmin(r[0], r[1]), 0) <
		    PCB_SHORT_RUN) {
		return 0;
	}
	for (int s = 0; s < 2; s++) {
		size_t at = s ? j : j - 1; // The point moved.
		size_t by = s ? k : i; // The point of the run kept.
		const double *pa = mt->p + (2 * at);
		const double *pb = mt->p + (2 * by);
		double f[2] = { pa[0] - pb[0], pa[1] - pb[1] };

		if (at == by) {
			// An end of the track: only where it lies on the line.
			if (fabs(((pa[0] - oa[0]) * e[1]) -
				 ((pa[1] - oa[1]) * e[0])) /
				    m >
			    SAME) {
				return 0;
			}
			x[s][0] = pa[0];
			x[s][1] = pa[1];
			continue;
		}
		if (!lines_meet(pb, f, oa, e, x[s]) ||
		    ((x[s][0] - pb[0]) * f[0]) + ((x[s][1] - pb[1]) * f[1]) <
			    -SAME) {
			return 0;
		}
	}
	if (i < j - 1) {
		put_point(q, &nq, mt->p + (2 * i));
	}
	put_point(q, &nq, x[0]);
	put_point(q, &nq, x[1]);
	if (k > j) {
		put_point(q, &nq, mt->p + (2 * k));
	}
	mt->snap = 1;
	mt->slack = off;
	ok = nq >= 2 && span_ok(rt, mt, i, k, q, nq);
	mt->snap = 0;
	mt->slack = 0;
	return ok;
}

// Lays each run of track i that lies on other copper of its net, off
// its line by less than the narrower width, on that line (snap_run):
// the copper no wider there than a track.  Returns the runs so laid.
static size_t snap_track(struct router *rt, const struct net_pads *np, size_t i,
			 int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t got = 0;
	int more = 1;

	if (t->n < 2) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	mt.sliver = 1;
	for (size_t tries = 0; more && tries < 2 * t->n; tries++) {
		more = 0;
		for (size_t j = 1; !more && j < mt.n; j++) {
			for (size_t o = 0; !more && o < mt.nown; o++) {
				// mt.out holds the points once they
				// change: tried in mt.try.
				more = mt.kind[o] == OWN_RUN &&
				       snap_run(rt, &mt, j, &mt.own[o]);
			}
		}
		got += (size_t)more;
	}
	if (got) {
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.n;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return got;
}

// Whether the cut of corner k from a to c keeps every rule: the point
// of the corner may go (point_free, in no pad of its net at all), the
// copper joined as it was (keeps_joins), its run at 45 degrees legal
// (run_legal) and the track square (pad stubs not shortened), with no
// more sharp turns or short runs (no_worse).
static int cut_ok(struct router *rt, struct miter *mt, size_t k,
		  const double a[2], const double c[2])
{
	const double *v = mt->p + (2 * k);
	const double *prev = mt->out + (2 * mt->m) - 2;
	const double *next = mt->p + (2 * k) + 2;
	const struct pcb_seg gone[2] = { { { a[0], a[1] }, { v[0], v[1] } },
					 { { v[0], v[1] }, { c[0], c[1] } } };
	const struct pcb_seg stay[3] = {
		{ { prev[0], prev[1] }, { a[0], a[1] } },
		{ { a[0], a[1] }, { c[0], c[1] } },
		{ { c[0], c[1] }, { next[0], next[1] } }
	};
	size_t m = mt->m;

	if (!keeps_joins(mt, gone, 2, stay, 3) || !run_legal(rt, mt, a, c)) {
		return 0;
	}
	memcpy(mt->try, mt->out, 2 * mt->m * sizeof *mt->try);
	put_point(mt->try, &m, a);
	put_point(mt->try, &m, c);
	for (size_t j = k + 1; j < mt->n; j++) {
		put_point(mt->try, &m, mt->p + (2 * j));
	}
	return no_worse(mt->try, m, mt->p, mt->n) &&
	       track_square(rt, mt, mt->try, m);
}

// The ends of the cut of corner k of the track of mt with legs leg
// long along its runs (unit vectors u), into a and c, along x and y
// alike to the steps of the layout so the cut runs at 45 degrees as
// written; returns whether the cut keeps every rule (cut_ok).
static int try_leg(struct router *rt, struct miter *mt, size_t k,
		   const double u[4], double leg, double a[2], double c[2])
{
	const double *v = mt->p + (2 * k);

	for (int i = 0; i < 2; i++) {
		a[i] = v[i] - (round(u[i] * leg * LAYOUT_UNITS) / LAYOUT_UNITS);
		c[i] = v[i] +
		       (round(u[2 + i] * leg * LAYOUT_UNITS) / LAYOUT_UNITS);
	}
	return cut_ok(rt, mt, k, a, c);
}

// Whether d, of length l, runs along the unit vector u.
static int along(const double d[2], double l, const double u[2])
{
	return l > SAME && fabs((d[0] / l) - u[0]) < MITER_SQUARE &&
	       fabs((d[1] / l) - u[1]) < MITER_SQUARE;
}

// The leg of the cut of the corner at v of the track of mt, its runs
// along the unit vectors u, concentric with the cut of the nearest
// corner inside it (of a track on its layer turning the same ways and
// cut, the runs of the two no further apart than the room the tracks
// take and MITER_BESIDE widths): the two cuts as far apart as the
// nearer of the two pairs of runs, so the innermost cut of a bus sets
// the others'.  Into *leg; returns whether there is one.
static int concentric_leg(const struct router *rt, const struct miter *mt,
			  const double v[2], const double u[4], double *leg)
{
	const struct pcb_track *t = mt->t;
	double best = FAR;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *o = &rt->b.track_[i];

		for (size_t j = 1;
		     o != t && o->layer == t->layer && j + 2 < o->n; j++) {
			// The cut from point j to j + 1, between runs along u.
			const double *a = o->xy + (2 * j);
			double d[6] = {
				a[0] - a[-2], a[1] - a[-1], a[2] - a[0],
				a[3] - a[1],  a[4] - a[2],  a[5] - a[3]
			};
			double leg_o = hypot(d[2], d[3]) / sqrt(2);
			const double cv[2] = { a[0] + (leg_o * u[0]),
					       a[1] + (leg_o * u[1]) };
			// Its corner from this one, along u and across.
			double s1 = ((cv[0] - v[0]) * u[0]) +
				    ((cv[1] - v[1]) * u[1]);
			double s2 = ((cv[0] - v[0]) * u[2]) +
				    ((cv[1] - v[1]) * u[3]);
			double gap = fmin(fabs(s1), fabs(s2));

			if (!along(d, hypot(d[0], d[1]), u) ||
			    !along(d + 4, hypot(d[4], d[5]), u + 2) ||
			    fabs(d[2] - (leg_o * (u[0] + u[2]))) > PCB_SQUARE ||
			    fabs(d[3] - (leg_o * (u[1] + u[3]))) > PCB_SQUARE ||
			    s1 >= 0 || s2 <= 0 || gap < SAME ||
			    fmax(fabs(s1), fabs(s2)) - ((t->w + o->w) / 2) >
				    MITER_BESIDE * t->w ||
			    fabs(s1) + fabs(s2) >= best) {
				continue;
			}
			best = fabs(s1) + fabs(s2);
			*leg = leg_o - (s1 - s2) + copysign(sqrt(2) * gap, s1);
		}
	}
	return best < FAR;
}

// Cuts corner k of the track of mt with a run at 45 degrees, the legs
// concentric with the cut inside it (concentric_leg) where that fits,
// else as long as fit (try_leg), up to MITER_LONG track widths, the
// room its runs leave, and no shorter than MITER_SHORT: the longest if
// it fits, else the shortest if it does, and between the two the
// longest found by halving to MITER_STEP; puts its points on mt->out.
// Returns whether it cut it.
static int miter_corner(struct router *rt, struct miter *mt, size_t k)
{
	const double *v = mt->p + (2 * k);
	double w = mt->t->w;
	double u[4] = { v[0] - v[-2], v[1] - v[-1], v[2] - v[0], v[3] - v[1] };
	double l1 = hypot(u[0], u[1]);
	double l2 = hypot(u[2], u[3]);
	double room = fmin(run_room(mt->p, mt->n, k, k - 1),
			   run_room(mt->p, mt->n, k, k + 1));
	double hi = fmin(room, MITER_LONG * w);
	double lo = MITER_SHORT * w;
	double cl = 0;
	double a[2], c[2], best[4];

	for (int i = 0; i < 4; i++) {
		u[i] /= i < 2 ? l1 : l2;
	}
	if (concentric_leg(rt, mt, v, u, &cl) && cl >= lo - SAME &&
	    try_leg(rt, mt, k, u, fmin(cl, room), a, c)) {
		put_point(mt->out, &mt->m, a);
		put_point(mt->out, &mt->m, c);
		return 1;
	}
	if (hi < lo - SAME) {
		put_point(mt->out, &mt->m, v);
		return 0;
	}
	if (!try_leg(rt, mt, k, u, hi, a, c)) {
		if (!try_leg(rt, mt, k, u, lo, a, c)) {
			put_point(mt->out, &mt->m, v);
			return 0;
		}
		best[0] = a[0];
		best[1] = a[1];
		best[2] = c[0];
		best[3] = c[1];
		while (hi - lo > MITER_STEP * w) {
			double mid = (lo + hi) / 2;

			if (try_leg(rt, mt, k, u, mid, a, c)) {
				lo = mid;
				best[0] = a[0];
				best[1] = a[1];
				best[2] = c[0];
				best[3] = c[1];
			} else {
				hi = mid;
			}
		}
		a[0] = best[0];
		a[1] = best[1];
		c[0] = best[2];
		c[1] = best[3];
	}
	put_point(mt->out, &mt->m, a);
	put_point(mt->out, &mt->m, c);
	return 1;
}

// Cuts each corner of track i at right angles with a run at 45 degrees
// where it fits (miter_corner); returns the corners cut.
static size_t miter_track(struct router *rt, const struct net_pads *np,
			  size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t cut = 0;

	if (t->n < 3) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	put_point(mt.out, &mt.m, t->xy);
	for (size_t k = 1; k + 1 < t->n; k++) {
		// A corner in a pad is the pad's copper.
		if (right_turn(t->xy, t->n, k) &&
		    point_free(rt, &mt, t->xy + (2 * k), 0)) {
			cut += (size_t)miter_corner(rt, &mt, k);
		} else {
			put_point(mt.out, &mt.m, t->xy + (2 * k));
		}
	}
	put_point(mt.out, &mt.m, t->xy + (2 * t->n) - 2);
	if (cut) {
		free(t->xy);
		t->xy = mt.out;
		t->n = mt.m;
		mt.out = NULL;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return cut;
}

// Where the line through a along u and that through b along v meet,
// into x; returns whether they do (are not parallel).
static int meet(const double a[2], const double u[2], const double b[2],
		const double v[2], double x[2])
{
	double d = (u[0] * v[1]) - (u[1] * v[0]);
	double s = 0;

	if (fabs(d) < SAME) {
		return 0;
	}
	s = (((b[0] - a[0]) * v[1]) - ((b[1] - a[1]) * v[0])) / d;
	x[0] = a[0] + (s * u[0]);
	x[1] = a[1] + (s * u[1]);
	return 1;
}

// Point b moved by d, along x and y alike to the steps of the layout
// (where d is at 45 degrees, it stays so), into x.
static void step_to(const double b[2], const double d[2], double x[2])
{
	double m = round(fabs(d[0]) * LAYOUT_UNITS) / LAYOUT_UNITS;
	double r = round(fabs(d[1]) * LAYOUT_UNITS) / LAYOUT_UNITS;

	if (fabs(fabs(d[0]) - fabs(d[1])) < PCB_SQUARE) {
		r = m;
	}
	x[0] = b[0] + copysign(m, d[0]);
	x[1] = b[1] + copysign(r, d[1]);
}

// Cuts corner k of the track of mt, which a cut in place does not fit
// (the run before it the stub out of a pad, say), with a run at 45
// degrees legs leg long from the corner on, the run after it moved out
// by leg along the run before it, the run after that taking up the
// move (back: the same the other way along the track).  The cut and
// the moved run must keep every rule (span_ok), the track no more than
// MITER_PUSH legs longer.  Returns whether it did.
static int push_cut(struct router *rt, struct miter *mt, size_t k, int back,
		    double leg)
{
	size_t n = mt->n;
	size_t kk = back ? n - 1 - k : k; // k seen from the end walked from
	double p[4][2], u[3][2], e[2], x[2], d[2], q[8];
	int ok = 0;

	if (kk < 1 || kk + 2 >= n) {
		return 0;
	}
	for (size_t i = 0; i < 4; i++) {
		size_t o = back ? n - 1 - (kk - 1 + i) : kk - 1 + i;

		p[i][0] = mt->p[2 * o];
		p[i][1] = mt->p[(2 * o) + 1];
	}
	for (size_t i = 0; i < 3; i++) {
		double l = hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]);

		if (l < SAME) {
			return 0;
		}
		u[i][0] = (p[i + 1][0] - p[i][0]) / l;
		u[i][1] = (p[i + 1][1] - p[i][1]) / l;
	}
	d[0] = leg * (u[0][0] + u[1][0]);
	d[1] = leg * (u[0][1] + u[1][1]);
	step_to(p[1], d, e);
	if (!meet(e, u[1], p[2], u[2], x)) {
		return 0;
	}
	d[0] = x[0] - p[2][0];
	d[1] = x[1] - p[2][1];
	step_to(p[2], d, x);
	if (((p[3][0] - x[0]) * u[2][0]) + ((p[3][1] - x[1]) * u[2][1]) <
		    SAME ||
	    ((x[0] - e[0]) * u[1][0]) + ((x[1] - e[1]) * u[1][1]) < SAME) {
		return 0;
	}
	for (size_t i = 0; i < 4; i++) {
		const double *r = i == 0 ? p[1] :
				  i == 1 ? e :
				  i == 2 ? x :
					   p[3];
		size_t o = back ? 3 - i : i;

		q[2 * o] = r[0];
		q[(2 * o) + 1] = r[1];
	}
	mt->slack = MITER_PUSH * leg;
	ok = back ? span_ok(rt, mt, k - 2, k, q, 4) :
		    span_ok(rt, mt, k, k + 2, q, 4);
	mt->slack = 0;
	return ok;
}

// Cuts each corner of track i at right angles left by miter_track, the
// last first, by moving a run out (push_cut): the legs the longest
// that fit up to
// MITER_LONG track widths and the room the run moved leaves (run_room,
// for the cut of its other corner too, which is left to miter_track),
// shrinking by MITER_SHRINK down to MITER_SHORT; returns the corners
// cut.
static size_t push_track(struct router *rt, const struct net_pads *np, size_t i,
			 int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t cut = 0;
	double hi = MITER_LONG * t->w;
	double lo = MITER_SHORT * t->w;

	if (t->n < 4) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	for (size_t k = mt.n - 2; k >= 1; k--) {
		int done = 0;

		if (!right_turn(mt.p, mt.n, k) ||
		    !point_free(rt, &mt, mt.p + (2 * k), 0)) {
			continue;
		}
		for (int back = 0; !done && back < 2; back++) {
			double room =
				run_room(mt.p, mt.n, k, back ? k - 1 : k + 1);

			for (double leg = fmin(hi, room);
			     !done && leg > lo - SAME;
			     leg = leg > lo ? fmax(lo, leg * MITER_SHRINK) :
					      0) {
				done = push_cut(rt, &mt, k, back, leg);
			}
			// The corner the moved run ends at is the next
			// one: it is cut in place, after (miter_track).
			if (done && back && k > 1) {
				k--;
			}
		}
		cut += (size_t)done;
	}
	if (cut) {
		free(t->xy);
		t->xy = pcb_alloc(2 * mt.n * sizeof *t->xy);
		memcpy(t->xy, mt.p, 2 * mt.n * sizeof *t->xy);
		t->n = mt.n;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return cut;
}

// Cuts anew each cut of a corner of track i (a run at 45 degrees between
// two at right angles) whose legs are not those concentric with the
// cut inside it (concentric_leg, to MITER_STEP widths), where that
// fits (span_ok);
// returns the cuts laid anew.
static size_t recut_track(struct router *rt, const struct net_pads *np,
			  size_t i, int edge)
{
	struct pcb_track *t = &rt->b.track_[i];
	struct miter mt;
	size_t cut = 0;

	if (t->n < 4) {
		return 0;
	}
	miter_open(rt, np, &mt, t, edge);
	for (size_t j = 1; j + 2 < mt.n; j++) {
		const double *a = mt.p + (2 * j);
		const double d[6] = { a[0] - a[-2], a[1] - a[-1], a[2] - a[0],
				      a[3] - a[1],  a[4] - a[2],  a[5] - a[3] };
		double l0 = hypot(d[0], d[1]);
		double l2 = hypot(d[4], d[5]);
		double leg = hypot(d[2], d[3]) / sqrt(2);
		double u[4], v[2], q[8], to = 0;

		if (l0 < SAME || l2 < SAME) {
			continue;
		}
		for (int e = 0; e < 2; e++) {
			u[e] = d[e] / l0;
			u[2 + e] = d[4 + e] / l2;
			v[e] = a[e] + (leg * u[e]);
		}
		if (fabs((u[0] * u[2]) + (u[1] * u[3])) > MITER_SQUARE ||
		    !pcb_square_run(d[0], d[1]) ||
		    fabs(d[2] - (leg * (u[0] + u[2]))) > PCB_SQUARE ||
		    fabs(d[3] - (leg * (u[1] + u[3]))) > PCB_SQUARE ||
		    !concentric_leg(rt, &mt, v, u, &to) ||
		    fabs(to - leg) < MITER_STEP * t->w ||
		    to < MITER_SHORT * t->w || to > fmin(l0, l2) + leg) {
			continue;
		}
		q[0] = a[-2];
		q[1] = a[-1];
		q[6] = a[4];
		q[7] = a[5];
		for (int e = 0; e < 2; e++) {
			q[2 + e] = v[e] - (round(u[e] * to * LAYOUT_UNITS) /
					   LAYOUT_UNITS);
			q[4 + e] = v[e] + (round(u[2 + e] * to * LAYOUT_UNITS) /
					   LAYOUT_UNITS);
		}
		mt.slack = fmax(0, (2 - sqrt(2)) * (leg - to));
		cut += (size_t)span_ok(rt, &mt, j - 1, j + 2, q, 4);
		mt.slack = 0;
	}
	if (cut) {
		free(t->xy);
		t->xy = pcb_alloc(2 * mt.n * sizeof *t->xy);
		memcpy(t->xy, mt.p, 2 * mt.n * sizeof *t->xy);
		t->n = mt.n;
		pcb_index_stale(&rt->b);
	}
	miter_close(&mt);
	return cut;
}

// Whether the copper of connection l may be tidied: the round's own
// (not a block's), legal and square, of no pair, neck or statement's
// track.
static int may_tidy(const struct router *rt, long l)
{
	int n = rt->b.link[l].net;
	int any = 0;

	if (n < 0 || ((size_t)l >= rt->ours && (size_t)l < rt->nkept) ||
	    in_pair(rt, n) || pcb_is_neck(&rt->b, l) ||
	    pcb_link_stated(&rt->b, l)) {
		return 0;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link != l) {
			continue;
		}
		if (!pcb_track_square(&rt->b, t, NULL)) {
			return 0;
		}
		any |= t->n > 2;
	}
	return any && pcb_link_legal(&rt->b, l, !alone(rt), NULL);
}

// The pads of each net of b, into np.
static void net_pads(const struct pcb *b, struct net_pads *np)
{
	np->pad = pcb_alloc((b->nnet + 1) * sizeof *np->pad);
	np->npad = pcb_alloc((b->nnet + 1) * sizeof *np->npad);
	memset(np->pad, 0, (b->nnet + 1) * sizeof *np->pad);
	memset(np->npad, 0, (b->nnet + 1) * sizeof *np->npad);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			int n = pcb_net_of(b, q, k);

			if (n < 0) {
				continue;
			}
			np->pad[n] = pcb_grow(np->pad[n], np->npad[n],
					      sizeof *np->pad[n]);
			np->pad[n][np->npad[n]++] = pcb_pad_piece(b, q, k);
		}
	}
}

// Frees the pads of each net of b (net_pads) in np.
static void free_net_pads(const struct pcb *b, struct net_pads *np)
{
	for (size_t n = 0; n < b->nnet; n++) {
		free(np->pad[n]);
	}
	free(np->pad);
	free(np->npad);
	np->pad = NULL;
	np->npad = NULL;
}

// Whether the tracks of connection l, tidied, turn sharp and run short
// no more often than as they were (was, in their order).
static int tidier(const struct router *rt, size_t l,
		  const struct pcb_track *was)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link != (long)l) {
			continue;
		}
		if (!no_worse(t->xy, t->n, was[k].xy, was[k].n)) {
			return 0;
		}
		k++;
	}
	return 1;
}

// Tidies the copper of connection l: in the first pass each track laid
// with the fewest runs that keep every rule (straighten_track) and
// without its jogs (unjog_track), its runs on other tracks of its net
// laid on their lines (snap_track), then each corner at right angles
// cut with a run at 45 degrees where it fits (miter_track), else by
// moving a run out (push_track), and the corners that leaves cut; in
// later passes each cut cut anew concentric with the one inside it
// (recut_track).  The connection is then held to every rule of its
// copper as a whole (pcb_link_legal) and to starve no pad of spokes
// (starves), and each track to no more sharp
// turns or short runs (no_worse), else laid back as it was.  Adds the
// runs taken off, the corners cut, those cut anew, the jogs gone and
// the runs laid on others to got.
static void tidy_link(struct router *rt, const struct net_pads *np, size_t l,
		      int pass, size_t got[5])
{
	struct guard g;
	struct pcb_track *was = NULL;
	size_t nwas = 0;
	size_t did[4] = { 0, 0, 0, 0 };

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		struct pcb_track t = rt->b.track_[i];
		size_t pushed = 0;

		if (t.link != (long)l) {
			continue;
		}
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		memcpy(t.xy, rt->b.track_[i].xy, 2 * t.n * sizeof *t.xy);
		was = pcb_grow(was, nwas, sizeof *was);
		was[nwas++] = t;
		if (pass) {
			did[1] += recut_track(rt, np, i, !alone(rt));
			continue;
		}
		did[0] += straighten_track(rt, np, i, !alone(rt));
		did[2] += unjog_track(rt, np, i, !alone(rt));
		did[3] += snap_track(rt, np, i, !alone(rt));
		did[1] += miter_track(rt, np, i, !alone(rt));
		pushed = push_track(rt, np, i, !alone(rt));
		if (pushed) {
			did[1] += pushed + miter_track(rt, np, i, !alone(rt));
		}
	}
	if ((did[0] || did[1] || did[2] || did[3]) &&
	    (!pcb_link_legal(&rt->b, (long)l, !alone(rt), NULL) ||
	     !tidier(rt, l, was) || starves(rt, (long)l, &g))) {
		size_t k = 0;

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			struct pcb_track *t = &rt->b.track_[i];

			if (t->link == (long)l) {
				free(t->xy);
				*t = was[k];
				was[k++].xy = NULL;
			}
		}
		pcb_index_stale(&rt->b);
		did[0] = did[1] = did[2] = did[3] = 0;
	}
	for (size_t k = 0; k < nwas; k++) {
		free(was[k].xy);
	}
	free(was);
	got[0] += did[0];
	got[pass ? 2 : 1] += did[1];
	got[3] += did[2];
	got[4] += did[3];
}

// The pad of net n on layer y whose center is point q, into *o;
// whether there is one.
static int pad_centered(const struct router *rt, const struct net_pads *np,
			int n, int y, const double *q, struct pcb_piece *o)
{
	for (size_t k = 0; n >= 0 && k < np->npad[n]; k++) {
		const struct pcb_piece *p = &np->pad[n][k];
		struct pcb_spot sp;

		pcb_spot(&rt->b, &rt->b.part[p->part], (size_t)p->pad, &sp);
		if ((sp.layer < 0 || sp.layer == y) &&
		    hypot(sp.x - q[0], sp.y - q[1]) < SAME) {
			*o = *p;
			return 1;
		}
	}
	return 0;
}

// Whether copper w wide (0 a point) at point q touches pad o.
static int touches_pad(const struct pcb_piece *o, const double *q, double w)
{
	struct pcb_seg qs = { { q[0], q[1] }, { q[0], q[1] } };
	struct pcb_piece qp = pcb_new_piece(o->net, o->layer, qs, w);

	return pcb_gap(&qp, o) < PCB_TOUCH;
}

// Where the ray from point p the way of run a to p first meets the
// line of a run of track t (but in pad o), into h; its length along
// the ray, or -1 if it meets none (h then NAN).
static double ray_meets(const double *a, const double *p,
			const struct pcb_track *t, const struct pcb_piece *o,
			double h[2])
{
	double dx = p[0] - a[0];
	double dy = p[1] - a[1];
	double l = hypot(dx, dy);
	double best = -1;

	h[0] = h[1] = NAN;
	if (l < SAME) {
		return -1;
	}
	dx /= l;
	dy /= l;
	for (size_t k = 1; k < t->n; k++) {
		const double *s = t->xy + (2 * k) - 2;
		double ex = s[2] - s[0];
		double ey = s[3] - s[1];
		double den = (dx * ey) - (dy * ex);
		double r = 0;
		double u = 0;
		double q[2];

		if (fabs(den) < SAME * hypot(ex, ey)) {
			continue;
		}
		r = (((s[0] - p[0]) * ey) - ((s[1] - p[1]) * ex)) / den;
		u = (((s[0] - p[0]) * dy) - ((s[1] - p[1]) * dx)) / den;
		q[0] = p[0] + (r * dx);
		q[1] = p[1] + (r * dy);
		if (r < -SAME || u < -SAME || u > 1 + SAME ||
		    touches_pad(o, q, t->w) || (best >= 0 && r >= best)) {
			continue;
		}
		best = fmax(r, 0);
		h[0] = q[0];
		h[1] = q[1];
	}
	return best;
}

// Lays track u, whose last point is the center of pad o, anew to end
// as a tee on track t (of its net, leaving o): through its points to
// one, then straight on the way of the run into it to meet a run of t
// out of o (ray_meets), the shortest so, shorter than it was; the
// points into xy (room for u's), their number, 0 if none.
static size_t tee_onto(const struct pcb_track *u, const struct pcb_track *t,
		       const struct pcb_piece *o, double *xy, double h[2])
{
	double len = 0;
	double best = FAR;
	size_t m = 0;

	for (size_t k = 1; k < u->n; k++) {
		len += hypot(u->xy[2 * k] - u->xy[(2 * k) - 2],
			     u->xy[(2 * k) + 1] - u->xy[(2 * k) - 1]);
	}
	for (size_t k = 1; k + 1 < u->n; k++) {
		const double *p = u->xy + (2 * k);
		double at[2];
		double r = ray_meets(p - 2, p, t, o, at);
		double l = 0;

		if (r < 0) {
			continue;
		}
		for (size_t j = 1; j <= k; j++) {
			l += hypot(u->xy[2 * j] - u->xy[(2 * j) - 2],
				   u->xy[(2 * j) + 1] - u->xy[(2 * j) - 1]);
		}
		l += r;
		if (l < len - SAME && l < best) {
			best = l;
			m = r < SAME ? k + 1 : k + 2;
			memcpy(xy, u->xy, 2 * (k + 1) * sizeof *xy);
			xy[(2 * m) - 2] = at[0];
			xy[(2 * m) - 1] = at[1];
			h[0] = at[0];
			h[1] = at[1];
		}
	}
	return m;
}

// The track of connection l other than track i whose end is point q,
// of a connection that may be tidied (may_tidy) and of no tee; its
// index, or -1.
static long other_end_at(const struct router *rt, size_t i, const double *q)
{
	const struct pcb_track *t = &rt->b.track_[i];

	for (size_t j = 0; j < rt->b.ntrack; j++) {
		const struct pcb_track *u = &rt->b.track_[j];

		if (j == i || u->net != t->net || u->layer != t->layer ||
		    u->link == t->link || u->link < 0 || u->n < 2 ||
		    rt->b.link[u->link].tee || !may_tidy(rt, u->link)) {
			continue;
		}
		if (hypot(u->xy[0] - q[0], u->xy[1] - q[1]) < SAME ||
		    hypot(u->xy[(2 * u->n) - 2] - q[0],
			  u->xy[(2 * u->n) - 1] - q[1]) < SAME) {
			return (long)j;
		}
	}
	return -1;
}

// Reverses the points of track t.
static void reverse_track(struct pcb_track *t)
{
	for (size_t k = 0; k < t->n / 2; k++) {
		size_t j = t->n - 1 - k;
		double x = t->xy[2 * k];
		double y = t->xy[(2 * k) + 1];

		t->xy[2 * k] = t->xy[2 * j];
		t->xy[(2 * k) + 1] = t->xy[(2 * j) + 1];
		t->xy[2 * j] = x;
		t->xy[(2 * j) + 1] = y;
	}
}

// Whether the tracks a and c (as they were wa and wc) keep every rule
// of their connections' copper, square, starving no pad of spokes and
// turning sharp and running short no more often (no_worse).
static int shared_ok(struct router *rt, const struct pcb_track *a,
		     const struct pcb_track *wa, const struct pcb_track *c,
		     const struct pcb_track *wc)
{
	struct guard g;

	return pcb_track_square(&rt->b, a, NULL) &&
	       pcb_track_square(&rt->b, c, NULL) &&
	       no_worse(a->xy, a->n, wa->xy, wa->n) &&
	       no_worse(c->xy, c->n, wc->xy, wc->n) &&
	       pcb_link_legal(&rt->b, a->link, !alone(rt), NULL) &&
	       pcb_link_legal(&rt->b, c->link, !alone(rt), NULL) &&
	       !starves(rt, a->link, &g) && !starves(rt, c->link, &g);
}

// Of track i, ending at the center of a pad and leaving it by a leg in
// it, and another track of its net ending there too (other_end_at):
// each alone may not leave the pad on its line, as either moved would
// come too near the other there (a sliver).  So the two are laid
// together: track i with the fewest runs (straighten_track) as if the
// other were not there, then the other anew as a tee on it (tee_onto),
// its connection named as a tee is, by the first pad of track i's.
// Returns whether it did.
static int straighten_shared(struct router *rt, const struct net_pads *np,
			     size_t i)
{
	struct pcb_track *t = &rt->b.track_[i];

	for (int e = 0; t->n >= 3 && e < 2; e++) {
		const double *q = t->xy + (e ? (2 * t->n) - 2 : 0);
		const double *nx = t->xy + (e ? (2 * t->n) - 4 : 2);
		struct pcb_piece o;
		struct pcb_track wa = *t;
		struct pcb_track wc;
		struct pcb_track *c = NULL;
		struct pcb_link *lc = NULL;
		double h[2] = { 0, 0 };
		double *xy = NULL;
		size_t m = 0;
		long j = 0;
		char *pk = NULL;

		if (!pad_centered(rt, np, t->net, t->layer, q, &o) ||
		    !touches_pad(&o, nx, 0) ||
		    (j = other_end_at(rt, i, q)) < 0) {
			continue;
		}
		c = &rt->b.track_[j];
		wc = *c;
		wa.xy = pcb_alloc(2 * t->n * sizeof *wa.xy);
		memcpy(wa.xy, t->xy, 2 * t->n * sizeof *wa.xy);
		wc.xy = pcb_alloc(2 * c->n * sizeof *wc.xy);
		memcpy(wc.xy, c->xy, 2 * c->n * sizeof *wc.xy);
		c->n = 0;
		pcb_index_stale(&rt->b);
		(void)straighten_track(rt, np, i, !alone(rt));
		t = &rt->b.track_[i];
		c = &rt->b.track_[j];
		c->n = wc.n;
		q = t->xy + (e ? (2 * t->n) - 2 : 0);
		nx = t->xy + (e ? (2 * t->n) - 4 : 2);
		if (hypot(c->xy[0] - q[0], c->xy[1] - q[1]) < SAME) {
			reverse_track(c);
		}
		xy = pcb_alloc(2 * c->n * sizeof *xy);
		if (!touches_pad(&o, nx, 0) &&
		    (m = tee_onto(c, t, &o, xy, h)) > 1) {
			free(c->xy);
			c->xy = xy;
			c->n = m;
			xy = NULL;
		}
		pcb_index_stale(&rt->b);
		lc = &rt->b.link[c->link];
		pk = pcb_pad_key(&rt->b, (size_t)o.part, (size_t)o.pad);
		if (m > 1 && shared_ok(rt, t, &wa, c, &wc)) {
			if (!strcmp(lc->a, pk)) {
				free(lc->a);
				lc->a = lc->b;
				lc->b = NULL;
			}
			free(lc->b);
			lc->b = pcb_strdup(rt->b.link[t->link].a);
			lc->tee = 1;
			lc->at = (struct pcb_pt){ h[0], h[1] };
			free(pk);
			free(xy);
			free(wa.xy);
			free(wc.xy);
			return 1;
		}
		free(pk);
		free(xy);
		free(t->xy);
		*t = wa;
		free(c->xy);
		*c = wc;
		pcb_index_stale(&rt->b);
	}
	return 0;
}

// Tidies the round's copper, kept or laid anew, connection by
// connection (tidy_link): a first pass, then passes cutting anew while
// a cut changes, MITER_PASSES at most.  Stops short of the round's
// budget (TIDY_SHARE of it, each connection tidied TIDY_STEPS): what is
// left is tidied in the next round.
static void tidy(struct router *rt)
{
	struct net_pads np;
	size_t got[5] = { 0, 0, 0, 0, 0 };
	size_t recut = 1;

	net_pads(&rt->b, &np);
	for (int pass = 0; pass <= MITER_PASSES && recut; pass++) {
		size_t had = got[2];

		for (size_t l = 0; l < rt->b.nlink; l++) {
			if ((double)rt->steps > TIDY_SHARE * ROUND_STEPS) {
				break;
			}
			if (may_tidy(rt, (long)l)) {
				for (size_t i = 0; !pass && i < rt->b.ntrack;
				     i++) {
					if (rt->b.track_[i].link == (long)l) {
						got[0] += (size_t)
							straighten_shared(
								rt, &np, i);
					}
				}
				tidy_link(rt, &np, l, pass, got);
				rt->steps += TIDY_STEPS;
			}
		}
		recut = pass ? got[2] - had : 1;
	}
	free_net_pads(&rt->b, &np);
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: %zu runs taken off tracks, %zu jogs, %zu "
			      "runs laid on their net's tracks, %zu corners "
			      "cut at 45 degrees, %zu cut anew concentric\n",
			      rt->b.file, got[0], got[3], got[4], got[1],
			      got[2]);
	}
}

// Whether a track of connection l, of no statement or neck, turns
// sharp (pcb_sharp_turn).
static int turns_sharp(const struct router *rt, long l)
{
	if (pcb_link_stated(&rt->b, l) || pcb_is_neck(&rt->b, l)) {
		return 0;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t k = 1; t->link == l && k + 1 < t->n; k++) {
			if (pcb_sharp_turn(t->xy, k)) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether connection l joins two pads that face each other across a
// gap (pcb_bridge) by a track of its own that is not that bridge, and
// the bridge would keep every rule of copper.
static int bridges(const struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];
	const struct pcb_track *one = NULL;
	struct pcb_spot s[2];
	size_t pad[2] = { 0, 0 };
	long q[2] = { -1, -1 };

	if (k->tee || pcb_link_stated(&rt->b, l) || pcb_is_neck(&rt->b, l) ||
	    in_pair(rt, k->net)) {
		return 0;
	}
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l) {
			if (one) {
				return 0;
			}
			one = &rt->b.track_[i];
		}
	}
	q[0] = part_of_key(rt, k->net, k->a, &pad[0]);
	q[1] = part_of_key(rt, k->net, k->b, &pad[1]);
	if (!one || q[0] < 0 || q[1] < 0 || pcb_bridge(&rt->b, one)) {
		return 0;
	}
	pcb_spot(&rt->b, &rt->b.part[q[0]], pad[0], &s[0]);
	pcb_spot(&rt->b, &rt->b.part[q[1]], pad[1], &s[1]);
	double xy[4] = { s[0].x, s[0].y, s[1].x, s[1].y };
	struct pcb_track t = { k->net, one->layer, one->link, k->w, xy, 2 };
	struct pcb_piece p = pcb_seg_piece(&rt->b, &t, 1);

	return pcb_bridge(&rt->b, &t) &&
	       pcb_piece_legal(&rt->b, &p, !alone(rt), NULL);
}

// Drops each connection kept whose copper is not legal among the copper
// kept (pcb_link_legal, as pcbcheck(1) holds it: a part placed since, a
// rule changed, the copper of the board round a block), each in turn,
// the round's own first, so of two that come too near each other the
// later stays, and a block's over the round's own: a deeper round laid
// it, and this round wires round the blocks.  The copper goes, and the
// connection is made anew; but a neck of the round's own that is not
// square is first laid square to its via (square_neck).  A block's
// that comes on another block's stays, a fault (block_on_block).  One
// of the round's own that is legal but turns sharp (turns_sharp), or
// joins facing pads other than by a bridge (bridges), is laid anew
// (reshape).  Returns whether it dropped any.
static int keep_legal(struct router *rt)
{
	int changed = 0;

	// The round's own copper first (before ours): one that comes on a
	// block's copper goes, not the block's; a block's that comes on
	// the round's parts goes.
	for (size_t l = 0; l < rt->nkept && !spent(rt); l++) {
		int n = rt->b.link[l].net;
		struct pcb_breach br;

		memset(&br, 0, sizeof br);
		if (rt->kept[l] && n >= 0 && l < rt->ours) {
			square_neck(rt, (long)l);
		}
		// A tee of a plane's net wider than the neck of the pad whose
		// copper it ends on, a small part's that must heat alike, goes
		// too.
		int hot = n >= 0 && rt->b.link[l].tee &&
			  rt->b.net[n].plane >= 0 &&
			  !heats_alike(rt, n, rt->b.link[l].b, rt->b.link[l].w);

		if (rt->kept[l] && n >= 0 &&
		    (hot ||
		     (!pcb_link_legal(&rt->b, (long)l, !alone(rt), &br) &&
		      !(l >= rt->ours && (block_on_block(rt, l, &br) ||
					  block_on_foreign(rt, l, &br)))))) {
			if (!hot && !(l < rt->ours && rt->b.link[l].tee) &&
			    pcb_link_fits(&rt->b, (long)l, !alone(rt), NULL)) {
				// Not square alone: it stays for now
				// (reshape; a tee of the round's own,
				// which reshape does not lay, is made
				// anew).
				rt->square[l] = 1;
				continue;
			}
			rt->kept[l] = 0;
			if (hot) {
				drop_hot_why(rt, l);
			} else {
				drop_why(rt, l, &br);
			}
			rip(rt, n, (long)l);
			// Its net stays, for the fork, pair and tee kept with it.
			rt->b.link[l].net = n;
			changed = 1;
		} else if (rt->kept[l] && n >= 0 && l < rt->ours &&
			   (turns_sharp(rt, (long)l) || bridges(rt, (long)l))) {
			// Legal, but laid before tidying kept from sharp
			// turns, or before bridges: laid anew (reshape).
			rt->square[l] = 1;
		}
	}
	return changed;
}

// The nets in the order routed, the fewest and nearest pads first.
static void net_order(const struct router *rt, int *order)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		order[k] = (int)k;
	}
	for (size_t a = 1; a < rt->b.nnet; a++) {
		for (size_t b = a;
		     b > 0 && size_of(rt, order[b]) < size_of(rt, order[b - 1]);
		     b--) {
			int t = order[b];

			order[b] = order[b - 1];
			order[b - 1] = t;
		}
	}
}

// Whether net n is a signal net routed here whose pads are apart yet,
// by the copper laid so far: its free connections are to come.
static int zone_apart(struct router *rt, int n)
{
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 0 };
	int split = 0;

	if (rt->b.net[n].plane >= 0 || net_waits(rt, (size_t)n) ||
	    !net_in_scope(rt, (size_t)n)) {
		return 0;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	groups(rt, &ne);
	for (size_t j = 0; j < ne.m; j++) {
		split |= ne.g[j] != ne.g[0];
	}
	free(ne.e);
	free(ne.g);
	return split;
}

// Joins end j of a net to piece k of an area, whose first end found is
// owner[k] (none for no end yet), in zg.
static void zone_own(size_t *zg, size_t *owner, size_t k, size_t j, size_t none)
{
	if (owner[k] == none) {
		owner[k] = j;
	} else {
		zone_join(zg, owner[k], j);
	}
}

// The end of the first pad of connection l among the ends of its net,
// or their count.
static size_t link_end(const struct router *rt, int l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t pad = 0;
	long q = k->net >= 0 ? part_of_key(rt, k->net, k->a, &pad) : -1;
	struct pcb_end e = { q >= 0 ? (size_t)q : 0, pad };

	return q >= 0 ? net_end(rt, k->net, e) : rt->b.net[k->net].nend;
}

// Joins in zg the ends of the net of area l, poured as a, that a piece
// of it joins, as pcbcheck(1) joins them: a pad to each piece that
// holds it (pcb_pad_pieces: by its spokes, or solid), and the first pad
// of a connection to the piece a via or an end of a track of it on the
// area's layer stands on.
static void zone_marks(const struct router *rt, size_t l,
		       const struct pcb_area *a, size_t *zg)
{
	const struct pcb *b = &rt->b;
	const struct pcb_region *r = &b->region[l];
	const struct pcb_net *nt = &b->net[r->net];
	size_t none = nt->nend;
	size_t np = a->cut.npiece;
	size_t *owner = pcb_alloc((np + 1) * sizeof *owner);
	char *on = pcb_alloc(np + 1);

	for (size_t k = 0; k < np; k++) {
		owner[k] = none;
	}
	for (size_t j = 0; j < nt->nend; j++) {
		memset(on, 0, np + 1);
		pcb_pad_pieces(b, &a->cut, r->layer, nt->end[j], on);
		for (size_t k = 0; k < np; k++) {
			if (on[k] && a->kept[k]) {
				zone_own(zg, owner, k, j, none);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		long p = v->net == r->net && v->link >= 0 ?
				 pg_piece_at(&a->cut, v->x, v->y) :
				 -1;
		size_t j = p >= 0 && a->kept[p] ? link_end(rt, v->link) : none;

		if (j < none) {
			zone_own(zg, owner, (size_t)p, j, none);
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t e = 0; t->net == r->net && t->layer == r->layer &&
				   t->link >= 0 && e < t->n;
		     e += t->n > 1 ? t->n - 1 : 1) {
			long p = pg_piece_at(&a->cut, t->xy[2 * e],
					     t->xy[(2 * e) + 1]);
			size_t j = p >= 0 && a->kept[p] ?
					   link_end(rt, t->link) :
					   none;

			if (j < none) {
				zone_own(zg, owner, (size_t)p, j, none);
			}
		}
	}
	free(owner);
	free(on);
}

// Pours the areas of the nets routed here whose pads are apart yet
// (with the areas before them on their layers, that they are poured
// round), round the copper laid so far, and marks in zg the pads each
// joins, as pcbcheck(1) does (zone_marks): the free connections take
// them as joined.  None is poured for a round with no such net; the
// pours do no steps, so are not of the budget.
static void zone_joins(struct router *rt)
{
	struct pcb *b = &rt->b;
	char *split = pcb_alloc(b->nnet + 1);
	char *need = pcb_alloc(b->nregion + 1);
	struct pcb_area *a = NULL;
	double t0 = cpu();
	int any = 0;

	for (size_t l = 0; l < b->nregion; l++) {
		const struct pcb_region *r = &b->region[l];

		if (!r->area || r->net < 0 || !pcb_zone_here(b, l)) {
			continue;
		}
		if (!split[r->net]) {
			split[r->net] = zone_apart(rt, r->net) ? 1 : 2;
		}
		need[l] = (char)(split[r->net] == 1);
		any |= need[l];
	}
	free(split);
	if (!any) {
		free(need);
		return;
	}
	a = pcb_areas_of(b, 0, need);
	rt->zg = (size_t **)pcb_alloc((b->nnet + 1) * sizeof *rt->zg);
	for (size_t l = 0; l < b->nregion; l++) {
		int n = b->region[l].net;

		if (!need[l]) {
			continue;
		}
		if (!rt->zg[n]) {
			rt->zg[n] = pcb_alloc((b->net[n].nend + 1) *
					      sizeof **rt->zg);
			for (size_t j = 0; j < b->net[n].nend; j++) {
				rt->zg[n][j] = j;
			}
		}
		zone_marks(rt, l, &a[l], rt->zg[n]);
	}
	pcb_free_areas(b, a);
	rt->zneed = need;
	rt->zlink = b->nlink;
	rt->poured += cpu() - t0;
}

// Whether area l may be cut by copper of another net laid since its
// pour for zone_joins: a track on its layer or a via; or copper of the
// round's was taken off since.
static int zone_cut(const struct router *rt, size_t l)
{
	const struct pcb *b = &rt->b;
	const struct pcb_region *r = &b->region[l];
	int cut = rt->zripped;

	for (size_t i = 0; !cut && i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		cut = t->link >= 0 && (size_t)t->link >= rt->zlink &&
		      t->net != r->net && t->layer == r->layer;
	}
	for (size_t i = 0; !cut && i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		cut = v->link >= 0 && (size_t)v->link >= rt->zlink &&
		      v->net != r->net;
	}
	return cut;
}

// After the free connections: the areas poured for them (zone_joins)
// of each net one of whose areas the copper laid since may cut
// (zone_cut) are poured anew, and of the net the pads they joined but
// join no longer are joined by connections; a pad apart then is not
// tried again, its fault told.
static void zone_recheck(struct router *rt)
{
	struct pcb *b = &rt->b;
	struct pcb_area *a = NULL;
	size_t **old = rt->zg;
	char *again = NULL;
	char *redo = NULL;
	double t0 = cpu();
	int any = 0;

	if (!rt->zneed || rt->over) {
		return;
	}
	again = pcb_alloc(b->nregion + 1);
	redo = pcb_alloc(b->nnet + 1);
	for (size_t l = 0; l < b->nregion; l++) {
		if (rt->zneed[l] && !redo[b->region[l].net] &&
		    zone_cut(rt, l)) {
			redo[b->region[l].net] = 1;
			any = 1;
		}
	}
	for (size_t l = 0; l < b->nregion; l++) {
		again[l] = (char)(rt->zneed[l] && redo[b->region[l].net]);
	}
	if (!any) {
		free(again);
		free(redo);
		return;
	}
	a = pcb_areas_of(b, 0, again);
	rt->zg = (size_t **)pcb_alloc((b->nnet + 1) * sizeof *rt->zg);
	for (size_t l = 0; l < b->nregion; l++) {
		int n = b->region[l].net;

		if (!again[l]) {
			continue;
		}
		if (!rt->zg[n]) {
			rt->zg[n] = pcb_alloc((b->net[n].nend + 1) *
					      sizeof **rt->zg);
			for (size_t j = 0; j < b->net[n].nend; j++) {
				rt->zg[n][j] = j;
			}
		}
		zone_marks(rt, l, &a[l], rt->zg[n]);
	}
	pcb_free_areas(b, a);
	rt->poured += cpu() - t0;
	for (size_t n = 0; n < b->nnet; n++) {
		if (!redo[n]) {
			rt->zg[n] = old[n];
			old[n] = NULL;
		}
	}
	for (size_t n = 0; n < b->nnet && !rt->over; n++) {
		struct net_ends ne = { (int)n, NULL, 0, NULL, 0, NULL, 1 };
		size_t **now = rt->zg;
		unsigned char *out = NULL;

		if (!redo[n]) {
			continue;
		}
		ne.m = top_ends(rt, (int)n, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		out = pcb_alloc(ne.m + 1);
		rt->zg = old;
		groups(rt, &ne);
		for (size_t j = 0; j < ne.m; j++) {
			out[j] = ne.g[j] != ne.g[0];
		}
		rt->zg = now;
		free_pairs(rt, &ne, out);
		if (ne.lost) {
			rt->done[n] = 2;
		}
		free(ne.e);
		free(ne.g);
		free(out);
	}
	for (size_t n = 0; n < b->nnet; n++) {
		free(old[n]);
	}
	free((void *)old);
	free(again);
	free(redo);
}

// Routes the nets routed here in order, each once: a signal net whole,
// a plane's net the tracks of its on statements.  Nothing a fault
// leaves undone stops the rest: every net is routed as far as it has a
// way.
static size_t route_all(struct router *rt, const int *order)
{
	size_t left = 0;

	// The nets a try again lays first, then the rest.
	for (int sweep = 0; sweep < 2; sweep++) {
		for (size_t o = 0; o < rt->b.nnet; o++) {
			int k = order[o];

			if ((rt->first[k] & 1) != (sweep == 0) ||
			    net_waits(rt, (size_t)k) ||
			    !net_in_scope(rt, (size_t)k)) {
				continue;
			}
			left += spent(rt) ? 1U : 0U;
			if (!rt->over) {
				(void)route_net(rt, k, 0);
			}
		}
	}
	return left;
}

// The step, in mm, a run of a track is walked in by clip_aims.
#define CLIP_STEP 0.01

// Of the aims of am from had on, the runs of the track of connection k:
// each cut to the part of it off the pad k leaves, one with no such part
// dropped; on the part nearer the pad than the width of cn, in that
// pad's stub, a track of cn ends by one run square to it alone (meets).
static void clip_aims(const struct router *rt, const struct pcb_link *k,
		      struct aims *am, size_t had, const struct conn *cn)
{
	size_t pad = 0;
	long q = part_of_key(rt, k->net, k->a, &pad);
	struct pcb_spot s;
	size_t m = had;

	if (q < 0) {
		return;
	}
	pcb_spot(&rt->b, &rt->b.part[q], pad, &s);
	for (size_t i = had; i < am->n; i++) {
		struct aim a = am->a[i];
		double dx = a.g.b.x - a.g.a.x;
		double dy = a.g.b.y - a.g.a.y;
		int n = steps_upto(hypot(dx, dy), CLIP_STEP);
		int t0 = -1;
		int t1 = -1;

		if (a.kind != AIM_SEG ||
		    (s.layer >= 0 && s.layer != cn->layer)) {
			am->a[m++] = a;
			continue;
		}
		for (int j = 0; j <= n; j++) {
			double t = n ? (double)j / n : 0;

			if (pcb_spot_dist(&s, a.g.a.x + (t * dx),
					  a.g.a.y + (t * dy)) >= TOUCH) {
				t0 = t0 < 0 ? j : t0;
				t1 = j;
			}
		}
		if (t0 < 0) {
			continue;
		}
		a.g.a.x = am->a[i].g.a.x + ((n ? (double)t0 / n : 0) * dx);
		a.g.a.y = am->a[i].g.a.y + ((n ? (double)t0 / n : 0) * dy);
		a.g.b.x = am->a[i].g.a.x + ((n ? (double)t1 / n : 0) * dx);
		a.g.b.y = am->a[i].g.a.y + ((n ? (double)t1 / n : 0) * dy);
		a.ps = s;
		a.sq = cn->w;
		am->a[m++] = a;
	}
	am->n = m;
}

// Whether a run of the tracks of the connections of net n from first on
// runs along a run of another track of the net on its layer, on its
// line or off it (runs_along).
static int lies_beside(const struct router *rt, int n, size_t first)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != n || t->link < (long)first) {
			continue;
		}
		for (size_t j = 0; j < rt->b.ntrack; j++) {
			const struct pcb_track *u = &rt->b.track_[j];

			if (u->net != n || u->layer != t->layer ||
			    u->link >= (long)first || u->link < 0) {
				continue;
			}
			for (size_t k = 1; k < t->n; k++) {
				for (size_t m = 1; m < u->n; m++) {
					struct pcb_seg g = {
						{ u->xy[(2 * m) - 2],
						  u->xy[(2 * m) - 1] },
						{ u->xy[2 * m],
						  u->xy[(2 * m) + 1] }
					};
					struct pcb_piece o = pcb_new_piece(
						n, u->layer, g, u->w);

					if (runs_along(t->xy + (2 * k) - 2,
						       t->xy + (2 * k), t->w,
						       &o) >= 0) {
						return 1;
					}
				}
			}
		}
	}
	return 0;
}

// Joins pad a to pad b, as connect; but where that copper would lie on a
// track of another connection that ends in b (lies_beside: another
// capacitor's to the same pin, a pad's that shares its via) or on the
// neck of b's own via, on the layer of cn, it ends on that track or
// via instead, its width or more past
// the pad the track leaves (clip_aims), or on b's pad, whichever is
// nearer: a connection from a to b all the same, a tee there; with no
// way so, from pad to pad.
static int connect_pin(struct router *rt, const struct conn *cn,
		       const struct pcb_end *a, const struct pcb_end *b)
{
	char *ka = pcb_pad_key(&rt->b, a->part, a->pad);
	char *kb = pcb_pad_key(&rt->b, b->part, b->pad);
	struct aims am = { NULL, 0, 0, b };
	struct aim p = new_aim(AIM_PAD, -1);
	size_t first = rt->b.nlink;
	int copper = 0;
	int ok = 0;

	p.e = *b;
	pcb_spot(&rt->b, &rt->b.part[b->part], b->pad, &p.s);
	if (p.s.layer < 0 || p.s.layer == cn->layer) {
		add_aim(&am, p);
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];
		size_t had = am.n;

		if (k->net != cn->net || !strcmp(k->a, ka) ||
		    (strcmp(k->b, kb) != 0 &&
		     (strcmp(k->a, kb) != 0 || strcmp(k->b, "via") != 0))) {
			continue;
		}
		link_aims(rt, (long)l, &am, cn->layer);
		clip_aims(rt, k, &am, had, cn);
		copper |= am.n > had;
	}
	ok = connect(rt, cn, a, b, NULL);
	if (ok && copper && lies_beside(rt, cn->net, first)) {
		unmade(rt, first);
		ok = connect_to(rt, cn, a, &am);
		for (size_t l = first; ok && l < rt->b.nlink; l++) {
			struct pcb_link *k = &rt->b.link[l];

			if (!strcmp(k->a, ka) && strcmp(k->b, kb) != 0) {
				free(k->b);
				k->b = pcb_strdup(kb);
			}
		}
	}
	if (!ok) {
		ok = connect(rt, cn, a, b, NULL);
	}
	free(am.a);
	free(ka);
	free(kb);
	return ok;
}

// Joins each decoupling capacitor that stands at its supply pin, of a
// plane's net (decap_at_pin), to the pin: its pad to the pin's pad by a
// track of their own, as wide as the capacitor's neck, routed as any
// connection from pad to pad; each pad has its way to the plane
// besides.  One that finds no way goes without, which pcbcheck(1) notes.
static void decap_tracks(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart && !spent(rt); q++) {
		struct pcb_end e[2];
		struct conn cn = { -1, NAN, 0 };
		char *ka = NULL;
		char *kb = NULL;

		if (!decap_at_pin(rt, q, e)) {
			continue;
		}
		cn.net = pcb_net_of(&rt->b, q, e[0].pad);
		cn.layer = pcb_on_layer(&rt->b, cn.net, e[0], e[1]);
		ka = pcb_pad_key(&rt->b, e[0].part, e[0].pad);
		kb = pcb_pad_key(&rt->b, e[1].part, e[1].pad);
		cn.w = pcb_pads_width(&rt->b, cn.net, e[0], ka, kb);
		if (link_of(rt, cn.net, ka, kb) < 0) {
			connect(rt, &cn, &e[0], &e[1], NULL);
		}
		free(ka);
		free(kb);
	}
}

// The vias of the plane nets, in order, those a statement places
// exactly (exact) first, so the others keep out of their places; with
// join, each pad with no room for its own joins its net's copper that
// has one, and a pad that finds no way is a fault.
static void plane_vias(struct router *rt, const int *order, int join)
{
	for (int pass = 1; pass >= 0; pass--) {
		rt->exact_only = pass;
		for (rt->collect = pass; rt->collect >= 0; rt->collect--) {
			for (size_t o = 0; o < rt->b.nnet; o++) {
				if (rt->b.net[order[o]].plane >= 0) {
					vias(rt, order[o], join);
				} else if (pcb_net_area(&rt->b, order[o])) {
					area_vias(rt, order[o], join);
				}
			}
		}
		rt->collect = 0;
		free(rt->pend);
		rt->pend = NULL;
		rt->npend = 0;
	}
}

// The net of statement st if it asks for tracks (fork, path, width PIN
// PIN, on LAYER PIN PIN), or -1.
static int stmt_net(const struct router *rt, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int on = !strcmp(st->w[0], "on");

	if ((!strcmp(st->w[0], "fork") && st->n == FORK_WORDS) ||
	    (!strcmp(st->w[0], "path") && st->n >= 4)) {
		return net_of_name(rt, st->w[1]);
	}
	if (st->n == 4 && (on || !strcmp(st->w[0], "width")) &&
	    pcb_pin(&rt->b, st->w[on ? 2 : 1], &at)) {
		return pcb_net_of(&rt->b, at.part, at.pad);
	}
	return -1;
}

// Whether statement st of tracks, of net n, is laid in this round: in
// its block's (pcb_stmt_home), else with its net.
static int stmt_here(struct router *rt, const struct pcb_stmt *st, int n)
{
	size_t s = (size_t)(st - rt->b.stmt);
	const char *home = NULL;

	if (!rt->homed[s]) {
		rt->home[s] = pcb_stmt_home(&rt->b, st);
		rt->homed[s] = 1;
	}
	home = rt->home[s];

	if (home) {
		return rt->scope && !strcmp(home, rt->scope);
	}
	return net_in_scope(rt, (size_t)n);
}

// Puts on the board, as copper of no connection (RESERVED), the copper
// each track statement of the source states that is not laid yet, its
// pins and part placed (of a round laid out alone, parts outside it
// stand in its frame: pcb_read), whatever round lays it: so no via
// placed before it is laid stands on it (pcb(5), track).
static void reserve(struct router *rt)
{
	struct pcb *b = &rt->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		struct pcb_trackst t;
		struct pcb_trackrun *run = NULL;
		size_t nrun = 0;
		char *ka = NULL;
		char *kb = NULL;
		double w = NAN;

		if (strcmp(b->stmt[i].w[0], "track") != 0 ||
		    !pcb_trackst(b, &b->stmt[i], &t, NULL, 0)) {
			continue;
		}
		if (t.net < 0 || b->net[t.net].plane >= 0 ||
		    net_waits(rt, (size_t)t.net) || !b->part[t.part].placed ||
		    !b->part[t.pin[0].part].placed ||
		    !b->part[t.pin[1].part].placed) {
			pcb_free_trackst(&t);
			continue;
		}
		ka = pcb_pad_key(b, t.pin[0].part, t.pin[0].pad);
		kb = pcb_pad_key(b, t.pin[1].part, t.pin[1].pad);
		run = pcb_alloc((t.n + 1) * sizeof *run);
		if (link_of(rt, t.net, ka, kb) < 0 &&
		    pcb_trackst_runs(b, &t, run, &nrun, NULL, 0)) {
			w = pcb_link_width(b, t.net, ka, kb);
		}
		for (size_t r = 0; r < nrun; r++) {
			struct pcb_track tr = { t.net, run[r].layer, RESERVED,
						w,     run[r].xy,    run[r].n };

			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = tr;
			if (r + 1 < nrun) {
				struct pcb_via v = {
					t.net,
					RESERVED,
					run[r].xy[(2 * run[r].n) - 2],
					run[r].xy[(2 * run[r].n) - 1],
					b->via_dia,
					b->via_drill
				};

				b->via = pcb_grow(b->via, b->nvia,
						  sizeof *b->via);
				b->via[b->nvia++] = v;
			}
		}
		free(run);
		free(ka);
		free(kb);
		pcb_free_trackst(&t);
	}
}

// Takes the copper reserve put on the board off it.
static void unreserve(struct router *rt)
{
	struct pcb *b = &rt->b;
	size_t k = 0;

	for (size_t i = 0; i < b->ntrack; i++) {
		if (b->track_[i].link == RESERVED) {
			free(b->track_[i].xy);
		} else {
			b->track_[k++] = b->track_[i];
		}
	}
	b->ntrack = k;
	k = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		if (b->via[i].link != RESERVED) {
			b->via[k++] = b->via[i];
		}
	}
	b->nvia = k;
	pcb_index_stale(b);
}

// Lays the tracks the statements ask for: first those of the track
// statements, exactly (track_stmt); then fork, path, width PIN PIN, on
// LAYER PIN PIN, of every net routed here, in the order of the source;
// of a plane's net, those of on and path; of a net not routed here
// whole, those laid in this round (stmt_here).  A connection that finds
// no way is a fault, and counted for its net.
static void stmt_tracks(struct router *rt)
{
	// The track statements first, exactly as they say: each of this
	// round, and of a net routed here each a block's round laid whose
	// copper did not stay (keep_legal); past the budget each is told.
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };
		struct net_ends ne = { -1, NULL, 0, NULL, 0, NULL, 0 };

		if (strcmp(st->w[0], "track") != 0 || st->n < 3 ||
		    !pcb_pin(&rt->b, st->w[1], &at)) {
			continue;
		}
		ne.net = pcb_net_of(&rt->b, at.part, at.pad);
		if (ne.net < 0 || rt->b.net[ne.net].plane >= 0 ||
		    net_waits(rt, (size_t)ne.net) ||
		    (!stmt_here(rt, st, ne.net) &&
		     !net_in_scope(rt, (size_t)ne.net))) {
			continue;
		}
		ne.m = top_ends(rt, ne.net, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		groups(rt, &ne);
		track_stmt(rt, &ne, st);
		rt->slost[ne.net] += ne.lost;
		free(ne.e);
		free(ne.g);
	}
	// In source order, those of the nets a try again lays first
	// (tries) before the rest.
	for (size_t j = 0; j < 2 * rt->b.nstmt && !spent(rt); j++) {
		size_t i = j % rt->b.nstmt;
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int n = stmt_net(rt, st);
		struct net_ends ne = { n, NULL, 0, NULL, 0, NULL, 0 };

		if (n < 0 || (rt->first[n] & 1) != (j < rt->b.nstmt) ||
		    net_waits(rt, (size_t)n) || !stmt_here(rt, st, n) ||
		    (rt->b.net[n].plane >= 0 && strcmp(st->w[0], "on") != 0 &&
		     strcmp(st->w[0], "path") != 0)) {
			continue;
		}
		ne.m = top_ends(rt, n, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		groups(rt, &ne);
		if (is_fork(rt, st, n)) {
			fork_net(rt, &ne, st);
		} else {
			path_net(rt, &ne, st);
		}
		rt->slost[n] += ne.lost;
		free(ne.e);
		free(ne.g);
	}
}

// Tells in the layout what the copper of each net is made from now, words,
// for the nets with a pad here.
static void tell_lock(struct router *rt, char **words)
{
	// A round that failed (not one short of time) settles none of the
	// copper it made: each net it laid copper of anew, or that lost a
	// connection, is told unsettled, so the next round lays it anew in
	// the order of the source, not walled by what this one laid.
	unsigned char *unsettled = pcb_alloc(rt->b.nnet + 1);

	memset(unsettled, 0, rt->b.nnet + 1);
	for (size_t l = rt->nkept; rt->b.failed && !rt->over && l < rt->b.nlink;
	     l++) {
		if (rt->b.link[l].net >= 0) {
			unsettled[rt->b.link[l].net] = 1;
		}
	}
	for (size_t k = 0; rt->b.failed && !rt->over && k < rt->b.nnet; k++) {
		unsettled[k] |= rt->slost[k] > 0 || rt->done[k] == 2;
	}
	// The layout tells what the copper is made from now, for the nets
	// with a pad here.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		// An anew statement acts once: the copper made, it is told
		// acted on, and lays nothing anew until it changes.
		if (net_here(rt, k)) {
			words[k] = pcb_net_anewed(&rt->b, k, words[k]);
		}
		if (unsettled[k] && net_here(rt, k)) {
			char *w = pcb_net_unsettled(words[k]);

			free(words[k]);
			words[k] = w;
		}
		for (size_t j = 0; j < rt->b.nnetpad[k]; j++) {
			free(rt->b.netpad[k][j]);
		}
		free((void *)rt->b.netpad[k]);
		free(rt->b.netby[k]);
		rt->b.netby[k] = net_here(rt, k) ? words[k] : NULL;
		if (!net_here(rt, k)) {
			free(words[k]);
		}
		rt->b.netpad[k] = pcb_net_pads(&rt->b, k, &rt->b.nnetpad[k]);
	}
	free(unsettled);
}

// Frees the net of each pad.
static void free_padnet(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		free(rt->padnet[q]);
		free(rt->spot[q]);
	}
	free((void *)rt->padnet);
	free((void *)rt->spot);
	rt->padnet = NULL;
	rt->spot = NULL;
}

// Tells the fault of a round past its budget by the end of its stages
// (stage, the steps done when each ended): the copper made so far is
// kept, the rest left, left nets not tried; the steps of each stage;
// and the two connections that took the most.  What follows the
// stages, the faults and the areas as laid, is not of the budget.
static void over_budget(struct router *rt, size_t left,
			const unsigned long *stage)
{
	char slow[STUCK_LEN] = "";

	if (!rt->over) {
		return;
	}
	for (int k = 0; k < 2 && rt->slow_n[k] > 0; k++) {
		size_t len = strlen(slow);

		(void)snprintf(slow + len, sizeof slow - len,
			       "%s%s took %lu steps", k ? "; " : "",
			       rt->slow[k], rt->slow_n[k]);
	}
	pcb_error(&rt->b, 0,
		  "the round of %s passed its budget of %lu steps, in its "
		  "stage %s (keep %lu steps, vias %lu, statement tracks %lu, "
		  "free connections %lu); %zu connections made of %zu tried "
		  "in %lu steps, %zu nets not routed: a round is to take "
		  "milliseconds: lay out smaller blocks, or say the way (path, "
		  "pass, on) of the connections that search long: %s",
		  rt->scope ? rt->scope : "the board", ROUND_STEPS, rt->over_in,
		  stage[0], stage[1] - stage[0], stage[2] - stage[1],
		  stage[3] - stage[2], rt->made, rt->tried, rt->tried_n, left,
		  *slow ? slow : "none was slow alone");
	// Each pad of a plane's net the stop left with no way to its plane
	// is a fault of its own: a connection lost is never silent.
	for (size_t n = 0; n < rt->b.nnet; n++) {
		for (size_t j = 0;
		     rt->b.net[n].plane >= 0 && j < rt->b.net[n].nend; j++) {
			const struct pcb_end *e = &rt->b.net[n].end[j];
			const struct pcb_part *q = &rt->b.part[e->part];
			char *pkey = NULL;
			int has = 0;

			if (!q->placed || q->outside ||
			    rt->onfrom[e->part][e->pad] ||
			    pin_on_plane(rt, (int)n, *e)) {
				continue;
			}
			pkey = pcb_pad_key(&rt->b, e->part, e->pad);
			has = has_link(rt, (int)n, pkey, 1);
			free(pkey);
			if (!has) {
				pcb_error(&rt->b, 0,
					  "net %s: %s.%s (%s) is not joined to "
					  "its plane: the round stopped before "
					  "its via",
					  rt->b.net[n].name, q->name,
					  q->fp->pad[e->pad].name, pcb_ref(q));
			}
		}
	}
}

// Makes each net with a pad on a part of the round that has no place
// (pcbplace found it no room, or nothing placed it) wait, as for a part
// not placed yet: none of it is routed, and its copper leaves the layout.
// Such parts are one fault, naming the first and how many more, each
// told once over the rounds.
static void no_place(struct router *rt)
{
	long first = -1;
	size_t more = 0;

	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];
		int told = 0;

		if (!p->fp || p->placed ||
		    (rt->scope && !of_group(p->name, rt->scope))) {
			continue;
		}
		for (size_t k = 0; k < rt->b.nnet; k++) {
			for (size_t j = 0; j < rt->b.net[k].nend; j++) {
				if (rt->b.net[k].end[j].part == q) {
					rt->b.net[k].waits = 1;
				}
			}
		}
		for (size_t i = 0; i < rt->all->ntold; i++) {
			told = told || !strcmp(rt->all->told[i], p->name);
		}
		if (told) {
			continue;
		}
		rt->all->told = (char **)pcb_grow((void *)rt->all->told,
						  rt->all->ntold,
						  sizeof *rt->all->told);
		rt->all->told[rt->all->ntold++] = pcb_strdup(p->name);
		more += first >= 0;
		first = first < 0 ? (long)q : first;
	}
	if (first >= 0 && !more) {
		const struct pcb_part *p = &rt->b.part[first];

		pcb_error(&rt->b, 0,
			  "%s (%s) has no place: the nets of its pads wait "
			  "for it, not routed; place it (pcbplace(1))",
			  p->name, pcb_ref(p));
	} else if (first >= 0) {
		const struct pcb_part *p = &rt->b.part[first];

		pcb_error(&rt->b, 0,
			  "%s (%s) and %zu more parts have no place: the nets "
			  "of their pads wait for them, not routed; place them "
			  "(pcbplace(1))",
			  p->name, pcb_ref(p), more);
	}
}

// Whether name is one of the n names of list.
static int named(char **list, size_t n, const char *name)
{
	for (size_t i = 0; i < n; i++) {
		if (!strcmp(list[i], name)) {
			return 1;
		}
	}
	return 0;
}

// The first word a hint the round lays its net without is given.
static char hint_off_word[] = "unmet";

// Takes off the hints (pass, path, on) of each net a try lays without
// them (tries), and those the layout marks unmet (pcb_net_unmet): the
// round lays the net as if they were not there.
static void hints_off(struct router *rt)
{
	rt->hint_w0 =
		(char **)pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->hint_w0);
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		struct pcb_stmt *st = &rt->b.stmt[i];
		long k = pcb_hint_net(&rt->b, st);
		char line[24];

		(void)snprintf(line, sizeof line, "%d", st->line);
		if (k >= 0 && (named(rt->all->loose, rt->all->nloose, line) ||
			       pcb_unmet(&rt->b, st))) {
			rt->hint_w0[i] = st->w[0];
			st->w[0] = hint_off_word;
		}
	}
}

// Whether a link of net n joins pins a and c (keys), either way, with a
// track on layer ly (-1 any) or, ly -1, at all.
static int pins_joined(const struct router *rt, int n, const char *a,
		       const char *c, int ly)
{
	for (size_t l = 0; a && c && l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net != n || !((!strcmp(k->a, a) && !strcmp(k->b, c)) ||
				     (!strcmp(k->a, c) && !strcmp(k->b, a)))) {
			continue;
		}
		if (ly < 0) {
			return 1;
		}
		for (size_t i = 0; i < rt->b.ntrack; i++) {
			if (rt->b.track_[i].link == (long)l &&
			    rt->b.track_[i].layer == ly) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the copper of net n breaks hint st, put back: runs in its
// pass strip, off its on layer, or leaves two pins of its path in turn
// unjoined.
static int hint_broken(struct router *rt, const struct pcb_stmt *st, int n)
{
	struct pcb *b = &rt->b;
	int broken = 0;

	if (!strcmp(st->w[0], "pass")) {
		struct pcb_closed *keep = b->closed;
		size_t nkeep = b->nclosed;

		b->closed = NULL;
		b->nclosed = 0;
		(void)pcb_closed_one(b, st);
		for (size_t i = 0; b->nclosed && !broken && i < b->ntrack;
		     i++) {
			const struct pcb_track *t = &b->track_[i];

			for (size_t j = 1; t->net == n && !broken && j < t->n;
			     j++) {
				broken = pcb_in_closed(b, n, t->layer,
						       &t->xy[(2 * j) - 2],
						       t->w / 2, NULL) != NULL;
			}
		}
		for (size_t i = 0; i < b->nclosed; i++) {
			free(b->closed[i].by);
		}
		free(b->closed);
		b->closed = keep;
		b->nclosed = nkeep;
	} else if (!strcmp(st->w[0], "on") && st->n == 3) {
		int ly = pcb_layer(b, st->w[1]);

		for (size_t i = 0; !broken && i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];

			broken = t->net == n && t->layer != ly &&
				 t->link >= 0 &&
				 strcmp(b->link[t->link].b, "via") != 0;
		}
	} else {
		int on = !strcmp(st->w[0], "on");

		for (int j = 2; !broken && j + 1 < st->n; j++) {
			char *a = pin_key(rt, st->w[j]);
			char *c = pin_key(rt, st->w[j + 1]);

			broken = !pins_joined(rt, n, a, c,
					      on ? pcb_layer(b, st->w[1]) : -1);
			free(a);
			free(c);
		}
	}
	return broken;
}

// Whether pin w names pad e: a pad of its pin.
static int pin_is(const struct router *rt, const char *w,
		  const struct pcb_end *e)
{
	struct pcb_end at = { 0, 0 };
	const struct fp *f = rt->b.part[e->part].fp;

	return f && pcb_pin(&rt->b, w, &at) && at.part == e->part &&
	       !strcmp(f->pad[at.pad].name, f->pad[e->pad].name);
}

// Whether hint st of net k is in the way of a connection told lost or
// with no way: a pass or an on LAYER NET of its net; a path or an on
// LAYER PIN PIN naming a pad of it.
static int hint_in_way(const struct router *rt, const struct pcb_stmt *st,
		       long k)
{
	int pins = !strcmp(st->w[0], "path") ||
		   (!strcmp(st->w[0], "on") && st->n == 4);

	for (size_t f = 0; f < rt->nfailed_at; f++) {
		const struct pcb_end *e = &rt->failed_at[f];

		if (pcb_net_of(&rt->b, e->part, e->pad) != k) {
			continue;
		}
		if (!pins) {
			return 1;
		}
		for (int j = 2; j < st->n; j++) {
			if (pin_is(rt, st->w[j], e)) {
				return 1;
			}
		}
	}
	return 0;
}

// Writes to the file of the tries (across) the line of each hint in
// force in the way of a connection told lost or with no way
// (hint_in_way): the hints a try may lay without.
static void hinted(struct router *rt)
{
	if (!rt->all->hinted || !rt->b.failed) {
		return;
	}
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		long k = rt->hint_w0[i] ? -1 : pcb_hint_net(&rt->b, st);

		if (k >= 0 && net_here(rt, (size_t)k) &&
		    hint_in_way(rt, st, k)) {
			(void)fprintf(rt->all->hinted, "%d\n", st->line);
		}
	}
	(void)fflush(rt->all->hinted);
}

// Whether net n, its copper all taken up, routes whole on layer ly as
// on LAYER NET has it: tried in a process of its own, on trial, so the
// round's own copper stays as it is.
static int routes_on(struct router *rt, int n, int ly)
{
	pid_t pid = 0;
	int ws = 0;

	(void)fflush(stdout);
	(void)fflush(stderr);
	pid = fork();
	if (pid < 0) {
		return 0;
	}
	if (pid == 0) {
		static char on[] = "on";
		struct pcb_stmt st = { NULL, 3, 0 };
		int ok = 0;

		rt->b.mute = 1;
		st.w = (char **)pcb_alloc(4 * sizeof *st.w);
		st.w[0] = on;
		st.w[1] = rt->b.layer[ly].name;
		st.w[2] = rt->b.net[n].name;
		rt->b.stmt =
			pcb_grow(rt->b.stmt, rt->b.nstmt, sizeof *rt->b.stmt);
		rt->b.stmt[rt->b.nstmt++] = st;
		for (size_t l = 0; l < rt->b.nlink; l++) {
			if (rt->b.link[l].net == n) {
				rip(rt, n, (long)l);
			}
		}
		rt->done[n] = 0;
		rt->trial = 1;
		ok = route_net(rt, n, 1);
		_exit(ok ? 0 : 1);
	}
	return waitpid(pid, &ws, 0) == pid && WIFEXITED(ws) &&
	       WEXITSTATUS(ws) == 0;
}

// Of each net here, of signals and with no on LAYER NET, that found no
// way: whether it routes whole on the other outer layer (routes_on);
// if so, a note says which on statement routes it.  The router chooses
// no layer itself.
static void layer_hints(struct router *rt)
{
	int last = (int)rt->b.nlayer - 1;

	if (!rt->b.failed || rt->over || rt->b.mute || last <= 0) {
		return;
	}
	for (size_t k = 0; k < rt->b.nnet && !spent(rt); k++) {
		struct pcb_end *e = NULL;
		size_t m = 0;
		int stated = 0;

		if (rt->done[k] != 2 || rt->b.net[k].plane >= 0 ||
		    !net_here(rt, k)) {
			continue;
		}
		for (size_t i = 0; !stated && i < rt->b.nstmt; i++) {
			const struct pcb_stmt *st = &rt->b.stmt[i];

			stated = !strcmp(st->w[0], "on") && st->n == 3 &&
				 !strcmp(st->w[2], rt->b.net[k].name);
		}
		m = top_ends(rt, (int)k, &e);
		if (!stated && m >= 2) {
			int ly = pcb_on_layer(&rt->b, (int)k, e[0], e[1]) == 0 ?
					 last :
					 0;

			if (routes_on(rt, (int)k, ly)) {
				(void)fprintf(stderr,
					      "%s: note: net %s: on %s %s "
					      "routes it whole\n",
					      rt->b.file, rt->b.net[k].name,
					      rt->b.layer[ly].name,
					      rt->b.net[k].name);
			}
		}
		free(e);
	}
}

// Puts back the hints the round laid without (hints_off), and tells
// each its net's copper breaks: a warning, and its mark in the words of
// the net (pcb_net_unmet), so the next round lays the net without it.
static void hints_told(struct router *rt, char **words)
{
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		struct pcb_stmt *st = &rt->b.stmt[i];
		long k = 0;
		char *w = NULL;

		if (!rt->hint_w0[i]) {
			continue;
		}
		st->w[0] = rt->hint_w0[i];
		k = pcb_hint_net(&rt->b, st);
		if (k < 0 || !net_here(rt, (size_t)k) ||
		    !hint_broken(rt, st, (int)k)) {
			continue;
		}
		w = pcb_words(st->w, st->n);
		(void)fprintf(stderr,
			      "%s:%d: warning: %s: net %s finds no way with "
			      "it, and is laid without it\n",
			      rt->b.file, st->line, w, rt->b.net[k].name);
		free(w);
		words[k] = pcb_net_unmet(words[k], st);
	}
}

static int pass(const struct pcb_run *r)
{
	struct router *rt = pcb_alloc(sizeof *rt);
	char **words = NULL;
	size_t nfresh = 0;
	size_t ours = 0;
	size_t left = 0;
	int *fresh = NULL;
	int *order = NULL;
	int status = 0;
	int vias_made = 0;
	double stage[4] = { 0, 0, 0, 0 };
	unsigned long steps[4] = { 0, 0, 0, 0 };

	rt->t0 = cpu();
	rt->stage = "keep";
	rt->all = r->ctx;
	rt->lib = r->lib;
	rt->scope = r->group;
	rt->cell = CELL;
	rt->crossed = -1;
	rt->cross_to = -1;
	pcb_read(&rt->b, r->file, r->lib, r->in, rt->scope);
	if (!rt->scope && rt->b.loose) {
		// Laid out in one go: the board's round is not routed.
		pcb_write_lock(&rt->b, r->out);
		pcb_free(&rt->b);
		free(rt);
		return 1;
	}
	// The words of each net's statements, before any hint is off.
	words = (char **)pcb_alloc((rt->b.nnet + 1) * sizeof *words);
	for (size_t k = 0; k < rt->b.nnet; k++) {
		words[k] = pcb_net_words(&rt->b, k);
	}
	hints_off(rt);
	no_place(rt);
	rt->onfrom = pcb_on_table(&rt->b);
	stmt_lines(rt);
	rt->padnet = (int **)pcb_alloc((rt->b.npart + 1) * sizeof *rt->padnet);
	rt->spot = (struct pcb_spot **)pcb_alloc((rt->b.npart + 1) *
						 sizeof *rt->spot);
	ours = block_copper(rt);
	rt->ours = ours;
	twins(rt, ours);
	for (size_t q = 0; q < rt->b.npart; q++) {
		size_t np = rt->b.part[q].fp ? rt->b.part[q].fp->npad : 0;

		rt->padnet[q] = pcb_alloc((np + 1) * sizeof **rt->padnet);
		rt->spot[q] = pcb_alloc((np + 1) * sizeof **rt->spot);
		for (size_t k = 0; k < np; k++) {
			rt->padnet[q][k] = pcb_net_of(&rt->b, q, k);
			if (rt->b.part[q].placed) {
				pcb_spot(&rt->b, &rt->b.part[q], k,
					 &rt->spot[q][k]);
			}
		}
	}
	pcb_closed(&rt->b);
	pcb_regions(&rt->b, !rt->scope);
	pcb_index_build(&rt->b);
	rt->told = pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->told);
	rt->home =
		(const char **)pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->home);
	rt->homed = pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->homed);
	memset(rt->told, 0, (rt->b.nstmt + 1) * sizeof *rt->told);
	rt->done = pcb_alloc(rt->b.nnet + 1);
	rt->slost = pcb_alloc((rt->b.nnet + 1) * sizeof *rt->slost);
	fresh = pcb_alloc((rt->b.nnet + 1) * sizeof *fresh);
	rt->first = pcb_alloc(rt->b.nnet + 1);
	order = pcb_alloc((rt->b.nnet + 1) * sizeof *order);
	for (size_t k = 0; k < rt->b.nnet; k++) {
		char *by = rt->b.netby[k] ? pcb_net_settled(rt->b.netby[k]) :
					    NULL;

		fresh[k] =
			!by || pcb_net_is_unsettled(rt->b.netby[k]) ||
			strcmp(by, words[k]) != 0 ||
			pcb_net_anew(&rt->b, k, rt->b.netby[k]) ||
			named(rt->all->anew, rt->all->nanew, rt->b.net[k].name);
		free(by);
		rt->first[k] =
			(unsigned char)(named(rt->all->first, rt->all->nfirst,
					      rt->b.net[k].name) |
					(fresh[k] && named(rt->all->anew,
							   rt->all->nanew,
							   rt->b.net[k].name) ?
						 2 :
						 0));
	}
	doubled_nets(rt, fresh, ours);
	rt->nkept = rt->b.nlink;
	rt->kept = pcb_alloc((rt->nkept + 1) * sizeof *rt->kept);
	rt->square = pcb_alloc(rt->nkept + 1);
	rt->was = pcb_alloc((rt->nkept + 1) * sizeof *rt->was);
	rt->why = (char **)pcb_alloc((rt->nkept + 1) * sizeof *rt->why);
	for (size_t l = 0; l < rt->nkept; l++) {
		rt->was[l] = rt->b.link[l].net;
		rt->why[l] = NULL;
	}
	keep_links(rt, fresh, ours);
	do {
		twin_way(rt);
		keep_forks(rt);
		keep_pairs(rt);
		keep_tees(rt);
		rip_fresh(rt);
	} while (keep_legal(rt));
	drop_aside(rt);
	outer_copper(rt);
	net_order(rt, order);
	stage[0] = cpu();
	steps[0] = rt->steps;
	rt->stage = "vias";
	decap_tracks(rt);
	reserve(rt);
	plane_vias(rt, order, 0);
	unreserve(rt);
	vias_made = !spent(rt);
	stage[1] = cpu();
	steps[1] = rt->steps;
	rt->stage = "statement tracks";
	stmt_tracks(rt);
	stage[2] = cpu();
	steps[2] = rt->steps;
	rt->stage = "free connections";
	zone_joins(rt);
	left = route_all(rt, order);
	zone_recheck(rt);
	plane_vias(rt, order, 1);
	reshape(rt);
	tidy(rt);
	widen_necks(rt);
	lost_faults(rt);
	(void)spent(rt);
	stage[3] = cpu();
	steps[3] = rt->steps;
	if (vias_made) {
		by_faults(rt);
	}
	region_faults(rt);
	unzone(rt);
	for (size_t l = rt->nkept; l < rt->b.nlink; l++) {
		nfresh += rt->b.link[l].net >= 0;
	}
	hinted(rt);
	layer_hints(rt);
	hints_told(rt, words);
	tell_lock(rt, words);
	over_budget(rt, left, steps);
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: %zu connections made anew\n",
			      rt->b.file, nfresh);
		(void)fprintf(stderr,
			      "%s: the round of %s took %.3f s CPU, %lu "
			      "steps\n",
			      rt->b.file, rt->scope ? rt->scope : "the board",
			      cpu() - rt->t0, rt->steps);
		(void)fprintf(stderr,
			      "%s: its stages: keep %.3f s, vias %.3f s, "
			      "statement tracks %.3f s, free connections "
			      "%.3f s, of it areas poured %.3f s\n",
			      rt->b.file, stage[0] - rt->t0,
			      stage[1] - stage[0], stage[2] - stage[1],
			      stage[3] - stage[2], rt->poured);
	}
	pcb_write_lock(&rt->b, r->out);
	status = rt->b.failed;
	free_padnet(rt);
	free(fresh);
	free(order);
	free((void *)words);
	free(rt->kept);
	free(rt->square);
	for (size_t l = 0; l < rt->nkept; l++) {
		free(rt->why[l]);
	}
	free((void *)rt->why);
	free(rt->was);
	free(rt->owner);
	free(rt->twin);
	free(rt->own);
	free(rt->outer_track);
	free(rt->outer_via);
	free(rt->told);
	free((void *)rt->home);
	free(rt->homed);
	free(rt->done);
	free(rt->slost);
	free(rt->first);
	free((void *)rt->hint_w0);
	free(rt->failed_at);
	free(rt->guard);
	for (size_t n = 0; rt->zg && n < rt->b.nnet; n++) {
		free(rt->zg[n]);
	}
	free((void *)rt->zg);
	free(rt->zneed);
	pcb_free_on_table(&rt->b, rt->onfrom);
	free((void *)rt->by);
	free(rt->line);
	pcb_index_free(&rt->b);
	pcb_free(&rt->b);
	free(rt);
	return status;
}

// Adds the name of n bytes at w to list, if new; returns 1 if added.
static int add_name(char ***list, size_t *n, const char *w, size_t len)
{
	char *name = NULL;

	if (!len) {
		return 0;
	}
	name = pcb_alloc(len + 1);
	memcpy(name, w, len);
	for (size_t i = 0; i < *n; i++) {
		if (!strcmp((*list)[i], name)) {
			free(name);
			return 0;
		}
	}
	*list = xrealloc((void *)*list, (*n + 1) * sizeof **list);
	(*list)[(*n)++] = name;
	return 1;
}

// Reads the faults a try told, from their copy flt (pcb_fault_copy),
// not from its stderr, which holds its verbose lines too (tries):
// counts the lines that are neither notes nor warnings; adds the net of
// each connection that found no way or was not laid (net NAME:) to
// first, and it and what stood in its way (in the way: NAME, a track of
// NAME) to anew.  Returns the
// count; *grew 1 if a name was added.
static size_t try_faults(FILE *flt, struct across *all, int t, int *grew,
			 int *lgrew)
{
	char line[4096];
	size_t faults = 0;

	rewind(flt);
	while (fgets(line, sizeof line, flt)) {
		const char *w = strstr(line, ": net ");
		const char *in = strstr(line, "in the way: ");
		const char *trk = strstr(line, "a track of ");

		if (strstr(line, ": note") || strstr(line, "warning")) {
			continue;
		}
		faults++;
		if (w && strstr(line, ": no way from ")) {
			const char *p = strstr(line, ": no way from ") +
					strlen(": no way from ");

			*grew |= add_name(&all->stitch, &all->nstitch, p,
					  strcspn(p, " ;\n"));
		}
		if (!w || (!in && !trk && !strstr(line, "not laid"))) {
			continue;
		}
		w += strlen(": net ");
		*grew |= add_name(&all->first, &all->nfirst, w,
				  strcspn(w, ": "));
		*grew |= add_name(&all->anew, &all->nanew, w, strcspn(w, ": "));
		if (in) {
			in += strlen("in the way: ");
			*grew |= add_name(&all->anew, &all->nanew, in,
					  strcspn(in, ";, \n"));
		}
		if (trk) {
			trk += strlen("a track of ");
			*grew |= add_name(&all->anew, &all->nanew, trk,
					  strcspn(trk, ";, \n"));
		}
	}
	// The hints in the way of what found no way, from the second try
	// on, are left out in the next.
	rewind(all->hinted);
	while (t >= 1 && fgets(line, sizeof line, all->hinted)) {
		*lgrew |= add_name(&all->loose, &all->nloose, line,
				   strcspn(line, "\n"));
	}
	return faults;
}

// Copies f from its start to the stream to.
static void copy_out(FILE *f, FILE *to)
{
	char buf[BUFSIZ];
	size_t n = 0;

	rewind(f);
	while ((n = fread(buf, 1, sizeof buf, f)) > 0) {
		if (fwrite(buf, 1, n, to) != n) {
			pcb_die("cannot write the layout");
		}
	}
	(void)fflush(to);
}

// A file of a try, temporary.
static FILE *try_file(void)
{
	FILE *f = tmpfile();

	if (!f) {
		pcb_die("cannot make a file for a try");
	}
	return f;
}

// Routes the round, and, while connections find no way, tries again,
// up to TRIES times: the nets that found none laid first (in source
// order among them, statements and the rest), their copper and the
// copper of the nets in their way laid anew after them.  Each try runs
// from the same layout read, in a process of its own; the one with the
// fewest faults (the first of them) is written, with its faults; a
// try that does no better than the best before it is the last.
// Returns its status.
static int tries(struct pcb_run *r)
{
	struct across *all = r->ctx;
	char *buf = NULL;
	size_t len = 0;
	FILE *mem = open_memstream(&buf, &len);
	FILE *best_out = NULL;
	FILE *best_err = NULL;
	size_t best = (size_t)-1;
	int status = 0;
	int won = 0;

	if (!mem) {
		pcb_die("cannot hold the layout");
	}
	if (r->in) {
		copy_out(r->in, mem);
	}
	(void)fclose(mem);
	for (int t = 0; t < TRIES; t++) {
		FILE *out = try_file();
		FILE *err = try_file();
		FILE *hint = try_file();
		FILE *flt = try_file();
		int grew = 0;
		int lgrew = 0;
		int better = 0;
		int ws = 0;
		pid_t pid = 0;
		size_t faults = 0;

		all->hinted = hint;
		(void)fflush(stdout);
		(void)fflush(stderr);
		pid = fork();
		if (pid < 0) {
			pcb_die("cannot fork a try");
		}
		if (pid == 0) {
			int st = 0;

			(void)dup2(fileno(out), 1);
			(void)dup2(fileno(err), 2);
			if (r->in) {
				r->in = len ? fmemopen(buf, len, "r") :
					      fopen("/dev/null", "r");
			}
			pcb_fault_copy(flt);
			st = pcb_round(r, pass);
			(void)fflush(flt);
			(void)fflush(stdout);
			(void)fflush(stderr);
			_exit(st);
		}
		if (waitpid(pid, &ws, 0) < 0 || !WIFEXITED(ws)) {
			// A try that crashed: its faults, and the signal.
			copy_out(err, stderr);
			(void)fclose(out);
			(void)fclose(err);
			(void)fclose(hint);
			(void)fclose(flt);
			all->hinted = NULL;
			if (best_out) {
				(void)fclose(best_out);
				(void)fclose(best_err);
			}
			free(buf);
			return 128 + (WIFSIGNALED(ws) ? WTERMSIG(ws) : 0);
		}
		faults = WEXITSTATUS(ws) ?
				 try_faults(flt, all, t, &grew, &lgrew) :
				 0;
		better = best == (size_t)-1 || faults < best;
		(void)fclose(hint);
		(void)fclose(flt);
		all->hinted = NULL;
		if (better) {
			if (best_out) {
				(void)fclose(best_out);
				(void)fclose(best_err);
			}
			best_out = out;
			best_err = err;
			best = faults;
			status = WEXITSTATUS(ws);
			won = t;
		} else {
			(void)fclose(out);
			(void)fclose(err);
		}
		// A try that does better than none before it ends the tries:
		// each pours the areas anew, the most of a round's time.
		// A try that did no better ends the tries, but that one laid in
		// a new order (the second) whose hints in the way of what found
		// no way it leaves out in the next.
		if (!status || (!(grew && better) && !lgrew)) {
			break;
		}
	}
	copy_out(best_err, stderr);
	if (won) {
		(void)fprintf(stderr,
			      "%s: note: in source order connections found "
			      "no way; try %d of the round laid their nets "
			      "first:",
			      r->file, won + 1);
		for (size_t i = 0; i < all->nfirst; i++) {
			(void)fprintf(stderr, " %s", all->first[i]);
		}
		(void)fprintf(stderr, "\n");
	}
	copy_out(best_out, stdout);
	(void)fclose(best_out);
	(void)fclose(best_err);
	free(buf);
	return status;
}

int main(int argc, char **argv)
{
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 0 };
	struct across all = { 0 };
	struct pcb_run r = { NULL, &lib, NULL, NULL, stdout, &all };
	int i = 1;
	const char *usage = "usage: pcbroute [-v] [-L LIB]... GROUP "
			    "board.pcb [LAYOUT] > new.layout";
	int failed = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-v")) {
			all.verbose = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	pcb_round_args(&r, argc, argv, i, usage);
	failed = tries(&r);
	if (r.in && r.in != stdin) {
		(void)fclose(r.in);
	}
	pcb_free_lib(&lib);
	for (size_t k = 0; k < all.ntold; k++) {
		free(all.told[k]);
	}
	free((void *)all.told);
	free(all.trk);
	for (size_t k = 0; k < all.nfirst; k++) {
		free(all.first[k]);
	}
	free((void *)all.first);
	for (size_t k = 0; k < all.nanew; k++) {
		free(all.anew[k]);
	}
	free((void *)all.anew);
	for (size_t k = 0; k < all.nloose; k++) {
		free(all.loose[k]);
	}
	free((void *)all.loose);
	for (size_t k = 0; k < all.nstitch; k++) {
		free(all.stitch[k]);
	}
	free((void *)all.stitch);
	return failed;
}
