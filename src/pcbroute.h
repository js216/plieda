// SPDX-License-Identifier: GPL-3.0-only
// pcbroute.h -- What the files of the router share
// Copyright (c) 2026 Jakob Kastelic

// The router, pcbroute(1), is one program in several files, each a
// part of its work small enough for the analyzer (make analyze);
// pcbroute.c tells what it does.

#ifndef PCBROUTE_H
#define PCBROUTE_H

#include "pcbgeom.h"
#include "pcbsrc.h"
#include <stdio.h>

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
// The link of the vias, and their necks, that a round round this one
// will place for the pads of parts fixed outside it, where they have
// but one place (later_vias): obstacles, never written.
#define LATER (-5)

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
	// The connections that found no way in the first try, each NET: A
	// to B by its pads: for the note of a later try that wins.
	char **noway;
	size_t nnoway;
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
	// The copper later_vias laid, off the board while the round's own
	// via is sought (place_via): its own vias come first.
	struct pcb_track *later_track;
	size_t nlater_track;
	struct pcb_via *later_via;
	size_t nlater_via;
	// Placing, as obstacles, the vias a round round this one will place
	// (later_vias): of the pads of parts fixed outside it alone.
	int later;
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
	// Laying a decoupling join as any other connection, never bent
	// (connect_pin).
	int unbent;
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

// A disk of copper: its center and radius, its layer (-1 all) and its
// net.
struct disk_on {
	double x, y, r;
	int layer;
	int net;
};

// A connection under way: its net, the width of its track, and the
// layer it runs on (the top, unless said).
struct conn {
	int net;
	double w;
	int layer;
};

// The corners of a track: n points at xy.
struct path {
	double *xy;
	size_t n;
};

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

// The ends of a net routed: its net, its m pads, and the group of each.
struct net_ends {
	int net;
	struct pcb_end *e;
	size_t m;
	size_t *g;
	int lost; // Its connections that found no way.
	char **held; // Where the next fault is kept, not told, or NULL.
	// Whether its pads an area joins (zone_joins), and those the
	// copper of a connection touches (touch_groups), are of one
	// group: for the free connections.
	int zoned;
};

// pcbroute.c

// Whether the round is past its budget of work: then it stops.
int spent(struct router *rt);

// Notes that the connection of net n from pad a, told by its label, to
// what (the words after "to") took t steps, if it is of the two that
// took the most so far; with what NULL, a is the statement whose copper
// took that many.
void note_slow(struct router *rt, int n, const char *a, const char *what,
	       unsigned long t);

int of_group(const char *name, const char *group);

// Whether net n is routed here (pcb_net_routed).
int net_in_scope(struct router *rt, size_t n);

// Whether the group routed is laid out alone, with no outline: a group
// with no part fixed.
int alone(const struct router *rt);

// Whether net n waits whole for parts not placed: of no plane, whose
// vias each join it on their own.
int net_waits(struct router *rt, size_t n);

// Joins pad a to pad b, as connect; but where that copper would lie on a
// track of another connection that ends in b (lies_beside: another
// capacitor's to the same pin, a pad's that shares its via) or on the
// neck of b's own via (of a join of a decoupling capacitor bent for
// want of a square one, pcb_decap_bend, the way round it would lie
// there instead), on the layer of cn, it ends on that track or
// via instead, its width or more past
// the pad the track leaves (clip_aims), or on b's pad, whichever is
// nearer: a connection from a to b all the same, a tee there; with no
// way so, from pad to pad.
int connect_pin(struct router *rt, const struct conn *cn,
		const struct pcb_end *a, const struct pcb_end *b);

// Whether a run of the tracks of the connections of net n from first on
// runs along a run of another track of the net on its layer, its line
// off by off or more (runs_along): with off 0, on its line or off it.
int lies_beside(const struct router *rt, int n, size_t first, double off);

// The net of statement st if it asks for tracks (fork, path, width PIN
// PIN, on LAYER PIN PIN), or -1.
int stmt_net(const struct router *rt, const struct pcb_stmt *st);

// Whether statement st of tracks, of net n, is laid in this round: in
// its block's (pcb_stmt_home), else with its net.
int stmt_here(struct router *rt, const struct pcb_stmt *st, int n);

// Whether name is one of the n names of list.
int named(char **list, size_t n, const char *name);

// routesearch.c

// The number of steps from 0 by step to len, len itself if it is one
// (to within STEP_SLACK of a step).
int steps_upto(double len, double step);

// The number of steps from 0 by step short of len.
int steps_below(double len, double step);

double cx(const struct router *rt, int i);

double cy(const struct router *rt, int j);

// A part for a message: NAME (REF).
int inside_spot(const struct pcb_spot *s, double x, double y, double grow);

// Whether disk d keeps every rule of copper (pcb_piece_legal): of a
// track (a layer), its clearance from all copper not of its net, the
// edge rule and the boxes closed to its net; of a via (layer -1), the
// rules of a via besides.  Sets *who to what is hit, in a buffer the
// next call overwrites.
int free_at(const struct router *rt, const struct disk_on *d, const char **who);

// The box of the relief of pad k of part q, its spokes and the copper
// they reach: the pad's box grown by rule thermalgap and twice rule
// spokewidth.
void relief_box(const struct pcb *b, size_t q, size_t k, double box[4]);

// Sets up the window for the connection cn about mid, its grid through
// grid: the cells its track may not take, each obstacle in the window
// marked in the cells round it.
void window(struct router *rt, const struct conn *cn, struct pcb_pt mid,
	    struct pcb_pt grid);

// The cell nearest p, or -1 off the window.
int cell_at(const struct router *rt, const double p[2]);

// The connections of the -v trace, and of the messages: PART.PAD (REF).
const char *pad_label(struct router *rt, const struct pcb_end *e);

// The point of pad s a track of width w joins it at, toward (x, y): its
// center, or of a long pad the point of the line between its ends
// nearest (x, y), so a pad met from its side is joined there; but of
// the points of that line where the track keeps the edge rule, the
// nearest to that one, if any does.
void pad_point(const struct router *rt, const struct pcb_spot *s,
	       const double to[2], double w, double p[2]);

// The point of segment g nearest to, into p.
void seg_point(struct pcb_seg g, const double to[2], double p[2]);

// Whether (x, y) is in a pad of the aims am: copper a track joins at
// the pad's point, as any pad, not on a track through it.
int in_pad_of(const struct aims *am, double x, double y);

// Clears the ends and the states of the search for a new one.
void new_search(struct router *rt);

// The search from the start cells to the target's: the state reached
// there, or -1, the cell nearest the target in *best.
int search_to(struct router *rt, int *best);

// The corners of the way found from state goal back to its start, into
// out, from b to a; returns the start cell.
int trace(struct router *rt, int goal, struct path *out);

// A point between the sections of the connection cn: on the grid of
// the first pad, the straight line's point p, or slid sideways (u the
// way across) off copper and out of cutouts, as near as it is clear;
// returns 0 if none is.
int midpoint(const struct router *rt, const struct conn *cn, const double *p,
	     const double *u, double q[2]);

// Whether the run from a through b to c goes straight on.
int straight_on(const double a[2], const double b[2], const double c[2]);

// Routes section i of sn of the connection cn, and adds its corners;
// returns 0 if there is no way.
int add_section(struct router *rt, const struct conn *cn, struct sections *sn,
		int i);

// The ends of the connection cn from pad a to pad b into sn: of a long
// pad, the point of the line between its ends nearest the other pad;
// or, with at, from the point at to a.
void connect_ends(const struct router *rt, const struct conn *cn,
		  const struct pcb_spot sp[2], const double *at,
		  struct sections *sn);

// routeconn.c

// Tells in stuck that the copper of the connection cn from the pad of
// key ka to that of kb breaks a rule (br), so it is not laid; and the
// statement that usually answers it: a width narrow enough by the
// distance it lacks, or moving the part.
void tell_illegal(struct router *rt, const struct conn *cn, const char *ka,
		  const char *kb, const struct pcb_breach *br);

void unzone(struct router *rt);

// Whether the copper of connection l starves a pad of a zone of another
// net on its layer of spokes, as pcbcheck(1) finds a starved thermal
// (pcb_spokes_joined, of the zone poured round the pad): fewer than
// rule spokes join it, and as many joined without the copper.  The
// first such pad, and its zone, into *g.
int starves(struct router *rt, long l, struct guard *g);

int add_link_track(struct router *rt, const struct conn *cn, const char *ka,
		   const char *kb, struct path all);

// What stands nearest the point p in the way of the connection cn, for
// a fault: what a disk about p as wide as its track, grown a cell at a
// time, first is not clear of.
const char *in_way(const struct router *rt, const struct conn *cn,
		   const double p[2]);

// Routes the connection cn of sn from sn->pa to sn->pb in sections,
// each within the window, on a grid laid through pa: one too long for
// one window along the way round (way_round), whose joints lie on a
// way that is there; if that finds none (it wants more room than the
// sections), or of a short one, along the straight line between its
// ends (straight_way).  Returns 0 if there is no way, and notes how
// coarse the cells of its way round.
int run_sections(struct router *rt, const struct conn *cn, struct sections *sn);

// Takes back the connections from first on, the vias that the ends of a
// connection that found no way made: they join nothing.
int unmade(struct router *rt, size_t first);

// Of each connection laid narrowed (tell_neck), the copper as it
// stands, tidied: the runs where its width fits laid so again
// (widen_runs), and, of one left narrowed anywhere, a note of the runs
// so, where the first starts, and where it found no way at its width.
void widen_necks(struct router *rt);

// Joins pad a to pad b, as connect_once, at the widest of the
// connection's width and its narrowings (neck_widths) that finds a way,
// noting the narrowing; none once the round is past its budget; the
// steps it takes are noted (note_slow).
int connect(struct router *rt, const struct conn *cn, const struct pcb_end *a,
	    const struct pcb_end *b, const double *at);

// Joins pad a to the copper of am, as connect_to_once, but not once the
// round is past its budget; the steps it takes are noted (note_slow).
int connect_to(struct router *rt, const struct conn *cn,
	       const struct pcb_end *a, struct aims *am);

// routenet.c

// The ends of net n to route: its pads placed, of every layer.
size_t top_ends(struct router *rt, int n, struct pcb_end **ends);

// Keeps pads a and b of a connection told lost or with no way.
void failed_at(struct router *rt, struct pcb_end a, struct pcb_end b);

// Joins the groups of ends x and y in zg.
void zone_join(size_t *zg, size_t x, size_t y);

// The index of pad e among the ends of net n, or its count.
size_t net_end(const struct router *rt, int n, struct pcb_end e);

// The group of each end of ne, joined by the connections there are, and
// with ne zoned by the areas (zone_groups): the end of the least index
// of its group.
void groups(const struct router *rt, struct net_ends *ne);

// An aim of a kind, of connection l, all else 0.
struct aim new_aim(int kind, long l);

// Adds an aim to am.
void add_aim(struct aims *am, struct aim a);

// Adds to am the segments of the tracks on layer ly and the vias of
// connection l.
void link_aims(const struct router *rt, long l, struct aims *am, int ly);

// Whether statement st is a fork of net n: fork NET PIN to PIN PIN.
int is_fork(const struct router *rt, const struct pcb_stmt *st, int n);

// The connection of net n between the pads of keys ka and kb, named
// either way, or -1.
long link_of(const struct router *rt, int n, const char *ka, const char *kb);

// The key of the pad of a pin (PART.PIN), or NULL.
char *pin_key(const struct router *rt, const char *pin);

// Carries out statement st, a fork of the net of ne: joins its two last
// pins by one connection, then its first pin to the middle of that
// copper, a connection named by the first pin and the second.
void fork_net(struct router *rt, struct net_ends *ne,
	      const struct pcb_stmt *st);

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
void track_stmt(struct router *rt, struct net_ends *ne,
		const struct pcb_stmt *st);

// Carries out statement st of the net of ne, a path, a width or an on
// of two pins: joins the pins it names, but those of a width naming a
// fork's pin and one of its targets, whose branch the fork lays.
void path_net(struct router *rt, struct net_ends *ne,
	      const struct pcb_stmt *st);

// The net of a name, or -1.
int net_of_name(const struct router *rt, const char *name);

// The length of the path p.
double path_len(const struct path *p);
// The most copper a decoupling capacitor's pad a may have to its pin c,
// or c to a: L of a statement decap naming the two, else rule decap
// (pcb(5)).
double decap_room(const struct router *rt, const struct pcb_end *a,
		  const struct pcb_end *c);

// Joins the groups of the pads of ne, of a signal net, that are apart
// yet, the pads an area of the net joins taken as joined (ne zoned):
// each decoupling capacitor to its pin first (decap_joins), then
// the nearest pad not joined to the nearest joined, the pads out
// left out, as are those that find no way, which then join each other
// where they can (join_left).
void free_pairs(struct router *rt, struct net_ends *ne, unsigned char *out);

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
int route_net(struct router *rt, int n, int stmts);

// routevia.c

// The part of a pad's key on net n, or -1; its pad in *pad, if pad.
long part_of_key(const struct router *rt, int n, const char *key, size_t *pad);

// Whether part q is a decoupling capacitor that stands at its supply pin
// (pcb_decap: no farther from it than its own length), the two on one
// layer and of a plane's net: they are joined by a track of their own.
// The capacitor's pad and the pin go to e.
int decap_at_pin(const struct router *rt, size_t q, struct pcb_end e[2]);

// Whether connection l is the track of a decoupling capacitor to its
// pin (decap_tracks): from the capacitor's pad to the pad of the pin.
// It is no way to the plane for either.
int decap_link(const struct router *rt, size_t l);

// Whether a connection of net n from pad key to its via, its plane or
// its net's copper is there; with decap, the track of a decoupling
// capacitor to its pin instead, which is no way to the plane.
int has_link(const struct router *rt, int n, const char *key, int decap);

// Takes into rt->line the pairs of pins joined by a track a statement
// lays from pad to pad after the vias: on LAYER PIN PIN, path (each pin
// and the next), via PIN by PIN2; rt->by the via PIN by PIN2; and the
// decoupling joins a round round lays (decap_lines).
void stmt_lines(struct router *rt);

// Where a track of the connection cn ends for pad e, into s: the pad,
// on the layer of cn or a hole; else the via of the pad, as a round pad
// of every layer: the one it has, or one made now by the rule of a
// plane's via (via_spot), on its neck (pcb_neck_width).  Returns 0 if the
// via finds no room, and why says so as the fault of a plane's pad
// does, into why of STUCK_LEN / 2.
int end_spot(struct router *rt, const struct conn *cn, const struct pcb_end *e,
	     struct pcb_spot *s, char *why);

// Tells each via and each plated hole of a plane's net that stands in
// no region of the plane, and so joins nothing there; but for a pad
// that the track of an on statement joins (pcb_on_table).
void region_faults(struct router *rt);

// Whether a track w wide may end on pad key of net n, or on the copper
// of its connection: not on the pad of a small part of two pins on a
// plane whose other pad is on none, if wider than that pad's neck
// (pcbcheck(1): the pads heat alike).
int heats_alike(const struct router *rt, int n, const char *key, double w);

// Gives each pad of net n, of no plane but of an area, that a via
// statement names its via, on a neck, as pad_via gives a plane pad's:
// the via joins the net's areas on the other layers.
void area_vias(struct router *rt, int n, int join);

// Gives each pad of plane net n a via, on a neck track: the nearest
// place clear of all else, the via gap from the pads of its net and the
// mask web from every opening, out the way the source says or, else,
// straight out of the pad, another way only with no place clear there
// (via_spot); with join, a pad with no room for
// one joins its net's copper that has one.  A pad on its plane's own
// layer needs none: it is in the pour, or, a pad of a small part of two
// pins, joined to it by a neck.
void vias(struct router *rt, int n, int join);

// Whether a pad of the pin of p, of plane net n, reaches its plane
// itself: a hole, a pad in the pour, or a pad with a via of its own; the
// pads of one pin join inside the part (pcbfp(5)), so PIN/N reaches it
// by any pad of its pin.  A pin of a part not placed, or of another
// block, is not told.
int pin_on_plane(const struct router *rt, int n, struct pcb_end p);

// Tells each via PIN by PIN2 whose PIN2 ends with no via to the plane:
// PIN then has none either.
void by_faults(struct router *rt);

// Takes the copper of connection l off the board, or, l -1, the copper
// of net n of no connection; a connection taken off is of no net.
void rip(struct router *rt, int n, long l);

// routekeep.c

// The size of a net, to order them: its pads and their spread.
double size_of(const struct router *rt, int n);

// Takes in, as obstacles to the copper the round lays anew, the copper
// that stays of the rounds round it, as the layout has it: of the
// board's and of each block holding the group, of a round laid out on
// the board.  So a block laid out again leaves the copper round it where
// it is.
void outer_copper(struct router *rt);

// Takes in the copper of each block the layout is made of (the groups
// of block statements in scope that no other holds): its layout's, moved
// as pcbplace moved its parts (by its first part placed), in place of
// what the layout had of it; kept as it is, but a fault where the
// block's section lays a net by statements other than its words now
// (words, pcb_net_words).  Returns the first connection of the blocks':
// they are all those from it on.
size_t block_copper(struct router *rt, char **words);

// Finds the twin of each connection before ours, the layout's: the
// connection of a block from ours on of its net, from and to the same
// pads (the via of a pad of the block, which the layout had either from
// the block or made in this round where the block's could not stay).
void twins(struct router *rt, size_t ours);

// Takes the copper set aside off for good: of each connection whose
// twin is kept.
void drop_aside(struct router *rt);

// Gives way to twins: a connection whose twin is kept is not; one
// whose twin is no longer kept is again, once, if it was on its own
// and its copper is still there (rip_fresh leaves it while its twin is
// kept).  So the copper the round laid in place of a block's that
// could not stay is kept, and the block's is when it can.
void twin_way(struct router *rt);

void keep_links(struct router *rt, const int *fresh, size_t ours);

void keep_forks(struct router *rt);

// The copper of the second net of a pair is kept only with the first
// net's: with all of it there and kept, or with none of it while the
// round routes none (the first net waits, or is another round's), as
// the second was laid alone and is laid alone again.
void keep_pairs(struct router *rt);

// A tee is kept only with the copper it ends on, a tee of a tee too;
// and a connection that ends at the via of a pad only with that via.
void keep_tees(struct router *rt);

// Marks fresh each net two of whose tracks the layout made (of its
// connections before ours, not a block's, nor the layout's copy of a
// block's) run side by side, the one doubling the other
// (pcb_side_by_side): copper made before a connection could end on its
// net's copper, made anew whole.  The round's track beside a block's is
// no such copper: the block's was there first; nor are two tracks the
// round lays from pad to pad (pad_to_pad), as it lays them again, nor
// a tee beside the copper it ends on (tee_beside), nor a neck or two
// tracks out of one pad (pcb_doubles).
void doubled_nets(const struct router *rt, int *fresh, size_t ours);

// Rips the copper not kept, and the copper of no connection.
void rip_fresh(struct router *rt);

// The block statement, in scope and held by no other block, whose
// group holds name (a part, a pad or a net of it); -1 for none.
long top_block_of(const struct router *rt, const char *name);

// Whether the copper of connection l, a block's, not legal as br says,
// comes on another block's part or copper: then it stays, as all of a
// block's copper does, and the fault, told once for the block, says to
// move it.
int block_on_block(struct router *rt, size_t l, const struct pcb_breach *br);

// Whether the copper of connection l, a block's, not legal as br says,
// comes on the copper of another block the round knows the place of
// (PCB_FOREIGN) alone: then it stays, a block's settled copper, and a
// warning says that copper is to be laid again in its own round.
int block_on_foreign(struct router *rt, size_t l, const struct pcb_breach *br);

// Keeps the words of why connection l's copper is dropped in this round,
// as breach br says.
void drop_why(struct router *rt, size_t l, const struct pcb_breach *br);

// Keeps the words of why connection l's copper is dropped in this round,
// a tee too wide to heat alike.
void drop_hot_why(struct router *rt, size_t l);

// Tells each connection the layout had, of a block or the round's own,
// whose copper went in the keep stage and that the round did not make
// again: dropped for a rule it breaks (keep_legal), or a block's that
// went with copper so dropped (a tee's, a fork's, a pair's, one ending
// at a via) or whose via stands in no region.  A signal net the round
// routes is routed anew whole, and its own faults tell what it could
// not join; a net that waits keeps none.  So no connection is lost
// untold.
void lost_faults(struct router *rt);

// The neck of connection l kept, its pad's to its via, whose track is
// not square (pcb_track_square): laid anew square out of the pad to the
// via where it stands (pcb_neck_path), if that keeps every rule, so a
// via stays where it is while its neck changes shape.
void square_neck(struct router *rt, long l);

// Copies the copper of connection l into the old copper of rt.
void save_old(struct router *rt, long l);

// Puts the copper of connection l of net n saved (save_old) back.
void put_old(struct router *rt, long l, int n);

// Forgets the copper saved (save_old).
void free_old(struct router *rt);

// routetidy.c

// Of each connection kept whose copper keeps every rule but its shape,
// or turns sharp (keep_legal), once the rest is routed: from pad to
// pad, it is laid anew, square, if the round finds a way that keeps the
// tees on it; else, and of a neck or a tee, the copper stays, its shape
// a fault of pcbcheck(1), so no connection is lost for its shape.
void reshape(struct router *rt);

// How far off the line of run o of its net the run from a to c of a
// track w wide lies, where it runs along it (parallel, beside it for
// more than the narrower width, off by less than that width); else -1.
double runs_along(const double a[2], const double c[2], double w,
		  const struct pcb_piece *o);

// Tidies the round's copper, kept or laid anew, connection by
// connection (tidy_link): a first pass, then passes cutting anew while
// a cut changes, MITER_PASSES at most.  Stops short of the round's
// budget (TIDY_SHARE of it, each connection tidied TIDY_STEPS): what is
// left is tidied in the next round.
void tidy(struct router *rt);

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
int keep_legal(struct router *rt);

#endif
