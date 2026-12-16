// SPDX-License-Identifier: GPL-3.0-only
// pcbgeom.h -- The shapes of copper and the rules between them
// Copyright (c) 2026 Jakob Kastelic

// One set of shapes and distances for the router and the checker, so
// the router lays no copper the checker faults: a pad by its shape (a
// box, or a disk for a round pad), a track as a segment with round ends,
// a via as a disk, to the copper and to the openings of the mask alike.

#ifndef PCBGEOM_H
#define PCBGEOM_H

#include "pcbsrc.h"

#define PCB_SLACK 1e-6 // What a rule lets go of rounding, in mm.
#define PCB_TOUCH 1e-9 // Copper this near touches, in mm.
#define PCB_ON 1e-3 // A point this near copper is on it, in mm.
// What a run of a track may be off along x or y, or off 45 degrees to
// them, in mm: the rounding of the layout and more.
#define PCB_SQUARE 1e-3
// A run of a track shorter than this is short, in mm.
#define PCB_SHORT_RUN 0.05

// A piece of copper: a segment from a to b (a point, for a round pad or
// a via) grown by r, or with rect the box a-b; on a layer (-1 every
// layer); its net; a via, or a pad (part and pad, else -1), or a segment
// of a track of connection link (else -1); the drill of a plated hole
// at its middle, a pad's or a via's (0 for none, or of a via the rule's);
// and what it is, for a message: a pad's part, a track's net, "a via".
struct pcb_piece {
	int net, layer, rect, via;
	double ax, ay, bx, by, r, drill;
	const char *what;
	long part, pad, link;
};

// The piece of pad k of placed part q.
struct pcb_piece pcb_pad_piece(const struct pcb *b, size_t q, size_t k);
// The piece of segment j (from point j - 1 to j) of track t.
struct pcb_piece pcb_seg_piece(const struct pcb *b, const struct pcb_track *t,
			       size_t j);
// The piece of via v.
struct pcb_piece pcb_via_piece(const struct pcb *b, const struct pcb_via *v);
// The piece of a track of net n on layer l from a to c, of width w; of
// a via (l < 0), a disk at a of diameter w.
struct pcb_piece pcb_new_piece(int n, int l, struct pcb_seg s, double w);
// The distance between two segments.
double pcb_seg_seg(const struct pcb_seg st[2]);
// The gap between two pieces of copper, 0 where they touch or overlap.
double pcb_gap(const struct pcb_piece *a, const struct pcb_piece *b);
// The gap under rule holegap between pieces a and c of two nets: from
// the wall of the plated hole of either (pcb_piece) to the copper of
// the other, the less; INFINITY if neither has a hole.
double pcb_hole_gap(const struct pcb *b, const struct pcb_piece *a,
		    const struct pcb_piece *c);
// Whether two pieces share a layer.
int pcb_same_layer(const struct pcb_piece *a, const struct pcb_piece *b);
// The distance between two boxes, x0 y0 x1 y1; 0 if they overlap.
double pcb_box_gap(const double *a, const double *c);
// Whether copper c, a run of a track or a via, joins pad a: on a layer
// they share, they overlap, and soundly, not by a graze or a nick of a
// corner: their overlap holds a disk half as wide as the narrower of
// the two (pcbcheck(1)).
int pcb_joins_pad(struct pcb_piece a, struct pcb_piece c);

// A rule a piece of copper breaks: its name (clearance, holegap, edge,
// viagap, maskweb, drillgap, keepout, strip), its value and the distance; what
// it comes near, as the router names what is in the way (a part NAME
// (REF), a net, "the edge", a statement) and as a fault names it (pad
// PART.PAD (REF), a track of NET); and where.
struct pcb_breach {
	const char *rule;
	double limit, d;
	char who[1200];
	char what[1200];
	double at[2];
	long link; // The connection of the copper met, -1 none.
};

// The cells of no copper wholly enclosed by copper in box (x0 y0 x1
// y1): the pieces own (n of them) and the track of net, layer and width
// w along xy (np points), the box laid over with cells step wide (wider
// past PCB_ENCLOSED_CELLS of them), a cell copper where its middle is,
// the rest reached from the box's edge through cells of no copper; how
// many.  An acid trap where a track's way opens one in its net's copper.
#define PCB_ENCLOSED_CELLS 40000
size_t pcb_enclosed(const struct pcb_piece *own, size_t n, const double *xy,
		    size_t np, int net, int layer, double w,
		    const double box[4], double step);
// Whether piece p (a track's segment, or a via) keeps every rule of
// copper against the board as it stands, the copper of other nets and
// the pads of its own: the clearance from the copper of other nets on
// its layer; rule holegap from the wall of every unplated hole, and
// between a plated hole and copper of another net; with
// edge, the edge rule (a group laid out alone has no outline); of a
// via, the via gap from the pads of its net soldered, the mask web from
// every opening soldered, rule drillgap from every other drill and the
// keep-outs of the holes; of a track, the boxes closed to its net and,
// on an outer layer, the keep-outs of the holes of other nets and of
// the unplated holes.  The first rule broken goes to br, if not NULL.
int pcb_piece_legal(const struct pcb *b, const struct pcb_piece *p, int edge,
		    struct pcb_breach *br);
// The same of all the copper of connection l, and of its tracks the
// shape (pcb_track_square, or pcb_decap_bend), unless it is a track
// statement's.
int pcb_link_legal(const struct pcb *b, long l, int edge,
		   struct pcb_breach *br);
// The same, but for the shape: every rule of copper alone.
int pcb_link_fits(const struct pcb *b, long l, int edge, struct pcb_breach *br);
// The words of breach br: "comes D mm from WHAT at X Y, under RULE V",
// or of a rule of no distance what it is in, into buf of n.
void pcb_breach_text(const struct pcb_breach *br, char *buf, size_t n);
// Whether piece p, a segment of a track on an outer layer (the top or
// the bottom, where a screw's head and washer sit), comes into the
// keep-out of a hole of another net, or of an unplated hole (pcbfp(5)):
// the hole, as hole PART.PAD (REF) or pcb_npth_name, into why of n, and
// the point of p nearest it into at; returns its part plus 1, or 0.
int pcb_track_keepout(const struct pcb *b, const struct pcb_piece *p, char *why,
		      size_t n, double at[2]);
// The shape of routed copper (pcb(5), Shape): each run of a track goes
// along x or y or at 45 degrees to them (pcb_square_run, of a run dx
// dy), and a track ending at a pad of its net (its center, or a point of
// a long pad's line) leaves it square: the run that crosses the pad's
// edge goes along one of its axes (pcb_exit_axes: of a long pad,
// pcb_pad_ends, its length, or across it where wide enough) and on straight past the edge by the
// track's width before a bend, or straight to the track's other end,
// or to a bend in the ring of the via it ends at; runs inside the pad
// are the pad's copper; a bridge (pcb_bridge) is square as it is.
// Returns 0 if track t breaks this, told in br:
// rule angle (d, the angle in degrees), exit (d, the angle out of the
// pad) or stub (d, how far past the edge it bends, limit, its width).
int pcb_track_square(const struct pcb *b, const struct pcb_track *t,
		     struct pcb_breach *br);
// Whether track t is a bridge, square though it leaves a long pad
// across its length: one straight run along x or y from the center of
// a pad of its net to the center of another, on its layer, one of them
// at least a long pad (pcb_exit_axes) the run crosses, the pads facing
// each other across a gap no longer than either pad along the run, and
// the track no wider than either pad across it.
int pcb_bridge(const struct pcb *b, const struct pcb_track *t);
// Every way track t breaks the shape of pcb_track_square, up to max of
// them into br (NULL: none told): each end that leaves its pad off the
// axis or turns short of the stub, each run askew besides; returns
// their number, no more than max.
size_t pcb_track_breaks(const struct pcb *b, const struct pcb_track *t,
			struct pcb_breach *br, size_t max);
// Whether track t is the join of a decoupling capacitor to its pin
// (pcb_decap), the one end pad its capacitor's pad and the other its
// pin, in the one shape besides the square that pcb(5) allows it: square
// out of one of the two pads (pcb_track_square) and from the end of the
// stub one run at 45 degrees into the other, its runs inside the pads
// as they may be; the pad entered at 45 degrees into oblique (NULL:
// not wanted); or one straight run along x or y from the center of the
// one pad to that of the other, 2, the pad it leaves off its axis into
// oblique.  pcbroute(1) lays it only where it finds no square join.
int pcb_decap_bend(const struct pcb *b, const struct pcb_track *t,
		   struct pcb_end *oblique);
// Whether tracks t and u join two decoupling capacitors (pcb_decap_any)
// each to its pin, the two pins not one.
int pcb_decap_joins(const struct pcb *b, const struct pcb_track *t,
		    const struct pcb_track *u);
int pcb_square_run(double dx, double dy);
// Whether the track along points xy turns sharp at point k (of 1 to the
// last but one): its runs there meet at under 90 degrees, the one going
// back along the other by more than PCB_SQUARE.
int pcb_sharp_turn(const double *xy, size_t k);
// Whether a run dx dy of a track is short: under PCB_SHORT_RUN long.
int pcb_short_run(double dx, double dy);
// The most runs of a track pcb_jog_ways moves with a jog.
#define PCB_JOG_REACH 6
// A way round a jog: points i to j of a track give way to the points q
// (nq of them); joined, the jog gone (0), the jog moved to the track's
// end (1) or start (-1), the runs either side met at one corner (2), or
// a short run at an end gone, the run before it laid through the end
// (3).
struct pcb_jog_way {
	size_t i, j, nq;
	int moved;
	double q[2 * (PCB_JOG_REACH + 3)];
};
// The ways to lay the track along points xy (n of them) without its run
// k (from point k to k + 1) where it is, the rest as it is, each run
// along x or y or at 45 degrees and none longer: a join of fewer runs
// from point k or one of the two before it to point k + 1 or one of the
// two after it, one straight run or two meeting at 45 degrees; the
// runs either side met at one corner; a short run (pcb_short_run) at an
// end of the track gone, the run before it laid through the end to meet
// the one before that; else the jog moved to
// an end of the track, the runs on that side (up to
// PCB_JOG_REACH) moved by it; runs going on one way made one; each with
// no more turns at right angles (of runs not short, pcb_short_run) or
// sharp (pcb_sharp_turn) than the track has.  Up to max of them into way, joins first, the fewest runs
// first; returns their number.
size_t pcb_jog_ways(const double *xy, size_t n, size_t k,
		    struct pcb_jog_way *way, size_t max);
// The axes a track w wide leaves pad s along, its run across the edge
// through point p of the pad (NULL: its center): 1 x, 2 y, 3 either;
// of a long pad (pcb_pad_ends) its length, and across it too where the
// pad is PCB_SIDE_ENTRY times w wide or more and p a width w or more
// clear of its ends along it, so the track crosses its long side.
#define PCB_SIDE_ENTRY 3.0
int pcb_exit_axes(const struct pcb_spot *s, double w, const double *p);
// How far a track w wide from point p of pad s runs straight the way
// (ux, uy), of x or y, before a bend: to the pad's edge, and w on.
double pcb_stub(const struct pcb_spot *s, const double p[2], double ux,
		double uy, double w);
// The neck from point p of pad s to a via at v of ring diameter ring, w
// wide, square (pcb_track_square): straight out along the axis nearer
// v (of those of pcb_exit_axes), and a via off the axis by a jog of 45
// degrees, right past the stub (pcb_stub) and on along the axis to v,
// or with jog at v; a via beside the stub, at 45 degrees past it and on
// square to the axis; a via nearer than the stub, straight to the point
// beside it and on square in its ring.  Its corners, x and y by turns,
// into xy; returns their number, 2 to 4, or 0 if no such neck reaches
// v.
size_t pcb_neck_path(const struct pcb_spot *s, const double p[2],
		     const double v[2], double w, double ring, int jog,
		     double xy[8]);
// Whether connection l joins the pins of a track statement, 1, or is
// the neck of a pad to the via a statement via PIN at DX DY of PART
// places, 2: its copper is the source's, laid exactly, whatever its
// shape (of a via, the neck a straight run where no square one reaches
// the point); else 0.
int pcb_link_stated(const struct pcb *b, long l);
// Whether connection l (-1 none) is a neck: the track from a pad to its
// via (of a plane, or of a layer change) or to its plane, the one copper
// that may be narrower than the connections of its pad, as wide as
// pcb_neck_width says (or narrowed, pcb_neck_narrowed) and held to that
// alone.
int pcb_is_neck(const struct pcb *b, long l);
// Whether track t, a neck narrower than its width w (pcb_neck_width),
// is narrowed as pcb(5) Widths lets it: one straight run, no narrower
// than rule track, that at w would break a rule of copper
// (pcb_piece_legal, with edge the edge rule).
int pcb_neck_narrowed(const struct pcb *b, const struct pcb_track *t, double w,
		      int edge);
// Whether tracks t and u of one net on one layer double each other
// (pcb_side_by_side, the stretch into *s): copper laid twice, but for a
// neck beside a track (each pad's own, square out of it) and two
// connections of one pad (each leaves it square, the one beside the
// other).
int pcb_doubles(const struct pcb *b, const struct pcb_track *t,
		const struct pcb_track *u, struct pcb_seg *s);
// Whether area l of b is laid in the round read: of the board's, any;
// of a block's, one of things all the round knows (pcb_round_knows;
// another is the board's, where what crosses it may cut it).
int pcb_zone_here(const struct pcb *b, size_t l);
// The area of its own net, of the copper a laid (pcb_areas), here
// (pcb_zone_here), that a
// segment of track t lies on whole, its width and all, in one piece the
// area keeps; its index into *j; or NULL.  The area joins what the
// segment joins, so the segment doubles it.  A neck, a pad's to its via
// or plane, is none, nor a track statement's (pcb_is_stmt_track).
const struct pcb_region *pcb_track_zoned(const struct pcb *b,
					 const struct pcb_area *a,
					 const struct pcb_track *t, size_t *j);

// The index of a board's copper by place, b->index: a grid of cells
// over the board, each listing the pads, the segments of tracks and the
// vias whose boxes reach into it, so pcb_piece_legal and
// pcb_track_keepout look at the copper about a piece alone, not at the
// whole board, and come to the same answer.  It holds while the parts
// stand still and their pads keep their nets; copper added since is
// indexed as it is first looked at; copper taken off or changed is
// told by pcb_index_stale, and the index is then made anew.
void pcb_index_build(struct pcb *b);
// Tells the index of b, if any, that copper was taken off or changed.
void pcb_index_stale(const struct pcb *b);
// Frees the index of b, if any.
void pcb_index_free(struct pcb *b);

#endif
