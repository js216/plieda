// SPDX-License-Identifier: GPL-3.0-only
// pcbcopper.h -- The copper of a board: its pieces, distances and joins
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The copper model pcbcheck judges a board by and pnr routes on: each
// pad, track segment and via as a piece (struct pcb_item), the
// distances between pieces, and which pieces join (pcb(5), Copper):
// pieces overlapping on a layer, a via or plated hole on every layer,
// a pour or plane as filled, a footprint's joined record; two pieces
// join only where their overlap holds a disk half as wide as the
// narrower of the two (pcb_sound).  Lengths in mm.

#ifndef PCBCOPPER_H
#define PCBCOPPER_H

#include "pcbsrc.h"

#define PCB_TOUCH 1e-6 // Copper this near touches, in mm.
#define PCB_SQUARE 1e-3 // A run this near an axis or 45 degrees lies so.
#define PCB_SIDE_ENTRY 3.0 // A pad this many tracks wide may be entered across.
enum { PCB_PAD, PCB_SEG, PCB_VIA }; // The kinds of pieces of copper.

// A piece of copper: a segment from a to b (a point, for a round pad or
// a via) grown by r, or with rect the box a-b grown by r, its corners
// round (r 0, square), with diag that box turned 45 degrees about its
// middle (pcb_box_corners, of a pad of a part so turned); its box,
// round it all; on a layer (-1
// every layer); its net; the drill of a plated hole at its middle; the
// line of its statement; and what it is: a pad (part and pad), a
// segment of a track (track, and its end point seg), or a via.
struct pcb_item {
	int kind, net, layer, rect, diag, line;
	double ax, ay, bx, by, r, drill;
	double box[4];
	size_t part, pad, track, seg, via;
};

// The joins made, in turn: a pair of nodes each (pcb_connect_pours).
struct pcb_joinlog {
	size_t (*pair)[2];
	size_t n;
};

// The copper of board b: its pieces and the first of each part's pads
// among them; the nodes of what touches, the items, then the pieces of
// each pour from pbase (up, the union-find of them); the pairs of
// items of one net that only graze (pcb_sound); the pours as filled;
// and reach, the farthest a rule between two pieces looks.  The pads of net n are items netpad[k]
// for k from netpadat[n] to netpadat[n + 1], in order; its vias
// b->via[netvia[k]] alike.
struct pcb_copper {
	const struct pcb *b;
	struct pcb_item *it;
	size_t nit;
	size_t *padbase;
	size_t *netpad, *netpadat, *netvia, *netviaat;
	size_t *up;
	size_t (*graze)[2];
	size_t ngraze;
	size_t *pbase, nnode;
	struct pcb_area *pours;
	double reach;
	struct pcb_joinlog *log; // If set, each join is added to it.
};

// ---- Distances

// The distance from p to the segment a-b, its point nearest into at.
double pcb_seg_dist(const double p[2], const double a[2], const double b[2],
		    double at[2]);
// The distance between segments a-b and c-d, a point between their
// nearest points into at.
double pcb_seg_seg(const double a[2], const double b[2], const double c[2],
		   const double d[2], double at[2]);
// The distance from the segment a-b to the box c (x0 y0 x1 y1), 0 if
// they meet; a point between into at.
double pcb_seg_box(const double a[2], const double b[2], const double c[4],
		   double at[2]);
// The gap between items a and c, 0 where they touch; a point between
// into at.
// The clearance between items x and y of two nets: the larger of their
// nets' (rule clearance of no net), and rule padgap where either is a
// pad.
double pcb_clearance(const struct pcb *b, const struct pcb_item *x,
		     const struct pcb_item *y);
double pcb_gap(const struct pcb_item *a, const struct pcb_item *c,
	       double at[2]);
// The gap between items a and c, as pcb_gap, and the points midway
// that pcb_gap gives of the pair taken either way into at[0] and
// at[1]: where they run side by side, nearest along a stretch, those
// of its two ends.
double pcb_gap_mids(const struct pcb_item *a, const struct pcb_item *c,
		    double at[2][2]);
// The gap between the courtyards of parts q and o, 0 where they meet;
// a point between into at.
double pcb_courts_gap(const struct pcb_part *q, const struct pcb_part *o,
		      double at[2]);
// The gap from the wall of the plated hole of item h to the copper of
// item c; HUGE_VAL if h has none.
double pcb_wall_gap(const struct pcb_item *h, const struct pcb_item *c);
// The rule the plated hole of item h keeps from copper of other nets:
// rule viaholegap of a via, pcb_pad_hole_rule of a pad with a hole,
// else 0.
double pcb_hole_rule(const struct pcb *b, const struct pcb_item *h);
// Whether the plated hole of each of items a and c keeps its rule and
// m from the copper of the other.
int pcb_holes_keep(const struct pcb *b, const struct pcb_item *a,
		   const struct pcb_item *c, double m);
// The gap from the disk (x, y, r) to item c.
double pcb_disk_gap(const struct pcb_item *c, double x, double y, double r);
// Whether items a and c share a layer.
int pcb_same_layer(const struct pcb_item *a, const struct pcb_item *c);
// Whether (x, y) lies inside the polygon xy of n corners.
int pcb_in_poly(const double *xy, size_t n, double x, double y);
// Whether pad k of placed part q is on pour r: of its net, on its layer
// or a hole, its middle in the pour's polygon and in none of the n rule
// areas a (pcb_ruleareas) forbidding pours on the pour's layer.
int pcb_on_pour(const struct pcb *b, const struct pcb_pour *r, size_t q,
		size_t k, const struct pcb_rulearea *a, size_t n);

// ---- The pieces and what joins

// Sets the box of item t from its shape.
void pcb_item_box(struct pcb_item *t);
// The item of pad k of part q.
struct pcb_item pcb_pad_item(const struct pcb *b, size_t q, size_t k);
// Whether via x, g mm from pad item y of its net, breaks rule viagap
// by more than m (m below 0 a slack): y soldered, x nearer it than the
// rule and m more, x's middle in no hot pad of y's pin.
int pcb_via_near_soldered(const struct pcb *b, const struct pcb_item *x,
			  const struct pcb_item *y, double g, double m);
// The item of segment j (from point j - 1 to j) of track i.
struct pcb_item pcb_seg_item(const struct pcb *b, size_t i, size_t j);
// The item of via i.
struct pcb_item pcb_via_item(const struct pcb *b, size_t i);
// Starts the copper of b: each pad of a placed part, track segment and
// via, reach, and the pads and vias of each net.
void pcb_gather(struct pcb_copper *cu, const struct pcb *b);
size_t pcb_find(const struct pcb_copper *cu, size_t i);
// Whether pads a and c are of one tie record of one part: its own
// copper joins them, of two nets.
int pcb_tied(const struct pcb *b, const struct pcb_item *a,
	     const struct pcb_item *c);

// What two items near each other are to each other (pcb_pair).
enum { PCB_APART, PCB_SAME, PCB_OTHER };
// Whether items a and c, touching, overlap soundly, not by a graze, a
// tangent touch or a nick of a corner: their overlap holds a disk half
// as wide as the narrower of the two (a pad's narrow side, a track's
// width, a via's diameter).
int pcb_sound(struct pcb_item a, struct pcb_item c);
// Whether the point between items a and c of cu, of one net, that
// pcb_gap gives lies in other copper of their net on a layer of both:
// an item but a and c, or a kept piece of a pour.
int pcb_covered(const struct pcb_copper *cu, size_t a, size_t c);
// Whether items x and y of one net join, as pcb_pair joins them: on a
// layer they share, touching, and soundly (pcb_sound).
int pcb_joins(const struct pcb_item *x, const struct pcb_item *y);
// Joins items a < c as they join: segments of one track, pads of one
// pin of a part where they touch, and two items of one net where they
// touch soundly (pcb_sound), but two that only graze, kept in graze.
// Returns PCB_APART for items on two layers, of one track, a
// footprint's own pads of one net or tie, or tied; else PCB_SAME for
// one net, PCB_OTHER for two; their gap into *g and a point between
// into at.
int pcb_pair(struct pcb_copper *cu, size_t a, size_t c, double *g,
	     double at[2]);
// Calls f on every pair of items a < c near enough to matter (within
// reach), in an order fixed by the items.
void pcb_pairs(struct pcb_copper *cu,
	       void (*f)(struct pcb_copper *cu, size_t a, size_t c, void *ctx),
	       void *ctx);
// Joins the pads of each pin a footprint's joined record names.
void pcb_joined_pins(const struct pcb_copper *cu);
// The end of the piece of the clean set s whose outline is ring i: the
// ring after its last hole.
size_t pcb_piece_end(const struct pg_set *s, size_t i);
// Fills the pours, starts the nodes and their union-find, and joins the
// kept pieces of pours of one net and layer that overlap.
void pcb_cu_pours(struct pcb_copper *cu);
// Joins the kept pieces of pour i to what of its net they touch: its
// pads (pcb_pad_pieces), vias, and the tracks of its layer they overlap
// soundly (pcb_round_pieces).
void pcb_join_pour(const struct pcb_copper *cu, size_t i);
// All of the above: the copper of b gathered and joined, with the
// pours as filled given (pcb_pours of b, NULL to fill them), which cu
// takes, and each join it makes added to log (NULL for none): the
// nodes of what remains joined without some pieces are those the joins
// of no such piece join, for a test of copper taken away without
// joining anew.
void pcb_connect_pours(struct pcb_copper *cu, const struct pcb *b,
		       struct pcb_joinlog *log, struct pcb_area *pours);
void pcb_cu_free(struct pcb_copper *cu);

// Whether the point (x, y), an end of segment item s, lies on item o:
// on a layer they share, touching it, as pcb_end_meets finds it.
int pcb_end_on(const struct pcb_item *o, const struct pcb_item *s, double x,
	       double y);
// Whether the point (x, y), an end of segment item s, touches copper
// other than its own track: another item on its layer (pcb_end_on), or
// a pour's kept piece.
int pcb_end_meets(const struct pcb_copper *cu, const struct pcb_item *s,
		  double x, double y);
// The pad item of net n on layer l (a hole on every layer) whose copper
// holds the point (x, y), into *at; whether there is one.
int pcb_pad_at(const struct pcb_copper *cu, int n, int l, double x, double y,
	       size_t *at);
// Whether pad item o, of net n on layer l (a hole on every layer),
// holds the point (x, y), as pcb_pad_at finds it.
int pcb_pad_holds(const struct pcb_item *o, int n, int l, double x, double y);

// ---- Keepout areas and mask

// Whether item x comes into the polygon xy of n corners.
int pcb_in_area(const struct pcb_item *x, const double *xy, size_t n);
// Whether segment item x, a track's, is its net's way into keepout area
// a to its own pad: the part of it within its width of the area's box
// lies in the strip as wide as a pad of its net on its layer that the
// box so grown holds some of, from the pad straight out of the box by
// the side nearest the pad's middle (of sides as near, the first of
// right, up, left, down).
int pcb_way_in(const struct pcb_copper *cu, const struct pcb_rulearea *a,
	       const struct pcb_item *x);
// The mask opening of pad item x, of its shape (pcb_opening): the pad
// grown by its mask on each side, a square box square, else round.
struct pcb_item pcb_opening_item(const struct pcb *b, const struct pcb_item *x);

// ---- Decoupling (pcb(5), Decoupling)

#define PCB_GROUND "GND" // A net whose name holds this is a ground.
#define PCB_POWER "power" // The class of a supply net, or POWER.NAME.

// A decoupling capacitor: the part, its pad on the supply net, the pad
// item it decouples, the net, the most copper allowed between and the
// line of the decap statement that allows it (0 for rule decap); how
// far its middle is from the pin's pad, and its length, pads end to
// end.
struct pcb_decoupling {
	size_t part, pad, pin;
	int net, line;
	double most, far, len;
};
// Whether placed part q is a decoupling capacitor (a capacitor, with any
// by its designator too, of two pads, one on a ground and the other on a
// supply, decoupling a pin of it), into dc.
int pcb_is_decap(const struct pcb_copper *cu, size_t q, int any,
		 struct pcb_decoupling *dc);

// ---- The shape of tracks (pcb(5), Shape)

// Whether the run (dx, dy) goes along x or y or at 45 degrees to them.
int pcb_square_run(double dx, double dy);
// The ends p, (p[0], p[1]) on the run before and (p[2], p[3]) on the
// run after, of the cut at 45 degrees, legs w, of the corner at point
// (a[2], a[3]) of the runs from (a[0], a[1]) and to (a[4], a[5]): along
// each run, exactly along x or y or at 45 degrees where it goes so
// (pcb_square_run).
void pcb_cut_ends(const double *a, double w, double p[4]);
// The spot of pad item i.
struct pcb_spot pcb_spot_of(const struct pcb_copper *cu, size_t i);
// The ways a track of width w may leave pad s from its point p: 1 along
// x, 2 along y, 3 either.
int pcb_exit_axes(const struct pcb_spot *s, double w, const double p[2]);
// Whether track t is a bridge: one straight run along x or y from the
// middle of a pad of its net to the middle of another, across a gap no
// longer than either pad along the run, the track no wider than either
// across it.
int pcb_bridge(const struct pcb_copper *cu, const struct pcb_track *t);
// The way end e (0 its first point, 1 its last) of track t leaves the
// pad of its net it ends in: PCB_EXIT_OK, or PCB_EXIT_AXIS a way it
// may not (pcb(5), Shape), PCB_EXIT_SHORT turning nearer the pad's
// edge than its width; the pad item into *pad, the index of the run
// that crosses the pad's edge into *cross (0 for none), the point told
// at into at, the run's direction into d (a way it may not) or how far
// past the edge it turns into d[0] (short).
enum { PCB_EXIT_OK, PCB_EXIT_AXIS, PCB_EXIT_SHORT };
int pcb_exit(const struct pcb_copper *cu, const struct pcb_track *t, int e,
	     size_t *pad, size_t *cross, double at[2], double d[2]);
// The same of pad item x, of a placed part of cu's board, in cu or not,
// that end e of track t lies in (pcb_pad_holds).
int pcb_exit_from(const struct pcb_copper *cu, const struct pcb_track *t, int e,
		  const struct pcb_item *x, size_t *cross, double at[2],
		  double d[2]);

#define PCB_SHORT_RUN 0.05 // A run shorter than this is short, in mm.

// Whether point (x, y) of track t lies in a pad or on a via of its net.
int pcb_in_pad_or_via(const struct pcb_copper *cu, const struct pcb_track *t,
		      double x, double y);
// Whether pcbcheck notes the run from point j - 1 to j of track i as a
// jog (pcb(5), Shape): shorter than the track is wide, not under
// PCB_SHORT_RUN, not both its ends in a pad or on a via of its net,
// between two runs, and a way round it fits (pcb_jog_fits, its value,
// the corner into m).
int pcb_jog_noted(const struct pcb_copper *cu, size_t i, size_t j, double m[2]);
// Whether pcbcheck notes the corner at point k of track i (pcb(5),
// Shape): its runs at right angles (80 to 100 degrees), in no pad nor
// on a via of its net and joined there by no other copper of its net,
// and a cut at 45 degrees, legs the track's width, would fit, leaving
// none of the notes of shape.
int pcb_cut_noted(const struct pcb_copper *cu, size_t i, size_t k);

#endif
