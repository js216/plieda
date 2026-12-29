// SPDX-License-Identifier: GPL-3.0-only
// pcbsrc.h -- The board source, its netlist and footprints
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The reader of the board programs: see pcb(5) for the source, pcbfp(5)
// for the footprints and netlist(5) for the netlist.  The source says
// where everything stands; nothing is placed or routed for it.  Lengths
// are in mm, y up; angles in degrees.

#ifndef PCBSRC_H
#define PCBSRC_H

#include "pgon.h"
#include <stdio.h>
#include <stdlib.h>

struct mpn; // util.h

// The shapes of pads: an oval (of a hole's land) is a stadium, its
// ends round (pcb_spot_oval).
enum { PAD_RECT, PAD_RRECT, PAD_CIRCLE, PAD_OVAL };
enum { PCB_CUTS = 8 }; // The most cutouts of a board.
// The keys of the fabrication notes, in their order (pcb(5)).
enum {
	FAB_LAYERS,
	FAB_STACKUP,
	FAB_MATERIAL,
	FAB_THICKNESS,
	FAB_COPPER,
	FAB_FINISH,
	FAB_MASK,
	FAB_SILK,
	FAB_IMPEDANCE,
	FAB_VIAS,
	FAB_HOLES,
	FAB_OUTLINE,
	FAB_ASSEMBLY,
	FAB_KEYS
};
extern const char *const pcb_fab_key[FAB_KEYS];

// A pad of a footprint: its name (the pin number), its shape and its
// box from the origin of the footprint, as seen from the top; a hole
// pad is drilled and plated, on every copper layer.  A pad without paste
// (nopaste) is a contact pad, never soldered.  A hole a screw goes
// through has a keep-out, a circle of diameter keep round it (0 for
// none), which keeps the courtyards of both sides off, and the vias.
// Joined, its pin's pads are joined inside the part (joined NAME...).
// Of a net tie (tie NAME NAME...), tie is the number of its tie record,
// from 1 (0 for none): the footprint's own copper joins the pads of one
// tie record's pins, of different nets.  Mask is how far the solder
// mask opens round the pad on each side (mask M, as KiCad's pad solder
// mask margin; else rule maskmargin); tent, it has none (mask none),
// the mask covering it.  Hot, its pin sheds the part's
// heat into the board (hot NAME...).  Lead is the widest section of
// the lead its hole takes, of the lead record naming its pin (across
// the corners of a square or rectangular lead; 0 for none), leadline
// that record's line.  Far, the pad is on the other side of the
// board than its part (bottom): its copper, mask opening and paste
// there.
struct fp_pad {
	char *name;
	int shape, hole, nopaste, joined, tie, hot, tent, far;
	double x, y, w, h, drill, keep, mask;
	double lead;
	int leadline;
};

// An unplated hole of a footprint (drill X Y DRILL [keep K]): its
// center, its drill and its keep-out (0 for none).
struct fp_npth {
	double x, y, drill, keep;
};

// A line of the silkscreen of a footprint: its width and points.
struct fp_line {
	double w, *xy;
	size_t n;
};

// A filled polygon of the silkscreen of a footprint (silk fill X Y...
// [hole X Y...]...): its rings, from the origin of the footprint as
// seen from the top, ring i the points at[i] to at[i + 1] - 1 of xy (x
// and y by turns), the first its outline, each after it a hole; and
// the line of its record in the footprint file.
struct fp_fill {
	double *xy;
	size_t *at;
	size_t nring;
	int line;
};

// What a rule area forbids: tracks, vias, the copper of pours.
enum { PCB_KEEP_TRACKS = 1, PCB_KEEP_VIAS = 2, PCB_KEEP_POURS = 4 };

// A rule area of a footprint (keepout ...): its outline from the origin
// of the footprint, what it forbids (PCB_KEEP_*), its side (0 every
// layer, 1 the part's, 2 the other) and the line of its record.
struct fp_keep {
	double *xy;
	size_t n;
	int forbid, side, line;
};

// A piece of a courtyard: a box, x0 y0 x1 y1, or, round, a circle,
// x y r; where it stands, a box of a part turned by an odd multiple of
// 45 degrees is diag (pcb_box_corners).
struct fp_court {
	int round;
	double v[4];
	int diag;
};

struct fp {
	char *name, *path;
	struct fp_pad *pad;
	size_t npad;
	struct fp_npth *npth;
	size_t nnpth;
	// The courtyard: the union of its pieces, and their box.  Of court
	// none (nocourt), no pieces, and the box of the pads and
	// silkscreen.
	struct fp_court *court_piece;
	size_t ncourt;
	double court[4];
	int nocourt;
	struct fp_line *silk;
	size_t nsilk;
	struct fp_fill *fill; // Its filled polygons of the silkscreen.
	size_t nfill;
	// The body for assembly (assembly at DX DY rot R); has_asm 0 for
	// none, the origin and zero.
	int has_asm;
	double asm_x, asm_y, asm_rot;
	int nobom, nocpl; // Left off the bill of materials, the placement.
	int maskbridge; // Its own pads' mask webs may be absent (maskbridge).
	int pin1none; // Its copper need not mark pin 1 (pin1 none).
	// The lead of a lead record naming no pin, as fp_pad's: of each
	// hole no lead record names; 0 for none.
	double lead;
	int leadline;
	int ntie; // Its tie records.
	struct fp_keep *keep;
	size_t nkeep;
	// Its status record (pcbfp(5)): 1 untested, 0 tested, -1 none.
	int untested;
};

// A part of the netlist: its name (fp.power.r), designator, type,
// value, the name of its footprint (NULL for none) and fields, by name
// and value in turn, and its mpns; and, once a part statement places it, its
// footprint, place and the statement's line, and the place of its designator (refmode:
// 0 by rule, 1 as a ref statement says, 2 left off; refside 0 the
// part's side, 1 the top, 2 the bottom).
struct pcb_part {
	char *name, *ref, *type, *value, *fpname;
	char *table; // Its netlist key table, its pin table, or NULL.
	char *untested; // Its netlist key untested, or NULL.
	char *swap; // Its netlist key swap, pins that may trade, or NULL.
	char *pins; // Its netlist key pins, NAME:NUM of its pins, or NULL.
	char **field;
	size_t nfield;
	struct mpn *mpn; // Its mpns, in order of preference.
	size_t nmpn;
	size_t seq; // Its place among the part records of the netlist.
	int dnp, nobom;
	int hotvias; // Its netlist key hotvias, the vias of a hot pad; -1 none.
	struct fp *fp;
	double x, y;
	int rot, bottom, placed, line;
	int solid, overedge;
	// Its spokewidth and spokes, 0 for the rules'.
	double spokewidth;
	int spokes;
	int refmode, refrot, refside, refline;
	double refx, refy, refsize;
};

// A pad of a part: the part and the index of its pad.
struct pcb_end {
	size_t part, pad;
};

struct pcb_pt {
	double x, y;
};

struct pcb_disk {
	double x, y, r;
};

// A net of the netlist: its name, class (NULL for none), the usual
// width of its tracks, the least a track of it may be but a neck
// (pcb(5), Widths), the least of a neck, its clearance and its pads.
struct pcb_net {
	char *name, *klass;
	double width, minwidth, neckmin, clearance;
	struct pcb_end *end;
	size_t nend;
};

// A class of nets: its width, of the netlist, and clearance, of the
// class statement at line (0 for none); 0 if not said.
struct pcb_class {
	char *name;
	double width, clearance;
	int line;
};

// A decap statement, decap CAP.PIN PIN L: the capacitor's pad on the
// supply and the pad it decouples (each the first of its pin), the
// most copper between, and the statement's line.
struct pcb_decap {
	struct pcb_end cap, pin;
	double len;
	int line;
};

// A track: its net, layer, width and points, and its statement's line.
struct pcb_track {
	int net, layer, line;
	double w, *xy;
	size_t n;
};

struct pcb_via {
	int net, line;
	double x, y, dia, drill;
};

// A pour, or a plane (plane NET LAYER [X Y...]): its net, layer,
// polygon (n corners, x and y by turns; of a whole plane the board's
// corners) and box; solid, its pads join it solid, not by thermal
// reliefs; plane, PCB_POUR for a pour, else PCB_PLANE, or PCB_WHOLE for
// a plane of the whole layer; gap, the least it keeps from copper of
// other nets (gap D, 0 none).
enum { PCB_POUR, PCB_PLANE, PCB_WHOLE };
struct pcb_pour {
	int net, layer, solid, line, plane;
	double *xy;
	size_t n;
	double box[4];
	double gap;
};

// An allowance (overlap PART PART): the courtyards of the two parts may
// overlap.
struct pcb_overlap {
	size_t a, c;
	int line;
};

// A keepout statement: what it forbids (PCB_KEEP_*), its layers (bit
// l layer l, 0 every one), and its outline of n corners xy, or, net at
// or above 0, the pads, tracks and vias of that net grown by margin;
// the line of the statement.
struct pcb_keep {
	double *xy;
	size_t n;
	int forbid;
	unsigned long layers;
	int net;
	double margin;
	int line;
};

// A silk statement's line, and a text statement: its text as drawn, and
// as the statement has it (its $KEYs).
struct pcb_silkline {
	double w, *xy;
	size_t n;
	int bottom, line;
};

struct pcb_label {
	char *text, *said;
	double x, y, size;
	int rot, bottom, line;
};

// A fab statement: its key, its line and where its text begins in the
// joined text of its key.
struct pcb_fabst {
	int key, line;
	size_t at;
};

struct pcb {
	const char *file;
	char **lib; // The footprint directories, the source's own first.
	size_t nlib;
	struct fp **fps; // The footprints read.
	size_t nfp;
	double board[4]; // The outline, a rectangle.
	double cut[PCB_CUTS][4], cutr[PCB_CUTS];
	size_t ncut;
	size_t nlayer; // Copper layers: top, in1, ..., bottom.
	// The rules (pcb(5)).
	double clearance, track, trackmin, via_dia, via_drill, edge;
	double padgap; // A pad to copper of another net, at least.
	double maskmargin; // How far the mask opens round a pad of none.
	double masktrack; // A mask opening to copper of another net.
	double viagap, maskweb, drillgap, holegap;
	double ring, viaring, drillmin, unplated;
	double viadrillgap, viaholegap, unplatedring;
	double ringnote, holenote, viaringnote; // The notes' rules.
	double holetol, holepos, aspect; // The fab's hole tolerances.
	double zonegap, fillwidth, thermalgap, spokewidth;
	double pourgap; // A pour or plane to copper of other nets, at least.
	int spokes;
	double refsize, silkwidth, silktext, silkgap;
	double neck, decap, probe;
	double fidedge, conngap, hotpitch;
	double tentdrill; // The widest drill of a via the mask may tent.
	double gndprobe; // The farthest a point is from a ground test point.
	int fiducials; // The fewest fiducials the board may have.
	struct pcb_decap *decaps; // The decap statements.
	size_t ndecap;
	struct pcb_class *klass;
	size_t nclass;
	struct pcb_part *part; // The parts of the board, as the netlist.
	size_t npart;
	struct pcb_part *off; // The parts of the netlist's board no.
	size_t noff;
	struct pcb_net *net;
	size_t nnet;
	struct pcb_track *track_;
	size_t ntrack;
	struct pcb_via *via;
	size_t nvia;
	struct pcb_pour *pour; // The pours and planes, in their order.
	size_t npour;
	struct pcb_overlap *overlap;
	size_t noverlap;
	struct pcb_keep *keep; // The keepout statements.
	size_t nkeep;
	struct pcb_silkline *silk;
	size_t nsilk;
	struct pcb_label *label;
	size_t nlabel;
	int netline; // The line of the netlist statement, 0 for none.
	char *rev; // The netlist's rev record, the board's revision, or NULL.
	// The netlist's title records: of record i the key title[2 * i] and
	// the text title[2 * i + 1].
	char **title;
	size_t ntitle;
	// Its layout records: of record i the group layout[2 * i] and the
	// text layout[2 * i + 1].
	char **layout;
	size_t nlayout;
	// The text of the fab statements of each key, joined; NULL for none.
	char *fab[FAB_KEYS];
	// The fab statements in their order: of each its key, its line and
	// where its text begins in fab[key].
	struct pcb_fabst *fabst;
	size_t nfabst;
	// The net of each pad (pcb_net_of): of part q's pad k netat[netbase[q]
	// + k], -1 for none.
	int *netat;
	size_t *netbase;
	int failed; // Set by pcb_fault.
	// Set before pcb_read: each fault begins with its kind, source or
	// unplaced (a part no part statement places).
	int kinds;
	// Set before pcb_read: with unplaced, a part no part statement
	// places is no fault; it is left unplaced, its footprint (that the
	// netlist names) read and its pads given their nets.
	int unplaced;
};

void *pcb_alloc(size_t n);
// Grows the array p of n items of size by one, the new one zeroed.
void *pcb_grow(void *p, size_t n, size_t size);
char *pcb_strdup(const char *s);
void pcb_warn(const char *fmt, ...);
#define pcb_die(...) (pcb_warn(__VA_ARGS__), exit(EXIT_FAILURE))

// Adds the footprints of the library at path (path/footprints) to the
// directories searched after the source's own footprints/.
void pcb_add_lib(struct pcb *b, const char *path);
// Reads the source of the file, its netlist and footprints, into b,
// which pcb_add_lib may have given libraries; each fault is told and
// the reading goes on.
void pcb_read(struct pcb *b, const char *file);
void pcb_free(struct pcb *b);
// The name of copper layer l: top, in1, in2, ..., bottom.
const char *pcb_layer_name(const struct pcb *b, int l);

// What of part q is untested, as symbol:NAME,table:NAME,
// footprint:NAME (those of them untested), into buf of n bytes; empty if
// nothing.
void pcb_untested(const struct pcb_part *q, char *buf, size_t n);

const char *pcb_ref(const struct pcb_part *q);
// Whether part q is a through-hole connector: of a designator that
// begins with J, with a plated hole.
int pcb_th_connector(const struct pcb_part *q);
// Whether part q is mounted on its surface: soldered pads, no plated
// hole.
int pcb_smt(const struct pcb_part *q);
// Whether parts q and o of one side must keep their courtyards rule
// conngap apart: the one a through-hole connector, the other mounted
// on its surface (pcb(5)), no overlap statement naming them.
int pcb_conngap_pair(const struct pcb *b, size_t q, size_t o);
// Whether the part q of the board is assembled by the supplier, placed
// (pcbcpl(1)): on the board, fitted, on the bill of materials (neither
// it nor its footprint bom no), of a footprint not cpl no, and of no
// mpns or a chosen one of a supplier.
int pcb_assembled(const struct pcb_part *q);
// Whether part name is in group g (pnr(1) -g): g itself or g and a dot
// before more.
int pcb_in_group(const char *name, const char *g);
// The net of pad k of part q, -1 for none.
int pcb_net_of(const struct pcb *b, size_t q, size_t k);
// The point (x, y) of the footprint of q on the board.
struct pcb_pt pcb_part_pt(const struct pcb_part *q, double x, double y);
// A box c, x0 y0 x1 y1, diag: turned 45 degrees counterclockwise about
// its middle, its side x1 - x0 along (1, 1) and y1 - y0 along (-1, 1).
// Its corners, counterclockwise, x and y by turns, into k; the box round
// them into out; the point (x, y) turned back with it, where the box
// unturned holds it as the turned box holds (x, y); and returned, a
// point so turned back taken where it stands again.
void pcb_box_corners(const double c[4], int diag, double k[8]);
void pcb_box_bounds(const double c[4], int diag, double out[4]);
struct pcb_pt pcb_unturn(const double c[4], double x, double y);
struct pcb_pt pcb_returned(const double c[4], double x, double y);

// A pad where it stands: its center, size along x and y, drill (of a
// hole), layer (-1 every layer, of a hole) and shape; diag, the box of
// its center and size turned 45 degrees (pcb_box_corners), w along
// (1, 1) and h along (-1, 1).
struct pcb_spot {
	double x, y, w, h, drill;
	int layer, shape, diag;
};
void pcb_spot(const struct pcb *b, const struct pcb_part *q, size_t k,
	      struct pcb_spot *s);
// The box round pad s, x0 y0 x1 y1 (of a diag pad round its corners),
// into t.
void pcb_spot_box(const struct pcb_spot *s, double t[4]);
// The radius of the corners of pad s: of an rrect, a quarter of its
// shorter side, at most 0.25 mm; else 0.
double pcb_spot_corner(const struct pcb_spot *s);
// Of a round or oval pad, the centers of its ends into xy and their
// radius into r; returns 0 for another shape.
int pcb_spot_oval(const struct pcb_spot *s, double xy[4], double *r);
// The keep-out of hole k of q, if any; the place of its unplated hole
// k, and its keep-out, if any.
int pcb_keepout(const struct pcb *b, const struct pcb_part *q, size_t k,
		struct pcb_disk *d);
void pcb_npth_at(const struct pcb_part *q, size_t k, struct pcb_disk *d);
int pcb_npth_keepout(const struct pcb_part *q, size_t k, struct pcb_disk *d);
int pcb_soldered(const struct pcb_part *q, size_t k);
// What the board's fab Vias says of the vias (pcb(5)): that they are
// filled, plugged or capped (pcb_vias_closed) or tented
// (pcb_vias_tented), 2; that they are not, 1; nothing, 0.
int pcb_vias_closed(const struct pcb *b);
int pcb_vias_tented(const struct pcb *b);
// Whether pad k of q is a via of its footprint: a hole whose middle
// lies in a surface pad of its pin and has no keep-out (an exposed
// pad's thermal via; a hole with a keep-out takes a screw),
// held to the rules of vias.
int pcb_pad_via(const struct pcb_part *q, size_t k);
// The rule the hole of pad k of q keeps from copper of other nets:
// rule viaholegap of a via of its footprint, else rule holegap.
double pcb_pad_hole_rule(const struct pcb *b, const struct pcb_part *q,
			 size_t k);
// Whether pad k of part q heats a small part of two pins from a plane
// (pcb(5)): q has two pads, no net tie, no hole, each no larger than
// PCB_SMALL_PAD mm2; pad k on a net with a plane, the other on a net
// with none.
#define PCB_SMALL_PAD 1.0
int pcb_heat_pad(const struct pcb *b, size_t q, size_t k);
// The mask opening of pad at on the side of bottom into box (of a diag
// pad, the box round it); 0 if it has none there (or none at all,
// tented).
int pcb_opening(const struct pcb *b, struct pcb_end at, int bottom,
		double box[4]);

// The courtyard of q: its box (round its pieces, diag or not), its
// pieces where they stand, and whether
// two parts' courtyards overlap by more than eps.
void pcb_court(const struct pcb_part *q, double c[4]);
size_t pcb_ncourt(const struct pcb_part *q);
struct fp_court pcb_court_piece(const struct pcb_part *q, size_t i);
int pcb_courts_meet(const struct pcb_part *q, const struct pcb_part *o,
		    double eps);
double pcb_court_dist(const struct pcb_part *q, double x, double y);
// Whether pad k of part q, on the far side (fp_pad), meets the
// courtyard of part o, of that side, by more than eps.
int pcb_far_meets(const struct pcb *b, const struct pcb_part *q, size_t k,
		  const struct pcb_part *o, double eps);
// The distance of a box (box 1, s x0 y0 x1 y1; box 2, s that box diag,
// pcb_box_corners) or a segment (box 0, s x0 y0 x1 y1) grown by r to
// the edge, the outline and the cutouts,
// negative past it; its point nearest the edge into at, if not NULL.
double pcb_edge_dist(const struct pcb *b, int box, const double s[4], double r,
		     double at[2]);
// Whether pcb_edge_dist of the same is less than lim.
int pcb_edge_near(const struct pcb *b, int box, const double s[4], double r,
		  double lim);

// A rule area where it stands: of the keepout record line of the
// footprint fp of part part, or, fp NULL, of the keepout statement of
// the board at line line; what it forbids, on layer (-1 every one).
struct pcb_rulearea {
	double *xy, box[4];
	size_t n;
	int forbid, layer, line;
	size_t part;
	const struct fp *fp;
};
struct pcb_rulearea *pcb_ruleareas(const struct pcb *b, size_t *n);
void pcb_free_ruleareas(struct pcb_rulearea *a, size_t n);

// A drill: its center, diameter, and a via's index (-1 none) or a
// part's pad or unplated hole (npth).
struct pcb_drill {
	double x, y, d;
	long via;
	size_t q, k;
	int npth;
};
struct pcb_drill *pcb_drills(const struct pcb *b, size_t *n);

// The copper of each pour as filled (pcb_pours): cut, its pieces, each
// an outline and its holes; kept[p] whether piece p is copper.  A pour
// is its polygon, rule edge in from the outline and the cutouts, less
// its gap (pcb_pour_gap) round the pads, holes, tracks and vias of
// other nets on its layer (rules holegap and viaholegap round the drills), less the
// thermal relief of each pad of its net it joins by spokes
// (pcb_spoked), less their gap (pcb_zone_gap)
// round each pour before it of another net there, less the rule areas
// forbidding pours, then opened by rule fillwidth; a piece no pad, via
// or track of its net joins (pcb_pad_pieces, pcb_round_pieces) is
// dropped.  A plane is its polygon (whole, the board), rule edge in
// from the outline and the cutouts, less the same clearances and
// reliefs and the rule areas, then opened by rule fillwidth; a piece of
// it that none joins is dropped, as of a pour, and no zone gap cut from
// it; a pour is cut
// round a plane before it too.
// mask[q][k], where mask and mask[q] are not NULL, the spokes pad k of
// part q has, bit i spoke i (pcb(5), part spokes); else all.  off, of a
// whole plane, what the opening took off it and the pieces dropped.
struct pcb_area {
	struct pg_set cut;
	char *kept;
	unsigned char **mask;
	struct pg_set off;
};
#define PCB_SPOKES 4
struct pcb_area *pcb_pours(const struct pcb *b);
// The pours as pcb_pours fills them, of board b, from old, those it
// filled of the board as it was before tracks and vias changed only in
// the nbox boxes box (x0 y0 x1 y1, each the copper of one taken or
// added): a pour that no change comes near, nor a pour filled anew
// that it may be cut round, is taken from old as it was; the rest of
// old is freed.
struct pcb_area *pcb_pours_again(const struct pcb *b, struct pcb_area *old,
				 const double (*box)[4], size_t nbox);
void pcb_free_pours(const struct pcb *b, struct pcb_area *a);
// Whether pour r joins pad k of part q by spokes: of its net, on its
// layer or a hole, neither the part nor the pour solid.
int pcb_spoked(const struct pcb *b, const struct pcb_pour *r, size_t q,
	       size_t k);
// The width of the spokes of pad k of q in a pour: of its part's
// spokewidth or the rule's, no wider than the pad; 0 for none where
// narrower than rule fillwidth.
double pcb_spoke_width(const struct pcb *b, size_t q, size_t k);
// The fewest spokes that may join pad k of q: of its part's spokes or
// the rule's.
int pcb_spokes_needed(const struct pcb *b, size_t q);
// Whether pad k of q has spoke i in the copper a of a pour.
int pcb_has_spoke(const struct pcb_area *a, size_t q, size_t k, int i);
// How many spokes of pad k of q join a kept piece of the copper a of a
// pour.
int pcb_spokes_joined(const struct pcb *b, const struct pcb_area *a, size_t q,
		      size_t k);
// The thermal relief of pad k of q in a pour, of copper a: its gap
// round the pad less its spokes, a clean set freed by the caller.
struct pg_set pcb_relief(const struct pcb *b, const struct pcb_area *a,
			 size_t q, size_t k);
// The clearance between copper of pour r and of net n (-1 none): the
// larger of their nets', rule pourgap and r's gap.
double pcb_pour_gap(const struct pcb *b, const struct pcb_pour *r, int n);
// The gap between the copper of pours or planes r and o of two nets:
// the largest of rule zonegap, rule pourgap and their gaps.
double pcb_zone_gap(const struct pcb *b, const struct pcb_pour *r,
		    const struct pcb_pour *o);
// Marks in on[] each piece of cut that pad e's copper on layer meets.
void pcb_pad_pieces(const struct pcb *b, const struct pg_set *cut, int layer,
		    struct pcb_end e, char *on);
// Marks in on[] each piece of cut, of those kept[] marks (all where it
// is NULL), that the copper of the segment s (x0 y0 x1 y1, a point for
// a via) grown by r overlaps soundly: their overlap holds a disk half
// as wide as the narrower of the copper, 2 r, and rule fillwidth.
void pcb_round_pieces(const struct pcb *b, const struct pg_set *cut,
		      const double s[4], double r, const char *kept, char *on);

// Filled polygon i of the silkscreen of placed part q as it stands on
// the board, turned and mirrored as its pads are (pcb_spot): its
// outline less its holes, a clean set (pgon.h), freed by the caller.
struct pg_set pcb_fill_set(const struct pcb_part *q, size_t i);
// The points of the outline of the piece of the clean set s whose
// outline is ring r, its holes joined into it (as KiCad fractures a
// polygon for a Gerber region): from the leftmost corner of each hole,
// in turn from the left, along x to the left to the first edge, round
// the hole and back; closed, x and y by turns in mm, their number into
// *n; freed by the caller.
double *pcb_fill_outline(const struct pg_set *s, size_t r, size_t *n);

// The silkscreen: strokes, each of a part (part < npart: its footprint's
// silk, or with ref 1 its designator) or of a statement (part npart: a
// silk statement's line, or with ref 2 a text statement's text), on a
// side, with the line of its statement; and the designators as texts.
struct pcb_stroke {
	double w, x0, y0, x1, y1;
	size_t part;
	int ref, bottom, line;
};
// A text: from the left end of its baseline; a designator too by where a
// ref statement would place it, its middle and turn, and the line of the
// one that does, 0 for none (-1 of a text that is no designator).
struct pcb_text {
	size_t part;
	int bottom, mirror;
	const char *text;
	double size, x, y, angle;
	double mx, my;
	int rot, line;
};
struct pcb_strokes {
	struct pcb_stroke *s;
	size_t n;
	struct pcb_text *t;
	size_t nt;
};
struct pcb_strokes pcb_silk(const struct pcb *b);
// The strokes and designator text of placed part q, added to *ss.
void pcb_part_silk(const struct pcb *b, size_t q, struct pcb_strokes *ss);
void pcb_free_silk(struct pcb_strokes *ss);
// The box of the strokes of the designator of part q; 0 if none.
int pcb_ref_box(const struct pcb_strokes *ss, size_t q, double box[4]);

#endif
