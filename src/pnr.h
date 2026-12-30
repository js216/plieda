// SPDX-License-Identifier: GPL-3.0-only
// pnr.h -- Place the unplaced parts of a board and join its open nets
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The run of pnr(1): the board in memory, the hints of pnrhint(5), and
// the copper pnr lays.

#ifndef PNR_H
#define PNR_H

#include "pcbcopper.h"
#include "pcbsrc.h"
#include <stdint.h>

#define PNR_VIA_OUT 2.0 // How far past its stub a via hint's via may stand, mm.
#define PNR_MOST_PLACED 8 // The most parts one run places.
#define PNR_JOIN_STEPS 4000000L // Search steps of one join, at most.

// The statements of the hints (pnrhint(5)).
enum { H_NEAR, H_SKIP, H_FIRST, H_CHAIN, H_LAYER, H_WIDTH, H_VIA, H_KEEPOUT };

// A pin a hint names, as found: its part, the pad (the first of the
// pin's name), and its net (-1 for none).
struct pnr_pin {
	size_t part, pad;
	int net;
};

// A hint: its kind and line, its words; and as resolved: its pins, the
// part (near), a layer (-1 for all), numbers (near's gap, rot, way and
// side; a width; a box); of a via hint, whether a search out of its pad
// found no room for the via, and whether pnr told of it.
struct pnr_hint {
	int kind, line;
	char **w;
	int n;
	struct pnr_pin *pin;
	size_t npin;
	size_t part, thing;
	int thing_pin, way, rot, bottom, layer;
	double gap, width, box[4];
	int noroom, told;
};

// A connection to make: of net, from piece a (its pad from) to piece c;
// its order (first, decap, then by length), its width and layer (-1 any)
// if a hint says, the hint line that set them, and whether the pad needs
// a via of its own out of it.
struct pnr_conn {
	int net;
	size_t a, c, from;
	double len, width, most; // most: of a decap join, its longest.
	int rank, layer, hintline, decap;
	size_t to; // The target pad of a decap or a hint, else SIZE_MAX.
};

// Things in buckets of the grid of items (struct pnr), by their boxes:
// of each bucket the things in it; a stamp of each thing for a query,
// the last stamp, and the things a query found, in their order.
struct pnr_bins {
	size_t **bk, *n, *cap;
	uint32_t *stamp, mark;
	size_t nstamp;
	size_t *got, room;
};

struct pnr {
	struct pcb b;
	const char *src, *out, *hints, *self;
	char **lib;
	size_t nlib;
	char *text; // The source's bytes.
	size_t len;
	int lines; // Its lines, for the lines of the statements pnr adds.
	struct pnr_hint *h;
	size_t nh;
	size_t *placed; // The parts pnr placed, in turn.
	size_t nplaced;
	size_t *refs; // The parts pnr gives a ref line, in turn.
	size_t nrefs;
	size_t ntrack0, nvia0; // The board's own tracks and vias.
	// Of each track and via pnr laid, past the board's own, the way it
	// is of, for a rip to take a way whole; and the ways laid.
	size_t *tway, *vway;
	size_t nway;
	// Of each way, the pads it starts and ends in (part SIZE_MAX for
	// none) and the hint line that shaped it (0 for none), for a fault
	// of its copper to name them; the hint line of the connection being
	// made; and of each track pnr laid, its line in the result.
	struct pcb_end (*wpad)[2];
	int *whint;
	int hintnow;
	// Of each way, whether it is of a decoupling capacitor's join (a
	// connection of decap), and that of the connection being made.
	uint8_t *wdecap;
	int decapnow;
	int *tline;
	// The groups of -g; with any, whether each part is in one, and
	// whether each net has a pin of such a part (else NULL: all).
	char **group;
	size_t ngroup;
	uint8_t *partin, *netin;
	// With -g, of each end of each net of a part outside the groups,
	// placed, which piece of copper it was in before the run
	// (SIZE_MAX for the rest): pieces apart then are not the run's to
	// join.
	size_t **was;
	// With -g, of each net, whether a connection of the run is left
	// unmade in the result (pnr_conns; NULL till that is known).
	uint8_t *left;
	// With -g, the faults of the check before that no check of the
	// groups tells, of kinds pnr cannot mend: they neither stop nor
	// fail the run.
	const char **stand;
	size_t nstand;
	// With -g, the silk faults of the check before: a designator out
	// of the groups that only those name is not moved off them.
	const char **silk0;
	size_t nsilk0;
	// With -g, of each part, whether its designator may move off a
	// silk fault while they are mended: in the groups, or named by a
	// silk fault the board did not have before (NULL: all may).  Any
	// may give way to one that moves.
	uint8_t *refmay;
	// With -g, the parts as the board has them before the run.
	struct pcb_part *part0;
	// Of each part, whether its designator found no spot when the
	// silk faults of the check after were last mended (NULL: none).
	uint8_t *refnone;
	// Of each designator moved, in turn, the box of where it was and
	// where it went; of each part, 1 + how many had moved when its
	// designator last found no spot with none other pending near it
	// (0: never).
	double (*refmoved)[4];
	size_t nrefmoved;
	size_t *refalone;
	long budget; // Search steps left.
	long steps; // Search steps taken.
	long jleft; // Search steps left of the join being tried.
	// Of the last connection not made, the bound its way passed, mm, or
	// 0 if none.
	double within;
	// Whether the last connection not made ran out of search steps.
	int capped;
	// Whether tracks may cross the planes of other nets.
	int planes;
	// The joins tried and failed (try_join), each by a hash of all it
	// reads, and the bound it told failing (within), 0 for none; of one
	// that ran out of search steps (capped), by a hash of the
	// connection alone.
	struct pnr_tried {
		uint64_t key;
		double within;
		int capped;
	} *tried;
	size_t ntried;
	// The joins that failed under the steps (try_join), each by a hash
	// of the connection and its target (key): how often, the hash of its net's
	// copper near its ends when it last failed (ends), and the bound it
	// told failing then.
	struct pnr_fail {
		uint64_t key, ends;
		int n;
		double within;
	} *fails;
	size_t nfails;
	int failed;
	// The copper as joined at the start of a pass, and what pnr laid
	// since: items, the piece of each (a node of cu), and a union-find
	// over the nodes as pnr joins them.
	struct pcb_copper cu;
	// The joins that made cu (pcb_connect_pours), and the copper and
	// parts it was made of (pnr_begin), as bytes.
	struct pcb_joinlog log;
	unsigned char *made;
	size_t nmade;
	// Of each track and via cu's pours were filled with, its bytes and
	// box, sorted by the bytes; and the parts' places then, as bytes:
	// for the next to fill only the pours near what changed.
	struct pnr_key {
		unsigned char *k;
		size_t n;
		double box[4];
	} *fill;
	size_t nfill;
	unsigned char *fparts;
	size_t nfparts;
	struct pcb_item *it;
	size_t nit;
	size_t *piece;
	size_t *up;
	size_t nnode;
	// A grid of buckets over the board, BUCKET mm, of the items in each.
	double gx, gy;
	size_t gw, gh;
	size_t **bk;
	size_t *nbk, *capbk;
	struct pcb_drill *dr; // The drills of the board, then pnr's vias.
	size_t ndr;
	struct pcb_rulearea *ra;
	size_t nra;
	// The spokes of the thermals: segment, half width, layer, net.
	struct pnr_spoke {
		double xy[4], r;
		int layer, net;
	} *sp;
	size_t nsp;
	// The spokes in each bucket of the grid, a stamp of each spoke for a
	// query, and the last stamp.
	size_t **sbk, *nsbk;
	uint32_t *sstamp, smark;
	size_t *sgot, nsgot; // The spokes a query found, and room.
	// The unplated holes (keep 0) and the keep-outs of screw holes, of
	// an unplated hole (keep 1) or a pad's (keep 2, of the pad's net).
	struct pnr_disk {
		double x, y, r;
		int keep, net;
	} *dk;
	size_t ndk;
	// The disks, drills and the board's pours in buckets, by their
	// boxes.
	struct pnr_bins dkbin, drbin, pobin;
	// While a part is placed, the box of each other placed part's
	// courtyard and keep-outs (pnr_reach), else NULL.
	double (*reach)[4];
	// The parts of reach in each cell of a grid over the board: those
	// of cell k from rlist[rstart[k]] to before rlist[rstart[k + 1]];
	// a stamp of each part for a query, the last stamp, and the parts
	// a query found.
	size_t rw, rh, *rstart, *rlist, *rgot;
	uint32_t *rstamp, rmark;
};

// pnr.c
// The hint line of hint i of the keepouts, and whether it holds a
// track of net n on layer l at the point (x, y), grown by r.
int pnr_hint_keeps(const struct pnr *p, size_t i, int n, int l, double x,
		   double y, double r);

// pnrroute.c
// Starts the pass: the copper joined, the items, buckets and drills.
void pnr_begin(struct pnr *p);
void pnr_end(struct pnr *p);
// The connections to make now, their number into *n.
struct pnr_conn *pnr_conns(struct pnr *p, size_t *n);
// Lays connection c; whether it did.  With nohints, keepout and layer
// hints are not heeded.
int pnr_route(struct pnr *p, const struct pnr_conn *c, int nohints);
// Of a new track or via: the root of the piece of node i.
size_t pnr_find(const struct pnr *p, size_t i);
// The root of the piece of the plane of net n under (x, y), SIZE_MAX if
// none.
size_t pnr_plane_at(const struct pnr *p, int n, double x, double y);
// Whether pad item i has a via of its own: a via of its net on it, or
// joined to it by a track, as near as a via hint's.
int pnr_via_own(const struct pnr *p, size_t i);
// The via hint of pad item i, SIZE_MAX if none.
size_t pnr_via_hint(const struct pnr *p, size_t i);
// Mends each shape of the tracks pnr laid that pcbcheck would note, as
// pcbcheck finds it may be mended, where that keeps the rules: a jog
// taken the way round it (pcb_jog_noted), a right angle cut at 45
// degrees (pcb_cut_noted).
void pnr_mend_noted(struct pnr *p);
// Whether the courtyard, pads and holes of part q, placed, clear what
// stands (place).
int pnr_part_fits(struct pnr *p, size_t q);
// Sets reach for the placing of part q, the others standing still.
void pnr_reach(struct pnr *p, size_t q);

#endif
