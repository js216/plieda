// SPDX-License-Identifier: GPL-3.0-only
// pcbcheck.c -- Check a board: its copper against its netlist and rules
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: pcbcheck [-g GROUP]... [-k] [-l] [-L LIB]... board.pcb
//
// Reads the source (pcb(5)), its netlist and footprints, and checks the
// whole board from what it draws, as pcbgerber draws it.  Pads, track
// segments and vias join where they overlap on a layer (a via or a
// plated hole on every layer), only where their overlap holds a disk
// half as wide as the narrower of the two (pcb_sound); a pour or
// plane, as filled, joins what its pieces touch.
// Each fault is a line FILE:LINE: WORDS at X Y on stdout, the line of
// the statement that made the thing at fault (a part's pads, its
// silkscreen and courtyard, a track, a via, a pour, a ref, text or silk
// statement), once.  The faults:
//   copper of two nets touching (a short, or a track or via on the
//   wrong net; a net tie's pin on no net or on another tied pin's), or
//   nearer than their clearance (the larger of the two
//   nets' class clearance and rule clearance; rule padgap at least
//   where one is a pad), or than rule holegap
//   from the wall of a part's plated hole of the other net (a via's,
//   rule viaholegap); copper of any net within rule viaholegap of an
//   unplated hole, but a land of its part's on it, whose ring under
//   rule unplatedring is a fault; copper within rule edge of
//   the outline or a cutout, or past it (pads of a part overedge too);
//   the copper of two pours or planes of two nets on a layer touching
//   or nearer than their gap (zones);
//   pads of one part are checked against each other as any copper;
//   a net in pieces: pads of a net no copper joins to the rest of it
//   (pads of one pin are one only where the footprint's joined record
//   says so), told with a graze that would join it; a track, via or
//   piece of a pour or plane joining none of its net's pads; a track
//   end touching no other copper;
//   a track narrower than its net's width but no neck (neck), or
//   narrower than rule trackmin or its net's min;
//   a track's shape: a run askew, a pad left a way it may not
//   (shapes); a decoupling capacitor too far by
//   copper from its pin (decaps); a test point without probe room
//   (probes); a rail as a long track or without a pour (rails); a small
//   part of two pins heated unevenly (heat);
//   a via or plated hole drilled under rule drill, its ring under rule
//   viaring or ring, a part's plated hole that may break out of its
//   ring after rules holepos and holetol, an unplated hole under rule
//   unplated, two vias of
//   a net at one point, two drills' walls nearer than rule drillgap
//   (two vias', rule viadrillgap); a via within rule viagap of a
//   soldered pad of its net; mask openings, or an opening and a via,
//   nearer than rule maskweb; an opening nearer a track, pour or
//   plane of another net on its side than rule masktrack;
//   a pad on a pour (pcb_on_pour) it joins by thermal spokes joined
//   by fewer than its part's spokes or rule spokes (a starved
//   thermal);
//   two courtyards of one side overlapping; a courtyard, a via, or a
//   track of an outer layer of another net, in the keep-out of a screw
//   hole; a courtyard past the edge (but of a part overedge); a track
//   or via in a footprint's keepout area or a keepout statement's that
//   forbids it, but a track's way in to its own pad (way_in); a
//   fiducial's pad nearer the edge
//   than rule fidedge, fewer fiducials than rule fiducials
//   (fiducials); a courtyard of a part on the surface nearer that of a
//   through-hole connector than rule conngap
//   (connectors); a hot pad with too few vias under it, or of hotvias
//   0 joined solid to no pour of its net, a part of hotvias of no hot
//   pad (hot_pads); a
//   polarized part whose footprint's silkscreen marks no way round
//   (polarity);
//   silkscreen narrower than rule silkwidth, text lower than rule
//   silktext, ink within rule silkgap of a mask opening or an unplated
//   hole, a designator or a text overlapping other ink, ink off the
//   board (past the outline or over a cutout; of a part overedge, its
//   silk but its designator cut at the outline, so not told); a silk
//   fill (pcbfp(5)) off the board (of a part overedge, not told),
//   within rule silkgap
//   of a mask opening or an unplated hole, under a designator or a
//   text, or narrower than rule silkwidth;
//   a key of the fabrication notes the board needs and no fab
//   statement gives (fab_notes); a hole narrower than its lead
//   (leads); the board too thick for its smallest plated drill
//   (aspect); an open via in a reflowed pad (open_vias); a tented
//   via's drill wider than rule tentdrill (tented_vias).
// Notes, not faults, tell a ring under rule ringnote or viaringnote, a
// part's plated hole nearer a track of another net than rule holenote,
// what a track's shape could do better (a turn in a pad's mask
// opening, too), a
// decoupling capacitor far from its pin or behind a series part, a
// small part of two pins joined unevenly (even_joins), and a point of
// the board far from a test point on a ground (ground_probes).
// A warning, not a fault, tells a designator or a text statement with
// a character the stroke font draws as ? (glyphs), a mark of pin 1 or
// of the way round in the silkscreen of a part overedge off the board
// (overedge_marks), a dimension of a fab statement with no unit
// (fab_units), a graze between copper its net joins otherwise
// (grazes), and a footprint
// with a hole of no lead, of a pin 1 its copper does not mark, or of a
// pin 1 its pads' shape tells and no silkscreen dot marks (leads).
// With -k each line of a fault begins with a word for its kind, of a
// note with note, of a warning with warning (and faults of the source
// on stderr with source, or unplaced for a part not placed).  With -l
// it prints each net's track length and vias.  With -g it tells only
// the findings that involve the groups' parts (pnr(1) -g), their pads
// and the tracks, vias and pours of nets with a pin of one, besides
// those of the board as a whole (shown).  The exit status is 1 on a
// fault of the board or of the source, of those told.

#include "pcbcopper.h"
#include "pcbplot.h"
#include "pcbsrc.h"
#include "stroke.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SLACK 1e-6 // What a rule lets go of rounding, in mm.
// What rule zonegap lets go between pours as filled: their rounding, a
// corner of a pour's cut to the unit grid and pg_straighten's unit.
#define ZONE_SLACK (2 * PG_UNIT)
#define INK 0.005 // Inked strokes this far into each other overlap.
#define NECK_STEP 0.005 // The step along a neck that measures it.
#define PIN1_DOT_NEAR 3.0 // A pin 1 dot this near a pad of pin 1, mm.
#define NO_SILK ((size_t)-1) // No element of a footprint's silkscreen.
enum { MSG_LEN = 2048, NAME_LEN = 600, UNTESTED_LEN = 1024 };

// The check under way: the board, its copper (pcbcopper.h), and the
// faults and warnings told.
struct check {
	struct pcb b;
	struct pcb_copper cu;
	char **told;
	size_t ntold;
	int faults;
	int warned; // A warning was told.
	int strict; // With -w, a warning counts as a fault in the exit status.
	int kinds; // Each line of a fault, note or warning begins with its kind.
	// With -g, what each line of the source is (enum below); else NULL.
	char *scope;
	size_t nscope;
	char *partin; // With -g, the parts in the groups.
	char *netin; // With -g, the nets with a pin of a part in the groups.
	int with; // The line of another item the finding is about, or 0.
	int net; // The net the finding is of, or -1.
	// Of each item of the copper, on each side, whether it is a pad
	// with a mask opening there (has), and the opening as an item
	// (pcb_opening_item); found once (openings).
	char *has[2];
	struct pcb_item *open[2];
};

// What a line of the source is to the groups of -g: of the board as a
// whole, an item in them, or an item outside them.
enum { SCOPE_BOARD, SCOPE_IN, SCOPE_OUT };

// Whether a finding about the item of line (and ck->with, ck->net) is
// told: always without -g.
static int shown(const struct check *ck, int line)
{
	if (!ck->scope) {
		return 1;
	}
	if (ck->net >= 0) {
		return ck->netin[ck->net];
	}
	if (ck->with > 0 && (size_t)ck->with < ck->nscope &&
	    ck->scope[ck->with] == SCOPE_IN) {
		return 1;
	}
	return line <= 0 || (size_t)line >= ck->nscope ||
	       ck->scope[line] != SCOPE_OUT;
}

// Prints a fault, or with warn a warning, of line at (x, y): of words
// said of that line before, only the first place.
static void vtell(struct check *ck, const char *kind, int warn, int line,
		  double x, double y, const char *fmt, va_list ap)
{
	char msg[MSG_LEN];
	char all[MSG_LEN + NAME_LEN];

	if (!shown(ck, line)) {
		return;
	}
	(void)vsnprintf(msg, sizeof msg, fmt, ap);
	(void)snprintf(all, sizeof all, "%s:%d: %s%s", ck->b.file, line,
		       warn ? "warning: " : "", msg);
	if (warn) {
		ck->warned = 1;
		kind = "warning";
	} else {
		ck->faults = 1;
	}
	for (size_t i = 0; i < ck->ntold; i++) {
		if (!strcmp(ck->told[i], all)) {
			return;
		}
	}
	ck->told = (char **)pcb_grow((void *)ck->told, ck->ntold,
				     sizeof *ck->told);
	ck->told[ck->ntold++] = pcb_strdup(all);
	printf("%s%s%s at %.3f %.3f\n", ck->kinds ? kind : "",
	       ck->kinds ? " " : "", all, x, y);
}

// Prints a fault of line at (x, y), as vtell.
static void fault(struct check *ck, const char *kind, int line, double x,
		  double y, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vtell(ck, kind, 0, line, x, y, fmt, ap);
	va_end(ap);
}

// Prints a warning of line at (x, y), as vtell.
static void warn_at(struct check *ck, int line, double x, double y,
		    const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vtell(ck, "warning", 1, line, x, y, fmt, ap);
	va_end(ap);
}

static const char *net_name(const struct check *ck, int n)
{
	return n >= 0 ? ck->b.net[n].name : "no net";
}

// What item i is, for a message, into buf: pad PART.PIN (REF), a track
// of NET, a via of NET.
static const char *item_name(const struct check *ck, size_t i, char *buf)
{
	const struct pcb_item *t = &ck->cu.it[i];

	if (t->kind == PCB_PAD) {
		const struct pcb_part *p = &ck->b.part[t->part];

		(void)snprintf(buf, NAME_LEN, "pad %s.%s (%s) of %s", p->name,
			       p->fp->pad[t->pad].name, pcb_ref(p),
			       net_name(ck, t->net));
	} else {
		(void)snprintf(buf, NAME_LEN, "%s of %s",
			       t->kind == PCB_SEG ? "a track" : "a via",
			       net_name(ck, t->net));
	}
	return buf;
}

// ---- What joins

// Checks items a and c of one net against each other (pcb_pair has
// joined them): a via keeps rule viagap from a soldered pad, but one
// with its middle in a hot pad (pcbfp(5)) of the pad's pin, which is
// where it belongs.
static void same_net(struct check *ck, size_t a, size_t c, double g,
		     const double at[2])
{
	const struct pcb_item *x = &ck->cu.it[a];
	const struct pcb_item *y = &ck->cu.it[c];
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	if (x->kind == PCB_PAD) {
		const struct pcb_item *t = x;

		x = y;
		y = t;
	}
	if (pcb_via_near_soldered(&ck->b, x, y, g, -SLACK)) {
		ck->with = y->line;
		fault(ck, "viagap", x->line, at[0], at[1],
		      "%s is %.3f mm from the soldered %s (line %d), under "
		      "rule viagap %.3f",
		      item_name(ck, (size_t)(x - ck->cu.it), n1), g,
		      item_name(ck, (size_t)(y - ck->cu.it), n2), y->line,
		      ck->b.viagap);
		ck->with = 0;
	}
}

static void note(const struct check *ck, int line, double x, double y,
		 const char *fmt, ...);

// Joins and checks items a and c of a pair near each other.
static void pair(struct pcb_copper *cu, size_t a, size_t c, void *ctx)
{
	struct check *ck = ctx;
	const struct pcb_item *x = &cu->it[a];
	const struct pcb_item *y = &cu->it[c];
	double at[2];
	double g = 0;
	double d = 0;
	char n1[NAME_LEN];
	char n2[NAME_LEN];
	int k = pcb_pair(cu, a, c, &g, at);

	if (k == PCB_SAME) {
		same_net(ck, a, c, g, at);
	}
	if (k != PCB_OTHER) {
		return;
	}
	(void)item_name(ck, a, n1);
	(void)item_name(ck, c, n2);
	ck->with = x->line;
	if (g <= PCB_TOUCH) {
		fault(ck, "short", y->line, at[0], at[1],
		      "%s touches %s (line %d)", n2, n1, x->line);
		ck->with = 0;
		return;
	}
	d = pcb_clearance(&ck->b, x, y);
	if (g < d - SLACK) {
		int pad = d > fmax(x->net >= 0 ? ck->b.net[x->net].clearance :
						 ck->b.clearance,
				   y->net >= 0 ? ck->b.net[y->net].clearance :
						 ck->b.clearance);

		fault(ck, "clearance", y->line, at[0], at[1],
		      "%s is %.3f mm from %s (line %d), under %s %.3f", n2, g,
		      n1, x->line, pad ? "rule padgap" : "the clearance", d);
	}
	for (int e = 0; e < 2; e++) {
		const struct pcb_item *o = e ? x : y;
		const struct pcb_item *w = e ? y : x;
		double r = pcb_hole_rule(&ck->b, w);
		double h = pcb_wall_gap(w, o);

		ck->with = w->line;
		if (h < r - SLACK) {
			fault(ck, "holegap", o->line, at[0], at[1],
			      "%s is %.3f mm from %s (line %d) hole to "
			      "copper, under rule %s %.3f",
			      e ? n1 : n2, h, e ? n2 : n1, w->line,
			      w->kind == PCB_VIA ? "viaholegap" : "holegap", r);
		} else if (w->kind == PCB_PAD && o->kind == PCB_SEG &&
			   h < ck->b.holenote - SLACK &&
			   !pcb_pad_via(&ck->b.part[w->part], w->pad)) {
			note(ck, o->line, at[0], at[1],
			     "%s is %.3f mm from %s (line %d) hole to track, "
			     "under rule holenote %.3f",
			     e ? n1 : n2, h, e ? n2 : n1, w->line,
			     ck->b.holenote);
		}
	}
	ck->with = 0;
}

// What r is: a pour or a plane.
static const char *kind_word(const struct pcb_pour *r)
{
	return r->plane ? "plane" : "pour";
}

// Tells each pad on pour i (pcb_on_pour, of the n rule areas ra) it
// joins by spokes joined by fewer than its part's or the rule's.
static void spokes(struct check *ck, size_t i, const struct pcb_rulearea *ra,
		   size_t n)
{
	const struct pcb *b = &ck->b;
	const struct pcb_pour *r = &b->pour[i];
	const struct pcb_area *a = &ck->cu.pours[i];
	const struct pcb_net *t = &b->net[r->net];

	for (size_t j = 0; j < t->nend; j++) {
		const struct pcb_end *e = &t->end[j];
		struct pcb_spot s;

		if (!b->part[e->part].placed) {
			continue;
		}
		pcb_spot(b, &b->part[e->part], e->pad, &s);
		if (pcb_spoked(b, r, e->part, e->pad) &&
		    pcb_on_pour(b, r, e->part, e->pad, ra, n)) {
			int m = pcb_spokes_joined(b, a, e->part, e->pad);
			int need = pcb_spokes_needed(b, e->part);
			char nm[NAME_LEN];

			if (m < need) {
				fault(ck, "thermal", r->line, s.x, s.y,
				      "%s joins the %s by %d spoke%s, under "
				      "%s spokes %d: a starved thermal",
				      item_name(ck,
						ck->cu.padbase[e->part] +
							e->pad,
						nm),
				      kind_word(r), m, m == 1 ? "" : "s",
				      b->part[e->part].spokes ? "its part's" :
								"rule",
				      need);
			}
		}
	}
}

// Fills the pours, joins them, and tells a pour that keeps no copper.
static void pours(struct check *ck)
{
	const struct pcb *b = &ck->b;

	pcb_cu_pours(&ck->cu);
	for (size_t i = 0; i < b->npour; i++) {
		size_t kept = 0;

		for (size_t p = 0; p < ck->cu.pours[i].cut.npiece; p++) {
			kept += ck->cu.pours[i].kept[p] != 0;
		}
		if (!kept) {
			printf("%s%s:%d: note: the %s of %s keeps no copper\n",
			       ck->kinds ? "note " : "", b->file,
			       b->pour[i].line, kind_word(&b->pour[i]),
			       b->net[b->pour[i].net].name);
		}
	}
}

// ---- The nets

// The item of end j of net t, or nit if its part is not placed.
static size_t end_item(const struct check *ck, const struct pcb_net *t,
		       size_t j)
{
	const struct pcb_end *e = &t->end[j];

	return ck->b.part[e->part].placed ? ck->cu.padbase[e->part] + e->pad :
					    ck->cu.nit;
}

// Item i as a graze names it: a pad by its part, pin and ref, a track
// or via by its line.
static const char *graze_name(const struct check *ck, size_t i, char *buf)
{
	const struct pcb_item *t = &ck->cu.it[i];

	if (t->kind == PCB_PAD) {
		const struct pcb_part *p = &ck->b.part[t->part];

		(void)snprintf(buf, NAME_LEN, "pad %s.%s (%s)", p->name,
			       p->fp->pad[t->pad].name, pcb_ref(p));
	} else {
		(void)snprintf(buf, NAME_LEN, "%s (line %d)",
			       t->kind == PCB_SEG ? "a track" : "a via",
			       t->line);
	}
	return buf;
}

// Of the first graze (pcb_sound) from the piece of root r to another
// piece: adds "; ITEM only grazes ITEM" to msg, of size n, a pad by
// its part, pin and ref, a track or via by its line, and puts its
// place in at, the point between the two.
static void graze_said(const struct check *ck, size_t r, char *msg, size_t n,
		       double at[2])
{
	for (size_t g = 0; g < ck->cu.ngraze; g++) {
		size_t a = ck->cu.graze[g][0];
		size_t c = ck->cu.graze[g][1];
		char n1[NAME_LEN];
		char n2[NAME_LEN];
		size_t m = strlen(msg);

		if ((pcb_find(&ck->cu, a) == r) ==
		    (pcb_find(&ck->cu, c) == r)) {
			continue;
		}
		if (ck->cu.it[a].kind == PCB_PAD) {
			size_t t = a;

			a = c;
			c = t;
		}
		(void)pcb_gap(&ck->cu.it[a], &ck->cu.it[c], at);
		(void)snprintf(msg + m, n - m, "; %s only grazes %s",
			       graze_name(ck, a, n1), graze_name(ck, c, n2));
		return;
	}
}

// Tells net t if its pads are not all joined: each piece of its copper
// but the one of the most pads, by its first pad and how many it has,
// and a graze that would join it (graze_said).
static void net_pieces(struct check *ck, const struct pcb_net *t)
{
	size_t *size = pcb_alloc((ck->cu.nnode + 1) * sizeof *size);
	size_t most = ck->cu.nnode;
	char nm[NAME_LEN];

	for (size_t j = 0; j < t->nend; j++) {
		size_t i = end_item(ck, t, j);
		size_t r = i < ck->cu.nit ? pcb_find(&ck->cu, i) : ck->cu.nnode;

		size[r] += i < ck->cu.nit;
		if (i < ck->cu.nit &&
		    (most == ck->cu.nnode || size[r] > size[most])) {
			most = r;
		}
	}
	for (size_t j = 0; j < t->nend; j++) {
		size_t i = end_item(ck, t, j);
		size_t r = i < ck->cu.nit ? pcb_find(&ck->cu, i) : ck->cu.nnode;
		const struct pcb_item *x = &ck->cu.it[i < ck->cu.nit ? i : 0];
		char msg[MSG_LEN];
		double at[2];

		if (i == ck->cu.nit || r == most || !size[r]) {
			continue;
		}
		at[0] = (x->ax + x->bx) / 2;
		at[1] = (x->ay + x->by) / 2;
		if (size[r] == 1) {
			(void)snprintf(msg, sizeof msg,
				       "%s joins no other pad of its net",
				       item_name(ck, i, nm));
		} else {
			(void)snprintf(msg, sizeof msg,
				       "%s and the %zu pads its copper joins "
				       "join none of the rest of its net",
				       item_name(ck, i, nm), size[r] - 1);
		}
		graze_said(ck, r, msg, sizeof msg, at);
		ck->net = (int)(t - ck->b.net);
		fault(ck, "pieces", x->line, at[0], at[1], "%s", msg);
		ck->net = -1;
		size[r] = 0; // Told.
	}
	free(size);
}

// Warns of each graze (pcb_sound) between two pieces of copper its net
// joins some other way, but where other copper of the net covers the
// point between (pcb_covered): one that joins nothing net_pieces tells.
static void grazes(struct check *ck)
{
	for (size_t g = 0; g < ck->cu.ngraze; g++) {
		size_t a = ck->cu.graze[g][0];
		size_t c = ck->cu.graze[g][1];
		char n1[NAME_LEN];
		char n2[NAME_LEN];
		double at[2];

		if (pcb_find(&ck->cu, a) != pcb_find(&ck->cu, c) ||
		    pcb_covered(&ck->cu, a, c)) {
			continue;
		}
		if (ck->cu.it[a].kind == PCB_PAD) {
			size_t t = a;

			a = c;
			c = t;
		}
		(void)pcb_gap(&ck->cu.it[a], &ck->cu.it[c], at);
		ck->net = ck->cu.it[a].net;
		ck->with = ck->cu.it[c].line;
		warn_at(ck, ck->cu.it[a].line, at[0], at[1],
			"%s only grazes %s of %s, which its copper joins "
			"elsewhere",
			graze_name(ck, a, n1), graze_name(ck, c, n2),
			net_name(ck, ck->cu.it[a].net));
		ck->with = 0;
		ck->net = -1;
	}
}

// Tells each net whose pads are not all joined, and each track, via
// and kept piece of a pour or plane joining none of its net's pads.
static void nets(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char *pad = pcb_alloc(ck->cu.nnode + 1);
	char nm[NAME_LEN];

	for (size_t i = 0; i < ck->cu.nit; i++) {
		if (ck->cu.it[i].kind == PCB_PAD && ck->cu.it[i].net >= 0) {
			pad[pcb_find(&ck->cu, i)] = 1;
		}
	}
	for (size_t n = 0; n < b->nnet; n++) {
		net_pieces(ck, &b->net[n]);
	}
	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *x = &ck->cu.it[i];

		if (x->kind != PCB_PAD && !pad[pcb_find(&ck->cu, i)] &&
		    (x->kind == PCB_VIA || x->seg == 1)) {
			fault(ck, "unjoined", x->line, x->ax, x->ay,
			      "%s joins none of its net's pads",
			      item_name(ck, i, nm));
		}
	}
	for (size_t r = 0; r < b->npour; r++) {
		const struct pg_set *cut = &ck->cu.pours[r].cut;

		for (size_t a = 0; a < cut->n; a = pcb_piece_end(cut, a)) {
			size_t p = cut->r[a].piece;

			if (ck->cu.pours[r].kept[p] &&
			    !pad[pcb_find(&ck->cu, ck->cu.pbase[r] + p)]) {
				fault(ck, "unjoined", b->pour[r].line,
				      (double)cut->r[a].p[0].x * PG_UNIT,
				      (double)cut->r[a].p[0].y * PG_UNIT,
				      "a piece of the %s of %s joins none of "
				      "its net's pads: floating copper",
				      kind_word(&b->pour[r]),
				      b->net[b->pour[r].net].name);
			}
		}
	}
	free(pad);
}

// The length of track t out of the copper of item o, by steps of at most
// NECK_STEP.
static double out_of(const struct pcb_track *t, const struct pcb_item *o)
{
	double len = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *a = &t->xy[(2 * j) - 2];
		double l = hypot(a[2] - a[0], a[3] - a[1]);
		size_t m = (size_t)(l / NECK_STEP) + 1;

		for (size_t k = 0; k < m; k++) {
			double u = ((double)k + 0.5) / (double)m;

			if (pcb_disk_gap(o, a[0] + (u * (a[2] - a[0])),
					 a[1] + (u * (a[3] - a[1])),
					 0) > PCB_TOUCH) {
				len += l / (double)m;
			}
		}
	}
	return len;
}

// Tells track i, narrower than its net's width, unless it is a neck: it
// starts or ends in a pad of its net, and its copper out of that pad is
// no longer than rule neck (pcb(5), Widths).
static void neck(struct check *ck, size_t i)
{
	const struct pcb *b = &ck->b;
	const struct pcb_track *t = &b->track_[i];
	const struct pcb_net *n = &b->net[t->net];
	double least = HUGE_VAL;
	size_t from = ck->cu.nit;
	char nm[NAME_LEN];

	for (int e = 0; e < 2; e++) {
		const double *p = e ? &t->xy[(2 * t->n) - 2] : t->xy;
		size_t at = 0;

		if (pcb_pad_at(&ck->cu, t->net, t->layer, p[0], p[1], &at)) {
			double l = out_of(t, &ck->cu.it[at]);

			if (l < least) {
				least = l;
				from = at;
			}
		}
	}
	if (from < ck->cu.nit && least <= b->neck + NECK_STEP) {
		return;
	}
	if (from < ck->cu.nit) {
		fault(ck, "width", t->line, t->xy[0], t->xy[1],
		      "a track of %s is %.3f mm wide, under its net's width "
		      "%.3f, for %.3f mm out of %s, over rule neck %.3f",
		      n->name, t->w, n->minwidth, least,
		      item_name(ck, from, nm), b->neck);
	} else {
		fault(ck, "width", t->line, t->xy[0], t->xy[1],
		      "a track of %s is %.3f mm wide, under its net's width "
		      "%.3f, and ends in no pad of its net: no neck",
		      n->name, t->w, n->minwidth);
	}
}

// Tells each track end that touches no other copper, and each track
// narrower than its net's least width.
static void tracks(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];

	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *s = &ck->cu.it[i];
		const struct pcb_track *t = NULL;
		const struct pcb_net *n = NULL;

		if (s->kind != PCB_SEG) {
			continue;
		}
		t = &b->track_[s->track];
		n = &b->net[t->net];
		if (s->seg == 1 && !pcb_end_meets(&ck->cu, s, s->ax, s->ay)) {
			fault(ck, "end", s->line, s->ax, s->ay,
			      "%s starts on no copper", item_name(ck, i, nm));
		}
		if (s->seg + 1 == t->n &&
		    !pcb_end_meets(&ck->cu, s, s->bx, s->by)) {
			fault(ck, "end", s->line, s->bx, s->by,
			      "%s ends on no copper", item_name(ck, i, nm));
		}
		if (s->seg == 1 && t->w < n->neckmin - SLACK) {
			fault(ck, "width", s->line, s->ax, s->ay,
			      "%s is %.3f mm wide, under its least %.3f",
			      item_name(ck, i, nm), t->w, n->neckmin);
		} else if (s->seg == 1 && t->w < n->minwidth - SLACK) {
			neck(ck, s->track);
		}
	}
}

// ---- Holes, edge and mask

// How far (x, y) is inside item t, from its edge; negative outside.
static double depth_in(const struct pcb_item *t, double x, double y)
{
	const double p[2] = { x, y };
	const double a[2] = { t->ax, t->ay };
	const double b[2] = { t->bx, t->by };
	double at[2];

	if (t->rect && t->diag) {
		const double c[4] = { t->ax, t->ay, t->bx, t->by };
		struct pcb_pt u = pcb_unturn(c, x, y);

		x = u.x;
		y = u.y;
	}
	if (t->rect) {
		double dx = fmax(fmax(t->ax - x, x - t->bx), 0);
		double dy = fmax(fmax(t->ay - y, y - t->by), 0);

		if (dx > 0 || dy > 0) {
			return t->r - hypot(dx, dy);
		}
		return t->r + fmin(fmin(x - t->ax, t->bx - x),
				   fmin(y - t->ay, t->by - y));
	}
	return t->r - pcb_seg_dist(p, a, b, at);
}

// Tells of unplated hole h of part p and item i: a land of p's on it
// whose ring is under rule unplatedring, or else copper within rule
// viaholegap of it.
static void npth_copper(struct check *ck, size_t i, const struct pcb_part *p,
			const struct pcb_disk *h)
{
	const struct pcb *b = &ck->b;
	const struct pcb_item *x = &ck->cu.it[i];
	char nm[NAME_LEN];
	double g = 0;

	ck->with = p->line;
	if (x->kind == PCB_PAD && &b->part[x->part] == p &&
	    depth_in(x, h->x, h->y) > 0) {
		g = depth_in(x, h->x, h->y) - h->r;
		if (g < b->unplatedring - SLACK) {
			fault(ck, "drill", x->line, h->x, h->y,
			      "%s, a land on the unplated hole of %s (%s), "
			      "keeps a ring of %.3f, under rule unplatedring "
			      "%.3f",
			      item_name(ck, i, nm), p->name, pcb_ref(p), g,
			      b->unplatedring);
		}
	} else {
		g = pcb_disk_gap(x, h->x, h->y, h->r);
		if (g < b->viaholegap - SLACK) {
			fault(ck, "holegap", x->line, h->x, h->y,
			      "%s is %.3f mm from the unplated hole of %s "
			      "(%s), under rule viaholegap %.3f",
			      item_name(ck, i, nm), g, p->name, pcb_ref(p),
			      b->viaholegap);
		}
	}
	ck->with = 0;
}

// Tells copper near an unplated hole (npth_copper), and copper within
// rule edge of the edge.
static void holes_and_edge(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];

	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *x = &ck->cu.it[i];
		double at[2];
		double d = pcb_edge_dist(b, x->rect ? 1 + x->diag : 0,
					 (const double[4]){ x->ax, x->ay, x->bx,
							    x->by },
					 x->r, at);

		if (d < -SLACK) {
			fault(ck, "edge", x->line, at[0], at[1],
			      "%s runs past the edge", item_name(ck, i, nm));
		} else if (d < b->edge - SLACK) {
			fault(ck, "edge", x->line, at[0], at[1],
			      "%s is %.3f mm from the edge, under rule edge "
			      "%.3f",
			      item_name(ck, i, nm), d, b->edge);
		}
		for (size_t q = 0; q < b->npart; q++) {
			const struct pcb_part *p = &b->part[q];

			for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
				struct pcb_disk h;

				pcb_npth_at(p, k, &h);
				npth_copper(ck, i, p, &h);
			}
		}
	}
}

// Whether drill d is a via's or a via of its footprint's (pcb_pad_via).
static int via_like(const struct pcb *b, const struct pcb_drill *d)
{
	return d->via >= 0 || (!d->npth && pcb_pad_via(&b->part[d->q], d->k));
}

// Tells drills under the fab's least, rings too narrow, a via of a net
// at the point of another of it, and drills nearer than rule drillgap
// (two vias', rule viadrillgap); notes rings under rule ringnote or
// viaringnote.
static void drills(struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t n = 0;
	struct pcb_drill *d = pcb_drills(b, &n);

	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		if (v->drill < b->drillmin - SLACK ||
		    (v->dia - v->drill) / 2 < b->viaring - SLACK) {
			fault(ck, "drill", v->line, v->x, v->y,
			      "a via of %s, %.3f drilled %.3f, under rule drill "
			      "%.3f or viaring %.3f",
			      b->net[v->net].name, v->dia, v->drill,
			      b->drillmin, b->viaring);
		} else if ((v->dia - v->drill) / 2 < b->viaringnote - SLACK) {
			note(ck, v->line, v->x, v->y,
			     "a via of %s, %.3f drilled %.3f, under rule "
			     "viaringnote %.3f",
			     b->net[v->net].name, v->dia, v->drill,
			     b->viaringnote);
		}
		for (size_t j = 0; j < i; j++) {
			const struct pcb_via *u = &b->via[j];

			if (u->net == v->net &&
			    hypot(u->x - v->x, u->y - v->y) < SLACK) {
				ck->with = u->line;
				fault(ck, "drillgap", v->line, v->x, v->y,
				      "a via of %s doubles the via of line %d",
				      b->net[v->net].name, u->line);
				ck->with = 0;
				break;
			}
		}
	}
	for (size_t i = 0; i < n; i++) {
		const struct pcb_part *p = &b->part[d[i].q];
		int line = d[i].via >= 0 ? b->via[d[i].via].line : p->line;

		if (d[i].via < 0 && !d[i].npth) {
			struct pcb_spot s;
			int pv = pcb_pad_via(p, d[i].k);
			double rf = pv ? b->viaring : b->ring;
			double rn = pv ? b->viaringnote : b->ringnote;

			pcb_spot(b, p, d[i].k, &s);
			if (s.drill < b->drillmin - SLACK ||
			    (fmin(s.w, s.h) - s.drill) / 2 < rf - SLACK) {
				fault(ck, "drill", line, s.x, s.y,
				      "the hole of pad %s.%s (%s), drilled "
				      "%.3f in %.3f, under rule drill %.3f or "
				      "%s %.3f",
				      p->name, p->fp->pad[d[i].k].name,
				      pcb_ref(p), s.drill, fmin(s.w, s.h),
				      b->drillmin, pv ? "viaring" : "ring", rf);
			} else if (!pv && (fmin(s.w, s.h) - s.drill) / 2 -
							  b->holepos -
							  (b->holetol / 2) <=
						  SLACK) {
				fault(ck, "drill", line, s.x, s.y,
				      "the hole of pad %s.%s (%s), drilled "
				      "%.3f in %.3f, may break out of its ring "
				      "after rule holepos %.3f and holetol %.3f",
				      p->name, p->fp->pad[d[i].k].name,
				      pcb_ref(p), s.drill, fmin(s.w, s.h),
				      b->holepos, b->holetol);
			} else if ((fmin(s.w, s.h) - s.drill) / 2 <
				   rn - SLACK) {
				note(ck, line, s.x, s.y,
				     "the hole of pad %s.%s (%s), drilled %.3f "
				     "in %.3f, under rule %s %.3f",
				     p->name, p->fp->pad[d[i].k].name,
				     pcb_ref(p), s.drill, fmin(s.w, s.h),
				     pv ? "viaringnote" : "ringnote", rn);
			}
		}
		if (d[i].npth && d[i].d < b->unplated - SLACK) {
			fault(ck, "drill", line, d[i].x, d[i].y,
			      "the unplated hole of %s (%s), %.3f, under rule "
			      "unplated %.3f",
			      p->name, pcb_ref(p), d[i].d, b->unplated);
		}
		for (size_t j = i + 1; j < n; j++) {
			double w = hypot(d[i].x - d[j].x, d[i].y - d[j].y) -
				   (d[i].d / 2) - (d[j].d / 2);
			int lj = d[j].via >= 0 ? b->via[d[j].via].line :
						 b->part[d[j].q].line;
			int vv = via_like(b, &d[i]) && via_like(b, &d[j]);
			double r = vv ? b->viadrillgap : b->drillgap;

			if (w < r - SLACK) {
				ck->with = line;
				fault(ck, "drillgap", lj, d[j].x, d[j].y,
				      "a drill %.3f mm from the drill at %.3f "
				      "%.3f (line %d), under rule %s %.3f",
				      w, d[i].x, d[i].y, line,
				      vv ? "viadrillgap" : "drillgap", r);
				ck->with = 0;
			}
		}
	}
	free(d);
}

// Whether boxes p and q stand apart along x or y by more than d, so
// that no distance between shapes in them is less than d.
static int boxes_apart(const double p[4], const double q[4], double d)
{
	return fmax(fmax(q[0] - p[2], p[0] - q[2]),
		    fmax(q[1] - p[3], p[1] - q[3])) > d + 1e-6;
}

// Finds the mask openings of the pads of the copper on each side, into
// ck->has and ck->open.
static void openings(struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t n = ck->cu.nit;

	for (int side = 0; side < 2; side++) {
		ck->open[side] = pcb_alloc((n + 1) * sizeof *ck->open[side]);
		ck->has[side] = pcb_alloc(n + 1);
		for (size_t i = 0; i < n; i++) {
			const struct pcb_item *x = &ck->cu.it[i];
			struct pcb_end e = { x->part, x->pad };
			double o[4];

			ck->has[side][i] = x->kind == PCB_PAD &&
					   pcb_opening(b, e, side, o);
			if (ck->has[side][i]) {
				ck->open[side][i] = pcb_opening_item(b, x);
			}
		}
	}
}

// ---- A grid of boxes

// Boxes (x0 y0 x1 y1) by the square cells of a grid that they cover,
// to find those near a box without trying all: the boxes of cell c
// from at[c] to at[c + 1] in id; seen and stamp keep a box found
// once a search, got holds the boxes found, in order.
struct grid {
	double x0, y0, side;
	size_t nx, ny, n;
	size_t *at, *id;
	unsigned *seen;
	unsigned stamp;
	size_t *got;
	size_t ngot;
};

enum { GRID_MAX = 1024 }; // The most cells along x or y.

// The cell along an axis of v, from v0 by cells of side, of n:
// clamped, so a box past the grid falls into its edge cells.
static size_t grid_cell(double v, double v0, double side, size_t n)
{
	double c = floor((v - v0) / side);

	if (!(c > 0)) {
		return 0;
	}
	return c >= (double)n ? n - 1 : (size_t)c;
}

// The cells of box p in g, x then y, from c[0] to c[2], c[1] to c[3].
static void grid_span(const struct grid *g, const double p[4], size_t c[4])
{
	c[0] = grid_cell(p[0], g->x0, g->side, g->nx);
	c[1] = grid_cell(p[1], g->y0, g->side, g->ny);
	c[2] = grid_cell(p[2], g->x0, g->side, g->nx);
	c[3] = grid_cell(p[3], g->y0, g->side, g->ny);
}

// Whether box p is one to grid: of no NaN, not inside out.
static int grid_box_ok(const double p[4])
{
	return p[0] <= p[2] && p[1] <= p[3];
}

// Puts into g the n boxes box (4 doubles each), of those whose use is
// not 0 (all for use NULL).
static void grid_make(struct grid *g, const double *box, const char *use,
		      size_t n)
{
	double lo[2] = { HUGE_VAL, HUGE_VAL };
	double hi[2] = { -HUGE_VAL, -HUGE_VAL };
	size_t m = 0;
	size_t *fill = NULL;

	memset(g, 0, sizeof *g);
	g->n = n;
	for (size_t i = 0; i < n; i++) {
		const double *p = &box[4 * i];

		if ((use && !use[i]) || !grid_box_ok(p) || !isfinite(p[0]) ||
		    !isfinite(p[1]) || !isfinite(p[2]) || !isfinite(p[3])) {
			continue;
		}
		lo[0] = fmin(lo[0], p[0]);
		lo[1] = fmin(lo[1], p[1]);
		hi[0] = fmax(hi[0], p[2]);
		hi[1] = fmax(hi[1], p[3]);
		m++;
	}
	g->x0 = m ? lo[0] : 0;
	g->y0 = m ? lo[1] : 0;
	// About a box a cell: of the area they span, a cell each.
	g->side = m ? sqrt(fmax(hi[0] - lo[0], 1e-3) *
			   fmax(hi[1] - lo[1], 1e-3) / (double)m) :
		      1;
	g->side = fmax(g->side, fmax(hi[0] - lo[0], hi[1] - lo[1]) / GRID_MAX);
	g->side = m ? fmax(g->side, 1e-3) : 1;
	g->nx = m ? (size_t)((hi[0] - lo[0]) / g->side) + 1 : 1;
	g->ny = m ? (size_t)((hi[1] - lo[1]) / g->side) + 1 : 1;
	g->nx = g->nx > GRID_MAX ? GRID_MAX : g->nx;
	g->ny = g->ny > GRID_MAX ? GRID_MAX : g->ny;
	g->at = pcb_alloc((g->nx * g->ny + 1) * sizeof *g->at);
	memset(g->at, 0, (g->nx * g->ny + 1) * sizeof *g->at);
	fill = pcb_alloc((g->nx * g->ny + 1) * sizeof *fill);
	memset(fill, 0, (g->nx * g->ny + 1) * sizeof *fill);
	for (int pass = 0; pass < 2; pass++) {
		for (size_t i = 0; i < n; i++) {
			const double *p = &box[4 * i];
			size_t c[4];

			if ((use && !use[i]) || !grid_box_ok(p)) {
				continue;
			}
			grid_span(g, p, c);
			for (size_t x = c[0]; x <= c[2]; x++) {
				for (size_t y = c[1]; y <= c[3]; y++) {
					size_t k = (x * g->ny) + y;

					if (pass) {
						g->id[g->at[k] + fill[k]++] = i;
					} else {
						g->at[k + 1]++;
					}
				}
			}
		}
		for (size_t k = 0; !pass && k < g->nx * g->ny; k++) {
			g->at[k + 1] += g->at[k];
		}
		if (!pass) {
			g->id = pcb_alloc((g->at[g->nx * g->ny] + 1) *
					  sizeof *g->id);
		}
	}
	free(fill);
	g->seen = pcb_alloc((n + 1) * sizeof *g->seen);
	memset(g->seen, 0, (n + 1) * sizeof *g->seen);
	g->got = pcb_alloc((n + 1) * sizeof *g->got);
}

static int by_index(const void *p, const void *q)
{
	size_t a = *(const size_t *)p;
	size_t c = *(const size_t *)q;

	return (a > c) - (a < c);
}

// Finds into g->got, in order, the boxes of g whose cells meet box p
// grown by d: all those within d of it, and some farther.
static void grid_near(struct grid *g, const double p[4], double d)
{
	const double q[4] = { p[0] - d, p[1] - d, p[2] + d, p[3] + d };
	size_t c[4];

	g->ngot = 0;
	if (!(q[0] <= q[2] && q[1] <= q[3])) {
		return;
	}
	if (++g->stamp == 0) {
		g->stamp = 1;
		memset(g->seen, 0, (g->n + 1) * sizeof *g->seen);
	}
	grid_span(g, q, c);
	for (size_t x = c[0]; x <= c[2]; x++) {
		for (size_t y = c[1]; y <= c[3]; y++) {
			size_t k = (x * g->ny) + y;

			for (size_t j = g->at[k]; j < g->at[k + 1]; j++) {
				size_t i = g->id[j];

				if (g->seen[i] != g->stamp) {
					g->seen[i] = g->stamp;
					g->got[g->ngot++] = i;
				}
			}
		}
	}
	qsort(g->got, g->ngot, sizeof *g->got, by_index);
}

static void grid_free(struct grid *g)
{
	free(g->at);
	free(g->id);
	free(g->seen);
	free(g->got);
}

// The gap from the filled polygon s (a clean set) to item x, 0 where
// they meet: from the edges of its rings, or 0 with the point (px, py)
// of x inside it; of the pieces kept holds (all where it is NULL).  A
// gap over cap is not sought: then some gap over cap.
static double fill_gap(const struct pg_set *s, const char *kept,
		       const struct pcb_item *x, double px, double py,
		       double at[2], double cap)
{
	double best = HUGE_VAL;
	long in = pg_piece_at(s, px, py);

	if (in >= 0 && (!kept || kept[in])) {
		at[0] = px;
		at[1] = py;
		return 0;
	}
	for (size_t r = 0; r < s->n; r++) {
		const struct pg_ring *g = &s->r[r];
		const int64_t *o = g->box;

		if ((kept && !kept[g->piece]) ||
		    hypot(fmax(fmax((double)o[0] * PG_UNIT - x->box[2],
				    x->box[0] - (double)o[2] * PG_UNIT),
			       0),
			  fmax(fmax((double)o[1] * PG_UNIT - x->box[3],
				    x->box[1] - (double)o[3] * PG_UNIT),
			       0)) > fmin(best, cap + 1e-6)) {
			continue;
		}
		for (size_t k = 0; k < g->n; k++) {
			struct pcb_item e;
			double q[2];
			double d = 0;
			// The edge's points as pg_ring_xy gives them.
			double ax = (double)g->p[k].x * PG_UNIT;
			double ay = (double)g->p[k].y * PG_UNIT;
			double bx = (double)g->p[(k + 1) % g->n].x * PG_UNIT;
			double by = (double)g->p[(k + 1) % g->n].y * PG_UNIT;
			double far = fmin(best, cap) + 1e-6;

			// No nearer than its box: none to try.
			if (fmin(ax, bx) - x->box[2] > far ||
			    x->box[0] - fmax(ax, bx) > far ||
			    fmin(ay, by) - x->box[3] > far ||
			    x->box[1] - fmax(ay, by) > far) {
				continue;
			}
			memset(&e, 0, sizeof e);
			e.ax = ax;
			e.ay = ay;
			e.bx = bx;
			e.by = by;
			d = pcb_gap(&e, x, q);
			if (d < best) {
				best = d;
				at[0] = q[0];
				at[1] = q[1];
			}
		}
	}
	return best;
}

// The box of the copper of each item into box (4 a box), or for
// openings 1 of its mask opening on side, where it has one; of those
// use says (kind: of the item's kind; with openings, of a pad only
// where it has one) into use.
static double *item_boxes(const struct check *ck, int side, int kind,
			  int openings, int layer, char *use)
{
	size_t n = ck->cu.nit;
	double *box = pcb_alloc((4 * n + 4) * sizeof *box);

	for (size_t i = 0; i < n; i++) {
		const struct pcb_item *x = &ck->cu.it[i];

		use[i] =
			(x->kind == kind && (layer < 0 || x->layer == layer)) ||
			(openings && ck->has[side][i]);
		memcpy(&box[4 * i],
		       openings && ck->has[side][i] ? ck->open[side][i].box :
						      x->box,
		       sizeof x->box);
	}
	return box;
}

// Tells mask openings nearer each other than rule maskweb (but of the
// pads of one pin of a part, of one tie record, or of one part whose
// footprint has maskbridge), and an opening nearer a via.
static void mask(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char *use = pcb_alloc(ck->cu.nit + 1);
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (int side = 0; side < 2; side++) {
		struct grid gr;
		double *box = item_boxes(ck, side, PCB_VIA, 1, -1, use);

		grid_make(&gr, box, use, ck->cu.nit);
		free(box);
		for (size_t i = 0; i < ck->cu.nit; i++) {
			const struct pcb_item *x = &ck->cu.it[i];
			const struct pcb_item *ox = &ck->open[side][i];

			if (!ck->has[side][i]) {
				continue;
			}
			// The vias and openings not apart from this one by
			// more than the rule, and some more.
			grid_near(&gr, ox->box, fmax(b->maskweb, 0) + 1e-3);
			for (size_t m = 0; m < gr.ngot; m++) {
				size_t j = gr.got[m];
				const struct pcb_item *y = &ck->cu.it[j];
				double at[2];
				double g = 0;

				if (j <= i) {
					continue;
				}
				if (y->kind == PCB_VIA && y->net == x->net) {
					continue; // Rule viagap's.
				}
				if (y->kind == PCB_VIA) {
					g = pcb_gap(ox, y, at);
				} else if (y->kind != PCB_PAD ||
					   !ck->has[side][j] ||
					   pcb_tied(&ck->b, x, y) ||
					   (y->part == x->part &&
					    (b->part[x->part].fp->maskbridge ||
					     !strcmp(b->part[x->part]
							     .fp->pad[x->pad]
							     .name,
						     b->part[y->part]
							     .fp->pad[y->pad]
							     .name)))) {
					continue;
				} else {
					g = pcb_gap(ox, &ck->open[side][j], at);
				}
				if (g < b->maskweb - SLACK &&
				    !(x->net == y->net && x->net >= 0 &&
				      g <= 0)) {
					ck->with = x->line;
					fault(ck, "mask", y->line, y->ax, y->ay,
					      "the mask web from %s to %s (line "
					      "%d) is %.3f mm, under rule "
					      "maskweb %.3f",
					      item_name(ck, j, n2),
					      item_name(ck, i, n1), x->line, g,
					      b->maskweb);
					ck->with = 0;
				}
			}
		}
		grid_free(&gr);
	}
	free(use);
}

// The box of the kept pieces of the copper a of a pour, its rings',
// x0 y0 x1 y1 mm; inside out where none is kept.
static void kept_box(const struct pcb_area *a, double box[4])
{
	box[0] = box[1] = HUGE_VAL;
	box[2] = box[3] = -HUGE_VAL;
	for (size_t r = 0; r < a->cut.n; r++) {
		const int64_t *o = a->cut.r[r].box;

		if (!a->kept[a->cut.r[r].piece]) {
			continue;
		}
		box[0] = fmin(box[0], (double)o[0] * PG_UNIT);
		box[1] = fmin(box[1], (double)o[1] * PG_UNIT);
		box[2] = fmax(box[2], (double)o[2] * PG_UNIT);
		box[3] = fmax(box[3], (double)o[3] * PG_UNIT);
	}
}

// Tells a mask opening nearer than rule masktrack to a track, pour or
// plane of another net on the copper layer of its side.
static void mask_copper(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char *use = pcb_alloc(ck->cu.nit + 1);
	double(*pbox)[4] = pcb_alloc((b->npour + 1) * sizeof *pbox);
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t k = 0; k < b->npour; k++) {
		kept_box(&ck->cu.pours[k], pbox[k]);
	}
	for (int side = 0; side < 2; side++) {
		int layer = side ? (int)b->nlayer - 1 : 0;
		struct grid gr;
		double *box = item_boxes(ck, side, PCB_SEG, 0, layer, use);

		grid_make(&gr, box, use, ck->cu.nit);
		free(box);
		for (size_t i = 0; i < ck->cu.nit; i++) {
			const struct pcb_item *x = &ck->cu.it[i];
			const struct pcb_item *ox = &ck->open[side][i];
			double at[2];
			double g = 0;

			if (!ck->has[side][i]) {
				continue;
			}
			ck->with = x->line;
			// The tracks not apart from the opening by more than
			// the rule, and some more.
			grid_near(&gr, ox->box, fmax(b->masktrack, 0) + 1e-3);
			for (size_t m = 0; m < gr.ngot; m++) {
				size_t j = gr.got[m];
				const struct pcb_item *y = &ck->cu.it[j];

				if (y->kind != PCB_SEG || y->layer != layer ||
				    y->net == x->net ||
				    boxes_apart(ox->box, y->box,
						b->masktrack)) {
					continue;
				}
				g = pcb_gap(ox, y, at);
				if (g < b->masktrack - SLACK) {
					fault(ck, "mask", y->line, at[0], at[1],
					      "%s is %.3f mm from the mask "
					      "opening of %s (line %d), under "
					      "rule masktrack %.3f",
					      item_name(ck, j, n2), g,
					      item_name(ck, i, n1), x->line,
					      b->masktrack);
				}
			}
			for (size_t k = 0; k < b->npour; k++) {
				const struct pcb_pour *r = &b->pour[k];

				// A pour whose kept copper is apart from the
				// opening by more than the rule is farther.
				if (r->layer != layer || r->net == x->net ||
				    boxes_apart(ox->box, pbox[k],
						fmax(b->masktrack, 0) + 1e-3)) {
					continue;
				}
				g = fill_gap(&ck->cu.pours[k].cut,
					     ck->cu.pours[k].kept, ox,
					     (ox->ax + ox->bx) / 2,
					     (ox->ay + ox->by) / 2, at,
					     b->masktrack);
				if (g < b->masktrack - SLACK) {
					fault(ck, "mask", r->line, at[0], at[1],
					      "the %s of %s is %.3f mm from the "
					      "mask opening of %s (line %d), "
					      "under rule masktrack %.3f",
					      kind_word(r),
					      net_name(ck, r->net), g,
					      item_name(ck, i, n1), x->line,
					      b->masktrack);
				}
			}
			ck->with = 0;
		}
		grid_free(&gr);
	}
	free(use);
	free((void *)pbox);
}

// The edges of the kept rings of the copper a of a pour that come
// within d of box c, ax ay bx by mm each, into *e, their boxes into
// *box; how many.
static size_t kept_edges(const struct pcb_area *a, const double c[4], double d,
			 double **e, double **box)
{
	size_t n = 0;

	*e = NULL;
	*box = NULL;
	for (int pass = 0; pass < 2; pass++) {
		if (pass) {
			*e = pcb_alloc((4 * n + 1) * sizeof **e);
			*box = pcb_alloc((4 * n + 1) * sizeof **box);
			n = 0;
		}
		for (size_t r = 0; r < a->cut.n; r++) {
			const struct pg_ring *g = &a->cut.r[r];
			const int64_t *o = g->box;
			const double rb[4] = { (double)o[0] * PG_UNIT,
					       (double)o[1] * PG_UNIT,
					       (double)o[2] * PG_UNIT,
					       (double)o[3] * PG_UNIT };

			if (!a->kept[g->piece] || boxes_apart(rb, c, d)) {
				continue;
			}
			for (size_t k = 0; k < g->n; k++) {
				const struct pg_pt *u = &g->p[k];
				const struct pg_pt *v = &g->p[(k + 1) % g->n];
				const double xy[4] = { (double)u->x * PG_UNIT,
						       (double)u->y * PG_UNIT,
						       (double)v->x * PG_UNIT,
						       (double)v->y * PG_UNIT };
				const double eb[4] = { fmin(xy[0], xy[2]),
						       fmin(xy[1], xy[3]),
						       fmax(xy[0], xy[2]),
						       fmax(xy[1], xy[3]) };

				if (boxes_apart(eb, c, d)) {
					continue;
				}
				if (pass) {
					memcpy(&(*e)[4 * n], xy, sizeof xy);
					memcpy(&(*box)[4 * n], eb, sizeof eb);
				}
				n++;
			}
		}
	}
	return n;
}

// Whether a corner of a kept piece of the copper a of a pour lies in a
// kept piece of the copper o of another, one point of it into at.
static int kept_corner_in(const struct pcb_area *a, const struct pcb_area *o,
			  double at[2])
{
	for (size_t r = 0; r < a->cut.n; r++) {
		const struct pg_ring *g = &a->cut.r[r];
		double x = (double)g->p[0].x * PG_UNIT;
		double y = (double)g->p[0].y * PG_UNIT;
		long p = 0;

		if (g->hole || !a->kept[g->piece]) {
			continue;
		}
		p = pg_piece_at(&o->cut, x, y);
		if (p >= 0 && o->kept[p]) {
			at[0] = x;
			at[1] = y;
			return 1;
		}
	}
	return 0;
}

// The gap between the kept copper of pours i and j, as filled, 0 where
// they meet, a point between into at; a gap of d or more is not
// sought: then some gap of d or more.  Edge to edge, by a grid of j's
// edges near i, and 0 with a piece of one inside the other.
static double pours_gap(const struct check *ck, size_t i, size_t j,
			const double bi[4], const double bj[4], double d,
			double at[2])
{
	const struct pcb_area *u = &ck->cu.pours[i];
	const struct pcb_area *v = &ck->cu.pours[j];
	double *ei = NULL;
	double *bxi = NULL;
	double *ej = NULL;
	double *bxj = NULL;
	size_t ni = kept_edges(u, bj, d, &ei, &bxi);
	size_t nj = kept_edges(v, bi, d, &ej, &bxj);
	double best = HUGE_VAL;
	struct grid gr;

	grid_make(&gr, bxj, NULL, nj);
	for (size_t a = 0; a < ni && best > 0; a++) {
		grid_near(&gr, &bxi[4 * a], d);
		for (size_t m = 0; m < gr.ngot && best > 0; m++) {
			const double *p = &ei[4 * a];
			const double *q = &ej[4 * gr.got[m]];
			double w[2];
			double g = 0;

			if (boxes_apart(&bxi[4 * a], &bxj[4 * gr.got[m]], d)) {
				continue;
			}
			g = pcb_seg_seg(p, &p[2], q, &q[2], w);
			if (g < best) {
				best = g;
				at[0] = w[0];
				at[1] = w[1];
			}
		}
	}
	grid_free(&gr);
	free(ei);
	free(bxi);
	free(ej);
	free(bxj);
	if (best > 0 &&
	    (kept_corner_in(u, v, at) || kept_corner_in(v, u, at))) {
		best = 0;
	}
	return best;
}

// Tells the copper of two pours or planes of two nets on a layer, as
// filled, touching (a short), or nearer than their gap (pcb_zone_gap):
// of two planes, or a pour said before a plane, which nothing cuts
// apart.
static void zones(struct check *ck)
{
	const struct pcb *b = &ck->b;
	double(*pbox)[4] = pcb_alloc((b->npour + 1) * sizeof *pbox);

	for (size_t k = 0; k < b->npour; k++) {
		kept_box(&ck->cu.pours[k], pbox[k]);
	}
	for (size_t j = 0; j < b->npour; j++) {
		const struct pcb_pour *s = &b->pour[j];

		for (size_t i = 0; i < j; i++) {
			const struct pcb_pour *r = &b->pour[i];
			double at[2] = { 0, 0 };
			double d = fmax(pcb_zone_gap(b, r, s), 0);
			double g = 0;

			if (r->layer != s->layer || r->net == s->net ||
			    !grid_box_ok(pbox[i]) || !grid_box_ok(pbox[j]) ||
			    boxes_apart(pbox[i], pbox[j], d + ZONE_SLACK)) {
				continue;
			}
			g = pours_gap(ck, i, j, pbox[i], pbox[j],
				      d + ZONE_SLACK, at);
			ck->with = r->line;
			if (g <= PCB_TOUCH) {
				fault(ck, "short", s->line, at[0], at[1],
				      "the %s of %s touches the %s of %s "
				      "(line %d)",
				      kind_word(s), net_name(ck, s->net),
				      kind_word(r), net_name(ck, r->net),
				      r->line);
			} else if (g < d - ZONE_SLACK) {
				fault(ck, "clearance", s->line, at[0], at[1],
				      "the %s of %s is %.3f mm from the %s of "
				      "%s (line %d), under %s %.3f",
				      kind_word(s), net_name(ck, s->net), g,
				      kind_word(r), net_name(ck, r->net),
				      r->line,
				      d > b->zonegap ? "their gap" :
						       "rule zonegap",
				      d);
			}
			ck->with = 0;
		}
	}
	free((void *)pbox);
}

// ---- Parts

// Tells a courtyard of another part, a via, or a track on an outer
// layer not of the hole's net n, in the keep-out d of a hole of part h.
static void keep_of(struct check *ck, size_t h, const struct pcb_disk *d, int n)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[h];
	char nm[NAME_LEN];

	ck->with = p->line;
	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *q = &b->part[o];

		if (o != h && q->placed && !q->fp->nocourt &&
		    pcb_court_dist(q, d->x, d->y) < d->r - SLACK) {
			fault(ck, "keepout", q->line, d->x, d->y,
			      "the courtyard of %s (%s) is in the keep-out of "
			      "the screw hole of %s (%s)",
			      q->name, pcb_ref(q), p->name, pcb_ref(p));
		}
	}
	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *x = &ck->cu.it[i];
		int outer = x->layer == 0 || x->layer + 1 == (int)b->nlayer;

		if ((x->kind == PCB_VIA ||
		     (x->kind == PCB_SEG && outer && (n < 0 || x->net != n))) &&
		    pcb_disk_gap(x, d->x, d->y, d->r) <= 0) {
			fault(ck, "keepout", x->line, d->x, d->y,
			      "%s is in the keep-out of the screw hole of %s "
			      "(%s)",
			      item_name(ck, i, nm), p->name, pcb_ref(p));
		}
	}
	ck->with = 0;
}

// Tells a pin of a net tie's tie record on no net, or on the net of
// another pin of the record (pcbfp(5)).
static void ties(struct check *ck, size_t q)
{
	const struct pcb_part *p = &ck->b.part[q];
	const struct fp *f = p->fp;
	char n1[NAME_LEN];

	for (size_t k = 0; k < f->npad; k++) {
		int n = pcb_net_of(&ck->b, q, k);
		int twice = 0;

		for (size_t m = 0; f->pad[k].tie && m < f->npad; m++) {
			twice |= f->pad[m].tie == f->pad[k].tie &&
				 strcmp(f->pad[m].name, f->pad[k].name) != 0 &&
				 pcb_net_of(&ck->b, q, m) == n;
		}
		if (f->pad[k].tie && (n < 0 || twice)) {
			const struct pcb_item *x =
				&ck->cu.it[ck->cu.padbase[q] + k];

			fault(ck, "tie", p->line, x->ax, x->ay,
			      "%s, of a net tie, is on %s",
			      item_name(ck, ck->cu.padbase[q] + k, n1),
			      n < 0 ? "no net" :
				      "the net of another pin it ties");
		}
	}
}

// Whether an overlap statement lets the courtyards of parts q and o
// overlap.
static int overlap_allowed(const struct pcb *b, size_t q, size_t o)
{
	for (size_t i = 0; i < b->noverlap; i++) {
		const struct pcb_overlap *v = &b->overlap[i];

		if ((v->a == q && v->c == o) || (v->a == o && v->c == q)) {
			return 1;
		}
	}
	return 0;
}

// Tells each pad of part q on its far side (fp_pad) under the
// courtyard of a part of that side.
static void far_under(struct check *ck, size_t q)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[q];

	for (size_t k = 0; k < p->fp->npad; k++) {
		for (size_t o = 0; p->fp->pad[k].far && o < b->npart; o++) {
			const struct pcb_part *r = &b->part[o];
			struct pcb_spot s;

			if (!r->placed || !pcb_far_meets(b, p, k, r, SLACK)) {
				continue;
			}
			pcb_spot(b, p, k, &s);
			ck->with = r->line;
			fault(ck, "court", p->line, s.x, s.y,
			      "pad %s of %s (%s), on the %s, is under the "
			      "courtyard of %s (%s, line %d)",
			      p->fp->pad[k].name, p->name, pcb_ref(p),
			      r->bottom ? "bottom" : "top", r->name, pcb_ref(r),
			      r->line);
			ck->with = 0;
		}
	}
}

// Tells overlapping courtyards of one side, courtyards past the edge,
// pads on the far side under courtyards, and what is in the keep-out of
// a screw hole.
static void parts(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed) {
			continue;
		}
		for (size_t o = 0; o < q; o++) {
			const struct pcb_part *r = &b->part[o];

			if (r->placed && r->bottom == p->bottom &&
			    !overlap_allowed(b, q, o) &&
			    pcb_courts_meet(p, r, SLACK)) {
				ck->with = r->line;
				fault(ck, "court", p->line, p->x, p->y,
				      "the courtyard of %s (%s) overlaps that "
				      "of %s (%s, line %d)",
				      p->name, pcb_ref(p), r->name, pcb_ref(r),
				      r->line);
				ck->with = 0;
			}
		}
		far_under(ck, q);
		for (size_t i = 0; !p->overedge && i < pcb_ncourt(p); i++) {
			struct fp_court c = pcb_court_piece(p, i);
			double at[2];
			const double s[4] = { c.v[0], c.v[1], c.v[0], c.v[1] };
			double d = c.round ?
					   pcb_edge_dist(b, 0, s, c.v[2], at) :
					   pcb_edge_dist(b, 1 + c.diag, c.v, 0,
							 at);

			if (d < -SLACK) {
				fault(ck, "court", p->line, at[0], at[1],
				      "the courtyard of %s (%s) is past the edge",
				      p->name, pcb_ref(p));
			}
		}
		ties(ck, q);
		for (size_t k = 0; k < p->fp->npad; k++) {
			struct pcb_disk d;

			if (pcb_keepout(b, p, k, &d)) {
				keep_of(ck, q, &d, pcb_net_of(b, q, k));
			}
		}
		for (size_t k = 0; k < p->fp->nnpth; k++) {
			struct pcb_disk d;

			if (pcb_npth_keepout(p, k, &d)) {
				keep_of(ck, q, &d, -1);
			}
		}
	}
}

// Tells each track or via in a footprint's keepout area or a keepout
// statement's forbidding it, but a track's way in to its own pad
// (way_in).
static void keepouts(struct check *ck)
{
	size_t n = 0;
	struct pcb_rulearea *a = pcb_ruleareas(&ck->b, &n);
	char nm[NAME_LEN];

	for (size_t k = 0; k < n; k++) {
		const struct pcb_part *p = a[k].fp ? &ck->b.part[a[k].part] :
						     NULL;

		for (size_t i = 0; i < ck->cu.nit; i++) {
			const struct pcb_item *x = &ck->cu.it[i];
			int forbid = x->kind == PCB_SEG ? PCB_KEEP_TRACKS :
				     x->kind == PCB_VIA ? PCB_KEEP_VIAS :
							  0;

			if (!(a[k].forbid & forbid) ||
			    (a[k].layer >= 0 && x->layer >= 0 &&
			     x->layer != a[k].layer) ||
			    !pcb_in_area(x, a[k].xy, a[k].n) ||
			    (x->kind == PCB_SEG &&
			     pcb_way_in(&ck->cu, &a[k], x))) {
				continue;
			}
			ck->with = p ? p->line : a[k].line;
			if (p) {
				fault(ck, "keepout", x->line, x->ax, x->ay,
				      "%s is in the keepout of %s (%s), %s:%d",
				      item_name(ck, i, nm), p->name, pcb_ref(p),
				      a[k].fp->path, a[k].line);
			} else {
				fault(ck, "keepout", x->line, x->ax, x->ay,
				      "%s is in the keepout of line %d",
				      item_name(ck, i, nm), a[k].line);
			}
			ck->with = 0;
		}
	}
	pcb_free_ruleareas(a, n);
}

// ---- The silkscreen

// What stroke s draws, for a message, into buf.
static const char *ink_name(const struct check *ck, const struct pcb_stroke *s,
			    char *buf)
{
	const struct pcb *b = &ck->b;

	if (s->part < b->npart) {
		const struct pcb_part *p = &b->part[s->part];

		(void)snprintf(buf, NAME_LEN, "the %s of %s (%s)",
			       s->ref ? "designator" : "silkscreen", p->name,
			       pcb_ref(p));
	} else {
		(void)snprintf(buf, NAME_LEN, "the %s",
			       s->ref ? "text" : "silk line");
	}
	return buf;
}

// Whether strokes s and t are of one thing: one part's own silk, one
// designator, or one statement.
static int one_thing(const struct pcb_stroke *s, const struct pcb_stroke *t)
{
	return s->part == t->part && s->ref == t->ref && s->line == t->line;
}

// What the ink is tried against, found once: the mask openings of each
// side, of the items of the copper (has, of each item whether it has
// one there), the unplated holes of the placed parts and their parts,
// in order, and grids of them.
struct ink_near {
	struct grid og[2];
	struct pcb_disk *hole;
	size_t *holepart;
	size_t nhole;
	struct grid hg;
};

static void ink_near_make(const struct check *ck, struct ink_near *in)
{
	const struct pcb *b = &ck->b;
	size_t n = ck->cu.nit;
	double *box = pcb_alloc((4 * n + 4) * sizeof *box);

	for (int side = 0; side < 2; side++) {
		for (size_t i = 0; i < n; i++) {
			if (ck->has[side][i]) {
				memcpy(&box[4 * i], ck->open[side][i].box,
				       sizeof ck->open[side][i].box);
			}
		}
		grid_make(&in->og[side], box, ck->has[side], n);
	}
	free(box);
	in->hole = NULL;
	in->holepart = NULL;
	in->nhole = 0;
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
			in->hole =
				pcb_grow(in->hole, in->nhole, sizeof *in->hole);
			in->holepart = pcb_grow(in->holepart, in->nhole,
						sizeof *in->holepart);
			pcb_npth_at(p, k, &in->hole[in->nhole]);
			in->holepart[in->nhole++] = q;
		}
	}
	box = pcb_alloc((4 * in->nhole + 4) * sizeof *box);
	for (size_t h = 0; h < in->nhole; h++) {
		const struct pcb_disk *d = &in->hole[h];

		box[4 * h] = d->x - d->r;
		box[(4 * h) + 1] = d->y - d->r;
		box[(4 * h) + 2] = d->x + d->r;
		box[(4 * h) + 3] = d->y + d->r;
	}
	grid_make(&in->hg, box, NULL, in->nhole);
	free(box);
}

static void ink_near_free(struct ink_near *in)
{
	for (int side = 0; side < 2; side++) {
		grid_free(&in->og[side]);
	}
	free(in->hole);
	free(in->holepart);
	grid_free(&in->hg);
}

// Tells ink within rule silkgap of each mask opening and unplated hole
// of its side (of in).
static void ink_on_pads(struct check *ck, struct ink_near *in,
			const struct pcb_stroke *s)
{
	const struct pcb *b = &ck->b;
	const double a[2] = { s->x0, s->y0 };
	const double c[2] = { s->x1, s->y1 };
	const double sb[4] = { fmin(s->x0, s->x1), fmin(s->y0, s->y1),
			       fmax(s->x0, s->x1), fmax(s->y0, s->y1) };
	struct grid *og = &in->og[s->bottom ? 1 : 0];
	const struct pcb_item *open = ck->open[s->bottom ? 1 : 0];
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	struct pcb_item ink;

	memset(&ink, 0, sizeof ink);
	ink.ax = s->x0;
	ink.ay = s->y0;
	ink.bx = s->x1;
	ink.by = s->y1;
	ink.r = s->w / 2;
	pcb_item_box(&ink);
	// The openings whose boxes are not apart from the ink's by more
	// than the rule, and some more.
	grid_near(og, ink.box, fmax(b->silkgap, 0) + 1e-3);
	for (size_t m = 0; m < og->ngot; m++) {
		size_t i = og->got[m];
		const struct pcb_item *x = &open[i];
		double at[2];
		double g = 0;

		if (boxes_apart(ink.box, x->box, b->silkgap - SLACK)) {
			continue;
		}
		g = pcb_gap(&ink, x, at);
		if (g < b->silkgap - SLACK) {
			ck->with = x->line;
			fault(ck, "silk", s->line, at[0], at[1],
			      "%s comes within rule silkgap %.3f of the mask "
			      "opening of %s",
			      ink_name(ck, s, n1), b->silkgap,
			      item_name(ck, i, n2));
			ck->with = 0;
		}
	}
	// The holes whose middles lie within the rule and the ink's half
	// width of the box of its line, and some more.
	grid_near(&in->hg, sb, fmax(b->silkgap + (s->w / 2), 0) + 1e-3);
	for (size_t m = 0; m < in->hg.ngot; m++) {
		const struct pcb_disk *h = &in->hole[in->hg.got[m]];
		const struct pcb_part *p =
			&b->part[in->holepart[in->hg.got[m]]];
		double at[2];
		double g = 0;

		g = pcb_seg_dist((const double[2]){ h->x, h->y }, a, c, at) -
		    h->r - (s->w / 2);
		if (g < b->silkgap - SLACK) {
			ck->with = p->line;
			fault(ck, "silk", s->line, at[0], at[1],
			      "%s comes within rule silkgap %.3f of the "
			      "unplated hole of %s (%s)",
			      ink_name(ck, s, n1), b->silkgap, p->name,
			      pcb_ref(p));
			ck->with = 0;
		}
	}
}

// What fill i of part p is, for a message, into buf.
static const char *fill_name(const struct pcb_part *p, size_t i, char *buf)
{
	(void)snprintf(buf, NAME_LEN, "the silk fill of %s (%s), %s:%d",
		       p->name, pcb_ref(p), p->fp->path, p->fp->fill[i].line);
	return buf;
}

// Whether the fill s is past the outline or in a cutout of b: an edge
// of it off the board, or a cutout's middle inside it; where into at.
static int fill_off(const struct pcb *b, const struct pg_set *s, double at[2])
{
	int off = 0;

	for (size_t r = 0; !off && r < s->n; r++) {
		double *xy = pg_ring_xy(&s->r[r]);

		for (size_t k = 0; !off && k < s->r[r].n; k++) {
			off = pcb_edge_dist(b, 0, &xy[2 * k], 0, at) < -SLACK;
		}
		free(xy);
	}
	for (size_t c = 0; !off && c < b->ncut; c++) {
		at[0] = (b->cut[c][0] + b->cut[c][2]) / 2;
		at[1] = (b->cut[c][1] + b->cut[c][3]) / 2;
		off = pg_piece_at(s, at[0], at[1]) >= 0;
	}
	return off;
}

// Tells the fill s, fill i of part q, past the outline or in a cutout
// (fill_off); of a part overedge, cut at the outline, only as a mark
// (overedge_marks).
static void fill_edge(struct check *ck, size_t q, size_t i,
		      const struct pg_set *s)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];
	double at[2] = { 0, 0 };

	if (!b->part[q].overedge && fill_off(b, s, at)) {
		fault(ck, "silk", b->part[q].line, at[0], at[1],
		      "%s is off the board", fill_name(&b->part[q], i, nm));
	}
}

// Tells the fill s, fill i of part q, within rule silkgap of a mask
// opening or an unplated hole of its side, as ink_on_pads a stroke.
static void fill_on_pads(struct check *ck, size_t q, size_t i,
			 const struct pg_set *s)
{
	const struct pcb *b = &ck->b;
	int bottom = b->part[q].bottom;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t j = 0; j < ck->cu.nit; j++) {
		struct pcb_item x = ck->cu.it[j];
		struct pcb_end e = { x.part, x.pad };
		double o[4];
		double at[2];
		double g = 0;

		if (x.kind != PCB_PAD || !pcb_opening(b, e, bottom, o)) {
			continue;
		}
		x = pcb_opening_item(b, &x);
		g = fill_gap(s, NULL, &x, (o[0] + o[2]) / 2, (o[1] + o[3]) / 2,
			     at, b->silkgap);
		if (g < b->silkgap - SLACK) {
			ck->with = x.line;
			fault(ck, "silk", b->part[q].line, at[0], at[1],
			      "%s comes within rule silkgap %.3f of the mask "
			      "opening of %s",
			      fill_name(&b->part[q], i, n1), b->silkgap,
			      item_name(ck, j, n2));
			ck->with = 0;
		}
	}
	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *p = &b->part[o];

		for (size_t k = 0; p->placed && k < p->fp->nnpth; k++) {
			struct pcb_disk h;
			struct pcb_item x;
			double at[2];

			pcb_npth_at(p, k, &h);
			memset(&x, 0, sizeof x);
			x.ax = x.bx = h.x;
			x.ay = x.by = h.y;
			x.r = h.r;
			if (fill_gap(s, NULL, &x, h.x, h.y, at, b->silkgap) <
			    b->silkgap - SLACK) {
				ck->with = p->line;
				fault(ck, "silk", b->part[q].line, at[0], at[1],
				      "%s comes within rule silkgap %.3f of the "
				      "unplated hole of %s (%s)",
				      fill_name(&b->part[q], i, n1), b->silkgap,
				      p->name, pcb_ref(p));
				ck->with = 0;
			}
		}
	}
}

// Tells a designator or a text of the side of the fill s, fill i of
// part q, whose ink overlaps it.
static void fill_under_text(struct check *ck, size_t q, size_t i,
			    const struct pg_set *s,
			    const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t j = 0; j < ss->n; j++) {
		const struct pcb_stroke *t = &ss->s[j];
		struct pcb_item x;
		double at[2];

		if (!t->ref || t->bottom != b->part[q].bottom) {
			continue;
		}
		memset(&x, 0, sizeof x);
		x.ax = t->x0;
		x.ay = t->y0;
		x.bx = t->x1;
		x.by = t->y1;
		x.r = fmax((t->w / 2) - INK, 0);
		if (fill_gap(s, NULL, &x, t->x0, t->y0, at, PCB_TOUCH) <=
		    PCB_TOUCH) {
			ck->with = b->part[q].line;
			fault(ck, "silk", t->line, at[0], at[1],
			      "%s overlaps %s (line %d)", ink_name(ck, t, n1),
			      fill_name(&b->part[q], i, n2), b->part[q].line);
			ck->with = 0;
		}
	}
}

// Tells the fill s, fill i of part q, where it is narrower than rule
// silkwidth: of what a disk that wide inside it does not cover
// (pg_open), the longest part longer than twice the rule's width.
static void fill_width(struct check *ck, size_t q, size_t i,
		       const struct pg_set *s)
{
	const struct pcb_part *p = &ck->b.part[q];
	double w = ck->b.silkwidth;
	double best = 0;
	double wide = 0;
	double at[2] = { 0, 0 };
	char nm[NAME_LEN];
	struct pg_set open;
	struct pg_set thin;

	if (!(w > 2 * PG_CHORD)) {
		return;
	}
	// pg_open takes off up to PG_CHORD more than the disk would.
	open = pg_open(s, (w / 2) - PG_CHORD);
	thin = pg_op(s, &open, PG_DIFF);
	for (size_t k = 0; k < thin.n; k++) {
		const struct pg_ring *g = &thin.r[k];
		double *xy = NULL;
		double len = 0;
		double twice = 0;
		double most = -1;
		double mid[2] = { 0, 0 };

		if (g->hole) {
			continue;
		}
		xy = pg_ring_xy(g);
		for (size_t j = 0; j < g->n; j++) {
			const double *u = &xy[2 * j];
			double e = hypot(u[2] - u[0], u[3] - u[1]);

			len += e;
			twice += (u[0] * u[3]) - (u[2] * u[1]);
			if (e > most) {
				most = e;
				mid[0] = (u[0] + u[2]) / 2;
				mid[1] = (u[1] + u[3]) / 2;
			}
		}
		free(xy);
		if (len <= 2 * w || fabs(twice) / len < PG_CHORD ||
		    len <= best) {
			continue;
		}
		best = len;
		wide = fabs(twice) / len;
		at[0] = mid[0];
		at[1] = mid[1];
	}
	pg_free(&open);
	pg_free(&thin);
	if (best > 0) {
		fault(ck, "silk", p->line, at[0], at[1],
		      "%s is about %.3f mm wide for %.3f mm, under rule "
		      "silkwidth %.3f",
		      fill_name(p, i, nm), wide, best / 2, w);
	}
}

// Tells the faults of the silkscreen's fills (pcbfp(5), silk fill): off
// the board (fill_edge), within rule silkgap of a mask
// opening or an unplated hole, under a designator or a text, narrower
// than rule silkwidth.
static void fills(struct check *ck, const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t i = 0; p->placed && i < p->fp->nfill; i++) {
			struct pg_set s = pcb_fill_set(p, i);

			fill_edge(ck, q, i, &s);
			fill_on_pads(ck, q, i, &s);
			fill_under_text(ck, q, i, &s, ss);
			fill_width(ck, q, i, &s);
			pg_free(&s);
		}
	}
}

// Warns of each character of text t, of the thing named what, of line,
// that the font draws as ? (stroke_missing): not a fault.
static void glyph_warn(struct check *ck, int line, const char *what,
		       const char *t)
{
	char lack[NAME_LEN];
	size_t at = 0;

	while (shown(ck, line) && stroke_missing(t, &at, lack, sizeof lack)) {
		printf("%s%s:%d: warning: %s has %s; drawn as ?\n",
		       ck->kinds ? "warning " : "", ck->b.file, line, what,
		       lack);
		ck->warned = 1;
	}
}

// Warns of each designator drawn, by the line of the netlist statement,
// and each text statement, by its line, with a character the font
// draws as ?.
static void glyphs(struct check *ck, const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;
	char what[NAME_LEN];

	for (size_t i = 0; i < ss->nt; i++) {
		const struct pcb_part *p = &b->part[ss->t[i].part];

		(void)snprintf(what, sizeof what, "the designator of %s",
			       p->name);
		glyph_warn(ck, b->netline, what, ss->t[i].text);
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		(void)snprintf(what, sizeof what, "the text %s",
			       b->label[i].text);
		glyph_warn(ck, b->label[i].line, what, b->label[i].text);
	}
}

// Tells the silkscreen's faults: thin lines, low text, ink on pads, a
// text over other ink, ink off the board (a warning of the silk of a
// part overedge); its fills' (fills); and warns of texts drawn with ?
// (glyphs).
static void silk(struct check *ck)
{
	const struct pcb *b = &ck->b;
	struct pcb_strokes ss = pcb_silk(b);
	struct ink_near in;
	struct grid sg;
	double *box = pcb_alloc((4 * ss.n + 4) * sizeof *box);
	double wide = 0;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	ink_near_make(ck, &in);
	for (size_t i = 0; i < ss.n; i++) {
		const struct pcb_stroke *s = &ss.s[i];

		box[4 * i] = fmin(s->x0, s->x1);
		box[(4 * i) + 1] = fmin(s->y0, s->y1);
		box[(4 * i) + 2] = fmax(s->x0, s->x1);
		box[(4 * i) + 3] = fmax(s->y0, s->y1);
		wide = fmax(wide, s->w);
	}
	grid_make(&sg, box, NULL, ss.n);
	free(box);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		double h = p->refsize > 0 ? p->refsize : b->refsize;

		if (p->placed && p->refmode != 2 && h < b->silktext - SLACK) {
			fault(ck, "silk", p->refline ? p->refline : p->line,
			      p->refmode ? p->refx : p->x,
			      p->refmode ? p->refy : p->y,
			      "the designator of %s (%s) is %.3f mm high, under "
			      "rule silktext %.3f",
			      p->name, pcb_ref(p), h, b->silktext);
		}
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		if (b->label[i].size < b->silktext - SLACK) {
			fault(ck, "silk", b->label[i].line, b->label[i].x,
			      b->label[i].y,
			      "the text is %.3f mm high, under rule silktext "
			      "%.3f",
			      b->label[i].size, b->silktext);
		}
	}
	for (size_t i = 0; i < ss.n; i++) {
		const struct pcb_stroke *s = &ss.s[i];
		const double e[4] = { s->x0, s->y0, s->x1, s->y1 };
		double at[2];
		// The silk of a part overedge, not its designator: cut at the
		// outline, its marks told by overedge_marks.
		int over = !s->ref && s->part < b->npart &&
			   b->part[s->part].overedge;

		if (!s->ref && s->w < b->silkwidth - SLACK) {
			fault(ck, "silk", s->line, s->x0, s->y0,
			      "%s is %.3f mm wide, under rule silkwidth %.3f",
			      ink_name(ck, s, n1), s->w, b->silkwidth);
		}
		int off = !over &&
			  pcb_edge_dist(b, 0, e, s->w / 2, at) < -SLACK;

		if (off) {
			fault(ck, "silk", s->line, at[0], at[1],
			      "%s is off the board", ink_name(ck, s, n1));
		}
		ink_on_pads(ck, &in, s);
		// The strokes whose lines' boxes are not apart from this
		// one's by more than the widest two inked, and some more.
		sg.ngot = 0;
		if (s->ref) {
			grid_near(&sg,
				  (const double[4]){ fmin(s->x0, s->x1),
						     fmin(s->y0, s->y1),
						     fmax(s->x0, s->x1),
						     fmax(s->y0, s->y1) },
				  fmax((s->w + wide) / 2, 0) + 1e-3);
		}
		for (size_t m = 0; m < sg.ngot; m++) {
			size_t j = sg.got[m];
			const struct pcb_stroke *t = &ss.s[j];
			const double a0[2] = { s->x0, s->y0 };
			const double a1[2] = { s->x1, s->y1 };
			const double c0[2] = { t->x0, t->y0 };
			const double c1[2] = { t->x1, t->y1 };
			const double sb[4] = { fmin(a0[0], a1[0]),
					       fmin(a0[1], a1[1]),
					       fmax(a0[0], a1[0]),
					       fmax(a0[1], a1[1]) };
			const double tb[4] = { fmin(c0[0], c1[0]),
					       fmin(c0[1], c1[1]),
					       fmax(c0[0], c1[0]),
					       fmax(c0[1], c1[1]) };

			if (t->bottom != s->bottom || one_thing(s, t) ||
			    (t->ref && j < i) ||
			    boxes_apart(sb, tb, ((s->w + t->w) / 2) - INK)) {
				continue;
			}
			if (pcb_seg_seg(a0, a1, c0, c1, at) <
			    ((s->w + t->w) / 2) - INK) {
				ck->with = t->line;
				fault(ck, "silk", s->line, at[0], at[1],
				      "%s overlaps %s (line %d)",
				      ink_name(ck, s, n1), ink_name(ck, t, n2),
				      t->line);
				ck->with = 0;
			}
		}
	}
	ink_near_free(&in);
	grid_free(&sg);
	fills(ck, &ss);
	glyphs(ck, &ss);
	pcb_free_silk(&ss);
}

// ---- Decoupling (pcb(5), Decoupling)

// Prints a note of line at (x, y).
static void note(const struct check *ck, int line, double x, double y,
		 const char *fmt, ...)
{
	char msg[MSG_LEN];
	va_list ap;

	if (!shown(ck, line)) {
		return;
	}
	va_start(ap, fmt);
	(void)vsnprintf(msg, sizeof msg, fmt, ap);
	va_end(ap);
	printf("%s%s:%d: note: %s at %.3f %.3f\n", ck->kinds ? "note " : "",
	       ck->b.file, line, msg, x, y);
}

// The copper of a net as a graph: its track points, pads' middles and
// vias' middles, and the runs between them.
struct graph {
	double *xy;
	int *layer;
	size_t *item; // The pad or via of each node, nit for a track point.
	size_t n;
	size_t (*edge)[2];
	double *elen;
	size_t ne;
};

static size_t node(struct graph *g, double x, double y, int l, size_t it)
{
	g->xy = pcb_grow(g->xy, (2 * g->n) + 1, sizeof *g->xy);
	g->layer = pcb_grow(g->layer, g->n, sizeof *g->layer);
	g->item = pcb_grow(g->item, g->n, sizeof *g->item);
	g->xy[2 * g->n] = x;
	g->xy[(2 * g->n) + 1] = y;
	g->layer[g->n] = l;
	g->item[g->n] = it;
	return g->n++;
}

static void edge(struct graph *g, size_t a, size_t c)
{
	g->edge = pcb_grow((void *)g->edge, g->ne, sizeof *g->edge);
	g->elen = pcb_grow(g->elen, g->ne, sizeof *g->elen);
	g->edge[g->ne][0] = a;
	g->edge[g->ne][1] = c;
	g->elen[g->ne++] = hypot(g->xy[2 * a] - g->xy[2 * c],
				 g->xy[(2 * a) + 1] - g->xy[(2 * c) + 1]);
}

static void free_graph(struct graph *g)
{
	free(g->xy);
	free(g->layer);
	free(g->item);
	free((void *)g->edge);
	free(g->elen);
	memset(g, 0, sizeof *g);
}

// The parameters along segments, for the sort of the nodes on one.
static const double *along;

static int by_along(const void *lhs, const void *rhs)
{
	double a = along[*(const size_t *)lhs];
	double c = along[*(const size_t *)rhs];

	return (a > c) - (a < c);
}

// The graph of the copper of net n, pours aside: each segment of a
// track runs through the nodes on it (within its half width of its
// line, on its layer), in turn; a pad's middle joins each track point
// in its copper, a via's each track point on it.
static void net_graph(const struct check *ck, int n, struct graph *g)
{
	size_t first = 0;
	double *t = NULL;
	size_t *on = NULL;

	memset(g, 0, sizeof *g);
	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *x = &ck->cu.it[i];

		if (x->net == n && x->kind != PCB_SEG) {
			(void)node(g, (x->ax + x->bx) / 2, (x->ay + x->by) / 2,
				   x->layer, i);
		}
	}
	first = g->n;
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *r = &ck->b.track_[i];

		for (size_t j = 0; r->net == n && j < r->n; j++) {
			(void)node(g, r->xy[2 * j], r->xy[(2 * j) + 1],
				   r->layer, ck->cu.nit);
		}
	}
	t = pcb_alloc((g->n + 1) * sizeof *t);
	on = pcb_alloc((g->n + 1) * sizeof *on);
	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *x = &ck->cu.it[i];
		const double a[2] = { x->ax, x->ay };
		const double c[2] = { x->bx, x->by };
		double l2 = ((x->bx - x->ax) * (x->bx - x->ax)) +
			    ((x->by - x->ay) * (x->by - x->ay));
		size_t m = 0;

		if (x->net != n || x->kind != PCB_SEG) {
			continue;
		}
		for (size_t k = 0; k < g->n; k++) {
			const double p[2] = { g->xy[2 * k],
					      g->xy[(2 * k) + 1] };
			double at[2];

			if ((g->layer[k] >= 0 && g->layer[k] != x->layer) ||
			    pcb_seg_dist(p, a, c, at) > x->r + PCB_TOUCH) {
				continue;
			}
			t[k] = l2 > 0 ? (((p[0] - a[0]) * (c[0] - a[0])) +
					 ((p[1] - a[1]) * (c[1] - a[1]))) /
						l2 :
					0;
			on[m++] = k;
		}
		along = t;
		qsort(on, m, sizeof *on, by_along);
		for (size_t k = 1; k < m; k++) {
			edge(g, on[k - 1], on[k]);
		}
	}
	for (size_t k = 0; k < first; k++) {
		const struct pcb_item *x = &ck->cu.it[g->item[k]];

		for (size_t j = first; j < g->n; j++) {
			if ((x->layer < 0 || x->layer == g->layer[j]) &&
			    pcb_disk_gap(x, g->xy[2 * j], g->xy[(2 * j) + 1],
					 0) <= PCB_TOUCH) {
				edge(g, k, j);
			}
		}
	}
	free(t);
	free(on);
}

// The node of item i in graph g, or g->n.
static size_t node_of(const struct graph *g, size_t i)
{
	for (size_t k = 0; k < g->n; k++) {
		if (g->item[k] == i) {
			return k;
		}
	}
	return g->n;
}

// The shortest copper of graph g from node src: to node dst, its length
// (-1 for none); with dst g->n, to the nearest pad of another part than
// the item of src, its node into *dst (g->n for none).
static double shortest(const struct check *ck, const struct graph *g,
		       size_t src, size_t *dst)
{
	double *d = pcb_alloc((g->n + 1) * sizeof *d);
	char *done = pcb_alloc(g->n + 1);
	double len = -1;
	size_t part = ck->cu.it[g->item[src]].part;
	size_t goal = *dst;

	for (size_t k = 0; k < g->n; k++) {
		d[k] = HUGE_VAL;
		done[k] = 0;
	}
	d[src] = 0;
	*dst = g->n;
	for (;;) {
		size_t u = g->n;

		for (size_t k = 0; k < g->n; k++) {
			if (!done[k] && d[k] < HUGE_VAL &&
			    (u == g->n || d[k] < d[u])) {
				u = k;
			}
		}
		if (u == g->n) {
			break;
		}
		done[u] = 1;
		if (goal < g->n ?
			    u == goal :
			    u != src && g->item[u] < ck->cu.nit &&
				    ck->cu.it[g->item[u]].kind == PCB_PAD &&
				    ck->cu.it[g->item[u]].part != part) {
			len = d[u];
			*dst = u;
			break;
		}
		for (size_t e = 0; e < g->ne; e++) {
			size_t v = g->edge[e][0] == u ? g->edge[e][1] :
				   g->edge[e][1] == u ? g->edge[e][0] :
							g->n;

			if (v < g->n && d[u] + g->elen[e] < d[v]) {
				d[v] = d[u] + g->elen[e];
			}
		}
	}
	free(d);
	free(done);
	return len;
}

// The node of the union of the kept piece of a pour of net n holding the
// middle of pad item i on its layer, or nnode for none.
static size_t pour_piece(const struct check *ck, int n, size_t i)
{
	const struct pcb_item *x = &ck->cu.it[i];

	for (size_t r = 0; r < ck->b.npour; r++) {
		const struct pcb_pour *o = &ck->b.pour[r];
		long p = 0;

		if (o->net != n || (x->layer >= 0 && x->layer != o->layer)) {
			continue;
		}
		p = pg_piece_at(&ck->cu.pours[r].cut, (x->ax + x->bx) / 2,
				(x->ay + x->by) / 2);
		if (p >= 0 && ck->cu.pours[r].kept[p]) {
			return pcb_find(&ck->cu, ck->cu.pbase[r] + (size_t)p);
		}
	}
	return ck->cu.nnode;
}

// Whether net n has a pour.
static int has_pour(const struct pcb *b, int n)
{
	for (size_t r = 0; r < b->npour; r++) {
		if (b->pour[r].net == n) {
			return 1;
		}
	}
	return 0;
}

// Whether part q is a series part on the supply of dc: of two pads, one
// on its supply and the other on neither net of the capacitor (a bead,
// a resistor).
static int in_series(const struct pcb *b, const struct pcb_decoupling *dc,
		     size_t q)
{
	int g = pcb_net_of(b, dc->part, 1 - dc->pad);
	int n0 = 0;
	int n1 = 0;

	if (b->part[q].fp->npad != 2) {
		return 0;
	}
	n0 = pcb_net_of(b, q, 0);
	n1 = pcb_net_of(b, q, 1);
	return (n0 == dc->net && n1 != g && n1 != dc->net) ||
	       (n1 == dc->net && n0 != g && n0 != dc->net);
}

// Tells each decoupling capacitor (is_decap) whose supply pad reaches
// the pin it decouples by more copper than allowed, pad middle to pad
// middle, or only through a pour (but a capacitor on a pour of its net
// the pin is not on, the pour's; and of one pour piece, straight across
// it); notes one farther from its pin than its length, or whose copper
// from the pin reaches a series part first.
static void decaps(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char n1[NAME_LEN];
	char n2[NAME_LEN];

	for (size_t q = 0; q < b->npart; q++) {
		struct pcb_decoupling dc;
		struct graph g;
		size_t cap = 0;
		size_t src = 0;
		size_t dst = 0;
		size_t ca = 0;
		double len = -1;
		const struct pcb_item *x = NULL;
		const struct pcb_item *y = NULL;

		if (!pcb_is_decap(&ck->cu, q, 0, &dc)) {
			continue;
		}
		cap = ck->cu.padbase[q] + dc.pad;
		x = &ck->cu.it[cap];
		y = &ck->cu.it[dc.pin];
		ck->with = y->line;
		net_graph(ck, dc.net, &g);
		src = node_of(&g, cap);
		dst = node_of(&g, dc.pin);
		if (src < g.n && dst < g.n) {
			len = shortest(ck, &g, src, &dst);
		}
		ca = pour_piece(ck, dc.net, cap);
		if (ca < ck->cu.nnode && ca != pour_piece(ck, dc.net, dc.pin)) {
			free_graph(&g);
			continue;
		}
		if (ca < ck->cu.nnode) {
			double s =
				hypot(((x->ax + x->bx) - (y->ax + y->bx)) / 2,
				      ((x->ay + x->by) - (y->ay + y->by)) / 2);

			len = len < 0 ? s : fmin(len, s);
		}
		(void)item_name(ck, cap, n1);
		(void)item_name(ck, dc.pin, n2);
		if (len < 0 || len > dc.most + SLACK) {
			char over[NAME_LEN];

			if (dc.line) {
				(void)snprintf(over, sizeof over,
					       "line %d (decap) %.2f", dc.line,
					       dc.most);
			} else {
				(void)snprintf(over, sizeof over,
					       "rule decap %.2f", dc.most);
			}
			if (len >= 0) {
				fault(ck, "decap", x->line, x->ax, x->ay,
				      "%s decouples %s by %.2f mm of copper, "
				      "over %s",
				      n1, n2, len, over);
			} else {
				fault(ck, "decap", x->line, x->ax, x->ay,
				      "%s decouples %s, but %s", n1, n2,
				      has_pour(b, dc.net) ?
					      "reaches it only through a pour" :
					      "no track joins them");
			}
			free_graph(&g);
			continue;
		}
		if (dc.far > dc.len) {
			note(ck, x->line, x->ax, x->ay,
			     "%s decouples %s from %.1f mm away", n1, n2,
			     dc.far);
		}
		dst = g.n;
		src = node_of(&g, dc.pin);
		if (src < g.n && shortest(ck, &g, src, &dst) >= 0 &&
		    ck->cu.it[g.item[dst]].part != q &&
		    in_series(b, &dc, ck->cu.it[g.item[dst]].part)) {
			char n3[NAME_LEN];

			note(ck, x->line, x->ax, x->ay,
			     "%s decouples %s, but %s comes before it", n1, n2,
			     item_name(ck, g.item[dst], n3));
		}
		free_graph(&g);
	}
	ck->with = 0;
}

// ---- The shape of tracks (pcb(5), Shape)

static double degrees(double dx, double dy)
{
	return atan2(dy, dx) * 180 / 3.14159265358979323846;
}

// Tells msg of a track of line at point p: a fault, but a note of the
// join of a decoupling capacitor to its pin.
static void shape_told(struct check *ck, int line, int dj, const double p[2],
		       const char *msg)
{
	if (dj) {
		note(ck, line, p[0], p[1],
		     "%s: the join of a decoupling capacitor to its pin", msg);
	} else {
		fault(ck, "shape", line, p[0], p[1], "%s", msg);
	}
}

// The joins of decoupling capacitors to their pins: the pad items, two
// a join, into *j; returns how many.
static size_t decap_joins(const struct check *ck, size_t (**j)[2])
{
	size_t n = 0;

	*j = NULL;
	for (size_t q = 0; q < ck->b.npart; q++) {
		struct pcb_decoupling dc;

		if (pcb_is_decap(&ck->cu, q, 1, &dc)) {
			*j = pcb_grow((void *)*j, n, sizeof **j);
			(*j)[n][0] = ck->cu.padbase[q] + dc.pad;
			(*j)[n++][1] = dc.pin;
		}
	}
	return n;
}

// Whether track t joins the two pads of one of the n joins j.
static int is_join(const struct check *ck, const struct pcb_track *t,
		   size_t (*j)[2], size_t n)
{
	const double *q = &t->xy[(2 * t->n) - 2];
	size_t a = 0;
	size_t c = 0;

	if (!pcb_pad_at(&ck->cu, t->net, t->layer, t->xy[0], t->xy[1], &a) ||
	    !pcb_pad_at(&ck->cu, t->net, t->layer, q[0], q[1], &c)) {
		return 0;
	}
	for (size_t k = 0; k < n; k++) {
		if ((j[k][0] == a && j[k][1] == c) ||
		    (j[k][0] == c && j[k][1] == a)) {
			return 1;
		}
	}
	return 0;
}

// Notes track t turning at p, past by past mm the edge of pad item
// at (named nm), if p lies in the pad's mask opening on the track's
// layer, an outer one; returns whether it noted it.
static int turn_in_opening(struct check *ck, const struct pcb_track *t,
			   size_t at, const double p[2], double past,
			   const char *nm)
{
	const struct pcb_item *x = &ck->cu.it[at];
	struct pcb_end e = { x->part, x->pad };
	int bottom = t->layer != 0;
	double box[4];
	struct pcb_item o;

	if ((bottom && t->layer != (int)ck->b.nlayer - 1) ||
	    !pcb_opening(&ck->b, e, bottom, box)) {
		return 0;
	}
	o = pcb_opening_item(&ck->b, x);
	if (pcb_disk_gap(&o, p[0], p[1], 0) > SLACK) {
		return 0;
	}
	note(ck, t->line, p[0], p[1],
	     "a track of %s turns %.3f mm past the edge of %s, inside its "
	     "mask opening (%.3f)",
	     ck->b.net[t->net].name, past, nm,
	     ck->b.part[x->part].fp->pad[x->pad].mask);
	return 1;
}

// Tells end e (0 its first point, 1 its last) of track i if it leaves
// the pad of its net it ends in a way it may not (a fault), or notes
// it turning past the pad's edge inside its mask opening; the index of
// the run that crosses the pad's edge into *cross (0 for none).
// Returns whether it told it.
static int exit_square(struct check *ck, size_t i, int e, int dj, size_t *cross)
{
	const struct pcb_track *t = &ck->b.track_[i];
	size_t at = 0;
	double p[2];
	double d[2];
	char nm[NAME_LEN];
	char msg[MSG_LEN];
	int k = pcb_exit(&ck->cu, t, e, &at, cross, p, d);

	if (k == PCB_EXIT_OK) {
		return 0;
	}
	(void)item_name(ck, at, nm);
	if (k == PCB_EXIT_AXIS) {
		static const char *const ways[2][4] = {
			{ "", "0 or 180", "90 or 270", "a multiple of 45" },
			{ "", "45 or 225", "135 or 315", "a multiple of 45" }
		};
		struct pcb_spot s = pcb_spot_of(&ck->cu, at);

		(void)snprintf(msg, sizeof msg,
			       "a track of %s leaves %s at %.1f degrees, not "
			       "at %s degrees",
			       ck->b.net[t->net].name, nm, degrees(d[0], d[1]),
			       ways[s.diag][pcb_exit_axes(&s, t->w, p)]);
	} else {
		return turn_in_opening(ck, t, at, p, d[0], nm);
	}
	shape_told(ck, t->line, dj, p, msg);
	return 1;
}

// Tells the shape of each track (pcb(5), Shape): a run askew, a track
// leaving a pad a way it may not (faults); a turn in a pad's mask
// opening, a turn at an acute angle, a short run, a jog, and a right
// angle a cut at 45 degrees would fit (notes).
static void shapes(struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t(*jn)[2] = NULL;
	size_t njn = decap_joins(ck, &jn);

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const char *net = b->net[t->net].name;
		size_t cross[2] = { 0, 0 };
		int bad[2] = { 0, 0 };
		int dj = is_join(ck, t, jn, njn);

		if (pcb_bridge(&ck->cu, t)) {
			continue;
		}
		for (int e = 0; e < 2; e++) {
			bad[e] = exit_square(ck, i, e, dj, &cross[e]);
		}
		for (size_t j = 1; j < t->n; j++) {
			const double *a = &t->xy[(2 * j) - 2];
			double dx = a[2] - a[0];
			double dy = a[3] - a[1];
			double len = hypot(dx, dy);
			double m[2];
			int inside =
				pcb_in_pad_or_via(&ck->cu, t, a[0], a[1]) &&
				pcb_in_pad_or_via(&ck->cu, t, a[2], a[3]);

			if (!pcb_square_run(dx, dy) &&
			    !(bad[0] && cross[0] == j) &&
			    !(bad[1] && cross[1] == j)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "a track of %s runs askew, at "
					       "%.1f degrees",
					       net, degrees(dx, dy));
				shape_told(ck, t->line, dj, a, msg);
			}
			if (len < PCB_SHORT_RUN - SLACK && !inside) {
				note(ck, t->line, a[0], a[1],
				     "a track of %s has a run %.3f mm long",
				     net, len);
			} else if (pcb_jog_noted(&ck->cu, i, j, m)) {
				note(ck, t->line, a[0], a[1],
				     "a track of %s jogs, a run %.3f mm long "
				     "under its width %.3f, where a way round "
				     "it fits",
				     net, len, t->w);
			}
		}
		for (size_t k = 1; k + 1 < t->n; k++) {
			const double *a = &t->xy[(2 * k) - 2];
			double ux = a[2] - a[0];
			double uy = a[3] - a[1];
			double vx = a[4] - a[2];
			double vy = a[5] - a[3];
			double lu = hypot(ux, uy);
			double lv = hypot(vx, vy);
			double dot =
				lu > 0 && lv > 0 ?
					((ux * vx) + (uy * vy)) / (lu * lv) :
					1;

			if (pcb_in_pad_or_via(&ck->cu, t, a[2], a[3])) {
				continue;
			}
			if (dot < -PCB_SQUARE) {
				note(ck, t->line, a[2], a[3],
				     "a track of %s turns at an acute angle, "
				     "its runs meeting at %.1f degrees: an "
				     "acid trap",
				     net,
				     180 - (acos(fmax(dot, -1)) * 180 /
					    3.14159265358979323846));
			} else if (pcb_cut_noted(&ck->cu, i, k)) {
				note(ck, t->line, a[2], a[3],
				     "a track of %s turns at a right angle "
				     "where a cut at 45 degrees fits",
				     net);
			}
		}
	}
	free((void *)jn);
}

// ---- Test points, rails and the heat of soldering

#define TESTPOINT "testpoint" // The symbol of a test point,
#define TP_REF "TP" // and the designators of test points begin so.

// Whether part p is a test point: of the symbol testpoint, or of one
// pad and a designator beginning TP.
static int testpoint(const struct pcb_part *p)
{
	return !strcmp(p->type, TESTPOINT) ||
	       (p->fp->npad == 1 &&
		!strncmp(pcb_ref(p), TP_REF, strlen(TP_REF)));
}

// Whether part p is flat, no obstacle to a probe: a test point, or of
// contact pads alone (no paste, no hole: a fiducial).
static int flat(const struct pcb_part *p)
{
	if (testpoint(p)) {
		return 1;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (!p->fp->pad[k].nopaste || p->fp->pad[k].hole) {
			return 0;
		}
	}
	return 1;
}

// Tells test point q, probed from its own side, if its pad lies under
// the courtyard of part o of that side, or nearer it than rule probe.
static void probe_room(struct check *ck, size_t q, size_t o)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[q];
	const struct pcb_part *op = &b->part[o];
	char nm[NAME_LEN];

	ck->with = op->line;
	for (size_t k = 0; k < p->fp->npad; k++) {
		const struct pcb_item *x = &ck->cu.it[ck->cu.padbase[q] + k];
		const double mid[2] = { (x->ax + x->bx) / 2,
					(x->ay + x->by) / 2 };
		double g = HUGE_VAL;
		int under = 0;

		for (size_t i = 0; i < pcb_ncourt(op); i++) {
			struct fp_court a = pcb_court_piece(op, i);
			struct pcb_item y;
			double at[2];

			struct pcb_pt m =
				a.diag ? pcb_unturn(a.v, mid[0], mid[1]) :
					 (struct pcb_pt){ mid[0], mid[1] };

			memset(&y, 0, sizeof y);
			y.rect = !a.round;
			y.diag = a.diag && !a.round;
			y.ax = a.v[0];
			y.ay = a.v[1];
			y.bx = a.round ? a.v[0] : a.v[2];
			y.by = a.round ? a.v[1] : a.v[3];
			y.r = a.round ? a.v[2] : 0;
			memcpy(y.box, a.v, sizeof y.box);
			g = fmin(g, pcb_gap(x, &y, at));
			under = under ||
				(a.round ?
					 hypot(mid[0] - a.v[0],
					       mid[1] - a.v[1]) < a.v[2] :
					 m.x > a.v[0] && m.x < a.v[2] &&
						 m.y > a.v[1] && m.y < a.v[3]);
		}
		(void)item_name(ck, ck->cu.padbase[q] + k, nm);
		if (under) {
			fault(ck, "probe", p->line, mid[0], mid[1],
			      "test point %s lies under the courtyard of %s "
			      "(%s): no probe reaches it",
			      nm, op->name, pcb_ref(op));
			break;
		}
		if (g < b->probe - SLACK) {
			fault(ck, "probe", p->line, mid[0], mid[1],
			      "the courtyard of %s (%s) comes %.2f mm from test "
			      "point %s, under rule probe %.2f",
			      op->name, pcb_ref(op), g, nm, b->probe);
			break;
		}
	}
	ck->with = 0;
}

// Tells each test point, probed from the side it stands on, with a part
// of that side not flat over it or nearer than rule probe.
static void probes(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed || !testpoint(p)) {
			continue;
		}
		for (size_t o = 0; o < b->npart; o++) {
			const struct pcb_part *op = &b->part[o];

			if (o != q && op->placed && op->bottom == p->bottom &&
			    !op->fp->nocourt && !flat(op)) {
				probe_room(ck, q, o);
			}
		}
	}
}

#define PROBE_GRID 1.0 // The step of the grid the board is sampled on.

// Notes the point of the board, sampled on a grid of PROBE_GRID mm
// within the outline and out of the cutouts, farthest from every pad
// middle of a test point on a ground, if farther than rule gndprobe;
// or, of a board with a test point, that none is on a ground.
static void ground_probes(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	double *xy = NULL;
	size_t n = 0;
	int any = 0;
	double worst = 0;
	double at[2] = { 0, 0 };

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		any |= p->placed && testpoint(p);
		for (size_t k = 0; p->placed && testpoint(p) && k < p->fp->npad;
		     k++) {
			const struct pcb_item *x =
				&ck->cu.it[ck->cu.padbase[q] + k];

			if (x->net >= 0 &&
			    strstr(b->net[x->net].name, PCB_GROUND)) {
				xy = pcb_grow(xy, 2 * n, sizeof *xy);
				xy = pcb_grow(xy, 2 * n + 1, sizeof *xy);
				xy[2 * n] = x->ax;
				xy[2 * n + 1] = x->ay;
				n++;
			}
		}
	}
	if (!n && any) {
		note(ck, b->netline, b->board[0], b->board[1],
		     "no test point is on a ground (rule gndprobe %.1f)",
		     b->gndprobe);
	}
	for (long j = 0;
	     n && b->board[1] + (double)j * PROBE_GRID <= b->board[3] + SLACK;
	     j++) {
		for (long i = 0; b->board[0] + (double)i * PROBE_GRID <=
				 b->board[2] + SLACK;
		     i++) {
			double x = b->board[0] + (double)i * PROBE_GRID;
			double y = b->board[1] + (double)j * PROBE_GRID;
			const double s[4] = { x, y, x, y };
			double d = HUGE_VAL;

			if (pcb_edge_dist(b, 0, s, 0, NULL) < 0) {
				continue;
			}
			for (size_t t = 0; t < n; t++) {
				d = fmin(d, hypot(x - xy[2 * t],
						  y - xy[2 * t + 1]));
			}
			if (d > worst) {
				worst = d;
				at[0] = x;
				at[1] = y;
			}
		}
	}
	free(xy);
	if (worst > b->gndprobe + SLACK) {
		note(ck, b->netline, at[0], at[1],
		     "the board is %.1f mm from the nearest test point on a "
		     "ground, over rule gndprobe %.1f",
		     worst, b->gndprobe);
	}
}

// The copper joining a pad: the widths of its tracks and spokes summed
// (w; HUGE_VAL where a pour or plane joins it solid), how many tracks
// and spokes.
struct join {
	double w;
	int tracks, spokes;
};

// The tracks of its net that leave pad item i (touch it, an end out of
// it) into j.
static void track_joins(const struct check *ck, size_t i, struct join *j)
{
	const struct pcb_item *x = &ck->cu.it[i];

	for (size_t k = 0; k < ck->cu.nit; k++) {
		const struct pcb_item *t = &ck->cu.it[k];
		double at[2];

		if (t->kind == PCB_SEG && t->net == x->net &&
		    pcb_same_layer(t, x) && pcb_gap(t, x, at) <= PCB_TOUCH &&
		    (pcb_disk_gap(x, t->ax, t->ay, 0) > PCB_TOUCH ||
		     pcb_disk_gap(x, t->bx, t->by, 0) > PCB_TOUCH)) {
			j->w += 2 * t->r;
			j->tracks++;
		}
	}
}

// The pours and planes of its net on its layer that join pad k of
// placed part q into j: each spoke that joins it as a track as wide, a
// solid join as more than any track.
static void pour_joins(const struct check *ck, size_t q, size_t k,
		       struct join *j)
{
	const struct pcb *b = &ck->b;
	const struct pcb_end e = { q, k };
	int n = pcb_net_of(b, q, k);

	for (size_t i = 0; n >= 0 && i < b->npour; i++) {
		const struct pcb_area *a = &ck->cu.pours[i];
		char *on = NULL;
		int got = 0;

		if (b->pour[i].net != n) {
			continue;
		}
		on = pcb_alloc(a->cut.npiece + 1);
		memset(on, 0, a->cut.npiece + 1);
		pcb_pad_pieces(b, &a->cut, b->pour[i].layer, e, on);
		for (size_t c = 0; !got && c < a->cut.npiece; c++) {
			got = on[c] && a->kept[c];
		}
		free(on);
		if (got && pcb_spoked(b, &b->pour[i], q, k)) {
			int m = pcb_spokes_joined(b, a, q, k);

			j->w += m * pcb_spoke_width(b, q, k);
			j->spokes += m;
		} else if (got) {
			j->w = HUGE_VAL;
		}
	}
}

// The copper joining pad k of placed part q (pcb(5), Decoupling).
static struct join joins(const struct check *ck, size_t q, size_t k)
{
	struct join j = { 0, 0, 0 };

	track_joins(ck, ck->cu.padbase[q] + k, &j);
	pour_joins(ck, q, k, &j);
	return j;
}

// Says join j into buf: how wide, of what.
static const char *join_said(const struct join *j, char *buf)
{
	if (isinf(j->w)) {
		(void)snprintf(buf, NAME_LEN, "a solid pour or plane");
	} else {
		(void)snprintf(buf, NAME_LEN,
			       "%.3f mm (%d track%s, %d spoke%s)", j->w,
			       j->tracks, j->tracks == 1 ? "" : "s", j->spokes,
			       j->spokes == 1 ? "" : "s");
	}
	return buf;
}

// Tells a small part of two pins heated unevenly: one pad on a net with
// a plane, the other on a net with none, the one joined by more copper
// than the other (joins), so the plane draws its heat.
static void heat(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < 2; k++) {
			size_t a = ck->cu.padbase[q] + k;
			size_t c = ck->cu.padbase[q] + 1 - k;
			struct join ja;
			struct join jc;
			char n1[NAME_LEN];
			char n2[NAME_LEN];
			char s1[NAME_LEN];
			char s2[NAME_LEN];

			if (!pcb_heat_pad(b, q, k)) {
				continue;
			}
			ja = joins(ck, q, k);
			jc = joins(ck, q, 1 - k);
			if (jc.w > 0 && ja.w > jc.w + SLACK) {
				fault(ck, "heat", p->line, ck->cu.it[a].ax,
				      ck->cu.it[a].ay,
				      "heated unevenly: %s joins its net, which "
				      "has a plane, by %s, %s by %s",
				      item_name(ck, a, n1), join_said(&ja, s1),
				      item_name(ck, c, n2), join_said(&jc, s2));
			}
		}
	}
}

// Notes each small part of two pins (each pad PCB_SMALL_PAD mm2 or
// less, no hole, no tie) whose pads are joined by unequal copper
// (joins), but one the heat rule faults (its pad on the plane's net
// joined by more); a pad joined by none aside, and two joined solid
// alike.
static void even_joins(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;
		struct join j[2];
		char n[2][NAME_LEN];
		char say[2][NAME_LEN];
		int small = f && f->npad == 2 && !f->ntie;

		for (size_t k = 0; small && k < 2; k++) {
			small = !f->pad[k].hole &&
				f->pad[k].w * f->pad[k].h <=
					PCB_SMALL_PAD + SLACK;
		}
		if (!p->placed || !small) {
			continue;
		}
		j[0] = joins(ck, q, 0);
		j[1] = joins(ck, q, 1);
		if (j[0].w > 0 && j[1].w > 0 &&
		    !(pcb_heat_pad(b, q, 0) && j[0].w > j[1].w) &&
		    !(pcb_heat_pad(b, q, 1) && j[1].w > j[0].w) &&
		    !(isinf(j[0].w) && isinf(j[1].w)) &&
		    fabs(j[0].w - j[1].w) > SLACK) {
			size_t a = ck->cu.padbase[q];

			note(ck, p->line, ck->cu.it[a].ax, ck->cu.it[a].ay,
			     "the copper joining %s is %s, joining %s %s: a "
			     "small part of two pins joined unevenly",
			     item_name(ck, a, n[0]), join_said(&j[0], say[0]),
			     item_name(ck, a + 1, n[1]),
			     join_said(&j[1], say[1]));
		}
	}
}

// The area of pad a, in mm2.
static double pad_area(const struct fp_pad *a)
{
	struct pcb_spot s = { 0, 0, a->w, a->h, 0, 0, a->shape, 0 };
	double r = a->shape == PAD_OVAL ? fmin(a->w, a->h) / 2 :
					  pcb_spot_corner(&s);

	return a->shape == PAD_CIRCLE ? M_PI * a->w * a->h / 4 :
					(a->w * a->h) - ((4 - M_PI) * r * r);
}

// Tells hot pad x of part q, of hotvias 0, that no pour or plane of
// its net on its layer joins solid, saying how it is joined instead.
static void sunk_pad(struct check *ck, size_t q, size_t x)
{
	const struct pcb_item *y = &ck->cu.it[x];
	struct join j = { 0, 0, 0 };
	char nm[NAME_LEN];

	pour_joins(ck, q, y->pad, &j);
	if (isinf(j.w)) {
		return;
	}
	fault(ck, "hot", ck->b.part[q].line, (y->ax + y->bx) / 2,
	      (y->ay + y->by) / 2,
	      "hot %s, of hotvias 0, is joined solid to no pour or plane of "
	      "its net on its layer: %s (sch(5))",
	      item_name(ck, x, nm),
	      j.spokes > 0 ? "one joins it by thermal spokes" :
			     "none joins it");
}

// Tells each part of hotvias (sch(5)) whose footprint has no hot pad,
// and each hot pin (pcbfp(5)) whose largest pad (not a hole) has fewer
// vias under it, vias of its net and plated holes of its pin or net
// whose middle lies in the pad, than its part's hotvias, or, of a part
// of none, than one for each whole square of rule hotpitch in its area,
// and at least one; of hotvias 0, a pad no pour or plane of its net on
// its layer joins solid (sunk_pad).
static void hot_pads(struct check *ck)
{
	const struct pcb *b = &ck->b;
	const double sq = b->hotpitch * b->hotpitch;
	char nm[NAME_LEN];

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;
		int hot = 0;

		for (size_t k = 0; f && k < f->npad; k++) {
			hot |= f->pad[k].hot;
		}
		if (f && p->hotvias >= 0 && !hot) {
			fault(ck, "hot", p->line, p->x, p->y,
			      "%s (%s) has hotvias %d, but its footprint %s has "
			      "no hot pad (sch(5))",
			      p->name, pcb_ref(p), p->hotvias, p->fpname);
		}
		for (size_t k = 0; p->placed && k < f->npad; k++) {
			const struct fp_pad *a = &f->pad[k];
			const struct pcb_item *x =
				&ck->cu.it[ck->cu.padbase[q] + k];
			double area = pad_area(a);
			size_t need = 1;
			size_t has = 0;
			int largest = a->hot && !a->hole;

			for (size_t m = 0; largest && m < f->npad; m++) {
				const struct fp_pad *c = &f->pad[m];

				largest = m == k || c->hole ||
					  strcmp(c->name, a->name) != 0 ||
					  pad_area(c) < area ||
					  (pad_area(c) == area && m > k);
			}
			if (!largest) {
				continue;
			}
			if (p->hotvias == 0) {
				sunk_pad(ck, q, ck->cu.padbase[q] + k);
				continue;
			}
			if (p->hotvias > 0) {
				need = (size_t)p->hotvias;
			} else if (sq > 0 && area / sq >= 2) {
				need = (size_t)floor((area / sq) + SLACK);
			}
			for (size_t i = 0; i < ck->cu.nit; i++) {
				const struct pcb_item *y = &ck->cu.it[i];
				int mine =
					y->kind == PCB_PAD && y->part == q &&
					!strcmp(f->pad[y->pad].name, a->name);

				if ((y->kind == PCB_VIA ||
				     (y->kind == PCB_PAD && y->drill > 0)) &&
				    (mine ||
				     (x->net >= 0 && y->net == x->net)) &&
				    pcb_disk_gap(x, (y->ax + y->bx) / 2,
						 (y->ay + y->by) / 2,
						 0) < PCB_TOUCH) {
					has++;
				}
			}
			if (has < need && p->hotvias > 0) {
				fault(ck, "hot", p->line, (x->ax + x->bx) / 2,
				      (x->ay + x->by) / 2,
				      "hot %s has %zu via%s under it, under the "
				      "%zu of its part's hotvias (sch(5))",
				      item_name(ck, ck->cu.padbase[q] + k, nm),
				      has, has == 1 ? "" : "s", need);
			} else if (has < need) {
				fault(ck, "hot", p->line, (x->ax + x->bx) / 2,
				      (x->ay + x->by) / 2,
				      "hot %s has %zu via%s under it, under the "
				      "%zu of rule hotpitch %.2f for its %.2f mm2",
				      item_name(ck, ck->cu.padbase[q] + k, nm),
				      has, has == 1 ? "" : "s", need,
				      b->hotpitch, area);
			}
		}
	}
}

// Tells each part mounted on its surface whose courtyard comes nearer
// than rule conngap to that of a through-hole connector of its side,
// but overlapping it (parts tells that).
static void connectors(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *j = &b->part[o];

		if (!j->placed || !pcb_th_connector(j)) {
			continue;
		}
		for (size_t q = 0; q < b->npart; q++) {
			const struct pcb_part *p = &b->part[q];
			double g = 0;
			double at[2];

			if (!p->placed || !pcb_smt(p) ||
			    !pcb_conngap_pair(b, q, o) ||
			    pcb_courts_meet(p, j, SLACK)) {
				continue;
			}
			g = pcb_courts_gap(p, j, at);
			if (g < b->conngap - SLACK) {
				ck->with = j->line;
				fault(ck, "connector", p->line, at[0], at[1],
				      "the courtyard of %s (%s) comes %.2f mm "
				      "from that of connector %s (%s, line %d), "
				      "under rule conngap %.2f",
				      p->name, pcb_ref(p), g, j->name,
				      pcb_ref(j), j->line, b->conngap);
				ck->with = 0;
			}
		}
	}
}

#define FIDUCIAL "fiducial" // The symbol of a fiducial.

// Tells each pad of a fiducial whose middle is nearer the edge, the
// outline or a cutout, than rule fidedge, and a board of fewer
// fiducials placed than rule fiducials.
static void fiducials(struct check *ck)
{
	const struct pcb *b = &ck->b;
	int n = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if (!p->placed || strcmp(p->type, FIDUCIAL) != 0) {
			continue;
		}
		n++;
		for (size_t k = 0; k < p->fp->npad; k++) {
			struct pcb_spot s;
			double at[2];
			double d;

			pcb_spot(b, p, k, &s);
			d = pcb_edge_dist(
				b, 0, (const double[4]){ s.x, s.y, s.x, s.y },
				0, at);
			if (d < b->fidedge - SLACK) {
				fault(ck, "fiducial", p->line, s.x, s.y,
				      "fiducial %s (%s) is %.2f mm from the "
				      "edge, under rule fidedge %.2f",
				      p->name, pcb_ref(p), d, b->fidedge);
			}
		}
	}
	if (n < b->fiducials) {
		fault(ck, "fiducial", b->netline, b->board[0], b->board[1],
		      "the board has %d fiducials, under rule fiducials %d", n,
		      b->fiducials);
	}
}

// Whether hole k of part p takes a lead: a plated hole, but a via of
// its footprint (pcb_pad_via), a screw's (keep K), a test point's
// (probes) and one of a footprint off the bill of materials (nothing
// mounted in it).
static int takes_lead(const struct pcb_part *p, size_t k)
{
	const struct fp_pad *a = &p->fp->pad[k];

	return a->hole && !(a->keep > 0) && !p->fp->nobom && !testpoint(p) &&
	       !pcb_pad_via(p, k);
}

// Whether hole a's land is of hole o's shape and size.
static int same_land(const struct fp_pad *a, const struct fp_pad *o)
{
	return a->shape == o->shape && fabs(a->w - o->w) <= SLACK &&
	       fabs(a->h - o->h) <= SLACK;
}

// Warns, at the line of part p, the first of its footprint told, if
// the footprint has two holes or more that take a lead, one of pin 1,
// no pin1 none record, and its copper does not mark pin 1: a hole of
// pin 1 not rect or rrect, or of another pin's land alike (pcbfp(5)).
static void pin1(struct check *ck, const struct pcb_part *p)
{
	const struct pcb *b = &ck->b;
	const struct fp *f = p->fp;
	const struct fp_pad *one = NULL; // A hole of pin 1 not (r)rect.
	const struct fp_pad *like = NULL; // Another pin's, as pin 1's.
	size_t nlead = 0;
	int has1 = 0;

	for (size_t k = 0; k < f->npad; k++) {
		const struct fp_pad *a = &f->pad[k];

		if (!takes_lead(p, k)) {
			continue;
		}
		nlead++;
		if (strcmp(a->name, "1") != 0) {
			continue;
		}
		has1 = 1;
		if (a->shape != PAD_RECT && a->shape != PAD_RRECT && !one) {
			one = a;
		}
		for (size_t j = 0; j < f->npad && !like; j++) {
			if (takes_lead(p, j) && strcmp(f->pad[j].name, "1") &&
			    same_land(a, &f->pad[j])) {
				like = &f->pad[j];
			}
		}
	}
	if (nlead < 2 || !has1 || f->pin1none || (!one && !like)) {
		return;
	}
	printf("%s%s:%d: warning: footprint %s (%s, %s) does not mark pin 1 "
	       "in copper: ",
	       ck->kinds ? "warning " : "", b->file, p->line, f->name, p->name,
	       pcb_ref(p));
	if (one) {
		printf("a hole of pin 1 is not rect or rrect");
	} else {
		printf("its hole of pin 1 has the land of pin %s", like->name);
	}
	printf(" (%s; pcbfp(5), pin1)\n", f->path);
	ck->warned = 1;
}

// Whether pad a is square cornered: rect or rrect.
static int square_pad(const struct fp_pad *a)
{
	return a->shape == PAD_RECT || a->shape == PAD_RRECT;
}

// The distance from (x, y) to the box of pad a, W by H about its
// middle; 0 inside it.
static double pad_box_dist(const struct fp_pad *a, double x, double y)
{
	return hypot(fmax(fabs(x - a->x) - (a->w / 2), 0),
		     fmax(fabs(y - a->y) - (a->h / 2), 0));
}

// Whether footprint f tells pin 1 apart by its pads' shape: it has
// pads of pin 1 and of another pin, each of pin 1 square cornered, none
// of another pin (pcbfp(5)).
static int pin1_by_shape(const struct fp *f)
{
	int one = 0;
	int other = 0;

	for (size_t k = 0; k < f->npad; k++) {
		const struct fp_pad *a = &f->pad[k];
		int is1 = !strcmp(a->name, "1");

		if (is1 != square_pad(a)) {
			return 0;
		}
		one = one || is1;
		other = other || !is1;
	}
	return one && other;
}

// Whether the silk line l of footprint f is a dot near pin 1: its
// points one, within PIN1_DOT_NEAR of the box of a pad of pin 1 and
// nearer it than the boxes of every pad of another pin (pcbfp(5)).
static int pin1_dot_at(const struct fp *f, const struct fp_line *l)
{
	double x = l->xy[0];
	double y = l->xy[1];
	double one = INFINITY;
	double other = INFINITY;

	for (size_t k = 1; k < l->n; k++) {
		if (fabs(l->xy[2 * k] - x) > SLACK ||
		    fabs(l->xy[(2 * k) + 1] - y) > SLACK) {
			return 0;
		}
	}
	for (size_t k = 0; k < f->npad; k++) {
		const struct fp_pad *a = &f->pad[k];
		double d = pad_box_dist(a, x, y);

		if (!strcmp(a->name, "1")) {
			one = fmin(one, d);
		} else {
			other = fmin(other, d);
		}
	}
	return one <= PIN1_DOT_NEAR + SLACK && one < other;
}

// Warns, at the line of part p, the first of its footprint told, if
// the footprint tells pin 1 apart by its pads' shape and its
// silkscreen has no dot near pin 1 (pcbfp(5)).
static void pin1_dot(struct check *ck, const struct pcb_part *p)
{
	const struct fp *f = p->fp;

	if (!pin1_by_shape(f)) {
		return;
	}
	for (size_t i = 0; i < f->nsilk; i++) {
		if (pin1_dot_at(f, &f->silk[i])) {
			return;
		}
	}
	printf("%s%s:%d: warning: footprint %s (%s, %s) tells pin 1 by "
	       "the shape of its pads, but its silkscreen has no dot near "
	       "pin 1 (%s; pcbfp(5), pin1)\n",
	       ck->kinds ? "warning " : "", ck->b.file, p->line, f->name,
	       p->name, pcb_ref(p), f->path);
	ck->warned = 1;
}

// Warns of each footprint of a part placed, at the first such part
// told, with a hole that takes a lead and no lead record says its
// lead, of a pin 1 its copper does not mark (pin1), or of a pin 1 its
// pads' shape tells and no silkscreen dot marks (pin1_dot); tells each
// hole whose drill less rule holetol is narrower than its lead across
// its widest (pcbfp(5)).
static void leads(struct check *ck)
{
	const struct pcb *b = &ck->b;
	const struct fp **seen = pcb_alloc((b->npart + 1) * sizeof *seen);
	size_t nseen = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;
		int done = 0;
		int none = 0;

		for (size_t i = 0; i < nseen && !done; i++) {
			done = seen[i] == f;
		}
		if (!p->placed || !f || done || !shown(ck, p->line)) {
			continue;
		}
		seen[nseen++] = f;
		pin1(ck, p);
		pin1_dot(ck, p);
		for (size_t k = 0; k < f->npad; k++) {
			const struct fp_pad *a = &f->pad[k];
			double lead = a->leadline ? a->lead : f->lead;
			int at = a->leadline ? a->leadline : f->leadline;
			struct pcb_spot sp;

			if (!takes_lead(p, k)) {
				continue;
			}
			if (!at) {
				none = 1;
				continue;
			}
			if (a->drill - b->holetol >= lead - SLACK) {
				continue;
			}
			pcb_spot(b, p, k, &sp);
			fault(ck, "lead", p->line, sp.x, sp.y,
			      "the hole of pin %s of footprint %s (%s, %s), "
			      "drilled %.3f, %.3f after rule holetol %.3f, "
			      "is narrower than its lead, %.3f across (%s "
			      "line %d)",
			      a->name, f->name, p->name, pcb_ref(p), a->drill,
			      a->drill - b->holetol, b->holetol, lead, f->path,
			      at);
		}
		if (none) {
			printf("%s%s:%d: warning: footprint %s (%s, %s) has a "
			       "hole of no lead record (pcbfp(5))\n",
			       ck->kinds ? "warning " : "", b->file, p->line,
			       f->name, p->name, pcb_ref(p));
			ck->warned = 1;
		}
	}
	free((void *)seen);
}

// The board's thickness in mm, the first number of its fab Thickness,
// or 0 for none.
static double thickness(const struct pcb *b)
{
	const char *t = b->fab[FAB_THICKNESS];

	while (t && *t && !isdigit((unsigned char)*t)) {
		t++;
	}
	return t && *t ? strtod(t, NULL) : 0;
}

// Tells the smallest plated drill, a via's or a part's, at its first
// place, if the board's thickness over it is above rule aspect.
static void aspect(struct check *ck)
{
	const struct pcb *b = &ck->b;
	double t = thickness(b);
	double least = HUGE_VAL;
	double at[2] = { 0, 0 };
	int line = 0;
	char what[NAME_LEN];

	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		if (v->drill < least - SLACK) {
			least = v->drill;
			at[0] = v->x;
			at[1] = v->y;
			line = v->line;
			(void)snprintf(what, sizeof what, "a via of %s",
				       b->net[v->net].name);
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && k < p->fp->npad; k++) {
			const struct fp_pad *a = &p->fp->pad[k];
			struct pcb_spot sp;

			if (!a->hole || a->drill >= least - SLACK) {
				continue;
			}
			pcb_spot(b, p, k, &sp);
			least = a->drill;
			at[0] = sp.x;
			at[1] = sp.y;
			line = p->line;
			(void)snprintf(what, sizeof what, "pad %s.%s (%s)",
				       p->name, a->name, pcb_ref(p));
		}
	}
	if (line && t > 0 && t / least > b->aspect + SLACK) {
		fault(ck, "aspect", line, at[0], at[1],
		      "the drill of %s, %.3f in a board %.3f thick, is %.1f "
		      "to 1, above rule aspect %.1f",
		      what, least, t, t / least, b->aspect);
	}
}

// Whether a surface pad of the pin of pad k of footprint f is given
// paste: the pin's copper is reflowed.
static int pasted_pin(const struct fp *f, size_t k)
{
	for (size_t m = 0; m < f->npad; m++) {
		const struct fp_pad *c = &f->pad[m];

		if (!c->hole && !c->nopaste &&
		    !strcmp(c->name, f->pad[k].name)) {
			return 1;
		}
	}
	return 0;
}

// Tells each via, a board's or a part's own (pcb_pad_via), whose drill
// reaches into a surface pad of a pin given paste (pasted_pin), unless
// the board's fab Vias says the vias are filled, plugged or capped:
// the open hole wicks the solder from the joint.
static void open_vias(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char n1[NAME_LEN + 8];
	char n2[NAME_LEN];

	char *use = NULL;
	double *box = NULL;
	struct grid gr;

	if (pcb_vias_closed(b) == 2) {
		return;
	}
	use = pcb_alloc(ck->cu.nit + 1);
	box = item_boxes(ck, 0, PCB_PAD, 0, -1, use);
	grid_make(&gr, box, use, ck->cu.nit);
	free(box);
	free(use);
	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *y = &ck->cu.it[i];
		double vx = (y->ax + y->bx) / 2;
		double vy = (y->ay + y->by) / 2;

		if (!(y->kind == PCB_VIA ||
		      (y->kind == PCB_PAD && y->drill > 0 &&
		       pcb_pad_via(&b->part[y->part], y->pad)))) {
			continue;
		}
		// The pads not apart from the drill by more than a touch,
		// and some more.
		grid_near(&gr, (const double[4]){ vx, vy, vx, vy },
			  fmax(y->drill / 2, 0) + PCB_TOUCH + 1e-3);
		for (size_t m = 0; m < gr.ngot; m++) {
			size_t j = gr.got[m];
			const struct pcb_item *x = &ck->cu.it[j];
			const struct fp *f;

			if (x->kind != PCB_PAD) {
				continue;
			}
			f = b->part[x->part].fp;
			if (f->pad[x->pad].hole || !pasted_pin(f, x->pad) ||
			    pcb_disk_gap(x, vx, vy, y->drill / 2) >=
				    PCB_TOUCH) {
				continue;
			}
			ck->with = x->line;
			if (y->kind == PCB_VIA) {
				(void)snprintf(n1, sizeof n1, "%s is",
					       item_name(ck, i, n2));
			} else {
				(void)snprintf(n1, sizeof n1,
					       "the footprint's vias are");
			}
			fault(ck, "openvia", y->line, vx, vy,
			      "%s open in the reflowed %s (line %d): fab "
			      "Vias says not that the vias are filled, "
			      "plugged or capped",
			      n1, item_name(ck, j, n2), x->line);
			ck->with = 0;
			break;
		}
	}
	grid_free(&gr);
}

// Tells each via, a board's or a part's own (pcb_pad_via), whose drill
// is wider than rule tentdrill, if the board's fab Vias says the vias
// are tented and not that they are filled, plugged or capped: the
// mask cannot span the hole.
static void tented_vias(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];

	if (pcb_vias_tented(b) != 2 || pcb_vias_closed(b) == 2) {
		return;
	}
	for (size_t i = 0; i < ck->cu.nit; i++) {
		const struct pcb_item *y = &ck->cu.it[i];

		if ((y->kind == PCB_VIA ||
		     (y->kind == PCB_PAD && y->drill > 0 &&
		      pcb_pad_via(&b->part[y->part], y->pad))) &&
		    y->drill > b->tentdrill + SLACK) {
			fault(ck, "tent", y->line, (y->ax + y->bx) / 2,
			      (y->ay + y->by) / 2,
			      "%s has a drill of %.3f, wider than rule "
			      "tentdrill %.3f, but fab Vias says the vias are "
			      "tented",
			      item_name(ck, i, nm), y->drill, b->tentdrill);
		}
	}
}

// Faults each key of the fabrication notes only the designer knows
// that no fab statement says (pcb(5)), Stackup above two layers and
// Vias on a board of vias, and a Vias that says nothing of whether
// they are filled, plugged or capped (pcb_vias_closed).
static void fab_notes(struct check *ck)
{
	static const int need[] = { FAB_STACKUP, FAB_MATERIAL,	FAB_THICKNESS,
				    FAB_COPPER,	 FAB_FINISH,	FAB_MASK,
				    FAB_SILK,	 FAB_IMPEDANCE, FAB_VIAS };
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < sizeof need / sizeof need[0]; i++) {
		const char *t = b->fab[need[i]];

		if ((need[i] == FAB_STACKUP && b->nlayer <= 2) ||
		    (need[i] == FAB_VIAS && !b->nvia)) {
			continue;
		}
		if (!t) {
			fault(ck, "fab", b->netline, b->board[0], b->board[1],
			      "no fab %s for the fabrication notes (pcb(5))",
			      pcb_fab_key[need[i]]);
		} else if (need[i] == FAB_VIAS && !pcb_vias_closed(b)) {
			fault(ck, "fab", b->netline, b->board[0], b->board[1],
			      "fab Vias says not whether the vias are filled, "
			      "plugged or capped (pcb(5))");
		}
	}
}

// Whether the number at t + i, of the text t, begins there: a digit,
// or a point before one, not after a letter, a digit, an underscore
// or a point (In1_Cu, TG155 have none).
static int number_at(const char *t, size_t i)
{
	unsigned char c = i ? (unsigned char)t[i - 1] : ' ';

	return (isdigit((unsigned char)t[i]) ||
		(t[i] == '.' && isdigit((unsigned char)t[i + 1]))) &&
	       !isalnum(c) && c != '_' && c != '.';
}

// The end of the number at t + i, whether it has a decimal point into
// *dec.
static size_t number_end(const char *t, size_t i, int *dec)
{
	while (isdigit((unsigned char)t[i])) {
		i++;
	}
	*dec = t[i] == '.' && isdigit((unsigned char)t[i + 1]);
	if (*dec) {
		i++;
		while (isdigit((unsigned char)t[i])) {
			i++;
		}
	}
	return i;
}

// Warns of each number of a fab statement's text with no unit
// (plot_unit) after it, at once or after a blank: of Thickness every
// one, of the others each with a decimal point, a dimension.  The
// numbers of a range (1.5-1.7 mm) take the unit after the last.
static void fab_units(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (int k = 0; k < FAB_KEYS; k++) {
		const char *t = b->fab[k];

		for (size_t i = 0; t && t[i]; i++) {
			size_t e = i;
			int dec = 0;
			int any = 0;

			if (!number_at(t, i)) {
				continue;
			}
			do {
				e = number_end(t, e + (e > i), &dec);
				any |= dec || k == FAB_THICKNESS;
			} while (t[e] == '-' && number_at(t, e + 1));
			if (any && !plot_unit(t, e) &&
			    !(t[e] == ' ' && plot_unit(t, e + 1))) {
				int line = 0;

				for (size_t m = 0; m < b->nfabst; m++) {
					if (b->fabst[m].key == k &&
					    b->fabst[m].at <= i) {
						line = b->fabst[m].line;
					}
				}
				warn_at(ck, line, b->board[0], b->board[1],
					"fab %s: %.*s has no unit",
					pcb_fab_key[k], (int)(e - i), t + i);
			}
			i = e - 1;
		}
	}
}

// Prints each net's track length and vias.
static void lengths(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t n = 0; n < b->nnet; n++) {
		double len = 0;
		size_t vias = 0;

		for (size_t i = 0; i < ck->cu.nit; i++) {
			const struct pcb_item *x = &ck->cu.it[i];

			if (x->net == (int)n && x->kind == PCB_SEG) {
				len += hypot(x->bx - x->ax, x->by - x->ay);
			}
			vias += x->net == (int)n && x->kind == PCB_VIA;
		}
		printf("length %s %.3f vias %zu\n", b->net[n].name, len, vias);
	}
}

// Whether item, KIND:NAME, is one of the untested list what.
static int lists(const char *what, const char *item)
{
	size_t n = strlen(item);

	for (const char *w = what; *w; w += strcspn(w, ",")) {
		w += *w == ',';
		if (!strncmp(w, item, n) && (w[n] == ',' || !w[n])) {
			return 1;
		}
	}
	return 0;
}

// Notes each untested symbol, pin table and footprint of a part, at
// the line of the part statement of its first part, with the
// designators of all its parts.
static void untested(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	size_t n = b->npart + b->noff;
	char(*what)[UNTESTED_LEN] = pcb_alloc((n + 1) * sizeof *what);

	for (size_t i = 0; i < n; i++) {
		what[i][0] = 0;
		if (!ck->partin || (i < b->npart && ck->partin[i])) {
			pcb_untested(i < b->npart ? &b->part[i] :
						    &b->off[i - b->npart],
				     what[i], sizeof what[i]);
		}
	}
	for (size_t i = 0; i < n; i++) {
		for (const char *w = what[i]; *w; w += strcspn(w, ",")) {
			char item[UNTESTED_LEN];
			size_t len = 0;
			int seen = 0;

			w += *w == ',';
			len = strcspn(w, ",");
			(void)snprintf(item, sizeof item, "%.*s", (int)len, w);
			for (size_t j = 0; j < i && !seen; j++) {
				seen = lists(what[j], item);
			}
			if (seen) {
				continue;
			}
			if (strchr(item, ':')) {
				*strchr(item, ':') = ' ';
			}
			for (size_t j = i; j < n; j++) {
				const struct pcb_part *q =
					j < b->npart ? &b->part[j] :
						       &b->off[j - b->npart];
				char key[UNTESTED_LEN];

				(void)snprintf(key, sizeof key, "%.*s",
					       (int)len, w);
				if (!lists(what[j], key)) {
					continue;
				}
				if (j == i) {
					printf("%s%s:%d: note: untested %s: %s",
					       ck->kinds ? "note " : "",
					       b->file,
					       q->line ? q->line : b->netline,
					       item, pcb_ref(q));
				} else {
					printf(" %s", pcb_ref(q));
				}
			}
			printf("\n");
		}
	}
	free((void *)what);
}

#define MARK_EPS 0.001 // Points of a footprint this near are one, in mm.

// Turns the point (*x, *y) by t quarter turns counterclockwise about
// (cx, cy).
static void quarter(double cx, double cy, int t, double *x, double *y)
{
	double dx = *x - cx;
	double dy = *y - cy;

	for (int i = 0; i < t; i++) {
		double k = dx;

		dx = -dy;
		dy = k;
	}
	*x = cx + dx;
	*y = cy + dy;
}

static int same_pt(double ax, double ay, double bx, double by)
{
	return fabs(ax - bx) < MARK_EPS && fabs(ay - by) < MARK_EPS;
}

// The pad of f that pad k falls on, turned by t quarter turns about
// (cx, cy), alike in shape, size and drill; npad if none.
static size_t pad_onto(const struct fp *f, size_t k, int t, double cx,
		       double cy)
{
	const struct fp_pad *a = &f->pad[k];
	double x = a->x;
	double y = a->y;
	double w = t % 2 ? a->h : a->w;
	double h = t % 2 ? a->w : a->h;

	quarter(cx, cy, t, &x, &y);
	for (size_t m = 0; m < f->npad; m++) {
		const struct fp_pad *c = &f->pad[m];

		if (c->shape == a->shape && c->hole == a->hole &&
		    fabs(c->drill - a->drill) < MARK_EPS &&
		    same_pt(c->x, c->y, x, y) && same_pt(c->w, c->h, w, h)) {
			return m;
		}
	}
	return f->npad;
}

// Whether unplated hole k of f, turned by t quarter turns about
// (cx, cy), falls on one alike.
static int npth_onto(const struct fp *f, size_t k, int t, double cx, double cy)
{
	double x = f->npth[k].x;
	double y = f->npth[k].y;

	quarter(cx, cy, t, &x, &y);
	for (size_t m = 0; m < f->nnpth; m++) {
		if (fabs(f->npth[m].drill - f->npth[k].drill) < MARK_EPS &&
		    same_pt(f->npth[m].x, f->npth[m].y, x, y)) {
			return 1;
		}
	}
	return 0;
}

// Whether the silk line segment of width w from (ax, ay) to (bx, by),
// turned by t quarter turns about (cx, cy), falls on one of f alike,
// not of the silk element omit (silk_onto).
static int seg_onto(const struct fp *f, double w, const double s0[4], int t,
		    double cx, double cy, size_t omit)
{
	double ax = s0[0];
	double ay = s0[1];
	double bx = s0[2];
	double by = s0[3];

	quarter(cx, cy, t, &ax, &ay);
	quarter(cx, cy, t, &bx, &by);
	for (size_t i = 0; i < f->nsilk; i++) {
		const struct fp_line *l = &f->silk[i];

		for (size_t j = 0;
		     i != omit && fabs(l->w - w) < MARK_EPS && j + 1 < l->n;
		     j++) {
			const double *s = &l->xy[2 * j];

			if ((same_pt(s[0], s[1], ax, ay) &&
			     same_pt(s[2], s[3], bx, by)) ||
			    (same_pt(s[0], s[1], bx, by) &&
			     same_pt(s[2], s[3], ax, ay))) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the point (x, y), turned by t quarter turns about (cx, cy),
// falls on a corner of a silk fill of f, not of the silk element omit
// (silk_onto).
static int corner_onto(const struct fp *f, double x, double y, int t, double cx,
		       double cy, size_t omit)
{
	quarter(cx, cy, t, &x, &y);
	for (size_t i = 0; i < f->nfill; i++) {
		const struct fp_fill *l = &f->fill[i];

		for (size_t j = 0; f->nsilk + i != omit && j < l->at[l->nring];
		     j++) {
			if (same_pt(l->xy[2 * j], l->xy[(2 * j) + 1], x, y)) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the silkscreen of f, its lines and fills, turned by t quarter
// turns about (cx, cy), falls on itself, but its element omit (line
// omit, or fill omit less nsilk; NO_SILK for none), which is left out.
static int silk_onto(const struct fp *f, int t, double cx, double cy,
		     size_t omit)
{
	for (size_t i = 0; i < f->nsilk; i++) {
		const struct fp_line *l = &f->silk[i];

		for (size_t j = 0; i != omit && j + 1 < l->n; j++) {
			if (!seg_onto(f, l->w, &l->xy[2 * j], t, cx, cy,
				      omit)) {
				return 0;
			}
		}
	}
	for (size_t i = 0; i < f->nfill; i++) {
		const struct fp_fill *l = &f->fill[i];

		for (size_t j = 0; f->nsilk + i != omit && j < l->at[l->nring];
		     j++) {
			if (!corner_onto(f, l->xy[2 * j], l->xy[(2 * j) + 1], t,
					 cx, cy, omit)) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether pins a and c of part p may trade: its netlist swap list
// holds both.
static int may_trade(const struct pcb_part *p, const char *a, const char *c)
{
	return p->swap && lists(p->swap, a) && lists(p->swap, c);
}

// Whether part p is polarized: two of its pads of pins that may not
// trade.
static int polarized(const struct pcb_part *p)
{
	const struct fp *f = p->fp;

	for (size_t k = 0; k < f->npad; k++) {
		for (size_t m = k + 1; m < f->npad; m++) {
			if (strcmp(f->pad[k].name, f->pad[m].name) != 0 &&
			    !may_trade(p, f->pad[k].name, f->pad[m].name)) {
				return 1;
			}
		}
	}
	return 0;
}

// The quarter turns, 1 to 3, about (cx, cy) that bring the pads and
// unplated holes of part p's footprint onto themselves, a pad onto one
// of a pin that may not trade with its own, and the silkscreen onto
// itself, but its element omit (silk_onto): the first, or 0 for none.
static int unmarked_turn(const struct pcb_part *p, double cx, double cy,
			 size_t omit)
{
	const struct fp *f = p->fp;

	for (int t = 1; t < 4; t++) {
		int onto = 1;
		int moved = 0;

		for (size_t k = 0; onto && k < f->npad; k++) {
			size_t m = pad_onto(f, k, t, cx, cy);

			onto = m < f->npad;
			moved = moved ||
				(onto &&
				 strcmp(f->pad[k].name, f->pad[m].name) != 0 &&
				 !may_trade(p, f->pad[k].name, f->pad[m].name));
		}
		for (size_t k = 0; onto && k < f->nnpth; k++) {
			onto = npth_onto(f, k, t, cx, cy);
		}
		if (onto && moved && silk_onto(f, t, cx, cy, omit)) {
			return t;
		}
	}
	return 0;
}

// Tells each polarized part placed by assembly (its footprint not cpl
// no) whose footprint's silkscreen marks no polarity: none, or one that
// a turn bringing its pads onto themselves, a pin onto another, brings
// onto itself.
static void polarity(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;
		double cx = 0;
		double cy = 0;
		int t = 0;

		if (!p->placed || f->nocpl || !polarized(p)) {
			continue;
		}
		for (size_t k = 0; k < f->npad; k++) {
			cx += f->pad[k].x / (double)f->npad;
			cy += f->pad[k].y / (double)f->npad;
		}
		if (!f->nsilk && !f->nfill) {
			fault(ck, "polarity", p->line, p->x, p->y,
			      "%s (%s) is polarized, but its footprint %s has "
			      "no silkscreen to mark it",
			      p->name, pcb_ref(p), f->name);
		} else if ((t = unmarked_turn(p, cx, cy, NO_SILK)) != 0) {
			fault(ck, "polarity", p->line, p->x, p->y,
			      "%s (%s) is polarized, but the silkscreen of its "
			      "footprint %s marks no way round: turned %d "
			      "degrees, its pads and silkscreen fall on "
			      "themselves",
			      p->name, pcb_ref(p), f->name, 90 * t);
		}
	}
}

// Whether element e of the silkscreen of part p's footprint (line e,
// or fill e less nsilk) marks pin 1 or the part's way round: a dot of
// pin 1 of a footprint that tells pin 1 by its pads' shape
// (pin1_dot_at), or, of a part polarity checks, an element without
// which its silkscreen would mark no way round.
static int silk_mark(const struct pcb_part *p, size_t e)
{
	const struct fp *f = p->fp;
	double cx = 0;
	double cy = 0;

	if (e < f->nsilk && pin1_by_shape(f) && pin1_dot_at(f, &f->silk[e])) {
		return 1;
	}
	if (f->nocpl || !polarized(p)) {
		return 0;
	}
	for (size_t k = 0; k < f->npad; k++) {
		cx += f->pad[k].x / (double)f->npad;
		cy += f->pad[k].y / (double)f->npad;
	}
	return !unmarked_turn(p, cx, cy, NO_SILK) &&
	       unmarked_turn(p, cx, cy, e) != 0;
}

// Warns of each line and fill of the silkscreen of a part overedge
// that is off the board and marks pin 1 or the part's way round
// (silk_mark): the rest of such a part's silkscreen off the board is
// cut at the outline (pcbgerber(1)), but a mark must not go.
static void overedge_marks(struct check *ck)
{
	const struct pcb *b = &ck->b;
	char nm[NAME_LEN];

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const struct fp *f = p->fp;

		for (size_t i = 0; p->placed && p->overedge && i < f->nsilk;
		     i++) {
			const struct fp_line *l = &f->silk[i];
			double at[2] = { 0, 0 };
			int off = 0;

			for (size_t j = 0; !off && j + 1 < l->n; j++) {
				struct pcb_pt a = pcb_part_pt(
					p, l->xy[2 * j], l->xy[(2 * j) + 1]);
				struct pcb_pt c =
					pcb_part_pt(p, l->xy[(2 * j) + 2],
						    l->xy[(2 * j) + 3]);
				const double e[4] = { a.x, a.y, c.x, c.y };

				off = pcb_edge_dist(b, 0, e, l->w / 2, at) <
				      -SLACK;
			}
			if (off && silk_mark(p, i)) {
				(void)snprintf(nm, sizeof nm,
					       "the silkscreen of %s (%s), "
					       "a mark of pin 1 or of its way "
					       "round,",
					       p->name, pcb_ref(p));
				warn_at(ck, p->line, at[0], at[1],
					"%s is off the board", nm);
			}
		}
		for (size_t i = 0; p->placed && p->overedge && i < f->nfill;
		     i++) {
			struct pg_set s = pcb_fill_set(p, i);
			double at[2] = { 0, 0 };

			if (fill_off(b, &s, at) && silk_mark(p, f->nsilk + i)) {
				(void)snprintf(nm, sizeof nm,
					       "the silk fill of %s (%s), "
					       "%s:%d, a mark of pin 1 or of "
					       "its way round,",
					       p->name, pcb_ref(p), f->path,
					       f->fill[i].line);
				warn_at(ck, p->line, at[0], at[1],
					"%s is off the board", nm);
			}
			pg_free(&s);
		}
	}
}

// ---- Groups (-g)

// Marks line as what it is to the groups, w (SCOPE_IN or SCOPE_OUT); an
// item in them wins over one outside on the same line.
static void scope_mark(struct check *ck, int line, int w)
{
	if (line <= 0) {
		return;
	}
	while ((size_t)line >= ck->nscope) {
		ck->scope = (char *)pcb_grow(ck->scope, ck->nscope++, 1);
	}
	if (ck->scope[line] != SCOPE_IN) {
		ck->scope[line] = (char)w;
	}
}

// Marks the lines of the source by the groups of -g: a part in a group,
// a track, via or pour of a net with a pin of one, in; other parts,
// tracks, vias, pours, silk and text statements, out.  Each group
// naming no part is a fault, and so is each part in the groups that no
// part statement places (the source is read with unplaced).
static void scope(struct check *ck, char **group, size_t ngroup)
{
	const struct pcb *b = &ck->b;
	char *partin = pcb_alloc(b->npart + 1);

	memset(partin, 0, b->npart + 1);
	ck->partin = partin;
	ck->netin = pcb_alloc(b->nnet + 1);
	memset(ck->netin, 0, b->nnet + 1);
	for (size_t g = 0; g < ngroup; g++) {
		int any = 0;

		for (size_t q = 0; q < b->npart; q++) {
			if (pcb_in_group(b->part[q].name, group[g])) {
				partin[q] = 1;
				any = 1;
			}
		}
		if (!any) {
			pcb_warn("%s: no part of the netlist in group %s",
				 b->file, group[g]);
			ck->faults = 1;
		}
	}
	ck->scope = pcb_grow(NULL, 0, 1); // Line 0, of the board.
	ck->nscope = 1;
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		int w = partin[q] ? SCOPE_IN : SCOPE_OUT;

		scope_mark(ck, p->line, w);
		scope_mark(ck, p->refline, w);
		if (partin[q] && !p->line) {
			(void)fflush(stdout);
			(void)fprintf(stderr,
				      "%s%s:%d: %s (%s): no part statement "
				      "places it\n",
				      ck->kinds ? "unplaced " : "", b->file,
				      b->netline, p->name, pcb_ref(p));
			ck->faults = 1;
		}
		for (size_t k = 0; partin[q] && p->fp && k < p->fp->npad; k++) {
			int t = pcb_net_of(b, q, k);

			if (t >= 0) {
				ck->netin[t] = 1;
			}
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		scope_mark(ck, t->line,
			   t->net >= 0 && ck->netin[t->net] ? SCOPE_IN :
							      SCOPE_OUT);
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		scope_mark(ck, v->line,
			   v->net >= 0 && ck->netin[v->net] ? SCOPE_IN :
							      SCOPE_OUT);
	}
	for (size_t i = 0; i < b->npour; i++) {
		const struct pcb_pour *r = &b->pour[i];

		scope_mark(ck, r->line,
			   r->net >= 0 && ck->netin[r->net] ? SCOPE_IN :
							      SCOPE_OUT);
	}
	for (size_t i = 0; i < b->nsilk; i++) {
		scope_mark(ck, b->silk[i].line, SCOPE_OUT);
	}
	for (size_t i = 0; i < b->nlabel; i++) {
		scope_mark(ck, b->label[i].line, SCOPE_OUT);
	}
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pcbcheck [-g group]... [-k] [-l] [-L LIB]... [-w] board.pcb";
	struct check ck;
	char **group = NULL;
	size_t ngroup = 0;
	struct pcb_rulearea *ra = NULL;
	size_t nra = 0;
	int lens = 0;
	int i = 1;

	memset(&ck, 0, sizeof ck);
	ck.net = -1;
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&ck.b, argv[++i]);
		} else if (!strcmp(argv[i], "-g") && i + 1 < argc) {
			group = (char **)pcb_grow((void *)group, ngroup,
						  sizeof *group);
			group[ngroup++] = argv[++i];
		} else if (!strcmp(argv[i], "-l")) {
			lens = 1;
		} else if (!strcmp(argv[i], "-w")) {
			ck.strict = 1;
		} else if (!strcmp(argv[i], "-k")) {
			ck.kinds = 1;
			ck.b.kinds = 1;
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	ck.b.unplaced = ngroup > 0;
	pcb_read(&ck.b, argv[i]);
	if (ngroup) {
		scope(&ck, group, ngroup);
	}
	pcb_gather(&ck.cu, &ck.b);
	pours(&ck);
	ra = pcb_ruleareas(&ck.b, &nra);
	for (size_t k = 0; k < ck.b.npour; k++) {
		pcb_join_pour(&ck.cu, k);
		spokes(&ck, k, ra, nra);
	}
	pcb_free_ruleareas(ra, nra);
	pcb_pairs(&ck.cu, pair, &ck);
	pcb_joined_pins(&ck.cu);
	nets(&ck);
	grazes(&ck);
	tracks(&ck);
	holes_and_edge(&ck);
	drills(&ck);
	openings(&ck);
	mask(&ck);
	mask_copper(&ck);
	zones(&ck);
	parts(&ck);
	keepouts(&ck);
	shapes(&ck);
	decaps(&ck);
	probes(&ck);
	ground_probes(&ck);
	heat(&ck);
	even_joins(&ck);
	fiducials(&ck);
	connectors(&ck);
	hot_pads(&ck);
	polarity(&ck);
	silk(&ck);
	overedge_marks(&ck);
	untested(&ck);
	fab_notes(&ck);
	fab_units(&ck);
	leads(&ck);
	aspect(&ck);
	open_vias(&ck);
	tented_vias(&ck);
	if (lens) {
		lengths(&ck);
	}
	if (fflush(stdout) || ferror(stdout)) {
		pcb_die("pcbcheck: cannot write");
	}
	i = ck.faults || ck.b.failed || (ck.strict && ck.warned);
	for (size_t k = 0; k < ck.ntold; k++) {
		free(ck.told[k]);
	}
	free((void *)ck.told);
	free(ck.scope);
	free(ck.partin);
	free(ck.netin);
	for (int side = 0; side < 2; side++) {
		free(ck.has[side]);
		free(ck.open[side]);
	}
	free((void *)group);
	pcb_cu_free(&ck.cu);
	pcb_free(&ck.b);
	return i;
}
