// SPDX-License-Identifier: GPL-3.0-only
// pcbcheck.c -- Check a board: its copper against its netlist and rules
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbcheck [-l] [-r] [-L LIB]... board.pcb < board.layout
//
// Reads the source (pcb(5)), its netlist and footprints, and the layout,
// and checks the whole board from its copper alone.  Pads, tracks and
// vias join where they touch on a layer (a via and a hole on every
// layer), and a via or hole, or a pad on a plane layer, of the plane's
// net joins the plane.  Then:
//   each net must be one piece of copper, and no piece may hold pads of
//   two nets (a short); the pads of one pin join inside the part only
//   where its footprint's joined record says so, else by copper; the
//   pads of a net tie's tie record (pcbfp(5)) join no copper of each
//   other's nets and keep no clearance from each other, but must each
//   be on a net of its own and touch, so the tie joins them;
//   the zones of two nets on one layer, the regions of planes and the
//   areas as drawn, keep rule zonegap apart; the copper of an area is
//   no narrower than rule fillwidth; a pad a zone joins by a thermal
//   relief is joined by rule spokes or more;
//   copper of two nets keeps the clearance apart (the larger of their
//   classes' clearances, where one is past it), and the edge rule from
//   the outline and the cutouts, measured from the copper itself to the
//   round corners (but for the parts it excepts); copper of any net, on
//   any layer, keeps rule holegap from the wall of an unplated hole, and
//   copper of another net from the wall of a plated hole;
//   each track ends at the center of a pad of its net (or an end of a
//   long pad), at a via, on the copper a fork of its net feeds, at
//   the point of a tee on another track of its net, or where its
//   connection's width steps;
//   the copper between two pins of a width statement, and each
//   connection of every net, is no narrower than its width
//   (pcb_pads_width between two pads; a neck, pcb_neck_width, or
//   narrowed to pass straight, pcb_neck_narrowed);
//   every via and plated hole is drilled no smaller than rule drill,
//   its annular ring no narrower than rule viaring or ring, and every
//   unplated hole no smaller than rule unplated;
//   every via keeps the via gap from the pads of its net, so a neck
//   joins them; the solder mask keeps its web between two openings and
//   between an opening and a via; a small part of two pins with one pad
//   on a plane joins it by a neck no wider than the copper of its other
//   pad, with no via by it, so its pads heat alike;
//   on each side, no inked strokes of two things of the silkscreen
//   overlap (the graphics of two parts, a designator and any graphics,
//   a text statement's writing and a designator, graphics or another
//   text), no two designators overlap, and no ink lies on exposed
//   copper (a pad's or a hole's mask opening, an unplated hole), where
//   it would be cut; the rule makes no designator smaller than full
//   size (a ref statement may); no designator is off the board or within
//   the edge rule, no graphics past the outline or in a cutout (but a
//   part's rule edge excepts), no text off the board; a silk fill
//   (pcbfp(5)) is graphics alike, and no narrower than rule silkwidth;
//   on a board with inner layers a rail (a net of class power) is a
//   plane, a region or an area: no connection of it has more track than
//   rule railtrack, and one with no plane, region or area has few pads
//   close together;
//   a test point is on the side a probe reaches it from (the top, or
//   the bottom by a probe statement), under no other part's courtyard
//   of that side and rule probe from every one that is not flat;
//   no two courtyards on one side overlap, and no courtyard on either
//   side, nor any via, comes into the keep-out of a hole or an unplated
//   hole (pcbfp(5)), whatever the nets;
//   no part, of either side, has its courtyard, a pad or a hole past the
//   outline or in a cutout, but for the parts rule edge excepts; every
//   part of the netlist that no unplaced statement leaves off has a
//   place;
//   every part is placed by a current statement, with the nets of its
//   pads as they are, and each net's copper was made by its current
//   statements for its pads where they stand; the layout tells these in
//   plain words, so the fault says what changed.
// A note, not a fault, tells two tracks of one net that run side by
// side, parallel and closer than a track's width apart along a stretch:
// copper there twice.
// A note tells tracks of one net lying on each other, parallel and off
// by less than the narrower width: copper widened there.
// A note tells a jog of a track, a run shorter than its width, that a
// way round it fits (pcb_jog_ways), as pcbroute(1) tidies it.
// A decoupling capacitor whose supply pad reaches its pin only through
// the plane, or by more copper than rule decap (or its decap
// statement), is a fault.
// Each fault is one line, in the names of the source, with the place it
// is at, and printed once; when all is well only the note of how full
// the board is is printed.  Notes,
// not faults, tell what waits for parts not placed, and each decoupling
// capacitor farther from its supply pin than its length, past a bead,
// or with a bead against its ground pad.
// A warning, not a fault, tells a designator or a text statement with
// a character the stroke font draws as ? (check_glyphs).
// One note is always printed: the share of the board the courtyards of
// both sides cover, and its largest empty rectangle.
// With -l each net's track length and vias are printed too, one net a
// line.
// Each fault and note begins with the name it is about (tell), so a
// grep of a group's name picks its lines; a part the layout does not
// place yet has no place, told under its own name.

#include "pcbgeom.h"
#include "pcbsrc.h"
#include "stroke.h"
#include "util.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TOUCH PCB_TOUCH // Copper this near touches, in mm.
#define SLACK PCB_SLACK // What a rule lets go of rounding, in mm.
#define ON PCB_ON // A point this near copper is on it, in mm.
#define MEET 1e-9 // Courtyards that overlap by less do not, as pcb_clash's.
#define STROKE_STEP 0.05 // The step along a stroke to where it crosses.
// Inked strokes nearer than this past touching overlap, in mm: of the
// layout's rounding and more, less than any line's width.
#define INK_TOUCH 0.005
#define FAR 1e300 // Beyond any length.
#define NEAR_FAR 1e299 // A length below this is reached.
#define ROOM_MOST 5.0 // The most room told of a side, in mm.
// The fewest parts of a group loose in a block's round that make it
// a block of its own.
#define LOOSE_FEWEST 3
#define PAIR_STEP 0.1 // The step along the second net of a pair, in mm.
#define PAIR_SHARE 10 // A pair may run apart for one part in this many.
#define TESTPOINT "testpoint" // The symbol of a test point,
#define TP_REF "TP" // and the designators of test points begin so.
#define POWER "power" // The class of the rails, supplies and grounds.
// A rail of more pads than this wants a plane, a region or an area.
#define RAIL_PADS 6
#define RAIL_STEP 0.1 // The step along a rail's track over its areas, mm.
#define FILL_CELL 0.25 // The cell of the board's empty room, in mm.
#define AREA_STEP 0.05 // The step of the points that measure a round area.
// What rule zonegap lets go of the outlines' points, each rounded to a
// whole unit of pgon.h, in mm.
#define ZONE_SLACK (2 * PG_UNIT)
enum {
	FORK_WORDS = 6, // The words of fork NET PIN to PIN PIN.
	NAME_LEN = 1200, // Room for a name in a message,
	HINT_LEN = 600, // for a hint,
	MSG_LEN = 2048, // for a message,
	LONG_MSG_LEN = 2800, // and for one of two pads and a net.
	WHY_LEN = 1024, // Room for why parts clash.
	SHAPE_BREAKS = 32 // The breaks of a track's shape told at most.
};

// The check under way: the board; its pieces of copper, their sets
// (up) of what touches; the labels of the parts for the messages; the
// faults told; and the graph of the copper of the net under way.
struct check {
	struct pcb b;
	struct pcb_piece *items;
	size_t nitems;
	size_t *up;
	char **labels;
	int faults;
	char **told; // The faults printed, each once.
	size_t ntold;
	struct node *nodes;
	size_t nnodes;
	size_t (*edge)[2];
	double *elen;
	size_t nedges;
	size_t (*graze)[2]; // Items, a pad and copper on it, that graze.
	size_t ngraze;
	// The areas as laid, and with them the regions of the planes
	// (pcb_areas, of planes 0 and 1): each laid once, the areas
	// shared, as one is laid alike in both.
	struct pcb_area *areas;
	struct pcb_area *drawn;
};

static void add(struct check *ck, struct pcb_piece it)
{
	ck->items = pcb_grow(ck->items, ck->nitems, sizeof *ck->items);
	ck->items[ck->nitems++] = it;
}

static size_t find(struct check *ck, size_t i)
{
	while (ck->up[i] != i) {
		ck->up[i] = ck->up[ck->up[i]];
		i = ck->up[i];
	}
	return i;
}

// A part for a message: NAME (REF), kept till the end.
static const char *label(struct check *ck, const struct pcb_part *p)
{
	size_t k = (size_t)(p - ck->b.part);

	if (!ck->labels) {
		ck->labels = (char **)pcb_alloc((ck->b.npart + 1) *
						sizeof *ck->labels);
	}
	if (!ck->labels[k]) {
		size_t room = strlen(p->name) + strlen(pcb_ref(p)) + 4;

		ck->labels[k] = pcb_alloc(room);
		(void)snprintf(ck->labels[k], room, "%s (%s)", p->name,
			       pcb_ref(p));
	}
	return ck->labels[k];
}

// The name of pad k of part q for a message: PART.PAD (REF).
static const char *pad_name(struct check *ck, size_t q, size_t k)
{
	static char buf[4][NAME_LEN];
	static int n;
	char *s = buf[n++ % 4];

	(void)snprintf(s, sizeof buf[0], "%s.%s (%s)", ck->b.part[q].name,
		       ck->b.part[q].fp->pad[k].name, pcb_ref(&ck->b.part[q]));
	return s;
}

// The pieces of copper of the board, one for each pad, track segment
// and via.
static void gather(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_piece it = pcb_pad_piece(&ck->b, q, k);

			it.what = label(ck, p);
			add(ck, it);
		}
	}
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		for (size_t j = 1; j < ck->b.track_[i].n; j++) {
			add(ck, pcb_seg_piece(&ck->b, &ck->b.track_[i], j));
		}
	}
	for (size_t i = 0; i < ck->b.nvia; i++) {
		add(ck, pcb_via_piece(&ck->b, &ck->b.via[i]));
	}
}

static int is_except(const struct check *ck, const char *name)
{
	for (size_t i = 0; i < ck->b.nexcept; i++) {
		if (!strcmp(ck->b.edge_except[i], name)) {
			return 1;
		}
	}
	return 0;
}

// Prints a finding, its words as fmt says, after the name it is about
// (pcb_named, the first in it), so a grep of a net's or a group's name
// finds all of its own.
static void tell(const struct check *ck, const char *fmt, ...)
{
	char line[LONG_MSG_LEN];
	const char *w = NULL;
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	// Past the file and line it begins with.
	w = strstr(line, ": ");
	if (!pcb_named(stdout, &ck->b, line, w ? w + 2 : line)) {
		printf("%s", line);
	}
}

// Prints a fault, made by the caller, the place it is at and a hint
// after it; but not a second time word for word.
static void fault_hint(struct check *ck, const char *what, double x, double y,
		       const char *hint)
{
	char line[LONG_MSG_LEN];

	(void)snprintf(line, sizeof line, "%s: %s at %.3f %.3f%s", ck->b.file,
		       what, x, y, hint);
	ck->faults = 1;
	for (size_t i = 0; i < ck->ntold; i++) {
		if (!strcmp(ck->told[i], line)) {
			return;
		}
	}
	ck->told = (char **)pcb_grow((void *)ck->told, ck->ntold,
				     sizeof *ck->told);
	ck->told[ck->ntold++] = pcb_strdup(line);
	tell(ck, "%s\n", line);
}

static void fault(struct check *ck, const char *what, double x, double y)
{
	fault_hint(ck, what, x, y, "");
}

// A hint statement st (pass, path, on) its net's copper breaks: a fault,
// but a note where the layout marks it unmet, the router having laid the
// net without it (pcb_net_unmet).
static void hint_fault(struct check *ck, const struct pcb_stmt *st,
		       const char *what, double x, double y)
{
	if (st && pcb_unmet(&ck->b, st)) {
		tell(ck,
		     "%s: note: %s at %.3f %.3f, a hint the router found no "
		     "way with\n",
		     ck->b.file, what, x, y);
		return;
	}
	fault(ck, what, x, y);
}

// The parts against each other: no two courtyards on one side overlap
// (of a pair an overlap statement names, a note), and no courtyard on
// either side, nor any via, comes into the keep-out of a hole a screw
// goes through, whatever the nets.
static void check_parts(struct check *ck)
{
	char why[WHY_LEN];

	for (size_t q = 0; q < ck->b.npart; q++) {
		for (size_t o = q + 1; o < ck->b.npart; o++) {
			const struct pcb_part *p = &ck->b.part[q];
			const struct pcb_part *r = &ck->b.part[o];
			const struct pcb_overlap *v =
				pcb_overlap_of(&ck->b, p, r);

			if (pcb_clash(&ck->b, p, r, why, sizeof why)) {
				fault(ck, why, p->x, p->y);
			}
			if (v && p->placed && r->placed && p->fp && r->fp &&
			    p->bottom == r->bottom &&
			    pcb_courts_meet(p, r, MEET)) {
				tell(ck,
				     "%s:%d: note: the courtyards of %s (%s) "
				     "and %s (%s) overlap, as stated, at "
				     "%.3f %.3f\n",
				     ck->b.file, v->line, p->name, pcb_ref(p),
				     r->name, pcb_ref(r), p->x, p->y);
			}
		}
	}
	for (size_t v = 0; v < ck->b.nvia; v++) {
		if (pcb_in_keepout(&ck->b, ck->b.via[v].x, ck->b.via[v].y,
				   ck->b.via[v].dia / 2, why, sizeof why)) {
			char msg[NAME_LEN];

			(void)snprintf(msg, sizeof msg, "a via of %s in %s",
				       ck->b.net[ck->b.via[v].net].name, why);
			fault(ck, msg, ck->b.via[v].x, ck->b.via[v].y);
		}
	}
}

// Whether a name is the group's or of it: GROUP or GROUP.REST.
static int in_group(const char *name, const char *group, size_t n)
{
	return !strncmp(name, group, n) && (!name[n] || name[n] == '.');
}

// The name in the source of a part: in a copy (block GROUP as SRC),
// SRC.REST for GROUP.REST, through copies of copies.
static char *source_name(const struct pcb *b, const char *name)
{
	char *s = pcb_strdup(name);

	for (size_t pass = 0; pass < b->ncopy; pass++) {
		for (size_t c = 0; c < b->ncopy; c++) {
			const struct pcb_copy *cp = &b->copy[c];
			size_t n = strlen(cp->group);
			size_t room = strlen(cp->src) + strlen(s) + 1;
			char *t = NULL;

			if (!in_group(s, cp->group, n)) {
				continue;
			}
			t = pcb_alloc(room);
			(void)snprintf(t, room, "%s%s", cp->src, s + n);
			free(s);
			s = t;
		}
	}
	return s;
}

// The ref statement a hint tells, past the part's name: " SIDE ...", or
// NULL if it tells none.
static const char *ref_tail(const char *hint, const char *name)
{
	static const char try_ref[] = "; try: ref ";
	const char *s = hint ? strstr(hint, try_ref) : NULL;
	size_t n = strlen(name);

	if (!s || strncmp(s + strlen(try_ref), name, n) != 0) {
		return NULL;
	}
	return s + strlen(try_ref) + n;
}

// The hint h into out (HINT_LEN long), its ref statement, of tail
// (ref_tail, or NULL for none), naming the first n letters of name.
static void renamed_hint(char *out, const char *h, const char *tail,
			 const char *name, size_t n)
{
	if (tail) {
		int lead = (int)(strstr(h, "; try: ref ") - h);

		(void)snprintf(out, HINT_LEN, "%.*s; try: ref %.*s%s", lead, h,
			       (int)n, name, tail);
	} else {
		(void)snprintf(out, HINT_LEN, "%s", h);
	}
}

// The hint for the designator of part q (pcb_ref_hint) into out
// (HINT_LEN long), its ref statement naming the part in the source.
static void source_hint(const struct check *ck, const struct pcb_strokes *ss,
			size_t q, char *out)
{
	const char *name = ck->b.part[q].name;
	char h[HINT_LEN];
	char *src = source_name(&ck->b, name);

	pcb_ref_hint(&ck->b, ss, q, h, sizeof h);
	renamed_hint(out, h, ref_tail(h, name), src, strlen(src));
	free(src);
}

// Whether the designator of part q found no room.
static int no_room(const struct pcb_strokes *ss, size_t q)
{
	for (size_t i = 0; i < ss->n; i++) {
		if (ss->s[i].part == q && ss->s[i].ref == 2) {
			return 1;
		}
	}
	return 0;
}

// Tells that the designators of parts q and o, of boxes a and c,
// overlap, with the hint for the one with no room, else the later.
static void refs_overlap(struct check *ck, const struct pcb_strokes *ss,
			 const size_t qo[2], const double a[4])
{
	char msg[MSG_LEN];
	char hint[HINT_LEN];
	size_t h = no_room(ss, qo[0]) && !no_room(ss, qo[1]) ? qo[0] : qo[1];

	source_hint(ck, ss, h, hint);
	(void)snprintf(msg, sizeof msg, "the designators of %s and %s overlap",
		       label(ck, &ck->b.part[qo[0]]),
		       label(ck, &ck->b.part[qo[1]]));
	fault_hint(ck, msg, a[0], a[1], hint);
}

// The silkscreen the designator of part q is on, 1 the bottom; -1 for
// none.
static int ref_side(const struct pcb_strokes *ss, size_t q)
{
	for (size_t i = 0; i < ss->nt; i++) {
		if (ss->t[i].part == q) {
			return ss->t[i].bottom;
		}
	}
	return -1;
}

// Every designator found room; one with none is told alone, not by
// what it runs into.
static void check_room(struct check *ck, const struct pcb_strokes *ss)
{
	for (size_t i = 0; i < ss->nt; i++) {
		const struct pcb_text *t = &ss->t[i];
		char msg[MSG_LEN];
		char hint[HINT_LEN];

		if (!no_room(ss, t->part)) {
			continue;
		}
		source_hint(ck, ss, t->part, hint);
		(void)snprintf(msg, sizeof msg,
			       "the designator of %s has no room at %.1f mm",
			       label(ck, &ck->b.part[t->part]), t->size);
		fault_hint(ck, msg, t->x, t->y, hint);
	}
}

// No two designators of one side overlap.  Each part's designator is
// looked up once: whether it found room and has a box, and its side.
static void check_refs(struct check *ck, const struct pcb_strokes *ss)
{
	size_t np = ck->b.npart;
	double(*box)[4] = pcb_alloc((np + 1) * sizeof *box);
	char *has = pcb_alloc(np + 1);
	int *side = pcb_alloc((np + 1) * sizeof *side);

	for (size_t q = 0; q < np; q++) {
		has[q] = !no_room(ss, q) && pcb_ref_box(ss, q, box[q]);
		side[q] = ref_side(ss, q);
	}
	for (size_t q = 0; q < np; q++) {
		const double *a = box[q];

		if (!has[q]) {
			continue;
		}
		for (size_t o = q + 1; o < np; o++) {
			const double *c = box[o];

			if (side[o] == side[q] && has[o] && a[0] < c[2] &&
			    c[0] < a[2] && a[1] < c[3] && c[1] < a[3]) {
				const size_t qo[2] = { q, o };

				refs_overlap(ck, ss, qo, a);
			}
		}
	}
	free(box);
	free(has);
	free(side);
}

// The silkscreen of stroke s, for a message: its part, or a text
// statement's text.
static const char *silk_of(struct check *ck, const struct pcb_stroke *s)
{
	static char buf[NAME_LEN];
	const struct pcb_stmt *st = NULL;
	char *t = NULL;

	if (s->part < ck->b.npart) {
		return label(ck, &ck->b.part[s->part]);
	}
	st = &ck->b.stmt[s->part - ck->b.npart];
	if (!strcmp(st->w[0], "silk")) {
		(void)snprintf(buf, sizeof buf, "the silk line of line %d",
			       st->line);
		return buf;
	}
	t = pcb_words(st->w + 1, st->n - 1);
	(void)snprintf(buf, sizeof buf, "the text %s", t);
	free(t);
	return buf;
}

// The box of piece p of copper, x0 y0 x1 y1: its rectangle, or its
// segment grown by its radius.
static void piece_box(const struct pcb_piece *p, double c[4])
{
	double r = p->rect ? 0 : p->r;

	c[0] = fmin(p->ax, p->bx) - r;
	c[1] = fmin(p->ay, p->by) - r;
	c[2] = fmax(p->ax, p->bx) + r;
	c[3] = fmax(p->ay, p->by) + r;
}

// Whether boxes a and c stand more than d apart in x or in y, so that
// any gap between what they hold is more than d.
static int boxes_apart(const double a[4], const double c[4], double d)
{
	return a[0] - c[2] > d || c[0] - a[2] > d || a[1] - c[3] > d ||
	       c[1] - a[3] > d;
}

// The opening o of the mask round the pad at as a piece, to measure the
// ink of a stroke against (opening_gap): of a round pad or hole, a
// disk, as wide as the pad or the drill, whichever is wider; of an
// oval, a stadium; of any other pad or hole, its box.  An unplated hole's opening is its drill
// (silk_near_pad).
static struct pcb_piece opening_piece(const struct check *ck, struct pcb_end at,
				      const double o[4])
{
	struct pcb_spot sp;
	const struct pcb_seg none = { { 0, 0 }, { 0, 0 } };
	struct pcb_piece op = pcb_new_piece(-1, 0, none, 0);

	pcb_spot(&ck->b, &ck->b.part[at.part], at.pad, &sp);
	if (sp.shape == PAD_OVAL) {
		double xy[4];

		(void)pcb_spot_oval(&sp, xy, &op.r);
		op.ax = xy[0];
		op.ay = xy[1];
		op.bx = xy[2];
		op.by = xy[3];
		op.r += ((o[2] - o[0]) - sp.w) / 2;
	} else if (sp.shape != PAD_CIRCLE && sp.drill <= fmin(sp.w, sp.h)) {
		op.rect = 1;
		op.ax = o[0];
		op.ay = o[1];
		op.bx = o[2];
		op.by = o[3];
		op.r = 0;
	} else {
		op.ax = op.bx = sp.x;
		op.ay = op.by = sp.y;
		op.r = (fmax(sp.w, sp.drill) / 2) +
		       (((o[2] - o[0]) - sp.w) / 2);
	}
	return op;
}

// The gap from the ink of stroke s to the opening op of the mask round
// a pad (opening_piece), 0 where they meet.
static double opening_gap(const struct pcb_stroke *s,
			  const struct pcb_piece *op)
{
	struct pcb_seg g = { { s->x0, s->y0 }, { s->x1, s->y1 } };
	struct pcb_piece ink = pcb_new_piece(-1, 0, g, s->w);

	return pcb_gap(&ink, op);
}

// The openings of the mask round the pads, made once for the strokes
// (silk_near_pad): of side s, pad k of part q at base[q] + k, whether
// it has one (open), the opening as a piece (opening_piece) and its box.
struct openings {
	size_t *base;
	char *open[2];
	struct pcb_piece *op[2];
	double (*box[2])[4];
};

static struct openings make_openings(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	struct openings os;
	size_t n = 0;

	os.base = pcb_alloc((b->npart + 1) * sizeof *os.base);
	for (size_t q = 0; q < b->npart; q++) {
		os.base[q] = n;
		n += b->part[q].placed ? b->part[q].fp->npad : 0;
	}
	for (int side = 0; side < 2; side++) {
		os.open[side] = pcb_alloc(n + 1);
		os.op[side] = pcb_alloc((n + 1) * sizeof *os.op[side]);
		os.box[side] = pcb_alloc((n + 1) * sizeof *os.box[side]);
		for (size_t q = 0; q < b->npart; q++) {
			for (size_t k = 0;
			     b->part[q].placed && k < b->part[q].fp->npad;
			     k++) {
				struct pcb_end at = { q, k };
				size_t j = os.base[q] + k;
				double o[4];

				os.open[side][j] =
					(char)pcb_opening(b, at, side, o);
				if (os.open[side][j]) {
					os.op[side][j] =
						opening_piece(ck, at, o);
					piece_box(&os.op[side][j],
						  os.box[side][j]);
				}
			}
		}
	}
	return os;
}

static void free_openings(struct openings *os)
{
	free(os->base);
	for (int side = 0; side < 2; side++) {
		free(os->open[side]);
		free(os->op[side]);
		free((void *)os->box[side]);
	}
}

// Stroke s for a message: a part's designator or silkscreen graphics,
// or a text statement's text.
static const char *stroke_name(struct check *ck, const struct pcb_stroke *s)
{
	static char buf[NAME_LEN];

	if (s->part >= ck->b.npart) {
		return silk_of(ck, s);
	}
	(void)snprintf(buf, sizeof buf, "the %s of %s",
		       s->ref ? "designator" : "silkscreen graphics",
		       label(ck, &ck->b.part[s->part]));
	return buf;
}

// Tells that stroke s runs over thing (a pad, an unplated hole), or is
// gap from it under rule silkgap; with a designator's hint.
static void tell_near(struct check *ck, const struct pcb_strokes *ss,
		      const struct pcb_stroke *s, const char *thing, double gap)
{
	char msg[LONG_MSG_LEN];
	char hint[HINT_LEN] = "";
	// Graphics are many lines; a designator or a text is one thing.
	int many = s->part < ck->b.npart && !s->ref;

	if (s->ref && s->part < ck->b.npart) {
		source_hint(ck, ss, s->part, hint);
	}

	if (gap <= TOUCH) {
		(void)snprintf(msg, sizeof msg, "%s %s over %s",
			       stroke_name(ck, s), many ? "run" : "runs",
			       thing);
	} else {
		(void)snprintf(msg, sizeof msg,
			       "%s %s %.3f mm from %s, under rule silkgap %.3f",
			       stroke_name(ck, s), many ? "are" : "is", gap,
			       thing, ck->b.silkgap);
	}
	fault_hint(ck, msg, s->x0, s->y0, hint);
}

// Whether stroke i of ss comes within rule silkgap of the mask opening
// of a pad of its side, or of an unplated hole; if so, tells it, once
// for its thing.  A designator with no room is check_room's.
static int silk_near_pad(struct check *ck, const struct pcb_strokes *ss,
			 size_t i, const struct openings *os)
{
	const struct pcb_stroke *s = &ss->s[i];
	double lim = ck->b.silkgap - SLACK;
	// An opening whose box stands farther from the stroke's than this
	// is no nearer it than the rule (SLACK more, for the rounding of
	// the gap measured).
	double reach = fmax(lim, TOUCH) + SLACK;
	const struct pcb_seg ends = { { s->x0, s->y0 }, { s->x1, s->y1 } };
	struct pcb_piece ink = pcb_new_piece(-1, 0, ends, s->w);
	double sb[4];

	piece_box(&ink, sb);
	for (size_t q = 0; s->ref != 2 && q < ck->b.npart; q++) {
		for (size_t k = 0;
		     ck->b.part[q].placed && k < ck->b.part[q].fp->npad; k++) {
			size_t j = os->base[q] + k;
			char pad[NAME_LEN];
			double gap = NAN;

			if (!os->open[s->bottom][j] ||
			    boxes_apart(sb, os->box[s->bottom][j], reach)) {
				continue;
			}
			gap = opening_gap(s, &os->op[s->bottom][j]);
			if (!(gap < lim || gap <= TOUCH)) {
				continue;
			}
			(void)snprintf(pad, sizeof pad, "pad %s",
				       pad_name(ck, q, k));
			tell_near(ck, ss, s, pad, gap);
			return 1;
		}
		for (size_t k = 0;
		     ck->b.part[q].placed && k < ck->b.part[q].fp->nnpth; k++) {
			const struct pcb_seg g = { { s->x0, s->y0 },
						   { s->x1, s->y1 } };
			struct pcb_disk d;
			char hole[NAME_LEN];
			double gap = NAN;

			pcb_npth_at(&ck->b.part[q], k, &d);
			gap = fmax(pcb_seg_dist((struct pcb_pt){ d.x, d.y },
						g) -
					   d.r - (s->w / 2),
				   0);
			if (!(gap < lim || gap <= TOUCH)) {
				continue;
			}
			pcb_npth_name(&ck->b.part[q], hole, sizeof hole);
			tell_near(ck, ss, s, hole, gap);
			return 1;
		}
	}
	return 0;
}

// The designators shrunk under way: each part's hint and the name it
// has in the source, NULL for a part whose designator is not shrunk.
struct shrunk {
	char **hint;
	char **src;
};

// Whether all the designators of the group, in the source, are shrunk
// and told the same ref statement, tail; and more than one.
static int group_alike(const struct check *ck, const struct shrunk *sh,
		       const struct pcb_strokes *ss, const char *group,
		       size_t n, const char *tail)
{
	size_t alike = 0;

	for (size_t i = 0; i < ss->nt; i++) {
		size_t o = ss->t[i].part;
		const char *ot = NULL;
		const char *name = sh->src[o];
		char *src = NULL;
		int in = 0;

		if (!name) {
			src = source_name(&ck->b, ck->b.part[o].name);
			name = src;
		}
		in = in_group(name, group, n);

		free(src);
		if (!in) {
			continue;
		}
		ot = sh->src[o] ? ref_tail(sh->hint[o], ck->b.part[o].name) :
				  NULL;
		if (!ot || strcmp(ot, tail) != 0) {
			return 0;
		}
		alike++;
	}
	return alike > 1;
}

// Tells the designator of part q shrunk, its hint in the source's
// names: the widest group whose designators all fail alike, else the
// part in the source.
static void tell_shrunk(struct check *ck, const struct shrunk *sh,
			const struct pcb_strokes *ss, const struct pcb_text *t)
{
	size_t q = t->part;
	const char *src = sh->src[q];
	const char *tail = ref_tail(sh->hint[q], ck->b.part[q].name);
	char msg[MSG_LEN];
	char hint[HINT_LEN];
	size_t n = strlen(src);

	for (size_t k = 0; tail && src[k]; k++) {
		if (src[k] == '.' && group_alike(ck, sh, ss, src, k, tail)) {
			n = k;
			break;
		}
	}
	renamed_hint(hint, sh->hint[q], tail, src, n);
	(void)snprintf(msg, sizeof msg,
		       "the designator of %s is shrunk to %.1f mm",
		       label(ck, &ck->b.part[q]), t->size);
	fault_hint(ck, msg, t->x, t->y, hint);
}

// No designator is smaller than full size unless a ref statement asks.
static void check_shrunk(struct check *ck, const struct pcb_strokes *ss)
{
	struct shrunk sh = { NULL, NULL };
	size_t np = ck->b.npart + 1;

	sh.hint = (char **)pcb_alloc(np * sizeof *sh.hint);
	sh.src = (char **)pcb_alloc(np * sizeof *sh.src);
	for (size_t i = 0; i < ss->nt; i++) {
		size_t q = ss->t[i].part;

		if (ss->t[i].shrunk) {
			sh.hint[q] = pcb_alloc(HINT_LEN);
			pcb_ref_hint(&ck->b, ss, q, sh.hint[q], HINT_LEN);
			sh.src[q] = source_name(&ck->b, ck->b.part[q].name);
		}
	}
	for (size_t i = 0; i < ss->nt; i++) {
		if (ss->t[i].shrunk) {
			tell_shrunk(ck, &sh, ss, &ss->t[i]);
		}
	}
	for (size_t q = 0; q < np; q++) {
		free(sh.hint[q]);
		free(sh.src[q]);
	}
	free((void *)sh.hint);
	free((void *)sh.src);
}

// No designator is off the board or within the edge rule of the outline
// or a cutout.
static void check_ref_edge(struct check *ck, const struct pcb_strokes *ss)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		char msg[MSG_LEN];
		char hint[HINT_LEN];
		double a[4];

		if (no_room(ss, q) || !pcb_ref_box(ss, q, a) ||
		    pcb_edge_dist(&ck->b, 1, a, 0, NULL) >=
			    ck->b.edge - SLACK) {
			continue;
		}
		source_hint(ck, ss, q, hint);
		(void)snprintf(msg, sizeof msg,
			       "the designator of %s is off the board or "
			       "within the edge rule",
			       label(ck, &ck->b.part[q]));
		fault_hint(ck, msg, a[0], a[1], hint);
	}
}

// The things of the silkscreen, each of its strokes: the lines of a
// part's footprint (its graphics), its designator, or a text statement's
// writing, or a silk statement's lines.  owner gives each stroke's
// thing: a part's graphics q, its designator npart + q, the text or
// lines of statement t 2 npart + t.
enum { INK_GRAPHICS, INK_REF, INK_TEXT, INK_LINE };
struct ink {
	size_t nown;
	size_t *first, *next; // The strokes of each thing, in a list.
	double (*box)[4]; // The box of each thing's ink.
	int *side; // Its side: 0 the top, 1 the bottom; -1 none.
};

// The thing stroke s is of, as struct ink numbers them.
static size_t ink_owner(const struct check *ck, const struct pcb_stroke *s)
{
	size_t np = ck->b.npart;

	if (s->part >= np) {
		return (2 * np) + (s->part - np);
	}
	return s->ref ? np + s->part : s->part;
}

// The kind of thing o.
static int ink_kind(const struct check *ck, size_t o)
{
	size_t np = ck->b.npart;

	if (o < 2 * np) {
		return o < np ? INK_GRAPHICS : INK_REF;
	}
	return !strcmp(ck->b.stmt[o - (2 * np)].w[0], "silk") ? INK_LINE :
								INK_TEXT;
}

// Gathers the strokes of ss by thing.
static struct ink ink_of(const struct check *ck, const struct pcb_strokes *ss)
{
	struct ink k;

	k.nown = (2 * ck->b.npart) + ck->b.nstmt;
	k.first = pcb_alloc((k.nown + 1) * sizeof *k.first);
	k.next = pcb_alloc((ss->n + 1) * sizeof *k.next);
	k.box = pcb_alloc((k.nown + 1) * sizeof *k.box);
	k.side = pcb_alloc((k.nown + 1) * sizeof *k.side);
	for (size_t o = 0; o < k.nown; o++) {
		k.first[o] = (size_t)-1;
		k.side[o] = -1;
	}
	for (size_t i = ss->n; i-- > 0;) {
		const struct pcb_stroke *t = &ss->s[i];
		size_t o = ink_owner(ck, t);
		double h = t->w / 2;
		double *b = k.box[o];

		// A designator with no room is check_room's.
		if (o >= k.nown || t->ref == 2) {
			continue;
		}
		if (k.side[o] < 0) {
			b[0] = b[1] = FAR;
			b[2] = b[3] = -FAR;
		}
		k.side[o] = t->bottom ? 1 : 0;
		b[0] = fmin(b[0], fmin(t->x0, t->x1) - h);
		b[1] = fmin(b[1], fmin(t->y0, t->y1) - h);
		b[2] = fmax(b[2], fmax(t->x0, t->x1) + h);
		b[3] = fmax(b[3], fmax(t->y0, t->y1) + h);
		k.next[i] = k.first[o];
		k.first[o] = i;
	}
	return k;
}

static void free_ink(struct ink *k)
{
	free(k->first);
	free(k->next);
	free((void *)k->box);
	free(k->side);
}

// Whether the ink of strokes s and t overlaps: their lines nearer than
// half their widths together, by more than INK_TOUCH; strokes that just
// touch do not.  The point between them goes to at.
static int inks_cross(const struct pcb_stroke *s, const struct pcb_stroke *t,
		      double at[2])
{
	const struct pcb_seg st[2] = { { { s->x0, s->y0 }, { s->x1, s->y1 } },
				       { { t->x0, t->y0 }, { t->x1, t->y1 } } };

	if (pcb_seg_seg(st) >= ((s->w + t->w) / 2) - INK_TOUCH) {
		return 0;
	}
	// Where they cross: the point of the shorter nearest the other, by
	// steps of STROKE_STEP along it.
	{
		int sh = hypot(s->x1 - s->x0, s->y1 - s->y0) >
			 hypot(t->x1 - t->x0, t->y1 - t->y0);
		struct pcb_seg a = st[sh];
		double len = hypot(a.b.x - a.a.x, a.b.y - a.a.y);
		int n = 1 + (int)(len / STROKE_STEP);
		double best = FAR;

		// Its start, should no point come nearer than FAR.
		at[0] = a.a.x;
		at[1] = a.a.y;
		for (int i = 0; i <= n; i++) {
			struct pcb_pt p = { a.a.x + ((a.b.x - a.a.x) * i / n),
					    a.a.y + ((a.b.y - a.a.y) * i / n) };
			double d = pcb_seg_dist(p, st[1 - sh]);

			if (d < best) {
				best = d;
				at[0] = p.x;
				at[1] = p.y;
			}
		}
	}
	return 1;
}

// The first point where the ink of things a and c crosses, into at.
static int things_cross(const struct pcb_strokes *ss, const struct ink *k,
			size_t a, size_t c, double at[2])
{
	for (size_t i = k->first[a]; i != (size_t)-1; i = k->next[i]) {
		for (size_t j = k->first[c]; j != (size_t)-1; j = k->next[j]) {
			if (inks_cross(&ss->s[i], &ss->s[j], at)) {
				return 1;
			}
		}
	}
	return 0;
}

// Thing o for a message: the silkscreen (graphics) of a part, its
// designator, or a text statement's text.
static void ink_name(struct check *ck, size_t o, char *buf, size_t n)
{
	size_t np = ck->b.npart;

	if (o < np) {
		(void)snprintf(buf, n, "the silkscreen graphics of %s",
			       label(ck, &ck->b.part[o]));
	} else if (o < 2 * np) {
		(void)snprintf(buf, n, "the designator of %s",
			       label(ck, &ck->b.part[o - np]));
	} else {
		const struct pcb_stroke s = { 0, 0, 0, 0, 0, np + (o - 2 * np),
					      1, 0 };

		(void)snprintf(buf, n, "%s", silk_of(ck, &s));
	}
}

// Tells that the ink of things a and c crosses at at, on its side;
// with the hint of a ref statement for a designator of the two, the
// later's if both are.
static void tell_cross(struct check *ck, const struct pcb_strokes *ss,
		       const struct ink *k, const size_t ac[2],
		       const double at[2])
{
	char na[NAME_LEN];
	char nc[NAME_LEN];
	char msg[LONG_MSG_LEN];
	char hint[HINT_LEN] = "";
	size_t np = ck->b.npart;
	// A text first, then a designator, then graphics.
	int swap = ink_kind(ck, ac[0]) < ink_kind(ck, ac[1]);
	const size_t o[2] = { ac[swap], ac[1 - swap] };

	ink_name(ck, o[0], na, sizeof na);
	ink_name(ck, o[1], nc, sizeof nc);
	for (int i = 1; i >= 0 && !hint[0]; i--) {
		if (ink_kind(ck, ac[i]) == INK_REF) {
			source_hint(ck, ss, ac[i] - np, hint);
		}
	}
	(void)snprintf(msg, sizeof msg,
		       "on the %s silkscreen, %s and %s overlap",
		       k->side[ac[0]] ? "bottom" : "top", na, nc);
	fault_hint(ck, msg, at[0], at[1], hint);
}

// Whether the ink of things of kinds a and c may not cross: graphics of
// two parts, a designator and any graphics, a text and a designator,
// graphics or another text; the lines of a silk statement as graphics,
// but that they may cross other such lines.  Two designators are
// check_refs'.
static int must_not_cross(int a, int c)
{
	if (a > c) {
		int t = a;

		a = c;
		c = t;
	}
	return !(a == INK_REF && c == INK_REF) &&
	       !(a == INK_LINE && c == INK_LINE);
}

// No two things of the silkscreen of a side run over each other: the
// graphics of two parts, a designator over graphics (its own part's
// too), a text statement's writing over a designator, graphics or
// another text.  One fault for each two things.
static void check_ink(struct check *ck, const struct pcb_strokes *ss,
		      const struct ink *k)
{
	for (size_t a = 0; a < k->nown; a++) {
		for (size_t c = a; k->side[a] >= 0 && c < k->nown; c++) {
			const double *p = k->box[a];
			const double *q = k->box[c];
			double at[2];
			const size_t ac[2] = { a, c };
			int ka = ink_kind(ck, a);
			int kc = ink_kind(ck, c);

			// A designator against its own part's graphics; any
			// other thing against another.
			if (k->side[c] != k->side[a] || c == a ||
			    !must_not_cross(ka, kc) || p[0] >= q[2] ||
			    q[0] >= p[2] || p[1] >= q[3] || q[1] >= p[3] ||
			    !things_cross(ss, k, a, c, at)) {
				continue;
			}
			tell_cross(ck, ss, k, ac, at);
		}
	}
}

// No graphics of a part's footprint past the outline or in a cutout,
// but of a part rule edge excepts, which stands over the edge: one
// fault a part.  (A designator is held to the edge rule, a text
// statement's writing to the board, above.)
static void check_ink_edge(struct check *ck, const struct pcb_strokes *ss,
			   const struct ink *k)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		for (size_t i = k->first[q];
		     !is_except(ck, ck->b.part[q].name) && i != (size_t)-1;
		     i = k->next[i]) {
			const struct pcb_stroke *t = &ss->s[i];
			const double seg[4] = { t->x0, t->y0, t->x1, t->y1 };
			const double *o = ck->b.board;
			char msg[MSG_LEN];
			double at[2];
			int out = 0;

			if (pcb_edge_dist(&ck->b, 0, seg, t->w / 2, at) >=
			    -SLACK) {
				continue;
			}
			out = fmin(t->x0, t->x1) - (t->w / 2) < o[0] - SLACK ||
			      fmax(t->x0, t->x1) + (t->w / 2) > o[2] + SLACK ||
			      fmin(t->y0, t->y1) - (t->w / 2) < o[1] - SLACK ||
			      fmax(t->y0, t->y1) + (t->w / 2) > o[3] + SLACK;
			(void)snprintf(msg, sizeof msg,
				       "the silkscreen graphics of %s run %s",
				       label(ck, &ck->b.part[q]),
				       out ? "past the board's outline" :
					     "into a cutout");
			fault(ck, msg, at[0], at[1]);
			break;
		}
	}
}

// The height of the text of thing o, a designator or a text statement's
// (its pen is STROKE_PEN of its height, stroke.h); 0 for graphics.
static double ink_height(const struct check *ck, const struct pcb_strokes *ss,
			 const struct ink *k, size_t o)
{
	size_t np = ck->b.npart;

	for (size_t i = 0; ink_kind(ck, o) == INK_REF && i < ss->nt; i++) {
		if (ss->t[i].part == o - np) {
			return ss->t[i].size;
		}
	}
	return ink_kind(ck, o) == INK_TEXT ? ss->s[k->first[o]].w / STROKE_PEN :
					     0;
}

// No line of the silkscreen narrower than rule silkwidth, no text
// lower than rule silktext: one fault a thing, its height first.
static void check_silk_size(struct check *ck, const struct pcb_strokes *ss,
			    const struct ink *k)
{
	for (size_t o = 0; o < k->nown; o++) {
		char name[NAME_LEN];
		char msg[LONG_MSG_LEN];
		double h = 0;
		size_t at = k->first[o];

		if (k->side[o] < 0) {
			continue;
		}
		for (size_t i = at; i != (size_t)-1; i = k->next[i]) {
			at = ss->s[i].w < ss->s[at].w ? i : at;
		}
		h = ink_height(ck, ss, k, o);
		ink_name(ck, o, name, sizeof name);
		if (h > 0 && h < ck->b.silktext - SLACK) {
			(void)snprintf(msg, sizeof msg,
				       "%s is %.2f mm tall, under rule "
				       "silktext %.2f",
				       name, h, ck->b.silktext);
		} else if (ss->s[at].w < ck->b.silkwidth - SLACK) {
			(void)snprintf(
				msg, sizeof msg,
				"%s %s %.3f mm wide, under rule "
				"silkwidth %.3f",
				name,
				ink_kind(ck, o) == INK_GRAPHICS ? "are" :
				ink_kind(ck, o) == INK_LINE	? "is" :
								  "is stroked",
				ss->s[at].w, ck->b.silkwidth);
		} else {
			continue;
		}
		fault(ck, msg, ss->s[at].x0, ss->s[at].y0);
	}
}

// The gap from the filled polygon s (a clean set) to the piece op, 0
// where they meet: from the edges of its rings, or 0 with the point
// (x, y) of the piece inside it.
static double fill_gap(const struct pg_set *s, const struct pcb_piece *op,
		       double x, double y)
{
	double gap = FAR;

	if (pg_piece_at(s, x, y) >= 0) {
		return 0;
	}
	for (size_t r = 0; r < s->n; r++) {
		double *xy = pg_ring_xy(&s->r[r]);

		for (size_t k = 0; k < s->r[r].n; k++) {
			const double *u = &xy[2 * k];
			const struct pcb_seg g = { { u[0], u[1] },
						   { u[2], u[3] } };
			struct pcb_piece e = pcb_new_piece(-1, 0, g, 0);

			gap = fmin(gap, pcb_gap(&e, op));
		}
		free(xy);
	}
	return gap;
}

// Tells that the silkscreen fills of part q run over thing (a pad, an
// unplated hole) at (x, y), or are gap from it under rule silkgap.
static void tell_fill_near(struct check *ck, size_t q, const char *thing,
			   double gap, double x, double y)
{
	char msg[LONG_MSG_LEN];
	const char *name = label(ck, &ck->b.part[q]);

	if (gap <= TOUCH) {
		(void)snprintf(msg, sizeof msg,
			       "the silkscreen graphics of %s run over %s",
			       name, thing);
	} else {
		(void)snprintf(msg, sizeof msg,
			       "the silkscreen graphics of %s are %.3f mm "
			       "from %s, under rule silkgap %.3f",
			       name, gap, thing, ck->b.silkgap);
	}
	fault(ck, msg, x, y);
}

// Whether the filled polygon s of part q, of box fb, comes within rule
// silkgap of the mask opening of a pad of its side, or of an unplated
// hole, as silk_near_pad measures a stroke; if so, tells it.
static int fill_near_pad(struct check *ck, size_t q, const struct pg_set *s,
			 const double fb[4], const struct openings *os)
{
	const struct pcb *b = &ck->b;
	int side = b->part[q].bottom ? 1 : 0;
	double lim = b->silkgap - SLACK;
	double reach = fmax(lim, TOUCH) + SLACK;

	for (size_t o = 0; o < b->npart; o++) {
		for (size_t k = 0; b->part[o].placed && k < b->part[o].fp->npad;
		     k++) {
			size_t j = os->base[o] + k;
			const struct pcb_piece *op = &os->op[side][j];
			const double *ob = os->box[side][j];
			char pad[NAME_LEN];
			double gap = NAN;

			if (!os->open[side][j] || boxes_apart(fb, ob, reach)) {
				continue;
			}
			gap = fill_gap(s, op,
				       op->rect ? (ob[0] + ob[2]) / 2 : op->ax,
				       op->rect ? (ob[1] + ob[3]) / 2 : op->ay);
			if (!(gap < lim || gap <= TOUCH)) {
				continue;
			}
			(void)snprintf(pad, sizeof pad, "pad %s",
				       pad_name(ck, o, k));
			tell_fill_near(ck, q, pad, gap, (ob[0] + ob[2]) / 2,
				       (ob[1] + ob[3]) / 2);
			return 1;
		}
		for (size_t k = 0;
		     b->part[o].placed && k < b->part[o].fp->nnpth; k++) {
			struct pcb_disk d;
			const struct pcb_seg g = { { 0, 0 }, { 0, 0 } };
			struct pcb_piece op = pcb_new_piece(-1, 0, g, 0);
			char hole[NAME_LEN];
			double gap = NAN;

			pcb_npth_at(&b->part[o], k, &d);
			op.ax = op.bx = d.x;
			op.ay = op.by = d.y;
			op.r = d.r;
			gap = fill_gap(s, &op, d.x, d.y);
			if (!(gap < lim || gap <= TOUCH)) {
				continue;
			}
			pcb_npth_name(&b->part[o], hole, sizeof hole);
			tell_fill_near(ck, q, hole, gap, d.x, d.y);
			return 1;
		}
	}
	return 0;
}

// Whether the filled polygon s of part q runs past the outline or into
// a cutout (an edge of it, as check_ink_edge measures a stroke, or a
// cutout's middle inside it); if so, tells it.
static int fill_edge(struct check *ck, size_t q, const struct pg_set *s)
{
	const double *o = ck->b.board;
	char msg[MSG_LEN];
	double at[2] = { 0, 0 };
	int out = -1;

	for (size_t r = 0; out < 0 && r < s->n; r++) {
		double *xy = pg_ring_xy(&s->r[r]);

		for (size_t k = 0; out < 0 && k < s->r[r].n; k++) {
			const double *seg = &xy[2 * k];

			if (pcb_edge_dist(&ck->b, 0, seg, 0, at) >= -SLACK) {
				continue;
			}
			out = fmin(seg[0], seg[2]) < o[0] - SLACK ||
			      fmax(seg[0], seg[2]) > o[2] + SLACK ||
			      fmin(seg[1], seg[3]) < o[1] - SLACK ||
			      fmax(seg[1], seg[3]) > o[3] + SLACK;
		}
		free(xy);
	}
	for (size_t i = 0; out < 0 && i < ck->b.ncut; i++) {
		const double *c = ck->b.cut[i];

		at[0] = (c[0] + c[2]) / 2;
		at[1] = (c[1] + c[3]) / 2;
		out = pg_piece_at(s, at[0], at[1]) >= 0 ? 0 : -1;
	}
	if (out < 0) {
		return 0;
	}
	(void)snprintf(msg, sizeof msg, "the silkscreen graphics of %s run %s",
		       label(ck, &ck->b.part[q]),
		       out ? "past the board's outline" : "into a cutout");
	fault(ck, msg, at[0], at[1]);
	return 1;
}

// Filled polygon i of the silkscreen of part q, s, no narrower than
// rule silkwidth: what a disk of the rule's width inside it does not
// cover (pg_thin), as check_fillwidth measures the copper of an area;
// one fault, of its longest part of it.
static void fill_width(struct check *ck, size_t q, size_t i,
		       const struct pg_set *s)
{
	const struct pcb_part *p = &ck->b.part[q];
	double w = ck->b.silkwidth;
	double best = 0;
	double wide = 0;
	double at[2] = { 0, 0 };
	char msg[LONG_MSG_LEN];

	if (!(w > 2 * PG_CHORD)) {
		return;
	}
	struct pg_set thin = pg_thin(s, (w / 2) - PG_CHORD, w * PG_CHORD);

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
	pg_free(&thin);
	if (!(best > 0)) {
		return;
	}
	(void)snprintf(msg, sizeof msg,
		       "the silk fill of line %d of footprint %s of %s is "
		       "about %.3f mm wide for %.3f mm, narrower than rule "
		       "silkwidth %.3f",
		       p->fp->fill[i].line, p->fp->name, label(ck, p), wide,
		       best / 2, w);
	fault(ck, msg, at[0], at[1]);
}

// Tells that the ink of things a and c of the silkscreen of a side (as
// struct ink numbers them) overlaps at at: a text first, then a
// designator, then graphics.
static void tell_fill_cross(struct check *ck, int bottom, size_t a, size_t c,
			    const double at[2])
{
	char na[NAME_LEN];
	char nc[NAME_LEN];
	char msg[LONG_MSG_LEN];
	int swap = ink_kind(ck, a) < ink_kind(ck, c);

	ink_name(ck, swap ? c : a, na, sizeof na);
	ink_name(ck, swap ? a : c, nc, sizeof nc);
	(void)snprintf(msg, sizeof msg,
		       "on the %s silkscreen, %s and %s overlap",
		       bottom ? "bottom" : "top", na, nc);
	fault(ck, msg, at[0], at[1]);
}

// No ink of another thing of the silkscreen of its side over the filled
// polygon s of part q, of box fb, as check_ink tells strokes: a stroke
// of another part's graphics, a designator (its own part's too) or a
// text statement's writing, nearer it than half its width by more than
// INK_TOUCH; or a later part's fill (sets[o][i] filled polygon i
// of part o).  One fault for each two things, told marking the things
// told.
static void fill_cross(struct check *ck, size_t q, const struct pg_set *s,
		       const double fb[4], const struct pcb_strokes *ss,
		       char *told, struct pg_set *const *sets)
{
	const struct pcb *b = &ck->b;
	int bottom = b->part[q].bottom;

	for (size_t i = 0; i < ss->n; i++) {
		const struct pcb_stroke *t = &ss->s[i];
		size_t o = ink_owner(ck, t);
		const struct pcb_seg g = { { t->x0, t->y0 }, { t->x1, t->y1 } };
		struct pcb_piece ink = pcb_new_piece(
			-1, 0, g, fmax(t->w - (2 * INK_TOUCH), 0));
		double tb[4];
		double at[2];

		piece_box(&ink, tb);
		if (t->bottom != bottom || t->ref == 2 || o == q || told[o] ||
		    boxes_apart(fb, tb, 0) ||
		    fill_gap(s, &ink, t->x0, t->y0) > 0) {
			continue;
		}
		told[o] = 1;
		at[0] = t->x0;
		at[1] = t->y0;
		tell_fill_cross(ck, bottom, q, o, at);
	}
	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *p = &b->part[o];

		for (size_t i = 0; o > q && !told[o] && sets[o] &&
				   p->bottom == bottom && i < p->fp->nfill;
		     i++) {
			struct pg_set c = pg_op(s, &sets[o][i], PG_COMMON);

			if (c.n) {
				const double at[2] = {
					(double)c.r[0].p[0].x * PG_UNIT,
					(double)c.r[0].p[0].y * PG_UNIT
				};

				told[o] = 1;
				tell_fill_cross(ck, bottom, q, o, at);
			}
			pg_free(&c);
		}
	}
}

// The filled polygons of the silkscreen of each part: none past the
// outline or in a cutout but of a part rule edge excepts, none within
// rule silkgap of a mask opening or an unplated hole (one fault a part
// for each), none under the ink of another thing of its side
// (fill_cross), none narrower than rule silkwidth.
static void check_silk_fills(struct check *ck, const struct openings *os,
			     const struct pcb_strokes *ss, const struct ink *k)
{
	size_t np = ck->b.npart;
	struct pg_set **sets = pcb_alloc((np + 1) * sizeof *sets);
	char *told = pcb_alloc(k->nown + 1);

	for (size_t q = 0; q < np; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t i = 0; p->placed && p->fp && i < p->fp->nfill;
		     i++) {
			if (!sets[q]) {
				sets[q] = pcb_alloc(p->fp->nfill *
						    sizeof *sets[q]);
			}
			sets[q][i] = pcb_fill_set(p, i);
		}
	}

	for (size_t q = 0; q < np; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		int edge = is_except(ck, p->name);
		int near = 0;

		memset(told, 0, k->nown + 1);
		for (size_t i = 0; sets[q] && i < p->fp->nfill; i++) {
			const struct pg_set *s = &sets[q][i];
			double fb[4] = { FAR, FAR, -FAR, -FAR };

			for (size_t r = 0; r < s->n; r++) {
				for (int j = 0; j < 4; j++) {
					double v = (double)s->r[r].box[j] *
						   PG_UNIT;

					fb[j] = j < 2 ? fmin(fb[j], v) :
							fmax(fb[j], v);
				}
			}
			edge = edge || fill_edge(ck, q, s);
			near = near || fill_near_pad(ck, q, s, fb, os);
			fill_cross(ck, q, s, fb, ss, told, sets);
			fill_width(ck, q, i, s);
		}
	}
	for (size_t q = 0; q < np; q++) {
		for (size_t i = 0; sets[q] && i < ck->b.part[q].fp->nfill;
		     i++) {
			pg_free(&sets[q][i]);
		}
		free(sets[q]);
	}
	free((void *)sets);
	free(told);
}

// Warns of each character of the text t, of the thing named what, of
// line, that the font draws as ? (stroke_missing).
static void glyph_warn(struct check *ck, int line, const char *what,
		       const char *t)
{
	char lack[NAME_LEN];
	size_t at = 0;

	while (stroke_missing(t, &at, lack, sizeof lack)) {
		tell(ck, "%s:%d: warning: %s has %s; drawn as ?\n", ck->b.file,
		     line, what, lack);
	}
}

// Warns of each designator on the silkscreen, by the line of the netlist
// statement, and each text statement, by its line, that has a character
// the font draws as ?.
static void check_glyphs(struct check *ck, const struct pcb_strokes *ss)
{
	const struct pcb *b = &ck->b;
	char what[NAME_LEN];
	for (size_t i = 0; i < ss->nt; i++) {
		(void)snprintf(what, sizeof what, "the designator of %s",
			       label(ck, &b->part[ss->t[i].part]));
		glyph_warn(ck, b->netline, what, ss->t[i].text);
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int a = st->n - 1;
		char *t = NULL;

		if (strcmp(st->w[0], "text") != 0) {
			continue;
		}
		// TEXT is the words before the last at.
		while (a > 1 && strcmp(st->w[a], "at") != 0) {
			a--;
		}
		t = pcb_words(st->w + 1, a - 1);
		(void)snprintf(what, sizeof what, "the text %s", t);
		glyph_warn(ck, st->line, what, t);
		free(t);
	}
}

// The silkscreen against the openings of the mask: one fault a part.
static void check_silk(struct check *ck)
{
	struct pcb_strokes ss = pcb_silk(&ck->b);
	const struct pcb_stroke *s = ss.s;
	size_t off = (size_t)-1;

	struct ink k = ink_of(ck, &ss);
	struct openings os = make_openings(ck);

	check_room(ck, &ss);
	for (size_t i = 0; i < ss.noff; i++) {
		const struct pcb_part *p = &ck->b.part[ss.off[i]];

		tell(ck,
		     "%s: note: the designator of %s finds no clear place "
		     "near its part, and is left off the silkscreen; it "
		     "stays in the placement file and the bill of materials; "
		     "a ref statement places it, else ref %s off says so\n",
		     ck->b.file, label(ck, p), p->name);
	}
	check_glyphs(ck, &ss);
	check_refs(ck, &ss);
	check_shrunk(ck, &ss);
	check_ref_edge(ck, &ss);
	check_silk_size(ck, &ss, &k);
	check_ink(ck, &ss, &k);
	check_ink_edge(ck, &ss, &k);
	check_silk_fills(ck, &os, &ss, &k);
	free_ink(&k);
	for (size_t i = 0; i < ss.n; i++) {
		const double seg[4] = { s[i].x0, s[i].y0, s[i].x1, s[i].y1 };

		// A text statement's on the board, off its cutouts: once.
		if (s[i].part >= ck->b.npart && s[i].part != off &&
		    pcb_edge_dist(&ck->b, 0, seg, s[i].w / 2, NULL) < 0) {
			char msg[MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "the silkscreen of %s is off the board "
				       "or over a cutout",
				       silk_of(ck, &s[i]));
			fault(ck, msg, s[i].x0, s[i].y0);
			off = s[i].part;
		}
		if (silk_near_pad(ck, &ss, i, &os)) {
			while (i + 1 < ss.n && s[i + 1].part == s[i].part &&
			       s[i + 1].ref == s[i].ref) {
				i++;
			}
		}
	}
	free_openings(&os);
	free(ss.s);
	free(ss.t);
	free(ss.off);
}

// Whether pads k and m of part q are pads of one net tie (tie,
// pcbfp(5)), whose own copper may join them across nets.
static int tied(const struct pcb *b, size_t q, size_t k, size_t m)
{
	const struct fp *f = b->part[q].fp;

	return f && k != m && f->pad[k].tie && f->pad[k].tie == f->pad[m].tie;
}

// Whether pieces a and c of copper are two pads of one net tie.
static int tie_pieces(const struct check *ck, const struct pcb_piece *a,
		      const struct pcb_piece *c)
{
	return a->part >= 0 && a->part == c->part && a->pad >= 0 &&
	       c->pad >= 0 && !a->via && !c->via &&
	       tied(&ck->b, (size_t)a->part, (size_t)a->pad, (size_t)c->pad);
}

// Whether pieces i and j of copper are two pads of one pin of one part
// (a tab and a lead of one number) that its footprint says join inside
// the part (joined, pcbfp(5)).
static int one_pin(const struct check *ck, size_t i, size_t j)
{
	const struct pcb_piece *a = &ck->items[i];
	const struct pcb_piece *b = &ck->items[j];
	const struct fp *f = NULL;

	if (a->part < 0 || a->part != b->part || a->pad < 0 || b->pad < 0 ||
	    a->pad == b->pad || a->via || b->via) {
		return 0;
	}
	f = ck->b.part[a->part].fp;
	return f->pad[a->pad].joined &&
	       !strcmp(f->pad[a->pad].name, f->pad[b->pad].name);
}

// The number of pad k of part q among the pads of its pin, from 1.
static int pad_number(const struct check *ck, size_t q, size_t k)
{
	const struct fp *f = ck->b.part[q].fp;
	int n = 1;

	for (size_t i = 0; i < k; i++) {
		n += !strcmp(f->pad[i].name, f->pad[k].name);
	}
	return n;
}

// The pads of a pin on a net that no joined record says join inside
// the part: each joined to the pin's first pad by the copper of the
// board, else a fault; then one, so the net is told whole.
static void check_unjoined(struct check *ck)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *a = &ck->items[i];
		const struct pcb_part *p = NULL;
		const struct fp_pad *pa = NULL;

		if (a->part < 0 || a->pad < 0 || a->via || a->net < 0) {
			continue;
		}
		p = &ck->b.part[a->part];
		pa = &p->fp->pad[a->pad];
		if (pa->joined ||
		    pad_number(ck, (size_t)a->part, (size_t)a->pad) != 1) {
			continue;
		}
		for (size_t j = i + 1; j < ck->nitems; j++) {
			const struct pcb_piece *o = &ck->items[j];
			char msg[MSG_LEN];
			char hint[HINT_LEN];

			if (o->part != a->part || o->pad < 0 || o->via ||
			    strcmp(p->fp->pad[o->pad].name, pa->name) != 0 ||
			    find(ck, i) == find(ck, j)) {
				continue;
			}
			(void)snprintf(msg, sizeof msg,
				       "pads %s.%s/1 and %s.%s/%d (%s) of one "
				       "pin are joined neither inside the part "
				       "nor by copper",
				       p->name, pa->name, p->name, pa->name,
				       pad_number(ck, (size_t)o->part,
						  (size_t)o->pad),
				       pcb_ref(p));
			(void)snprintf(hint, sizeof hint,
				       "; if they join inside, joined %s in "
				       "footprint %s",
				       pa->name, p->fp->name);
			fault_hint(ck, msg, (a->ax + a->bx + o->ax + o->bx) / 4,
				   (a->ay + a->by + o->ay + o->by) / 4, hint);
			ck->up[find(ck, j)] = find(ck, i);
		}
	}
}

// The class clearance pieces a and c, of two nets, keep: the larger of
// their nets' (pcb_net), past rule clearance; 0 for none.
static double class_gap(const struct check *ck, const struct pcb_piece *a,
			const struct pcb_piece *c, const char **klass)
{
	double d = 0;

	for (int i = 0; i < 2; i++) {
		int n = (i ? c : a)->net;

		if (n >= 0 && ck->b.net[n].clearance > ck->b.clearance &&
		    ck->b.net[n].clearance > d) {
			d = ck->b.net[n].clearance;
			*klass = ck->b.net[n].klass;
		}
	}
	return d;
}

// Tells pieces a and c of copper, of two nets on one layer, gap g apart,
// if nearer than the clearance of the class of either net; returns
// whether it told them.
static int class_clear(struct check *ck, const struct pcb_piece *a,
		       const struct pcb_piece *c, double g)
{
	const char *klass = NULL;
	double d = class_gap(ck, a, c, &klass);
	char msg[MSG_LEN];

	if (!(g < d - SLACK)) {
		return 0;
	}
	(void)snprintf(msg, sizeof msg,
		       "%s and %s are %.3f mm apart, under class %s "
		       "clearance %.3f",
		       a->what, c->what, g, klass, d);
	fault(ck, msg, (a->ax + c->ax) / 2, (a->ay + c->ay) / 2);
	return 1;
}

// The most gap pair_gap does anything about: touching, the clearance,
// a class's or rule holegap; and PCB_SLACK more, for the rounding of
// the gap measured.
static double pair_reach(const struct check *ck)
{
	double d = fmax(TOUCH, fmax(ck->b.clearance, ck->b.holegap) - SLACK);

	for (size_t n = 0; n < ck->b.nnet; n++) {
		d = fmax(d, ck->b.net[n].clearance - SLACK);
	}
	return d + SLACK;
}

// Whether pieces a and c of copper, touching on a layer they share,
// only graze: a pad and a track or via of its net on it that do not
// join it soundly (pcb_joins_pad).
static int grazes(const struct pcb_piece *a, const struct pcb_piece *c)
{
	if (a->net < 0 || a->net != c->net || (a->part < 0) == (c->part < 0)) {
		return 0;
	}
	return a->part >= 0 ? !pcb_joins_pad(*a, *c) : !pcb_joins_pad(*c, *a);
}

// Joins pieces i and j of copper that touch, but for a graze (grazes),
// kept for check_pieces; tells them if they are of
// two nets and nearer than the clearance (of a class, class_clear), or
// the plated hole of either nearer the copper of the other than rule
// holegap.
static void pair_gap(struct check *ck, size_t i, size_t j)
{
	const struct pcb_piece *a = &ck->items[i];
	const struct pcb_piece *b = &ck->items[j];
	double g = NAN;

	// The pads of a net tie join only as check_ties has it.
	if (!pcb_same_layer(a, b) || tie_pieces(ck, a, b)) {
		return;
	}
	g = pcb_gap(a, b);
	if (g <= TOUCH && grazes(a, b)) {
		ck->graze = pcb_grow(ck->graze, ck->ngraze, sizeof *ck->graze);
		ck->graze[ck->ngraze][0] = i;
		ck->graze[ck->ngraze++][1] = j;
	} else if (g <= TOUCH) {
		ck->up[find(ck, i)] = find(ck, j);
	} else if (a->net != b->net && g < ck->b.clearance - SLACK) {
		char msg[MSG_LEN];

		(void)snprintf(msg, sizeof msg, "%s and %s are %.3f mm apart",
			       a->what, b->what, g);
		fault(ck, msg, (a->ax + b->ax) / 2, (a->ay + b->ay) / 2);
	} else if (a->net != b->net && class_clear(ck, a, b, g)) {
		return;
	} else if (a->net != b->net && g < ck->b.holegap - SLACK &&
		   pcb_hole_gap(&ck->b, a, b) < ck->b.holegap - SLACK) {
		char msg[MSG_LEN];

		(void)snprintf(msg, sizeof msg,
			       "%s and %s are %.3f mm apart hole to copper, "
			       "under rule holegap %.3f",
			       a->what, b->what, pcb_hole_gap(&ck->b, a, b),
			       ck->b.holegap);
		fault(ck, msg, (a->ax + b->ax) / 2, (a->ay + b->ay) / 2);
	}
}

// Whether piece a of copper stands in region r, as it is cut round the
// regions before it (pcb_region_holds): a pad's middle, an end of a
// track, or a via or hole whole.
static int in_region(const struct check *ck, const struct pcb_piece *a,
		     const struct pcb_region *r)
{
	double g = a->rect ? 0 : a->r - SLACK;

	if (a->rect || a->layer < 0) {
		return pcb_region_holds(&ck->b, r, (a->ax + a->bx) / 2,
					(a->ay + a->by) / 2, g);
	}
	return pcb_region_holds(&ck->b, r, a->ax, a->ay, 0) ||
	       pcb_region_holds(&ck->b, r, a->bx, a->by, 0);
}

// Joins piece i of copper to the regions of the planes it joins (their
// nodes from base): of its net, a hole or a via that stands in the
// region, or a pad or track in it on its layer; but a pad the plane
// relieves joins it by its neck alone.
static void join_planes(struct check *ck, size_t i, size_t base)
{
	const struct pcb_piece *a = &ck->items[i];

	for (size_t l = 0; l < ck->b.nregion; l++) {
		const struct pcb_region *r = &ck->b.region[l];

		if (a->net >= 0 && r->net == a->net && !r->area &&
		    (a->layer < 0 || a->layer == r->layer) &&
		    in_region(ck, a, r) &&
		    !(a->part >= 0 &&
		      pcb_relieved(&ck->b, (size_t)a->part, (size_t)a->pad))) {
			ck->up[find(ck, i)] = find(ck, base + l);
		}
	}
}

// Joins the copper of the net of area r, laid as a, that stands on one
// piece of it (its nodes from base): a pad or a hole to each piece that
// holds it (pcb_pad_pieces), a via by its center, a track by either
// end.  A piece holding nothing of its net is dropped (pcb_areas)
// without a word, as KiCad removes a zone's islands.
static void join_area(struct check *ck, const struct pcb_region *r,
		      const struct pcb_area *a, size_t base)
{
	char *on = pcb_alloc(a->cut.npiece + 1);

	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *it = &ck->items[i];
		long p = -1;
		long q = -1;

		if (it->net != r->net || r->net < 0 ||
		    (it->layer >= 0 && it->layer != r->layer)) {
			continue;
		}
		if (it->part >= 0) {
			const struct pcb_end e = { (size_t)it->part,
						   (size_t)it->pad };

			memset(on, 0, a->cut.npiece + 1);
			pcb_pad_pieces(&ck->b, &a->cut, r->layer, e, on);
			for (size_t k = 0; k < a->cut.npiece; k++) {
				if (on[k]) {
					ck->up[find(ck, i)] =
						find(ck, base + k);
				}
			}
		} else if (!it->rect && it->layer >= 0) {
			p = pg_piece_at(&a->cut, it->ax, it->ay);
			q = pg_piece_at(&a->cut, it->bx, it->by);
		} else {
			p = pg_piece_at(&a->cut, (it->ax + it->bx) / 2,
					(it->ay + it->by) / 2);
		}
		if (p >= 0) {
			ck->up[find(ck, i)] = find(ck, base + (size_t)p);
		}
		if (q >= 0) {
			ck->up[find(ck, i)] = find(ck, base + (size_t)q);
		}
	}
	free(on);
}

// Joins the copper each area joins, its nodes after those of ck->up
// so far, n of them.
static void join_areas(struct check *ck, size_t n)
{
	const struct pcb_area *a = ck->areas;

	for (size_t l = 0; l < ck->b.nregion; l++) {
		const struct pcb_region *r = &ck->b.region[l];

		if (!r->area) {
			continue;
		}
		ck->up = pcb_grow(ck->up, n + a[l].cut.npiece + 1,
				  sizeof *ck->up);
		for (size_t k = n; k <= n + a[l].cut.npiece; k++) {
			ck->up[k] = k;
		}
		join_area(ck, r, &a[l], n);
		n += a[l].cut.npiece + 1;
	}
}

// A via of a plane's net that no copper joins to a region of the plane:
// it stands in none, and no track leads from it to one.
static void lost_vias(struct check *ck, size_t base)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *a = &ck->items[i];
		int in = 0;

		if (!a->via || ck->b.net[a->net].plane < 0) {
			continue;
		}
		for (size_t l = 0; !in && l < ck->b.nregion; l++) {
			in = ck->b.region[l].net == a->net &&
			     find(ck, i) == find(ck, base + l);
		}
		if (!in) {
			char msg[MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "a via of %s stands in no region of "
				       "its plane, and no track joins it to "
				       "one",
				       ck->b.net[a->net].name);
			fault(ck, msg, a->ax, a->ay);
		}
	}
}

// Whether the connection between the pads of keys ka and kb, either way
// round, lies whole on an area of its net on layer ly: it is in the
// layout, has no track left, and its net has an area there, which took
// its track off.
static int on_in_area(const struct pcb *b, const char *ka, const char *kb,
		      int ly)
{
	for (size_t i = 0; i < b->nlink; i++) {
		const struct pcb_link *l = &b->link[i];
		int bare = 1;

		if (!((!strcmp(l->a, ka) && !strcmp(l->b, kb)) ||
		      (!strcmp(l->a, kb) && !strcmp(l->b, ka)))) {
			continue;
		}
		for (size_t t = 0; bare && t < b->ntrack; t++) {
			bare = b->track_[t].link != (int)i || !b->track_[t].n;
		}
		for (size_t r = 0; bare && r < b->nregion; r++) {
			if (b->region[r].area && b->region[r].net == l->net &&
			    b->region[r].layer == ly) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether an on LAYER PIN PIN statement names the two pads of link l,
// either way round: its layer, not that of on LAYER NET, holds there.
static int on_pair(const struct pcb *b, const struct pcb_link *l)
{
	int hit = 0;

	for (size_t s = 0; !hit && s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		char *k[2] = { NULL, NULL };

		if (strcmp(st->w[0], "on") != 0 || st->n != 4 ||
		    !pcb_pin(b, st->w[2], &p[0]) ||
		    !pcb_pin(b, st->w[3], &p[1])) {
			continue;
		}
		k[0] = pcb_pad_key(b, p[0].part, p[0].pad);
		k[1] = pcb_pad_key(b, p[1].part, p[1].pad);
		hit = (!strcmp(l->a, k[0]) && !strcmp(l->b, k[1])) ||
		      (!strcmp(l->a, k[1]) && !strcmp(l->b, k[0]));
		free(k[0]);
		free(k[1]);
	}
	return hit;
}

// The on statements kept: no track of the net of on LAYER NET on
// another layer, but the neck of a pad's via and a connection an on
// LAYER PIN PIN names; and a track on LAYER between the two pins of on
// LAYER PIN PIN, or none, taken off where it lay whole on an area of
// its net there.
static void check_on(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		int ly = st->n > 2 ? pcb_layer(b, st->w[1]) : -1;
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		char *k[2] = { NULL, NULL };
		char msg[LONG_MSG_LEN];
		int made = 0;

		if (strcmp(st->w[0], "on") != 0 || ly < 0) {
			continue;
		}
		if (st->n == 4 && pcb_pin(b, st->w[2], &p[0]) &&
		    pcb_pin(b, st->w[3], &p[1])) {
			k[0] = pcb_pad_key(b, p[0].part, p[0].pad);
			k[1] = pcb_pad_key(b, p[1].part, p[1].pad);
		}
		for (size_t i = 0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];
			const struct pcb_link *l =
				t->link >= 0 ? &b->link[t->link] : NULL;

			if (!l || !strcmp(l->b, "via") || !t->n) {
				continue;
			}
			// Either way round: the pad with no via of its own
			// is joined to the other's.
			if (k[0] &&
			    ((!strcmp(l->a, k[0]) && !strcmp(l->b, k[1])) ||
			     (!strcmp(l->a, k[1]) && !strcmp(l->b, k[0])))) {
				made = made || t->layer == ly;
			}
			if (st->n == 3 && t->layer != ly &&
			    !strcmp(b->net[t->net].name, st->w[2]) &&
			    !on_pair(b, l)) {
				(void)snprintf(msg, sizeof msg,
					       "a track of %.200s runs on %s "
					       "where line %d (%.300s) says %s",
					       st->w[2],
					       b->layer[t->layer].name,
					       st->line, "on LAYER NET",
					       st->w[1]);
				hint_fault(ck, st, msg, t->xy[0], t->xy[1]);
				break;
			}
		}
		if (k[0] && !made) {
			made = on_in_area(b, k[0], k[1], ly);
		}
		if (k[0] && !made) {
			struct pcb_spot sp;

			pcb_spot(b, &b->part[p[0].part], p[0].pad, &sp);
			(void)snprintf(msg, sizeof msg,
				       "line %d: no track on %s joins %.300s "
				       "to %.300s",
				       st->line, st->w[1], st->w[2], st->w[3]);
			hint_fault(ck, st, msg, sp.x, sp.y);
		}
		free(k[0]);
		free(k[1]);
	}
}

// Whether track u of the layout is run r, layer and points, within ON.
static int run_is(const struct pcb_track *u, const struct pcb_trackrun *r,
		  double at[2])
{
	size_t n = u->n < r->n ? u->n : r->n;

	at[0] = r->xy[0];
	at[1] = r->xy[1];
	for (size_t j = 0; j < n; j++) {
		if (hypot(u->xy[2 * j] - r->xy[2 * j],
			  u->xy[(2 * j) + 1] - r->xy[(2 * j) + 1]) > ON) {
			at[0] = r->xy[2 * j];
			at[1] = r->xy[(2 * j) + 1];
			return 0;
		}
	}
	return u->layer == r->layer && u->n == r->n;
}

// Whether the copper of connection l is the runs of a track statement,
// nrun of them at run, of width w: its tracks the runs in order, its
// vias at their joints; the first point that differs goes to at.
static int link_is(const struct pcb *b, long l, const struct pcb_trackrun *run,
		   size_t nrun, double w, double at[2])
{
	size_t r = 0;
	size_t v = 0;

	at[0] = run[0].xy[0];
	at[1] = run[0].xy[1];
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *u = &b->track_[i];

		if (u->link != l) {
			continue;
		}
		if (r >= nrun || fabs(u->w - w) > ON ||
		    !run_is(u, &run[r], at)) {
			return 0;
		}
		r++;
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *u = &b->via[i];
		int joint = 0;

		if (u->link != l) {
			continue;
		}
		for (size_t k = 0; k + 1 < nrun; k++) {
			const double *e = &run[k].xy[(2 * run[k].n) - 2];

			joint = joint || hypot(u->x - e[0], u->y - e[1]) <= ON;
		}
		if (!joint) {
			at[0] = u->x;
			at[1] = u->y;
			return 0;
		}
		v++;
	}
	return r == nrun && v + 1 == nrun;
}

// The track statements (pcb(5)): each a connection of the layout between
// its two pins whose copper is exactly what it says, else a fault: none
// joins them, or it is changed.  One whose parts have no place is told
// by them.
static void check_tracks(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		struct pcb_trackst t;
		struct pcb_trackrun *run = NULL;
		size_t nrun = 0;
		char why[LONG_MSG_LEN / 2];
		char msg[LONG_MSG_LEN];
		char *k[2] = { NULL, NULL };
		long l = -1;
		double at[2] = { 0, 0 };

		if (!pcb_trackst(b, st, &t, NULL, 0)) {
			continue; // Told by the reader.
		}
		if (!b->part[t.pin[0].part].placed ||
		    !b->part[t.pin[1].part].placed || !b->part[t.part].placed) {
			pcb_free_trackst(&t);
			continue;
		}
		run = pcb_alloc((t.n + 1) * sizeof *run);
		if (!pcb_trackst_runs(b, &t, run, &nrun, why, sizeof why)) {
			struct pcb_spot sp;

			pcb_spot(b, &b->part[t.pin[0].part], t.pin[0].pad, &sp);
			(void)snprintf(msg, sizeof msg, "line %d: %s", st->line,
				       why);
			fault(ck, msg, sp.x, sp.y);
			free(run);
			pcb_free_trackst(&t);
			continue;
		}
		k[0] = pcb_pad_key(b, t.pin[0].part, t.pin[0].pad);
		k[1] = pcb_pad_key(b, t.pin[1].part, t.pin[1].pad);
		for (size_t i = 0; l < 0 && i < b->nlink; i++) {
			const struct pcb_link *c = &b->link[i];

			if (c->net == t.net && !c->tee &&
			    ((!strcmp(c->a, k[0]) && !strcmp(c->b, k[1])) ||
			     (!strcmp(c->a, k[1]) && !strcmp(c->b, k[0])))) {
				l = (long)i;
			}
		}
		if (l < 0) {
			(void)snprintf(msg, sizeof msg,
				       "line %d: no track joins %.300s to "
				       "%.300s as its track statement says",
				       st->line, st->w[1], st->w[2]);
			fault(ck, msg, run[0].xy[0], run[0].xy[1]);
		} else if (!link_is(b, l, run, nrun,
				    pcb_link_width(b, t.net, k[0], k[1]), at)) {
			(void)snprintf(msg, sizeof msg,
				       "line %d: the track of %.300s to %.300s "
				       "is not as its track statement says",
				       st->line, st->w[1], st->w[2]);
			fault(ck, msg, at[0], at[1]);
		}
		for (size_t r = 0; r < nrun; r++) {
			free(run[r].xy);
		}
		free(run);
		free(k[0]);
		free(k[1]);
		pcb_free_trackst(&t);
	}
}

// Piece a of copper against the edge: the outline and the cutouts, but
// for the parts it excepts.
static void edge_gap(struct check *ck, const struct pcb_piece *a)
{
	const double seg[4] = { a->ax, a->ay, a->bx, a->by };
	char msg[MSG_LEN];
	double at[2];
	double d = NAN;

	if ((a->layer < 0 && !(a->r > 0)) ||
	    (a->part >= 0 && is_except(ck, ck->b.part[a->part].name))) {
		return;
	}
	d = pcb_edge_dist(&ck->b, a->rect, seg, a->rect ? 0 : a->r, at);
	if (d < -SLACK) {
		(void)snprintf(msg, sizeof msg, "%s runs past the edge",
			       a->what);
		fault(ck, msg, at[0], at[1]);
	} else if (d < ck->b.edge - SLACK) {
		(void)snprintf(msg, sizeof msg,
			       "%s is nearer the edge than %.3f mm", a->what,
			       ck->b.edge);
		fault(ck, msg, at[0], at[1]);
	}
}

// Whether item i counts for the pieces of net k: a pad, track or via of
// it.
static int of_net(const struct check *ck, size_t i, size_t k)
{
	const struct pcb_piece *it = &ck->items[i];

	return it->net == (int)k && it->rect + (it->r > 0) != 0;
}

// Adds to msg, of size n, the first graze (grazes) from the piece of
// root r to another piece, "; a track (via) only grazes pad PART.PAD
// (REF)", its place to at: the point of the copper nearest the pad's
// middle.
static void graze_said(struct check *ck, size_t r, char *msg, size_t n,
		       double at[2])
{
	for (size_t g = 0; g < ck->ngraze; g++) {
		const struct pcb_piece *a = &ck->items[ck->graze[g][0]];
		const struct pcb_piece *c = &ck->items[ck->graze[g][1]];
		size_t m = strlen(msg);
		double u = 0;
		double x = 0;
		double y = 0;
		double dx = 0;
		double dy = 0;

		if ((find(ck, ck->graze[g][0]) == r) ==
		    (find(ck, ck->graze[g][1]) == r)) {
			continue;
		}
		if (a->part < 0) {
			const struct pcb_piece *t = a;

			a = c;
			c = t;
		}
		x = (a->ax + a->bx) / 2;
		y = (a->ay + a->by) / 2;
		dx = c->bx - c->ax;
		dy = c->by - c->ay;
		if ((dx * dx) + (dy * dy) > 0) {
			u = (((x - c->ax) * dx) + ((y - c->ay) * dy)) /
			    ((dx * dx) + (dy * dy));
			u = fmin(fmax(u, 0), 1);
		}
		(void)snprintf(msg + m, n - m, "; %s only grazes pad %s",
			       c->via ? "a via" : "a track",
			       pad_name(ck, (size_t)a->part, (size_t)a->pad));
		at[0] = c->ax + (u * dx);
		at[1] = c->ay + (u * dy);
		return;
	}
}

// Each net one piece, else each piece apart from its largest (of the
// most items, the first on a tie) told by its first copper; a net that
// waits whole for parts not placed (of no plane) may be in pieces.
static void check_pieces(struct check *ck)
{
	size_t *size = NULL;
	size_t nroot = 0;

	for (size_t i = 0; i < ck->nitems; i++) {
		size_t r = find(ck, i);

		nroot = r >= nroot ? r + 1 : nroot;
	}
	size = pcb_alloc((nroot + 1) * sizeof *size);
	for (size_t i = 0; i < ck->nitems; i++) {
		if (ck->items[i].net >= 0 &&
		    of_net(ck, i, (size_t)ck->items[i].net)) {
			size[find(ck, i)]++;
		}
	}
	for (size_t k = 0; k < ck->b.nnet; k++) {
		size_t root = (size_t)-1;

		if (ck->b.net[k].waits && ck->b.net[k].plane < 0) {
			continue;
		}
		for (size_t i = 0; i < ck->nitems; i++) {
			if (of_net(ck, i, k) &&
			    (root == (size_t)-1 ||
			     size[find(ck, i)] > size[root])) {
				root = find(ck, i);
			}
		}
		// Each piece apart, by its first copper: a size of none marks
		// a piece told.
		for (size_t i = 0; root != (size_t)-1 && i < ck->nitems; i++) {
			const struct pcb_piece *it = &ck->items[i];
			char msg[MSG_LEN];
			double at[2] = { it->ax, it->ay };

			if (!of_net(ck, i, k) || find(ck, i) == root ||
			    !size[find(ck, i)]) {
				continue;
			}
			size[find(ck, i)] = 0;
			(void)snprintf(msg, sizeof msg,
				       "%s is not joined to the rest of net %s",
				       it->what, ck->b.net[k].name);
			graze_said(ck, find(ck, i), msg, sizeof msg, at);
			fault(ck, msg, at[0], at[1]);
		}
	}
	free(size);
}

// No piece of two nets: the first short told.
static void check_shorts(struct check *ck)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *a = &ck->items[i];

		for (size_t j = i + 1; j < ck->nitems; j++) {
			const struct pcb_piece *b = &ck->items[j];

			if (a->net != b->net && a->net >= 0 && b->net >= 0 &&
			    find(ck, i) == find(ck, j)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "nets %s and %s are shorted",
					       ck->b.net[a->net].name,
					       ck->b.net[b->net].name);
				fault(ck, msg, a->ax, a->ay);
				return;
			}
		}
	}
}

// Whether regions o and r, of one net on one layer, overlap, as they
// are cut round the regions before them (their cut).
static int regions_meet(const struct check *ck, const struct pcb_region *o,
			const struct pcb_region *r)
{
	struct pg_set both;
	int meet = 0;

	if (o->net != r->net || o->layer != r->layer || o->area || r->area ||
	    o->box[0] >= r->box[2] || r->box[0] >= o->box[2] ||
	    o->box[1] >= r->box[3] || r->box[1] >= o->box[3]) {
		return 0;
	}
	(void)ck;
	both = pg_op(&o->cut, &r->cut, PG_COMMON);
	meet = both.n > 0;
	pg_free(&both);
	return meet;
}

// Marks in reach the pads of net tie q that its pad k joins: pads of
// its tie record touching on a layer, directly or through others.
static void tie_reach(const struct check *ck, size_t q, size_t k, char *reach)
{
	const struct fp *f = ck->b.part[q].fp;
	int grew = 1;

	reach[k] = 1;
	while (grew) {
		grew = 0;
		for (size_t i = 0; i < f->npad; i++) {
			struct pcb_piece a;

			if (!reach[i]) {
				continue;
			}
			a = pcb_pad_piece(&ck->b, q, i);
			for (size_t j = 0; j < f->npad; j++) {
				struct pcb_piece c;

				if (reach[j] || !tied(&ck->b, q, i, j)) {
					continue;
				}
				c = pcb_pad_piece(&ck->b, q, j);
				if (pcb_same_layer(&a, &c) &&
				    pcb_gap(&a, &c) <= TOUCH) {
					reach[j] = 1;
					grew = 1;
				}
			}
		}
	}
}

// Pad k of net tie q, on net n, against the pads of its tie record
// after it, of other pins, reach those its pads join (tie_reach): on
// net n too, or not joined, a fault, the first only.
static void tie_pad(struct check *ck, size_t q, size_t k, int n,
		    const char *reach)
{
	const struct pcb_part *p = &ck->b.part[q];
	const struct fp *f = p->fp;
	char msg[MSG_LEN];

	for (size_t m = k + 1; m < f->npad; m++) {
		const char *pk = f->pad[k].name;
		const char *pm = f->pad[m].name;

		if (!tied(&ck->b, q, k, m) || !strcmp(pk, pm)) {
			continue;
		}
		if (pcb_net_of(&ck->b, q, m) == n) {
			(void)snprintf(msg, sizeof msg,
				       "pins %s and %s of net tie %s are both "
				       "on net %s",
				       pk, pm, label(ck, p), ck->b.net[n].name);
		} else if (!reach[m]) {
			(void)snprintf(msg, sizeof msg,
				       "net tie %s: its pads do not join pins "
				       "%s and %s",
				       label(ck, p), pk, pm);
		} else {
			continue;
		}
		fault(ck, msg, p->x, p->y);
		return;
	}
}

// Each net tie placed: the pins of each tie record each on a net of
// its own, and its pads, as the footprint draws them, joining them all.
static void check_ties(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		const struct fp *f = p->fp;
		char *reach = NULL;

		if (!p->placed || !f || !f->ntie) {
			continue;
		}
		reach = pcb_alloc(f->npad + 1);
		for (size_t k = 0; k < f->npad; k++) {
			int n = pcb_net_of(&ck->b, q, k);

			if (!f->pad[k].tie) {
				continue;
			}
			if (n < 0) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "pin %s of net tie %s is on no "
					       "net",
					       f->pad[k].name, label(ck, p));
				fault(ck, msg, p->x, p->y);
				continue;
			}
			memset(reach, 0, f->npad + 1);
			tie_reach(ck, q, k, reach);
			tie_pad(ck, q, k, n, reach);
		}
		free(reach);
	}
}

static void check_copper(struct check *ck)
{
	size_t nplane = ck->b.nregion;
	size_t base = ck->nitems;
	double reach = pair_reach(ck);
	double(*boxes)[4] = NULL;

	// The items, then one node for each region of a plane.
	ck->up = pcb_alloc((ck->nitems + nplane + 1) * sizeof *ck->up);
	for (size_t i = 0; i < ck->nitems + nplane; i++) {
		ck->up[i] = i;
	}
	// The regions of one net on one layer whose copper overlaps are one
	// copper.
	for (size_t i = 0; i < nplane; i++) {
		for (size_t j = 0; j < i; j++) {
			if (regions_meet(ck, &ck->b.region[j],
					 &ck->b.region[i])) {
				ck->up[find(ck, base + i)] = find(ck, base + j);
			}
		}
	}
	// Two pieces whose boxes stand farther apart than pair_gap looks
	// are no pair to it.
	boxes = pcb_alloc((ck->nitems + 1) * sizeof *boxes);
	for (size_t i = 0; i < ck->nitems; i++) {
		piece_box(&ck->items[i], boxes[i]);
	}
	for (size_t i = 0; i < ck->nitems; i++) {
		for (size_t j = i + 1; j < ck->nitems; j++) {
			if (!boxes_apart(boxes[i], boxes[j], reach)) {
				pair_gap(ck, i, j);
			}
			if (one_pin(ck, i, j)) {
				ck->up[find(ck, i)] = find(ck, j);
			}
		}
		join_planes(ck, i, base);
		edge_gap(ck, &ck->items[i]);
	}
	free(boxes);
	join_areas(ck, ck->nitems + nplane);
	lost_vias(ck, base);
	check_unjoined(ck);
	check_pieces(ck);
	check_shorts(ck);
	check_ties(ck);
	free((void *)ck->graze);
	ck->graze = NULL;
	ck->ngraze = 0;
}

// Why a part's layout is stale, from its words now (by) and the layout's
// (was): "nets PAD NET ... by STATEMENT".
static void stale_part(struct check *ck, const struct pcb_part *p,
		       const char *by, const char *was)
{
	const char *a = strstr(by, " by ");
	const char *b = strstr(was, " by ");
	char *x = NULL;
	char *y = NULL;
	char *sx = NULL;
	char *sy = NULL;

	if (!a || !b || strcmp(a, b) != 0) {
		tell(ck, "%s: %s (%s) is placed by a statement since changed\n",
		     ck->b.file, p->name, pcb_ref(p));
		ck->faults = 1;
		return;
	}
	x = pcb_strdup(by);
	y = pcb_strdup(was);
	x[a - by] = 0;
	y[b - was] = 0;
	sx = x + 4;
	sy = y + 4;
	for (char *u = token(&sx, " "), *v = token(&sy, " "); u && v;
	     u = token(&sx, " "), v = token(&sy, " ")) {
		char *nu = token(&sx, " ");
		char *nv = token(&sy, " ");

		if (nu && nv && strcmp(nu, nv) != 0) {
			tell(ck,
			     "%s: %s (%s) was placed with its pad %s on %s, "
			     "now on %s\n",
			     ck->b.file, p->name, pcb_ref(p), u, nv, nu);
			ck->faults = 1;
		}
	}
	free(x);
	free(y);
}

// Each net's copper made by its statements now, for its pads where they
// stand.
static void check_nets(struct check *ck)
{
	for (size_t k = 0; k < ck->b.nnet; k++) {
		char *w = NULL;
		char *by = NULL;
		char **pads = NULL;
		size_t n = 0;

		if (!ck->b.netby[k]) {
			continue;
		}
		w = pcb_net_words(&ck->b, k);
		by = pcb_net_settled(ck->b.netby[k]);
		if (strcmp(w, by) != 0) {
			tell(ck,
			     "%s: net %s: its copper was made by statements "
			     "since changed\n",
			     ck->b.file, ck->b.net[k].name);
			ck->faults = 1;
		}
		free(w);
		free(by);
		pads = pcb_net_pads(&ck->b, k, &n);
		for (size_t i = 0; i < ck->b.nnetpad[k]; i++) {
			const char *was = ck->b.netpad[k][i];
			size_t len = strcspn(was, " ");
			int same = 0;

			for (size_t j = 0; !same && j < n; j++) {
				same = !strcmp(pads[j], was);
			}
			for (size_t j = 0; !same && j < n; j++) {
				if (!strncmp(pads[j], was, len) &&
				    pads[j][len] == ' ') {
					tell(ck,
					     "%s: net %s: its copper was made "
					     "for %.*s at%s, now at%s\n",
					     ck->b.file, ck->b.net[k].name,
					     (int)len, was, was + len,
					     pads[j] + len);
					same = 1;
					ck->faults = 1;
				}
			}
			if (!same) {
				tell(ck,
				     "%s: net %s: its copper was made for %s, "
				     "no pad of it now\n",
				     ck->b.file, ck->b.net[k].name, was);
				ck->faults = 1;
			}
		}
		for (size_t j = 0; j < n; j++) {
			free(pads[j]);
		}
		free((void *)pads);
	}
}

// The via gap: each via's ring that far from the edge of every pad of
// its net that is soldered, joined by a neck track, not standing on or
// by the pad; a via may stand in a contact pad.
static void check_viagap(struct check *ck)
{
	char msg[MSG_LEN];

	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *v = &ck->items[i];

		for (size_t j = 0; v->via && j < ck->nitems; j++) {
			const struct pcb_piece *p = &ck->items[j];
			double g = NAN;

			if (p->part < 0 || p->net != v->net ||
			    !pcb_soldered(&ck->b.part[p->part],
					  (size_t)p->pad)) {
				continue;
			}
			g = pcb_gap(v, p);
			if (g < ck->b.viagap - SLACK) {
				(void)snprintf(
					msg, sizeof msg,
					"a via of %s is %.3f mm from pad %s, "
					"under the via gap %.3f",
					ck->b.net[v->net].name, g,
					pad_name(ck, (size_t)p->part,
						 (size_t)p->pad),
					ck->b.viagap);
				fault(ck, msg, v->ax, v->ay);
			}
		}
	}
}

// The name of drill d, for a fault: its pad, or a via and its net.
static const char *drill_name(struct check *ck, const struct pcb_drill *d)
{
	static char buf[2][NAME_LEN];
	static int n;
	char *s = buf[n++ % 2];

	if (d->via >= 0) {
		(void)snprintf(s, sizeof buf[0], "a via of %s",
			       ck->b.net[ck->b.via[d->via].net].name);
	} else if (d->npth) {
		pcb_npth_name(&ck->b.part[d->q], s, sizeof buf[0]);
	} else {
		(void)snprintf(s, sizeof buf[0], "pad %s",
			       pad_name(ck, d->q, d->k));
	}
	return s;
}

// The web of board between two drills, vias and holes of any nets, the
// same net too: no less than rule drillgap.
static void check_drillgap(struct check *ck)
{
	size_t n = 0;
	struct pcb_drill *d = pcb_drills(&ck->b, &n);

	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			double g = pcb_drill_web(&d[i], &d[j]);
			char msg[MSG_LEN];

			if (g >= ck->b.drillgap - SLACK) {
				continue;
			}
			(void)snprintf(msg, sizeof msg,
				       "the drills of %s and %s are %.3f mm "
				       "apart, under rule drillgap %.3f",
				       drill_name(ck, &d[i]),
				       drill_name(ck, &d[j]), g,
				       ck->b.drillgap);
			fault(ck, msg, (d[i].x + d[j].x) / 2,
			      (d[i].y + d[j].y) / 2);
		}
	}
	free(d);
}

// Tells drill d if its size v (a diameter or a ring) is under the rule
// of the name and least.
static void under_fab(struct check *ck, const struct pcb_drill *d,
		      const char *what, double v, const char *rule,
		      double least)
{
	char msg[MSG_LEN];

	if (v >= least - SLACK) {
		return;
	}
	(void)snprintf(msg, sizeof msg, "%s has %s %.3f mm, under rule %s %.3f",
		       drill_name(ck, d), what, v, rule, least);
	fault(ck, msg, d->x, d->y);
}

// The holes against the fab: a via's and a plated hole's drill no less
// than rule drill and their annular rings than rule viaring and rule
// ring, an unplated hole no smaller than rule unplated.
static void check_fab_holes(struct check *ck)
{
	size_t n = 0;
	struct pcb_drill *d = pcb_drills(&ck->b, &n);

	for (size_t i = 0; i < n; i++) {
		const struct pcb_drill *h = &d[i];
		struct pcb_spot s;

		if (h->npth) {
			under_fab(ck, h, "a drill of", h->d, "unplated",
				  ck->b.unplated);
			continue;
		}
		under_fab(ck, h, "a drill of", h->d, "drill", ck->b.drillmin);
		if (h->via >= 0) {
			under_fab(ck, h, "an annular ring of",
				  (ck->b.via[h->via].dia - h->d) / 2, "viaring",
				  ck->b.viaring);
			continue;
		}
		pcb_spot(&ck->b, &ck->b.part[h->q], h->k, &s);
		under_fab(ck, h, "an annular ring of",
			  (fmin(s.w, s.h) - h->d) / 2, "ring", ck->b.ring);
	}
	free(d);
}

// The web of solder mask: between two openings of a side, of two nets
// (where none would be a bridge) or of one net but apart (a sliver);
// and between an opening and a via, which the mask covers.
// The mask web between the opening a of pad at, on a side, and those of
// the pads after it.
static void pad_webs(struct check *ck, int side, struct pcb_end at,
		     const double a[4])
{
	int na = pcb_net_of(&ck->b, at.part, at.pad);

	for (size_t r = at.part; r < ck->b.npart; r++) {
		const struct pcb_part *pr = &ck->b.part[r];

		for (size_t m = r == at.part ? at.pad + 1 : 0;
		     pr->placed && pr->fp && m < pr->fp->npad; m++) {
			struct pcb_end to = { r, m };
			char msg[MSG_LEN];
			double c[4];
			double g = NAN;
			int nc = pcb_net_of(&ck->b, r, m);

			if ((r == at.part && tied(&ck->b, r, at.pad, m)) ||
			    !pcb_opening(&ck->b, to, side, c)) {
				continue;
			}
			g = pcb_box_gap(a, c);
			if (g >= ck->b.maskweb - SLACK ||
			    (na == nc && na >= 0 && g <= TOUCH)) {
				continue;
			}
			(void)snprintf(msg, sizeof msg,
				       "the mask web between pad %s and pad %s "
				       "is %.3f mm, under %.3f",
				       pad_name(ck, at.part, at.pad),
				       pad_name(ck, r, m), g, ck->b.maskweb);
			fault(ck, msg, (a[0] + c[2]) / 2, (a[1] + c[3]) / 2);
		}
	}
}

// The mask web between the opening a of pad at, soldered, and the vias,
// which are tented: from the box of the opening to the disk of each
// via's ring (pcb_box_disk_gap), as pcbroute(1) keeps it.
static void via_webs(struct check *ck, struct pcb_end at, const double a[4])
{
	for (size_t i = 0;
	     pcb_soldered(&ck->b.part[at.part], at.pad) && i < ck->b.nvia;
	     i++) {
		const struct pcb_via *v = &ck->b.via[i];
		// The ring a disk, as the router takes it.
		double g = pcb_box_disk_gap(a, v->x, v->y, v->dia / 2);

		if (g < ck->b.maskweb - SLACK) {
			char msg[MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "the mask web between pad %s and a via "
				       "of %s is %.3f mm, under %.3f",
				       pad_name(ck, at.part, at.pad),
				       ck->b.net[v->net].name, g,
				       ck->b.maskweb);
			fault(ck, msg, v->x, v->y);
		}
	}
}

static void check_maskweb(struct check *ck)
{
	for (int side = 0; side < 2; side++) {
		for (size_t q = 0; q < ck->b.npart; q++) {
			const struct pcb_part *p = &ck->b.part[q];

			for (size_t k = 0;
			     p->placed && p->fp && k < p->fp->npad; k++) {
				struct pcb_end at = { q, k };
				double a[4];

				if (!pcb_opening(&ck->b, at, side, a)) {
					continue;
				}
				pad_webs(ck, side, at, a);
				via_webs(ck, at, a);
			}
		}
	}
}

// The heat of soldering: a small part of two pins with one pad on a
// plane's net and the other not must join the plane by a neck no wider
// than the copper of its other pad (pcb_neck_width), and no via by it,
// so both pads heat alike.
// Pad at of a small part of two pins, on the plane net n, whose other
// pad is on no plane: no via by it, and no track wider than its neck.
static void thermal_pad(struct check *ck, struct pcb_end at, int n)
{
	const struct pcb_piece *pad = NULL;
	double neck = pcb_neck_width(&ck->b, at.part, at.pad, n);

	for (size_t i = 0; i < ck->nitems && !pad; i++) {
		if (ck->items[i].part == (long)at.part &&
		    ck->items[i].pad == (long)at.pad) {
			pad = &ck->items[i];
		}
	}
	for (size_t i = 0; pad && i < ck->nitems; i++) {
		const struct pcb_piece *t = &ck->items[i];
		const char *why = NULL;
		double g = NAN;

		if (t->net != n || t->part >= 0) {
			continue;
		}
		g = pcb_gap(t, pad);
		if (t->via && g < ck->b.viagap - SLACK) {
			why = "a via by it";
		} else if (!t->via && pcb_same_layer(t, pad) && g <= TOUCH &&
			   2 * t->r > neck + SLACK) {
			why = "a track wider than a neck";
		}
		if (why) {
			char msg[MSG_LEN];

			(void)snprintf(
				msg, sizeof msg,
				"thermal imbalance: pad %s joins the "
				"plane %s with %s, but pad %s by a track",
				pad_name(ck, at.part, at.pad),
				ck->b.net[n].name, why,
				pad_name(ck, at.part, 1 - at.pad));
			fault(ck, msg, pad->ax, pad->ay);
		}
	}
}

static void check_thermal(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		int n0 = 0;
		int n1 = 0;

		if (!p->placed || !pcb_small_two_pin(p)) {
			continue;
		}
		n0 = pcb_net_of(&ck->b, q, 0);
		n1 = pcb_net_of(&ck->b, q, 1);
		for (size_t k = 0; k < 2; k++) {
			int n = k ? n1 : n0;
			int o = k ? n0 : n1;
			struct pcb_end at = { q, k };

			if (n < 0 || ck->b.net[n].plane < 0 ||
			    (o >= 0 && ck->b.net[o].plane >= 0)) {
				continue;
			}
			thermal_pad(ck, at, n);
		}
	}
}

// An end of a track: its net, its layer and its point.
struct track_end {
	int net;
	int layer;
	struct pcb_pt p;
};

// Whether the end te is on the copper of net n's connection between the
// pads of keys ka and kb, on its layer.
static int on_link(const struct pcb *b, const struct track_end *te,
		   const char *ka, const char *kb)
{
	for (size_t j = 0; j < b->ntrack; j++) {
		const struct pcb_track *t = &b->track_[j];
		const struct pcb_link *l = t->link >= 0 ? &b->link[t->link] :
							  NULL;

		if (t->net != te->net || t->layer != te->layer || !l ||
		    !((!strcmp(l->a, ka) && !strcmp(l->b, kb)) ||
		      (!strcmp(l->a, kb) && !strcmp(l->b, ka)))) {
			continue;
		}
		for (size_t e = 1; e < t->n; e++) {
			struct pcb_seg s = {
				{ t->xy[(2 * e) - 2], t->xy[(2 * e) - 1] },
				{ t->xy[2 * e], t->xy[(2 * e) + 1] }
			};

			if (pcb_seg_dist(te->p, s) < ON) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the end te is on the copper between the two last pins of a
// fork statement of its net (fork NET PIN to PIN PIN), on its layer:
// where the fork's first pin is fed.
static int on_fork(const struct check *ck, const struct track_end *te)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		char *k[2] = { NULL, NULL };
		int on = 0;

		if (strcmp(st->w[0], "fork") != 0 || st->n != FORK_WORDS ||
		    strcmp(st->w[1], b->net[te->net].name) != 0 ||
		    !pcb_pin(b, st->w[FORK_WORDS - 2], &p[0]) ||
		    !pcb_pin(b, st->w[FORK_WORDS - 1], &p[1])) {
			continue;
		}
		k[0] = pcb_pad_key(b, p[0].part, p[0].pad);
		k[1] = pcb_pad_key(b, p[1].part, p[1].pad);
		on = on_link(b, te, k[0], k[1]);
		free(k[0]);
		free(k[1]);
		if (on) {
			return 1;
		}
	}
	return 0;
}

// Whether the end te is at the center of a pad of its net on its layer,
// or of a long pad on the line between its ends.
static int on_pad(const struct pcb *b, const struct track_end *te)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_spot s;
			double p[2][2];
			int np = 0;

			pcb_spot(b, pt, k, &s);
			if (pcb_net_of(b, q, k) != te->net ||
			    (s.layer >= 0 && s.layer != te->layer)) {
				continue;
			}
			np = pcb_pad_ends(&s, p);
			if (hypot(s.x - te->p.x, s.y - te->p.y) < ON) {
				return 1;
			}
			// A long pad: any point of the line between its ends.
			if (np == 2) {
				struct pcb_seg line = { { p[0][0], p[0][1] },
							{ p[1][0], p[1][1] } };

				if (pcb_seg_dist(te->p, line) < ON) {
					return 1;
				}
			}
		}
	}
	return 0;
}

// Whether the end te is on a track of its net, on its layer, of another
// connection than l.
static int on_other(const struct pcb *b, const struct track_end *te, size_t l)
{
	for (size_t j = 0; j < b->ntrack; j++) {
		const struct pcb_track *t = &b->track_[j];

		if (t->net != te->net || t->layer != te->layer ||
		    t->link == (int)l) {
			continue;
		}
		for (size_t e = 1; e < t->n; e++) {
			struct pcb_seg s = {
				{ t->xy[(2 * e) - 2], t->xy[(2 * e) - 1] },
				{ t->xy[2 * e], t->xy[(2 * e) + 1] }
			};

			if (pcb_seg_dist(te->p, s) < ON) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the end te is at the point of a tee of its net (link NET PAD
// PAD W at X Y), on a track of its net of another connection, on its
// layer.
static int on_tee(const struct pcb *b, const struct track_end *te)
{
	for (size_t l = 0; l < b->nlink; l++) {
		const struct pcb_link *k = &b->link[l];

		if (k->net == te->net && k->tee &&
		    hypot(k->at.x - te->p.x, k->at.y - te->p.y) < ON &&
		    on_other(b, te, l)) {
			return 1;
		}
	}
	return 0;
}

// Whether the end te of a track is in a piece of a zone of its net on
// its layer, as laid: a track cut where it would double its zone
// (pcb_track_zoned) ends there.
static int in_zone(const struct check *ck, const struct track_end *te)
{
	const struct pcb *b = &ck->b;

	for (size_t l = 0; ck->areas && l < b->nregion; l++) {
		long p = b->region[l].net == te->net &&
					 b->region[l].layer == te->layer &&
					 ck->areas[l].kept &&
					 pcb_zone_here(b, l) ?
				 pg_piece_at(&ck->areas[l].cut, te->p.x,
					     te->p.y) :
				 -1;

		if (p >= 0 && ck->areas[l].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Whether the end te of track i is an end of another track of its
// connection on its layer: where a connection of a net with a least
// width steps between W and the width it narrows to (pcb(5), Widths).
static int on_step(const struct pcb *b, const struct track_end *te, size_t i)
{
	long l = b->track_[i].link;

	for (size_t j = 0; l >= 0 && j < b->ntrack; j++) {
		const struct pcb_track *t = &b->track_[j];

		for (size_t e = 0;
		     j != i && t->link == l && t->layer == te->layer && e < 2;
		     e++) {
			const double *xy = t->xy + (e ? (2 * t->n) - 2 : 0);

			if (hypot(xy[0] - te->p.x, xy[1] - te->p.y) < ON) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the end te of a track ends where a route may: in its own plane
// on the plane's layer (a neck) or a zone of its net there, at a via of its net, on a pad
// (on_pad), on a fork (on_fork), or at a tee (on_tee).
static int end_ok(const struct check *ck, const struct track_end *te)
{
	const struct pcb *b = &ck->b;

	if (pcb_region_at(b, te->net, te->layer, te->p.x, te->p.y, 0) ||
	    in_zone(ck, te)) {
		return 1;
	}
	for (size_t v = 0; v < b->nvia; v++) {
		if (b->via[v].net == te->net &&
		    hypot(b->via[v].x - te->p.x, b->via[v].y - te->p.y) < ON) {
			return 1;
		}
	}
	return on_pad(b, te) || on_fork(ck, te) || on_tee(b, te);
}

// Each track ends at the center of a pad of its net on its layer (of a
// long pad, on the line between its ends), or at a via of its net, or
// in its own plane on the plane's layer (a neck), or on the copper
// between the two last pins of a fork of its net, or at the point of a
// tee on another track of its net, or where its connection's width
// steps (on_step): a route never ends on the side of a
// pad, or in the middle of another track but a fork's or a tee's.
static void check_ends(struct check *ck)
{
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t e = 0; e < 2 && t->n > 0; e++) {
			const double *xy = t->xy + (e ? (2 * t->n) - 2 : 0);
			struct track_end te = { t->net,
						t->layer,
						{ xy[0], xy[1] } };

			if (!end_ok(ck, &te) && !on_step(&ck->b, &te, i)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "a track of %s ends off a pad's "
					       "center or line and off a via",
					       ck->b.net[t->net].name);
				fault(ck, msg, xy[0], xy[1]);
			}
		}
	}
}

// The shape of each track (pcb_track_square), each way it breaks it a
// fault: its runs along x or y or at 45 degrees, and square out of its
// pads; but a track statement's, the source's own copper, is as the
// source lays it, and so is the neck to a via a statement places (a
// note), and the join of a decoupling capacitor to its pin of
// a stub and one run at 45 degrees, or of one straight run
// (pcb_decap_bend), is a note.
static void check_shapes(struct check *ck)
{
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];
		const char *net = ck->b.net[t->net].name;
		struct pcb_breach br[SHAPE_BREAKS];
		struct pcb_end ob;
		int bend = 0;
		size_t nb = pcb_track_breaks(&ck->b, t, br, SHAPE_BREAKS);
		char msg[MSG_LEN];

		int stated = nb ? pcb_link_stated(&ck->b, t->link) : 0;

		if (stated == 2) {
			tell(ck,
			     "%s: note: net %s: the neck to the via its "
			     "statement places %.300s, square out of no pad "
			     "to that point, at %.3f %.3f\n",
			     ck->b.file, net,
			     !strcmp(br[0].rule, "angle") ? "runs askew" :
			     !strcmp(br[0].rule, "exit")  ? "leaves its pad "
							    "off its axis" :
							    "turns short of its "
							    "stub",
			     br[0].at[0], br[0].at[1]);
		}
		if (!nb || stated) {
			continue;
		}
		bend = pcb_decap_bend(&ck->b, t, &ob);
		if (bend) {
			const struct pcb_part *q = &ck->b.part[ob.part];

			tell(ck,
			     "%s: note: net %s: the join of a decoupling "
			     "capacitor to its pin %s pad %s.%s (%s)%s, at "
			     "%.3f %.3f\n",
			     ck->b.file, net, bend == 2 ? "leaves" : "enters",
			     q->name, q->fp->pad[ob.pad].name, pcb_ref(q),
			     bend == 2 ? " straight, off its axis" :
					 " at 45 degrees",
			     br[0].at[0], br[0].at[1]);
			continue;
		}
		for (size_t k = 0; k < nb; k++) {
			if (!strcmp(br[k].rule, "angle")) {
				(void)snprintf(msg, sizeof msg,
					       "a track of %s runs askew, at "
					       "%.1f degrees (a track runs "
					       "along x or y or at 45 degrees "
					       "to them)",
					       net, br[k].d);
			} else if (!strcmp(br[k].rule, "exit")) {
				(void)snprintf(msg, sizeof msg,
					       "a track of %s leaves %.300s at "
					       "%.1f degrees, off its axis",
					       net, br[k].what, br[k].d);
			} else {
				(void)snprintf(msg, sizeof msg,
					       "a track of %s turns %.3f mm "
					       "past the edge of %.300s, under "
					       "%.3f (the track's width)",
					       net, br[k].d, br[k].what,
					       br[k].limit);
			}
			fault(ck, msg, br[k].at[0], br[k].at[1]);
		}
	}
}

// The item of pad at, or nitems.
static size_t pad_item(const struct check *ck, struct pcb_end at)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		if (ck->items[i].part == (long)at.part &&
		    ck->items[i].pad == (long)at.pad) {
			return i;
		}
	}
	return ck->nitems;
}

// The pad of net n that key (PART.PAD) names, to *at; 0 if none.
static int link_pad(const struct check *ck, int n, const char *key,
		    struct pcb_end *at)
{
	for (size_t j = 0; j < ck->b.net[n].nend; j++) {
		const struct pcb_end *e = &ck->b.net[n].end[j];
		char *s = pcb_pad_key(&ck->b, e->part, e->pad);
		int same = !strcmp(s, key);

		free(s);
		if (same) {
			*at = *e;
			return 1;
		}
	}
	return 0;
}

// Whether pad e is of pin p: one part, one pad name.
static int of_pin(const struct pcb *b, struct pcb_end e, struct pcb_end p)
{
	return e.part == p.part && !strcmp(b->part[e.part].fp->pad[e.pad].name,
					   b->part[p.part].fp->pad[p.pad].name);
}

// Whether a connection of net n in the layout joins pins a and c.
static int pins_linked(const struct check *ck, int n, struct pcb_end a,
		       struct pcb_end c)
{
	const struct pcb *b = &ck->b;

	for (size_t l = 0; l < b->nlink; l++) {
		const struct pcb_link *lk = &b->link[l];
		struct pcb_end e[2];

		if (lk->net != n || !link_pad(ck, n, lk->a, &e[0]) ||
		    !link_pad(ck, n, lk->b, &e[1])) {
			continue;
		}
		if ((of_pin(b, e[0], a) && of_pin(b, e[1], c)) ||
		    (of_pin(b, e[0], c) && of_pin(b, e[1], a))) {
			return 1;
		}
	}
	return 0;
}

// The path statements kept: a connection between each two pins in
// turn, else the path is not as it says (the net joined some other
// way).
static void check_paths(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		int n = -1;

		if (strcmp(st->w[0], "path") != 0 || st->n < 4) {
			continue;
		}
		for (size_t k = 0; k < b->nnet; k++) {
			if (!strcmp(b->net[k].name, st->w[1])) {
				n = (int)k;
			}
		}
		if (n < 0 || b->net[n].waits) {
			continue;
		}
		for (int i = 2; i + 1 < st->n; i++) {
			struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
			struct pcb_spot sp;
			char msg[LONG_MSG_LEN];

			if (!pcb_pin(b, st->w[i], &p[0]) ||
			    !pcb_pin(b, st->w[i + 1], &p[1]) ||
			    !b->part[p[0].part].placed ||
			    !b->part[p[1].part].placed ||
			    pins_linked(ck, n, p[0], p[1])) {
				continue;
			}
			pcb_spot(b, &b->part[p[0].part], p[0].pad, &sp);
			(void)snprintf(msg, sizeof msg,
				       "line %d: path %.200s: no track joins "
				       "%.300s to %.300s",
				       st->line, st->w[1], st->w[i],
				       st->w[i + 1]);
			hint_fault(ck, st, msg, sp.x, sp.y);
		}
	}
}

// Whether two pads are the same.
static int same_pad(struct pcb_end a, struct pcb_end b)
{
	return a.part == b.part && a.pad == b.pad;
}

// Whether a statement width PIN PIN W names the pads ab, either way.
static int stated(const struct check *ck, const struct pcb_end ab[2])
{
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		const struct pcb_stmt *st = &ck->b.stmt[s];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };

		if (!strcmp(st->w[0], "width") && st->n == 4 &&
		    pcb_pin(&ck->b, st->w[1], &p[0]) &&
		    pcb_pin(&ck->b, st->w[2], &p[1]) &&
		    ((same_pad(p[0], ab[0]) && same_pad(p[1], ab[1])) ||
		     (same_pad(p[0], ab[1]) && same_pad(p[1], ab[0])))) {
			return 1;
		}
	}
	return 0;
}

// Room for a search of the copper: of each item, the one it was reached
// from, and the queue.
struct search {
	size_t *from;
	size_t *queue;
};

// Searches the copper from item ab[0] to item ab[1] by the fewest
// pieces, of its net, each touching the one before, into sr; returns
// whether it reached ab[1].
static int search_path(const struct check *ck, const size_t ab[2],
		       struct search *sr)
{
	size_t a = ab[0];
	size_t head = 0;
	size_t tail = 0;

	for (size_t i = 0; i < ck->nitems; i++) {
		sr->from[i] = ck->nitems;
	}
	sr->from[a] = a;
	sr->queue[tail++] = a;
	while (head < tail && sr->from[ab[1]] == ck->nitems) {
		size_t i = sr->queue[head++];

		for (size_t j = 0; j < ck->nitems; j++) {
			if (sr->from[j] == ck->nitems &&
			    ck->items[j].net == ck->items[a].net &&
			    pcb_same_layer(&ck->items[i], &ck->items[j]) &&
			    pcb_gap(&ck->items[i], &ck->items[j]) <= TOUCH &&
			    !grazes(&ck->items[i], &ck->items[j])) {
				sr->from[j] = i;
				sr->queue[tail++] = j;
			}
		}
	}
	return sr->from[ab[1]] != ck->nitems;
}

// The statement st, width PIN PIN W: the copper from one pin to the
// other no narrower than W.
static void width_stmt(struct check *ck, const struct pcb_stmt *st,
		       struct search *sr)
{
	struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
	size_t ab[2] = { 0, 0 };
	double w = NAN;
	double least = FAR;
	double lx = 0;
	double ly = 0;

	if (strcmp(st->w[0], "width") != 0 || st->n != 4 ||
	    !pcb_pin(&ck->b, st->w[1], &p[0]) ||
	    !pcb_pin(&ck->b, st->w[2], &p[1])) {
		return;
	}
	w = strtod(st->w[3], NULL);
	ab[0] = pad_item(ck, p[0]);
	ab[1] = pad_item(ck, p[1]);
	if (ab[0] == ck->nitems || ab[1] == ck->nitems ||
	    !search_path(ck, ab, sr)) {
		return; // Not joined: told as such.
	}
	for (size_t at = sr->from[ab[1]]; at != ab[0]; at = sr->from[at]) {
		const struct pcb_piece *t = &ck->items[at];

		// A neck is held to its own width alone (link_width).
		if (t->part < 0 && !t->via && !pcb_is_neck(&ck->b, t->link) &&
		    2 * t->r < least) {
			least = 2 * t->r;
			lx = (t->ax + t->bx) / 2;
			ly = (t->ay + t->by) / 2;
		}
	}
	if (least < w - SLACK) {
		char msg[LONG_MSG_LEN];

		(void)snprintf(msg, sizeof msg,
			       "the copper from pad %s to pad %s is %.3f mm "
			       "wide, narrower than its width %.3f",
			       pad_name(ck, p[0].part, p[0].pad),
			       pad_name(ck, p[1].part, p[1].pad), least, w);
		fault(ck, msg, lx, ly);
	}
}

// Track t of a connection of the layout against its width now: one fault
// a connection, done.
static void link_width(struct check *ck, const struct pcb_track *t, char *done)
{
	const struct pcb_link *l = t->link >= 0 ? &ck->b.link[t->link] : NULL;
	struct pcb_end ab[2] = { { 0, 0 }, { 0, 0 } };
	char msg[LONG_MSG_LEN];
	int neck = 0;
	double w = NAN;

	if (!l || l->net < 0 || done[t->link] ||
	    !link_pad(ck, l->net, l->a, &ab[0])) {
		return;
	}
	neck = pcb_is_neck(&ck->b, t->link);
	if (!neck && !link_pad(ck, l->net, l->b, &ab[1])) {
		return;
	}
	// A neck as wide as pcb_neck_width, the copper between two pads
	// as pcb_pads_width, as the router lays them; a neck narrowed to
	// pass straight (pcb_neck_narrowed) is held to that rule instead.
	w = neck ? pcb_neck_width(&ck->b, ab[0].part, ab[0].pad, l->net) :
		   pcb_pads_width(&ck->b, l->net, ab[0], l->a, l->b);
	// A net's width with a least (width NET W min M) holds the least.
	if (!neck && ck->b.net[l->net].minwidth > 0 &&
	    fabs(w - ck->b.net[l->net].width) < SLACK) {
		w = ck->b.net[l->net].minwidth;
	}
	if (t->w >= w - SLACK || (!neck && stated(ck, ab)) ||
	    (neck && pcb_neck_narrowed(&ck->b, t, w, 1))) {
		return;
	}
	done[t->link] = 1;
	(void)snprintf(msg, sizeof msg,
		       "net %.200s: the copper from pad %s to %s%s is %.3f "
		       "mm wide, narrower than its width %.3f",
		       ck->b.net[l->net].name,
		       pad_name(ck, ab[0].part, ab[0].pad),
		       neck ? "its " : "pad ",
		       neck ? l->b : pad_name(ck, ab[1].part, ab[1].pad), t->w,
		       w);
	fault(ck, msg, t->xy[0], t->xy[1]);
}

// Faults each track on an outer layer that comes into the keep-out of
// a hole of another net (pcbfp(5)), once a track, naming the hole.
static void check_keepouts(struct check *ck)
{
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t j = 1; j < t->n; j++) {
			struct pcb_piece p = pcb_seg_piece(&ck->b, t, j);
			char hole[NAME_LEN];
			double at[2];

			if (pcb_track_keepout(&ck->b, &p, hole, sizeof hole,
					      at)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "a track of %s runs in the "
					       "keep-out of %s",
					       ck->b.net[t->net].name, hole);
				fault(ck, msg, at[0], at[1]);
				break;
			}
		}
	}
}

// Faults each track on the top that runs in a box a statement closes to
// its net (pcb_closed: the strip of a pass statement, the courtyard of
// a part of a clear statement), once, at its point nearest the box,
// naming the statement and its line.
static void check_closed(struct check *ck)
{
	pcb_closed(&ck->b);
	for (size_t i = 0; ck->b.nclosed && i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];
		const struct pcb_closed *c = NULL;
		double at[2];

		for (size_t j = 1; !c && j < t->n; j++) {
			c = pcb_in_closed(&ck->b, t->net, t->layer,
					  &t->xy[(2 * j) - 2], t->w / 2, at);
		}
		if (c) {
			const struct pcb_stmt *st = NULL;
			char msg[MSG_LEN];

			for (size_t k = 0; !st && k < ck->b.nstmt; k++) {
				st = ck->b.stmt[k].line == c->line &&
						     !strcmp(ck->b.stmt[k].w[0],
							     "pass") ?
					     &ck->b.stmt[k] :
					     NULL;
			}
			(void)snprintf(msg, sizeof msg,
				       "a track of %s runs where line %d (%s) "
				       "lets none",
				       ck->b.net[t->net].name, c->line, c->by);
			hint_fault(ck, st, msg, at[0], at[1]);
		}
	}
}

// Faults each track that runs, and each via that stands, in a rule area
// forbidding it to its net (pcb_in_rulearea; a track of its net's way
// in to its own pad is in none), once, at its point nearest the area,
// naming the area.  After check_closed, which makes the areas.
static void check_ruleareas(struct check *ck)
{
	char name[MSG_LEN / 2];
	char msg[MSG_LEN];

	for (size_t i = 0; ck->b.nrulearea && i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];
		const struct pcb_rulearea *a = NULL;
		double at[2];

		for (size_t j = 1; !a && j < t->n; j++) {
			a = pcb_in_rulearea(&ck->b, t->net, t->layer,
					    &t->xy[(2 * j) - 2], t->w / 2, at);
		}
		if (a) {
			pcb_rulearea_name(&ck->b, a, name, sizeof name);
			(void)snprintf(msg, sizeof msg,
				       "a track of %s runs in %s",
				       ck->b.net[t->net].name, name);
			fault(ck, msg, at[0], at[1]);
		}
	}
	for (size_t i = 0; ck->b.nrulearea && i < ck->b.nvia; i++) {
		const struct pcb_via *v = &ck->b.via[i];
		const double s[4] = { v->x, v->y, v->x, v->y };
		double at[2];
		const struct pcb_rulearea *a =
			pcb_in_rulearea(&ck->b, v->net, -1, s, v->dia / 2, at);

		if (a) {
			pcb_rulearea_name(&ck->b, a, name, sizeof name);
			(void)snprintf(msg, sizeof msg,
				       "a via of %s stands in %s",
				       ck->b.net[v->net].name, name);
			fault(ck, msg, v->x, v->y);
		}
	}
}

// The width of each connection as stated: between the two pins of each
// width PIN PIN W, the copper from one to the other (the fewest pieces
// that join them) no narrower than W; and each connection of the layout,
// of every net, no narrower than its width now (pcb_link_width), a neck
// to a via or a plane no narrower than pcb_neck_width.  One fault a
// connection: one of a width PIN PIN W is told by the first.
static void check_widths(struct check *ck)
{
	struct search sr = { NULL, NULL };
	char *done = NULL;

	sr.from = pcb_alloc((ck->nitems + 1) * sizeof *sr.from);
	sr.queue = pcb_alloc((ck->nitems + 1) * sizeof *sr.queue);
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		width_stmt(ck, &ck->b.stmt[s], &sr);
	}
	free(sr.from);
	free(sr.queue);
	done = pcb_alloc(ck->b.nlink + 1);
	memset(done, 0, ck->b.nlink + 1);
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		link_width(ck, &ck->b.track_[i], done);
	}
	free(done);
}

// Where box c leaves the board, into at (the middle of its part past
// the edge): 1 past the outline, 2 in a cutout, 0 on the board.  Touching
// the edge is on the board.  With r > 0 the box is of a circle of
// radius r, which a cutout comes into by the circle.
static int box_off(const struct pcb *b, const double c[4], double r,
		   double at[2])
{
	const double *o = b->board;
	const double in[4] = { fmax(c[0], o[0]), fmax(c[1], o[1]),
			       fmin(c[2], o[2]), fmin(c[3], o[3]) };

	if (c[0] < o[0] - SLACK || c[1] < o[1] - SLACK || c[2] > o[2] + SLACK ||
	    c[3] > o[3] + SLACK) {
		// The middle of the part outside, or of the box if none is in.
		at[0] = c[0] < o[0] - SLACK ? (c[0] + fmin(c[2], o[0])) / 2 :
			c[2] > o[2] + SLACK ? (fmax(c[0], o[2]) + c[2]) / 2 :
					      (c[0] + c[2]) / 2;
		at[1] = c[1] < o[1] - SLACK ? (c[1] + fmin(c[3], o[1])) / 2 :
			c[3] > o[3] + SLACK ? (fmax(c[1], o[3]) + c[3]) / 2 :
					      (c[1] + c[3]) / 2;
		return 1;
	}
	for (size_t k = 0; k < b->ncut; k++) {
		const double *u = b->cut[k];
		double cr =
			fmin(b->cutr[k], fmin(u[2] - u[0], u[3] - u[1]) / 2);
		const double core[4] = { u[0] + cr, u[1] + cr, u[2] - cr,
					 u[3] - cr };

		// The cutout is its core grown by its corners' radius; a
		// circle is its middle grown by r.
		const double mid[4] = { (c[0] + c[2]) / 2, (c[1] + c[3]) / 2,
					(c[0] + c[2]) / 2, (c[1] + c[3]) / 2 };

		if (r > 0 ? pcb_box_gap(mid, core) < cr + r - SLACK :
			    pcb_box_gap(in, core) < cr - SLACK) {
			at[0] = (fmax(c[0], u[0]) + fmin(c[2], u[2])) / 2;
			at[1] = (fmax(c[1], u[1]) + fmin(c[3], u[3])) / 2;
			return 2;
		}
	}
	return 0;
}

// Each part placed, of either side, whose courtyard, a pad or a hole
// lies past the outline or in a cutout: a fault naming the part and
// what of it, but for the parts rule edge excepts, which may stand over
// the edge (a connector at it).
static void check_outline(struct check *ck)
{
	static const char *const where[] = { "", "past the board's outline",
					     "in a cutout" };

	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		char what[NAME_LEN] = "its courtyard";
		double c[4];
		double at[2] = { 0, 0 };
		int off = 0;

		if (!p->placed || !p->fp || is_except(ck, p->name)) {
			continue;
		}
		for (size_t k = 0; !off && k < pcb_ncourt(p); k++) {
			struct fp_court a = pcb_court_piece(p, k);

			if (a.round) {
				c[0] = a.v[0] - a.v[2];
				c[1] = a.v[1] - a.v[2];
				c[2] = a.v[0] + a.v[2];
				c[3] = a.v[1] + a.v[2];
			} else {
				memcpy(c, a.v, sizeof c);
			}
			off = box_off(&ck->b, c, a.round ? a.v[2] : 0, at);
		}
		for (size_t k = 0; !off && k < p->fp->npad; k++) {
			struct pcb_spot sp;

			pcb_spot(&ck->b, p, k, &sp);
			c[0] = sp.x - (fmax(sp.w, sp.drill) / 2);
			c[1] = sp.y - (fmax(sp.h, sp.drill) / 2);
			c[2] = sp.x + (fmax(sp.w, sp.drill) / 2);
			c[3] = sp.y + (fmax(sp.h, sp.drill) / 2);
			off = box_off(&ck->b, c, 0, at);
			(void)snprintf(what, sizeof what, "its %s %s",
				       sp.layer < 0 ? "hole" : "pad",
				       p->fp->pad[k].name);
		}
		if (off) {
			char msg[MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "%s (%s), on the %s: %s lies %s",
				       p->name, pcb_ref(p),
				       p->bottom ? "bottom" : "top", what,
				       where[off]);
			fault(ck, msg, at[0], at[1]);
		}
	}
}

// No track of a connection lies on a zone of its own net on its layer:
// the zone joins its copper already, so the track doubles it
// (pcb_track_zoned).
static void check_zoned(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		size_t j = 0;
		const struct pcb_region *z =
			pcb_track_zoned(b, ck->areas, t, &j);
		char msg[MSG_LEN];

		if (!z) {
			continue;
		}
		(void)snprintf(msg, sizeof msg,
			       "net %s: a track on %s lies on the zone of its "
			       "own net, line %d (%s), which joins it "
			       "already: copper doubled",
			       b->net[t->net].name, b->layer[t->layer].name,
			       z->line, z->by);
		fault(ck, msg, t->xy[(2 * j) - 2], t->xy[(2 * j) - 1]);
	}
}

// Every part placed by a current statement.
static void check_lock(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		// The part of a group placed whole that no statement places
		// is placed by the group's (pcb(5)).
		const struct pcb_stmt *st = pcb_placed_by(&ck->b, q);
		char *by = st ? pcb_by(&ck->b, q, st) : NULL;

		if (!p->fp) {
			free(by);
			continue;
		}
		if (!by) {
			tell(ck, "%s: %s (%s) is placed by no statement\n",
			     ck->b.file, p->name, pcb_ref(p));
			ck->faults = 1;
		} else if (!p->placed) {
			tell(ck,
			     "%s: %s (%s) has no place: it is not placed, "
			     "and no unplaced statement leaves it off\n",
			     ck->b.file, p->name, pcb_ref(p));
			ck->faults = 1;
		} else if (strcmp(by, p->by ? p->by : "") != 0) {
			stale_part(ck, p, by, p->by ? p->by : "");
		}
		free(by);
	}
}

// The copper of a net as a graph: the points of its tracks, the centers
// of its pads and vias; joined along the tracks (a track split where a
// point of the net lies on it) and into each pad or via a point lies in.
struct node {
	double x, y;
	long part, pad; // A pad's center, or -1.
	int via;
};

static size_t node_at(struct check *ck, double x, double y, long part, long pad,
		      int via)
{
	for (size_t i = 0; i < ck->nnodes; i++) {
		if (hypot(ck->nodes[i].x - x, ck->nodes[i].y - y) < SLACK &&
		    ck->nodes[i].part == part && ck->nodes[i].pad == pad &&
		    ck->nodes[i].via == via) {
			return i;
		}
	}
	ck->nodes = pcb_grow(ck->nodes, ck->nnodes, sizeof *ck->nodes);
	ck->nodes[ck->nnodes].x = x;
	ck->nodes[ck->nnodes].y = y;
	ck->nodes[ck->nnodes].part = part;
	ck->nodes[ck->nnodes].pad = pad;
	ck->nodes[ck->nnodes].via = via;
	return ck->nnodes++;
}

static void join(struct check *ck, size_t a, size_t b)
{
	ck->edge = pcb_grow(ck->edge, ck->nedges, sizeof *ck->edge);
	ck->elen = pcb_grow(ck->elen, ck->nedges, sizeof *ck->elen);
	ck->edge[ck->nedges][0] = a;
	ck->edge[ck->nedges][1] = b;
	ck->elen[ck->nedges++] = hypot(ck->nodes[a].x - ck->nodes[b].x,
				       ck->nodes[a].y - ck->nodes[b].y);
}

static int by_t(const void *lhs, const void *rhs)
{
	const double *a = lhs;
	const double *b = rhs;

	return (a[0] > b[0]) - (a[0] < b[0]);
}

// The points among the first nodes on the segment a-b of a track of
// width w, in order along it, joined in turn.
static void split_segment(struct check *ck, size_t first, const double *a,
			  const double *b, double w)
{
	double(*on)[2] = pcb_alloc((first + 1) * sizeof *on);
	struct pcb_seg s = { { a[0], a[1] }, { b[0], b[1] } };
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	size_t m = 0;

	for (size_t k = 0; k < first; k++) {
		const struct node *nd = &ck->nodes[k];
		struct pcb_pt p = { nd->x, nd->y };
		double u = 0;

		if (l > 0) {
			u = (((nd->x - a[0]) * dx) + ((nd->y - a[1]) * dy)) / l;
		}
		if (u >= -TOUCH && u <= 1 + TOUCH &&
		    pcb_seg_dist(p, s) <= w / 2) {
			on[m][0] = u;
			on[m++][1] = (double)k;
		}
	}
	qsort(on, m, sizeof *on, by_t);
	for (size_t k = 1; k < m; k++) {
		join(ck, (size_t)on[k - 1][1], (size_t)on[k][1]);
	}
	free((void *)on);
}

// Joins the pads of net n to the first nodes, the points of its tracks,
// that lie in them, and the pads of one pin to each other.
static void pad_nodes(struct check *ck, int n, size_t first)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;
			size_t c = 0;

			if (pcb_net_of(&ck->b, q, k) != n) {
				continue;
			}
			pcb_spot(&ck->b, p, k, &s);
			c = node_at(ck, s.x, s.y, (long)q, (long)k, 0);
			for (size_t i = 0; i < first; i++) {
				if (pcb_spot_dist(&s, ck->nodes[i].x,
						  ck->nodes[i].y) <= SLACK) {
					join(ck, c, i);
				}
			}
			// The pads of one pin join inside the part, by no
			// copper of the board (pcbfp(5)).
			for (size_t i = first; i < c; i++) {
				const struct node *o = &ck->nodes[i];

				if (o->part == (long)q && o->pad >= 0 &&
				    !strcmp(p->fp->pad[o->pad].name,
					    p->fp->pad[k].name)) {
					join(ck, c, i);
					ck->elen[ck->nedges - 1] = 0;
				}
			}
		}
	}
}

// Joins the vias of net n to the first nodes that lie in them.
static void via_nodes(struct check *ck, int n, size_t first)
{
	for (size_t v = 0; v < ck->b.nvia; v++) {
		const struct pcb_via *vi = &ck->b.via[v];
		size_t c = 0;

		if (vi->net != n) {
			continue;
		}
		c = node_at(ck, vi->x, vi->y, -1, -1, 1);
		for (size_t i = 0; i < first; i++) {
			if (hypot(ck->nodes[i].x - vi->x,
				  ck->nodes[i].y - vi->y) <=
			    (vi->dia / 2) + SLACK) {
				join(ck, c, i);
			}
		}
	}
}

static void net_graph(struct check *ck, int n)
{
	size_t first = 0;

	ck->nnodes = ck->nedges = 0;
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t j = 0; t->net == n && j < t->n; j++) {
			node_at(ck, t->xy[2 * j], t->xy[(2 * j) + 1], -1, -1,
				0);
		}
	}
	// The middle of a plated hole of the net, on every layer, is such a
	// point too: a track across it reaches it, as a lead's track across
	// the hole of another lead of its pin.
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;

			if (pcb_net_of(&ck->b, q, k) != n) {
				continue;
			}
			pcb_spot(&ck->b, p, k, &s);
			if (s.layer < 0) {
				(void)node_at(ck, s.x, s.y, -1, -1, 0);
			}
		}
	}
	first = ck->nnodes; // The points of the tracks are the nodes before.
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t j = 1; t->net == n && j < t->n; j++) {
			split_segment(ck, first, &t->xy[(2 * j) - 2],
				      &t->xy[2 * j], t->w);
		}
	}
	pad_nodes(ck, n, first);
	via_nodes(ck, n, first);
}

// The nearest node not done of the graph by d, or -1.
static size_t nearest(const struct check *ck, const double *d, const char *done)
{
	size_t u = (size_t)-1;

	for (size_t i = 0; i < ck->nnodes; i++) {
		if (!done[i] && d[i] < NEAR_FAR &&
		    (u == (size_t)-1 || d[i] < d[u])) {
			u = i;
		}
	}
	return u;
}

// Relaxes the edges of node u of the graph, d its distances and prev the
// node before each.
static void relax(const struct check *ck, size_t u, double *d, size_t *prev)
{
	for (size_t e = 0; e < ck->nedges; e++) {
		size_t a = ck->edge[e][0];
		size_t b = ck->edge[e][1];
		size_t v = 0;

		if (a != u && b != u) {
			continue;
		}
		v = a == u ? b : a;
		if (d[u] + ck->elen[e] < d[v]) {
			d[v] = d[u] + ck->elen[e];
			prev[v] = u;
		}
	}
}

// The node of the graph nearest node src, by Dijkstra's method, that is
// node to (to not -1), else a pad of another part than q, or (vias set)
// a via, or -1; prev the node before each.
static size_t nearest_end(const struct check *ck, size_t src, size_t q,
			  int vias, size_t to, size_t *prev)
{
	double *d = pcb_alloc(ck->nnodes * sizeof *d);
	char *done = pcb_alloc(ck->nnodes);
	size_t goal = (size_t)-1;

	for (size_t i = 0; i < ck->nnodes; i++) {
		d[i] = FAR;
		prev[i] = (size_t)-1;
	}
	d[src] = 0;
	for (;;) {
		size_t u = nearest(ck, d, done);

		if (u == (size_t)-1) {
			break;
		}
		done[u] = 1;
		if (u != src &&
		    (to != (size_t)-1 ?
			     u == to :
			     (vias && ck->nodes[u].via) ||
				     (ck->nodes[u].part >= 0 &&
				      ck->nodes[u].part != (long)q))) {
			goal = u;
			break;
		}
		relax(ck, u, d, prev);
	}
	free(d);
	free(done);
	return goal;
}

// The node of the graph of pad at, or -1.
static size_t node_of(const struct check *ck, struct pcb_end at)
{
	size_t src = (size_t)-1;

	for (size_t i = 0; i < ck->nnodes; i++) {
		if (ck->nodes[i].part == (long)at.part &&
		    ck->nodes[i].pad == (long)at.pad) {
			src = i;
		}
	}
	return src;
}

// The shortest copper of net n from pad at to pad to where to names one
// (its part not -1), else to the nearest pad of another part or via of
// the net: its points, from the far end to the pad, into *path; their
// number, 0 if there is none.
static size_t reach(struct check *ck, int n, struct pcb_end at,
		    struct pcb_end to, double **path)
{
	size_t src = (size_t)-1;
	size_t dst = (size_t)-1;
	size_t m = 0;

	net_graph(ck, n);
	src = node_of(ck, at);
	if (to.part != (size_t)-1) {
		dst = node_of(ck, to);
	}
	if (src != (size_t)-1 && (to.part == (size_t)-1 || dst != (size_t)-1)) {
		size_t *prev = pcb_alloc(ck->nnodes * sizeof *prev);
		size_t goal = nearest_end(ck, src, at.part, 1, dst, prev);

		if (goal != (size_t)-1) {
			*path = pcb_alloc(2 * (ck->nnodes + 1) * sizeof **path);
			for (size_t u = goal; u != (size_t)-1; u = prev[u]) {
				(*path)[2 * m] = ck->nodes[u].x;
				(*path)[(2 * m) + 1] = ck->nodes[u].y;
				m++;
			}
		}
		free(prev);
	}
	return m;
}

// The pad of part q on net n nearest pad at (its center), or one of no
// part ((size_t)-1) if there is none.
static struct pcb_end nearest_pad_on(const struct pcb *b, size_t q, int n,
				     struct pcb_end at)
{
	struct pcb_end e = { (size_t)-1, 0 };
	const struct pcb_part *p = &b->part[q];
	struct pcb_spot s;
	double best = FAR;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
		struct pcb_spot t;

		if (pcb_net_of(b, q, k) != n) {
			continue;
		}
		pcb_spot(b, p, k, &t);
		if (hypot(t.x - s.x, t.y - s.y) < best) {
			best = hypot(t.x - s.x, t.y - s.y);
			e = (struct pcb_end){ q, k };
		}
	}
	return e;
}

// Appends the points xy (n of them) to v (*m points), backward if back.
static void put_path(double *v, size_t *m, const double *xy, size_t n, int back)
{
	for (size_t i = 0; i < n; i++) {
		size_t k = back ? n - 1 - i : i;

		v[2 * *m] = xy[2 * k];
		v[(2 * *m) + 1] = xy[(2 * k) + 1];
		(*m)++;
	}
}

// The area the ring of the points v (m of them) winds round, each part
// once (a loop that crosses itself counts each lobe), by the shoelace
// over the rings of its clean set (pgon.h).
static double enclosed(const double *v, size_t m)
{
	struct pg_set s = { NULL, 0, 0 };
	struct pg_set none = { NULL, 0, 0 };
	struct pg_set c;
	double area = 0;

	pg_poly(&s, v, m);
	c = pg_op(&s, &none, PG_UNION);
	for (size_t r = 0; r < c.n; r++) {
		const struct pg_ring *g = &c.r[r];

		for (size_t i = 0; i < g->n; i++) {
			const struct pg_pt *a = &g->p[i];
			const struct pg_pt *b = &g->p[(i + 1) % g->n];

			area += ((double)a->x * (double)b->y) -
				((double)b->x * (double)a->y);
		}
	}
	pg_free(&s);
	pg_free(&c);
	return fabs(area) / 2 * PG_UNIT * PG_UNIT;
}

// Whether net n is a rail: of class power, a supply or a ground.
static int is_rail(const struct pcb *b, int n);

// The pad of part q on a supply net (a rail, no ground) other than net
// n nearest pad at, or one of no part ((size_t)-1) if there is none.
static struct pcb_end other_supply(const struct pcb *b, size_t q, int n,
				   struct pcb_end at)
{
	struct pcb_end e = { (size_t)-1, 0 };
	const struct pcb_part *p = &b->part[q];
	struct pcb_spot s;
	double best = FAR;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
		int m = pcb_net_of(b, q, k);
		struct pcb_spot t;

		if (m == n || !is_rail(b, m) || pcb_ground(b, m)) {
			continue;
		}
		pcb_spot(b, p, k, &t);
		if (hypot(t.x - s.x, t.y - s.y) < best) {
			best = hypot(t.x - s.x, t.y - s.y);
			e = (struct pcb_end){ q, k };
		}
	}
	return e;
}

// The decoupling capacitor of pin at, into dc; whether there is one.
static int decap_of_pin(const struct pcb *b, struct pcb_end at,
			struct pcb_decap *dc)
{
	for (size_t q = 0; q < b->npart; q++) {
		memset(dc, 0, sizeof *dc);
		if (pcb_decap_any(b, q, dc) && dc->pin.part == at.part &&
		    dc->pin.pad == at.pad) {
			return 1;
		}
	}
	return 0;
}

// The shortest copper of net n from pad at to pad to (or, to of no
// part, to the nearest pad of another part or via), as reach: its
// points from the far end to pad at into *path, else pad at's center
// alone; their number.
static size_t reach_or_pad(struct check *ck, int n, struct pcb_end at,
			   struct pcb_end to, double **path)
{
	size_t np = reach(ck, n, at, to, path);

	if (!np) {
		struct pcb_spot s;

		pcb_spot(&ck->b, &ck->b.part[at.part], at.pad, &s);
		*path = pcb_alloc(2 * sizeof **path);
		(*path)[0] = s.x;
		(*path)[1] = s.y;
		np = 1;
	}
	return np;
}

// The copper of decoupling capacitor dc from the pin it decouples back
// to its supply pad, into *path: the shortest of its net, else (joined
// only through a plane) from the pin along its copper to a via or
// another part's pad (or the pin alone), then from the end of the
// supply pad's copper (as reach) along it to the pad; the number of
// points, 0 where the supply pad reaches no via or pad of another part.
static size_t supply_path(struct check *ck, const struct pcb_decap *dc,
			  double **path)
{
	const struct pcb_end any = { (size_t)-1, 0 };
	struct pcb_end sup = { dc->part, dc->pad };
	double *a = NULL;
	double *p = NULL;
	size_t na = reach(ck, dc->net, sup, dc->pin, path);
	size_t np = 0;
	size_t m = 0;

	if (na) {
		return na;
	}
	na = reach(ck, dc->net, sup, any, &a);
	if (!na) {
		return 0;
	}
	np = reach_or_pad(ck, dc->net, dc->pin, any, &p);
	*path = pcb_alloc(2 * (na + np) * sizeof **path);
	put_path(*path, &m, p, np, 1);
	put_path(*path, &m, a, na, 0);
	free(a);
	free(p);
	return m;
}

// The loop of decoupling capacitor dc, g its ground net, sup the points
// of its copper from its pin back to its supply pad (nsup of them),
// into a new array (*m points); NULL where its ground pad reaches no
// via or pad of another part.  It runs from the end of the ground pad's
// copper along it to the capacitor, from its supply pad to its pin,
// then through the nearest pin of that part on the ground net and that
// pin's copper to a via or another part's pad; of a part with no pin on
// the ground net, through its nearest pin on another supply, that pin's
// copper to its decoupling capacitor and that capacitor's ground copper
// (with no capacitor, as a ground pin); closed straight.
static double *decap_loop(struct check *ck, const struct pcb_decap *dc, int g,
			  const double *sup, size_t nsup, size_t *m)
{
	const struct pcb *b = &ck->b;
	const struct pcb_end any = { (size_t)-1, 0 };
	struct pcb_end ret = nearest_pad_on(b, dc->pin.part, g, dc->pin);
	double *path[3] = { NULL, NULL, NULL };
	size_t np[3] = { 0, 0, 0 };
	double *v = NULL;

	np[0] = reach(ck, g, (struct pcb_end){ dc->part, 1 - dc->pad }, any,
		      &path[0]);
	if (!np[0]) {
		return NULL;
	}
	if (ret.part != (size_t)-1) {
		np[1] = reach_or_pad(ck, g, ret, any, &path[1]);
	} else {
		struct pcb_end o =
			other_supply(b, dc->pin.part, dc->net, dc->pin);
		struct pcb_decap oc;

		if (o.part != (size_t)-1 && decap_of_pin(b, o, &oc)) {
			np[1] = reach_or_pad(
				ck, oc.net, o,
				(struct pcb_end){ oc.part, oc.pad }, &path[1]);
			np[2] = reach_or_pad(
				ck, g, (struct pcb_end){ oc.part, 1 - oc.pad },
				any, &path[2]);
		} else if (o.part != (size_t)-1) {
			np[1] = reach_or_pad(ck, pcb_net_of(b, o.part, o.pad),
					     o, any, &path[1]);
		}
	}
	v = pcb_alloc(2 * (np[0] + nsup + np[1] + np[2]) * sizeof *v);
	*m = 0;
	put_path(v, m, path[0], np[0], 0);
	put_path(v, m, sup, nsup, 1);
	put_path(v, m, path[1], np[1], 1);
	put_path(v, m, path[2], np[2], 1);
	for (size_t k = 0; k < 3; k++) {
		free(path[k]);
	}
	return v;
}

// The loop through each part of two pins on two nets, but a net tie:
// from each pad the shortest copper of its net to the nearest pad of
// another part or via (a feedback resistor to the amplifier's two
// pins), closed straight between those ends; its area in plan view
// (enclosed).  A decoupling capacitor's loop (decap_loop) runs
// through the part it decouples.
static void loops(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		const struct pcb_end any = { (size_t)-1, 0 };
		struct pcb_decap dc;
		int n[2] = { 0, 0 };
		double *path[2] = { NULL, NULL };
		size_t np[2] = { 0, 0 };
		double *v = NULL;
		size_t m = 0;

		if (!p->placed || !p->fp || p->fp->npad != 2 || p->fp->ntie) {
			continue;
		}
		n[0] = pcb_net_of(&ck->b, q, 0);
		n[1] = pcb_net_of(&ck->b, q, 1);
		if (n[0] < 0 || n[1] < 0 || n[0] == n[1]) {
			continue;
		}
		memset(&dc, 0, sizeof dc);
		if (pcb_decap_any(&ck->b, q, &dc)) {
			np[dc.pad] = supply_path(ck, &dc, &path[dc.pad]);
		}
		if (np[dc.pad]) {
			v = decap_loop(ck, &dc, n[1 - dc.pad], path[dc.pad],
				       np[dc.pad], &m);
		} else {
			for (size_t k = 0; k < 2; k++) {
				np[k] = reach(ck, n[k],
					      (struct pcb_end){ q, k }, any,
					      &path[k]);
			}
		}
		if (!v && np[0] && np[1]) {
			v = pcb_alloc(2 * (np[0] + np[1]) * sizeof *v);
			put_path(v, &m, path[0], np[0], 0);
			put_path(v, &m, path[1], np[1], 1);
		}
		if (v) {
			printf("loop %s %s %s %s %.3f\n", p->name, pcb_ref(p),
			       ck->b.net[n[0]].name, ck->b.net[n[1]].name,
			       enclosed(v, m));
		}
		free(v);
		free(path[0]);
		free(path[1]);
	}
}

// The pin of pad at for a message: PART.NAME (REF pin N) of a part with
// pin names (in-:2,out:6), else PART.N (REF).
static const char *pin_label(struct check *ck, struct pcb_end at)
{
	static char buf[NAME_LEN];
	const struct pcb_part *p = &ck->b.part[at.part];
	const char *num = p->fp->pad[at.pad].name;
	const char *s = p->pins;
	size_t len = strlen(num);

	while (s && *s) {
		const char *c = strchr(s, ':');
		const char *e = strchr(s, ',');

		if (!e) {
			e = s + strlen(s);
		}
		if (c && c < e && (size_t)(e - c - 1) == len &&
		    !strncmp(c + 1, num, len)) {
			(void)snprintf(buf, sizeof buf, "%s.%.*s (%s pin %s)",
				       p->name, (int)(c - s), s, pcb_ref(p),
				       num);
			return buf;
		}
		s = *e ? e + 1 : e;
	}
	return pad_name(ck, at.part, at.pad);
}

// The part whose pad the copper of the supply of dc reaches first from
// its pin, past vias and the pin's own part's pads, or -1.
static long first_part(struct check *ck, const struct pcb_decap *dc)
{
	size_t *prev = NULL;
	size_t src = (size_t)-1;
	size_t goal = (size_t)-1;

	net_graph(ck, dc->net);
	src = node_of(ck, dc->pin);
	if (src == (size_t)-1) {
		return -1;
	}
	prev = pcb_alloc(ck->nnodes * sizeof *prev);
	goal = nearest_end(ck, src, dc->pin.part, 0, (size_t)-1, prev);
	free(prev);
	return goal == (size_t)-1 ? -1 : ck->nodes[goal].part;
}

// Whether end e of a net is a pad of a series part: a placed part of
// two pads whose other pad is on no ground (a bead, a resistor).
static int series_part(const struct pcb *b, struct pcb_end e)
{
	const struct pcb_part *p = &b->part[e.part];

	return p->placed && p->fp && p->fp->npad == 2 &&
	       !pcb_ground(b, pcb_net_of(b, e.part, 1 - e.pad));
}

// The pin of pad k of part q as a statement names it, PART.PIN, the
// part by its name in the source, the pin by its name if its symbol
// names its pins (pcb_pin reads either); the caller frees it.
static char *pin_word(const struct pcb *b, size_t q, size_t k)
{
	char *s = source_name(b, b->part[q].name);
	const char *num = b->part[q].fp->pad[k].name;
	const char *pin = num;
	int len = (int)strlen(num);
	const char *v = b->part[q].pins;
	size_t room = 0;
	char *t = NULL;

	while (v && *v) {
		const char *c = strchr(v, ':');
		const char *e = strchr(v, ',');

		if (!e) {
			e = v + strlen(v);
		}
		if (c && c < e && (int)(e - c - 1) == len &&
		    !strncmp(c + 1, num, (size_t)len)) {
			pin = v;
			len = (int)(c - v);
			break;
		}
		v = *e ? e + 1 : e;
	}
	room = strlen(s) + (size_t)len + 2;
	t = pcb_alloc(room);
	(void)snprintf(t, room, "%s.%.*s", s, len, pin);
	free(s);
	return t;
}

// Whether part p is a series part on the supply of dc: a placed part
// of two pads, the other on neither net of the capacitor (a bead, a
// resistor), not a capacitor across the same two.
static int in_series(const struct pcb *b, const struct pcb_decap *dc, size_t p)
{
	const struct pcb_part *q = &b->part[p];
	int g = pcb_net_of(b, dc->part, 1 - dc->pad);
	int n0 = 0;
	int n1 = 0;

	if (!q->placed || !q->fp || q->fp->npad != 2) {
		return 0;
	}
	n0 = pcb_net_of(b, p, 0);
	n1 = pcb_net_of(b, p, 1);
	if (n0 == dc->net) {
		return n1 != g && n1 != dc->net;
	}
	return n1 == dc->net && n0 != g;
}

// Notes each series part with a pad on the supply of dc nearer the
// capacitor's ground pad than its supply pad, and within the
// capacitor's length of it, when tracks join that supply (no plane):
// the ground pad stands between, and splits the supply node.
static void against_ground(struct check *ck, const struct pcb_decap *dc)
{
	const struct pcb *b = &ck->b;
	const struct pcb_net *nt = &b->net[dc->net];
	struct pcb_spot sup;
	struct pcb_spot gnd;

	if (nt->plane >= 0) {
		return;
	}
	pcb_spot(b, &b->part[dc->part], dc->pad, &sup);
	pcb_spot(b, &b->part[dc->part], 1 - dc->pad, &gnd);
	for (size_t i = 0; i < nt->nend; i++) {
		const struct pcb_part *p = &b->part[nt->end[i].part];
		struct pcb_spot s;
		double d = 0;

		if (nt->end[i].part == dc->part ||
		    !series_part(b, nt->end[i])) {
			continue;
		}
		pcb_spot(b, p, nt->end[i].pad, &s);
		d = pcb_spot_dist(&gnd, s.x, s.y);
		if (d < pcb_spot_dist(&sup, s.x, s.y) && d <= dc->len) {
			tell(ck,
			     "%s: note: %s stands against the ground pad of "
			     "%s; the supply node goes round it\n",
			     b->file, label(ck, p),
			     label(ck, &b->part[dc->part]));
		}
	}
}

// The length of the shortest copper of net n from the center of pad a
// to the center of pad c, through tracks, pads and vias (a plane, a
// region or an area aside), or -1 for none.
static double copper_len(struct check *ck, int n, struct pcb_end a,
			 struct pcb_end c)
{
	size_t src = 0;
	size_t dst = 0;
	double *d = NULL;
	char *done = NULL;
	size_t *prev = NULL;
	double len = -1;

	net_graph(ck, n);
	src = node_of(ck, a);
	dst = node_of(ck, c);
	if (src == (size_t)-1 || dst == (size_t)-1) {
		return -1;
	}
	d = pcb_alloc(ck->nnodes * sizeof *d);
	done = pcb_alloc(ck->nnodes);
	prev = pcb_alloc(ck->nnodes * sizeof *prev);
	for (size_t i = 0; i < ck->nnodes; i++) {
		d[i] = FAR;
	}
	d[src] = 0;
	for (;;) {
		size_t u = nearest(ck, d, done);

		if (u == (size_t)-1) {
			break;
		}
		done[u] = 1;
		if (u == dst) {
			len = d[u];
			break;
		}
		relax(ck, u, d, prev);
	}
	free(d);
	free(done);
	free((void *)prev);
	return len;
}

// Whether pad at of the board is the pad e of a statement, read in the
// source's names: the part of e is at's part, or its source's in a
// copy, and the pads are of one pin number.
static int stmt_pad(const struct pcb *b, struct pcb_end e, struct pcb_end at)
{
	char *s = source_name(b, b->part[at.part].name);
	int same = !strcmp(s, b->part[e.part].name) && b->part[e.part].fp &&
		   !strcmp(b->part[e.part].fp->pad[e.pad].name,
			   b->part[at.part].fp->pad[at.pad].name);

	free(s);
	return same;
}

// The copper allowed from the capacitor of dc to its pin: of a statement
// decap CAP.PIN PIN L naming the two, its line to *line; else rule
// decap, *line 0.
static double decap_allowed(struct check *ck, const struct pcb_decap *dc,
			    int *line)
{
	const struct pcb *b = &ck->b;

	*line = 0;
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end e[2];
		char *end = NULL;
		double l = 0;

		if (strcmp(st->w[0], "decap") != 0) {
			continue;
		}
		if (st->n == 4) {
			l = strtod(st->w[3], &end);
		}
		if (st->n != 4 || !pcb_pin(b, st->w[1], &e[0]) ||
		    !pcb_pin(b, st->w[2], &e[1]) || !end || *end || l <= 0) {
			continue;
		}
		if (stmt_pad(b, e[0], (struct pcb_end){ dc->part, dc->pad }) &&
		    stmt_pad(b, e[1], dc->pin)) {
			*line = st->line;
			return l;
		}
	}
	return b->decap;
}

// Faults each decap statement of no form decap CAP.PIN PIN L: two pins
// and a length.
static void decap_stmts(struct check *ck)
{
	for (size_t i = 0; i < ck->b.nown; i++) {
		const struct pcb_stmt *st = &ck->b.stmt[i];
		struct pcb_end e;
		struct pcb_end o;
		char *end = NULL;
		double l = 0;

		if (strcmp(st->w[0], "decap") != 0) {
			continue;
		}
		if (st->n == 4) {
			l = strtod(st->w[3], &end);
		}
		if (st->n != 4 || !pcb_pin(&ck->b, st->w[1], &e) ||
		    !pcb_pin(&ck->b, st->w[2], &o) || !end || *end || l <= 0) {
			pcb_error(&ck->b, st->line,
				  "decap CAP.PIN PIN L: a pin of a capacitor, "
				  "the pin it decouples and the most copper "
				  "between, in mm");
		} else if (pcb_net_of(&ck->b, e.part, e.pad) < 0 ||
			   pcb_net_of(&ck->b, e.part, e.pad) !=
				   pcb_net_of(&ck->b, o.part, o.pad)) {
			pcb_error(&ck->b, st->line,
				  "decap %s %s: the capacitor's supply pin "
				  "and the pin it decouples, on one net",
				  st->w[1], st->w[2]);
		}
	}
}

// The net of the pin w as the source names it (in a copy, the
// source's), else n.
static int src_net(const struct pcb *b, const char *w, int n)
{
	struct pcb_end e;
	int m = -1;

	if (pcb_pin(b, w, &e)) {
		m = pcb_net_of(b, e.part, e.pad);
	}
	return m >= 0 ? m : n;
}

// Whether net n has a plane or a region of one.
static int on_plane(const struct pcb *b, int n)
{
	if (b->net[n].plane >= 0) {
		return 1;
	}
	for (size_t l = 0; l < b->nregion; l++) {
		if (!b->region[l].area && b->region[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// The area of net n that holds the center of pad at on its layer (a
// hole on any), as region index times the pieces plus one plus the
// piece, so two pads on one piece give the same; -1 for none.
static long area_piece(const struct pcb *b, const struct pcb_area *a, int n,
		       struct pcb_end at)
{
	struct pcb_spot s;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	for (size_t r = 0; a && r < b->nregion; r++) {
		const struct pcb_region *g = &b->region[r];
		long p = 0;

		if (!g->area || g->net != n ||
		    (s.layer >= 0 && s.layer != g->layer)) {
			continue;
		}
		p = pg_piece_at(&a[r].cut, s.x, s.y);
		if (p >= 0 && a[r].kept[p]) {
			return ((long)r * ((long)a[r].cut.npiece + 1)) + p;
		}
	}
	return -1;
}

// Faults a decoupling capacitor whose supply pad reaches its pin only
// through the plane, or by more copper than allowed (decap_allowed),
// pad center to pad center (a pad on one piece of an area, a as laid,
// with the pin straight across it); with the statements that answer
// it, the placement first; returns whether it did.  A capacitor on an
// area of its net that the pin is not on is the pour's (a converter's
// input or output), no fault.
static int decap_far(struct check *ck, const struct pcb_decap *dc,
		     const struct pcb_area *a)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[dc->part];
	struct pcb_spot s;
	int line = 0;
	double max = decap_allowed(ck, dc, &line);
	double len = copper_len(ck, dc->net,
				(struct pcb_end){ dc->part, dc->pad }, dc->pin);
	int plane = on_plane(b, dc->net);
	char what[LONG_MSG_LEN];
	char over[NAME_LEN];
	char hint[LONG_MSG_LEN];
	char *cw = NULL;
	char *pw = NULL;
	char *pn = NULL;

	long ca = area_piece(b, a, dc->net,
			     (struct pcb_end){ dc->part, dc->pad });
	struct pcb_spot c0;
	struct pcb_spot c1;

	if (ca >= 0 && ca != area_piece(b, a, dc->net, dc->pin)) {
		return 0;
	}
	if (ca >= 0) {
		pcb_spot(b, p, dc->pad, &c0);
		pcb_spot(b, &b->part[dc->pin.part], dc->pin.pad, &c1);
		if (len < 0 || hypot(c0.x - c1.x, c0.y - c1.y) < len) {
			len = hypot(c0.x - c1.x, c0.y - c1.y);
		}
	}
	if (len >= 0 && len <= max + SLACK) {
		return 0;
	}
	if (line) {
		(void)snprintf(over, sizeof over, "line %d (decap) %.2f", line,
			       max);
	} else {
		(void)snprintf(over, sizeof over, "rule decap %.2f", max);
	}
	if (len >= 0) {
		(void)snprintf(what, sizeof what,
			       "%s decouples %s by %.2f mm of copper, over %s",
			       label(ck, p), pin_label(ck, dc->pin), len, over);
	} else {
		(void)snprintf(what, sizeof what, "%s decouples %s, but %s",
			       label(ck, p), pin_label(ck, dc->pin),
			       plane ? "reaches it only through the plane" :
				       "no track joins them");
	}
	cw = pin_word(b, dc->part, dc->pad);
	pw = pin_word(b, dc->pin.part, dc->pin.pad);
	pn = source_name(b, p->name);
	if (dc->far > dc->len) {
		(void)snprintf(hint, sizeof hint,
			       "; try: place %s WAY from %s, then ", pn, pw);
	} else {
		(void)snprintf(hint, sizeof hint, "; try: ");
	}
	(void)snprintf(hint + strlen(hint), sizeof hint - strlen(hint),
		       "%s %s %s %s; last, where no place is nearer, decap "
		       "%s %s %.2f allows this one join",
		       plane ? "on" : "path",
		       plane ? b->layer[p->bottom ? b->nlayer - 1 : 0].name :
			       b->net[src_net(b, cw, dc->net)].name,
		       cw, pw, cw, pw, len > max ? len : max);
	pcb_spot(b, p, dc->pad, &s);
	fault_hint(ck, what, s.x, s.y, hint);
	free(cw);
	free(pw);
	free(pn);
	return 1;
}

// Each decoupling capacitor: a fault when its supply pad reaches its pin
// only through the plane or by long copper (decap_far); else notes of
// one farther from its pin than its length, or whose copper from the
// pin reaches a series part (a bead) before it; and notes of a series
// part against its ground pad.
static void decaps(struct check *ck)
{
	const struct pcb_area *a = NULL;

	decap_stmts(ck);
	for (size_t r = 0; r < ck->b.nregion; r++) {
		if (ck->b.region[r].area) {
			a = ck->areas;
		}
	}
	for (size_t q = 0; q < ck->b.npart; q++) {
		struct pcb_decap dc;

		memset(&dc, 0, sizeof dc);
		if (!pcb_decap(&ck->b, q, &dc)) {
			continue;
		}
		if (!decap_far(ck, &dc, a)) {
			const long first = first_part(ck, &dc);

			if (dc.far > dc.len) {
				tell(ck,
				     "%s: note: %s decouples %s from %.1f mm "
				     "away\n",
				     ck->b.file, label(ck, &ck->b.part[q]),
				     pin_label(ck, dc.pin), dc.far);
			}
			if (first >= 0 && (size_t)first != q &&
			    in_series(&ck->b, &dc, (size_t)first)) {
				tell(ck,
				     "%s: note: %s decouples %s, but %s "
				     "comes before it\n",
				     ck->b.file, label(ck, &ck->b.part[q]),
				     pin_label(ck, dc.pin),
				     label(ck, &ck->b.part[first]));
			}
		}
		against_ground(ck, &dc);
	}
}

// How far box o is out from courtyard c on side s (0 above, 1 below, 2
// left, 3 right).
static double side_gap(const double c[4], const double o[4], int s)
{
	switch (s) {
	case 0:
		return o[1] - c[3];
	case 1:
		return c[1] - o[3];
	case 2:
		return c[0] - o[2];
	default:
		return o[0] - c[2];
	}
}

// The free room of a side of courtyard c out to box o: how far o is, if
// it faces that side (0 if it overlaps c), else *room as it was.
static void room_to(const double c[4], const double o[4], int side,
		    double *room)
{
	int across = side == 0 || side == 1; // above, below: along x
	int faces = across ? !(o[2] <= c[0] || o[0] >= c[2]) :
			     !(o[3] <= c[1] || o[1] >= c[3]);
	double d = NAN;

	if (!faces) {
		return;
	}
	if (o[0] < c[2] && o[2] > c[0] && o[1] < c[3] && o[3] > c[1]) {
		*room = 0;
		return;
	}
	d = side_gap(c, o, side);
	if (d >= 0 && d < *room) {
		*room = d;
	}
}

// The room of each side r of courtyard c out to box o.
static void rooms_to(const double c[4], const double o[4], double r[4])
{
	for (int s = 0; s < 4; s++) {
		room_to(c, o, s, &r[s]);
	}
}

// The room of each side r of courtyard c of a part on a side (bottom or
// not) out to part op: its courtyard on that side, its openings, the
// keep-outs of its holes, and its unplated holes.
static void part_rooms(const struct pcb *b, const struct pcb_part *op,
		       int bottom, const double c[4], double r[4])
{
	double oc[4];

	pcb_court(op, oc);
	if (op->bottom == bottom && !op->fp->nocourt) {
		rooms_to(c, oc, r);
	}
	for (size_t k = 0; k < op->fp->npad; k++) {
		struct pcb_end at = { (size_t)(op - b->part), k };
		struct pcb_disk d = { NAN, NAN, NAN };
		double ob[4];

		if (pcb_opening(b, at, bottom, ob)) {
			rooms_to(c, ob, r);
		}
		if (pcb_keepout(b, op, k, &d)) {
			const double kb[4] = { d.x - d.r, d.y - d.r, d.x + d.r,
					       d.y + d.r };

			rooms_to(c, kb, r);
		}
	}
	for (size_t k = 0; k < op->fp->nnpth; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };
		struct pcb_disk e = { NAN, NAN, NAN };
		double kb[4];

		pcb_npth_at(op, k, &d);
		if (pcb_npth_keepout(op, k, &e)) {
			d.r = fmax(d.r, e.r);
		}
		kb[0] = d.x - d.r;
		kb[1] = d.y - d.r;
		kb[2] = d.x + d.r;
		kb[3] = d.y + d.r;
		rooms_to(c, kb, r);
	}
}

// The room of each side r of courtyard c out to the board's edge rule:
// its outline and its cutouts.
static void edge_rooms(const struct pcb *b, const double c[4], double r[4])
{
	const double e = b->edge;
	const double rim[4] = { b->board[3] - e - c[3], c[1] - b->board[1] - e,
				c[0] - b->board[0] - e,
				b->board[2] - e - c[2] };

	for (int s = 0; s < 4; s++) {
		r[s] = fmax(0, fmin(r[s], rim[s]));
	}
	for (size_t k = 0; k < b->ncut; k++) {
		const double *ct = b->cut[k];
		const double cb[4] = { ct[0] - e, ct[1] - e, ct[2] + e,
				       ct[3] + e };

		rooms_to(c, cb, r);
	}
}

// Prints, for each part placed, the free room on each side of its
// courtyard, in mm out to ROOM_MOST: to the courtyards and the openings
// of the mask of the other parts of its side, the keep-outs of the holes
// and the board's edge rule.
static void rooms(const struct check *ck)
{
	static const char *const sides[] = { "above", "below", "left",
					     "right" };
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		double c[4];
		double r[4] = { ROOM_MOST, ROOM_MOST, ROOM_MOST, ROOM_MOST };

		if (!p->placed || !p->fp) {
			continue;
		}
		pcb_court(p, c);
		edge_rooms(b, c, r);
		for (size_t o = 0; o < b->npart; o++) {
			const struct pcb_part *op = &b->part[o];

			if (o != q && op->placed && op->fp) {
				part_rooms(b, op, p->bottom, c, r);
			}
		}
		printf("room %s %s", p->name, pcb_ref(p));
		for (int s = 0; s < 4; s++) {
			printf(" %s %.2f", sides[s], r[s]);
		}
		printf("\n");
	}
}

// Whether the group is a copy or in one, whose source is noted.
static int of_copy(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->ncopy; i++) {
		if (in_group(group, b->copy[i].group,
			     strlen(b->copy[i].group))) {
			return 1;
		}
	}
	return 0;
}

// A note for each group of three parts placed or more, loose in the
// round of block s (of no block in it): it is to be a block of its own.
static void loose_in_block(struct check *ck, size_t s)
{
	const struct pcb_stmt *st = &ck->b.stmt[s];
	char **g = NULL;
	size_t *n = NULL;
	size_t ng = 0;

	for (size_t k = 0; k < ck->b.npart; k++) {
		const char *name = ck->b.part[k].name;
		size_t at = strlen(st->w[1]) + 1;

		if (!ck->b.part[k].placed ||
		    pcb_block_stmt(&ck->b, name) != (long)s) {
			continue;
		}
		for (const char *d = strchr(name + at, '.'); d;
		     d = strchr(d + 1, '.')) {
			size_t len = (size_t)(d - name);
			size_t i = 0;

			while (i < ng && (strlen(g[i]) != len ||
					  strncmp(g[i], name, len) != 0)) {
				i++;
			}
			if (i == ng) {
				g = (char **)pcb_grow((void *)g, ng, sizeof *g);
				n = pcb_grow(n, ng, sizeof *n);
				g[ng] = pcb_alloc(len + 1);
				memcpy(g[ng], name, len);
				g[ng][len] = 0;
				n[ng++] = 0;
			}
			n[i]++;
		}
	}
	for (size_t i = 0; i < ng; i++) {
		if (n[i] >= LOOSE_FEWEST) {
			tell(ck,
			     "%s:%d: note: %s has %zu parts loose in the "
			     "round of %s; lay it out as a block of its own "
			     "(block %s)\n",
			     ck->b.file, st->line, g[i], n[i], st->w[1], g[i]);
		}
		free(g[i]);
	}
	free((void *)g);
	free(n);
}

// Notes, not faults: each group not placed yet, and each net that waits
// for it: a plane net checked so far among its placed parts alone, any
// other net not routed till the group is placed.
static void notes(struct check *ck)
{
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		if (!strcmp(ck->b.stmt[s].w[0], "unplaced") &&
		    ck->b.stmt[s].n == 2) {
			tell(ck, "%s:%d: note: %s is not placed yet\n",
			     ck->b.file, ck->b.stmt[s].line,
			     ck->b.stmt[s].w[1]);
		}
	}
	for (size_t k = 0; k < ck->b.nnet; k++) {
		if (ck->b.net[k].waits && ck->b.net[k].nend) {
			tell(ck,
			     "%s: note: net %s waits for parts not placed\n",
			     ck->b.file, ck->b.net[k].name);
		}
	}
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		const struct pcb_stmt *st = &ck->b.stmt[s];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    strchr(st->w[1], '.') && !of_copy(&ck->b, st->w[1])) {
			loose_in_block(ck, s);
		}
	}
}

// A note for each two tracks of one net on one layer that run side by
// side, the one doubling the other (pcb_doubles): copper that is there
// twice, told from the end of the stretch of the lesser x (of x alike,
// the lesser y) to the other; but for two joins of decoupling
// capacitors to two pins (pcb_decap_joins).
static void doubled(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = i + 1; j < b->ntrack; j++) {
			const struct pcb_track *u = &b->track_[j];
			struct pcb_seg s = { { 0, 0 }, { 0, 0 } };
			int up = 0;

			if (u->net != t->net || u->layer != t->layer ||
			    !pcb_doubles(b, t, u, &s) ||
			    pcb_decap_joins(b, t, u)) {
				continue;
			}
			up = s.a.x > s.b.x + SLACK ||
			     (fabs(s.a.x - s.b.x) <= SLACK && s.a.y > s.b.y);
			tell(ck,
			     "%s: note: net %s: two tracks run side by side "
			     "from %.3f %.3f to %.3f %.3f\n",
			     b->file, b->net[t->net].name, up ? s.b.x : s.a.x,
			     up ? s.b.y : s.a.y, up ? s.a.x : s.b.x,
			     up ? s.a.y : s.b.y);
		}
	}
}

// Whether the run from a to c of track t lies in a pad or a via of its
// net: the pad's copper (pcb(5), Shape).
static int in_own_pad(const struct pcb *b, const struct pcb_track *t,
		      const double a[2], const double c[2])
{
	struct pcb_seg sa = { { a[0], a[1] }, { a[0], a[1] } };
	struct pcb_seg sc = { { c[0], c[1] }, { c[0], c[1] } };
	struct pcb_piece pa = pcb_new_piece(t->net, t->layer, sa, 0);
	struct pcb_piece pc = pcb_new_piece(t->net, t->layer, sc, 0);

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_piece o;

			if (pcb_net_of(b, q, k) != t->net) {
				continue;
			}
			o = pcb_pad_piece(b, q, k);
			if ((o.layer < 0 || o.layer == t->layer) &&
			    pcb_gap(&pa, &o) < TOUCH &&
			    pcb_gap(&pc, &o) < TOUCH) {
				return 1;
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		struct pcb_piece o;

		if (b->via[i].net != t->net) {
			continue;
		}
		o = pcb_via_piece(b, &b->via[i]);
		if (pcb_gap(&pa, &o) < TOUCH && pcb_gap(&pc, &o) < TOUCH) {
			return 1;
		}
	}
	return 0;
}

// The step a stretch of copper laid twice is trimmed by, out of the
// pads and vias of its net, in mm.
#define OVERLAP_STEP 0.005

// Of segment j of track t and segment k of track u, of one net on one
// layer, parallel, their middle lines nearer than the narrower width
// but not one (copper no wider than a track):
// the stretch of the one beside the other, out of the pads and vias of
// their net (in_own_pad), into s, its offset into *off; whether it is
// longer than the narrower width.
static int overlap(const struct pcb *b, const struct pcb_track *t, size_t j,
		   const struct pcb_track *u, size_t k, struct pcb_seg *s,
		   double *off)
{
	const double *a = t->xy + (2 * j) - 2;
	const double *c = u->xy + (2 * k) - 2;
	const double d[2] = { a[2] - a[0], a[3] - a[1] };
	const double e[2] = { c[2] - c[0], c[3] - c[1] };
	double l = hypot(d[0], d[1]);
	double m = hypot(e[0], e[1]);
	double w = fmin(t->w, u->w);
	double r[2];
	double lo = 0;
	double hi = 0;

	if (l < PCB_SHORT_RUN || m < PCB_SHORT_RUN ||
	    fmax(a[0], a[2]) + w < fmin(c[0], c[2]) ||
	    fmax(c[0], c[2]) + w < fmin(a[0], a[2]) ||
	    fmax(a[1], a[3]) + w < fmin(c[1], c[3]) ||
	    fmax(c[1], c[3]) + w < fmin(a[1], a[3]) ||
	    fabs((d[0] * e[1]) - (d[1] * e[0])) > PCB_SQUARE * l * m) {
		return 0;
	}
	*off = fabs(((c[0] - a[0]) * d[1]) - ((c[1] - a[1]) * d[0])) / l;
	r[0] = (((c[0] - a[0]) * d[0]) + ((c[1] - a[1]) * d[1])) / l;
	r[1] = (((c[2] - a[0]) * d[0]) + ((c[3] - a[1]) * d[1])) / l;
	if (*off < PCB_SQUARE || *off >= w - SLACK) {
		return 0;
	}
	lo = fmax(fmin(r[0], r[1]), 0);
	hi = fmin(fmax(r[0], r[1]), l);
	// Trimmed at each end while in a pad or a via of its net: copper
	// there anyway.
	for (int f = 0; f < 2 && hi - lo > w; f++) {
		double *at = f ? &hi : &lo;
		double step = f ? -OVERLAP_STEP : OVERLAP_STEP;

		for (;;) {
			double p[2] = { a[0] + (d[0] * *at / l),
					a[1] + (d[1] * *at / l) };

			if (hi - lo <= w || !in_own_pad(b, t, p, p)) {
				break;
			}
			*at += step;
		}
	}
	if (hi - lo <= w) {
		return 0;
	}
	s->a = (struct pcb_pt){ a[0] + (d[0] * lo / l),
				a[1] + (d[1] * lo / l) };
	s->b = (struct pcb_pt){ a[0] + (d[0] * hi / l),
				a[1] + (d[1] * hi / l) };
	return 1;
}

// A note for each two segments of tracks of one net on one layer that
// lie on each other (overlap), parallel and off by less than the
// narrower width, but for tracks doubling each other, noted already
// (doubled): copper widened there; from the end of the stretch of the
// lesser x (of x alike, the lesser y) to the other.
static void overlaps(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t i2 = i; t->net >= 0 && i2 < b->ntrack; i2++) {
			const struct pcb_track *u = &b->track_[i2];
			int told = 0;

			if (u->net != t->net || u->layer != t->layer ||
			    (u != t && pcb_doubles(b, t, u, NULL))) {
				continue;
			}
			for (size_t j = 1; !told && j < t->n; j++) {
				for (size_t k = u == t ? j + 2 : 1;
				     !told && k < u->n; k++) {
					struct pcb_seg s;
					double off = 0;
					int up = 0;

					if (!overlap(b, t, j, u, k, &s, &off)) {
						continue;
					}
					up = s.a.x > s.b.x + SLACK ||
					     (fabs(s.a.x - s.b.x) <= SLACK &&
					      s.a.y > s.b.y);
					tell(ck,
					     "%s: note: net %s: tracks on %s "
					     "lie on each other, %.3f mm "
					     "apart, under the width %.2f, "
					     "from %.3f %.3f to %.3f %.3f\n",
					     b->file, b->net[t->net].name,
					     b->layer[t->layer].name, off,
					     fmin(t->w, u->w),
					     up ? s.b.x : s.a.x,
					     up ? s.b.y : s.a.y,
					     up ? s.a.x : s.b.x,
					     up ? s.a.y : s.b.y);
					told = 1;
				}
			}
		}
	}
}
// A note for each sharp turn of a track (pcb_sharp_turn), at the angle
// of its runs, and each short run (pcb_short_run) not in a pad or via
// of its net (in_own_pad), from its end of the lesser x (of x alike, the
// lesser y) to the other.
static void sharp(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const char *net = t->net >= 0 ? b->net[t->net].name : "-";

		for (size_t k = 1; k < t->n; k++) {
			const double *a = t->xy + (2 * k) - 2;
			int up = a[0] > a[2] + SLACK ||
				 (fabs(a[0] - a[2]) <= SLACK && a[1] > a[3]);

			if (k + 1 < t->n && pcb_sharp_turn(t->xy, k)) {
				const double d[4] = { a[0] - a[2], a[1] - a[3],
						      a[4] - a[2],
						      a[5] - a[3] };
				double ang =
					atan2(fabs((d[0] * d[3]) -
						   (d[1] * d[2])),
					      (d[0] * d[2]) + (d[1] * d[3])) *
					180 / M_PI;

				tell(ck,
				     "%s: note: net %s: a track on %s bends "
				     "at an acute angle, %.0f degrees, at "
				     "%.3f %.3f\n",
				     b->file, net, b->layer[t->layer].name, ang,
				     a[2], a[3]);
			}
			if (pcb_short_run(a[2] - a[0], a[3] - a[1]) &&
			    !in_own_pad(b, t, a, a + 2)) {
				tell(ck,
				     "%s: note: net %s: a run of a track on %s "
				     "is %.3f mm long, under %.2f, from %.3f "
				     "%.3f to %.3f %.3f\n",
				     b->file, net, b->layer[t->layer].name,
				     hypot(a[2] - a[0], a[3] - a[1]),
				     PCB_SHORT_RUN, a[up ? 2 : 0],
				     a[up ? 3 : 1], a[up ? 0 : 2],
				     a[up ? 1 : 3]);
			}
		}
	}
}

// The legs of a corner at right angles told (square), at least the
// track's width; the angles of a turn that is one; and the cut tried of
// one, its legs this share of the track's width (pcbroute(1) cuts no
// shorter).
#define SQUARE_LEG 1.0
#define SQUARE_LOW 80.0
#define SQUARE_HIGH 100.0
#define SQUARE_CUT 0.25

// Whether point v of track t is in a pad on its layer.
static int in_a_pad(const struct pcb *b, const struct pcb_track *t,
		    const double v[2])
{
	struct pcb_seg sv = { { v[0], v[1] }, { v[0], v[1] } };
	struct pcb_piece pv = pcb_new_piece(t->net, t->layer, sv, 0);

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_piece o = pcb_pad_piece(b, q, k);

			if ((o.layer < 0 || o.layer == t->layer) &&
			    pcb_gap(&pv, &o) < TOUCH) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether other copper of the net of track t joins it at point v:
// another of its tracks, a via, or an area or region of its net.
static int joined_at(const struct pcb *b, const struct pcb_track *t,
		     const double v[2])
{
	struct pcb_seg sv = { { v[0], v[1] }, { v[0], v[1] } };
	struct pcb_piece pv = pcb_new_piece(t->net, t->layer, sv, 0);

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *u = &b->track_[i];

		for (size_t j = 1; u != t && u->net == t->net &&
				   u->layer == t->layer && j < u->n;
		     j++) {
			struct pcb_piece o = pcb_seg_piece(b, u, j);

			if (pcb_gap(&pv, &o) < PCB_ON) {
				return 1;
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		struct pcb_piece o = pcb_via_piece(b, &b->via[i]);

		if (b->via[i].net == t->net && pcb_gap(&pv, &o) < PCB_ON) {
			return 1;
		}
	}
	for (size_t l = 0; l < b->nregion; l++) {
		const struct pcb_region *r = &b->region[l];

		if (r->net == t->net && r->layer == t->layer &&
		    v[0] >= r->box[0] && v[1] >= r->box[1] &&
		    v[0] <= r->box[2] && v[1] <= r->box[3]) {
			return 1;
		}
	}
	return 0;
}

// Why corner k of track t, at right angles, has no cut at 45 degrees
// (pcb(5) Shape), into why of n: a track statement's or a neck's
// copper; other copper of its net joining it there; else a cut with
// legs SQUARE_CUT of the track's width, as pcbroute(1) cuts no shorter,
// tried: leaving the stub out of a pad too short, or nearer other
// copper than a rule lets (naming it); else it fits.
static void square_why(const struct pcb *b, const struct pcb_track *t, size_t k,
		       char *why, size_t n)
{
	const double *v = t->xy + (2 * k);
	const double u[4] = { v[0] - v[-2], v[1] - v[-1], v[2] - v[0],
			      v[3] - v[1] };
	double l1 = hypot(u[0], u[1]);
	double l2 = hypot(u[2], u[3]);
	double leg = SQUARE_CUT * t->w;
	double *xy = NULL;
	double ac[4];
	struct pcb_track cut = *t;
	struct pcb_piece pc;
	struct pcb_breach br;
	char words[MSG_LEN];

	if (pcb_link_stated(b, t->link)) {
		(void)snprintf(why, n, "as a track statement lays it");
		return;
	}
	if (pcb_is_neck(b, t->link)) {
		(void)snprintf(why, n, "a neck (pcb(5) Shape)");
		return;
	}
	if (joined_at(b, t, v)) {
		(void)snprintf(why, n,
			       "other copper of its net joins it there");
		return;
	}
	for (int i = 0; i < 2; i++) {
		ac[i] = v[i] - (u[i] / l1 * leg);
		ac[2 + i] = v[i] + (u[2 + i] / l2 * leg);
	}
	xy = pcb_alloc(2 * (t->n + 1) * sizeof *xy);
	memcpy(xy, t->xy, 2 * k * sizeof *xy);
	memcpy(xy + (2 * k), ac, 4 * sizeof *xy);
	memcpy(xy + (2 * k) + 4, t->xy + (2 * k) + 2,
	       2 * (t->n - k - 1) * sizeof *xy);
	cut.xy = xy;
	cut.n = t->n + 1;
	memset(&br, 0, sizeof br);
	if (!pcb_track_square(b, &cut, &br)) {
		pcb_breach_text(&br, words, sizeof words);
		(void)snprintf(why, n, "no room past a pad: a cut %s", words);
	} else {
		cut.xy = ac;
		cut.n = 2;
		pc = pcb_seg_piece(b, &cut, 1);
		memset(&br, 0, sizeof br);
		if (!pcb_piece_legal(b, &pc, 1, &br)) {
			pcb_breach_text(&br, words, sizeof words);
			(void)snprintf(why, n, "no room: a cut %s", words);
		} else {
			(void)snprintf(why, n,
				       "a cut fits (pcbroute(1) "
				       "cuts it in its next round)");
		}
	}
	free(xy);
}

// A note for each corner of a track at right angles (its runs at
// SQUARE_LOW to SQUARE_HIGH degrees, each SQUARE_LEG widths long or
// more, the corner in no pad) that is not cut at 45 degrees, and why
// (square_why).
static void square(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const char *net = t->net >= 0 ? b->net[t->net].name : "-";

		for (size_t k = 1; k + 1 < t->n; k++) {
			const double *a = t->xy + (2 * k) - 2;
			const double d[4] = { a[2] - a[0], a[3] - a[1],
					      a[4] - a[2], a[5] - a[3] };
			double l1 = hypot(d[0], d[1]);
			double l2 = hypot(d[2], d[3]);
			double ang = 0;
			char why[LONG_MSG_LEN];

			if (l1 < SQUARE_LEG * t->w || l2 < SQUARE_LEG * t->w) {
				continue;
			}
			ang = acos(fmax(-1, fmin(1, ((d[0] * d[2]) +
						     (d[1] * d[3])) /
							    (l1 * l2)))) *
			      180 / M_PI;
			if (ang < SQUARE_LOW || ang > SQUARE_HIGH ||
			    in_a_pad(b, t, a + 2)) {
				continue;
			}
			square_why(b, t, k, why, sizeof why);
			tell(ck,
			     "%s: note: net %s: a track on %s turns at a "
			     "right angle at %.3f %.3f, uncut: %s\n",
			     b->file, net, b->layer[t->layer].name, a[2], a[3],
			     why);
		}
	}
}

// The most ways round a jog tried (pcb_jog_ways).
#define JOG_WAYS 32

// Whether net n is one of a pair statement's: its tracks stay as laid.
static int pair_net(const struct pcb *b, int n)
{
	for (size_t s = 0; n >= 0 && s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if (!strcmp(st->w[0], "pair") && (st->n == 3 || st->n == 4) &&
		    (!strcmp(st->w[1], b->net[n].name) ||
		     !strcmp(st->w[2], b->net[n].name))) {
			return 1;
		}
	}
	return 0;
}

// Whether run k of the points xy of track t is a jog: shorter than the
// track is wide, and short (under PCB_SHORT_RUN) or not in a pad or via
// of its net (in_own_pad).
static int is_jog(const struct pcb *b, const struct pcb_track *t,
		  const double *xy, size_t k)
{
	const double *a = xy + (2 * k);

	double len = hypot(a[2] - a[0], a[3] - a[1]);

	return len < t->w - SLACK &&
	       (len < PCB_SHORT_RUN || !in_own_pad(b, t, a, a + 2));
}

// The jogs (is_jog) of the points xy (n of them) of track t.
static size_t jogs_of(const struct pcb *b, const struct pcb_track *t,
		      const double *xy, size_t n)
{
	size_t c = 0;

	for (size_t k = 0; k + 1 < n; k++) {
		c += is_jog(b, t, xy, k) != 0;
	}
	return c;
}

// Whether point v of track t lies in a pad or via of its net that an
// end of t is in.
static int in_end(const struct pcb *b, const struct pcb_track *t,
		  const double v[2])
{
	for (int e = 0; e < 2; e++) {
		const double *q = t->xy + (e ? (2 * t->n) - 2 : 0);

		if (in_own_pad(b, t, q, v)) {
			return 1;
		}
	}
	return 0;
}

// The cell, in mm, the copper round a way is looked over in for holes.
#define HOLE_STEP 0.02

// Of the copper of the net of track t on its layer but t (its pads,
// vias and other tracks' runs), whether any comes nearer the runs of way
// w than the board's clearance without touching them, where the runs of
// t from point w->i to w->j touched it or came no nearer; or whether t
// laid along xy (np points) leaves more of no copper wholly enclosed by
// that copper near the way than it did (pcb_enclosed): a sliver or an
// acid trap opened (pcbroute(1) lays no such way).
static int opens_sliver(const struct pcb *b, const struct pcb_track *t,
			const struct pcb_jog_way *w, const double *xy,
			size_t np)
{
	double cl = b->clearance - SLACK;
	double pad = (2 * t->w) + b->clearance;
	double box[4] = { FAR, FAR, -FAR, -FAR };
	size_t i = w->i;
	size_t j = w->j;
	const double *q = w->q;
	size_t nq = w->nq;
	size_t n = 0;
	struct pcb_piece *own = NULL;
	int opens = 0;

	for (size_t a = 0; a < b->npart; a++) {
		const struct pcb_part *pt = &b->part[a];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_piece o;

			if (pcb_net_of(b, a, k) != t->net) {
				continue;
			}
			o = pcb_pad_piece(b, a, k);
			if (o.layer < 0 || o.layer == t->layer) {
				own = pcb_grow(own, n, sizeof *own);
				own[n++] = o;
			}
		}
	}
	for (size_t v = 0; v < b->nvia; v++) {
		if (b->via[v].net == t->net) {
			own = pcb_grow(own, n, sizeof *own);
			own[n++] = pcb_via_piece(b, &b->via[v]);
		}
	}
	for (size_t u = 0; u < b->ntrack; u++) {
		const struct pcb_track *o = &b->track_[u];

		for (size_t k = 1; o != t && o->net == t->net &&
				   o->layer == t->layer && k < o->n;
		     k++) {
			own = pcb_grow(own, n, sizeof *own);
			own[n++] = pcb_seg_piece(b, o, k);
		}
	}
	for (size_t k = 0; !opens && k < n; k++) {
		double now = FAR;
		double was = FAR;

		for (size_t m = 1; m < nq; m++) {
			struct pcb_seg sg = { { q[(2 * m) - 2],
						q[(2 * m) - 1] },
					      { q[2 * m], q[(2 * m) + 1] } };
			struct pcb_piece p =
				pcb_new_piece(t->net, t->layer, sg, t->w);

			now = fmin(now, pcb_gap(&p, &own[k]));
		}
		if (now <= TOUCH || now >= cl) {
			continue;
		}
		for (size_t m = i + 1; m <= j; m++) {
			struct pcb_piece p = pcb_seg_piece(b, t, m);

			was = fmin(was, pcb_gap(&p, &own[k]));
		}
		opens = was <= TOUCH || was >= cl;
	}
	for (size_t k = 0; k < nq + (j + 1 - i); k++) {
		const double *a = k < nq ? q + (2 * k) :
					   t->xy + (2 * (i + k - nq));

		box[0] = fmin(box[0], a[0] - pad);
		box[1] = fmin(box[1], a[1] - pad);
		box[2] = fmax(box[2], a[0] + pad);
		box[3] = fmax(box[3], a[1] + pad);
	}
	opens = opens || pcb_enclosed(own, n, xy, np, t->net, t->layer, t->w,
				      box, HOLE_STEP) >
				 pcb_enclosed(own, n, t->xy, t->n, t->net,
					      t->layer, t->w, box, HOLE_STEP);
	free(own);
	return opens;
}

// Whether track t may be laid along way w round its jog, as pcbroute(1)
// would (its tidying): fewer jogs (is_jog) and no more runs, no
// sliver opened (opens_sliver);
// square (pcb_track_square), no run at 45 degrees in a pad or via of
// its net, each new run keeping every rule of copper
// (pcb_piece_legal), each end still joined and in the pad or via it was
// in, and no point that goes joined by other copper of its net
// (joined_at) but in the pad or via an end of t is in.
static int jog_fits(const struct pcb *b, const struct pcb_track *t,
		    const struct pcb_jog_way *w)
{
	double *xy = pcb_alloc(2 * (t->n + PCB_JOG_REACH + 3) * sizeof *xy);
	struct pcb_track u = *t;
	size_t m = 0;
	int ok = 1;

	for (size_t k = 0; k < t->n; k++) {
		const double *q = k < w->i || k > w->j ? t->xy + (2 * k) : NULL;
		size_t nq = k == w->i ? w->nq : 0;

		for (size_t j = 0; j < nq; j++) {
			if (!m || hypot(xy[(2 * m) - 2] - w->q[2 * j],
					xy[(2 * m) - 1] - w->q[(2 * j) + 1]) >=
					  SLACK) {
				xy[2 * m] = w->q[2 * j];
				xy[(2 * m) + 1] = w->q[(2 * j) + 1];
				m++;
			}
		}
		if (q && (!m || hypot(xy[(2 * m) - 2] - q[0],
				      xy[(2 * m) - 1] - q[1]) >= SLACK)) {
			xy[2 * m] = q[0];
			xy[(2 * m) + 1] = q[1];
			m++;
		}
	}
	u.xy = xy;
	u.n = m;
	ok = m <= t->n && jogs_of(b, t, xy, m) < jogs_of(b, t, t->xy, t->n);
	ok = ok && pcb_track_square(b, &u, NULL);
	for (int e = 0; ok && e < 2; e++) {
		const double *was = t->xy + (e ? (2 * t->n) - 2 : 0);
		const double *now = xy + (e ? (2 * m) - 2 : 0);

		ok = (!joined_at(b, t, was) || joined_at(b, t, now)) &&
		     (!in_own_pad(b, t, was, was) ||
		      in_own_pad(b, t, was, now));
	}
	for (size_t k = w->i + 1; ok && k < w->j; k++) {
		const double *v = t->xy + (2 * k);

		ok = !joined_at(b, t, v) || in_end(b, t, v);
	}
	for (size_t k = 1; ok && k < w->nq; k++) {
		const double *a = w->q + (2 * k) - 2;
		struct pcb_track run = *t;
		double ac[4] = { a[0], a[1], a[2], a[3] };
		struct pcb_piece pc;

		run.xy = ac;
		run.n = 2;
		pc = pcb_seg_piece(b, &run, 1);
		ok = pcb_piece_legal(b, &pc, 1, NULL) &&
		     (fabs(a[2] - a[0]) < PCB_SQUARE ||
		      fabs(a[3] - a[1]) < PCB_SQUARE ||
		      !in_own_pad(b, t, a, a + 2));
	}
	ok = ok && !opens_sliver(b, t, w, xy, m);
	free(xy);
	return ok;
}

// How way w removes a jog, for the note (jogs); and the end it moves
// the jog to, if any.
static const char *jog_how(const struct pcb_jog_way *w)
{
	switch (w->moved) {
	case 1:
	case -1:
		return "moved into the pad or via at its ";
	case 2:
		return "the runs either side met at one corner remove it";
	case 3:
		return "the run before it laid through the end removes it";
	default:
		return w->nq == 2 ? "a straight join removes it" :
				    "a join at 45 degrees removes it";
	}
}

static const char *jog_end(const struct pcb_jog_way *w)
{
	return w->moved == 1  ? "end, it is gone" :
	       w->moved == -1 ? "start, it is gone" :
				"";
}

// A note for each jog of a track (is_jog) that a way round it
// (pcb_jog_ways) fits (jog_fits), told as jog_how has it; the track
// told by its ends, the jog from its end of the lesser x (of x alike,
// the lesser y) to the other.
static void jogs(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	struct pcb_jog_way way[JOG_WAYS];

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		const double *e = t->xy + (2 * t->n) - 2;

		if (t->n < 3 || t->net < 0 || pcb_link_stated(b, t->link) ||
		    pcb_is_neck(b, t->link) || pair_net(b, t->net)) {
			continue;
		}
		for (size_t k = 0; k + 1 < t->n; k++) {
			const double *a = t->xy + (2 * k);
			int up = a[0] > a[2] + SLACK ||
				 (fabs(a[0] - a[2]) <= SLACK && a[1] > a[3]);
			size_t nw = 0;
			size_t w = 0;

			if (!is_jog(b, t, t->xy, k)) {
				continue;
			}
			nw = pcb_jog_ways(t->xy, t->n, k, way, JOG_WAYS);
			while (w < nw && !jog_fits(b, t, &way[w])) {
				w++;
			}
			if (w == nw) {
				continue;
			}
			tell(ck,
			     "%s: note: net %s: a track on %s from %.3f %.3f "
			     "to %.3f %.3f jogs %.3f mm, under its width "
			     "%.2f, from %.3f %.3f to %.3f %.3f: %s%s\n",
			     b->file, b->net[t->net].name,
			     b->layer[t->layer].name, t->xy[0], t->xy[1], e[0],
			     e[1], hypot(a[2] - a[0], a[3] - a[1]), t->w,
			     a[up ? 2 : 0], a[up ? 3 : 1], a[up ? 0 : 2],
			     a[up ? 1 : 3], jog_how(&way[w]), jog_end(&way[w]));
		}
	}
}

// How far point p is from the tracks of net n on the top, less half
// the width of the nearest: to the edge of its copper.
static double off_net(const struct pcb *b, int n, struct pcb_pt p)
{
	double best = FAR;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->net == n && t->layer == 0 && j < t->n;
		     j++) {
			struct pcb_seg s = {
				{ t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] }
			};

			best = fmin(best, pcb_seg_dist(p, s) - (t->w / 2));
		}
	}
	return best;
}

// Notes the nets of each pair statement (pair NET NET [GAP]) that run
// apart: the second's tracks on the top are walked in steps of
// PAIR_STEP, a step beside the first while its copper is no farther
// from the first's than twice the gap; of each track, the way from its
// first step beside to its last is common, and the steps not beside in
// it are apart.  A pair apart for more than a tenth of its common way,
// or beside nowhere, is noted, with where it first parts.
static void paired(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		long n[2] = { -1, -1 };
		double gap = b->clearance;
		double common = 0;
		double apart = 0;
		struct pcb_pt at = { 0, 0 };

		if (strcmp(st->w[0], "pair") != 0 || st->n < 3 || st->n > 4) {
			continue;
		}
		for (size_t k = 0; k < b->nnet; k++) {
			n[0] = !strcmp(b->net[k].name, st->w[1]) ? (long)k :
								   n[0];
			n[1] = !strcmp(b->net[k].name, st->w[2]) ? (long)k :
								   n[1];
		}
		if (n[0] < 0 || n[1] < 0 || b->net[n[0]].waits ||
		    b->net[n[1]].waits) {
			continue;
		}
		if (st->n == 4) {
			gap = strtod(st->w[3], NULL);
		}
		for (size_t t = 0; t < b->ntrack; t++) {
			const struct pcb_track *u = &b->track_[t];
			double off = 0; // Apart since the last step beside.
			struct pcb_pt from = { 0, 0 };
			int met = 0;

			for (size_t j = 1;
			     u->net == n[1] && u->layer == 0 && j < u->n; j++) {
				const double *e = &u->xy[(2 * j) - 2];
				double len = hypot(e[2] - e[0], e[3] - e[1]);
				int steps = 1 + (int)(len / PAIR_STEP);

				for (int k = 0; k < steps; k++) {
					struct pcb_pt p = {
						e[0] + ((e[2] - e[0]) * k /
							steps),
						e[1] + ((e[3] - e[1]) * k /
							steps)
					};

					if (off_net(b, (int)n[0], p) -
						    (u->w / 2) >
					    (2 * gap) + SLACK) {
						from = off > 0 ? from : p;
						off += met ? len / steps : 0;
						continue;
					}
					if (off > 0 && apart <= 0) {
						at = from;
					}
					common += off + (len / steps);
					apart += off;
					off = 0;
					met = 1;
				}
			}
		}
		if (common <= 0) {
			tell(ck,
			     "%s:%d: note: the pair %s and %s run nowhere "
			     "side by side\n",
			     b->file, st->line, st->w[1], st->w[2]);
		} else if (apart > common / PAIR_SHARE) {
			tell(ck,
			     "%s:%d: note: the pair %s and %s run apart for "
			     "%.1f mm of %.1f, first from %.3f %.3f\n",
			     b->file, st->line, st->w[1], st->w[2], apart,
			     common, at.x, at.y);
		}
	}
}

// Whether part p is a test point: of the symbol testpoint, or a part
// of one pad whose designator begins with TP (a symbol tpleft).
static int is_testpoint(const struct pcb_part *p)
{
	return (p->type && !strcmp(p->type, TESTPOINT)) ||
	       (p->fp && p->fp->npad == 1 && p->ref &&
		!strncmp(p->ref, TP_REF, strlen(TP_REF)));
}

// Whether part p is flat, no obstacle to a probe: a test point, or a
// part of contact pads alone (no paste, no hole: a fiducial).
static int is_flat(const struct pcb_part *p)
{
	if (is_testpoint(p)) {
		return 1;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (!p->fp->pad[k].nopaste || p->fp->pad[k].hole) {
			return 0;
		}
	}
	return 1;
}

// Whether net n is a rail: of class power, a supply or a ground.
static int is_rail(const struct pcb *b, int n)
{
	return n >= 0 && b->net[n].klass && !strcmp(b->net[n].klass, POWER);
}

// Whether net n has copper of its own: a plane, a region or an area.
static int has_pour(const struct pcb *b, int n)
{
	if (b->net[n].plane >= 0) {
		return 1;
	}
	for (size_t l = 0; l < b->nregion; l++) {
		if (b->region[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// Whether the point (x, y) of a track of net n on layer l lies on the
// copper of an area of the net there; a holds the areas laid, or NULL.
static int on_area(const struct pcb *b, const struct pcb_area *a, int n, int l,
		   double x, double y)
{
	for (size_t r = 0; a && r < b->nregion; r++) {
		const struct pcb_region *g = &b->region[r];
		long p = 0;

		if (!g->area || g->net != n || g->layer != l) {
			continue;
		}
		p = pg_piece_at(&a[r].cut, x, y);
		if (p >= 0 && a[r].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// The length of track t off the areas of its net, by steps of
// RAIL_STEP.
static double bare_length(const struct pcb *b, const struct pcb_area *a,
			  const struct pcb_track *t)
{
	double len = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *p = &t->xy[(2 * j) - 2];
		double l = hypot(p[2] - p[0], p[3] - p[1]);
		int m = 1 + (int)(l / RAIL_STEP);

		for (int i = 0; i < m; i++) {
			double u = (i + 0.5) / m;

			if (!on_area(b, a, t->net, t->layer,
				     p[0] + (u * (p[2] - p[0])),
				     p[1] + (u * (p[3] - p[1])))) {
				len += l / m;
			}
		}
	}
	return len;
}

// Whether any area is of a rail.
static int rail_areas(const struct pcb *b)
{
	for (size_t r = 0; r < b->nregion; r++) {
		if (b->region[r].area && is_rail(b, b->region[r].net)) {
			return 1;
		}
	}
	return 0;
}

// The track copper of connection l off the areas of its net, its layer
// and its first point to *layer and at; its length.
static double link_length(const struct pcb *b, const struct pcb_area *a,
			  size_t l, int *layer, double at[2])
{
	double len = 0;
	int first = 1;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->link != (int)l || t->n < 2) {
			continue;
		}
		if (first) {
			*layer = t->layer;
			at[0] = t->xy[0];
			at[1] = t->xy[1];
			first = 0;
		}
		len += bare_length(b, a, t);
	}
	return len;
}

// Whether a decap statement names the pads a and c, either way: a join
// allowed its length.
static int decap_named(const struct pcb *b, struct pcb_end a, struct pcb_end c)
{
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end e[2];

		if (strcmp(st->w[0], "decap") != 0 || st->n != 4 ||
		    !pcb_pin(b, st->w[1], &e[0]) ||
		    !pcb_pin(b, st->w[2], &e[1])) {
			continue;
		}
		if ((stmt_pad(b, e[0], a) && stmt_pad(b, e[1], c)) ||
		    (stmt_pad(b, e[0], c) && stmt_pad(b, e[1], a))) {
			return 1;
		}
	}
	return 0;
}

// Faults a connection of a rail longer than rule railtrack in track, on
// a board with inner layers, where a rail is a plane, a region or an
// area: its necks aside (pad to via, pad to plane), a tap to a test
// point, and the join of a decap statement; the nets told go to told.
static void long_rails(struct check *ck, const struct pcb_area *a, char *told)
{
	const struct pcb *b = &ck->b;

	for (size_t l = 0; l < b->nlink; l++) {
		const struct pcb_link *lk = &b->link[l];
		struct pcb_end e[2];
		double at[2] = { 0, 0 };
		int layer = 0;
		double len = 0;
		char msg[LONG_MSG_LEN];
		char hint[LONG_MSG_LEN];
		char *w[2];
		char *g[2];
		const char *ln = NULL;

		if (!is_rail(b, lk->net) || !strcmp(lk->b, "via") ||
		    !strcmp(lk->b, "plane") ||
		    !link_pad(ck, lk->net, lk->a, &e[0]) ||
		    !link_pad(ck, lk->net, lk->b, &e[1]) ||
		    is_testpoint(&b->part[e[0].part]) ||
		    is_testpoint(&b->part[e[1].part]) ||
		    decap_named(b, e[0], e[1])) {
			continue;
		}
		len = link_length(b, a, l, &layer, at);
		if (len <= b->railtrack + SLACK) {
			continue;
		}
		told[lk->net] = 1;
		ln = b->layer[layer].name;
		for (int i = 0; i < 2; i++) {
			w[i] = pin_word(b, e[i].part, e[i].pad);
			g[i] = source_name(b, b->part[e[i].part].name);
		}
		(void)snprintf(msg, sizeof msg,
			       "net %s, a rail, is a track %.1f mm long from "
			       "%s to %s on %s, over rule railtrack %.1f: on a "
			       "board with inner layers a rail is a plane, a "
			       "region or an area",
			       b->net[lk->net].name, len,
			       pad_name(ck, e[0].part, e[0].pad),
			       pad_name(ck, e[1].part, e[1].pad), ln,
			       b->railtrack);
		(void)snprintf(hint, sizeof hint,
			       "; try: layer LAYER plane %s over %s %s, or "
			       "area %s on %s over %s %s",
			       b->net[lk->net].name, g[0], g[1],
			       b->net[lk->net].name, ln, w[0], w[1]);
		fault_hint(ck, msg, at[0], at[1], hint);
		for (int i = 0; i < 2; i++) {
			free(w[i]);
			free(g[i]);
		}
	}
}

// Faults a rail with no plane, region or area, on a board with inner
// layers, of more than RAIL_PADS pads or whose pads lie farther apart
// than rule railtrack (its test points aside): a rail not told already
// for a long track.
static void bare_rails(struct check *ck, const char *told)
{
	const struct pcb *b = &ck->b;

	for (size_t n = 0; n < b->nnet; n++) {
		const struct pcb_net *nt = &b->net[n];
		size_t pads = 0;
		double span = 0;
		struct pcb_spot far[2];
		char msg[LONG_MSG_LEN];

		if (told[n] || !is_rail(b, (int)n) || nt->waits ||
		    has_pour(b, (int)n)) {
			continue;
		}
		for (size_t i = 0; i < nt->nend; i++) {
			const struct pcb_part *p = &b->part[nt->end[i].part];
			struct pcb_spot s;

			if (!p->placed || !p->fp || is_testpoint(p)) {
				continue;
			}
			pcb_spot(b, p, nt->end[i].pad, &s);
			if (!pads++) {
				far[0] = far[1] = s;
			}
			for (size_t j = 0; j < i; j++) {
				const struct pcb_part *o =
					&b->part[nt->end[j].part];
				struct pcb_spot t;

				if (!o->placed || !o->fp || is_testpoint(o)) {
					continue;
				}
				pcb_spot(b, o, nt->end[j].pad, &t);
				if (hypot(s.x - t.x, s.y - t.y) > span) {
					span = hypot(s.x - t.x, s.y - t.y);
					far[0] = s;
					far[1] = t;
				}
			}
		}
		if (pads < 2 ||
		    (pads <= RAIL_PADS && span <= b->railtrack + SLACK)) {
			continue;
		}
		(void)snprintf(
			msg, sizeof msg,
			"net %s, a rail of %zu pads %.1f mm apart, has "
			"no plane, region or area: on a board with inner "
			"layers a rail is one; try: layer LAYER plane %s "
			"over THING..., or area %s on LAYER over "
			"THING...",
			nt->name, pads, span, nt->name, nt->name);
		fault(ck, msg, far[0].x, far[0].y);
	}
}

// The rails of a board with inner layers: planes, regions or areas,
// never long tracks.
static void check_rails(struct check *ck)
{
	const struct pcb_area *a = NULL;
	char *told = NULL;

	if (ck->b.nlayer <= 2) {
		return;
	}
	if (rail_areas(&ck->b)) {
		a = ck->areas;
	}
	told = pcb_alloc(ck->b.nnet + 1);
	long_rails(ck, a, told);
	bare_rails(ck, told);
	free(told);
}

// The gap from point p to segment s, into *d if less, and then the
// middle of p and its foot on s into at.
static void foot(struct pcb_pt p, struct pcb_seg s, double *d, double at[2])
{
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double ll = (dx * dx) + (dy * dy);
	double t = ll > 0 ? (((p.x - s.a.x) * dx) + ((p.y - s.a.y) * dy)) / ll :
			    0;
	double fx = s.a.x + (fmin(1, fmax(0, t)) * dx);
	double fy = s.a.y + (fmin(1, fmax(0, t)) * dy);
	double g = hypot(p.x - fx, p.y - fy);

	if (g < *d) {
		*d = g;
		at[0] = (p.x + fx) / 2;
		at[1] = (p.y + fy) / 2;
	}
}

// Edge i of ring r, from point i to the next, in mm, and its box.
static struct pcb_seg ring_edge(const struct pg_ring *r, size_t i, double c[4])
{
	const struct pg_pt *p = &r->p[i];
	const struct pg_pt *q = &r->p[(i + 1) % r->n];
	struct pcb_seg e = { { (double)p->x * PG_UNIT, (double)p->y * PG_UNIT },
			     { (double)q->x * PG_UNIT,
			       (double)q->y * PG_UNIT } };

	c[0] = fmin(e.a.x, e.b.x);
	c[1] = fmin(e.a.y, e.b.y);
	c[2] = fmax(e.a.x, e.b.x);
	c[3] = fmax(e.a.y, e.b.y);
	return e;
}

// The point where the segments e and f cross, into at.
static void cross_at(struct pcb_seg e, struct pcb_seg f, double at[2])
{
	double ex = e.b.x - e.a.x;
	double ey = e.b.y - e.a.y;
	double fx = f.b.x - f.a.x;
	double fy = f.b.y - f.a.y;
	double den = (ex * fy) - (ey * fx);
	double t = fabs(den) > 0 ?
			   (((f.a.x - e.a.x) * fy) - ((f.a.y - e.a.y) * fx)) /
				   den :
			   0;

	at[0] = e.a.x + (t * ex);
	at[1] = e.a.y + (t * ey);
}

// The box of ring r, in mm.
static void ring_box(const struct pg_ring *r, double c[4])
{
	for (int i = 0; i < 4; i++) {
		c[i] = (double)r->box[i] * PG_UNIT;
	}
}

// The least gap between rings r and o, if less than *d, into *d, and
// the middle of the place into at.
static void ring_gap(const struct pg_ring *r, const struct pg_ring *o,
		     double *d, double at[2])
{
	double rb[4];
	double ob[4];

	ring_box(r, rb);
	ring_box(o, ob);
	for (size_t i = 0; pcb_box_gap(rb, ob) < *d && i < r->n; i++) {
		double ec[4];
		struct pcb_seg e = ring_edge(r, i, ec);

		for (size_t j = 0; pcb_box_gap(ec, ob) < *d && j < o->n; j++) {
			double fc[4];
			struct pcb_seg f = ring_edge(o, j, fc);
			struct pcb_seg two[2] = { e, f };
			double g = *d;

			if (pcb_box_gap(ec, fc) >= *d) {
				continue;
			}
			foot(e.a, f, &g, at);
			foot(e.b, f, &g, at);
			foot(f.a, e, &g, at);
			foot(f.b, e, &g, at);
			if (pcb_seg_seg(two) <= 0) {
				cross_at(e, f, at);
				g = 0;
			}
			*d = g;
		}
	}
}

// Whether a point of a kept outline of zone a lies in a kept piece of
// zone o, the two overlapping, into at.
static int zone_in(const struct pcb_area *a, const struct pcb_area *o,
		   double at[2])
{
	for (size_t i = 0; i < a->cut.n; i++) {
		const struct pg_ring *r = &a->cut.r[i];
		long p = -1;

		if (r->hole || !a->kept[r->piece] || !r->n) {
			continue;
		}
		at[0] = (double)r->p[0].x * PG_UNIT;
		at[1] = (double)r->p[0].y * PG_UNIT;
		p = pg_piece_at(&o->cut, at[0], at[1]);
		if (p >= 0 && o->kept[p]) {
			return 1;
		}
	}
	return 0;
}

// The least gap between the copper of zones a and o, as drawn, if less
// than most, else most; the middle of the place into at.
static double zone_gap(const struct pcb_area *a, const struct pcb_area *o,
		       double most, double at[2])
{
	double d = most;

	if (zone_in(a, o, at) || zone_in(o, a, at)) {
		return 0;
	}
	for (size_t i = 0; i < a->cut.n; i++) {
		for (size_t j = 0; a->kept[a->cut.r[i].piece] && j < o->cut.n;
		     j++) {
			if (o->kept[o->cut.r[j].piece]) {
				ring_gap(&a->cut.r[i], &o->cut.r[j], &d, at);
			}
		}
	}
	return d;
}

// The zones of two nets on one layer, the regions of planes and the
// areas as drawn, keep rule zonegap apart: one fault a pair of
// statements, at the nearest place.  A region's copper as drawn lies in
// its box as cut, no nearer another zone than that, so a region is laid
// and measured as drawn only where it is nearer than the rule as cut.
// A whole layer's plane shares its layer with no other zone (pcb_read
// faults one), so it meets none.
static void check_zonegap(struct check *ck)
{
	const struct pcb *b = &ck->b;
	const struct pcb_area *a = ck->areas;
	const struct pcb_area *drawn = ck->drawn;
	struct pcb_area *z = pcb_alloc((b->nregion + 1) * sizeof *z);
	size_t most_pieces = 0;
	char *all = NULL;

	for (size_t i = 0; i < b->nregion; i++) {
		size_t n = b->region[i].cut.npiece;

		most_pieces = n > most_pieces ? n : most_pieces;
	}
	all = pcb_alloc(most_pieces + 1);
	memset(all, 1, most_pieces + 1);
	// A region as cut: every piece of it copper.
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];
		const struct pcb_area cut = { r->cut, all };

		z[i] = r->area ? a[i] : cut;
	}
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];
		double most = pcb_zonegap(b, r->layer) - ZONE_SLACK;

		for (size_t j = i + 1; z[i].cut.n && j < b->nregion; j++) {
			const struct pcb_region *o = &b->region[j];
			double at[2] = { 0, 0 };
			double d = NAN;

			if (o->layer != r->layer || !z[j].cut.n ||
			    !strcmp(o->name, r->name) ||
			    !(zone_gap(&z[i], &z[j], most, at) < most)) {
				continue;
			}
			d = zone_gap(&drawn[i], &drawn[j], most, at);
			if (d < most) {
				char msg[LONG_MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "%s and %s on %s are %.3f mm "
					       "apart, nearer than rule "
					       "zonegap %.3f: line %d (%s) "
					       "and line %d (%s)",
					       r->name, o->name,
					       b->layer[r->layer].name, d,
					       pcb_zonegap(b, r->layer),
					       r->line, r->by, o->line, o->by);
				fault(ck, msg, at[0], at[1]);
			}
		}
	}
	free(all);
	free(z);
}

// The copper of an area as laid no narrower than rule fillwidth: what
// of its pieces kept a disk of the rule's width inside them does not
// cover (pg_thin, PG_CHORD less, which the pour's own opening may take
// off), each part of it longer round than twice the rule, a nib at a
// corner being shorter, one fault, about as wide as twice its area over
// its length round, at the middle of its longest edge; a part thinner
// than PG_CHORD on the whole is the opening's own rounding (so pg_thin
// may leave out a piece less than the rule times PG_CHORD in area).
static void check_fillwidth(struct check *ck)
{
	const struct pcb *b = &ck->b;
	double w = b->fillwidth;

	for (size_t l = 0; w > 2 * PG_CHORD && l < b->nregion; l++) {
		const struct pcb_region *r = &b->region[l];
		const struct pcb_area *a = &ck->areas[l];
		struct pg_set kept = { NULL, 0, 0 };
		struct pg_set thin = { NULL, 0, 0 };

		if (!r->area || !a->cut.n) {
			continue;
		}
		// The rings of the kept pieces, borrowed.
		kept.r = pcb_alloc(a->cut.n * sizeof *kept.r);
		for (size_t k = 0; k < a->cut.n; k++) {
			if (a->kept[a->cut.r[k].piece]) {
				kept.r[kept.n++] = a->cut.r[k];
			}
		}
		thin = pg_thin(&kept, (w / 2) - PG_CHORD, w * PG_CHORD);
		for (size_t k = 0; k < thin.n; k++) {
			const struct pg_ring *g = &thin.r[k];
			double *xy = NULL;
			double len = 0;
			double twice = 0;
			double at[2] = { 0, 0 };
			double most = -1;
			char msg[LONG_MSG_LEN];

			if (g->hole) {
				continue;
			}
			xy = pg_ring_xy(g);
			for (size_t i = 0; i < g->n; i++) {
				const double *u = &xy[2 * i];

				double e = hypot(u[2] - u[0], u[3] - u[1]);

				len += e;
				twice += (u[0] * u[3]) - (u[2] * u[1]);
				if (e > most) {
					most = e;
					at[0] = (u[0] + u[2]) / 2;
					at[1] = (u[1] + u[3]) / 2;
				}
			}
			free(xy);
			if (len <= 2 * w || fabs(twice) / len < PG_CHORD) {
				continue;
			}
			(void)snprintf(msg, sizeof msg,
				       "%s: its copper is about %.3f mm wide "
				       "for %.3f mm, narrower than rule "
				       "fillwidth %.3f",
				       r->by, fabs(twice) / len, len / 2, w);
			fault(ck, msg, at[0], at[1]);
		}
		free(kept.r);
		pg_free(&thin);
	}
}

// Each pad a zone joins by spokes (an area, a region of a plane or a
// whole plane; pcb_spoked), lying in the zone, joined by no fewer spokes
// than rule spokes (pcb_spokes_joined, of the zones as drawn), else a
// starved thermal, one fault a pad and zone.
static void check_spokes(struct check *ck)
{
	const struct pcb *b = &ck->b;
	const struct pcb_area *drawn = ck->drawn;

	for (size_t l = 0; l < b->nregion; l++) {
		const struct pcb_region *r = &b->region[l];
		const struct pcb_area *a = r->whole ? NULL : &drawn[l];

		if (r->net < 0 || r->open || (a && !a->cut.n)) {
			continue;
		}
		for (size_t q = 0; q < b->npart; q++) {
			const struct pcb_part *p = &b->part[q];

			for (size_t k = 0;
			     p->placed && p->fp && k < p->fp->npad; k++) {
				struct pcb_spot s;
				char msg[LONG_MSG_LEN];
				int all = 0;
				int n = 0;

				if (!pcb_spoked(b, r, q, k)) {
					continue;
				}
				n = pcb_spokes_joined(b, r, a, q, k, &all);
				if (all < 0 || n >= b->spokes) {
					continue;
				}
				pcb_spot(b, p, k, &s);
				(void)snprintf(msg, sizeof msg,
					       "starved thermal: pad %s joins "
					       "%s by %d of its %d spokes, "
					       "fewer than rule spokes %d",
					       pad_name(ck, q, k), r->by, n,
					       all, b->spokes);
				fault(ck, msg, s.x, s.y);
			}
		}
	}
}

// The name of piece it of copper for a fault: pad PART.PAD (REF), a
// track of NET, or a via of NET.
static const char *piece_name(struct check *ck, const struct pcb_piece *it)
{
	static char buf[NAME_LEN];

	if (it->part >= 0 && it->pad >= 0) {
		(void)snprintf(buf, sizeof buf, "pad %s",
			       pad_name(ck, (size_t)it->part, (size_t)it->pad));
	} else {
		(void)snprintf(buf, sizeof buf, "%s of %s",
			       it->via ? "a via" : "a track",
			       it->net >= 0 ? ck->b.net[it->net].name :
					      "no net");
	}
	return buf;
}

// The copper of the area pieces kept of a against unplated hole d, of
// the name hole: none within rule holegap of its wall, on any layer.
static void npth_area(struct check *ck, const struct pcb_region *r,
		      const struct pcb_area *a, const struct pcb_disk *d,
		      const char *hole)
{
	const struct pcb_pt c = { d->x, d->y };
	double far = FAR;
	double at[2] = { d->x, d->y };
	long in = pg_piece_at(&a->cut, d->x, d->y);

	for (size_t k = 0; k < a->cut.n; k++) {
		const struct pg_ring *g = &a->cut.r[k];

		for (size_t i = 0; a->kept[g->piece] && i < g->n; i++) {
			double e[4];

			foot(c, ring_edge(g, i, e), &far, at);
		}
	}
	if ((in >= 0 && a->kept[in]) ||
	    far - d->r < ck->b.holegap - ZONE_SLACK) {
		char msg[LONG_MSG_LEN];

		(void)snprintf(msg, sizeof msg,
			       "%s: its copper is %.3f mm from %s, under rule "
			       "holegap %.3f",
			       r->by, fmax(far - d->r, 0), hole, ck->b.holegap);
		fault(ck, msg, at[0], at[1]);
	}
}

// No copper of any net, on any layer, within rule holegap of the wall
// of an unplated hole: no pad, track or via, and no area as laid.
static void check_npth(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->nnpth;
		     k++) {
			struct pcb_piece h;
			struct pcb_disk d;
			char hole[NAME_LEN];

			pcb_npth_at(p, k, &d);
			pcb_npth_name(p, hole, sizeof hole);
			memset(&h, 0, sizeof h);
			h.net = -1;
			h.layer = -1;
			h.ax = h.bx = d.x;
			h.ay = h.by = d.y;
			h.r = d.r;
			for (size_t i = 0; i < ck->nitems; i++) {
				const struct pcb_piece *it = &ck->items[i];
				double g = pcb_gap(it, &h);
				char msg[LONG_MSG_LEN];

				if (g >= ck->b.holegap - SLACK) {
					continue;
				}
				(void)snprintf(msg, sizeof msg,
					       "%s is %.3f mm from %s, under "
					       "rule holegap %.3f",
					       piece_name(ck, it), g, hole,
					       ck->b.holegap);
				fault(ck, msg, (it->ax + it->bx) / 2,
				      (it->ay + it->by) / 2);
			}
			for (size_t l = 0; ck->areas && l < ck->b.nregion;
			     l++) {
				if (ck->b.region[l].area) {
					npth_area(ck, &ck->b.region[l],
						  &ck->areas[l], &d, hole);
				}
			}
		}
	}
}

// Faults test point q against part o of the side it is probed from:
// its pad under o's courtyard, or nearer it than rule probe.
static void probe_room(struct check *ck, size_t q, size_t o)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[q];
	const struct pcb_part *op = &b->part[o];
	char msg[LONG_MSG_LEN];

	for (size_t k = 0; k < p->fp->npad; k++) {
		struct pcb_spot s;
		// The pad by its shape, a round one a disk, as the rules
		// measure copper (pcbgeom.h); the courtyard by its pieces,
		// a box or a disk.
		struct pcb_piece pad = pcb_pad_piece(b, q, k);
		double gap = HUGE_VAL;
		int under = 0;

		pcb_spot(b, p, k, &s);
		for (size_t i = 0; i < pcb_ncourt(op); i++) {
			struct fp_court a = pcb_court_piece(op, i);
			struct pcb_piece yard = pad;

			yard.rect = !a.round;
			yard.ax = a.v[0];
			yard.ay = a.v[1];
			yard.bx = a.round ? a.v[0] : a.v[2];
			yard.by = a.round ? a.v[1] : a.v[3];
			yard.r = a.round ? a.v[2] : 0;
			gap = fmin(gap, pcb_gap(&pad, &yard));
			under = under ||
				(a.round ?
					 hypot(s.x - a.v[0], s.y - a.v[1]) <
						 a.v[2] :
					 s.x > a.v[0] && s.x < a.v[2] &&
						 s.y > a.v[1] && s.y < a.v[3]);
		}
		if (under) {
			(void)snprintf(msg, sizeof msg,
				       "test point %s lies under the courtyard "
				       "of %s: no probe reaches it",
				       label(ck, p), label(ck, op));
		} else if (gap < b->probe - SLACK) {
			(void)snprintf(msg, sizeof msg,
				       "the courtyard of %s comes %.2f mm from "
				       "the pad of test point %s, under rule "
				       "probe %.2f: a probe needs open room "
				       "round it",
				       label(ck, op), gap, label(ck, p),
				       b->probe);
		} else {
			continue;
		}
		fault(ck, msg, s.x, s.y);
		return;
	}
}

// Test points to probe: each on the side its probe reaches it from
// (the top, the bottom by a probe statement), its pad in open room,
// rule probe from the courtyard of every other part of that side that
// is not flat (is_flat), and under none (a plug-in module).
static void check_probes(struct check *ck)
{
	const struct pcb *b = &ck->b;
	static const char *const side[] = { "top", "bottom" };

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		int from = p->probebottom;

		if (!p->placed || !p->fp || !is_testpoint(p)) {
			continue;
		}
		if (p->bottom != from) {
			char msg[LONG_MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "test point %s is on the %s: a probe "
				       "reaches it from the %s",
				       label(ck, p), side[p->bottom],
				       side[from]);
			fault(ck, msg, p->x, p->y);
			continue;
		}
		for (size_t o = 0; o < b->npart; o++) {
			const struct pcb_part *op = &b->part[o];

			if (o != q && op->placed && op->fp &&
			    op->bottom == from && !is_flat(op)) {
				probe_room(ck, q, o);
			}
		}
	}
}

// The area of the board: its outline less its cutouts, their corners
// round.
static double board_area(const struct pcb *b)
{
	const double *o = b->board;
	double a = (o[2] - o[0]) * (o[3] - o[1]);

	for (size_t i = 0; i < b->ncut; i++) {
		const double *c = b->cut[i];

		a -= ((c[2] - c[0]) * (c[3] - c[1])) -
		     ((4 - M_PI) * b->cutr[i] * b->cutr[i]);
	}
	return a;
}

// The area of the courtyard of part p inside the box x0 y0 x1 y1 (its
// box cut to the outline): of one box piece, the box; else by points of
// AREA_STEP.
static double court_area(const struct pcb_part *p, double x0, double y0,
			 double x1, double y1)
{
	double a = 0;

	if (pcb_ncourt(p) == 1 && !pcb_court_piece(p, 0).round) {
		return (x1 - x0) * (y1 - y0);
	}
	size_t nx = (size_t)ceil((x1 - x0) / AREA_STEP);
	size_t ny = (size_t)ceil((y1 - y0) / AREA_STEP);

	for (size_t j = 0; j < ny; j++) {
		for (size_t i = 0; i < nx; i++) {
			double x = x0 + (((double)i + 0.5) * AREA_STEP);
			double y = y0 + (((double)j + 0.5) * AREA_STEP);

			if (x < x1 && y < y1 && pcb_court_dist(p, x, y) <= 0) {
				a += AREA_STEP * AREA_STEP;
			}
		}
	}
	return a;
}

// The cells of FILL_CELL of the board's outline, w by h, each set where
// it is taken: its middle off the outline, in a cutout, or in the
// courtyard of a placed part of either side; and the summed area of
// those courtyards, each cut to the outline, to *court.
static char *fill_cells(const struct pcb *b, size_t w, size_t h, double *court)
{
	const double *o = b->board;
	char *t = pcb_alloc((w * h) + 1);

	*court = 0;
	for (size_t i = 0; i < b->ncut; i++) {
		for (size_t y = 0; y < h; y++) {
			for (size_t x = 0; x < w; x++) {
				double cx =
					o[0] + (((double)x + 0.5) * FILL_CELL);
				double cy =
					o[1] + (((double)y + 0.5) * FILL_CELL);
				const double *c = b->cut[i];

				if (cx > c[0] && cx < c[2] && cy > c[1] &&
				    cy < c[3]) {
					t[(y * w) + x] = 1;
				}
			}
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		double c[4];
		double x0 = 0;
		double y0 = 0;
		double x1 = 0;
		double y1 = 0;

		if (!b->part[q].placed || !b->part[q].fp) {
			continue;
		}
		pcb_court(&b->part[q], c);
		x0 = fmax(c[0], o[0]);
		y0 = fmax(c[1], o[1]);
		x1 = fmin(c[2], o[2]);
		y1 = fmin(c[3], o[3]);
		if (x1 <= x0 || y1 <= y0) {
			continue;
		}
		*court += court_area(&b->part[q], x0, y0, x1, y1);
		for (size_t y = (size_t)((y0 - o[1]) / FILL_CELL);
		     y < h && o[1] + ((double)y * FILL_CELL) < y1; y++) {
			for (size_t x = (size_t)((x0 - o[0]) / FILL_CELL);
			     x < w && o[0] + ((double)x * FILL_CELL) < x1;
			     x++) {
				double cx =
					o[0] + (((double)x + 0.5) * FILL_CELL);
				double cy =
					o[1] + (((double)y + 0.5) * FILL_CELL);

				// A cell of a box courtyard's box is in it, as
				// it always was; else by its middle.
				if (pcb_ncourt(&b->part[q]) == 1 &&
				    !pcb_court_piece(&b->part[q], 0).round) {
					t[(y * w) + x] = 1;
				} else if (pcb_court_dist(&b->part[q], cx,
							  cy) <= 0) {
					t[(y * w) + x] = 1;
				}
			}
		}
	}
	return t;
}

// The largest rectangle of cells free in t, w by h, by the heights of
// the free columns over each row: its cells x0 y0 x1 y1 (x1, y1 past
// it) into r.
static void largest_free(const char *t, size_t w, size_t h, size_t r[4])
{
	size_t *ht = pcb_alloc((w + 1) * sizeof *ht);
	size_t *st = pcb_alloc((w + 2) * sizeof *st);
	size_t best = 0;

	memset(r, 0, 4 * sizeof *r);
	for (size_t y = 0; y < h; y++) {
		size_t n = 0;

		for (size_t x = 0; x < w; x++) {
			ht[x] = t[(y * w) + x] ? 0 : ht[x] + 1;
		}
		ht[w] = 0;
		for (size_t x = 0; x <= w; x++) {
			while (n && ht[st[n - 1]] >= ht[x]) {
				size_t top = ht[st[--n]];
				size_t left = n ? st[n - 1] + 1 : 0;

				if (top * (x - left) > best) {
					best = top * (x - left);
					r[0] = left;
					r[1] = y + 1 - top;
					r[2] = x;
					r[3] = y + 1;
				}
			}
			st[n++] = x;
		}
	}
	free(ht);
	free(st);
}

// Notes how full the board is: the summed courtyards of its parts, both
// sides, over its area, and its largest empty rectangle, clear of the
// courtyards of both sides and of the cutouts, on a grid of FILL_CELL.
static void fill_note(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	const double *o = b->board;
	double area = board_area(b);
	double court = 0;
	size_t w = 0;
	size_t h = 0;
	size_t r[4];
	char *t = NULL;

	if (o[2] <= o[0] || o[3] <= o[1] || area <= 0) {
		return;
	}
	w = (size_t)((o[2] - o[0]) / FILL_CELL);
	h = (size_t)((o[3] - o[1]) / FILL_CELL);
	t = fill_cells(b, w, h, &court);
	largest_free(t, w, h, r);
	free(t);
	tell(ck,
	     "%s: note: the courtyards of the parts, both sides, cover %.0f%% "
	     "of the board (%.0f of %.0f mm2); its largest empty rectangle "
	     "is %.2f x %.2f mm, from %.3f %.3f to %.3f %.3f\n",
	     b->file, 100 * court / area, court, area,
	     (double)(r[2] - r[0]) * FILL_CELL,
	     (double)(r[3] - r[1]) * FILL_CELL,
	     o[0] + ((double)r[0] * FILL_CELL),
	     o[1] + ((double)r[1] * FILL_CELL),
	     o[0] + ((double)r[2] * FILL_CELL),
	     o[1] + ((double)r[3] * FILL_CELL));
}

// Prints the length of the tracks of each net and its vias.
static void print_lengths(const struct pcb *b)
{
	for (size_t k = 0; k < b->nnet; k++) {
		double len = 0;
		int nv = 0;

		for (size_t t = 0; t < b->ntrack; t++) {
			const double *xy = b->track_[t].xy;

			for (size_t j = 1;
			     b->track_[t].net == (int)k && j < b->track_[t].n;
			     j++) {
				len += hypot(xy[2 * j] - xy[(2 * j) - 2],
					     xy[(2 * j) + 1] - xy[(2 * j) - 1]);
			}
		}
		for (size_t v = 0; v < b->nvia; v++) {
			nv += b->via[v].net == (int)k;
		}
		printf("length %s %.3f vias %d\n", b->net[k].name, len, nv);
	}
}

// Frees the labels and the faults told of ck.
static void free_check(struct check *ck)
{
	for (size_t k = 0; ck->labels && k < ck->b.npart; k++) {
		free(ck->labels[k]);
	}
	free((void *)ck->labels);
	for (size_t k = 0; k < ck->ntold; k++) {
		free(ck->told[k]);
	}
	free((void *)ck->told);
}

int main(int argc, char **argv)
{
	static const char usage[] = "usage: pcbcheck [-l] [-r] [-L LIB]... "
				    "board.pcb < board.layout";
	struct check ctx;
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 0 };
	int i = 1;
	int lengths = 0;
	int room = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-l")) {
			lengths = 1;
		} else if (!strcmp(argv[i], "-r")) {
			room = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	memset(&ctx, 0, sizeof ctx);
	pcb_read(&ctx.b, argv[i], &lib, stdin, NULL);
	pcb_tell_copies(&ctx.b);
	pcb_regions(&ctx.b, 1);
	ctx.drawn = pcb_areas(&ctx.b, 1);
	ctx.areas = pcb_alloc((ctx.b.nregion + 1) * sizeof *ctx.areas);
	memset(ctx.areas, 0, (ctx.b.nregion + 1) * sizeof *ctx.areas);
	for (size_t l = 0; l < ctx.b.nregion; l++) {
		if (ctx.b.region[l].area) {
			ctx.areas[l] = ctx.drawn[l];
		}
	}
	gather(&ctx);
	check_copper(&ctx);
	check_viagap(&ctx);
	check_drillgap(&ctx);
	check_fab_holes(&ctx);
	check_npth(&ctx);
	check_keepouts(&ctx);
	check_maskweb(&ctx);
	check_thermal(&ctx);
	check_ends(&ctx);
	check_shapes(&ctx);
	check_widths(&ctx);
	check_closed(&ctx);
	check_ruleareas(&ctx);
	check_on(&ctx);
	check_paths(&ctx);
	check_tracks(&ctx);
	check_zoned(&ctx);
	check_silk(&ctx);
	check_parts(&ctx);
	check_outline(&ctx);
	check_lock(&ctx);
	check_nets(&ctx);
	check_rails(&ctx);
	check_zonegap(&ctx);
	check_fillwidth(&ctx);
	check_spokes(&ctx);
	decaps(&ctx);
	check_probes(&ctx);
	notes(&ctx);
	doubled(&ctx);
	overlaps(&ctx);
	sharp(&ctx);
	square(&ctx);
	jogs(&ctx);
	paired(&ctx);
	fill_note(&ctx);
	if (room) {
		rooms(&ctx);
	}
	if (lengths) {
		print_lengths(&ctx.b);
		loops(&ctx);
	}
	free(ctx.areas);
	pcb_free_areas(&ctx.b, ctx.drawn);
	free_check(&ctx);
	ctx.faults |= ctx.b.failed;
	pcb_free(&ctx.b);
	pcb_free_lib(&lib);
	return ctx.faults;
}
