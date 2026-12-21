// SPDX-License-Identifier: GPL-3.0-only
// schsrc.h -- The schematic source, its symbols and its nets
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The reader of schdraw, schnet and schgroups: see sch(5) and
// schsym(5).  It reads the source and the symbols it names, and joins
// the pins into nets where the source puts them.

#ifndef SCHSRC_H
#define SCHSRC_H

#include <stddef.h>

struct mpn; // util.h

enum { SCH_R, SCH_U, SCH_L, SCH_D }; // The four ways a pin can point.

#define SCH_GRID 7.2 // Points to a unit of the grid.
// The texts of a part as schdraw draws them, in points: its own this
// far off the body, the last line's descent in it; the number of a pin,
// its size, its middle in from the end of the lead, or less to keep clear
// of the body, its baseline above a lead across, or its left end right
// of one up or down.  The box of a name record (vec(5)) is the body's,
// grown by SCH_NAME_PAD.
#define SCH_GAP 2.5
#define SCH_DESCENT 1.8
#define SCH_NUM_TEXT 3.25
#define SCH_NUM_ALONG 3.24
#define SCH_NUM_CLEAR 1.0
#define SCH_NUM_OFF 1.2
#define SCH_NUM_RIGHT 1.5
#define SCH_NAME_PAD 2.0
#define SCH_NOTE_BOX 10.0 // The side of a note's box, in points (vec(5)).

// A pin of a symbol: its name, its electrical type (in, out, ... as
// schsym(5) has them; NULL for passive), its number (the symbol's, a
// pin table's, else its name), its end in grid units from the origin,
// the way a wire leaves it, and its unit (-1: common to every unit).
struct sch_pin {
	char *name, *type, *num;
	double x, y;
	int way;
	long unit;
};

// A record of the drawing of a symbol, in points from its origin: a
// line (open, or closed as a loop) of width w, a polygon filled dark or
// blank (the paper's color), a circle or a disk (center and radius); of
// one unit, or of every unit (-1).
enum { SCH_LINE, SCH_LOOP, SCH_FILL, SCH_BLANK, SCH_CIRCLE, SCH_DISK };
struct sch_draw {
	int kind;
	long unit;
	double w, *xy;
	size_t n;
};

// A unit of a symbol: its name (NULL for a symbol of one), the box of
// its body in grid units and the side of its text (-1 for none said).
struct sch_unit {
	char *name;
	double box[4];
	int side;
};

// A pin of a pin table: its name, package number and electrical type
// (NULL for none).
struct sch_tpin {
	char *name, *num, *type;
};

// What of a part is untested (schsym(5) status): its symbol, its pin
// table; or'ed.
enum { SCH_UNTESTED_SYM = 1, SCH_UNTESTED_TABLE = 2 };

// A symbol, or a symbol with a pin table: its name, its pins, drawing
// and units (one at least), the letters of its designators, its flag
// kind (ground, chassis, supply, port or global; NULL for a part), the
// pins that may trade places and the package pins on no pin
// (blank-separated, or NULL); what of it is untested; with a pin
// table, the table's name, the symbol it draws as and the table's own
// pins.
struct sch_sym {
	char *name, *prefix, *flag, *swap, *nc;
	const char *table;
	int untested;
	const struct sch_sym *shape;
	struct sch_tpin *tpin;
	size_t ntpin;
	struct sch_pin *pin;
	size_t npin;
	struct sch_draw *draw;
	size_t ndraw;
	struct sch_unit *unit;
	size_t nunit;
	int numbers; // Whether its pins' numbers are drawn.
	int names; // Whether its pins' names are drawn in its body.
	int offboard; // Whether it is of the bill of materials alone.
};

// A part: its designator, its full name, its value, its footprint
// (NULL for none), fields (name and value pairs), its mpns, the names of the fields it shows, whether it is not
// fitted or off the bill of materials, the vias its hot pads need (-1
// for none said), its line, the net of each pin (SIZE_MAX for none),
// and the line of each pin's nc mark (0 for none).
struct sch_part {
	char *ref, *name, *value, *footprint;
	const struct sch_sym *sym;
	char **field;
	size_t nfield;
	struct mpn *mpn;
	size_t nmpn;
	char **show;
	size_t nshow;
	int dnp, nobom, hotvias, line;
	size_t *net;
	int *nc;
};

// A unit of a part placed on a page: its origin in grid units, turned
// rot degrees counterclockwise after mirroring (x to -x) if mirror; the
// side of its text, or its text's place (has_ref) and its value's
// (has_val), each with its alignment, 0 left, 1 middle, 2 right.
struct sch_place {
	size_t part, unit, page;
	int line, rot, mirror, side, has_ref, has_val, ref_just, val_just;
	double x, y, ref[2], val[2];
};

// A wire: its points in grid units, its statement and its net.
struct sch_wire {
	size_t page, n, net;
	int line;
	double *xy;
	char *text;
};

// What stands at a point: a label, a flag, an nc mark, a text, a note
// or a layout note.  name is the net of a label or a flag, the group of
// a note (NULL for none); text is the text, or the statement.
enum { SCH_LABEL, SCH_FLAG, SCH_NC, SCH_TEXT, SCH_NOTE, SCH_LAYOUT };
struct sch_mark {
	int kind, line, rot;
	size_t page, net;
	char *name, *text;
	const struct sch_sym *sym;
	double x, y;
};

// A field of the title block, by the line that sets it.
struct sch_field {
	char *key, *text;
	int line;
};

// A page: its title, sheet template and fields.
struct sch_page {
	char *title, *sheet;
	int line;
	struct sch_field *field;
	size_t nfield;
};

// A pin of a part, and a net: its name, class, voltage (as the volt
// statement writes it; NULL for none), whether a flag names it, and its
// pins.
struct sch_end {
	size_t part, pin;
};
struct sch_net {
	char *name, *klass, *volt;
	int global;
	struct sch_end *end;
	size_t nend;
};

// A class's track width, by its class statement's line.
struct sch_width {
	char *klass;
	double width;
	int line;
};

// A rule of the schematic, as its rule statement writes it.
struct sch_rule {
	char *name, *value;
	int line;
};

struct sch_table;

// A fault, at x y of a page in grid units, or of none (SIZE_MAX).
struct sch_fault {
	size_t page;
	double x, y;
	char *text;
};

struct sch {
	const char *file;
	char **root; // The libraries, each of symbols/, tables/ and sheets/.
	size_t nroot;
	struct sch_page *page;
	size_t npage;
	struct sch_part *part;
	size_t npart;
	struct sch_place *place;
	size_t nplace;
	struct sch_wire *wire;
	size_t nwire;
	struct sch_mark *mark;
	size_t nmark;
	struct sch_net *net;
	size_t nnet;
	char **show, **require;
	size_t nshow, nrequire;
	struct sch_width *width; // The classes' widths, in source order.
	size_t nwidth;
	struct sch_rule *rule; // The rules said, in source order.
	size_t nrule;
	struct sch_fault *fault;
	size_t nfault;
	struct sch_sym **sym;
	size_t nsym;
	struct sch_table **table; // The pin tables read.
	size_t ntable;
};

// Reads the options of argv: -L LIB, a library, into s, and those of
// the letters of flags (a letter then : takes a word) into opt[k] for
// flags[k] (its word, or ""); the default library is by argv[0].
// Returns the index of the source's name, or dies with usage.
int sch_options(struct sch *s, int argc, char **argv, const char *flags,
		const char **opt, const char *usage);

// Reads the source file and the symbols it names, and joins its nets.
// Faults are told on stderr and kept; returns their number.
int sch_read(struct sch *s, const char *file);

// Tells a fault on stderr, as FILE:LINE: TEXT, and keeps it, at x y of
// page (SIZE_MAX for none).
void sch_fault(struct sch *s, int line, size_t page, double x, double y,
	       const char *fmt, ...) __attribute__((format(printf, 6, 7)));

// Turns x y, of the symbol of pl, as pl stands, about its origin.
void sch_turn(const struct sch_place *pl, double x, double y, double *ox,
	      double *oy);

// The way a pin pointing way points as pl stands.
int sch_turn_way(const struct sch_place *pl, int way);

// Whether pin p of the symbol of pl is on its unit.
int sch_on_unit(const struct sch *s, const struct sch_place *pl, size_t p);

// The end of pin p of pl, in grid units.
void sch_pin_at(const struct sch *s, const struct sch_place *pl, size_t p,
		double *x, double *y);

// The path of the file NAME in DIR of the first library that has it, a
// new string; or NULL.
char *sch_lib_file(const struct sch *s, const char *dir, const char *name);

// The name of a part as drawn: its designator and its unit's name.
void sch_unit_ref(const struct sch *s, const struct sch_place *pl, char *buf,
		  size_t n);

// The groups of the parts on the board, in the order of layout: the
// deepest first, those of one depth in the order of the source.  A
// group is a prefix of a part's name past its first word and short of
// the part's own.  A new array of *count new strings.
char **sch_groups(const struct sch *s, size_t *count);

// The board's revision, the Rev of every page; NULL if no page has one,
// or, with a fault, if a page has none or another.
const char *sch_rev(struct sch *s);

// What of the symbol y is untested, as symbol:NAME,table:NAME
// (either alone), into buf of n bytes; empty if nothing.
void sch_untested(const struct sch_sym *y, char *buf, size_t n);

void sch_free(struct sch *s);

#endif
