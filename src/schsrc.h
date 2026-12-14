// SPDX-License-Identifier: GPL-3.0-only
// schsrc.h -- The schematic source and its symbols, read for schdraw
// Copyright (c) 2026 Jakob Kastelic

// The reader of schdraw and schnet: see sch(5) and schsym(5).

#ifndef SCHSRC_H
#define SCHSRC_H

#include <stddef.h>
#include <stdlib.h>

enum { SCH_R, SCH_U, SCH_L, SCH_D }; // The four ways a pin can point.
enum { SCH_CORNER_LEFT = 1, SCH_CORNER_RIGHT }; // Top corners of a sheet.

#define SCH_GRID 7.2 // Points to a unit of the grid at scale 1.
// The text is in the stroke font (stroke.h), its size the capital
// height.
#define SCH_TEXT 4.5 // The size of the text of the parts.
#define SCH_LEAD 7.6 // From one line of a label to the next.
#define SCH_DESCENT 1.8 // Under the baseline of the last line of a label.
// The text of a flag or a port, which so fits a unit of the grid.
#define SCH_FLAG_TEXT 4.0
#define SCH_FLAG_DESCENT 1.6
// The text of a name in from the ends of the piece of wire it lies on.
#define SCH_NAME_PAD (SCH_GRID / 2)
#define SCH_NAME_GAP 1.0 // and off it, in points.
#define SCH_LW 0.5 // The weight of every line but the bold ones.

// A pin of a shape: its name, where its end lies in grid units from the
// origin of the shape, the way a wire leaves it, its electrical type
// (in, out, ... as schsym(5) has them; NULL for passive), and the
// package number the shape gives it (NULL for none).
struct sch_pin {
	char *name;
	int x, y, dir;
	const char *type;
	char *num;
};

// A record of the drawing of a shape, in points from its origin: a line
// (open, or closed as a loop) of width w, a polygon filled dark or blank
// (the paper's color), a circle or a disk (center and radius); drawn
// always (when 0), only flipped (1) or only not (2).
enum { SCH_LINE, SCH_LOOP, SCH_FILL, SCH_BLANK, SCH_CIRCLE, SCH_DISK };
struct sch_draw {
	int kind, when;
	double w, *xy;
	size_t n;
};

// A shape: a symbol drawn by the records of its file, with its pins, the box its body takes (grid units), the letters of its
// designators and its class.  A flag (ground, supply, port, chassis) is a
// shape that names a net instead of being a part; swap lists the pins
// that may trade places (as a string of names, blank-separated); flip
// gives the two pins that trade places when the part is flipped, or -1.
struct sch_shape {
	char *name, *prefix, *flag, *swap;
	struct sch_pin *pin;
	size_t npin;
	struct sch_draw *draw;
	size_t ndraw;
	double box[4];
	int side; // The side for the text when the shape stands as drawn.
	int flip[2];
	int numbers; // Whether its pins' numbers are drawn without a table.
	int names; // Whether its pins' names are drawn in its box.
	int offboard; // Whether it is of the bill of materials alone.
	// Whether it is only a drawing, hung by its one pin: no part, so
	// no designator, no label, and not in the netlist.
	int drawing;
	// Of a shape drawn in units, as KiCad's units of a symbol: each
	// unit, a shape of its own of the records common to all units and
	// its own; none for a shape of one.  Of a unit: the shape it is of,
	// its name, and of each of its pins whether it is common to every
	// unit (one pin of the package, drawn on each); NULL for others.
	struct sch_shape **unit;
	size_t nunit;
	struct sch_shape *whole;
	char *unitname;
	unsigned char *common;
};

// A device: a shape with a table of pin numbers, or a generic shape whose
// pin names are the numbers.
struct sch_device {
	char *name, *prefix;
	struct sch_shape *shape;
	char **pnum; // The pin number of each pin of the shape.
	char *nc; // Pins of the package on no pin of the shape.
	// Of a device of a shape in units, the device of each unit, its
	// pins numbered alike; of a unit's device, the device it is of.
	struct sch_device **unit, *whole;
};

// A placed symbol: a part, or a flag.  Its place is computed from the
// statements of the source; its transform turns the shape by rot
// quarter turns counterclockwise after mirroring it in x, and a flipped
// part has the pins of its shape's flip pair traded.  The name is the
// path of its page and groups and its own name, as outputs.ch1.amp;
// placed tells whether it found a place.  A part without its value
// (novalue) is drawn with its designator alone: the most common ferrite
// of the page, whose value goes without saying.  Its fields (field NAME
// VALUE) are field[2i], the name, and field[2i+1], the value, in the
// order of the statement, nfield of them; shown[i] tells whether field i
// is drawn after the value.
struct sch_part {
	char *name, *ref, *value;
	char **field;
	size_t nfield;
	unsigned char *shown;
	struct sch_device *dev;
	int x, y, rot, mirror, flip, side, line, novalue, placed;
	int dnp; // Not to be fitted (dnp): DNP drawn after its value.
	int nobom; // Left off the bill of materials (bom no).
	// Whether it stands in the row at the bottom of the sheet: 0, or
	// the number from 1 of the part placed bottom it came with there.
	int bottom;
	// Whether its block stands in a corner of the room of the sheet:
	// 0, else SCH_CORNER_LEFT or SCH_CORNER_RIGHT, at the top.
	int corner;
	// Whether the source says the side of its text, and whether the
	// part was slid along its lead so that its text fits on that side,
	// where the wires then keep off it.
	int said_side, text_slid;
	// Whether it stands across two lines (across PIN and PIN): its
	// pins on their wires, which run on through them.
	int across;
	// A part of the unit its unit was placed of, which the drawing
	// keeps it with; -1 for none.
	long tie;
	// The part an align statement lines it up with, kept with it so;
	// -1 for none.  And on each axis (0 an upright line, x; 1 a level
	// one, y), the part it is lined up with so; -1 for none.
	long aligned, align_to[2];
	char *text; // The text of a flag: the name of its net.
	long hung; // Of a flag, the part whose pin it stands on; -1 if none.
	// Whether the text of a label reads upward along its lead, as in a
	// row of labels on pins side by side that point up or down.
	int turn;
	// Of each pin, whether an nc statement leaves it unconnected on
	// purpose; NULL for none.
	unsigned char *nc;
	// Of a part of a shape in units, one unit of it (its device the
	// unit's): the part of its first unit, itself for the first; -1
	// for a part of one.  All its units are one part of the package,
	// of one designator.
	long first_unit;
};

// A pin of a net: a part and the index of its pin, and the flag it has,
// if any.  The pins of one group of a net are wired together; the
// groups of a net join through their flags of one name.
struct sch_end {
	size_t part, pin;
	struct sch_shape *flag;
	int group;
};

// A net: its name and its pins.  A global net, one named by a flag or by
// a port of the sheet, is the same net wherever its name is used.  Its
// class, NULL for none, is of a class statement, or power for the net of
// a supply or ground flag; class_line is the line of the class
// statement, 0 for none, and clash tells that a second class was given
// it, a fault.
struct sch_net {
	char *name, *klass;
	struct sch_end *end;
	size_t nend;
	int global, line, class_line, clash;
};

// A name statement: the name it gives a net, written on the wire that
// leaves its pin, part and the index of its pin, and its line.
struct sch_netname {
	char *text;
	size_t part, pin;
	int line;
	int note; // Whether a text statement writes it, naming nothing.
};

// A text statement of a group: the text printed by the group's parts,
// as its title, with its source line.
struct sch_text {
	char *group, *text;
	int line;
};

// A wire said in the source between two pins, with the side its path
// keeps to (SCH_R ... SCH_D), or -1; or the lead of a part hung near
// its pin, from that pin to the part's, which crosses the wires of the
// other pins at no cost (near).
struct sch_hint {
	size_t part[2], pin[2];
	int side;
	int near;
	int straight; // Said straight: one turn at the most.
	int line; // Of the wire statement; 0 for a hint of the program.
};

// Two pins a statement joins (a wire, a flag, a part placed from,
// beside or between pins), by part and pin, and its line.
struct sch_join {
	size_t part[2], pin[2];
	int line;
};

// A page of the file: its number (its place in the file) and name, the line of its page
// statement, and its sheet ports (the ports outside any group) by name,
// each with the line it is first said on; the names its name statements
// give, each with its line; and the names its flags give (supply,
// global, GND, CHASSIS).
struct sch_page {
	int num, line;
	char *name, **port;
	int *port_line;
	size_t nport;
	char **named;
	int *named_line;
	size_t nnamed;
	char **flagname;
	size_t nflagname;
	char *rev; // Its field Rev, and the line of it; NULL, 0 for none.
	int rev_line;
};

// A note of the source: the group it is said in, by its path (NULL
// outside any group), its text, its line, and whether it is a layout
// note (layout TEXT), a brief for the board, not a note for the reader.
struct sch_note {
	char *group, *text;
	int line, layout;
};

// A part outside a group that the group's notes speak of: the group by
// its path and the part by its full name.
struct sch_about {
	char *group, *part;
};

// A centre statement of a group, by the group's path: the axis its
// block stands on in the free room beside it (0 across, 1 up), and its
// line; whether it stands low in that room (at its bottom), not
// midway; and the path of the group whose middle it stands over, NULL
// for none.
struct sch_centre {
	char *group, *over;
	int axis, line, low;
};

// A bus statement of a group, by the group's path: the net it names,
// the side of the group's pins of that net the bus runs on (SCH_U or
// SCH_D, for above and below), and its line.
struct sch_bus {
	char *group, *net;
	int way, line;
	int end; // The end its supply flag stands at, SCH_L or SCH_R; -1.
};

// A badge statement of a group, by the group's path: the side of the
// box its note badges stand by (SCH_R ... SCH_D, for right, above, left
// and below), its line, and the parts whose box that is, by their full
// names; none for the box of the whole group.
struct sch_badge {
	char *group;
	int way, line;
	char **part;
	size_t npart;
};

// A page of the source, read: its number and name, and the pages of the
// whole file.
struct sch {
	const char *file;
	int page;
	char *name;
	struct sch_page *pages;
	size_t npages;
	char *field[8][2]; // Name and text of the fields of the title block.
	int field_line[8]; // The lines of their statements.
	size_t nfield;
	const char *rev; // The board's revision, its pages' Rev, or NULL.
	char *sheet;
	double scale;
	struct sch_part *part;
	size_t npart;
	struct sch_net *net;
	size_t nnet;
	struct sch_hint *hint;
	size_t nhint;
	struct sch_join *join;
	size_t njoin;
	struct sch_netname *netname;
	size_t nnetname;
	struct sch_note *note;
	size_t nnote;
	struct sch_about *about;
	size_t nabout;
	struct sch_badge *badge;
	size_t nbadge;
	struct sch_centre *centre;
	size_t ncentre;
	struct sch_bus *bus;
	size_t nbus;
	struct sch_text *text;
	size_t ntext;
	char **lib;
	size_t nlib;
	char **require; // The fields every part must have (require NAME...).
	size_t nrequire;
	// The room the drawing keeps, in points at scale 1, from the clear
	// records of the sheet template: between a wire and a body of
	// another net, or a body and a body (body); between text and
	// anything else (text); from a body to its own label (label); and
	// round a flag, for the labels (flag).  Wires of two nets keep a
	// pitch of the grid apart, as the grid gives them.  The placer, the
	// router and the label placer keep it, and schdraw measures it.
	double clear_body, clear_text, clear_label, clear_flag;
};

void *sch_alloc(size_t n);
char *sch_strdup(const char *s);
void sch_warn(const char *fmt, ...);
// A fault told: its text, and where on its page, in points of the page
// (NAN for nowhere).
struct sch_said {
	char *text;
	double x, y;
};
// Tells a fault on stderr, as sch_warn does, and keeps it with its
// place.
void sch_fault(double x, double y, const char *fmt, ...);
// The faults told and kept so far, in order, into *said; their number.
size_t sch_faults(const struct sch_said **said);
// Forgets the faults kept but the first n.
void sch_faults_keep(size_t n);
// The symbols of a run: the directories of each library, the shapes
// and devices read so far, which every page read shares, and whether to
// tell each placement on stderr, with its line and rule.
struct sch_lib {
	char **dir;
	size_t ndir;
	struct sch_shape **shape;
	size_t nshape;
	struct sch_device **dev;
	size_t ndev;
	int verbose;
	// Of the page drawn before: the parts whose text stood nearer
	// another part's body than their own, by name, and the box of that
	// text from the part's place, in units; the placing keeps the other
	// parts off it.
	char **read_part;
	double (*read_box)[4];
	size_t nread;
};
// Prints a message as sch_warn does and exits.  As a macro, the exit is
// visible in every caller and to the analyzer.
#define sch_die(...) (sch_warn(__VA_ARGS__), exit(EXIT_FAILURE))
// Reads page k (0 the first) of the source and the symbols it uses from
// the directories of lib, and places the parts and the flags; the pages
// of the file come with it.  Each fault of the page is told on stderr,
// by its line, and the reading goes on without what it touches (a part
// that cannot be placed is not placed); the faults of the file as a
// whole (a page name twice, a sheet port on one page alone) are told
// with page 0.  Returns the number of faults.
int sch_read(struct sch *s, const char *file, size_t k, struct sch_lib *lib);
// Where a pin stands, in grid units, and the way it points.
struct sch_at {
	int x, y, dir;
};
// Where the pin p of part q stands.
struct sch_at sch_pin_at(const struct sch_part *q, size_t p);
// The box of part q in grid units, turned as it is.
void sch_box(const struct sch_part *q, double b[4]);
// The pin number of pin p of the device.
const char *sch_pnum(const struct sch_device *d, size_t p);
// The width in points of a text in the stroke font of the size.
double sch_text_width(const char *s, double size);
// The size in points of the label of a part: its designator over the
// lines of sch_value_lines.  The designator is taken as its prefix and
// three digits until it is known.
struct sch_dims {
	double w, h;
};
struct sch_dims sch_label_size(const struct sch_part *q);
// The designator of part q as drawn, a new string: its designator, its
// prefix and three digits until it is known, and the name of its unit.
char *sch_designator(const struct sch_part *q);
#define SCH_LINES 8 // The most lines of a label, its designator's with them.
// The lines of the label of part q under its designator, new strings,
// into line: its value, DNP after it if it is not fitted, then each of
// its shown fields on a line of its own, as KiCad draws them, in the
// order of its statement, SCH_LINES - 2 of them at most.  Returns
// their number.
size_t sch_value_lines(const struct sch_part *q, char **line);
// The side the label of part q takes when its statement says none: of a
// part of two pins lying flat, above; standing, on its right; of any
// other, its shape's side, turned with it.
int sch_own_side(const struct sch_part *q);
// How far the strokes of a name in the text of flags reach under its
// baseline, in points.
double sch_name_descent(const char *s);
// Whether the flag q is a supply on a pin across, which underlines its
// name: the line under it, from the end of the flag out, in points.
int sch_underlines(const struct sch_part *q, double l[4]);
// The box of the text of flag q, in points, into b, and where its text
// goes, into at, flush as *align says (left 0, centred 1, right 2):
// beyond its end, the way out from the part, reading upward from at if
// it is turned; over the line that
// underlines it, back from its place there by back, and as far over
// the line as the strokes reach under it, descent.  Returns 0 for a
// flag without text.
int sch_flag_text(const struct sch_part *q, double back, double descent,
		  double b[4], double at[2], int *align);
// The room above a part, past the gap of its label, in points.
#define SCH_LABEL_ABOVE 1.5
// Where the label of part q, w by h points, stands on side of the part
// of the page s, out from the side by out and slid along it by t: its
// lower left corner, in points, into xy.
void sch_label_spot(const struct sch *s, const struct sch_part *q, int side,
		    double w, double h, double out, double t, double xy[2]);
// The spaces a line of a label keeps from text level with it.
#define SCH_LEVEL_GAP 3.0
// Whether the text in the box c stands too near a line of a label in
// the box t, both in points, so the two would read as one: level with
// it (sharing half the height of the lower) nearer than SCH_LEVEL_GAP
// spaces (a space the height of the text) end to end, else nearer than
// a space beside, above or below it.
int sch_too_near(const double t[4], const double c[4]);
// The symbols of the library next to the program: ../lib/symbols from
// the directory of argv0.
char *sch_default_lib(const char *argv0);
// Finds the file name of the library, or NULL.
char *sch_find(char **lib, size_t nlib, const char *name);
// The file of the sheet template of the source, from the sheets next to
// each directory of symbols (LIB/symbols/../sheets), or NULL.
char *sch_sheet_path(const struct sch *s);

#endif
