// SPDX-License-Identifier: GPL-3.0-only
// pcbplot.h -- What each layer of a board draws, for pcbgerber and pcbvec
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The layers of a board as calls of a few primitives, so the
// Gerbers and the vectors of a viewer come from one description.

#ifndef PCBPLOT_H
#define PCBPLOT_H

#include "pcbsrc.h"

// A layer file: its name without an extension, and its function in the
// terms of Gerber X2.
struct plot_file {
	const char *name;
	const char *function;
};

// A flash of a circle (rect 0) or a rectangle w by h at (x, y), its
// corners rounded to radius r (0, square), with diag turned 45 degrees
// counterclockwise about (x, y) (pcb_box_corners).
struct plot_flash {
	int rect;
	double x, y, w, h, r;
	int diag;
};

// Where a pad of a copper layer is: its pin (REF.PIN) and its center.
struct plot_pin {
	const char *name;
	double x, y;
};

// The primitives a writer gives, each with the writer's own ctx: a layer
// file begins and ends; the part and the net of what follows (NULL for
// none); the polarity; a flash; a stroke of width w; a region; where a
// pad is, for a writer that names pins (NULL for none); and a
// designator as a text, box the box of its strokes, for a writer that
// writes texts (NULL for none: the strokes are lines); and the
// statement of the source what follows draws, by its file and line
// (file NULL: no more) and, of a text statement, the text (else NULL),
// for a writer that names them (NULL for none);
// and that what follows, up to a call of h 0, is of capitals h high
// and drawn at a sheet's size rather than the board's: with at NULL a
// block of text laid on its paper, else drawn with the board, scaled
// about the point at of the board; for a writer that marks them (NULL
// for none); and that the lines that follow, up to a call of h 0, are
// drawn with the board but of widths at a sheet's size, as capitals h
// high, for a writer that marks them (NULL for none).
struct pcb_plot {
	void (*begin)(void *ctx, struct plot_file f);
	void (*end)(void *ctx);
	void (*part)(void *ctx, const char *name);
	void (*net)(void *ctx, const char *name);
	void (*dark)(void *ctx, int dark);
	void (*flash)(void *ctx, struct plot_flash f);
	void (*line)(void *ctx, double w, const double *xy, size_t n);
	void (*region)(void *ctx, const double *xy, size_t n);
	void (*pin)(void *ctx, struct plot_pin p);
	void (*text)(void *ctx, const struct pcb_text *t, const double box[4]);
	void (*source)(void *ctx, const char *file, int line,
		       const struct pcb_label *text);
	void (*paper)(void *ctx, double h, const double *at);
	void (*widths)(void *ctx, double h);
};

// Draws each copper layer (its pours as filled, pcb_pours, each piece
// a region of its outline and a clear region of each hole; then its
// pads, tracks and vias), the outline, and the mask (open over an
// unplated hole as wide as its drill), the paste and
// the silkscreen of each side (its lines, and each piece of a fill a
// region, its holes joined in, pcb_fill_outline), by the primitives of
// p with ctx.
void pcb_plot(const struct pcb *b, const struct pcb_plot *p, void *ctx);

// Draws the outlines of the courtyards of each side, the top's first,
// by the primitives of p with ctx: for a viewer, as no maker needs them.
void pcb_plot_courtyards(const struct pcb *b, const struct pcb_plot *p,
			 void *ctx);

// The columns of the drill table's symbol column, before its size.
#define PLOT_SYM_COLS 5
#define PLOT_NOTE_COLS 72 // The last column of a fabrication note,
#define PLOT_PAPER_COLS 32 // and of one for a sheet's paper.

// The name of a file of a board: ours, of the extension ext, or with a
// name (pcbgerber -n) KiCad's, NAME-KIND.ext, or KIND.ext if name is
// empty; into file of size len.
void plot_file_name(const char *name, const char *ours, const char *kind,
		    const char *ext, char *file, size_t len);
// A length v in mm, to 0.01 mm, without trailing zeros (155.5), into
// buf of size len; returns buf.
const char *plot_mm_text(double v, char *buf, size_t len);
// A row of the drill table: a finished hole size d in mm, whether
// plated, whether of vias, and the number of its holes.
struct plot_drill {
	double d;
	int plated, via;
	size_t count;
};
// A hole of the drill files: its center and its row of the drill table.
struct plot_hole {
	double x, y;
	size_t row;
};
// The rows of the drill table of b, a row of each finished hole size,
// vias (a footprint's too, pcb_pad_via), other plated holes and
// unplated holes apart, by size, of a size the vias first, then the
// plated; *nrow their number; each hole into *hole, *nhole their number.  The caller
// frees both.
struct plot_drill *plot_drills(const struct pcb *b, size_t *nrow,
			       struct plot_hole **hole, size_t *nhole);
// The lines of the fabrication drawing of b: the numbered notes, the
// first that all dimensions are in millimeters, then one of each key
// of the fab statement (pcb(5)) that has a text, its number,
// a period, the key (Impedance as Impedance control), a colon and the
// text, wrapped at column cols under the key; then a blank line and the
// drill table: a heading, and the rows of plot_drills, each from column
// PLOT_SYM_COLS (the columns before it left for its symbol), its size,
// plating (VIA, PTH or NPTH) and count, each column as wide as its
// widest entry, two blanks between; in capitals but each
// word of a fab statement's text of at most three letters that
// follows a number (a unit), after a blank or at once.  *n their
// number, *row the line of the first row, *note the first line of
// each note (*nnote of them, the caller frees it); plot_free_lines
// frees the lines.
char **plot_fab_lines(const struct pcb *b, size_t cols, size_t *n, size_t *row,
		      size_t **note, size_t *nnote);
#define PLOT_UNIT_LETTERS 3 // A unit after a number has no more letters.
// Whether the word at s + i, of the text s, is a unit (pcbgerber(1)):
// of at most PLOT_UNIT_LETTERS letters, and right after a number, at
// once or after a blank (100kHz, 35 um), or alone in parentheses
// ((mm)).
int plot_unit(const char *s, size_t i);
void plot_free_lines(char **s, size_t n);
// Draws the fabrication drawing of b (the file fab, FabricationDrawing):
// the outline as pcb_plot draws it, at each hole the symbol of its row
// of the drill table, and right of the outline the lines of
// plot_fab_lines (wrapped at PLOT_NOTE_COLS, PLOT_PAPER_COLS for a
// writer that marks blocks for paper) in the stroke font, each run of text between two
// blanks or more at its column, and each row's symbol before it, by
// the primitives of p with ctx; the texts as texts if p writes them,
// else as their strokes, the symbols as strokes; each note, and the
// drill table, a block for paper (p->paper), and each dimension's
// value and arrowheads drawn at a sheet's size about a point of it.
void pcb_plot_fab(const struct pcb *b, const struct pcb_plot *p, void *ctx);

#endif
