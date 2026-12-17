// SPDX-License-Identifier: GPL-3.0-only
// pcbplot.h -- What each layer of a board draws, for pcbgerber and pcbvec
// Copyright (c) 2026 Jakob Kastelic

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

// A flash of a circle (rect 0) or a rectangle w by h at (x, y).
struct plot_flash {
	int rect;
	double x, y, w, h;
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
// (file NULL: no more), for a writer that names them (NULL for none).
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
	void (*source)(void *ctx, const char *file, int line);
};

// Draws each copper layer (its pours as filled, pcb_pours, each piece
// a region of its outline and a clear region of each hole; then its
// pads, tracks and vias), the outline, and the mask (open over an
// unplated hole as wide as its drill), the paste, the courtyards and
// the silkscreen of each side (its lines, and each piece of a fill a
// region, its holes joined in, pcb_fill_outline), by the primitives of
// p with ctx.
void pcb_plot(const struct pcb *b, const struct pcb_plot *p, void *ctx);

// The column of the text of a line of the fabrication notes, after the
// key.
#define PLOT_NOTE_KEY 15

// The name of a file of a board: ours, of the extension ext, or with a
// name (pcbgerber -n) KiCad's, NAME-KIND.ext, or KIND.ext if name is
// empty; into file of size len.
void plot_file_name(const char *name, const char *ours, const char *kind,
		    const char *ext, char *file, size_t len);
// The lines of the fabrication drawing of b, its files named as name
// has them (plot_file_name): the title and revision, a blank line, the
// line of each key of the fab statement (pcb(5)) that has a text, the
// key, then from column PLOT_NOTE_KEY the text wrapped at column 72;
// then a blank line and the drill table: a heading, and a row of each
// finished hole size, plated and unplated apart, by size, its count
// and whether of vias or parts.  *n their number; plot_free_lines
// frees them.
char **plot_fab_lines(const struct pcb *b, const char *name, size_t *n);
void plot_free_lines(char **s, size_t n);
// Draws the fabrication drawing of b (the file fab, FabricationDrawing):
// the outline as pcb_plot draws it, and right of it the lines of
// plot_fab_lines in the stroke font, each run of text between two
// blanks or more at its column, by the primitives of p with ctx; as
// texts if p writes them, else as their strokes.
void pcb_plot_fab(const struct pcb *b, const char *name,
		  const struct pcb_plot *p, void *ctx);

#endif
