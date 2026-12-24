// SPDX-License-Identifier: GPL-3.0-only
// pcbsheet.h -- The sheet of a board's drawing: its template, fitted
// Copyright (c) 2026 Stanford Research Systems, Inc.

// What vecps -b prints a board's page on and pcbview shows round the
// board: a sheet template (its paper, room, and line, poly, text and
// logo records, in points; as schdraw reads one), the window of the
// board fitted to its room at one scale, and the template's records
// with its fields filled, as vec(5) records in the points of the paper.

#ifndef PCBSHEET_H
#define PCBSHEET_H

#include <stddef.h>
#include <stdio.h>

#define PCB_MM_PT (72.0 / 25.4) // A millimetre of a board, in points.
// The band atop the room of a template of no $Scale, for vecps's caption.
#define PCB_CAPTION_H 24.0
#define PCB_SHEET_LW 0.5 // The lines of a template, in points.
#define PCB_BLOCK_PT 4.0 // The capitals of a block for paper, in points,
#define PCB_BLOCK_GAP 8.0 // and its least gap to the rest, and its columns'.
#define PCB_DIM_PT 6.0 // The capitals of a dimension's value, in points.
#define PCB_NET_GAP 6.0 // A net's name beside the board, from it.

// The colors of a board as made, in pcbview's realistic view and on
// vecps's realistic pages (KiCad's 3D viewer's): the body, the solder
// mask (over the body at PCB_REAL_MASK_ALPHA), the finish of the copper
// in the openings of the mask (gold), bare copper and the silkscreen.
#define PCB_REAL_BODY 0.2, 0.17, 0.09
#define PCB_REAL_MASK 0.08, 0.2, 0.14
#define PCB_REAL_FINISH 0.7, 0.61, 0.0
#define PCB_REAL_COPPER (184 / 255.0), (115 / 255.0), (50 / 255.0)
#define PCB_REAL_SILK 0.9, 0.9, 0.9
#define PCB_REAL_MASK_ALPHA 0.83

enum {
	PCB_RATIO_LEN = 32, // Room for a scale written (2:1, 1:1.3),
	PCB_WHY_LEN = 1024 // and for what is wrong with a template.
};

// A template: its paper and room, its records, and whether it writes
// the scale ($Scale).
struct pcb_sheet {
	double paper[2], room[4];
	char **rec;
	size_t nrec;
	int own_scale;
};

// A board fitted to the room of a template: the room it is drawn in
// (below the caption of a template of no $Scale, and beside a
// drawing's blocks for paper laid beside it), its enlargement and
// ratio, whether it is turned a quarter counterclockwise, the window
// of the board (in mm) whose middle sits at the middle of that room,
// and the board's own window in it (mm; as given to the fit), which
// the names of its nets stand beside.
struct pcb_fit {
	double drawn[4], grow, win[4], board[4];
	char ratio[PCB_RATIO_LEN];
	int turned;
};

// What fills a template's fields: the page's own (NAME=VALUE, colon
// apart; NULL none), then the -f list (the last of a name given), then
// $Page, $Pages and $File as given; the libraries whose sheets/ hold
// the logo of the field Logo.
struct pcb_fields {
	const char *own;
	char *const *field;
	size_t nfield;
	char *const *lib;
	size_t nlib;
	const char *page, *pages, *file;
};

// A letter page, landscape, its room inside margins of half an inch.
void pcb_sheet_letter(struct pcb_sheet *s);
// Reads the template at path into s; returns NULL, or what is wrong
// with it ("cannot read", "no paper or room").
const char *pcb_sheet_read(const char *path, struct pcb_sheet *s);
void pcb_sheet_free(struct pcb_sheet *s);

// Grows e (x0 y0 x1 y1) by the extent of a vec(5) file: of its drawing
// records outside its blocks for paper, each line by its half width
// and each disk by its radius; with texts, its texts' strokes too.
void pcb_extent(FILE *f, double e[4], int texts);
// The same, and of what is drawn at the sheet's size about a point of
// the board (vec(5) paper H X Y): the point, and at enlargement grow
// (if not 0) its records, their capitals PCB_DIM_PT high on the paper;
// and lines of widths at the sheet's size (paper H widths), at grow
// (if not 0) of those widths.
void pcb_extent_at(FILE *f, double e[4], int texts, double grow);

// The blocks for paper of a vec(5) file (its paper brackets): the box
// of each, its texts counted, and the capital height of the first.
struct pcb_blocks {
	double (*box)[4];
	size_t n;
	double h;
};
void pcb_blocks_read(FILE *f, struct pcb_blocks *b);
void pcb_blocks_free(struct pcb_blocks *b);

// Fits window win (mm) to the room of s: the largest whole enlargement
// whose window fits it, else the reduction that fits, rounded up to a
// tenth; turned a quarter if that enlarges it (turn 0), always (1) or
// never (-1).
void pcb_sheet_fit(const struct pcb_sheet *s, const double win[4], int turn,
		   struct pcb_fit *f);

// The records of s filled for a board fitted as f: its lines (of width
// PCB_SHEET_LW) and polys, a poly's holes clear, each text of a field
// its value ($Scale the ratio, $Turn 90 or 0; none if empty), $Bar a
// 10 mm scale bar, the logo, and $NetLeft, $NetLeftLow, $NetRight and
// $NetRightLow beside f->board as drawn (PCB_NET_GAP from it; a low
// one a quarter up it, the other of its side three quarters up if a
// low one is given, else halfway; above or below its corner if the room
// has no space there; clear of the other records); new strings, *n of
// them.  NULL, what is
// wrong in why ("NAME: what"), if a logo record or the logo is.
char **pcb_sheet_fill(const struct pcb_sheet *s, const struct pcb_fit *f,
		      const struct pcb_fields *fl, size_t *n,
		      char why[PCB_WHY_LEN]);

// Fits window win (mm) grown by the extent of the drawing (NULL none)
// as pcb_sheet_fit does, what of it is drawn at the sheet's size
// counted at the enlargement it gets, the fit tried again until it
// holds; if the drawing's blocks for paper, laid as pcb_sheet_place
// lays them (s's fields none filled), lie beside the window, its rows
// sharing theirs, the room it is drawn in narrowed by them and a gap,
// so that the gaps from the room's edge to them, from them to the
// window and from it to the room's other edge are even, unless that
// gap would be under PCB_BLOCK_GAP.  If the blocks so find no spot,
// the scale is stepped down (the next whole enlargement, from 1:1 the
// next tenth of reduction) until they do, a turn (if turn 0) chosen
// if it gives the larger such scale, down to 1:10; returns 1 if the
// blocks find a spot (or there are none), else 0, f as first fitted.
int pcb_sheet_fit_drawing(const struct pcb_sheet *s, const double win[4],
			  FILE *drawing, int turn, struct pcb_fit *f);

// Turns the text t of a text record (v: size, angle, align, x, y) of
// a board fitted as f a half about the middle of its box if it would
// not read upright on the paper otherwise.
void pcb_upright(double v[5], int align, const char *t,
		 const struct pcb_fit *f);

// Lays blocks b of a drawing on the sheet s fitted as f, its records
// filled rec (n of them), the rest of the drawing over board (mm, as f
// lays it): their capitals PCB_BLOCK_PT high, kept as the file has
// them, one under another, in the fewest columns side by side (their
// tops level, of heights as even as may be, each column of blocks in
// order) that a free spot of the paper holds, the topmost such spot,
// then the leftmost; if that lies beside board, its rows sharing its
// rows, moved across the gap from the room's edge to board, centred,
// its top level with the top of f->board, else centred in the free
// span of its columns up and down, then in that of its rows so moved
// across, where that is free; free is inside the paper's margin (the room's
// narrowest), PCB_BLOCK_GAP from the board, the caption and each
// record but a frame (one round all the room).  Block i's point p (mm)
// goes to k p + at[i] on the paper (points), k PCB_BLOCK_PT / b->h.
// Returns 0 if no spot holds them, else 1.
int pcb_sheet_place(const struct pcb_sheet *s, const struct pcb_fit *f,
		    char *const *rec, size_t n, const double board[4],
		    const struct pcb_blocks *b, double (*at)[2]);

#endif
