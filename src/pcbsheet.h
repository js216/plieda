// SPDX-License-Identifier: GPL-3.0-only
// pcbsheet.h -- The sheet of a board's drawing: its template, fitted
// Copyright (c) 2026 Jakob Kastelic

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
// (below the caption of a template of no $Scale), its enlargement and
// ratio, whether it is turned a quarter counterclockwise, and the
// window of the board (in mm) whose middle sits at the middle of that
// room.
struct pcb_fit {
	double drawn[4], grow, win[4];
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
// records, each line by its half width and each disk by its radius;
// with texts, its texts' strokes too.
void pcb_extent(FILE *f, double e[4], int texts);

// Fits window win (mm) to the room of s: the largest whole enlargement
// whose window fits it, else the reduction that fits, rounded up to a
// tenth; turned a quarter if that enlarges it (turn 0), always (1) or
// never (-1).
void pcb_sheet_fit(const struct pcb_sheet *s, const double win[4], int turn,
		   struct pcb_fit *f);

// The records of s filled for a board fitted as f: its lines (of width
// PCB_SHEET_LW) and polys, a poly's holes clear, each text of a field
// its value ($Scale the ratio, $Turn 90 or 0; none if empty), $Bar a
// 10 mm scale bar, the logo; new strings, *n of them.  NULL, what is
// wrong in why ("NAME: what"), if a logo record or the logo is.
char **pcb_sheet_fill(const struct pcb_sheet *s, const struct pcb_fit *f,
		      const struct pcb_fields *fl, size_t *n,
		      char why[PCB_WHY_LEN]);

#endif
