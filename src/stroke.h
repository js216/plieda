// SPDX-License-Identifier: GPL-3.0-only
// stroke.h -- The stroke font of the silkscreen and the schematics
// Copyright (c) 2026 Stanford Research Systems, Inc.

// The one font of strokes every program draws text in: the silkscreen
// of a board (pcbsrc), the text of a sheet (schdraw) and every text
// record of vec(5), which the viewers and the printer draw.  A text is
// UTF-8, a character a byte and the bytes going on it (10xxxxxx), each
// drawn as one glyph.  Each printable ASCII character, and the degree
// sign, micro sign, mu, ohm sign and omega, is drawn on a grid 4 units
// wide, the capitals and digits 6 high on the baseline, the lowercase
// letters 4 (their ascenders 6), the descenders 2 under the baseline,
// each character's strokes drawn at 0.88 of the grid's width about its
// middle; each character advances 5 units.  A text's size is the height
// of its capitals, a unit is a sixth of it, and the pen is STROKE_PEN of
// it wide, round at its ends.

#ifndef STROKE_H
#define STROKE_H

#include <stddef.h>

#define STROKE_PEN 0.15 // The width of the pen, by the capital height.
// The grid, in its units: from a character to the next, the capital
// height, and the share of the grid's width a character's strokes take.
#define STROKE_ADVANCE 5
#define STROKE_HEIGHT 6
#define STROKE_NARROW 0.88

// The bytes of the character s begins with: a byte and the bytes going
// on it; 0 at the end of s.
size_t stroke_char(const char *s);
// The characters of the first n bytes of s.
size_t stroke_count(const char *s, size_t n);
// The bytes of the first c characters of s, of whole characters in its
// first n bytes at most.
size_t stroke_bytes(const char *s, size_t c, size_t n);
// The index in s of the character before index i (0 at 0).
size_t stroke_back(const char *s, size_t i);
// The width of a text of capital height h: of its characters' advances,
// but the last's room after it.
double stroke_width(const char *s, double h);
// Whether a text has a character that reaches under the baseline.
int stroke_descends(const char *s);
// How far under the baseline the strokes of a text of capital height h
// reach, the pen not counted: 0 if not at all.
double stroke_descent(const char *s, double h);
// The strokes of a text of capital height h, from its baseline's left
// end at the origin, as segments x0 y0 x1 y1 into *seg (freed by the
// caller); returns their number.  A character the font has not, or of
// UTF-8 not well formed, is drawn as ?.
size_t stroke_text(const char *s, double h, double **seg);
// A character of s from index *at on that is drawn as ?, but not one
// that came before: names it into buf of size len, "U+00D7 (and the
// character itself), which the font lacks" (no character for a
// control), or "UTF-8 not well formed (E2 89)", its bytes in hex; sets
// *at past it and returns 1; with none, sets *at to the end, returns 0.
int stroke_missing(const char *s, size_t *at, char *buf, size_t len);

#endif
