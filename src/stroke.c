// SPDX-License-Identifier: GPL-3.0-only
// stroke.c -- The stroke font of the silkscreen and the schematics
// Copyright (c) 2026 Stanford Research Systems, Inc.
// The glyphs were drawn for PliEDA.

// See stroke.h.

#include "stroke.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	FIRST_GLYPH = ' ', // The first character with a glyph,
	END_GLYPH = 127, // and the one past the last.
	SEG_START = 64, // The first room for segments.
	UTF8_TOP = 0xC0, // The top bits of a byte of UTF-8, and those of
	UTF8_ON = 0x80, // a byte that goes on a character;
	UTF8_BITS = 6, // the bits of the code point such a byte holds;
	UTF8_LONGEST = 4 // the most bytes of a character.
};
// Code points: of no character, for UTF-8 not well formed; the last;
// the surrogates, never a character; delete and the controls past it.
#define BAD_CODE 0xFFFFFFFFUL
#define LAST_CODE 0x10FFFFUL
#define SURROGATE_FIRST 0xD800UL
#define SURROGATE_LAST 0xDFFFUL
#define DEL_CODE 0x7FUL
#define C1_FIRST 0x80UL
#define C1_LAST 0x9FUL
// The least code point of a character of n bytes, by n.
static const unsigned long least_code[UTF8_LONGEST + 1] = { 0, 0, 0x80, 0x800,
							    0x10000 };

// The strokes of the characters from the space to the tilde: a string of
// x and y + 2 digits for each point of a stroke, the strokes
// blank-separated (y from -2, the descender, to 6, the capital height).
static const char *const glyph[95] = {
	"", // space
	"2825 2322", // !
	"1817 3837", // "
	"1713 3733 0646 0444", // #
	"4717061535443303 2822", // $
	"0248 0818170708 3343423233", // %
	"42161728373603122244", // &
	"2827", // '
	"38272332", // (
	"18272312", // )
	"2723 0644 0446", // *
	"2723 0545", // +
	"232211", // ,
	"0545", // -
	"2322", // .
	"0248", // /
	"030718384743321203", // 0
	"17282822 1232", // 1
	"07183847460242", // 2
	"0718384746354443321203 1535", // 3
	"32380444", // 4
	"480805354443321203", // 5
	"4738180703123243443505", // 6
	"084812", // 7
	"15060718384746351504031232434435", // 8
	"4515060718384743321203", // 9
	"2625 2322", // :
	"2625 232211", // ;
	"470543", // <
	"0646 0444", // =
	"074503", // >
	"071838474625 2322", // ?
	"343616144447381807031242", // @
	"0206284642 0545", // A
	"02083847463505 3544433202", // B
	"4738180703123243", // C
	"02082846442202", // D
	"48080242 0535", // E
	"480802 0535", // F
	"47381807031232434525", // G
	"0208 4842 0545", // H
	"1838 2822 1232", // I
	"4843321203", // J
	"0208 4804 1542", // K
	"080242", // L
	"0208254842", // M
	"02084248", // N
	"030718384743321203", // O
	"02083847463505", // P
	"030718384743321203 2442", // Q
	"02083847463505 2542", // R
	"473818070615354443321203", // S
	"0848 2822", // T
	"080312324348", // U
	"082248", // V
	"0812253248", // W
	"0248 0842", // X
	"0825 4825 2522", // Y
	"08480242", // Z
	"38181232", // [
	"0842", // backslash
	"18383212", // ]
	"062846", // ^
	"0141", // _
	"1827", // `
	"4642 4536160503123243", // a
	"0802 0516364543321203", // b
	"4536160503123243", // c
	"4842 4536160503123243", // d
	"04444536160503123243", // e
	"38281712 0636", // f
	"4536160503123243 4641301001", // g
	"0802 0516364542", // h
	"2522 2827", // i
	"3531201001 3837", // j
	"0802 3603 1442", // k
	"18282332", // l
	"0602 05162522 25364542", // m
	"0602 0516364542", // n
	"030516364543321203", // o
	"0600 0516364543321203", // p
	"4640 4536160503123243", // q
	"0602 05163645", // r
	"45361605143443321203", // s
	"18132232 0636", // t
	"0603123243 4642", // u
	"062246", // v
	"0612253246", // w
	"0642 0246", // x
	"0622 4610", // y
	"06460242", // z
	"38272615242332", // {
	"2821", // |
	"18272635242312", // }
	"05163445", // ~
};

// The characters past ASCII the font has, by their code points, drawn
// as the glyphs above are.
static const struct {
	unsigned long code;
	const char *glyph;
} past_ascii[] = {
	{ 0xB0, "1618383616" }, // degree sign
	{ 0xB1, "2824 0646 0242" }, // plus-minus sign
	{ 0xB5, "0600 03123243 4642" }, // micro sign
	{ 0x3A9, "021213040718384744333242" }, // capital omega
	{ 0x3BC, "0600 03123243 4642" }, // small mu
	{ 0x2126, "021213040718384744333242" }, // ohm sign
};

size_t stroke_char(const char *s)
{
	size_t n = 0;

	if (*s) {
		n++;
		while (((unsigned char)s[n] & UTF8_TOP) == UTF8_ON) {
			n++;
		}
	}
	return n;
}

size_t stroke_count(const char *s, size_t n)
{
	size_t c = 0;

	for (size_t k = 0; k < n && s[k]; c++) {
		k += stroke_char(s + k);
	}
	return c;
}

size_t stroke_bytes(const char *s, size_t c, size_t n)
{
	size_t k = 0;

	for (size_t l = 0; c && s[k] && k + (l = stroke_char(s + k)) <= n;
	     c--) {
		k += l;
	}
	return k;
}

size_t stroke_back(const char *s, size_t i)
{
	if (i) {
		i--;
	}
	while (i && ((unsigned char)s[i] & UTF8_TOP) == UTF8_ON) {
		i--;
	}
	return i;
}

// The code point of the character of n bytes at s (stroke_char), or
// BAD_CODE where its UTF-8 is not well formed: a lead byte of n ones and
// a zero, the code point in the fewest bytes, and no surrogate.
static unsigned long code_of(const char *s, size_t n)
{
	unsigned c = (unsigned char)*s;
	unsigned long code = 0;

	if (n == 1) {
		return c < UTF8_ON ? c : BAD_CODE;
	}
	if (n > UTF8_LONGEST || (c >> (7 - n)) != (0xFFu >> (7 - n)) - 1) {
		return BAD_CODE;
	}
	code = c & (0x7Fu >> n);
	for (size_t k = 1; k < n; k++) {
		code = (code << UTF8_BITS) |
		       ((unsigned char)s[k] & ~(unsigned)UTF8_TOP);
	}
	if (code < least_code[n] || code > LAST_CODE ||
	    (code >= SURROGATE_FIRST && code <= SURROGATE_LAST)) {
		return BAD_CODE;
	}
	return code;
}

// The glyph of the character of n bytes at s (stroke_char): of its code
// point if UTF-8 is well formed there and the font has it, else NULL.
static const char *has_glyph(const char *s, size_t n)
{
	unsigned long code = code_of(s, n);

	if (code >= FIRST_GLYPH && code < END_GLYPH) {
		return glyph[code - FIRST_GLYPH];
	}
	for (size_t k = 0; k < sizeof past_ascii / sizeof *past_ascii; k++) {
		if (past_ascii[k].code == code) {
			return past_ascii[k].glyph;
		}
	}
	return NULL;
}

// The glyph of the character of n bytes at s, or ?.
static const char *glyph_of(const char *s, size_t n)
{
	const char *g = has_glyph(s, n);

	return g ? g : glyph['?' - FIRST_GLYPH];
}

int stroke_missing(const char *s, size_t *at, char *buf, size_t len)
{
	for (size_t i = *at, n = 0; s[i]; i += n) {
		unsigned long code = 0;
		size_t k = 0;

		n = stroke_char(s + i);
		if (has_glyph(s + i, n)) {
			continue;
		}
		// Told once: not if it came before.
		for (size_t m = 0; k < i; k += m) {
			m = stroke_char(s + k);
			if (m == n && !memcmp(s + k, s + i, n)) {
				break;
			}
		}
		if (k < i) {
			continue;
		}
		*at = i + n;
		code = code_of(s + i, n);
		if (code == BAD_CODE) {
			int c = snprintf(buf, len, "UTF-8 not well formed (");
			for (k = 0; k < n && c >= 0 && (size_t)c < len; k++) {
				c += snprintf(buf + c, len - (size_t)c,
					      k ? " %02X" : "%02X",
					      (unsigned char)s[i + k]);
			}
			if (c >= 0 && (size_t)c < len) {
				(void)snprintf(buf + c, len - (size_t)c, ")");
			}
		} else if (code < FIRST_GLYPH || code == DEL_CODE ||
			   (code >= C1_FIRST && code <= C1_LAST)) {
			(void)snprintf(buf, len,
				       "U+%04lX, which the font lacks", code);
		} else {
			(void)snprintf(buf, len,
				       "U+%04lX (%.*s), which the font lacks",
				       code, (int)n, s + i);
		}
		return 1;
	}
	*at = strlen(s);
	return 0;
}

double stroke_width(const char *s, double h)
{
	size_t n = stroke_count(s, strlen(s));

	return n ? (((STROKE_ADVANCE * (double)n) - 1) * h) / STROKE_HEIGHT : 0;
}

double stroke_descent(const char *s, double h)
{
	int lo = 2;

	for (size_t l = 0; *s; s += l) {
		l = stroke_char(s);
		for (const char *g = glyph_of(s, l); *g; g++) {
			if (*g != ' ' && g[1] && g[1] != ' ' &&
			    g[1] - '0' < lo) {
				lo = g[1] - '0';
			}
			g += *g != ' ';
		}
	}
	return (2 - lo) * h / STROKE_HEIGHT;
}

int stroke_descends(const char *s)
{
	return stroke_descent(s, 1) > 0;
}

size_t stroke_text(const char *s, double h, double **seg)
{
	double u = h / STROKE_HEIGHT;
	size_t n = 0;
	size_t cap = SEG_START;

	*seg = malloc(4 * cap * sizeof **seg);
	if (!*seg) {
		(void)fprintf(stderr, "out of memory\n");
		exit(2);
	}
	for (size_t k = 0, l = 0; *s; k++, s += l) {
		const char *g = glyph_of(s, l = stroke_char(s));
		double x0 = STROKE_ADVANCE * u * (double)k;

		// A stroke a run of points up to a blank; a segment between
		// each two of them.
		for (; *g; g++) {
			if (*g == ' ' || !g[1] || !g[2] || g[2] == ' ') {
				g += *g != ' ' && g[1];
				continue;
			}
			if (n == cap) {
				double *more = NULL;

				cap *= 2;
				more = realloc(*seg, 4 * cap * sizeof **seg);
				if (!more) {
					(void)fprintf(stderr,
						      "out of memory\n");
					exit(2);
				}
				*seg = more;
			}
			// Narrowed about the middle of the grid, x 2.
			(*seg)[4 * n] =
				x0 + (2 + (g[0] - '2') * STROKE_NARROW) * u;
			(*seg)[(4 * n) + 1] = (g[1] - '2') * u;
			(*seg)[(4 * n) + 2] =
				x0 + (2 + (g[2] - '2') * STROKE_NARROW) * u;
			(*seg)[(4 * n) + 3] = (g[3] - '2') * u;
			n++;
			g++;
		}
	}
	return n;
}
