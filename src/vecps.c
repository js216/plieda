// SPDX-License-Identifier: GPL-3.0-only
// vecps.c -- Draw vector files as pages of PostScript
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: vecps [-w X0 Y0 X1 Y1 | -r X0 Y0 X1 Y1 | -p PART|GROUP]... [-n]
//              FILE[=R,G,B[,line]]... > out.ps
//        vecps -b [-t | -u] [-w X0 Y0 X1 Y1] [-s SHEET] [-f NAME=VALUE]...
//              FILE[=R,G,B[,line]][:NAME=VALUE]... > out.ps
//        (a board's FILE may be real:top or real:bottom[:NAME=VALUE]...)
//
// Draws each vec(5) file, the first underneath, in its color (each of
// R, G, B from 0 to 1, black by default): filled, or with line, its
// outlines only, so a file drawn over another shows both.  The window
// (-w, in the units of the files) is the region drawn, by default all
// of the first file; it fills a letter page, landscape.  A first file
// with page records is drawn as those pages instead, each at its size and
// scale 1: page k of each file, its records from its k-th page record to
// the next (those before the first are of the first), on page k of the
// PostScript.  Clear polarity erases what its file drew before and
// nothing of the other files (vec(5)).  Text, and every name it writes,
// is drawn stroke by stroke in the stroke font (stroke.h), and written
// over its strokes invisibly in Helvetica, for a PDF's reader to find
// and copy.  With -n the names of the boxes of the first file are
// written in them.  The window by default holds all the files, their
// lines' widths and disks' radii counted.  Each port of the sheet of the
// first file links to pages as schview(1) follows its clicks: its circle
// and name to the first page it lists other than its own, each number
// of its list but its own to that page (pdfmark /Link, /Fit, no
// border); a global links nowhere.  Note records are for the viewers:
// none is printed.
//
// A region render (-r, or -p) crops to a window and names what is in it:
// -r X0 Y0 X1 Y1 is the window; -p PART (by its name or designator,
// again for more, or a list with commas) the box of the parts named,
// grown by a fifth of its size and 1 unit.  A name no part has names a
// group or page: every part of its name or of its name and a dot on.  Each part in the window
// shows its designator (from its part bracket) in its box, and each
// track and pad of a net its net's name, along the track or in the pad,
// sized to it but readable on the page.
//
// A board's layers (-b) are drawn a page each, in the order given, all
// in one window (by default all the files) at one scale: the largest
// whole enlargement (1:1, 2:1, ...) whose window fits the room of the
// page, else reduced to fit, the reduction rounded up to a tenth; turned
// a quarter counterclockwise if that enlarges it (always with -t, never
// with -u), for every page alike.  The page is a sheet template's (-s, as schdraw reads it: its paper, room,
// lines, polys and texts), or a letter page, landscape.  A text $NAME
// is a field: the page's own (:NAME=VALUE after its file), else of -f,
// else $Page the page, $Pages their number, $Scale the scale, $Turn the
// turn (90 or 0) and $File the file; $Bar is the scale bar.  A file of layer Edge.Cuts, the
// outline, is drawn on every page and a Drill file on every copper
// page, as holes; neither has a page.  A file of layer Fab, a
// drawing, counts in the window but its blocks for paper, its texts
// counted; its texts stand upright on the page, and its blocks are laid
// on the paper (pcb_sheet_place).  A layer is in its KiCad color,
// darkened to read on paper, unless one is given; the outline is black,
// the holes white.  Atop the room stand the layer's name, the note of
// the view and scale, and a scale bar, unless the template has $Scale;
// each page is bookmarked by its layer.  A page real:top or real:bottom
// is the side of the board as pcbview's realistic view shows it, of
// the side's copper, mask and silkscreen in the directory (real_side);
// the bottom mirrored.  An inner layer's page names the nets of its
// zones beside the board (plane_fields).

#include "pcbsheet.h"
#include "stroke.h"
#include "util.h"
#include "version.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define DRAWING "Fab" // The layer of a drawing beside the board.
#define CREATOR "PliEDA vecps " PLIEDA_VERSION // In the header.
#define HALF_TURN 180.0 // In degrees,
#define FULL_TURN 360.0 // a full turn,
#define QUARTER 90.0 // a quarter,
#define THREE_QUARTERS 270.0 // and three.
#define NONE_YET 1e300 // Beyond any box.
#define OUTLINE_W 0.05 // The width of the lines of a file drawn in outline.
#define LINK_BELOW 0.25 // A link of a text reaches this far below it,
#define LINK_ABOVE 0.75 // and above, in its capital heights.
#define NAME_BOX_MOST 50.0 // The widest box a name is written in.
#define NAME_PT 5.0 // The capitals of the names of -n, in points.
#define LABEL_LEAST 2.0 // The least and the most capital height of a
#define LABEL_MOST 5.0 // label on the page, in points.
#define NET_GRAY 0.15 // The gray of the name of a net.
#define MARK_GRAY 0.5 // The gray of a mark over the drawing (vec(5)).
#define TRACK_FIT 0.5 // A net's name on a track, to its width.
#define PAD_FIT 0.43 // A net's name in a pad, to its shorter side,
#define PAD_ROOM 0.85 // and the room beyond its width along the longer.
#define REF_SPACE 1.2 // A designator's width, to the box of its part,
#define REF_ROOM 1.6 // and the room beyond it,
#define REF_FIT 0.22 // its height to the shorter side of the box,
#define REF_TALL 1.5 // and how tall a box is for it to stand up.
#define LETTER_W 792.0 // A letter page, landscape, in points,
#define LETTER_H 612.0
#define PAGE_EDGE 36.0 // and the margins of both its sides.
#define GROW_SHARE 5.0 // The window of -p: the parts grown by a fifth.
#define CAPTION_PT 9.0 // The capitals of the layer's name in the caption,
#define NOTE_PT 4.536 // and of the note after it, in points.
#define BAR_MM 10.0 // The scale bar, in mm,
#define BAR_LW 0.5 // its width and its ticks' height, in points.
#define TICK_PT 3.0
#define PAPER_LIGHT 0.5 // The brightest color of a layer on paper.
#define RGB_MAX 255.0 // A component of a color, at full.
#define HELV_CAP 0.718 // The capital height of Helvetica, by its size.
#define FAULT_RING 6.0 // A fault's ring, its radius, in points of the
#define FAULT_LW 1.0 // drawing, its line, and the capitals of its text;
#define FAULT_PT 3.0
#define STAMP_PT 14.0 // the stamp of a page with faults, its capitals,
#define STAMP_IN 24.0 // how far in from the corner of the page it stands,
#define STAMP_LIST 40 // and the most faults of no place it lists.
enum {
	DECIMAL = 10, // The base of decimal numbers.
	LINE = 1048576, // The longest line of a file.
	SPAN_LEN = 64, // Room for the text of a span,
	SPANS = 32, // and the most spans of a port.
	NAME_LEN = 512, // Room for a name,
	KIND_LEN = 16, // the kind of a flag,
	REF_LEN = 64, // a designator,
	PARTS_LINE = 1200, // a line of a part or name record,
	PATH_LEN = 4096, // and a path.
	LAYER_LEN = 64, // Room for the name of a layer,
	FIELD_LEN = 32, // and a field made.
	NUMBERS = 4096, // The most numbers of a record named on,
	TRACK_NUMBERS = 5, // of a track that is named,
	PAD_NUMBERS = 6, // and of a pad of more than a disk.
	TEXT_FIELDS = 5, // The numbers of a text record,
	NAME_FIELDS = 5 // and the fields of a name record.
};

// Copies the first n bytes of src, or as many as fit, into dst.
static void copy_prefix(char *dst, size_t size, const char *src, size_t n)
{
	n = n < size - 1 ? n : size - 1;
	memcpy(dst, src, n);
	dst[n] = 0;
}

// Prints the message and exits; as a macro, the exit shows to the
// analyzer.
#define fail(f, msg) ((void)fprintf(stderr, "%s: %s\n", f, msg), exit(2))

// Whether s starts with pre.
static int starts(const char *s, const char *pre)
{
	return !strncmp(s, pre, strlen(pre));
}

// A point, in the units of the files.
struct pt {
	double x, y;
};

// The bytes the invisible text writes for the characters past ASCII
// the stroke font has (in the encoding the prolog gives Helvetica),
// by their UTF-8.
static const struct {
	const char *utf8, *code;
} past_ascii[] = {
	{ "\302\260", "\\260" }, // degree sign
	{ "\302\261", "\\261" }, // plus-minus sign
	{ "\302\265", "\\265" }, // micro sign
	{ "\316\274", "\\265" }, // small mu
	{ "\316\251", "\\177" }, // capital omega
	{ "\342\204\246", "\\177" }, // ohm sign
};

// Writes s as a PostScript string, its parentheses and backslashes
// escaped; with ascii, each character (stroke_char) as the stroke font
// draws it: of printable ASCII as it is, of those past it the font has
// as past_ascii writes it, any other as ?.
static void ps_string(const char *s, int ascii)
{
	putchar('(');
	for (size_t l = 0; *s; s += l) {
		char c = *s;
		size_t k = 0;

		l = ascii ? stroke_char(s) : 1;
		while (l > 1 && k < sizeof past_ascii / sizeof *past_ascii &&
		       (strlen(past_ascii[k].utf8) != l ||
			strncmp(s, past_ascii[k].utf8, l) != 0)) {
			k++;
		}
		if (l > 1 && k < sizeof past_ascii / sizeof *past_ascii) {
			(void)fputs(past_ascii[k].code, stdout);
			continue;
		}
		if (ascii && (l > 1 || c < ' ' || c > '~')) {
			c = '?';
		}
		if (c == '(' || c == ')' || c == '\\') {
			putchar('\\');
		}
		putchar(c);
	}
	putchar(')');
}

// Writes the prolog: pdfmark for interpreters without it, no turning of
// a page by the run of its text (a distiller's AutoRotatePages), and
// the invisible text of a page.  HelvI is Helvetica in its standard
// encoding but for the characters of past_ascii, degree at 260,
// plus-minus at 261, mu at 265 and the ohm sign at 177 (octal).
// Itext keeps a string, how much HelvI is stretched for it to be as
// wide as given (measured now: measured in mode 3, a PDF would keep
// the text measured too), its size for capitals as high as given, and
// where it is written from (the current matrix).  Iflush writes all kept at the end of the page,
// outside every clip, which a PDF would repeat for each text inside
// one: invisibly (text rendering mode 3, where the interpreter has it,
// as Ghostscript does; else nothing), for a reader to find and copy
// over the strokes.
static void prolog(void)
{
	printf("/pdfmark where { pop } { userdict /pdfmark /cleartomark load "
	       "put } ifelse\n"
	       "/setdistillerparams where { pop << /AutoRotatePages /None >> "
	       "setdistillerparams } if\n"
	       "/Helvetica findfont dup length dict begin { 1 index /FID ne "
	       "{ def } { pop pop } ifelse } forall /Encoding StandardEncoding "
	       "256 array copy dup 8#260 /degree put dup 8#261 /plusminus put "
	       "dup 8#265 /mu put dup "
	       "8#177 /uni2126 put def currentdict end /HelvI exch definefont "
	       "pop\n"
	       "/Ibuf 64 dict def\n"
	       "/Itext { %g div exch 2 index /HelvI findfont setfont "
	       "stringwidth pop div exch 3 array astore matrix currentmatrix "
	       "2 array astore Ibuf dup length 3 -1 roll put } bind def\n"
	       "/Iflush { /.settextrenderingmode where { pop gsave initclip "
	       "3 .settextrenderingmode 0 1 Ibuf length 1 sub { Ibuf exch get "
	       "aload pop setmatrix aload pop /HelvI findfont "
	       "[ 4 -1 roll 0 0 6 -1 roll 0 0 ] makefont setfont 0 0 moveto "
	       "show } for grestore } if /Ibuf 64 dict def } bind def\n",
	       HELV_CAP);
}

// Writes text in the stroke font, its capitals size high, turned a
// degrees counterclockwise about (x, y), from which it runs flush left
// (align 0), centered (1) or flush right (2); of a negative size,
// mirrored left for right about (x, y) before it turns; and kept to be
// written over it invisibly, for a reader to find (Itext).
static void strokes(const char *t, double size, double a, int align, double x,
		    double y)
{
	double *sg = NULL;
	const char *mirror = size < 0 ? " -1 1 scale" : "";
	size_t n = 0;

	size = fabs(size);
	n = stroke_text(t, size, &sg);
	printf("gsave %.3f %.3f translate %.3f rotate%s %.4f 0 translate "
	       "%.4f setlinewidth newpath",
	       x, y, a, mirror, -stroke_width(t, size) * align / 2,
	       STROKE_PEN * size);
	for (size_t j = 0; j < n; j++) {
		printf(" %.4f %.4f moveto %.4f %.4f lineto", sg[4 * j],
		       sg[(4 * j) + 1], sg[(4 * j) + 2], sg[(4 * j) + 3]);
	}
	printf(" stroke");
	if (*t) {
		// Mirrored, the text kept runs unmirrored over the same box.
		if (*mirror) {
			printf(" -1 1 scale %.4f 0 translate",
			       -stroke_width(t, size));
		}
		putchar(' ');
		ps_string(t, 1);
		printf(" %.4f %.4f Itext", stroke_width(t, size), size);
	}
	printf(" grestore\n");
	free(sg);
}

// The number of page records of a file, and the size of its page k
// (from 1), if it has one, into size.
static int page_of(const char *path, int k, double size[2])
{
	FILE *f = fopen(path, "r");
	char *buf = malloc(LINE);
	int n = 0;
	double pw = NAN;
	double ph = NAN;

	while (f && buf && fgets(buf, LINE, f)) {
		const char *r = buf;

		if (scan(&r, "page %lf %lf", &pw, &ph) == 2 && ++n == k) {
			size[0] = pw;
			size[1] = ph;
		}
	}
	if (f) {
		(void)fclose(f);
	}
	free(buf);
	return n;
}

// Writes the bookmark of page k (from 1) of the file: its number and
// the title its page record gives.
static void page_mark(const char *path, int k)
{
	FILE *f = fopen(path, "r");
	char *buf = NULL;
	size_t cap = 0;
	int n = 0;

	while (f && get_line(&buf, &cap, f) > 0) {
		const char *r = buf;
		double v[3];

		if (scan(&r, "page %lf %lf %lf", &v[0], &v[1], &v[2]) == 3 &&
		    ++n == k) {
			char t[LINE];

			r += strspn(r, " ");
			(void)snprintf(t, sizeof t, "%d%s%.*s", k,
				       *r ? " " : "", (int)strcspn(r, "\n"), r);
			printf("[ /Title ");
			ps_string(t, 0);
			printf(" /Page %d /OUT pdfmark\n", k);
		}
	}
	if (f) {
		(void)fclose(f);
	}
	free(buf);
}

// Grows e by the extent of the file at path (pcb_extent).
static void extent_of(const char *path, double e[4], int texts)
{
	FILE *f = fopen(path, "r");

	if (!f) {
		fail(path, "cannot read");
	}
	pcb_extent(f, e, texts);
	(void)fclose(f);
}

// Grows e by the extent of a file, its drawing records alone.
static void extent(const char *path, double e[4])
{
	extent_of(path, e, 0);
}

// A text record of a sheet, kept for the links of the flag after it.
struct span {
	char t[SPAN_LEN];
	double size, x, y;
};

// Writes a link of a box to page n of the PDF, as pdfmark.
static void link(double x0, double y0, double x1, double y1, int n)
{
	printf("[ /Rect [ %.3f %.3f %.3f %.3f ] /Border [ 0 0 0 ] /Page %d "
	       "/View [ /Fit ] /Subtype /Link /ANN pdfmark\n",
	       x0, y0, x1, y1, n);
}

// The spans of the port read so far, of the file drawn.
struct pen {
	struct span sp[SPANS];
	int nsp;
	size_t block; // The blocks for paper begun,
	int on_paper; // and whether one is open,
	int open; // or one of what is drawn at the sheet's size.
};

// The page a span of a port's list links to, other than k: its number,
// or 0.
static int span_page(const struct span *sp, int k)
{
	int to = 0;

	if (sp->t[0] >= '0' && sp->t[0] <= '9') {
		to = (int)strtol(sp->t, NULL, DECIMAL);
	}
	return to != k ? to : 0;
}

// The links of a port of the sheet at at on page k, as schview follows
// its clicks: its circle and name to the first page it lists other than
// k, each number of its list but k to that page; its spans are the text
// records before its flag record (vec(5)), the right of each measured
// in the stroke font.
static void port_links(const struct pen *pn, struct pt at, int k)
{
	const struct span *sp = pn->sp;
	int n = pn->nsp;
	int first = 0;

	for (int i = 1; i < n && !first; i++) {
		first = span_page(&sp[i], k);
	}
	for (int i = 0; i < n; i++) {
		int to = !i ? first : span_page(&sp[i], k);

		if (to) {
			link(sp[i].x, sp[i].y - (LINK_BELOW * sp[i].size),
			     sp[i].x + stroke_width(sp[i].t, sp[i].size),
			     sp[i].y + (LINK_ABOVE * sp[i].size), to);
		}
	}
	if (first && n) {
		double r = sp[0].size / 4;

		link(at.x - r, at.y - r, at.x + r, at.y + r, first);
	}
}

// How a file is drawn: its color, filled or outlined, the capital
// height of its names (0: none), its page (0 all), and whether its
// ports link.
struct look {
	const double *rgb;
	int outline;
	double names;
	int k;
	int links;
	int paper; // Drawn first on white paper: a clear record paints white.
	// Where its blocks for paper go on a sheet (pcb_sheet_place): block
	// i at grow p + at[i], on the paper of the matrix Paper; NULL: where
	// the file has them.
	const double (*at)[2];
	double grow;
	// A drawing's fit on its page, its texts kept upright (NULL none).
	const struct pcb_fit *fit;
};

// Keeps the texts before a flag of a port as its spans, and writes the
// links of the port at its flag.
static void track_port(char *buf, const struct look *lk, struct pen *pn)
{
	int i = pn->nsp < SPANS ? pn->nsp : SPANS - 1;
	const char *r = buf;
	char net[NAME_LEN];
	char kind[KIND_LEN];
	struct pt at = { NAN, NAN };
	int sat = 0;

	if (scan(&r, "text %lf %*f %*d %lf %lf %n", &pn->sp[i].size,
		 &pn->sp[i].x, &pn->sp[i].y, &sat) == 3 &&
	    sat) {
		struct span *q = &pn->sp[i];

		buf[strcspn(buf, "\n")] = 0;
		copy_prefix(q->t, sizeof q->t, buf + sat, strlen(buf + sat));
		pn->nsp += pn->nsp < SPANS;
		return;
	}
	r = buf;
	if (scan(&r, "flag %511s %lf %lf %15s", net, &at.x, &at.y, kind) == 4 &&
	    !strcmp(kind, "port") && lk->links) {
		port_links(pn, at, lk->k);
	}
	pn->nsp = 0;
}

// Whether put_points draws a run of chords of one circle as its arc (a
// board's pages): a round corner or a circle as a curve of the PDF,
// rather than as the many short lines of its record.
static int curves;

// The points of a record, read.
struct pts {
	struct pt *p;
	size_t n, cap;
};

// Reads the points of a line or poly record from s into ps; returns
// the end of its numbers.
static const char *read_points(const char *s, struct pts *ps)
{
	char *end = NULL;

	ps->n = 0;
	for (;;) {
		struct pt q = { NAN, NAN };

		q.x = strtod(s, &end);
		if (end == s) {
			break;
		}
		s = end;
		q.y = strtod(s, &end);
		s = end;
		PUSH(ps->p, ps->n, ps->cap, q);
	}
	return s;
}

static double dist(struct pt a, struct pt b)
{
	return hypot(b.x - a.x, b.y - a.y);
}

// The angle from direction (ux, uy) to (vx, vy), in radians,
// counterclockwise positive.
static double between(double ux, double uy, double vx, double vy)
{
	return atan2((ux * vy) - (uy * vx), (ux * vx) + (uy * vy));
}

// The turn from chord a-b to chord b-c.
static double turn(struct pt a, struct pt b, struct pt c)
{
	return between(b.x - a.x, b.y - a.y, c.x - b.x, c.y - b.y);
}

// The angle about o from a to b.
static double sweep(struct pt o, struct pt a, struct pt b)
{
	return between(a.x - o.x, a.y - o.y, b.x - o.x, b.y - o.y);
}

// The center of the circle through a, b and c; 0 if they are in line.
static int circle_of(struct pt a, struct pt b, struct pt c, struct pt *o)
{
	double bx = b.x - a.x;
	double by = b.y - a.y;
	double cx = c.x - a.x;
	double cy = c.y - a.y;
	double d = 2 * ((bx * cy) - (by * cx));
	double b2 = (bx * bx) + (by * by);
	double c2 = (cx * cx) + (cy * cy);

	if (fabs(d) < 1e-12) {
		return 0;
	}
	o->x = a.x + (((cy * b2) - (by * c2)) / d);
	o->y = a.y + (((bx * c2) - (cx * b2)) / d);
	return 1;
}

#define ARC_TURN 0.53 // The most a chord of an arc turns, in radians,
#define ARC_SAME 0.25 // and its turn and length off the first's, a share.
#define ARC_OFF 2e-4 // The most a point stands off the arc, in units,
#define ARC_OFF_R 2e-3 // and in a share of its radius.
enum { ARC_CHORDS = 3 }; // The fewest chords of an arc.

// The arc from point i of ps: how many chords of one circle follow it,
// each turning alike, at least ARC_CHORDS, with its center and radius
// in o and *r; 0 if none.
static size_t arc_at(const struct pts *ps, size_t i, struct pt *o, double *r)
{
	const struct pt *p = ps->p;
	double len = 0;
	double t0 = 0;
	size_t j = i + 1;
	size_t m = 0;
	int whole = 0;

	if (i + ARC_CHORDS >= ps->n) {
		return 0;
	}
	len = dist(p[i], p[i + 1]);
	t0 = turn(p[i], p[i + 1], p[i + 2]);
	if (!(len > 4 * ARC_OFF) || fabs(t0) > ARC_TURN || fabs(t0) < 1e-6) {
		return 0;
	}
	// The chords as long as the first, each turning as it does.
	while (j + 1 < ps->n &&
	       fabs(dist(p[j], p[j + 1]) - len) <= ARC_SAME * len &&
	       fabs(turn(p[j - 1], p[j], p[j + 1]) - t0) <=
		       ARC_SAME * fabs(t0)) {
		j++;
	}
	if (j - i < ARC_CHORDS) {
		return 0;
	}
	// Through its ends and middle; a whole circle, which ends where it
	// starts, through points a third of the way round apart.
	whole = dist(p[i], p[j]) < len;
	m = (j - i) / (whole ? 3 : 2);
	if (!circle_of(p[i], p[i + m], p[whole ? i + (2 * m) : j], o)) {
		return 0;
	}
	*r = dist(*o, p[i]);
	for (size_t k = i; k <= j; k++) {
		if (fabs(dist(*o, p[k]) - *r) > ARC_OFF + (ARC_OFF_R * *r)) {
			return 0;
		}
	}
	return j - i;
}

// Writes the points ps as a path, with curves each run of chords of an
// arc as the arc.
static void put_pts(const struct pts *ps)
{
	const struct pt *p = ps->p;

	for (size_t i = 0; i < ps->n;) {
		struct pt o = { 0, 0 };
		double r = 0;
		size_t k = 0;

		if (!i) {
			printf(" %.4f %.4f moveto", p[0].x, p[0].y);
		}
		k = curves ? arc_at(ps, i, &o, &r) : 0;
		if (k) {
			double a0 = atan2(p[i].y - o.y, p[i].x - o.x);
			double a = 0;

			for (size_t m = i; m < i + k; m++) {
				a += sweep(o, p[m], p[m + 1]);
			}
			printf(" %.4f %.4f %.4f %.4f %.4f %s", o.x, o.y, r,
			       a0 * HALF_TURN / PI, (a0 + a) * HALF_TURN / PI,
			       a > 0 ? "arc" : "arcn");
			i += k;
		} else if (i + 1 < ps->n) {
			printf(" %.4f %.4f lineto", p[i + 1].x, p[i + 1].y);
			i++;
		} else {
			break;
		}
	}
}

// Writes the points of a line or poly record from s as a path (put_pts);
// returns the end of its numbers.
static const char *put_points(const char *s)
{
	static struct pts ps;
	const char *end = read_points(s, &ps);

	put_pts(&ps);
	return end;
}

// Draws a fault record with a place: a red ring there, its text by it.
static void put_fault(char *buf)
{
	double x = NAN;
	double y = NAN;
	int at = 0;
	const char *r = buf;

	if (scan(&r, "fault %lf %lf %n", &x, &y, &at) == 2 && at > 0) {
		buf[strcspn(buf, "\n")] = 0;
		printf("gsave 1 0 0 setrgbcolor %.3f setlinewidth newpath %.3f "
		       "%.3f %.3f 0 360 arc stroke\n",
		       FAULT_LW, x, y, FAULT_RING);
		strokes(buf + at, FAULT_PT, 0, 0, x + FAULT_RING + 1,
			y - (FAULT_PT / 2));
		printf("grestore\n");
	}
}

// Draws a text record, or a name record's name, its capitals names
// high; or a fault record.
static void put_text(char *buf, double names)
{
	const char *r = buf;

	if (starts(buf, "fault ")) {
		put_fault(buf);
	} else if (starts(buf, "text ")) {
		double size = NAN;
		double angle = NAN;
		double x = NAN;
		double y = NAN;
		int align = 0;
		int at = 0;

		if (scan(&r, "text %lf %lf %d %lf %lf %n", &size, &angle,
			 &align, &x, &y, &at) == TEXT_FIELDS &&
		    at > 0) {
			buf[strcspn(buf, "\n")] = 0;
			strokes(buf + at, size, angle, align, x, y);
		}
	} else if (starts(buf, "name") && names > 0) {
		char name[NAME_LEN];
		double b[4];

		if (scan(&r, "name %511s %lf %lf %lf %lf", name, &b[0], &b[1],
			 &b[2], &b[3]) == NAME_FIELDS &&
		    b[2] - b[0] < NAME_BOX_MOST) {
			printf("gsave 0 setgray\n");
			strokes(name, names, 0, 1, (b[0] + b[2]) / 2,
				((b[1] + b[3]) / 2) - (names / 2));
			printf("grestore\n");
		}
	}
}

// Writes the text record buf of a drawing on a page fitted as f,
// upright on the page (pcb_upright).
static void upright(char *buf, const struct pcb_fit *f)
{
	const char *r = buf;
	double v[TEXT_FIELDS];
	int align = 0;
	int at = 0;

	if (scan(&r, "text %lf %lf %d %lf %lf %n", &v[0], &v[1], &align, &v[3],
		 &v[4], &at) == TEXT_FIELDS &&
	    at > 0) {
		char *t = buf + at;

		t[strcspn(t, "\n")] = 0;
		pcb_upright(v, align, t, f);
		strokes(t, v[0], v[1], align, v[3], v[4]);
	}
}

// Draws a record of a file as lk has it; on a page, the ports link.
static void record(char *buf, const struct look *lk, struct pen *pn)
{
	char *s = buf + strcspn(buf, " \n");
	char *end = NULL;
	const double *rgb = lk->rgb;

	if (lk->k) {
		track_port(buf, lk, pn);
	} else {
		pn->nsp = 0;
	}
	if (lk->fit && starts(buf, "paper")) {
		const char *r = buf;
		double v[3] = { 0, 0, 0 };
		int n = scan(&r, "paper %lf %lf %lf", &v[0], &v[1], &v[2]);

		if (n == 3 && v[0] > 0) {
			// At the sheet's size about (v[1], v[2]) of the board.
			double k =
				PCB_DIM_PT / v[0] / (PCB_MM_PT * lk->fit->grow);

			printf("gsave %.4f %.4f translate %.6f dup scale %.4f "
			       "%.4f translate\n",
			       v[1], v[2], k, -v[1], -v[2]);
			pn->open = 1;
		} else if (n == 1 && lk->at) {
			const double *at = lk->at[pn->block++];

			pn->on_paper = 1;
			pn->open = 1;
			printf("gsave initclip Paper setmatrix %.4f %.4f "
			       "translate %.6f dup scale\n",
			       at[0], at[1], lk->grow);
		} else if (n <= 0 && pn->open) {
			printf("grestore\n");
			pn->on_paper = 0;
			pn->open = 0;
		}
	} else if (starts(buf, "dark") || starts(buf, "ink")) {
		printf("%.3f %.3f %.3f setrgbcolor\n", rgb[0], rgb[1], rgb[2]);
	} else if (starts(buf, "gray")) {
		printf("%.3f setgray\n", MARK_GRAY);
	} else if (starts(buf, "clear")) {
		if (!lk->outline) {
			printf("1 setgray\n");
		}
	} else if (starts(buf, "disk")) {
		double v[3] = { 0, 0, 0 };

		for (int n = 0; n < 3; n++) {
			v[n] = strtod(s, &end);
			s = end;
		}
		printf("newpath %.4f %.4f %.4f 0 360 arc closepath %s\n", v[0],
		       v[1], v[2], lk->outline ? "stroke" : "fill");
	} else if (starts(buf, "line")) {
		double w = strtod(s, &end);

		printf("%.4f setlinewidth newpath",
		       lk->outline ? OUTLINE_W : w);
		put_points(end);
		printf(" stroke\n");
	} else if (starts(buf, "poly")) {
		printf("newpath");
		put_points(s);
		printf(" closepath %s\n", lk->outline ? "stroke" : "fill");
	} else if (lk->fit && !pn->on_paper && starts(buf, "text ")) {
		upright(buf, lk->fit);
	} else {
		put_text(buf, lk->names);
	}
}

// The records of a file: its lines, and how many of them clear.
struct lines {
	char **line;
	size_t n;
	size_t nclear;
};

// Reads the records of page k (from 1) of the file, or all for k 0.
static struct lines read_lines(const char *path, int k)
{
	FILE *f = fopen(path, "r");
	char *buf = malloc(LINE);
	struct lines ls = { NULL, 0, 0 };
	int now = 1;
	int seen = 0;

	if (!f || !buf) {
		fail(path, "cannot read");
	}
	while (fgets(buf, LINE, f)) {
		char **more = NULL;

		if (starts(buf, "page ") && seen++) {
			now++;
		}
		if (k && now != k) {
			continue;
		}
		more = (char **)realloc((void *)ls.line,
					(ls.n + 1) * sizeof *ls.line);
		if (!more) {
			fail(path, "out of memory");
		}
		ls.line = more;
		ls.line[ls.n] = xstrdup(buf);
		if (starts(buf, "clear")) {
			ls.nclear++;
		}
		ls.n++;
	}
	(void)fclose(f);
	free(buf);
	return ls;
}

// The first record from i of ls that starts with what, or the end.
static size_t next_of(const struct lines *ls, size_t i, const char *what)
{
	size_t j = i;

	while (j < ls->n && !starts(ls->line[j], what)) {
		j++;
	}
	return j;
}

// A shape a clip takes off, of record m of a file: a disk (x y r in v),
// a poly (its points at s) or a segment of a line record (x0 y0 x1 y1
// and its width in v); its box, and the set it is in.
struct shape {
	char kind;
	const char *s;
	double v[5];
	double b[4];
	size_t m, set;
};

// What a clip takes off: shapes in sets, the shapes of a set each
// clear of the others' boxes, so the even-odd interior of the box Cbox
// and their outlines, one clip, is Cbox less them all.
struct clip {
	struct shape *sh;
	size_t n, cap, nset;
};

// Takes the shapes of record m, buf, a disk, a poly or each segment of
// a line, into c.
static void add_shapes(struct clip *c, const char *buf, size_t m)
{
	const char *s = buf + strcspn(buf, " \n");
	struct shape h = { 0, s, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0 }, m, 0 };
	char *end = NULL;

	if (starts(buf, "disk")) {
		for (int n = 0; n < 3; n++) {
			h.v[n] = strtod(s, &end);
			s = end;
		}
		h.kind = 'd';
		h.b[0] = h.v[0] - h.v[2];
		h.b[1] = h.v[1] - h.v[2];
		h.b[2] = h.v[0] + h.v[2];
		h.b[3] = h.v[1] + h.v[2];
		PUSH(c->sh, c->n, c->cap, h);
	} else if (starts(buf, "poly")) {
		struct pts ps = { NULL, 0, 0 };

		(void)read_points(s, &ps);
		h.kind = 'p';
		h.b[0] = h.b[1] = NONE_YET;
		h.b[2] = h.b[3] = -NONE_YET;
		for (size_t i = 0; i < ps.n; i++) {
			h.b[0] = fmin(h.b[0], ps.p[i].x);
			h.b[1] = fmin(h.b[1], ps.p[i].y);
			h.b[2] = fmax(h.b[2], ps.p[i].x);
			h.b[3] = fmax(h.b[3], ps.p[i].y);
		}
		free(ps.p);
		if (ps.n) {
			PUSH(c->sh, c->n, c->cap, h);
		}
	} else if (starts(buf, "line")) {
		struct pts ps = { NULL, 0, 0 };
		double w = strtod(s, &end);

		(void)read_points(end, &ps);
		h.kind = 's';
		for (size_t i = 1; i < ps.n && w > 0; i++) {
			struct pt a = ps.p[i - 1];
			struct pt e = ps.p[i];

			h.v[0] = a.x;
			h.v[1] = a.y;
			h.v[2] = e.x;
			h.v[3] = e.y;
			h.v[4] = w;
			h.b[0] = fmin(a.x, e.x) - (w / 2);
			h.b[1] = fmin(a.y, e.y) - (w / 2);
			h.b[2] = fmax(a.x, e.x) + (w / 2);
			h.b[3] = fmax(a.y, e.y) + (w / 2);
			PUSH(c->sh, c->n, c->cap, h);
		}
		free(ps.p);
	}
}

static int by_left(const void *a, const void *b)
{
	const struct shape *p = *(const struct shape *const *)a;
	const struct shape *q = *(const struct shape *const *)b;

	if (p->b[0] != q->b[0]) {
		return p->b[0] < q->b[0] ? -1 : 1;
	}
	return (p->m > q->m) - (p->m < q->m);
}

// The shapes of a set whose boxes reach the sweep yet.
struct reach {
	const struct shape **sh;
	size_t n, cap;
};

// Puts each shape of c in the first set where its box touches none of
// the others' boxes, sweeping them from the left.
static void sort_sets(struct clip *c)
{
	struct shape **by = xmalloc((c->n + 1) * sizeof *by);
	struct reach *sets = NULL;
	size_t nsets = 0;
	size_t cap = 0;

	for (size_t i = 0; i < c->n; i++) {
		by[i] = &c->sh[i];
	}
	qsort((void *)by, c->n, sizeof *by, by_left);
	for (size_t i = 0; i < c->n; i++) {
		struct shape *h = by[i];
		size_t k = 0;

		for (; k < nsets; k++) {
			struct reach *r = &sets[k];
			size_t kept = 0;
			int meet = 0;

			for (size_t q = 0; q < r->n; q++) {
				const struct shape *o = r->sh[q];

				if (o->b[2] < h->b[0]) {
					continue; // Left of all the rest.
				}
				r->sh[kept++] = o;
				meet |= o->b[1] <= h->b[3] &&
					h->b[1] <= o->b[3];
			}
			r->n = kept;
			if (!meet) {
				break;
			}
		}
		if (k == nsets) {
			struct reach none = { NULL, 0, 0 };

			PUSH(sets, nsets, cap, none);
		}
		h->set = k;
		PUSH(sets[k].sh, sets[k].n, sets[k].cap, h);
	}
	for (size_t k = 0; k < nsets; k++) {
		free((void *)sets[k].sh);
	}
	free(sets);
	free((void *)by);
	c->nset = nsets;
}

// The clip of the shapes of the records of ls that clear (all, with
// all set).
static struct clip clip_of(const struct lines *ls, int all)
{
	struct clip c = { NULL, 0, 0, 0 };
	int dark = 1;

	for (size_t m = 0; m < ls->n; m++) {
		if (starts(ls->line[m], "dark")) {
			dark = 1;
		} else if (starts(ls->line[m], "clear")) {
			dark = 0;
		}
		if (all || !dark) {
			add_shapes(&c, ls->line[m], m);
		}
	}
	sort_sets(&c);
	return c;
}

// Writes the points of a poly record from s as a path counterclockwise:
// reversed if they go round the other way.
static void put_ccw(const char *s)
{
	static struct pts ps;
	double area = 0;

	(void)read_points(s, &ps);
	for (size_t i = 0; i < ps.n; i++) {
		struct pt a = ps.p[i];
		struct pt b = ps.p[(i + 1) % ps.n];

		area += (a.x * b.y) - (b.x * a.y);
	}
	for (size_t i = 0; area < 0 && i < ps.n / 2; i++) {
		struct pt t = ps.p[i];

		ps.p[i] = ps.p[ps.n - 1 - i];
		ps.p[ps.n - 1 - i] = t;
	}
	put_pts(&ps);
}

// Writes the outline of shape h, a closed path; with ccw, going round
// counterclockwise.
static void put_shape(const struct shape *h, int ccw)
{
	const double *v = h->v;

	if (h->kind == 'd') {
		printf(" %.4f %.4f moveto %.4f %.4f %.4f 0 360 arc closepath\n",
		       v[0] + v[2], v[1], v[0], v[1], v[2]);
	} else if (h->kind == 'p') {
		if (ccw) {
			put_ccw(h->s);
		} else {
			(void)put_points(h->s);
		}
		printf(" closepath\n");
	} else {
		// A segment's stroke, round at its ends.
		double r = v[4] / 2;
		double len = hypot(v[2] - v[0], v[3] - v[1]);
		double t = atan2(v[3] - v[1], v[2] - v[0]) * HALF_TURN / PI;

		if (!(len > 0)) {
			printf(" %.4f %.4f moveto %.4f %.4f %.4f 0 360 arc "
			       "closepath\n",
			       v[0] + r, v[1], v[0], v[1], r);
			return;
		}
		printf(" %.4f %.4f moveto %.4f %.4f %.4f %.4f %.4f arc "
		       "%.4f %.4f %.4f %.4f %.4f arc closepath\n",
		       v[0] - (r * (v[3] - v[1]) / len),
		       v[1] + (r * (v[2] - v[0]) / len), v[0], v[1], r,
		       t + QUARTER, t + THREE_QUARTERS, v[2], v[3], r,
		       t - QUARTER, t + QUARTER);
	}
}

// Clips off the shapes of c of the records from m on: a clip of the
// even-odd interior of the box Cbox and their outlines for each set.
static void put_clip(const struct clip *c, size_t m)
{
	for (size_t k = 0; k < c->nset; k++) {
		int any = 0;

		for (size_t i = 0; i < c->n; i++) {
			if (c->sh[i].set != k || c->sh[i].m < m) {
				continue;
			}
			if (!any) {
				printf("newpath Cbox\n");
				any = 1;
			}
			put_shape(&c->sh[i], 0);
		}
		if (any) {
			printf("eoclip newpath\n");
		}
	}
}

// Clips to the shapes of c, all of them: their outlines each going
// round counterclockwise, so the nonzero interior is their union.
static void put_union(const struct clip *c)
{
	printf("newpath\n");
	for (size_t i = 0; i < c->n; i++) {
		put_shape(&c->sh[i], 1);
	}
	printf("clip newpath\n");
}

// A run of records, i up to j.
struct run {
	size_t i, j;
};

// Draws the run ru of dark records of ls, clipped off every clear
// record after it, of the clip c.
static void draw_run(const struct lines *ls, struct run ru,
		     const struct clip *c, const struct look *lk,
		     struct pen *pn)
{
	printf("gsave\n");
	put_clip(c, ru.j);
	for (size_t m = ru.i; m < ru.j; m++) {
		record(ls->line[m], lk, pn);
	}
	printf("grestore\n");
}

// Draws a file as lk has it: its page lk->k (from 1), or all of it for
// k 0.  What it clears (vec(5)) erases what it drew before and nothing
// of the other files: each run of its dark records is drawn clipped off
// every clear record after it; drawn first on paper, painted white.
static void draw(const char *path, const struct look *lk)
{
	struct lines ls = read_lines(path, lk->k);
	struct pen pn = { .nsp = 0, .block = 0, .on_paper = 0, .open = 0 };

	printf("%.3f %.3f %.3f setrgbcolor\n", lk->rgb[0], lk->rgb[1],
	       lk->rgb[2]);
	if (lk->outline) {
		printf("%.4f setlinewidth\n", OUTLINE_W);
	}
	if (!ls.nclear || lk->outline || lk->paper) {
		for (size_t i = 0; i < ls.n; i++) {
			record(ls.line[i], lk, &pn);
		}
	} else {
		struct clip c = clip_of(&ls, 0);

		// The box of the clip, about all the page shows.
		printf("gsave clippath pathbbox grestore /Cy1 exch def "
		       "/Cx1 exch def /Cy0 exch def /Cx0 exch def\n"
		       "/Cbox { Cx0 Cy0 moveto Cx1 Cy0 lineto Cx1 Cy1 lineto "
		       "Cx0 Cy1 lineto closepath } def\n");
		for (size_t i = 0, j = 0; i < ls.n; i = j) {
			if (starts(ls.line[i], "clear")) {
				// Its records clip the runs before it.
				j = next_of(&ls, i + 1, "dark");
				continue;
			}
			j = next_of(&ls, i, "clear");
			draw_run(&ls, (struct run){ i, j }, &c, lk, &pn);
		}
		free(c.sh);
	}
	for (size_t i = 0; i < ls.n; i++) {
		free(ls.line[i]);
	}
	free((void *)ls.line);
}

// The parts the files name: by name, their designators and boxes.
struct part {
	char name[NAME_LEN], ref[REF_LEN];
	double b[4];
	int boxed;
};

struct parts {
	struct part *p;
	size_t n;
};

static struct part *part_of(struct parts *ps, const char *name)
{
	struct part *more = NULL;

	for (size_t i = 0; i < ps->n; i++) {
		if (!strcmp(ps->p[i].name, name)) {
			return &ps->p[i];
		}
	}
	more = realloc(ps->p, (ps->n + 1) * sizeof *ps->p);
	if (!more) {
		fail("vecps", "out of memory");
	}
	ps->p = more;
	memset(&ps->p[ps->n], 0, sizeof *ps->p);
	copy_prefix(ps->p[ps->n].name, sizeof ps->p[0].name, name,
		    strlen(name));
	ps->p[ps->n].b[0] = ps->p[ps->n].b[1] = NONE_YET;
	ps->p[ps->n].b[2] = ps->p[ps->n].b[3] = -NONE_YET;
	return &ps->p[ps->n++];
}

// Reads the parts of a file: their brackets (part NAME REF) and boxes.
static void read_parts(struct parts *ps, const char *path)
{
	FILE *f = fopen(path, "r");
	char buf[PARTS_LINE];
	char name[NAME_LEN];
	char ref[REF_LEN];
	double b[4];

	if (!f) {
		fail(path, "cannot read");
	}
	while (fgets(buf, sizeof buf, f)) {
		const char *r = buf;

		if (scan(&r, "part %511s %63s", name, ref) == 2) {
			copy_prefix(part_of(ps, name)->ref, sizeof ref, ref,
				    strlen(ref));
			continue;
		}
		r = buf;
		if (scan(&r, "name %511s %lf %lf %lf %lf", name, &b[0], &b[1],
			 &b[2], &b[3]) == NAME_FIELDS) {
			struct part *p = part_of(ps, name);

			for (int k = 0; k < 4; k++) {
				p->b[k] = k < 2 ? fmin(p->b[k], b[k]) :
						  fmax(p->b[k], b[k]);
			}
			p->boxed = 1;
		}
	}
	(void)fclose(f);
}

// How a label is written: turned angle degrees, its capitals size high
// (in the units of the files), in the gray.
struct label_style {
	double angle, size, gray;
};

// Writes a label: text, its middle at at, as st has it, upright.
static void label(const char *text, struct pt at, struct label_style st)
{
	double a = fmod(st.angle + FULL_TURN, FULL_TURN);
	double size = st.size;
	double r = NAN;

	if (a > QUARTER && a <= THREE_QUARTERS) {
		a -= HALF_TURN; // Upright.
	}
	r = a * PI / HALF_TURN;
	printf("gsave %.3f setgray\n", st.gray);
	strokes(text, size, a, 1, at.x + (size / 2 * sin(r)),
		at.y - (size / 2 * cos(r)));
	printf("grestore\n");
}

static int inside(const double w[4], double x, double y)
{
	return x >= w[0] && x <= w[2] && y >= w[1] && y <= w[3];
}

// The capital height of a label on the page: fitted to what it names
// (fit, in the units of the files), but no smaller than LABEL_LEAST
// points and no larger than LABEL_MOST, so it is read on the page.
static double fitted(double fit, double scale)
{
	return fmin(fmax(fit * scale, LABEL_LEAST), LABEL_MOST) / scale;
}

// A region named on: its window, and its scale on the page.
struct region {
	const double *w;
	double scale;
};

// Names a track of net, its width v[0] and its points v[1] .. v[n-1]:
// along its longest segment, in its middle.
static void name_track(const char *net, const double *v, int n,
		       const struct region *rg)
{
	int best = 1;
	double len = -1;

	for (int k = 1; k + 3 < n; k += 2) {
		double l = hypot(v[k + 2] - v[k], v[k + 3] - v[k + 1]);

		if (l > len) {
			len = l;
			best = k;
		}
	}
	{
		double x = (v[best] + v[best + 2]) / 2;
		double y = (v[best + 1] + v[best + 3]) / 2;
		double size = fitted(v[0] * TRACK_FIT, rg->scale);

		if (inside(rg->w, x, y) && len > stroke_width(net, size)) {
			double a = atan2(v[best + 3] - v[best + 1],
					 v[best + 2] - v[best]) *
				   HALF_TURN / PI;
			struct label_style st = { a, size, NET_GRAY };

			label(net, (struct pt){ x, y }, st);
		}
	}
}

// Names a pad of net, a disk of 3 numbers v or a polygon of n: in its
// middle, along its longer side.
static void name_pad(const char *net, const double *v, int n,
		     const struct region *rg)
{
	double b[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };

	if (n == 3) {
		b[0] = v[0] - v[2];
		b[1] = v[1] - v[2];
		b[2] = v[0] + v[2];
		b[3] = v[1] + v[2];
	}
	for (int k = 0; n != 3 && k + 1 < n; k += 2) {
		b[0] = fmin(b[0], v[k]);
		b[1] = fmin(b[1], v[k + 1]);
		b[2] = fmax(b[2], v[k]);
		b[3] = fmax(b[3], v[k + 1]);
	}
	if (inside(rg->w, (b[0] + b[2]) / 2, (b[1] + b[3]) / 2)) {
		double bw = b[2] - b[0];
		double bh = b[3] - b[1];
		double lo = fmin(bw, bh);
		double hi = fmax(bw, bh);
		double tw = stroke_width(net, 1) + PAD_ROOM;
		struct label_style st = {
			bh > bw ? QUARTER : 0,
			fitted(fmin(lo * PAD_FIT, hi / tw), rg->scale), NET_GRAY
		};

		label(net, (struct pt){ (b[0] + b[2]) / 2, (b[1] + b[3]) / 2 },
		      st);
	}
}

// Takes a record of the brackets of nets and parts: net NAME [class
// CLASS] names the net, part NAME opens a part and part closes it.
// Returns 0 for another record.
static int bracket(const char *buf, char net[NAME_LEN], int *in_part)
{
	if (starts(buf, "net") && (!buf[3] || buf[3] == ' ')) {
		// net NAME [class CLASS]: the name.
		copy_prefix(net, NAME_LEN, buf + (buf[3] ? 4 : 0),
			    buf[3] ? strcspn(buf + 4, " ") : 0);
		return 1;
	}
	if (starts(buf, "part") && (!buf[4] || buf[4] == ' ')) {
		*in_part = buf[4] == ' ';
		return 1;
	}
	return 0;
}

// Names what lies in the window: each part's designator in its box, and
// each net's name along its tracks and in its pads.
static void names_in(const char *path, const struct region *rg)
{
	FILE *f = fopen(path, "r");
	char *buf = malloc(LINE);
	double *v = malloc(NUMBERS * sizeof *v);
	char net[NAME_LEN] = "";
	int in_part = 0;

	if (!f || !buf || !v) {
		fail(path, "cannot read");
	}
	while (fgets(buf, LINE, f)) {
		int n = 0;
		char *s = buf + strcspn(buf, " \n");
		char *end = NULL;

		buf[strcspn(buf, "\n")] = 0;
		if (bracket(buf, net, &in_part) || !*net ||
		    (!starts(buf, "line ") && !starts(buf, "poly ") &&
		     !starts(buf, "disk "))) {
			continue;
		}
		while (n < NUMBERS && (v[n] = strtod(s, &end), end != s)) {
			s = end;
			n++;
		}
		if (starts(buf, "line ") && n >= TRACK_NUMBERS && !in_part) {
			name_track(net, v, n, rg);
		} else if (in_part &&
			   (n >= PAD_NUMBERS || (n == 3 && buf[0] == 'd'))) {
			name_pad(net, v, n, rg);
		}
	}
	(void)fclose(f);
	free(buf);
	free(v);
}

static void usage(void)
{
	(void)fprintf(
		stderr,
		"usage: vecps [-w X0 Y0 X1 Y1 | -r X0 Y0 X1 Y1 | -p PART|GROUP]... "
		"[-n] FILE[=R,G,B[,line]]... > out.ps\n"
		"       vecps -b [-t | -u] [-w X0 Y0 X1 Y1] [-s SHEET] "
		"[-L LIB]... [-f NAME=VALUE]... "
		"FILE[=R,G,B[,line]][:NAME=VALUE]...|real:top|real:bottom"
		"[:NAME=VALUE]... > out.ps\n");
	exit(2);
}

// The options: the window and whether it is given, the names of -n,
// whether a region is rendered, the parts of -p, whether a board's
// layers are drawn a page each, the sheet template, libraries and
// fields of a board's pages, and the first file.
struct opts {
	double win[4];
	int have, names, region, board;
	int turn; // A board turned: 1 always (-t), -1 never (-u), 0 if larger.
	char **want;
	size_t nwant;
	const char *sheet;
	char **lib;
	size_t nlib;
	char **field;
	size_t nfield;
	int a0;
};

// Adds the argument to the list of n, for -p, -L or -f.
static void add_arg(char ***list, size_t *n, char *arg)
{
	char **more = (char **)realloc((void *)*list, (*n + 1) * sizeof **list);

	if (!more) {
		fail("vecps", "out of memory");
	}
	*list = more;
	(*list)[(*n)++] = arg;
}

// Reads the options of argv.
static void read_opts(int argc, char **argv, struct opts *o)
{
	int i = 1;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if ((!strcmp(argv[i], "-w") || !strcmp(argv[i], "-r")) &&
		    i + 4 < argc) {
			o->region = o->region || argv[i][1] == 'r';
			for (int k = 0; k < 4; k++) {
				o->win[k] = strtod(argv[++i], NULL);
			}
			o->have = 1;
		} else if (!strcmp(argv[i], "-p") && i + 1 < argc) {
			char *rest = argv[++i];

			o->region = 1;
			for (char *t = token(&rest, ","); t;
			     t = token(&rest, ",")) {
				add_arg(&o->want, &o->nwant, t);
			}
		} else if (!strcmp(argv[i], "-n")) {
			o->names = 1;
		} else if (!strcmp(argv[i], "-b")) {
			o->board = 1;
		} else if (!strcmp(argv[i], "-t") || !strcmp(argv[i], "-u")) {
			o->turn = argv[i][1] == 't' ? 1 : -1;
		} else if (!strcmp(argv[i], "-s") && i + 1 < argc) {
			o->sheet = argv[++i];
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			add_arg(&o->lib, &o->nlib, argv[++i]);
		} else if (!strcmp(argv[i], "-f") && i + 1 < argc &&
			   strchr(argv[i + 1], '=')) {
			add_arg(&o->field, &o->nfield, argv[++i]);
		} else {
			usage();
		}
	}
	if (i == argc || (o->board && (o->region || o->names)) ||
	    (!o->board && (o->sheet || o->turn || o->nlib))) {
		usage();
	}
	o->a0 = i;
}

// Whether the part is the group or in it: its name the group's, or the
// group's and a dot before more.
static int in_group(const struct part *q, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(q->name, group, n) &&
	       (q->name[n] == '\0' || q->name[n] == '.');
}

// Grows the box b by the parts that want names: the part of that name or
// designator or, with group, every part of the group.  Returns whether
// any did.
static int grow_by(const struct parts *ps, const char *want, int group,
		   double b[4])
{
	int found = 0;

	for (size_t p = 0; p < ps->n; p++) {
		const struct part *q = &ps->p[p];
		int named = group ? in_group(q, want) :
				    !strcmp(q->name, want) ||
					    !strcmp(q->ref, want);

		if (!q->boxed || !named) {
			continue;
		}
		for (int j = 0; j < 4; j++) {
			b[j] = j < 2 ? fmin(b[j], q->b[j]) :
				       fmax(b[j], q->b[j]);
		}
		found = 1;
	}
	return found;
}

// The window of -p: the box of the parts named, a part by its name or
// designator, else a group or page by its path, grown by a fifth of its
// size and 1 unit.
static void parts_window(const struct parts *ps, struct opts *o)
{
	double b[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	double g = NAN;

	for (size_t k = 0; k < o->nwant; k++) {
		if (!grow_by(ps, o->want[k], 0, b) &&
		    !grow_by(ps, o->want[k], 1, b)) {
			fail(o->want[k], "no such part or group");
		}
	}
	g = fmax(b[2] - b[0], b[3] - b[1]) / GROW_SHARE + 1;
	o->win[0] = b[0] - g;
	o->win[1] = b[1] - g;
	o->win[2] = b[2] + g;
	o->win[3] = b[3] + g;
	o->have = 1;
}

// The path of the file of argument k.
static void path_of(char path[PATH_LEN], const char *arg)
{
	copy_prefix(path, PATH_LEN, arg, strcspn(arg, "=:"));
}

// Reads an argument FILE[=R,G,B[,line]][:NAME=VALUE]...: its path, its
// color into rgb if it gives one, whether it is outlined, and its fields
// (after the first colon, or NULL).  Returns whether it gives a color.
static int file_arg(const char *arg, char path[PATH_LEN], double rgb[3],
		    int *outline, const char **fields)
{
	size_t n = strcspn(arg, "=:");
	const char *r = arg[n] == '=' ? arg + n + 1 : NULL;

	copy_prefix(path, PATH_LEN, arg, n);
	*outline = 0;
	if (r && scan(&r, "%lf,%lf,%lf", &rgb[0], &rgb[1], &rgb[2]) != 3) {
		fail(arg, "FILE[=R,G,B[,line]][:NAME=VALUE]...");
	}
	if (r && starts(r, ",line")) {
		*outline = 1;
		r += strlen(",line");
	}
	if (r && *r && *r != ':') {
		fail(arg, "FILE[=R,G,B[,line]][:NAME=VALUE]...");
	}
	r = arg + n + strcspn(arg + n, ":");
	*fields = *r ? r + 1 : NULL;
	return arg[n] == '=';
}

// Draws the files of argv from o->a0 on, as page pg of k (0 all), at
// the scale.
static void draw_files(char **argv, int argc, const struct opts *o,
		       const struct look *page)
{
	for (int k = o->a0; k < argc; k++) {
		char path[PATH_LEN];
		double rgb[3] = { 0, 0, 0 };
		struct look lk = *page;
		const char *fields = NULL;

		(void)file_arg(argv[k], path, rgb, &lk.outline, &fields);
		lk.rgb = rgb;
		lk.names = k == o->a0 ? page->names : 0;
		lk.links = k == o->a0;
		draw(path, &lk);
	}
}

// Stamps page k of the file, if it has fault records, in the upper
// left corner of the window w drawn at scale: FAULTS and their number,
// and under it the text of each fault of no place.
static void fault_stamp(const char *path, int k, const double w[4],
			double scale)
{
	struct lines ls = read_lines(path, k);
	size_t n = 0;

	for (size_t i = 0; i < ls.n; i++) {
		n += starts(ls.line[i], "fault ") ? 1 : 0;
	}
	if (n) {
		int listed = 0;
		double x = w[0] + (STAMP_IN / scale);
		double y = w[3] - (STAMP_IN / scale) - (STAMP_PT / scale);
		char head[NAME_LEN];

		(void)snprintf(head, sizeof head,
			       "FAULTS: %zu, THIS DRAWING IS NOT GOOD", n);
		printf("gsave 1 0 0 setrgbcolor\n");
		strokes(head, STAMP_PT / scale, 0, 0, x, y);
		for (size_t i = 0; i < ls.n && listed < STAMP_LIST; i++) {
			char *t = ls.line[i];

			if (starts(t, "fault - - ")) {
				t[strcspn(t, "\n")] = 0;
				y -= 2 * FAULT_PT / scale;
				strokes(t + strlen("fault - - "),
					FAULT_PT / scale, 0, 0, x, y);
				listed++;
			}
		}
		printf("grestore\n");
	}
	for (size_t i = 0; i < ls.n; i++) {
		free(ls.line[i]);
	}
	free((void *)ls.line);
}

// Names the designators of the parts in the window.
static void name_parts(const struct parts *ps, const struct region *rg)
{
	for (size_t p = 0; p < ps->n; p++) {
		const struct part *q = &ps->p[p];
		double x = (q->b[0] + q->b[2]) / 2;
		double y = (q->b[1] + q->b[3]) / 2;

		if (q->boxed && *q->ref && inside(rg->w, x, y)) {
			double bw = q->b[2] - q->b[0];
			double bh = q->b[3] - q->b[1];
			double tw = (REF_SPACE * stroke_width(q->ref, 1)) +
				    REF_ROOM;
			struct label_style st = {
				bh > REF_TALL * bw ? QUARTER : 0,
				fitted(fmin(fmin(bw, bh) * REF_FIT,
					    fmax(bw, bh) / tw),
				       rg->scale),
				0
			};

			label(q->ref, (struct pt){ x, y }, st);
		}
	}
}

// The default window: the extent of all the files, and the pages of the
// first file and the size of its first, into size.  Returns the pages.
static int whole_window(char **argv, int argc, struct opts *o, double size[2])
{
	char path[PATH_LEN];
	int page = 0;

	path_of(path, argv[o->a0]);
	page = page_of(path, 1, size);
	o->win[0] = o->win[1] = NONE_YET;
	o->win[2] = o->win[3] = -NONE_YET;
	for (int k = o->a0; k < argc; k++) {
		path_of(path, argv[k]);
		extent(path, o->win);
	}
	return page;
}

// KiCad's default color of a layer, by its name, into rgb, darkened to
// read on paper: no brighter than PAPER_LIGHT, by KiCad's weights of
// red, green and blue.  Black for a layer not known.
static void kicad_color(const char *layer, double rgb[3])
{
	static const struct {
		const char *name;
		int r, g, b;
	} t[] = {
		{ "F.Courtyard", 255, 38, 226 },
		{ "B.Courtyard", 38, 233, 255 },
		{ "F.Silkscreen", 242, 237, 161 },
		{ "B.Silkscreen", 232, 178, 167 },
		{ "F.Mask", 216, 100, 255 },
		{ "B.Mask", 2, 255, 238 },
		{ "F.Paste", 180, 160, 154 },
		{ "B.Paste", 0, 194, 194 },
		{ "F.Cu", 200, 52, 52 },
		{ "In1.Cu", 127, 200, 127 },
		{ "In2.Cu", 206, 125, 44 },
		{ "In3.Cu", 79, 203, 203 },
		{ "In4.Cu", 219, 98, 139 },
		{ "B.Cu", 77, 127, 196 },
	};
	double light = 0;

	rgb[0] = rgb[1] = rgb[2] = 0;
	for (size_t i = 0; i < sizeof t / sizeof *t; i++) {
		if (!strcmp(layer, t[i].name)) {
			rgb[0] = t[i].r / RGB_MAX;
			rgb[1] = t[i].g / RGB_MAX;
			rgb[2] = t[i].b / RGB_MAX;
		}
	}
	light = (0.299 * rgb[0]) + (0.587 * rgb[1]) + (0.114 * rgb[2]);
	for (int c = 0; c < 3 && light > PAPER_LIGHT; c++) {
		rgb[c] *= PAPER_LIGHT / light;
	}
}

// The layer a file draws, by its layer record, into name; else its
// path.
static void layer_of(const char *path, char name[LAYER_LEN])
{
	FILE *f = fopen(path, "r");
	char *buf = malloc(LINE);
	int found = 0;

	if (!f || !buf) {
		fail(path, "cannot read");
	}
	while (!found && fgets(buf, LINE, f)) {
		const char *r = buf;

		found = scan(&r, "layer %63s", name) == 1;
	}
	if (!found) {
		copy_prefix(name, LAYER_LEN, path, strlen(path));
	}
	(void)fclose(f);
	free(buf);
}

// A file of a board's pages: its path, layer, color, whether it is
// outlined, and the fields of its page (NAME=VALUE, colon apart; made
// in own, if they are, for the caller to free); or a realistic page,
// real 1 of the top, -1 of the bottom.
struct sheet_file {
	char path[PATH_LEN], layer[LAYER_LEN];
	double rgb[3];
	int outline, real;
	const char *fields;
	char *own;
};

// A page of a board: its template, the files of the outline and the
// holes, and the number of pages; and how every page draws the board
// (pcbsheet.h).
struct board_page {
	struct pcb_sheet sh;
	struct sheet_file *edge, *drill;
	size_t nedge, ndrill, npages;
	struct pcb_fit fit;
};

// The value of the field NAME of -f, the last given; else dflt.
static const char *field_of(const struct opts *o, const char *name,
			    const char *dflt)
{
	size_t n = strlen(name);

	for (size_t i = o->nfield; i-- > 0;) {
		if (!strncmp(o->field[i], name, n) && o->field[i][n] == '=') {
			return o->field[i] + n + 1;
		}
	}
	return dflt;
}

// Draws a record of a template filled (pcb_sheet_fill): a line, a
// poly, clear and dark between a poly and its holes, a text.
static void sheet_record(const char *rec)
{
	const char *r = rec;
	double v[TEXT_FIELDS];
	int align = 0;
	int at = 0;

	if (starts(rec, "line ")) {
		char *end = NULL;
		double w = strtod(rec + strlen("line "), &end);

		printf("%.2f setlinewidth newpath", w);
		put_points(end);
		printf(" stroke\n");
	} else if (starts(rec, "poly ")) {
		printf("newpath");
		put_points(rec + strlen("poly"));
		printf(" closepath fill\n");
	} else if (!strcmp(rec, "clear")) {
		printf("1 setgray\n");
	} else if (!strcmp(rec, "dark")) {
		printf("0 setgray\n");
	} else if (scan(&r, "text %lf %lf %d %lf %lf %n", &v[0], &v[1], &align,
			&v[2], &v[3], &at) == TEXT_FIELDS &&
		   at > 0) {
		strokes(rec + at, v[0], v[1], align, v[2], v[3]);
	}
}

// Draws the template of page pg of file sf, its fields filled; the
// records filled, *nrec of them, for the caller to free.
static char **put_sheet(const struct board_page *bp, const struct opts *o,
			const struct sheet_file *sf, int pg, size_t *nrec)
{
	char page[FIELD_LEN];
	char pages[FIELD_LEN];
	char why[PCB_WHY_LEN];
	const char *base = strrchr(sf->path, '/');
	struct pcb_fields fl = { .own = sf->fields,
				 .field = o->field,
				 .nfield = o->nfield,
				 .lib = o->lib,
				 .nlib = o->nlib,
				 .page = page,
				 .pages = pages,
				 .file = base ? base + 1 : sf->path };
	char **rec = NULL;
	size_t n = 0;

	(void)snprintf(page, sizeof page, "%d", pg);
	(void)snprintf(pages, sizeof pages, "%zu", bp->npages);
	*why = 0;
	rec = pcb_sheet_fill(&bp->sh, &bp->fit, &fl, &n, why);
	if (!rec && *why) {
		fail(o->sheet, why);
	}
	printf("0 setgray\n");
	for (size_t i = 0; i < n; i++) {
		sheet_record(rec[i]);
	}
	*nrec = n;
	return rec;
}

// Writes the caption atop the room: the layer's name in its color, the
// note of the view and scale, and a scale bar at the right.
static void caption(const struct board_page *bp, const struct sheet_file *sf)
{
	double x = bp->sh.room[0];
	double y = bp->sh.room[3] - CAPTION_PT;
	double bar = BAR_MM * PCB_MM_PT * bp->fit.grow;
	char note[NAME_LEN];

	(void)snprintf(note, sizeof note, "seen from the %s, %sscale %s",
		       sf->real < 0 ? "bottom" : "top",
		       bp->fit.turned ? "turned 90 degrees, " : "",
		       bp->fit.ratio);
	printf("%.3f %.3f %.3f setrgbcolor\n", sf->rgb[0], sf->rgb[1],
	       sf->rgb[2]);
	strokes(sf->layer, CAPTION_PT, 0, 0, x, y);
	printf("0 setgray\n");
	strokes(note, NOTE_PT, 0, 0,
		x + stroke_width(sf->layer, CAPTION_PT) + CAPTION_PT, y);
	printf("%.2f setlinewidth newpath %.3f %.3f moveto 0 %.3f rlineto "
	       "%.3f 0 rlineto 0 %.3f rlineto stroke\n",
	       BAR_LW, bp->sh.room[2] - bar, y + TICK_PT, -TICK_PT, bar,
	       TICK_PT);
	strokes("10 mm", NOTE_PT, 0, 2, bp->sh.room[2] - bar - NOTE_PT, y);
}

// Whether a layer is of copper.
static int copper(const char *layer)
{
	size_t n = strlen(layer);

	return n > 3 && !strcmp(layer + n - 3, ".Cu");
}

// Draws the files of fs, each in its color; paper if the first is drawn
// first, on white.
static void draw_set(const struct sheet_file *fs, size_t n, int paper)
{
	for (size_t i = 0; i < n; i++) {
		struct look lk = { fs[i].rgb,	fs[i].outline, 0, 0,   0,
				   paper && !i, NULL,	       1, NULL };

		draw(fs[i].path, &lk);
	}
}

// Draws the drawing of file sf, its blocks for paper laid on the sheet
// of bp filled rec (n of them).
static void put_drawing(const struct board_page *bp,
			const struct sheet_file *sf, char *const *rec, size_t n)
{
	struct pcb_blocks b;
	double board[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
	double(*at)[2] = NULL;
	FILE *f = fopen(sf->path, "r");
	struct look lk = { sf->rgb, sf->outline, 0, 0, 0, 1, NULL, 1, &bp->fit };

	if (!f) {
		fail(sf->path, "cannot read");
	}
	pcb_blocks_read(f, &b);
	(void)fclose(f);
	f = fopen(sf->path, "r");
	if (!f) {
		fail(sf->path, "cannot read");
	}
	pcb_extent_at(f, board, 1, bp->fit.grow);
	(void)fclose(f);
	at = calloc(b.n ? b.n : 1, sizeof *at);
	if (!at) {
		fail("vecps", "out of memory");
	}
	if (!pcb_sheet_place(&bp->sh, &bp->fit, rec, n, board, &b, at)) {
		fail(sf->path, "its notes find no room on the sheet");
	}
	lk.at = (const double(*)[2])at;
	lk.grow = b.h > 0 ? PCB_BLOCK_PT / b.h : 1;
	draw(sf->path, &lk);
	free((void *)at);
	pcb_blocks_free(&b);
}

// The side of a word real:top or real:bottom of a page, alone or before
// its fields (1, -1), and the fields after it into *fields (NULL none);
// 0 for any other word.
static int real_word(const char *arg, const char **fields)
{
	static const char *const side[2] = { "real:top", "real:bottom" };

	for (int i = 0; i < 2; i++) {
		size_t n = strlen(side[i]);

		if (!strncmp(arg, side[i], n) && (!arg[n] || arg[n] == ':')) {
			*fields = arg[n] ? arg + n + 1 : NULL;
			return i ? -1 : 1;
		}
	}
	return 0;
}

// Fields a then b, colon apart (either NULL, none): a new string.
static char *join_fields(const char *a, const char *b)
{
	size_t n = (a ? strlen(a) : 0) + (b ? strlen(b) : 0) + 2;
	char *s = malloc(n);

	if (!s) {
		fail("vecps", "out of memory");
	}
	(void)snprintf(s, n, "%s%s%s", a ? a : "", a && b ? ":" : "",
		       b ? b : "");
	return s;
}

// A net of the zones of a layer and the box of their fills.
struct plane {
	char net[NAME_LEN];
	double b[4];
};

// Grows box b by the points of a record's numbers at s.
static void grow_points(const char *s, double b[4])
{
	char *end = NULL;

	for (;;) {
		double x = strtod(s, &end);
		double y = NAN;

		if (end == s) {
			return;
		}
		s = end;
		y = strtod(s, &end);
		s = end;
		b[0] = fmin(b[0], x);
		b[1] = fmin(b[1], y);
		b[2] = fmax(b[2], x);
		b[3] = fmax(b[3], y);
	}
}

// The middle of box b on the page of a board fitted f: x right, y up.
static void page_middle(const double b[4], const struct pcb_fit *f, double m[2])
{
	double x = (b[0] + b[2]) / 2;
	double y = (b[1] + b[3]) / 2;

	m[0] = f->turned ? -y : x;
	m[1] = f->turned ? x : y;
}

static double box_area(const double b[4])
{
	return (b[2] - b[0]) * (b[3] - b[1]);
}

// Swaps planes a and b.
static void swap_planes(struct plane *a, struct plane *b)
{
	struct plane t = *a;

	*a = *b;
	*b = t;
}

// The planes of the zones of the file at path (vec(5) zone brackets),
// each net once, the box of its dark polys; *n of them, to free.
static struct plane *planes_of(const char *path, size_t *n)
{
	struct lines ls = read_lines(path, 0);
	struct plane *pl = NULL;
	struct plane *in = NULL;
	int dark = 1;

	*n = 0;
	for (size_t i = 0; i < ls.n; i++) {
		const char *r = ls.line[i];
		char net[NAME_LEN];

		if (starts(r, "dark") || starts(r, "clear")) {
			dark = starts(r, "dark");
		}
		if (scan(&r, "zone %511s", net) == 1) {
			size_t k = 0;

			while (k < *n && strcmp(pl[k].net, net)) {
				k++;
			}
			if (k == *n) {
				struct plane *more = (struct plane *)realloc(
					pl, (*n + 1) * sizeof *pl);

				if (!more) {
					fail("vecps", "out of memory");
				}
				pl = more;
				copy_prefix(pl[k].net, NAME_LEN, net,
					    strlen(net));
				pl[k].b[0] = pl[k].b[1] = NONE_YET;
				pl[k].b[2] = pl[k].b[3] = -NONE_YET;
				(*n)++;
			}
			in = &pl[k];
		} else if (starts(r, "end")) {
			in = NULL;
		} else if (in && dark && starts(r, "poly ")) {
			grow_points(r + strlen("poly "), in->b);
		}
		free(ls.line[i]);
	}
	free((void *)ls.line);
	return pl;
}

// Of a and b, the lower on the page (m their middles) is Low (low[]
// set), if either is.
static void lower_low(const double (*m)[2], size_t a, size_t b, int *low)
{
	if (m[a][1] != m[b][1]) {
		low[m[a][1] < m[b][1] ? a : b] = 1;
	}
}

// The fields of the nets of the zones of the file at path beside the
// board fitted f: of the four nets at most whose fills' boxes are the
// largest, from the leftmost on the page, the first half (the larger)
// $NetLeft, the rest $NetRight; of two on a side, or of two nets in
// all, the lower $Net...Low.  A new string, or NULL for no zone.
static char *plane_fields(const char *path, const struct pcb_fit *f)
{
	enum { MOST = 4 };
	size_t n = 0;
	struct plane *pl = planes_of(path, &n);
	char buf[MOST * (NAME_LEN + LAYER_LEN)] = "";
	double m[MOST][2];
	int low[MOST] = { 0 };
	size_t left = 0;

	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			if (box_area(pl[j].b) > box_area(pl[i].b)) {
				swap_planes(&pl[i], &pl[j]);
			}
		}
	}
	n = n < MOST ? n : MOST;
	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			double a[2], b[2];

			page_middle(pl[i].b, f, a);
			page_middle(pl[j].b, f, b);
			if (b[0] < a[0]) {
				swap_planes(&pl[i], &pl[j]);
			}
		}
	}
	for (size_t i = 0; i < n; i++) {
		page_middle(pl[i].b, f, m[i]);
	}
	left = (n + 1) / 2;
	if (n == 2 || left == 2) {
		lower_low((const double(*)[2])m, 0, 1, low);
	}
	if (n == MOST) {
		lower_low((const double(*)[2])m, 2, 3, low);
	}
	for (size_t i = 0; i < n; i++) {
		size_t at = strlen(buf);

		(void)snprintf(buf + at, sizeof buf - at, "%sNet%s%s=%s",
			       i ? ":" : "", i < left ? "Left" : "Right",
			       low[i] ? "Low" : "", pl[i].net);
	}
	free(pl);
	return n ? join_fields(buf, NULL) : NULL;
}

// The board, of the outline's files fs (n of them), into the clip:
// inside the outline by parity, as pcbview's stencil has it (a
// triangle from the first point to each segment of each line record);
// all if the outline has no segment.
static void clip_board(const struct sheet_file *fs, size_t n)
{
	double p0[2] = { NAN, NAN };
	int any = 0;

	printf("newpath\n");
	for (size_t k = 0; k < n; k++) {
		struct lines ls = read_lines(fs[k].path, 0);

		for (size_t i = 0; i < ls.n; i++) {
			const char *s = ls.line[i] + strlen("line ");
			char *end = NULL;
			double a[2] = { NAN, NAN };

			if (!starts(ls.line[i], "line ")) {
				free(ls.line[i]);
				continue;
			}
			(void)strtod(s, &end); // Its width.
			for (s = end;; s = end) {
				double b[2];

				b[0] = strtod(s, &end);
				if (end == s) {
					break;
				}
				b[1] = strtod(end, &end);
				if (isnan(p0[0])) {
					p0[0] = b[0];
					p0[1] = b[1];
				} else if (!isnan(a[0])) {
					printf("%.4f %.4f moveto %.4f %.4f "
					       "lineto %.4f %.4f lineto "
					       "closepath\n",
					       p0[0], p0[1], a[0], a[1], b[0],
					       b[1]);
					any = 1;
				}
				a[0] = b[0];
				a[1] = b[1];
			}
			free(ls.line[i]);
		}
		free((void *)ls.line);
	}
	printf("%snewpath\n", any ? "eoclip " : "");
}

// Clips to the dark records of the file at path (the openings of a
// mask), the union of them.  A clear record (vec(5)) would take away
// from it, which the clip does not.
static void clip_to(const char *path)
{
	struct lines ls = read_lines(path, 0);
	struct clip c;

	if (ls.nclear) {
		fail(path, "a clear record, on a realistic page");
	}
	c = clip_of(&ls, 1);
	put_union(&c);
	free(c.sh);
	for (size_t i = 0; i < ls.n; i++) {
		free(ls.line[i]);
	}
	free((void *)ls.line);
}

// Draws the file of side (1 top, -1 bottom) named by the suffix f
// (mask.vec: topmask.vec), in color c.
static void real_file(int side, const char *f, const double c[3])
{
	char path[PATH_LEN];
	struct look lk = { c, 0, 0, 0, 0, 0, NULL, 1, NULL };

	(void)snprintf(path, sizeof path, "%s%s", side > 0 ? "top" : "bottom",
		       f);
	draw(path, &lk);
}

// Draws side (1 top, -1 bottom) of the board as pcbview's realistic
// view shows it, its layers as at first: cut to the outline and the
// holes of bp, the body under the mask, the body in the openings of
// the mask, the copper in the finish there and under the mask
// elsewhere, and the silkscreen but in the openings; the copper, mask
// and silkscreen of the side from the files of the directory.  Painted
// so, with one clip to the openings: the copper under the mask and the
// silkscreen, the openings over them, the copper in the finish in
// them, the holes white, as the paper.
static void real_side(const struct board_page *bp, int side)
{
	static const double body[3] = { PCB_REAL_BODY };
	static const double mask[3] = { PCB_REAL_MASK };
	static const double finish[3] = { PCB_REAL_FINISH };
	static const double silk[3] = { PCB_REAL_SILK };
	const double a = PCB_REAL_MASK_ALPHA;
	double board[3], cu[3];

	for (int i = 0; i < 3; i++) {
		board[i] = (mask[i] * a) + (body[i] * (1 - a));
		cu[i] = (mask[i] * a) + (finish[i] * (1 - a));
	}
	if (side < 0) {
		// Seen from below: mirrored left for right about the middle
		// of the outline (of the board's window without one).
		double e[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };
		double x = (bp->fit.board[0] + bp->fit.board[2]) / 2;

		for (size_t i = 0; i < bp->nedge; i++) {
			extent(bp->edge[i].path, e);
		}
		if (e[0] <= e[2]) {
			x = (e[0] + e[2]) / 2;
		}
		printf("%.4f 0 translate -1 1 scale %.4f 0 translate\n", x, -x);
	}
	printf("gsave clippath pathbbox grestore /Cy1 exch def "
	       "/Cx1 exch def /Cy0 exch def /Cx0 exch def\n"
	       "/Cbox { Cx0 Cy0 moveto Cx1 Cy0 lineto Cx1 Cy1 lineto "
	       "Cx0 Cy1 lineto closepath } def\n");
	clip_board(bp->edge, bp->nedge);
	printf("%.3f %.3f %.3f setrgbcolor newpath Cbox fill\n", board[0],
	       board[1], board[2]);
	real_file(side, ".vec", cu);
	real_file(side, "silk.vec", silk);
	real_file(side, "mask.vec", body);
	printf("gsave\n");
	clip_to(side > 0 ? "topmask.vec" : "bottommask.vec");
	real_file(side, ".vec", finish);
	printf("grestore\n");
	draw_set(bp->drill, bp->ndrill, 0);
}

// Draws page pg of a board: the template, the caption, and in the room
// below it the layer's file (a drawing's blocks for paper on the
// sheet), the holes on copper and the outline.
static void board_page(const struct board_page *bp, const struct opts *o,
		       const struct sheet_file *sf, int pg)
{
	const double *room = bp->fit.drawn;
	const double *win = bp->fit.win;
	size_t nrec = 0;
	char **rec = NULL;

	printf("%%%%Page: %d %d\n", pg, pg);
	printf("<< /PageSize [ %.0f %.0f ] >> setpagedevice\n", bp->sh.paper[0],
	       bp->sh.paper[1]);
	printf("1 setlinecap 1 setlinejoin\n");
	rec = put_sheet(bp, o, sf, pg, &nrec);
	if (!bp->sh.own_scale) {
		caption(bp, sf);
	}
	if (!strcmp(sf->layer, DRAWING)) {
		printf("/Paper matrix currentmatrix def\n");
	}
	printf("gsave newpath %.3f %.3f %.3f %.3f rectclip\n", room[0], room[1],
	       room[2] - room[0], room[3] - room[1]);
	printf("%.4f %.4f translate %.6f dup scale%s %.4f %.4f translate\n",
	       (room[0] + room[2]) / 2, (room[1] + room[3]) / 2,
	       PCB_MM_PT * bp->fit.grow, bp->fit.turned ? " 90 rotate" : "",
	       -(win[0] + win[2]) / 2, -(win[1] + win[3]) / 2);
	if (sf->real) {
		real_side(bp, sf->real);
	} else if (!strcmp(sf->layer, DRAWING)) {
		put_drawing(bp, sf, rec, nrec);
	} else {
		draw_set(sf, 1, 1);
	}
	for (size_t i = 0; i < nrec; i++) {
		free(rec[i]);
	}
	free((void *)rec);
	if (copper(sf->layer)) {
		draw_set(bp->drill, bp->ndrill, 0);
	}
	if (!sf->real) {
		draw_set(bp->edge, bp->nedge, 0);
	}
	printf("grestore Iflush showpage\n");
}

// Draws a board's layers a page each (-b).
static void board_pages(int argc, char **argv, struct opts *o)
{
	struct board_page bp;
	struct sheet_file *pages = calloc((size_t)argc, sizeof *pages);
	const char *title = field_of(o, "Title", NULL);
	size_t np = 0;

	char drawing[PATH_LEN] = ""; // The drawing's file, if any.

	memset(&bp, 0, sizeof bp);
	pcb_sheet_letter(&bp.sh);
	bp.edge = calloc((size_t)argc, sizeof *bp.edge);
	bp.drill = calloc((size_t)argc, sizeof *bp.drill);
	if (!pages || !bp.edge || !bp.drill) {
		fail("vecps", "out of memory");
	}
	if (o->sheet) {
		const char *why = pcb_sheet_read(o->sheet, &bp.sh);

		if (why) {
			fail(o->sheet, why);
		}
	}
	if (!o->have) {
		o->win[0] = o->win[1] = NONE_YET;
		o->win[2] = o->win[3] = -NONE_YET;
	}
	for (int k = o->a0; k < argc; k++) {
		struct sheet_file sf;
		int given = 0;

		memset(&sf, 0, sizeof sf);
		sf.real = real_word(argv[k], &sf.fields);
		if (sf.real) {
			sf.own = join_fields(
				sf.real > 0 ? "Layer=Realistic:View=top" :
					      "Layer=Realistic:View=bottom",
				sf.fields);
			sf.fields = sf.own;
			(void)snprintf(sf.layer, sizeof sf.layer,
				       "Realistic %s",
				       sf.real > 0 ? "top" : "bottom");
			pages[np++] = sf;
			continue;
		}
		given = file_arg(argv[k], sf.path, sf.rgb, &sf.outline,
				 &sf.fields);

		layer_of(sf.path, sf.layer);
		if (!given) {
			kicad_color(sf.layer, sf.rgb);
		}
		if (!given && !strcmp(sf.layer, "Drill")) {
			sf.rgb[0] = sf.rgb[1] = sf.rgb[2] = 1;
		}
		if (!strcmp(sf.layer, DRAWING)) {
			copy_prefix(drawing, PATH_LEN, sf.path,
				    strlen(sf.path));
		} else if (!o->have) {
			extent_of(sf.path, o->win, 0);
		}
		if (!strcmp(sf.layer, "Edge.Cuts")) {
			bp.edge[bp.nedge++] = sf;
		} else if (!strcmp(sf.layer, "Drill")) {
			bp.drill[bp.ndrill++] = sf;
		} else {
			pages[np++] = sf;
		}
	}
	if (!np) {
		fail("vecps", "no layer to draw a page of");
	}
	bp.npages = np;
	if (*drawing && !o->have) {
		FILE *f = fopen(drawing, "r");

		if (!f) {
			fail(drawing, "cannot read");
		}
		pcb_sheet_fit_drawing(&bp.sh, o->win, f, o->turn, &bp.fit);
		(void)fclose(f);
	} else {
		pcb_sheet_fit(&bp.sh, o->win, o->turn, &bp.fit);
	}
	// An inner layer's nets beside it, from its zones, before the
	// fields of its page.
	for (size_t i = 0; i < np; i++) {
		char *nets = NULL;

		if (copper(pages[i].layer) &&
		    !strncmp(pages[i].layer, "In", 2)) {
			nets = plane_fields(pages[i].path, &bp.fit);
		}
		if (nets) {
			pages[i].own = join_fields(nets, pages[i].fields);
			pages[i].fields = pages[i].own;
			free(nets);
		}
	}
	printf("%%!PS-Adobe-3.0\n%%%%Creator: %s\n"
	       "%%%%BoundingBox: 0 0 %.0f %.0f\n%%%%Pages: %zu\n"
	       "%%%%EndComments\n",
	       CREATOR, bp.sh.paper[0], bp.sh.paper[1], np);
	prolog();
	printf("[ /Creator (%s)", CREATOR);
	if (title) {
		printf(" /Title ");
		ps_string(title, 0);
	}
	printf(" /DOCINFO pdfmark\n");
	for (size_t i = 0; i < np; i++) {
		printf("[ /Title ");
		ps_string(pages[i].layer, 0);
		printf(" /Page %zu /OUT pdfmark\n", i + 1);
	}
	for (size_t i = 0; i < np; i++) {
		board_page(&bp, o, &pages[i], (int)i + 1);
	}
	printf("%%%%EOF\n");
	for (size_t i = 0; i < np; i++) {
		free(pages[i].own);
	}
	pcb_sheet_free(&bp.sh);
	free(bp.edge);
	free(bp.drill);
	free(pages);
}

int main(int argc, char **argv)
{
	struct opts o;
	struct parts ps = { NULL, 0 };
	double size[2] = { LETTER_W, LETTER_H };
	int page = 0;

	memset(&o, 0, sizeof o);
	read_opts(argc, argv, &o);
	if (o.board) {
		curves = 1;
		board_pages(argc, argv, &o);
		free((void *)o.field);
		return 0;
	}
	for (int k = o.a0; o.region && k < argc; k++) {
		char path[PATH_LEN];

		path_of(path, argv[k]);
		read_parts(&ps, path);
	}
	if (o.nwant) {
		parts_window(&ps, &o);
	}
	if (!o.have) {
		page = whole_window(argv, argc, &o, size);
	}
	printf("%%!PS-Adobe-3.0\n%%%%Creator: %s\n"
	       "%%%%BoundingBox: 0 0 %.0f %.0f\n%%%%Pages: %d\n"
	       "%%%%EndComments\n",
	       CREATOR, size[0], size[1], page ? page : 1);
	prolog();
	printf("[ /Creator (%s)", CREATOR);
	if (field_of(&o, "Title", NULL)) {
		printf(" /Title ");
		ps_string(field_of(&o, "Title", NULL), 0);
	}
	printf(" /DOCINFO pdfmark\n");
	for (int pg = 1; pg <= page; pg++) {
		char path[PATH_LEN];

		path_of(path, argv[o.a0]);
		page_mark(path, pg);
	}
	// A sheet is drawn page by page, each at its size and scale 1.
	for (int pg = 1; pg <= (page ? page : 1); pg++) {
		double pw = NAN;
		double ph = NAN;
		double scale;
		struct look lk = { NULL, 0,    0, page ? pg : 0, 0,
				   0,	 NULL, 1, NULL };
		struct region rg = { o.win, 0 };

		if (page) {
			char path[PATH_LEN];

			path_of(path, argv[o.a0]);
			(void)page_of(path, pg, size);
			o.win[0] = o.win[1] = 0;
			o.win[2] = size[0];
			o.win[3] = size[1];
			scale = 1;
		} else {
			scale = fmin(
				(size[0] - PAGE_EDGE) / (o.win[2] - o.win[0]),
				(size[1] - PAGE_EDGE) / (o.win[3] - o.win[1]));
		}
		pw = size[0];
		ph = size[1];
		printf("%%%%Page: %d %d\n", pg, pg);
		printf("<< /PageSize [ %.0f %.0f ] >> setpagedevice\n", pw, ph);
		printf("1 setlinecap 1 setlinejoin\n");
		if (!page) {
			printf("newpath 18 18 %.0f %.0f rectclip\n",
			       pw - PAGE_EDGE, ph - PAGE_EDGE);
		}
		printf("%.4f %.4f translate %.6f dup scale %.4f %.4f "
		       "translate\n",
		       pw / 2, ph / 2, scale, -(o.win[0] + o.win[2]) / 2,
		       -(o.win[1] + o.win[3]) / 2);
		lk.names = o.names ? NAME_PT / scale : 0;
		draw_files(argv, argc, &o, &lk);
		for (int k = o.a0; k < argc; k++) {
			char path[PATH_LEN];

			path_of(path, argv[k]);
			fault_stamp(path, page ? pg : 0, o.win, scale);
		}
		rg.scale = scale;
		for (int k = o.a0; o.region && k < argc; k++) {
			char path[PATH_LEN];

			path_of(path, argv[k]);
			names_in(path, &rg);
		}
		if (o.region) {
			name_parts(&ps, &rg);
		}
		printf("Iflush showpage\n");
	}
	printf("%%%%EOF\n");
	free(ps.p);
	free((void *)o.want);
	free((void *)o.field);
	return 0;
}
