// SPDX-License-Identifier: GPL-3.0-only
// vecps.c -- Draw vector files as pages of PostScript
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: vecps [-w X0 Y0 X1 Y1 | -r X0 Y0 X1 Y1 | -p PART|GROUP]... [-n]
//              FILE[=R,G,B[,line]]... > out.ps
//        vecps -b [-t | -u] [-w X0 Y0 X1 Y1] [-s SHEET] [-f NAME=VALUE]...
//              FILE[=R,G,B[,line]][:NAME=VALUE]... > out.ps
//        (a board's FILE may be real:top, real:bottom or real:both
//        [:NAME=VALUE]...)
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
// the bottom mirrored; real:both both sides on one page if they fit
// there (both_boxes), else a page each.  An inner layer's page names the nets of its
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
#define STROKE_JOIN 5e-5 // Ends of strokes nearer than this are one point.
#define HELV_CAP 0.718 // The capital height of Helvetica, by its size.
#define FAULT_RING 6.0 // A fault's ring, its radius, in points of the
#define FAULT_LW 1.0 // drawing, its line, and the capitals of its text;
#define FAULT_PT 3.0
#define STAMP_PT 14.0 // the stamp of a page with faults, its capitals,
#define STAMP_IN 24.0 // how far in from the corner of the page it stands,
#define STAMP_LIST 40 // and the most faults of no place it lists.
#define VIEW_PT 7.776 // The capitals of a view's name on a page of both
#define VIEW_GAP 7.776 // sides, and its gap to the view.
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
	NAME_FIELDS = 5, // and the fields of a name record.
	BOTH = 2 // A realistic page of both sides (struct sheet_file).
};

// Whether the paths are drawn for a board's pages: thinned, a run of
// chords of an arc as the arc (put_pts), strokes of a text joined
// (strokes); a round corner or a circle a curve of the PDF rather than
// the many short lines of its record.
static int curves;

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
		// On a board's pages a stroke that goes on from where the last
		// ended goes on its path: a round join is a round cap there.
		if (!curves || !j ||
		    fabs(sg[4 * j] - sg[(4 * j) - 2]) > STROKE_JOIN ||
		    fabs(sg[(4 * j) + 1] - sg[(4 * j) - 1]) > STROKE_JOIN) {
			printf(" %.4f %.4f moveto", sg[4 * j], sg[(4 * j) + 1]);
		}
		printf(" %.4f %.4f lineto", sg[(4 * j) + 2], sg[(4 * j) + 3]);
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
	int open; // or one of what is drawn at the sheet's size,
	double size; // its scale about the point at of the board (else 0).
	double at[2];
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
struct clip;

// A run of records, i up to j.
struct run {
	size_t i, j;
};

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
	// The shapes it is drawn in, their union (NULL: all the page).
	const struct clip *in;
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

#define AREA_NONE 1e-6 // A poly of no more area draws nothing, in units^2.
#define BOX_GROW 0.1 // How far a clip's box reaches past what it clips.
#define SET_GAP 0.02 // The least gap between the shapes of a set, in units.
#define NEAR 0.002 // How far a point dropped stands off the path drawn,
#define ARC_OFF 0.006 // and the path off an arc drawn for it, in units.
#define ARC_STEP 1.6 // The most a chord of an arc turns, in radians.
#define ARC_MOST_R 1000.0 // The largest radius of an arc, in units.
enum {
	ARC_CHORDS = 3, // The fewest chords of an arc,
	ARC_MOST = 256, // and the most.
	NEAR_MOST = 64 // The most points dropped in a row.
};

// The distance from point p to segment a-b.
static double to_segment(struct pt p, struct pt a, struct pt b)
{
	double dx = b.x - a.x;
	double dy = b.y - a.y;
	double l2 = (dx * dx) + (dy * dy);
	double t = l2 > 0 ? (((p.x - a.x) * dx) + ((p.y - a.y) * dy)) / l2 : 0;
	struct pt q = { 0, 0 };

	t = t < 0 ? 0 : t > 1 ? 1 : t;
	q.x = a.x + (t * dx);
	q.y = a.y + (t * dy);
	return dist(p, q);
}

// Takes the points of ps into q but those that stand within NEAR of a
// segment between the points kept about them: the same point again,
// or a point on a straight run; the first and the last are kept.
static void thin(const struct pts *ps, struct pts *q)
{
	const struct pt *p = ps->p;

	q->n = 0;
	if (!ps->n) {
		return;
	}
	PUSH(q->p, q->n, q->cap, p[0]);
	for (size_t k = 1; k < ps->n;) {
		struct pt a = q->p[q->n - 1];
		size_t e = k;

		// The farthest point e whose segment from a passes near all
		// the points between.
		while (e + 1 < ps->n && e + 1 - k <= NEAR_MOST) {
			int all = 1;

			for (size_t m = k; m <= e && all; m++) {
				all = to_segment(p[m], a, p[e + 1]) <= NEAR;
			}
			if (!all) {
				break;
			}
			e++;
		}
		PUSH(q->p, q->n, q->cap, p[e]);
		k = e + 1;
	}
}

// Whether the chords of p from i to j, about o, stand within ARC_OFF of
// one arc about it, at their ends and middles, each turning the same
// way by at most ARC_STEP, less than a turn in all; its radius, the
// middle of theirs, into *r.
static int fits(const struct pt *p, size_t i, size_t j, struct pt o, double *r)
{
	double all = 0;
	double lo = dist(o, p[i]);
	double hi = lo;

	for (size_t m = i; m < j; m++) {
		struct pt h = { (p[m].x + p[m + 1].x) / 2,
				(p[m].y + p[m + 1].y) / 2 };
		double s = sweep(o, p[m], p[m + 1]);

		lo = fmin(lo, fmin(dist(o, h), dist(o, p[m + 1])));
		hi = fmax(hi, fmax(dist(o, h), dist(o, p[m + 1])));
		if (hi - lo > 2 * ARC_OFF || !(fabs(s) > 1e-9) ||
		    fabs(s) > ARC_STEP || (m > i && (s > 0) != (all > 0))) {
			return 0;
		}
		all += s;
	}
	*r = (lo + hi) / 2;
	return fabs(all) <= 2 * PI + 1e-6;
}

// The circle through p from i to j: through its ends and middle; a
// whole circle, which ends where it starts, through points a third of
// the way round apart.  Its center into o and radius into *r; 0 if
// none.
static int circle_at(const struct pt *p, size_t i, size_t j, struct pt *o,
		     double *r)
{
	int whole = dist(p[i], p[j]) <= ARC_OFF;
	size_t m = (j - i) / (whole ? 3 : 2);

	if (!circle_of(p[i], p[i + m], p[whole ? i + (2 * m) : j], o)) {
		return 0;
	}
	*r = dist(*o, p[i]);
	return *r <= ARC_MOST_R;
}

// The arc from point i of ps: how many chords after it stand within
// ARC_OFF of one arc (fits, at least ARC_CHORDS), with its center and
// radius in o and *r; 0 if none.
static size_t arc_at(const struct pts *ps, size_t i, struct pt *o, double *r)
{
	const struct pt *p = ps->p;
	size_t best = 0;

	for (size_t j = i + ARC_CHORDS; j < ps->n && j - i <= ARC_MOST; j++) {
		struct pt c = { 0, 0 };
		double cr = 0;

		if (!circle_at(p, i, j, &c, &cr) || !fits(p, i, j, c, &cr)) {
			break;
		}
		best = j - i;
		*o = c;
		*r = cr;
	}
	return best;
}

// Writes the arc about o of radius r from angle a0 through a (radians,
// counterclockwise positive) as curves from the current point, on it
// or by it: a quarter turn at most each, and no line joining it.
static void put_arc(struct pt o, double r, double a0, double a)
{
	int n = (int)ceil(fabs(a) / (PI / 2) - 1e-9);
	double d = 0;
	double k = 0;

	n = n < 1 ? 1 : n;
	d = a / n;
	k = 4.0 / 3.0 * tan(d / 4) * r;
	for (int i = 0; i < n; i++) {
		double s = a0 + (d * i);
		double e = s + d;

		printf(" %.4f %.4f %.4f %.4f %.4f %.4f curveto",
		       o.x + (r * cos(s)) - (k * sin(s)),
		       o.y + (r * sin(s)) + (k * cos(s)),
		       o.x + (r * cos(e)) + (k * sin(e)),
		       o.y + (r * sin(e)) - (k * cos(e)), o.x + (r * cos(e)),
		       o.y + (r * sin(e)));
	}
}

// Writes the points ps as a path; on a board's pages thinned (thin),
// each run of chords of an arc drawn as the arc.
static void put_pts(const struct pts *ps)
{
	static struct pts tp;
	const struct pt *p = ps->p;
	size_t n = ps->n;

	if (curves) {
		thin(ps, &tp);
		ps = &tp;
		p = tp.p;
		n = tp.n;
	}
	for (size_t i = 0; i < n;) {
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
			put_arc(o, r, a0, a);
			i += k;
		} else if (i + 1 < n) {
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

// Writes the points of a line record from s as put_points does, inside
// what is drawn at the sheet's size of pn: each point drawn where the
// file has it.
static void sized_points(const char *s, const struct pen *pn)
{
	static struct pts ps;

	(void)read_points(s, &ps);
	for (size_t i = 0; i < ps.n; i++) {
		ps.p[i].x = pn->at[0] + ((ps.p[i].x - pn->at[0]) / pn->size);
		ps.p[i].y = pn->at[1] + ((ps.p[i].y - pn->at[1]) / pn->size);
	}
	put_pts(&ps);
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
			pn->size = k;
			pn->at[0] = v[1];
			pn->at[1] = v[2];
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
			pn->size = 0;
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
		if (pn->size > 0) {
			// Sized, its points where the file has them.
			sized_points(end, pn);
		} else {
			put_points(end);
		}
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
	struct pts ps; // A poly's points.
};

// What a clip takes off: shapes in sets, the shapes of a set each
// clear of the others, so the even-odd interior of the box Cbox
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
	struct shape h = { 0, s, { 0, 0, 0, 0, 0 }, { 0, 0, 0, 0 },
			   m, 0, { NULL, 0, 0 } };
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
		double area = 0;

		(void)read_points(s, &h.ps);
		h.kind = 'p';
		h.b[0] = h.b[1] = NONE_YET;
		h.b[2] = h.b[3] = -NONE_YET;
		for (size_t i = 0; i < h.ps.n; i++) {
			h.b[0] = fmin(h.b[0], h.ps.p[i].x);
			h.b[1] = fmin(h.b[1], h.ps.p[i].y);
			h.b[2] = fmax(h.b[2], h.ps.p[i].x);
			h.b[3] = fmax(h.b[3], h.ps.p[i].y);
		}
		for (size_t i = 0; i < h.ps.n; i++) {
			struct pt a = h.ps.p[i];
			struct pt b = h.ps.p[(i + 1) % h.ps.n];

			area += (a.x * b.y) - (b.x * a.y);
		}
		// A sliver of no area to see takes nothing off.
		if (fabs(area / 2) > AREA_NONE) {
			PUSH(c->sh, c->n, c->cap, h);
		} else {
			free(h.ps.p);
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

static void free_clip(struct clip *c)
{
	for (size_t i = 0; i < c->n; i++) {
		free(c->sh[i].ps.p);
	}
	free(c->sh);
}

// The core of shape h, its i-th segment (of n into *n), and how far
// around it the shape reaches: a disk its center, a segment of a line
// itself, a poly its edges (reaching nowhere: its inside is between
// them).
static double core(const struct shape *h, size_t i, size_t *n, struct pt *a,
		   struct pt *b)
{
	if (h->kind == 'p') {
		*n = h->ps.n;
		*a = h->ps.p[i];
		*b = h->ps.p[(i + 1) % h->ps.n];
		return 0;
	}
	*n = 1;
	a->x = h->v[0];
	a->y = h->v[1];
	*b = h->kind == 'd' ? *a : (struct pt){ h->v[2], h->v[3] };
	return h->kind == 'd' ? h->v[2] : h->v[4] / 2;
}

// Whether segments a-b and c-d cross (touching, they are near).
static int crossing(struct pt a, struct pt b, struct pt c, struct pt d)
{
	double d1 = ((b.x - a.x) * (c.y - a.y)) - ((b.y - a.y) * (c.x - a.x));
	double d2 = ((b.x - a.x) * (d.y - a.y)) - ((b.y - a.y) * (d.x - a.x));
	double d3 = ((d.x - c.x) * (a.y - c.y)) - ((d.y - c.y) * (a.x - c.x));
	double d4 = ((d.x - c.x) * (b.y - c.y)) - ((d.y - c.y) * (b.x - c.x));

	return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
	       ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

// Whether point q is inside the poly h, by parity.
static int in_poly(struct pt q, const struct shape *h)
{
	int in = 0;

	for (size_t i = 0, j = h->ps.n - 1; i < h->ps.n; j = i++) {
		struct pt a = h->ps.p[i];
		struct pt b = h->ps.p[j];

		if ((a.y > q.y) != (b.y > q.y) &&
		    q.x < a.x + ((q.y - a.y) * (b.x - a.x) / (b.y - a.y))) {
			in = !in;
		}
	}
	return in;
}

// Whether the edges of shapes h and o (core) come within SET_GAP of each
// other, their reach counted.
static int edges_near(const struct shape *h, const struct shape *o)
{
	size_t nh = 1;
	size_t no = 1;
	struct pt a, b, c, d;

	for (size_t i = 0; i < nh; i++) {
		double r = core(h, i, &nh, &a, &b) + SET_GAP;

		for (size_t j = 0; j < no; j++) {
			double q = core(o, j, &no, &c, &d) + r;

			if (fmax(a.x, b.x) + q < fmin(c.x, d.x) ||
			    fmax(c.x, d.x) + q < fmin(a.x, b.x) ||
			    fmax(a.y, b.y) + q < fmin(c.y, d.y) ||
			    fmax(c.y, d.y) + q < fmin(a.y, b.y)) {
				continue; // Their boxes are apart.
			}
			if (crossing(a, b, c, d) ||
			    fmin(fmin(to_segment(a, c, d), to_segment(b, c, d)),
				 fmin(to_segment(c, a, b),
				      to_segment(d, a, b))) <= q) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether shape h is inside the poly o, SET_GAP in from its edges.
static int within(const struct shape *h, const struct shape *o)
{
	size_t n = 1;
	struct pt a, b;

	if (o->kind != 'p' || h->b[0] < o->b[0] || h->b[1] < o->b[1] ||
	    h->b[2] > o->b[2] || h->b[3] > o->b[3] || edges_near(h, o)) {
		return 0;
	}
	(void)core(h, 0, &n, &a, &b);
	return in_poly(a, o);
}

// Whether shapes h and o come within SET_GAP of each other, or may: so
// the outlines drawn for them, off the records by less than half of
// it, may overlap.
static int shapes_meet(const struct shape *h, const struct shape *o)
{
	size_t nh = 1;
	size_t no = 1;
	struct pt a, b, c, d;

	if (!(o->b[0] <= h->b[2] + SET_GAP && h->b[0] <= o->b[2] + SET_GAP &&
	      o->b[1] <= h->b[3] + SET_GAP && h->b[1] <= o->b[3] + SET_GAP)) {
		return 0;
	}
	if (edges_near(h, o)) {
		return 1;
	}
	(void)core(h, 0, &nh, &a, &b);
	(void)core(o, 0, &no, &c, &d);
	return (o->kind == 'p' && in_poly(a, o)) ||
	       (h->kind == 'p' && in_poly(c, h));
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

// Puts each shape of c in the first set where it meets none of the
// others (shapes_meet), sweeping them from the left.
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

				if (o->b[2] + SET_GAP < h->b[0]) {
					continue; // Left of all the rest.
				}
				r->sh[kept++] = o;
				meet = meet || shapes_meet(h, o);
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

// Writes the points of a poly record from s as a path going round as
// turn has it (1 counterclockwise, -1 clockwise): reversed if they go
// round the other way.
static void put_turned(const char *s, int turn)
{
	static struct pts ps;
	double area = 0;

	(void)read_points(s, &ps);
	for (size_t i = 0; i < ps.n; i++) {
		struct pt a = ps.p[i];
		struct pt b = ps.p[(i + 1) % ps.n];

		area += (a.x * b.y) - (b.x * a.y);
	}
	for (size_t i = 0; area * turn < 0 && i < ps.n / 2; i++) {
		struct pt t = ps.p[i];

		ps.p[i] = ps.p[ps.n - 1 - i];
		ps.p[ps.n - 1 - i] = t;
	}
	put_pts(&ps);
}

// Writes the outline of shape h, a closed path, going round as turn has
// it: 1 counterclockwise, -1 clockwise, 0 as the record has it (a disk
// or a segment counterclockwise).
static void put_shape(const struct shape *h, int turn)
{
	const double *v = h->v;
	double u = turn < 0 ? -1 : 1;

	if (h->kind == 'd') {
		printf(" %.4f %.4f moveto", v[0] + v[2], v[1]);
		put_arc((struct pt){ v[0], v[1] }, v[2], 0, u * 2 * PI);
	} else if (h->kind == 'p') {
		if (turn) {
			put_turned(h->s, turn);
		} else {
			(void)put_points(h->s);
		}
	} else {
		// A segment's stroke, round at its ends: from the left of its
		// start round its start, or from the right of it back.
		double r = v[4] / 2;
		double len = hypot(v[2] - v[0], v[3] - v[1]);
		double t = atan2(v[3] - v[1], v[2] - v[0]);
		double n = u * PI / 2;

		if (!(len > 0)) {
			printf(" %.4f %.4f moveto", v[0] + r, v[1]);
			put_arc((struct pt){ v[0], v[1] }, r, 0, u * 2 * PI);
			printf(" closepath\n");
			return;
		}
		printf(" %.4f %.4f moveto", v[0] + (r * cos(t + n)),
		       v[1] + (r * sin(t + n)));
		put_arc((struct pt){ v[0], v[1] }, r, t + n, u * PI);
		printf(" %.4f %.4f lineto", v[2] + (r * cos(t - n)),
		       v[3] + (r * sin(t - n)));
		put_arc((struct pt){ v[2], v[3] }, r, t - n, u * PI);
	}
	printf(" closepath\n");
}

// The boxes of what a run of records draws, x0 y0 x1 y1 each, and of
// them all; known 0 if they are not known (a text, a block for paper).
struct boxes {
	double (*b)[4];
	size_t n, cap;
	double all[4];
	int known;
};

// Whether boxes a and b, x0 y0 x1 y1, meet.
static int box_meets(const double *a, const double *b)
{
	return a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3];
}

// Whether shape h may meet what bx draws (NULL: everything).
static int near_boxes(const struct shape *h, const struct boxes *bx)
{
	if (!bx || !bx->known) {
		return 1;
	}
	if (!box_meets(h->b, bx->all)) {
		return 0;
	}
	for (size_t i = 0; i < bx->n; i++) {
		if (box_meets(h->b, bx->b[i])) {
			return 1;
		}
	}
	return 0;
}

// Clips off the shapes of c of the records from m on that may meet
// what bx draws (near_boxes): a clip of the even-odd interior of a box
// and their outlines for each set, the box that of what bx draws, else
// Cbox.
static void put_clip(const struct clip *c, size_t m, const struct boxes *bx)
{
	for (size_t k = 0; k < c->nset; k++) {
		int any = 0;

		for (size_t i = 0; i < c->n; i++) {
			if (c->sh[i].set != k || c->sh[i].m < m ||
			    !near_boxes(&c->sh[i], bx)) {
				continue;
			}
			if (!any && bx && bx->known && bx->n) {
				// The box of what the run draws, a little grown:
				// the clip needs no more.
				const double *a = bx->all;

				printf("newpath %.4f %.4f moveto %.4f %.4f lineto "
				       "%.4f %.4f lineto %.4f %.4f lineto "
				       "closepath\n",
				       a[0] - BOX_GROW, a[1] - BOX_GROW,
				       a[2] + BOX_GROW, a[1] - BOX_GROW,
				       a[2] + BOX_GROW, a[3] + BOX_GROW,
				       a[0] - BOX_GROW, a[3] + BOX_GROW);
			} else if (!any) {
				printf("newpath Cbox\n");
			}
			any = 1;
			put_shape(&c->sh[i], 0);
		}
		if (any) {
			printf("eoclip newpath\n");
		}
	}
}

// Clips to the shapes of c: their outlines each going round
// counterclockwise, so the nonzero interior is their union.  Returns
// how many; with none, clips nothing.
static size_t put_union(const struct clip *c)
{
	if (c->n) {
		printf("newpath\n");
		for (size_t i = 0; i < c->n; i++) {
			put_shape(&c->sh[i], 1);
		}
		printf("clip newpath\n");
	}
	return c->n;
}

// Starts bx with nothing drawn.
static void no_boxes(struct boxes *bx)
{
	bx->n = 0;
	bx->known = 1;
	bx->all[0] = bx->all[1] = NONE_YET;
	bx->all[2] = bx->all[3] = -NONE_YET;
}

// Adds the box of what record r draws to bx.
static void add_box(struct boxes *bx, const char *r)
{
	static struct pts ps;
	const char *s = r + strcspn(r, " \n");
	char *end = NULL;
	double w = 0;
	double b[4] = { NONE_YET, NONE_YET, -NONE_YET, -NONE_YET };

	if (starts(r, "text") || starts(r, "fault") || starts(r, "name") ||
	    starts(r, "paper")) {
		bx->known = 0;
		return;
	}
	if (starts(r, "disk")) {
		double v[3];

		for (int k = 0; k < 3; k++) {
			v[k] = strtod(s, &end);
			s = end;
		}
		w = 2 * v[2];
		ps.n = 0;
		PUSH(ps.p, ps.n, ps.cap, ((struct pt){ v[0], v[1] }));
	} else if (starts(r, "line")) {
		w = strtod(s, &end);
		(void)read_points(end, &ps);
	} else if (starts(r, "poly")) {
		(void)read_points(s, &ps);
	} else {
		return;
	}
	for (size_t i = 0; i < ps.n; i++) {
		b[0] = fmin(b[0], ps.p[i].x - (w / 2));
		b[1] = fmin(b[1], ps.p[i].y - (w / 2));
		b[2] = fmax(b[2], ps.p[i].x + (w / 2));
		b[3] = fmax(b[3], ps.p[i].y + (w / 2));
	}
	if (b[0] <= b[2]) {
		if (bx->n == bx->cap) {
			bx->cap = bx->cap ? 2 * bx->cap : 16;
			bx->b = xrealloc((void *)bx->b,
					 bx->cap * sizeof *bx->b);
		}
		memcpy(bx->b[bx->n++], b, sizeof b);
		for (int k = 0; k < 2; k++) {
			bx->all[k] = fmin(bx->all[k], b[k]);
			bx->all[k + 2] = fmax(bx->all[k + 2], b[k + 2]);
		}
	}
}

// Whether the records of run ru of ls draw shapes only (disks, lines and
// polys), each its own: then each may be drawn on its own (shaped).
static int shapes_only(const struct lines *ls, struct run ru,
		       const struct look *lk)
{
	static const char *const other[] = { "paper", "gray", "clear", "text",
					     "fault", "name", "flag" };

	for (size_t m = ru.i; m < ru.j && !lk->k; m++) {
		for (size_t k = 0; k < sizeof other / sizeof *other; k++) {
			if (starts(ls->line[m], other[k])) {
				return 0;
			}
		}
	}
	return !lk->k;
}

// Whether point q of poly h is inside poly o, off its edges.
static int deep_in(struct pt q, const struct shape *o)
{
	size_t n = 1;
	struct pt a, b;

	for (size_t i = 0; i < n; i++) {
		(void)core(o, i, &n, &a, &b);
		if (to_segment(q, a, b) <= 1e-9) {
			return 0;
		}
	}
	return in_poly(q, o);
}

// Whether the insides of polys h and o are apart, though their edges
// may touch: no edge crosses, and no corner or middle of an edge of
// either is inside the other.
static int apart(const struct shape *h, const struct shape *o)
{
	size_t nh = 1;
	size_t no = 1;
	struct pt a, b, c, d;

	if (h->kind != 'p' || o->kind != 'p') {
		return 0;
	}
	for (size_t i = 0; i < nh; i++) {
		(void)core(h, i, &nh, &a, &b);
		for (size_t j = 0; j < no; j++) {
			(void)core(o, j, &no, &c, &d);
			if (crossing(a, b, c, d)) {
				return 0;
			}
		}
	}
	for (int k = 0; k < 2; k++) {
		const struct shape *x = k ? o : h;
		const struct shape *y = k ? h : o;
		size_t n = 1;

		for (size_t i = 0; i < n; i++) {
			struct pt mid;

			(void)core(x, i, &n, &a, &b);
			mid.x = (a.x + b.x) / 2;
			mid.y = (a.y + b.y) / 2;
			if (deep_in(a, y) || deep_in(mid, y)) {
				return 0;
			}
		}
	}
	return 1;
}

// Draws record m of ls, a poly, less the clear shapes of c that it holds
// whole (within) and that hold apart from each other (or, polys, touch
// at most, apart; or one holds the other, which takes nothing then),
// as one path, its holes going round against it; 0 if
// some clear shape after j meets it otherwise, and so it is not drawn.
static int holed(const struct lines *ls, size_t m, size_t j,
		 const struct clip *c)
{
	struct clip d = { NULL, 0, 0, 0 };
	const struct shape **in = NULL;
	char *exact = NULL;
	size_t n = 0;
	size_t cap = 0;
	size_t xcap = 0;
	size_t nx = 0;
	int ok = 1;

	add_shapes(&d, ls->line[m], m);
	for (size_t i = 0; ok && d.n && i < c->n; i++) {
		const struct shape *h = &c->sh[i];

		if (h->m < j || !shapes_meet(h, &d.sh[0])) {
			continue;
		}
		ok = within(h, &d.sh[0]);
		for (size_t k = 0; ok && k < n && h; k++) {
			if (within(h, in[k])) {
				h = NULL; // A hole in a hole takes nothing more.
			}
		}
		if (!h) {
			continue;
		}
		PUSH(exact, nx, xcap, 0);
		for (size_t k = 0; ok && k < n; k++) {
			// Holes that touch are drawn as they are, so that the
			// paths drawn cannot overlap.
			if (shapes_meet(h, in[k])) {
				ok = apart(h, in[k]);
				exact[k] = exact[n] = 1;
			}
		}
		PUSH(in, n, cap, h);
	}
	if (ok && d.n) {
		printf("newpath\n");
		put_shape(&d.sh[0], 1);
		for (size_t k = 0; k < n; k++) {
			int was = curves;

			curves = curves && !exact[k];
			put_shape(in[k], -1);
			curves = was;
		}
		printf("fill\n");
	}
	free(exact);
	free((void *)in);
	free_clip(&d);
	return ok && d.n;
}

// Whether a clear shape of c from record j on may meet what record r
// draws.
static int cleared(const char *r, size_t j, const struct clip *c)
{
	struct boxes bx = { NULL, 0, 0, { 0, 0, 0, 0 }, 0 };
	int any = 0;

	no_boxes(&bx);
	add_box(&bx, r);
	for (size_t i = 0; !any && bx.n && i < c->n; i++) {
		any = c->sh[i].m >= j && near_boxes(&c->sh[i], &bx);
	}
	free((void *)bx.b);
	return any;
}

// Draws the run ru of dark records of ls, clipped off every
// clear record after it, of the clip c: of each only the shapes that
// may meet what the run draws.  A run of shapes only is drawn shape by
// shape: as it is if no clear shape meets it, a poly with holes
// (holed), else the rest clipped together (the order of its shapes,
// of one paint, matters not).
static void draw_run(const struct lines *ls, struct run ru,
		     const struct clip *c, const struct look *lk,
		     struct pen *pn)
{
	struct boxes bx = { NULL, 0, 0, { 0, 0, 0, 0 }, 0 };
	int shaped = shapes_only(ls, ru, lk);
	size_t *rest = NULL;
	size_t n = 0;
	size_t cap = 0;

	no_boxes(&bx);
	for (size_t m = ru.i; m < ru.j; m++) {
		add_box(&bx, ls->line[m]);
	}
	printf("gsave\n");
	for (size_t m = ru.i; shaped && m < ru.j; m++) {
		const char *r = ls->line[m];

		if (!cleared(r, ru.j, c)) {
			record(ls->line[m], lk, pn);
		} else if (!starts(r, "poly") || !holed(ls, m, ru.j, c)) {
			PUSH(rest, n, cap, m);
		}
	}
	if (!shaped || n) {
		no_boxes(&bx);
		for (size_t k = 0; shaped && k < n; k++) {
			add_box(&bx, ls->line[rest[k]]);
		}
		for (size_t m = ru.i; !shaped && m < ru.j; m++) {
			add_box(&bx, ls->line[m]);
		}
		printf("gsave\n");
		put_clip(c, ru.j, &bx);
		for (size_t k = 0; shaped && k < n; k++) {
			record(ls->line[rest[k]], lk, pn);
		}
		for (size_t m = ru.i; !shaped && m < ru.j; m++) {
			record(ls->line[m], lk, pn);
		}
		printf("grestore\n");
	}
	printf("grestore\n");
	free(rest);
	free((void *)bx.b);
}

// Draws a file as lk has it, in lk->in if given: its page lk->k (from
// 1), or all of it for k 0.  What it clears (vec(5)) erases what it
// drew before and nothing of the other files: each run of its dark
// records is drawn clipped off every clear record after it (draw_run);
// drawn first on paper, painted white.
static void draw(const char *path, const struct look *lk)
{
	struct lines ls = read_lines(path, lk->k);
	struct pen pn = { .nsp = 0,
			  .block = 0,
			  .on_paper = 0,
			  .open = 0,
			  .size = 0,
			  .at = { 0, 0 } };
	size_t nl = ls.n;

	printf("%.3f %.3f %.3f setrgbcolor\n", lk->rgb[0], lk->rgb[1],
	       lk->rgb[2]);
	if (lk->outline) {
		printf("%.4f setlinewidth\n", OUTLINE_W);
	}
	printf("%s", lk->in ? "gsave\n" : "");
	if (lk->in && !put_union(lk->in)) {
		ls.nclear = ls.n = 0; // It draws nothing inside.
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
		free_clip(&c);
	}
	printf("%s", lk->in ? "grestore\n" : "");
	for (size_t i = 0; i < nl; i++) {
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
		"|real:both"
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
// real 1 of the top, -1 of the bottom, BOTH of both.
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

	(void)snprintf(note, sizeof note, "%s%s%s%sscale %s",
		       sf->real == BOTH ? "" : "seen from the ",
		       sf->real == BOTH ? "" :
		       sf->real < 0	? "bottom" :
					  "top",
		       sf->real == BOTH ? "" : ", ",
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
		struct look lk = { fs[i].rgb,	fs[i].outline, 0, 0,	0,
				   paper && !i, NULL,	       1, NULL, NULL };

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
	struct look lk = { sf->rgb, sf->outline, 0, 0,	      0,
			   1,	    NULL,	 1, &bp->fit, NULL };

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

// The side of a word real:top, real:bottom or real:both of a page,
// alone or before its fields (1, -1, BOTH), and the fields after it
// into *fields (NULL none); 0 for any other word.
static int real_word(const char *arg, const char **fields)
{
	static const char *const side[3] = { "real:top", "real:bottom",
					     "real:both" };
	static const int real[3] = { 1, -1, BOTH };

	for (int i = 0; i < 3; i++) {
		size_t n = strlen(side[i]);

		if (!strncmp(arg, side[i], n) && (!arg[n] || arg[n] == ':')) {
			*fields = arg[n] ? arg + n + 1 : NULL;
			return real[i];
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

// Draws the file of side (1 top, -1 bottom) named by the suffix f
// (mask.vec: topmask.vec), in color c, in the shapes in (NULL: all).
static void real_file(int side, const char *f, const double c[3],
		      const struct clip *in)
{
	char path[PATH_LEN];
	struct look lk = { c, 0, 0, 0, 0, 0, NULL, 1, NULL, in };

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
// them (each run of it in the openings it may meet), the holes white,
// as the paper.
static void real_side(const struct board_page *bp, int side)
{
	static const double body[3] = { PCB_REAL_BODY };
	static const double mask[3] = { PCB_REAL_MASK };
	static const double finish[3] = { PCB_REAL_FINISH };
	static const double silk[3] = { PCB_REAL_SILK };
	const double a = PCB_REAL_MASK_ALPHA;
	const char *opens = side > 0 ? "topmask.vec" : "bottommask.vec";
	double board[3], cu[3];
	struct lines ls;
	struct clip in;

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
	real_file(side, ".vec", cu, NULL);
	real_file(side, "silk.vec", silk, NULL);
	real_file(side, "mask.vec", body, NULL);
	// The openings, the dark records of the mask; a clear record would
	// take away from them, which their union does not.
	ls = read_lines(opens, 0);
	if (ls.nclear) {
		fail(opens, "a clear record, on a realistic page");
	}
	in = clip_of(&ls, 1);
	real_file(side, ".vec", finish, &in);
	free_clip(&in);
	for (size_t i = 0; i < ls.n; i++) {
		free(ls.line[i]);
	}
	free((void *)ls.line);
	draw_set(bp->drill, bp->ndrill, 0);
}

// The boxes (points) of the sides of the board on a realistic page of
// both, the top's then the bottom's, each with its name above it, and
// the box of the board they show (mm) into e: the outline's (the
// board's window without one) at the scale and turn of every page,
// the two side by side or one above the other in the room, whichever
// leaves the wider gaps, even from the room's edges and between them.
// Returns 0 if neither leaves gaps of PCB_BLOCK_GAP, else 1.
static int both_boxes(const struct board_page *bp, double box[2][4],
		      double e[4])
{
	double r[4];
	double k = PCB_MM_PT * bp->fit.grow;
	double w = NAN;
	double h = NAN;
	double uw = NAN;
	double uh = NAN;
	double side[2], stack[2];
	int across = 0;

	e[0] = e[1] = NONE_YET;
	e[2] = e[3] = -NONE_YET;
	for (size_t i = 0; i < bp->nedge; i++) {
		extent(bp->edge[i].path, e);
	}
	if (e[0] > e[2]) {
		memcpy(e, bp->fit.board, 4 * sizeof *e);
	}
	w = (bp->fit.turned ? e[3] - e[1] : e[2] - e[0]) * k;
	h = (bp->fit.turned ? e[2] - e[0] : e[3] - e[1]) * k;
	uw = fmax(w, stroke_width("BOTTOM VIEW", VIEW_PT));
	uh = h + VIEW_GAP + VIEW_PT;
	memcpy(r, bp->sh.room, sizeof r);
	r[3] -= bp->sh.own_scale ? 0 : PCB_CAPTION_H;
	side[0] = (r[2] - r[0] - (2 * uw)) / 3;
	side[1] = (r[3] - r[1] - uh) / 2;
	stack[0] = (r[2] - r[0] - uw) / 2;
	stack[1] = (r[3] - r[1] - (2 * uh)) / 3;
	across = fmin(side[0], side[1]) >= fmin(stack[0], stack[1]);
	if (fmax(fmin(side[0], side[1]), fmin(stack[0], stack[1])) <
	    PCB_BLOCK_GAP) {
		return 0;
	}
	for (int i = 0; i < 2; i++) {
		double x = across ? r[0] + side[0] + (i * (uw + side[0])) :
				    r[0] + stack[0];
		double y = across ? r[1] + side[1] :
				    r[3] - ((i + 1) * (uh + stack[1]));

		box[i][0] = x + ((uw - w) / 2);
		box[i][1] = y;
		box[i][2] = box[i][0] + w;
		box[i][3] = y + h;
	}
	return 1;
}

// Draws both sides of the board on a realistic page (real_side) in
// their boxes (both_boxes), each named above it.
static void real_both(const struct board_page *bp)
{
	double box[2][4], e[4];

	(void)both_boxes(bp, box, e);
	for (int i = 0; i < 2; i++) {
		const double *b = box[i];

		printf("gsave newpath %.3f %.3f %.3f %.3f rectclip\n", b[0],
		       b[1], b[2] - b[0], b[3] - b[1]);
		printf("%.4f %.4f translate %.6f dup scale%s %.4f %.4f "
		       "translate\n",
		       (b[0] + b[2]) / 2, (b[1] + b[3]) / 2,
		       PCB_MM_PT * bp->fit.grow,
		       bp->fit.turned ? " 90 rotate" : "", -(e[0] + e[2]) / 2,
		       -(e[1] + e[3]) / 2);
		real_side(bp, i ? -1 : 1);
		printf("grestore 0 setgray\n");
		strokes(i ? "BOTTOM VIEW" : "TOP VIEW", VIEW_PT, 0, 1,
			(b[0] + b[2]) / 2, b[3] + VIEW_GAP);
	}
}

// Draws the board on page sf in the room: the layer's file (a
// drawing's blocks for paper on the sheet filled rec, n of them), the
// holes on copper and the outline.
static void board_view(const struct board_page *bp, const struct sheet_file *sf,
		       char *const *rec, size_t n)
{
	const double *room = bp->fit.drawn;
	const double *win = bp->fit.win;

	printf("gsave newpath %.3f %.3f %.3f %.3f rectclip\n", room[0], room[1],
	       room[2] - room[0], room[3] - room[1]);
	printf("%.4f %.4f translate %.6f dup scale%s %.4f %.4f translate\n",
	       (room[0] + room[2]) / 2, (room[1] + room[3]) / 2,
	       PCB_MM_PT * bp->fit.grow, bp->fit.turned ? " 90 rotate" : "",
	       -(win[0] + win[2]) / 2, -(win[1] + win[3]) / 2);
	if (sf->real) {
		real_side(bp, sf->real);
	} else if (!strcmp(sf->layer, DRAWING)) {
		put_drawing(bp, sf, rec, n);
	} else {
		draw_set(sf, 1, 1);
	}
	if (copper(sf->layer)) {
		draw_set(bp->drill, bp->ndrill, 0);
	}
	if (!sf->real) {
		draw_set(bp->edge, bp->nedge, 0);
	}
	printf("grestore ");
}

// Draws page pg of a board: the template, the caption, and in the room
// below it the board (board_view), or both its sides (real_both).
static void board_page(const struct board_page *bp, const struct opts *o,
		       const struct sheet_file *sf, int pg)
{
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
	if (sf->real == BOTH) {
		real_both(bp);
	} else {
		board_view(bp, sf, rec, nrec);
	}
	for (size_t i = 0; i < nrec; i++) {
		free(rec[i]);
	}
	free((void *)rec);
	printf("Iflush showpage\n");
}

// The pages, np of them, each realistic page of both sides whose
// sides find no room together on the page of bp (both_boxes) made a
// page of each, the top's then the bottom's, of the same fields;
// returns how many pages there are now (pages has room for them).
static size_t split_both(const struct board_page *bp, struct sheet_file *pages,
			 size_t np)
{
	for (size_t i = 0; i < np; i++) {
		double box[2][4], e[4];
		const char *fields = NULL;
		char *old = NULL;

		if (pages[i].real != BOTH || both_boxes(bp, box, e)) {
			continue;
		}
		memmove(&pages[i + 1], &pages[i], (np - i) * sizeof *pages);
		np++;
		old = pages[i].own;
		fields = old + strlen("Layer=Realistic:View=");
		for (size_t s = 0; s < 2; s++) {
			struct sheet_file *sf = &pages[i + s];

			sf->real = s ? -1 : 1;
			(void)snprintf(sf->layer, sizeof sf->layer,
				       "Realistic %s", s ? "bottom" : "top");
			sf->own =
				join_fields(s ? "Layer=Realistic:View=bottom" :
						"Layer=Realistic:View=top",
					    *fields ? fields + 1 : NULL);
			sf->fields = sf->own;
		}
		free(old);
		i++;
	}
	return np;
}

// Draws a board's layers a page each (-b).
static void board_pages(int argc, char **argv, struct opts *o)
{
	struct board_page bp;
	struct sheet_file *pages = calloc(2 * (size_t)argc, sizeof *pages);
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
		if (sf.real == BOTH) {
			sf.own =
				join_fields("Layer=Realistic:View=", sf.fields);
			sf.fields = sf.own;
			(void)snprintf(sf.layer, sizeof sf.layer, "Realistic");
			pages[np++] = sf;
			continue;
		}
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
	np = split_both(&bp, pages, np);
	bp.npages = np;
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
				   0,	 NULL, 1, NULL,		 NULL };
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
