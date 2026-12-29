// SPDX-License-Identifier: GPL-3.0-only
// vecgl.h -- Vector files on the GPU, and the viewer round them (vgview.c)
// Copyright (c) 2026 Stanford Research Systems, Inc.

// A vec(5) file is read once: a polygon is cut into triangles (by its
// ears), a line, a disk or the strokes of a text into segments that a
// shader shades by their distance (a disk is a segment of no length).  Both go to the GPU in the order of the file, as runs
// of records alike, so a frame is a few calls and zooming or panning
// only changes the matrix.  The viewer round them (vg_start, vg_loop)
// is what schview and pcbview share: the window, the view, the mouse,
// the common keys and commands, the selection (by a click, or by a box
// of a left drag: to the right a window, the parts wholly inside, to the
// left a crossing, the parts it meets; labels aside; Ctrl toggles; with
// no part there, the viewer's items of one kind), the
// stdin of cross-probing, and the notes the user leaves (o) in a file.
// The selection holds parts, and items of the viewer's own (a track, a
// text), as many of each as wanted.

#ifndef VECGL_H
#define VECGL_H

#include <X11/Xlib.h>
#include <stddef.h>
#include <stdio.h>

// A turn and a move of what a part draws: quarter turns counterclockwise
// about the point o, which goes to t; none if all 0.
struct vg_turn {
	int q;
	double o[2], t[2];
};

// A place of a part on a sheet (a place record, vec(5); a part of units
// has one for each): its part, designator, unit ("" none), origin in the
// source's units, turn and mirror, the sides of its text at that turn
// and a quarter more each ("-" for a text placed by the source), and the
// box of its name record; said is 0 if no place record gives them.
struct vg_place_rec {
	int part, rot, mirror, said;
	char ref[64], unit[32], sides[5];
	double x, y, box[4];
	struct vg_turn on; // How a move shows it.
};

// What a board's silkscreen or a sheet draws that the source places by
// itself: a statement (a source record, vec(5)), part -1, FILE:LINE, and
// of a text statement its text, place and rotation there (a words
// record), else text NULL; or the designator of a part on a board (a ref
// record), by its middle, src its ref statement, "-" for none, text
// NULL; or a label of a part on a sheet (a label record), its ref or
// (val set) its val, at place (else -1), src the part's statement, x y
// and just as that has them, text NULL.  And how a move shows it, a
// label's by its own move alone.
struct vg_source {
	int part;
	char *src, *text;
	double x, y;
	int rot, place, val, just;
	struct vg_turn on;
};

// A run: its triangles and segments in the buffers; dark or clear, of a
// zone's fill, the outline of a zone, a via's hole, the part (-1 none),
// the net (-1 none, vg_net), of a text record, of a sheet's frame
// (the records from a page record to its first part or net), gray
// (a mark over the drawing, from a gray record to an ink one), of a
// fault or warning record (its ring and text: VG_FAULT, VG_WARNING),
// and covered (holes covered on the board as made, from a covered
// record to an open one).
enum { VG_FAULT = 1, VG_WARNING = 2 };
struct vg_run {
	int first, count, sfirst, scount;
	int dark, zone, edge, via, part, net, text, frame, gray, fault;
	int covered;
	// The place of its part (index into place), or on a board its
	// statement or designator (index into source); -1 none.
	int piece;
	struct vg_turn on; // How a move shows it (vg_turn_part).
	int lone; // A text of a label a move of its own shows.
	int c0, c1; // Its chunks, from c0 up to c1 (vg_file's chunk).
};

// A chunk of a run, near together, that a view not meeting its box need
// not draw: count corners from the first, of segments if seg, else of
// triangles; the box of what it draws as the file has it, and the
// pixels it reaches past that (of the widest line given in pixels).
struct vg_chunk {
	int first, count, seg;
	float b[4], px;
};

// An element of a part, for picking: the box of what it draws (a body,
// a text, a pad, an outline), and its segments, from s0 to s1; of an
// outline of hairlines on a board (a courtyard), ring is set.
struct vg_elem {
	int part;
	double b[4];
	size_t s0, s1;
	int ring;
	// Its place, as a run's, and how a move shows it (its box b and the
	// points kept off the GPU are as shown).
	int piece;
	struct vg_turn on;
	// A text (size not 0): its record's numbers, its width, whether it
	// is the text of the part (after its place record), not of a pin,
	// and the end of the pin whose record was the last before it.
	double size, angle, x, y, w, pin[2];
	int just, label;
	int source; // Of a label of a sheet, its index into source; else -1.
};

// Spans of a buffer's corners, n of them: each from first, count long.
struct vg_spans {
	int *first, *count;
	size_t n, cap;
};

struct vg_file {
	// The triangles, and the segments: their ends, and their half widths
	// and corners, each corner's; or each segment's once, for its corners
	// to read (pbuf, as the texture ptex).
	unsigned buf, sbuf, hbuf, pbuf, ptex;
	struct vg_run *run;
	struct vg_elem *elem;
	struct vg_chunk *chunk;
	size_t nrun, nelem, ntri, nseg, nchunk;
	double box[4]; // Of all it draws.
	// The same off the GPU, for a box selection: the triangles' points
	// (x y, ntri * 3 of them), and each segment as x0 y0 x1 y1 and its
	// half width (in pixels, as -W, if below 0).
	float *tri, *seg;
	// What its records say of the parts, by part (nabout of them): the
	// designator of its part records, and its field records, a line
	// "KEY TEXT" each; NULL for none.
	char **ref, **about;
	size_t nabout;
	// Its fault records: their number, and the text of those of no
	// place, nfree of them.
	size_t nfault, nfree;
	char **free_fault;
	char *untested; // What of its page is untested, or NULL.
	// The places of its parts, if a sheet's, and its page's number.
	struct vg_place_rec *place;
	size_t nplace;
	int page;
	// The statements (and a board's designators) it draws, and its
	// side: 1 the top (a layer F.*), -1 the bottom (B.*), 0 neither.
	struct vg_source *source;
	size_t nsource;
	int side;
};

struct vg;
struct vg_search;

// An item of the viewer's own in the selection (a track, a net, a
// text): its kind and what it is (the viewer's numbers, a layer and an
// index), what a click on its line of the list of the selection copies
// (a net's name, a source), that line, and what the viewer keeps of it
// (its drawing).
struct vg_item {
	int kind;
	long a, b;
	char *name, *line;
	void *own;
};

// A place of the view: its page (the viewer's page, -1 none) and the
// view, its middle and zoom.
struct vg_place {
	long page;
	double x, y, zoom;
};

// What a viewer gives: its name (the window's class), the ground, its
// help, and how it draws, picks and does its own keys, commands, clicks
// and pointer moves (each returns whether it did something).
struct vg_viewer {
	const char *name;
	double bg[3];
	const char *const *help;
	void (*draw)(struct vg *vg);
	void (*overlay)(struct vg *vg);
	int (*pick)(const struct vg *vg, double x, double y, double tol);
	int (*key)(struct vg *vg, KeySym k);
	int (*command)(struct vg *vg, const char *s);
	int (*click)(struct vg *vg, int x, int y);
	// The ink of the untested line of a part's box, as on a dark and
	// a light ground (NULL: as the box's other lines).
	const double *untested_ink, *untested_ink_light;
	// A click with Shift: the viewer's own item there in or out of
	// the selection, the rest kept, said by vgview if the items
	// changed; 0 for the part there in or out of the selection.
	int (*add_click)(struct vg *vg, int x, int y);
	// A click with Ctrl: the viewer's own item there in or out of the
	// selection (vg_item_add, vg_item_drop), the rest kept; 0 for the
	// part there in or out, if a click there would select the part;
	// 1 when done, said by vgview if the items changed; 2 when done
	// and said by the viewer.
	int (*toggle)(struct vg *vg, int x, int y);
	// A box b of a drag (cross: a crossing) that holds no part takes
	// the viewer's own items of one kind it holds, the first kind of
	// the viewer's order there, into the selection, or with flip in or
	// out of it.
	void (*box)(struct vg *vg, const double b[4], int cross, int flip);
	// A box with Shift alone takes all it holds: box is called with
	// parts there too, and takes the items of every kind.
	int box_mixed;
	// Says item it as a click on it says it (vg_say); in a selection of
	// more than it, vg_report_net says its net "add net NAME".
	void (*tell)(struct vg *vg, const struct vg_item *it);
	// Frees what the viewer keeps of an item (own) as it leaves.
	void (*item_free)(struct vg *vg, struct vg_item *it);
	int (*move)(struct vg *vg, int x, int y);
	void (*reload)(struct vg *vg); // F5: the files again, the view kept.
	// A box selects in the files it shows (all, if NULL): first in
	// those of them first takes (a side of a board), in all if none is
	// there.
	int (*shows)(struct vg *vg, const struct vg_file *f);
	int (*first)(struct vg *vg, const struct vg_file *f);
	// Before c, C or center, the view turns to where the parts selected
	// are, or with none the viewer's own selection (a sheet's page), if
	// NULL nothing.  c centers the box of the parts and of the viewer's
	// own items (a net, a track), as own_box grows it, if not NULL.
	void (*seek)(struct vg *vg);
	void (*own_box)(const struct vg *vg, double b[4]);
	// F fits the view to the box of the selection (as c centers it),
	// grown a quarter of its size a side, but fit_least at least (in
	// units of the drawing, a few mm), within the box Space fits.
	double fit_least;
	// The page shown (a sheet's), or with p 0 or more page p shown
	// as it was, for Esc of a search; NULL for none.
	long (*page)(struct vg *vg, long p);
	// The name of the net of the one item selected (whole, or a track's
	// or a zone's), NULL for none.
	const char *(*net_of)(const struct vg *vg);
	// Whether pixel (px, py) is on a mark of a group of parts (a note's
	// badge), its parts set in in (a flag a part, nparts + 1): a click
	// there selects them, Shift adds them.
	int (*group_at)(struct vg *vg, int px, int py, unsigned char *in);
	// The commands "net NAME" (the selection cleared before) and "add
	// net NAME": the net of the name added to the selection, if not in
	// it; a name of no net adds nothing.  It prints nothing.
	void (*net)(struct vg *vg, const char *name);
	// The window's title is the directory of the first file, not the
	// file (the layers of a board).
	int dir_title;
	// A middle drag measures from the press to the pointer, as it is
	// seen: VG_RULER_MM in mm, mil and inches (a board), VG_RULER_PT in
	// points, mm and inches (a sheet); 0, it pans.
	int ruler;
	// For the file of the selection: what the viewer shows, a line into
	// s of size n ("page N", "view top"); NULL for none.
	void (*where)(const struct vg *vg, char *s, size_t n);
	// What a click at pixel (px, py) would select, said by vg_say as
	// the click says it but nothing selected (a note's under); returns
	// 0 for a part of vgview's pick to say, if any; NULL: that alone.
	int (*under)(struct vg *vg, int px, int py);
	// A move of parts (m): a unit of the source's coordinates in those
	// of the drawing, and the step a place moves by, in such units.
	double move_unit, move_step;
	// How the text e of a part shows as the part is turned by on (not
	// 0 turns): into to, returning 1; 0 (and if NULL) for upright as
	// it is, its middle turned with the part.
	int (*text_turn)(const struct vg_file *f, const struct vg_elem *e,
			 const struct vg_turn *on, struct vg_turn *to);
	// The text statement of item it selected (an index into source of
	// the file, into *f), -1 for none.  NULL: it moves no texts.
	int (*text_of)(struct vg *vg, const struct vg_item *it,
		       struct vg_file **f);
	// The places after the point of a coordinate it prints (3 for a
	// sheet's, 4 for a board's mm).
	int places;
};

enum {
	VG_FIND_LEN = 128, // Room for what a search finds.
	VG_BACK = 64, // The jumps Alt+BackSpace goes back over, the most.
	VG_SHOT_LEN = 4096, // Room for the path of a shot,
	VG_TROUBLE_LEN = 4096, // and for what a reload could not read.
	VG_WORD_LEN = 32, // Room for the word of a record not known.
	VG_FIELD_LEN = 256, // Room for the text of a field searched.
	VG_FILES = 64, // The files kept for centering a part.
	VG_NOTE_LEN = 1024 // Room for the text of a note.
};

struct vg_note;
struct vg_moved;

// A viewer: the view, the window, the files read and the drawing on the
// GPU, and what the viewer round it keeps (user).
struct vg {
	// The view: the point at the center, pixels a unit, the window, the
	// first of the parts selected (-1 none), and the pixels at the top a
	// viewer keeps for itself (a help too tall stands under them).
	double x, y, zoom;
	// The share of the window that fit gives the box, 0.95 unless set.
	double fill;
	// The drawing seen from behind: mirrored left for right about the
	// center of the view (a board from below).
	int flip;
	// The drawing turned counterclockwise on the window by so many
	// quarter turns (0 to 3), after flip (a board's R).
	int turn;
	int w, h, sel, top;
	// A line thinner than a pixel is drawn a pixel wide at full
	// strength, not fainter (a board's outline).
	int solid;
	// Strokes that meet take the brighter of the two, so a joint of
	// light lines on a dark ground shows no seam (a sheet), rather than
	// one laid over the other.
	int brighter;
	// A light view (a sheet's i): white ground, and the boxes and texts
	// over the drawing white and black; the viewer inks the drawing.
	int light;
	// What is untested is not marked: no untested line in a part's
	// box, and the viewer inks nothing for it.
	int untested_off;
	// A line of width 0, or every line of a file read while hair is
	// set, is a hairline: 1.5 pixels at every zoom (an outline, not a
	// thing).
	int hair;
	// What is drawn is fitted to the pixels, so a thin stroke is one
	// crisp row of them, not a smear over two (a sheet): a line a whole
	// number of pixels wide between ends on their grid; a text, if its
	// characters advance 4 pixels or more, each character alike, on a
	// grid of pixels from its text's point, all a whole advance apart
	// with a pixel or more between two.
	int fit;
	void *user;
	// The window (vgview.c): the viewer, the display, whether it is in
	// sRGB, the help shown, a frame due to fit and to draw, a file
	// loading, the path of a shot to take, and the box Space fits.
	const struct vg_viewer *viewer;
	Display *dpy;
	Window win;
	int srgb, help, fresh, redraw, loading;
	// Colors are drawn linear: sRGB is on for the scene, off over it.
	int lin;
	char shot[VG_SHOT_LEN];
	// Why the last reload read nothing, the drawing before it kept; ""
	// once one reads; and the file it could not read.
	char trouble[VG_TROUBLE_LEN];
	const char *trouble_path;
	// Whether no file has been read yet (they were not there at the
	// start), and, while a read fails, the state of the files (as stat
	// tells) at the failure and as last looked at, and when (ms).
	int waiting;
	// A reload asked for while a note's box is open, done once it
	// closes.
	int reload_held;
	unsigned long long stale, seen;
	long long watched;
	// The records of the files read not known (vec(5)), and the word
	// of the first, for vg_unknown.
	size_t unknown;
	char unknown_word[VG_WORD_LEN];
	double fit_box[4];
	// The box Shift+Space and "fit sheet" fit, if has_sheet (a board's
	// sheet), else they fit as Space.
	double sheet_box[4];
	int has_sheet;
	// The parts selected: a flag a part, for nchosen parts, and how
	// many are set; the viewer's own items selected, in the order they
	// came, nitem of them; while the selection is said, whether it is
	// of more than one (vg_report_net).
	unsigned char *chosen;
	size_t nchosen, nsel;
	struct vg_item *item;
	size_t nitem;
	int many;
	// A drag: the button down, whether it moved, the last point and the
	// monitor of the pointer, the point it started at, and whether Shift
	// was down (it adds to the selection) or Ctrl (it toggles).
	int down, moved, lx, ly, mon[4], ax, ay, add, flip_sel;
	// The picture of the drawing while a button is down, without what
	// is drawn over it, larger than the window by a margin mx, my on
	// each side: the framebuffer it is drawn in (multisampled as the
	// window is) and its buffers, the framebuffer of its texture (0
	// none yet), their size, the view's center it was made at, where
	// in the texture its lower left is (it wraps round: a pan moves it
	// and draws only what it uncovers), and whether it holds the
	// drawing as it is.  A drag only pans the view, grows its box or
	// measures, so a frame of it moves the picture.
	unsigned rfbo, rcol, rdep, fbo, tex;
	int tw, th, mx, my, ox, oy;
	double cx, cy;
	int scene_ok;
	// The names of the parts, nets and classes of nets (vecgl.c).
	char **parts, **nets, **classes;
	size_t nparts, nnets;
	// The file being read: its triangles' points, its segments (six
	// corners a segment, each of both ends in sv and of the half width,
	// the corner and the glyph in hc; nsv corners), the file, the state of its
	// records and the open run, the record's box, the element it may
	// join, and whether it is a sheet (has a page).
	float *pt, *sv, *hc;
	size_t npt, capt, nsv, capsv;
	struct vg_file *file;
	struct vg_run state, cur;
	double rb[4];
	// The glyph the segments of a text are of: its origin, the text's
	// point, and the advance from a glyph to the next.
	double glyph[6];
	long open_elem;
	// The numbers of the text read, and of the pin before it, for its
	// element (vg_elem).
	struct vg_elem read;
	// The first segment of the record read, and whether it is a
	// hairline of a board.
	size_t rec_seg;
	int rec_ring;
	int sheet;
	struct vg_file *files[VG_FILES]; // Those read, for centering a part.
	size_t nfiles;
	// The files the viewer shows (set by it), read again for a search.
	const char *const *paths;
	size_t npaths;
	// A search (/): whether it is being typed, what is typed, its
	// matches in order (a part p as p, a net n as -1 - n), the one found
	// (-1 none), the index of the parts and nets (designators, texts),
	// the parts and the net selected and the view before it, and the
	// text found, lit; the viewer's own items before it, once a match
	// took their place (was_items).
	int searching;
	char find[VG_FIND_LEN];
	// What a search that found nothing says ("" none).
	char said[VG_FIND_LEN + VG_WORD_LEN];
	int *match;
	size_t nmatch;
	long found;
	struct vg_search *search;
	unsigned char *before;
	size_t nbefore;
	double was[3]; // The view before it: x, y, zoom; and its page.
	long was_page;
	struct vg_item *was_item;
	size_t nwas_item;
	int was_items;
	// The places before the jumps, the last on top (Alt+BackSpace).
	struct vg_place back[VG_BACK];
	size_t nback;
	struct vg_file find_file;
	// The file of the selection (vg_start), "" none; whether it could
	// not be written, told once; what vg_say said since the last
	// pass of the loop, and its length and room; while quiet, to the
	// file alone; what the file says of the selection, and of what
	// selection (the parts, the net), and the file as last written,
	// its time aside.
	char sel_path[VG_SHOT_LEN];
	int sel_warned, quiet;
	char *saying;
	size_t nsaying, capsaying;
	char *told, *told_key, *kept;
	// The notes (o): their file, "" none; whether it could not be
	// written, told once; the notes as it last said them; the next id.
	// How much of the file is read, and the file as it was then (its
	// device, inode and change time), if it was there; when it was last
	// looked at (ms).
	// The box open (noting): the id of the note it edits (0 a new
	// one), its place (the viewer's where and the point), what it says
	// of the selection, and its text as typed.  A box asked at a pixel
	// (want), opened once the selection is said; the note under the
	// pointer (-1 none), and the pointer (-1 out of the window).
	char note_path[VG_SHOT_LEN];
	// The file of the state of the view ("" none), the text last
	// written to it, and whether a write of it failed (said once).
	char view_path[VG_SHOT_LEN];
	char *view_kept;
	int view_warned;
	int note_warned;
	struct vg_note *notes;
	size_t nnotes;
	long note_next;
	long long note_off, note_mtime[2], note_watched;
	// The lines of the file read, and the last told not a record.
	long note_line, note_told;
	unsigned long long note_dev, note_ino;
	int note_seen;
	int noting, note_want, want_x, want_y, ptr_x, ptr_y;
	long note_edit, note_hover;
	char note_where[VG_FIND_LEN];
	double note_x, note_y;
	char *note_sel;
	char note_text[VG_NOTE_LEN];
	// In the box, the cursor and the mark (its text between them
	// selected), and whether a drag of the left button selects; the
	// time of the last key or click, for the X selections, and the text
	// of PRIMARY and of CLIPBOARD while the window owns them (NULL).
	// The column Up and Down keep (-1 none), while the cursor stays at
	// note_goal_at where they left it.
	size_t note_cur, note_mark;
	long note_goal;
	size_t note_goal_at;
	int note_drag;
	Time xtime;
	char *clip[2];
	// The places of parts that open notes, or the move under way, show
	// moved, nmoved of them; those the move under way (m) carries,
	// ncarry of them (0: none is), from the point carry_a, the pointer
	// now at carry_p (in the source's units), turned carry_q quarters;
	// the page it is of, and whether places off it stay.
	struct vg_moved *moved_as, *carry;
	size_t nmoved, ncarry;
	double carry_a[2], carry_p[2];
	int carry_q, carry_stay;
	long carry_page;
	// What vg_color gives is dimmed: the old place of a part moved.
	int dim;
	// The color vg_color gave last, as GL took it; the triangles and
	// the segments of the runs vg_draw draws at once.
	double ink[4];
	struct vg_spans tris, segs;
	// The line of the box of the part last copied (-1 none), lit till
	// then (ms).
	int info_lit;
	long long info_until;
	// The shaders of the segments: of their corners each with its own
	// data, and (if GL has one) of corners reading their segment's.  The
	// places of corners in their segments, of nplace corners (for the
	// latter), and the most segments it reads from one file.
	struct vg_shader {
		unsigned prog;
		int u_spin, u_view, u_zoom, u_solid, u_brighter, u_fit;
		int a_seg, a_hc, a_txt;
	} sh[2];
	unsigned place;
	size_t nplace, most_read;
	int spin; // The quarter turns a text fitted is drawn turned.
};

// The place the view is at.
struct vg_place vg_here(struct vg *vg);
// A jump from place from (a port, a search kept, a page or a net from
// stdin): from is kept for Alt+BackSpace if the view has moved.
void vg_jumped(struct vg *vg, struct vg_place from);
// Sets up vg: the view at its first, what the viewer keeps user.
void vg_setup(struct vg *vg, void *user);
// Opens the display and the window; returns the index of the first
// file argument.  Before the files, -s FILE names the file of the
// selection, - none; else it is the first file's path and ".sel"; -n
// FILE the file of the notes, the same way, ".notes", read at once.  The
// loop writes it whenever it would say other than it does: a line
// "time" (UTC), the viewer's where, then what the selection said on
// stdout (vg_say), or with that stale the selection said anew (the
// parts and the items), or "none"; to a file beside it, then renamed.
int vg_start(struct vg *vg, int argc, char **argv, const struct vg_viewer *v);
// Frees what f holds, on the GPU and off it, and empties it.
void vg_free(struct vg *vg, struct vg_file *f);
// Reads a vec stream into f; a disk of radius via or less is a via's
// hole.
void vg_load_stream(struct vg *vg, struct vg_file *f, FILE *in, double via);
// The name of the layer a file draws, from its layer record (before any
// drawing, vec(5)), into name; "" if it has none.
void vg_layer(const char *path, char *name, size_t size);
// The same, of the stream in, read from where it is.
void vg_layer_stream(FILE *in, char *name, size_t size);
// A point of the drawing.
struct vg_point {
	double x, y;
};
// The point of the drawing at the pixel (px, py) of the window.
struct vg_point vg_point_at(const struct vg *vg, int px, int py);
// Fits the box into the window, unless the viewer set the view (x, y,
// zoom; fresh 0), and runs the viewer; files waited for are fitted
// alike when they come.
void vg_loop(struct vg *vg, const double box[4]);
// Fits the view to box, which Space fits from then on (a new page).
void vg_fit(struct vg *vg, const double box[4]);
// Makes box the one Space fits from then on, the view as it is (a
// reload).
void vg_box(struct vg *vg, const double box[4]);
// The point p as the turn shows it, and back, into r.
void vg_turned(const struct vg_turn *on, const double p[2], double r[2]);
void vg_unturned(const struct vg_turn *on, const double p[2], double r[2]);
// Whether the turn moves anything.
int vg_turns(const struct vg_turn *on);
int vg_same_turn(const struct vg_turn *a, const struct vg_turn *b);
// Shows what part (-1 none) draws in f at place piece (-1: of none), or
// its statement or designator piece (index into source), by the turn on
// from where the file has it: its runs, its elements' boxes and the
// points off the GPU, so it is picked where it shows.
void vg_turn_part(const struct vg *vg, struct vg_file *f, int part, int piece,
		  const struct vg_turn *on);
// The shift of label k of f (a label source) as it shows from where the
// file has it, its box's middle, into d.
void vg_label_shift(const struct vg_file *f, int k, double d[2]);
// Draws the runs of f that want takes, each in the color each sets; one
// moved at its old place, dimmed, and at the new over the others.  each
// sets the color by vg_color; any other state it sets is to be of the
// run's polarity (dark) alone, as runs alike in it and colored alike
// may be drawn at once.
void vg_draw(struct vg *vg, const struct vg_file *f,
	     int (*want)(const struct vg *vg, const struct vg_run *),
	     void (*each)(struct vg *vg, const struct vg_run *));
// The same of the runs of f from r0 up to r1 alone.
void vg_draw_runs(struct vg *vg, const struct vg_file *f, size_t r0, size_t r1,
		  int (*want)(const struct vg *vg, const struct vg_run *),
		  void (*each)(struct vg *vg, const struct vg_run *));
// The part of the element of f under (x, y), the smallest, or else of
// the nearest within tol, if it scores less than *area: it becomes *best
// and its score *area (its area, or for one near a far larger number by
// its distance).  An element is under the point in its box, but a
// closed ring (a courtyard) inside its outline, and near it within tol
// of its outline; its area is what the outline holds.  With of, only
// the parts p of of[p] count.
void vg_pick(const struct vg_file *f, double x, double y, double tol,
	     const unsigned char *of, int *best, double *area);
// Grows box[p], for each part p, by what the part draws in f, its texts
// (labels) aside.
void vg_drawn_boxes(const struct vg_file *f, double (*box)[4]);
// Grows box b by what the dark runs of net n draw in f (n -1: those of
// no net).
void vg_net_box(const struct vg_file *f, int n, double b[4]);
// What statement or designator k (index into source) draws in f: box b
// grown by it, and how far the point p is from its strokes, 0 on one.
void vg_source_box(const struct vg_file *f, int k, double b[4]);
double vg_source_dist(const struct vg_file *f, int k, const double p[2]);
// Sets hit[p] for each part p of which anything f draws, its texts
// aside, touches box b; a width in pixels is px units a pixel.
void vg_touching(const struct vg_file *f, const double b[4], double px,
		 unsigned char *hit);
// Whether the segment from a to c, hw wide each side, is in box b: wholly
// inside it, or with cross touching it.
int vg_seg_in(const double a[2], const double c[2], double hw,
	      const double b[4], int cross);
// The distance of the point p from the segment from a to c.
double vg_seg_dist(const double p[2], const double a[2], const double c[2]);
// The straight segment of the path of n points xy (x y each) nearest
// the point p, from its point k to point k + 1 (k from 0), of two
// within tie as near the first; -1 for none (fewer than two points).
long vg_seg_near(const double *xy, size_t n, const double p[2], double tie);
// Whether box o is in box b: wholly inside it, or with cross touching it.
int vg_box_in(const double o[4], const double b[4], int cross);
// What the files read say of the part: the first designator and the
// first fields, "KEY TEXT" lines, any file gives (NULL for none).
void vg_about(const struct vg *vg, int part, const char **ref,
	      const char **fields);
// Sets the path of the file of the view: the notes' file's, its .notes
// (if it has it) made .view; "" with no notes.
void vg_view_path(struct vg *vg);
// Writes t, taken, to the file of the view if it is not what was last
// written there: whole to a file beside it, then renamed to it.  A
// write that fails is said once.
void vg_view_write(struct vg *vg, char *t);
// Whether the files read say something of the part is untested (a
// field untested).
int vg_untested(const struct vg *vg, int part);
// Whether the note (o) under the pointer names the part (-1 none) or
// else the net in what it says of the selection: its select and add
// lines, its net and add net lines.
int vg_note_names(struct vg *vg, int part, int net);
// What the note (o) under the pointer says of the selection, its SEL
// (its lines joined by " ; ", after a first word); NULL for none.
const char *vg_note_sel(const struct vg *vg);
// Whether the note (o) under the pointer says of the selection a line
// of word and name ("text", "FILE:LINE TEXT").
int vg_note_says(const struct vg *vg, const char *word, const char *name);
// Whether the part is selected.
int vg_selected(const struct vg *vg, int part);
// Selects the part alone, the viewer's items cleared; -1 clears the
// selection.
void vg_select(struct vg *vg, int part);
// Makes the shader of the segments (in a context of OpenGL).
void vg_init(struct vg *vg);
// The box of the elements of a part in all the files read (empty, its
// right left of its left, for none).
void vg_part_box(struct vg *vg, int part, double b[4]);
// The index of the part of the name, added if new; its name.
int vg_part(struct vg *vg, const char *s);
const char *vg_part_name(struct vg *vg, int i);
// The index of the net of the name, from its net records, added if new;
// its name.
int vg_net(struct vg *vg, const char *s);
const char *vg_net_name(struct vg *vg, int i);
// The index of the net of a net record, s the text after "net ": NAME
// [class CLASS], its class kept; cuts s at its name.  The class of a
// net, or NULL for none.
int vg_net_record(struct vg *vg, char *s);
// The index of the net of the name, -1 for none (none added).
int vg_net_find(const struct vg *vg, const char *s);
// Prints the net selected here for the other viewer, "net NAME", on
// stdout, or while a selection of more than one is said "add net NAME";
// nothing for a name "".
void vg_report_net(struct vg *vg, const char *name);
// The index of the item of the kind and numbers selected, -1 none.
long vg_item_find(const struct vg *vg, int kind, long a, long b);
// Adds an item to the selection: name and line copied, own the
// viewer's (item_free frees it).
void vg_item_add(struct vg *vg, int kind, long a, long b, const char *name,
		 const char *line, void *own);
// Takes item i out of the selection; all of them.
void vg_item_drop(struct vg *vg, size_t i);
void vg_items_clear(struct vg *vg);
// Whether the selection is one item of the viewer's own alone, no part.
int vg_alone(const struct vg *vg);
// Prints what is selected on stdout, as printf, and keeps it for the
// file of the selection (vg_start); while vg->quiet, keeps it alone.
void vg_say(struct vg *vg, const char *fmt, ...);
// Prints the part selected alone for the other viewer, "select NAME".
void vg_report_part(struct vg *vg);
const char *vg_net_class(struct vg *vg, int i);
// Sets the color, in sRGB and opacity; the frame blends in linear light.
void vg_color(struct vg *vg, const double c[3], double a);
// The color of the ground of a box over the drawing, of opacity a, and
// of its text: black and white, or in a light view white and black.
void vg_box_ground(const struct vg *vg, double a);
void vg_box_text(const struct vg *vg);
// The text the viewers write over the drawing, in pixels: in the stroke
// font (stroke.h), fitted to the pixels as a sheet's text, whatever the
// zoom: its capitals VG_CAP high (14 pixels, fitted; its characters
// advance 12 whole ones, so a text is as wide as stroke_width says),
// its pen VG_PEN of them wide (a pixel).
#define VG_CAP 14.4
// The units of the drawing, for the ruler (struct vg_viewer).
enum { VG_RULER_MM = 1, VG_RULER_PT };
#define VG_PEN 0.11
// Draws text in the stroke font from pixel (x, y) of the window, the
// left end of its baseline, in the color of glColor.
void vg_stroke(struct vg *vg, double x, double y, const char *s);
// Draws text in the stroke font in a box (vg_box_ground) in the upper
// right corner of the window, a line at each newline.
void vg_corner(struct vg *vg, const char *s);
// Reads the file at path whole, for a reload (or with vg->waiting set,
// the first read), into a stream of its text from memory (*in, its
// bytes *buf, to free after closing it); returns 1, or 0 with why it
// cannot (missing, unreadable, empty, ending mid-line) in vg->trouble
// and on stderr.  While it fails, the window looks at the files every
// second and reads them anew (viewer->reload) once they have changed
// and keep still.
int vg_snapshot(struct vg *vg, const char *path, FILE **in, char **buf);
// Says why (of the file at path) in vg->trouble and on stderr, as
// vg_snapshot says a failure, the files read anew once they change.
void vg_trouble(struct vg *vg, const char *path, const char *why);
// Says on stderr, once for the file at path, how many of its records
// vg_load_stream did not know and passed over, and forgets them.
void vg_unknown(struct vg *vg, const char *path);

#endif
