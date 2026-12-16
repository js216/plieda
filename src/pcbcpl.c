// SPDX-License-Identifier: GPL-3.0-only
// pcbcpl.c -- Write the placement list of a board for assembly
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbcpl [-L LIB]... board.pcb > cpl.csv
//
// Reads the source (pcb(5)), its netlist and footprints, and writes
// the component placement list as CSV (RFC 4180), a row for
// each part on the board but those not fitted (dnp), of a footprint
// of cpl no, or whose chosen mpn (the first tested, else the first) has
// no jlcpcb, not assembled by JLCPCB, in the order of the
// netlist: Designator, Mid X, Mid Y (the centre of its body, in mm, as
// seen from the top), Layer (Top or Bottom) and Rotation (of the body's
// zero, in degrees counterclockwise, in (-180, 180]), as KiCad's
// position file gives them.  The body is the footprint's assembly record (pcbfp(5)), turned
// and moved with the part as its pads are; on the bottom its rotation
// counts the other way, so the rotation is the part's less the body's.
// A footprint without an assembly record, or a part with no place, is a
// fault, told on stderr: then nothing is written and the exit status
// is 1.

#include "pcbsrc.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TURN 360.0 // A whole turn, and a half, in degrees.
#define HALF 180.0

// The names of the sides, top and bottom, as the list gives them.
static const char *const side_name[] = { "Top", "Bottom" };

// The rotation of the body of q, of the footprint f, in (-180, 180].
static double body_rot(const struct pcb_part *q, const struct fp *f)
{
	double r = q->bottom ? q->rot - f->asm_rot : q->rot + f->asm_rot;

	r = fmod(r, TURN);
	if (r <= -HALF) {
		r += TURN;
	} else if (r > HALF) {
		r -= TURN;
	}
	return r == 0 ? 0 : r; // No -0.
}

// Whether q is placed: on the board, fitted, of a footprint not cpl no,
// and of no mpns or a chosen one of a jlcpcb.
static int placed(const struct pcb_part *q)
{
	return q->fp && !q->dnp && !q->fp->nocpl &&
	       (!q->nmpn ||
		q->mpn[mpn_chosen(q->mpn, q->nmpn)].v[MPN_JLCPCB] != NULL);
}

// Tells each footprint of a fitted part on the board without an
// assembly record, once, and each such part with no place; returns
// their number.
static int faults(const struct pcb *b)
{
	int n = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		size_t o = 0;

		if (!placed(p)) {
			continue;
		}
		if (!p->placed) {
			(void)fprintf(stderr, "%s: %s (%s) has no place\n",
				      b->file, p->name, pcb_ref(p));
			n++;
		}
		while (o < q &&
		       (b->part[o].fp != p->fp || !placed(&b->part[o]))) {
			o++;
		}
		if (o == q && !p->fp->has_asm) {
			(void)fprintf(stderr,
				      "%s: footprint %s has no assembly "
				      "record\n",
				      b->file, p->fp->name);
			n++;
		}
	}
	return n;
}

static int by_seq(const void *lhs, const void *rhs)
{
	const struct pcb_part *const *p = (const struct pcb_part *const *)lhs;
	const struct pcb_part *const *q = (const struct pcb_part *const *)rhs;
	size_t a = (*p)->seq;
	size_t c = (*q)->seq;

	return a < c ? -1 : a > c;
}

// Writes the row of the part q.
static void write_row(const struct pcb_part *q)
{
	const struct fp *f = q->fp;
	struct pcb_pt c = pcb_part_pt(q, f->asm_x, f->asm_y);

	csv_put(stdout, pcb_ref(q));
	printf(",%.6f,%.6f,%s,%.6f\r\n", c.x == 0 ? 0 : c.x, c.y == 0 ? 0 : c.y,
	       side_name[q->bottom != 0], body_rot(q, f));
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pcbcpl [-L LIB]... board.pcb > cpl.csv";
	struct pcb b;
	const struct pcb_part **part = NULL;
	size_t n = 0;
	int i = 1;
	int failed = 0;

	memset(&b, 0, sizeof b);
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&b, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	pcb_read(&b, argv[i]);
	failed = faults(&b) > 0 || b.failed;
	part = (const struct pcb_part **)xcalloc(b.npart + 1, sizeof *part);
	for (size_t q = 0; q < b.npart; q++) {
		if (placed(&b.part[q])) {
			part[n++] = &b.part[q];
		}
	}
	qsort((void *)part, n, sizeof *part, by_seq);
	if (!failed) {
		printf("Designator,Mid X,Mid Y,Layer,Rotation\r\n");
		for (size_t k = 0; k < n; k++) {
			write_row(part[k]);
		}
		if (fflush(stdout) || ferror(stdout)) {
			pcb_die("pcbcpl: cannot write");
		}
	}
	failed = failed || b.failed;
	free((void *)part);
	pcb_free(&b);
	return failed;
}
