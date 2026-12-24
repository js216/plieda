// SPDX-License-Identifier: GPL-3.0-only
// near.c -- Copper of a net nearer other copper of it than clearance
// Copyright (c) 2026 Stanford Research Systems, Inc.

// near [-L lib]... board.pcb
//
// Reads the board as pcbcheck does and tells each pair of pieces of
// copper of one net, a track segment or via at least one of them, on a
// layer they share, that do not touch but lie nearer each other than
// the net's rule clearance, with no other copper of the net at the
// point midway between them (pnr(1): no copper of a net comes nearer
// other copper of that net than rule clearance without touching it), a
// line each,
//	FILE:LINE: KIND of NET at GAP mm from KIND (line LINE), under
//	clearance C, at X Y
// with the gap measured exactly between the pieces.  Exit status 1 if
// any pair is told, 0 if none, 2 on a fault.

#include "pcbcopper.h"
#include "pcbsrc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int told;

static const char *kind(const struct pcb_item *t)
{
	return t->kind == PCB_PAD ? "a pad" :
	       t->kind == PCB_SEG ? "a track" :
				    "a via";
}

static void pair(struct pcb_copper *cu, size_t a, size_t c, void *ctx)
{
	const struct pcb *b = cu->b;
	const struct pcb_item *x = &cu->it[a], *y = &cu->it[c];
	double at[2];

	(void)ctx;
	if (x->net < 0 || x->net != y->net || !pcb_same_layer(x, y) ||
	    (x->kind == PCB_PAD && y->kind == PCB_PAD)) {
		return;
	}
	double g = pcb_gap(x, y, at);
	double cl = b->net[x->net].clearance;
	if (g <= PCB_TOUCH || g >= cl - PCB_TOUCH) {
		return;
	}
	// No gap where other copper of the net fills it: the point midway
	// between the two lies in it (one track's segments in a row).
	for (size_t k = 0; k < cu->nit; k++) {
		const struct pcb_item *z = &cu->it[k];
		if (k != a && k != c && z->net == x->net &&
		    pcb_same_layer(z, x) && pcb_same_layer(z, y) &&
		    pcb_disk_gap(z, at[0], at[1], 0) <= PCB_TOUCH) {
			return;
		}
	}
	printf("%s:%d: %s of %s at %.4f mm from %s (line %d), under "
	       "clearance %.3f, at %.3f %.3f\n",
	       b->file, x->line, kind(x), b->net[x->net].name, g, kind(y),
	       y->line, cl, at[0], at[1]);
	told = 1;
}

int main(int argc, char **argv)
{
	static const char usage[] = "usage: near [-L lib]... board.pcb";
	struct pcb b;
	struct pcb_copper cu;
	int i = 1;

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
	b.unplaced = 1; // A board pnr left unfinished.
	pcb_read(&b, argv[i]);
	pcb_gather(&cu, &b);
	if (b.failed) {
		return 2;
	}
	pcb_pairs(&cu, pair, NULL);
	if (fflush(stdout) || ferror(stdout)) {
		pcb_die("near: cannot write");
	}
	pcb_cu_free(&cu);
	pcb_free(&b);
	return told;
}
