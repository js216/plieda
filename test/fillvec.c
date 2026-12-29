// SPDX-License-Identifier: GPL-3.0-only
// fillvec.c -- The pours of a layer as pcbcheck fills them, as vec
// Copyright (c) 2026 Stanford Research Systems, Inc.

// fillvec [-L LIB]... [-v] board.pcb LAYER
//
// Writes on stdout a vec(5) file of the copper the pours and planes of
// copper layer LAYER (top, in1, ..., bottom) fill, as pcbcheck(1) has
// it (pcb_pours): each piece kept its outline dark and its holes clear,
// those that lie in the holes of others after them; with -v then the
// vias, dark disks.  Exit status 2 on a fault of the board or of the
// call.

#include "pcbsrc.h"
#include "pgon.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// A kept piece: its set, its outline's ring, and how many outlines of
// other pieces it lies inside.
struct piece {
	const struct pg_set *set;
	size_t ring;
	size_t depth;
};

static int by_depth(const void *a, const void *c)
{
	const struct piece *x = a;
	const struct piece *y = c;

	return (x->depth > y->depth) - (x->depth < y->depth);
}

static void poly(const struct pg_ring *g)
{
	fputs("poly", stdout);
	for (size_t i = 0; i < g->n; i++) {
		printf(" %.4f %.4f", (double)g->p[i].x * PG_UNIT,
		       (double)g->p[i].y * PG_UNIT);
	}
	putchar('\n');
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: fillvec [-L lib]... [-v] board.pcb LAYER";
	struct pcb b;
	struct pcb_area *a = NULL;
	struct piece *pc = NULL;
	size_t npc = 0;
	int l = -1;
	int vias = 0;
	int i = 1;

	memset(&b, 0, sizeof b);
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&b, argv[++i]);
		} else if (!strcmp(argv[i], "-v")) {
			vias = 1;
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 2) {
		pcb_die("%s", usage);
	}
	pcb_read(&b, argv[i]);
	if (b.failed) {
		return 2;
	}
	for (size_t k = 0; k < b.nlayer; k++) {
		if (!strcmp(pcb_layer_name(&b, (int)k), argv[i + 1])) {
			l = (int)k;
		}
	}
	if (l < 0) {
		pcb_die("fillvec: no copper layer %s", argv[i + 1]);
	}
	a = pcb_pours(&b);
	for (size_t k = 0; k < b.npour; k++) {
		const struct pg_set *s = &a[k].cut;

		for (size_t r = 0; b.pour[k].layer == l && r < s->n; r++) {
			if (!s->r[r].hole && a[k].kept[s->r[r].piece]) {
				pc = pcb_grow(pc, npc, sizeof *pc);
				pc[npc++] = (struct piece){ s, r, 0 };
			}
		}
	}
	for (size_t k = 0; k < npc; k++) {
		const struct pg_pt *at = &pc[k].set->r[pc[k].ring].p[0];

		for (size_t j = 0; j < npc; j++) {
			pc[k].depth += j != k &&
				       pg_in_ring(&pc[j].set->r[pc[j].ring],
						  (double)at->x * PG_UNIT,
						  (double)at->y * PG_UNIT);
		}
	}
	if (npc) {
		qsort(pc, npc, sizeof *pc, by_depth);
	}
	printf("layer %s\n", argv[i + 1]);
	for (size_t k = 0; k < npc; k++) {
		const struct pg_set *s = pc[k].set;

		puts("dark");
		poly(&s->r[pc[k].ring]);
		puts("clear");
		for (size_t h = pc[k].ring + 1; h < s->n && s->r[h].hole; h++) {
			poly(&s->r[h]);
		}
	}
	puts("dark");
	for (size_t k = 0; vias && k < b.nvia; k++) {
		printf("disk %.4f %.4f %.4f\n", b.via[k].x, b.via[k].y,
		       b.via[k].dia / 2);
	}
	free(pc);
	pcb_free_pours(&b, a);
	pcb_free(&b);
	return 0;
}
