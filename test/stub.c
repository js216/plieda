// SPDX-License-Identifier: GPL-3.0-only
// stub.c -- Tracks that turn past a pad's edge under their width
// Copyright (c) 2026 Stanford Research Systems, Inc.

// stub [-L lib]... board.pcb
//
// Reads the board as pcbcheck does and tells each end of a track, but
// of a bridge, whose run out of the pad of its net it ends in turns
// nearer the pad's edge than the track's width, but where the track
// ends there or on a via it reaches (pnr(1): it runs straight past the
// pad's edge by its width before it bends), a line each,
//	FILE:LINE: a track of NET turns D mm past the edge of REF.PIN,
//	under its width W, at X Y
// Exit status 1 if any is told, 0 if none, 2 on a fault.

#include "pcbcopper.h"
#include "pcbsrc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
	static const char usage[] = "usage: stub [-L lib]... board.pcb";
	struct pcb b;
	struct pcb_copper cu;
	int told = 0;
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
	for (size_t k = 0; k < b.ntrack; k++) {
		const struct pcb_track *t = &b.track_[k];

		if (pcb_bridge(&cu, t)) {
			continue;
		}
		for (int e = 0; e < 2; e++) {
			size_t pad = 0;
			size_t cross = 0;
			double at[2];
			double d[2];

			if (pcb_exit(&cu, t, e, &pad, &cross, at, d) !=
			    PCB_EXIT_SHORT) {
				continue;
			}
			const struct pcb_item *x = &cu.it[pad];
			const struct pcb_part *q = &b.part[x->part];

			printf("%s:%d: a track of %s turns %.4f mm past the "
			       "edge of %s.%s, under its width %.3f, at %.3f "
			       "%.3f\n",
			       b.file, t->line, b.net[t->net].name, d[0],
			       pcb_ref(q), q->fp->pad[x->pad].name, t->w, at[0],
			       at[1]);
			told = 1;
		}
	}
	if (fflush(stdout) || ferror(stdout)) {
		pcb_die("stub: cannot write");
	}
	pcb_cu_free(&cu);
	pcb_free(&b);
	return told;
}
