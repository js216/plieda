// SPDX-License-Identifier: GPL-3.0-only
// schgroups.c -- Print the groups of a schematic in the order of layout
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: schgroups [-L LIB]... [-l GROUP | -r] sheet.sch
//
// Reads the source (sch(5)) and prints its groups one name a line, an
// order in which to lay out the board by hand: the deepest first, those
// of one depth in the order of the source, then board.  A group is a
// prefix of the name of a part on the board, past its first word and
// short of the part's own.  With -l GROUP it prints instead the layout
// notes of that group (of board, those of none), a text a line, in
// source order; with -r, the board's revision, the Rev of its pages.
// On a fault it prints nothing.

#include "schsrc.h"
#include "util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USAGE "usage: schgroups [-L LIB]... [-l GROUP | -r] sheet.sch"

// Prints the groups of the parts on the board, then board.
static void groups(const struct sch *s)
{
	size_t n = 0;
	char **g = sch_groups(s, &n);

	for (size_t k = 0; k < n; k++) {
		printf("%s\n", g[k]);
		free(g[k]);
	}
	printf("board\n");
	free((void *)g);
}

int main(int argc, char **argv)
{
	struct sch s;
	const char *opt[2] = { NULL, NULL };
	int i = sch_options(&s, argc, argv, "l:r", opt, USAGE);
	int faults = sch_read(&s, argv[i]);
	const char *rev = NULL;

	if (opt[0] && opt[1]) {
		die("%s", USAGE);
	}
	if (opt[1]) {
		size_t before = s.nfault;

		rev = sch_rev(&s);
		if (!rev && s.nfault == before && s.npage) {
			sch_fault(&s, s.page[0].line, 0, 0, 0,
				  "page 1 has no field Rev");
		}
		faults += !rev;
	}
	if (!faults && rev) {
		printf("%s\n", rev);
	} else if (!faults && opt[0]) {
		int board = !strcmp(opt[0], "board");

		for (size_t m = 0; m < s.nmark; m++) {
			const struct sch_mark *mk = &s.mark[m];

			if (mk->kind == SCH_LAYOUT &&
			    (board ? !mk->name :
				     mk->name && !strcmp(mk->name, opt[0]))) {
				printf("%s\n", mk->text);
			}
		}
	} else if (!faults) {
		groups(&s);
	}
	sch_free(&s);
	return faults > 0 || fflush(stdout) != 0;
}
