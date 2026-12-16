// SPDX-License-Identifier: GPL-3.0-only
// schgroups.c -- Print the groups of a schematic in the order of layout
// Copyright (c) 2026 Jakob Kastelic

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

// A group: its name and the dots in it.
struct group {
	char *name;
	size_t depth;
};

// Prints the groups of the parts on the board.
static void groups(const struct sch *s)
{
	struct group *g = NULL;
	size_t n = 0;

	for (size_t j = 0; j < s->npart; j++) {
		const char *name = s->part[j].name;
		const char *dot = strchr(name, '.');
		size_t depth = 0;

		if (s->part[j].sym->offboard) {
			continue;
		}
		while (dot && (dot = strchr(dot + 1, '.')) != NULL) {
			size_t len = (size_t)(dot - name);
			size_t k = 0;

			depth++;
			while (k < n && (strlen(g[k].name) != len ||
					 strncmp(g[k].name, name, len))) {
				k++;
			}
			if (k == n) {
				g = xrealloc(g, (n + 1) * sizeof *g);
				g[n].name = xmalloc(len + 1);
				memcpy(g[n].name, name, len);
				g[n].name[len] = 0;
				g[n++].depth = depth;
			}
		}
	}
	// The deepest first, those of one depth kept in order.
	for (size_t k = 1; k < n; k++) {
		for (size_t m = k; m > 0 && g[m - 1].depth < g[m].depth; m--) {
			struct group t = g[m];

			g[m] = g[m - 1];
			g[m - 1] = t;
		}
	}
	for (size_t k = 0; k < n; k++) {
		printf("%s\n", g[k].name);
		free(g[k].name);
	}
	printf("board\n");
	free(g);
}

// The board's revision: the Rev of every page, alike; NULL on a fault.
static const char *revision(struct sch *s)
{
	const char *rev = NULL;

	for (size_t k = 0; k < s->npage; k++) {
		const struct sch_page *pg = &s->page[k];
		const char *r = NULL;

		for (size_t i = 0; i < pg->nfield; i++) {
			if (!strcmp(pg->field[i].key, "Rev")) {
				r = pg->field[i].text;
			}
		}
		if (!r) {
			sch_fault(s, pg->line, k, 0, 0,
				  "page %zu has no field Rev", k + 1);
			return NULL;
		}
		if (rev && strcmp(r, rev) != 0) {
			sch_fault(s, pg->line, k, 0, 0,
				  "page %zu is of Rev %s, not %s", k + 1, r,
				  rev);
			return NULL;
		}
		rev = r;
	}
	return rev;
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
		rev = revision(&s);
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
