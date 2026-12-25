// SPDX-License-Identifier: GPL-3.0-only
// inner.c -- The inner layers of a board as pcbview knows them
// Copyright (c) 2026 Stanford Research Systems, Inc.

// inner layer.vec ...
//
// Tells, a line each, of the layers the files draw (by their layer
// records) each that pcbview would not know (no key, gray), each inner
// layer N of 1 to 9 whose key is not N or that "layer N" on stdin does
// not toggle, each copper layer whose color is another's; and each word
// of pcbview's command "layer WORD" (plieda-view(7)) it does not take,
// or a word it takes but should not.  Exit status 1 if any is told, 0
// if none, 2 on a fault.

#include "pcblayer.h"

#include <stdio.h>
#include <string.h>

#define MOST 64 // Files.
#define NAME 64

static int told;

static void tell(const char *what, const char *name)
{
	printf("%s: %s\n", name, what);
	told = 1;
}

// The layer file path draws, by its layer record, into name; 0 if none.
static int layer_of(const char *path, char name[NAME])
{
	FILE *f = fopen(path, "r");
	char line[256];
	int got = 0;

	while (f && !got && fgets(line, sizeof line, f)) {
		got = sscanf(line, "layer %63s", name) == 1;
	}
	if (f) {
		(void)fclose(f);
	}
	return got;
}

int main(int argc, char **argv)
{
	static const char *const take[] = {
		"top",	 "bottom", "topsilk", "bottomsilk", "silk",  "mask",
		"paste", "edge",   "drill",   "fab",	    "sheet", "all",
		"none",	 "1",	   "2",	      "3",	    "4",     "5",
		"6",	 "7",	   "8",	      "9",
	};
	static const char *const refuse[] = { "In5.Cu", "0",	"10", "",
					      "5 ",	"top ", "Top" };
	const struct pcb_layer_look *cu[MOST];
	size_t ncu = 0;
	int inner = 0;

	if (argc < 2 || argc > MOST + 1) {
		(void)fprintf(stderr, "usage: inner layer.vec ...\n");
		return 2;
	}
	for (int a = 1; a < argc; a++) {
		char name[NAME];
		const struct pcb_layer_look *l = NULL;
		int n = 0;
		char k[2] = { 0, 0 };
		const char *keys = NULL;

		if (!layer_of(argv[a], name)) {
			(void)fprintf(stderr, "inner: %s: no layer record\n",
				      argv[a]);
			return 2;
		}
		l = pcb_layer_look(name);
		if (!l) {
			tell("not known", name);
			continue;
		}
		if (strstr(name, ".Cu")) {
			for (size_t i = 0; i < ncu; i++) {
				if (cu[i]->r == l->r && cu[i]->g == l->g &&
				    cu[i]->b == l->b) {
					tell("the color of another copper",
					     name);
				}
			}
			cu[ncu++] = l;
		}
		if (sscanf(name, "In%d.Cu", &n) != 1 || n > 9) {
			continue;
		}
		inner++;
		k[0] = (char)('0' + n);
		keys = pcb_layer_command(k);
		if (l->key != k[0]) {
			tell("not its key", name);
		}
		if (!keys || strcmp(keys, k) != 0) {
			tell("not toggled by its layer command", name);
		}
	}
	if (inner == 0) {
		tell("no inner layer of 1 to 9 among the files", argv[1]);
	}
	for (size_t i = 0; i < sizeof take / sizeof *take; i++) {
		if (!pcb_layer_command(take[i])) {
			tell("a word of the layer command not taken", take[i]);
		}
	}
	for (size_t i = 0; i < sizeof refuse / sizeof *refuse; i++) {
		if (pcb_layer_command(refuse[i])) {
			tell("not a word of the layer command, taken",
			     refuse[i]);
		}
	}
	return told;
}
