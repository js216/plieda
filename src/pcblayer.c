// SPDX-License-Identifier: GPL-3.0-only
// pcblayer.c -- The layers of a board as the viewers know them
// Copyright (c) 2026 Stanford Research Systems, Inc.

#include "pcblayer.h"

#include <ctype.h>
#include <stddef.h>
#include <string.h>

// KiCad's default colors (its theme of the board editor), the inner
// layers from 10 on keyless: the keys 1 to 9 are the first nine's.
static const struct pcb_layer_look looks[] = {
	{ "F.Courtyard", 'y', 255, 38, 226, 1 },
	{ "B.Courtyard", 'y', 38, 233, 255, 1 },
	{ "F.Silkscreen", 's', 242, 237, 161, 1 },
	{ "B.Silkscreen", 'k', 232, 178, 167, 1 },
	{ "F.Mask", 'h', 216, 100, 255, 0.4 },
	{ "B.Mask", 'h', 2, 255, 238, 0.4 },
	{ "F.Paste", 'p', 180, 160, 154, 0.9 },
	{ "B.Paste", 'p', 0, 194, 194, 0.9 },
	{ "F.Cu", 't', 200, 52, 52, 1 },
	{ "In1.Cu", '1', 127, 200, 127, 1 },
	{ "In2.Cu", '2', 206, 125, 44, 1 },
	{ "In3.Cu", '3', 79, 203, 203, 1 },
	{ "In4.Cu", '4', 219, 98, 139, 1 },
	{ "In5.Cu", '5', 167, 165, 198, 1 },
	{ "In6.Cu", '6', 40, 204, 217, 1 },
	{ "In7.Cu", '7', 232, 178, 167, 1 },
	{ "In8.Cu", '8', 242, 237, 161, 1 },
	{ "In9.Cu", '9', 141, 203, 129, 1 },
	{ "In10.Cu", 0, 237, 124, 51, 1 },
	{ "In11.Cu", 0, 91, 195, 235, 1 },
	{ "In12.Cu", 0, 247, 111, 142, 1 },
	{ "In13.Cu", 0, 167, 165, 198, 1 },
	{ "In14.Cu", 0, 40, 204, 217, 1 },
	{ "In15.Cu", 0, 232, 178, 167, 1 },
	{ "In16.Cu", 0, 242, 237, 161, 1 },
	{ "In17.Cu", 0, 237, 124, 51, 1 },
	{ "In18.Cu", 0, 91, 195, 235, 1 },
	{ "In19.Cu", 0, 247, 111, 142, 1 },
	{ "In20.Cu", 0, 167, 165, 198, 1 },
	{ "In21.Cu", 0, 40, 204, 217, 1 },
	{ "In22.Cu", 0, 232, 178, 167, 1 },
	{ "In23.Cu", 0, 242, 237, 161, 1 },
	{ "In24.Cu", 0, 237, 124, 51, 1 },
	{ "In25.Cu", 0, 91, 195, 235, 1 },
	{ "In26.Cu", 0, 247, 111, 142, 1 },
	{ "In27.Cu", 0, 167, 165, 198, 1 },
	{ "In28.Cu", 0, 40, 204, 217, 1 },
	{ "In29.Cu", 0, 232, 178, 167, 1 },
	{ "In30.Cu", 0, 242, 237, 161, 1 },
	{ "B.Cu", 'b', 77, 127, 196, 1 },
	{ "Edge.Cuts", 'e', 208, 210, 205, 1 },
	{ "Drill", 'd', 194, 194, 0, 1 },
	{ "Fab", 'f', 194, 194, 194, 1 },
};

const struct pcb_layer_look *pcb_layer_look(const char *name)
{
	for (size_t i = 0; i < sizeof looks / sizeof *looks; i++) {
		if (!strcmp(name, looks[i].name)) {
			return &looks[i];
		}
	}
	return NULL;
}

const char *pcb_layer_command(const char *word)
{
	static const char *const t[][2] = {
		{ "top", "t" },	    { "bottom", "b" },	   { "silk", "sk" },
		{ "topsilk", "s" }, { "bottomsilk", "k" }, { "mask", "h" },
		{ "paste", "p" },   { "edge", "e" },	   { "drill", "d" },
		{ "fab", "f" },	    { "sheet", "w" },	   { "all", "a" },
		{ "none", "A" },    { "1", "1" },	   { "2", "2" },
		{ "3", "3" },	    { "4", "4" },	   { "5", "5" },
		{ "6", "6" },	    { "7", "7" },	   { "8", "8" },
		{ "9", "9" },
	};

	for (size_t i = 0; i < sizeof t / sizeof *t; i++) {
		if (!strcmp(word, t[i][0])) {
			return t[i][1];
		}
	}
	return NULL;
}

int pcb_layer_side(const char *name)
{
	if (!strncmp(name, "F.", 2)) {
		return 1;
	}
	return !strncmp(name, "B.", 2) ? -1 : 0;
}

// Whether layer name is an inner layer of copper (In1.Cu, In2.Cu ...).
static int layer_inner(const char *name)
{
	const char *s = name;

	if (strncmp(s, "In", 2) != 0 || !isdigit((unsigned char)s[2])) {
		return 0;
	}
	for (s += 2; isdigit((unsigned char)*s); s++) {
	}
	return !strcmp(s, ".Cu");
}

int pcb_layer_drawn(const char *name, int real, int seen)
{
	int side = pcb_layer_side(name);

	return !real || (!layer_inner(name) && (!side || side == seen));
}
