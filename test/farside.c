// SPDX-License-Identifier: GPL-3.0-only
// farside.c -- The layers pcbview's realistic view draws, by side
// Copyright (c) 2026 Stanford Research Systems, Inc.

// farside
//
// Tells each layer of a board, by its layer record, that pcbview's
// realistic view would draw (shown) seen from a side where pcbview(1)
// says it does not, or not where it says it does, a line each,
//	NAME from top|bottom, realistic|layers: drawn|not drawn, wrongly
// pcbview(1): in the realistic view only the side seen's layers show,
// and those of no side; inner copper and the far side never; in the
// layers' view every layer shown.  Exit status 1 if any is told, 0 if
// none.

#include "pcblayer.h"

#include <stdio.h>

int main(void)
{
	// A layer, and whether it draws in the realistic view from above
	// and from below.
	static const struct {
		const char *name;
		int top, bottom;
	} t[] = {
		{ "F.Paste", 1, 0 },
		{ "B.Paste", 0, 1 },
		{ "F.Courtyard", 1, 0 },
		{ "B.Courtyard", 0, 1 },
		{ "F.Fab", 1, 0 },
		{ "B.Fab", 0, 1 },
		{ "F.Adhes", 1, 0 },
		{ "B.Adhes", 0, 1 },
		{ "F.Silkscreen", 1, 0 },
		{ "B.Silkscreen", 0, 1 },
		{ "F.Mask", 1, 0 },
		{ "B.Mask", 0, 1 },
		{ "F.Cu", 1, 0 },
		{ "B.Cu", 0, 1 },
		{ "In1.Cu", 0, 0 },
		{ "In6.Cu", 0, 0 },
		{ "In30.Cu", 0, 0 },
		{ "Fab", 1, 1 },
		{ "Edge.Cuts", 1, 1 },
		{ "Drill", 1, 1 },
		{ "User.Drawings", 1, 1 },
		{ "Cmts.User", 1, 1 },
		{ "", 1, 1 },
		{ "In.Cu", 1, 1 },
		{ "Inner.Cu", 1, 1 },
		{ "In1.Cuts", 1, 1 },
	};
	int told = 0;

	for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) {
		for (int real = 0; real < 2; real++) {
			for (int seen = 1; seen >= -1; seen -= 2) {
				int want = !real ||
					   (seen > 0 ? t[i].top : t[i].bottom);
				int got = pcb_layer_drawn(t[i].name, real,
							  seen) != 0;

				if (got != want) {
					printf("%s from %s, %s: %s, wrongly\n",
					       t[i].name,
					       seen > 0 ? "top" : "bottom",
					       real ? "realistic" : "layers",
					       got ? "drawn" : "not drawn");
					told = 1;
				}
			}
		}
	}
	return told;
}
