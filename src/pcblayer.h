// SPDX-License-Identifier: GPL-3.0-only
// pcblayer.h -- The layers of a board as the viewers know them
// Copyright (c) 2026 Stanford Research Systems, Inc.

// A layer is named as vec(5)'s layer record names it, by KiCad's name
// (F.Cu, In1.Cu ... In30.Cu, B.Cu, F.Silkscreen, Edge.Cuts, Drill,
// Fab, ...).

#ifndef PCBLAYER_H
#define PCBLAYER_H

// A layer known: its name, pcbview's key of it (0 for none), and
// KiCad's default color of it, components 0 to 255, at opacity a.
struct pcb_layer_look {
	const char *name;
	int key, r, g, b;
	double a;
};

// The look of layer name, NULL for one not known.
const struct pcb_layer_look *pcb_layer_look(const char *name);

// The keys pcbview's command "layer WORD" does as (pcbview(1),
// plieda-view(7)), NULL for a word it does not take.
const char *pcb_layer_command(const char *word);

#endif
