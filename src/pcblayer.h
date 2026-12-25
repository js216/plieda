// SPDX-License-Identifier: GPL-3.0-only
// pcblayer.h -- The layers of a board as the viewers know them
// Copyright (c) 2026 Stanford Research Systems, Inc.

// A layer is named as vec(5)'s layer record names it, by KiCad's name
// (F.Cu, In1.Cu ... In30.Cu, B.Cu, F.Silkscreen, Edge.Cuts, Drill,
// Fab, ...): F.* of the top side, B.* of the bottom, the rest (inner
// copper, the outline, the holes, the fabrication drawing, any other)
// of no side.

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

// The side of layer name: 1 the top, -1 the bottom, 0 none.
int pcb_layer_side(const char *name);

// Whether layer name is an inner layer of copper (In1.Cu, In2.Cu ...).
int pcb_layer_inner(const char *name);

// Whether layer name, shown, draws in pcbview's realistic view (real)
// or its layers' view seen from side seen (1 above, -1 below): in the
// layers' view always; in the realistic view the layers of the side
// seen and those of no side, never an inner layer of copper nor one of
// the far side (pcbview(1)).
int pcb_layer_drawn(const char *name, int real, int seen);

#endif
