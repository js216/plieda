# PliEDA

PliEDA draws schematics and checks and builds printed circuit boards from
short text descriptions.

See man pages for details, starting with `plieda(7)`.

![](screenshot.png)

### Programs

| Program   | Job                                                            |
|-----------|----------------------------------------------------------------|
| schdraw   | Draws a schematic sheet as plain vectors                       |
| schnet    | Writes the netlist of a schematic sheet                        |
| schgroups | Prints the groups of a schematic in the order of layout        |
| schcheck  | Checks a netlist for what a schematic leaves undone            |
| netdiff   | Compares two netlists by their circuits, not their names       |
| schview   | Shows a schematic sheet in a window                            |
| pcbcheck  | Checks the copper of a board against its netlist and rules     |
| pnr       | Places unplaced parts of a board and joins its open nets       |
| pcbgerber | Writes the Gerber and drill files of a board                   |
| pcbbom    | Writes the bill of materials of a board as CSV                 |
| pcbcpl    | Writes the placement list of a board for assembly, as CSV      |
| pcbvec    | Writes the layers of a board as plain vectors                  |
| gbrvec    | Turns a Gerber or Excellon file into plain vectors             |
| pcbview   | Shows the layers of a board in a window                        |
| vecps     | Draws vector files as pages of PostScript                      |

### Testing

Before each commit: `make` with no warning, `make format` and `make status`.
After each commit, `make check` and `make test` run in the background.

`make test` (about 90 seconds, 8 jobs) makes a random design, a schematic
and its board, from each seed of `test/seeds` out of the library alone
(`test/gen.c`), places and routes it with pnr, runs every program on it within
a budget of time and memory, and checks the properties their outputs must have
(`test/seed.sh`), and the cases of `test/cases`. It prints a line for each
failure, `seed SEED: PROPERTY: what`, and exits 1 on any that `test/seeds`
does not list as known (by the bugs of `test/known`).

`test/fuzz.sh DIR` checks new seeds without end, in parallel, keeping each
that fails in DIR; `-m MB` caps the memory of all its runs together.
`test/minimize.sh SEED PROPERTY` shrinks the design of a failing seed.

### Legal

Copyright (c) 2026 Stanford Research Systems, Inc. Author: Jakob Kastelic.

Licensed under the GNU General Public License, version 3 only.
