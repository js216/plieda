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

PliEDA does not have any persistent tests. The programs are constantly being
changed and tests slow it down. This is a research project, not a production EDA
tool.

### Legal

Copyright (c) 2026 Stanford Research Systems, Inc. Author: Jakob Kastelic.

Licensed under the GNU General Public License, version 3 only.
