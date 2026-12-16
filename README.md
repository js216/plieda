# PliEDA

PliEDA draws schematics and checks and builds printed circuit boards from
short text descriptions.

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
| pcbgerber | Writes the Gerber and drill files of a board                   |
| pcbbom    | Writes the bill of materials of a board as CSV                 |
| pcbcpl    | Writes the placement list of a board for assembly, as CSV      |
| pcbvec    | Writes the layers of a board as plain vectors                  |
| gbrvec    | Turns a Gerber or Excellon file into plain vectors             |
| pcbview   | Shows the layers of a board in a window                        |
| vecps     | Draws vector files as pages of PostScript                      |

The manual starts at plieda(7), `man/man7/plieda.7`.

### Usage

1. The designer asks for one group. The agent places and routes it and
   shows the result within a minute or two.

2. The designer says what is wrong with it, or picks the best of a few
   candidates.

3. The agent sorts each correction, and implements the remedy:

     | Remedy        | When                                               |
     |---------------|----------------------------------------------------|
     | pick        | a trade-off: the pick tunes the weights of the score |
     | pattern     | a subcircuit laid out well once, to start from again |
     | measurement | the eye saw something no measurement does yet        |
     | check       | a gross error a plain limit can catch                |
     | script      | a rule of this project alone                         |
     | note        | intent in the schematic                              |
     | tool change | a missing form, or a wrong manual page               |
     | (just fix)  | a true one-off; promoted if it comes back            |

4. A background agent receives its own copy of the project with everything
   except the last group we worked on. It executes the group. Then, the
   foreground agent checks if the remedy works. If not, it finds a better remedy
   and tests, until we have a proven-working remedy.

### Testing

PliEDA does not have any persistent tests. The programs are constantly being
changed and tests slow it down. This is a research project, not a production EDA
tool.
