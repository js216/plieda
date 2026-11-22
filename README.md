# PliEDA

PliEDA draws schematics and lays out printed circuit boards from short text
descriptions.

### Programs

| Program   | Job                                                            |
|-----------|----------------------------------------------------------------|
| schdraw   | Draws a schematic sheet as plain vectors                       |
| schnet    | Writes the netlist of a schematic sheet                        |
| schgroups | Prints the groups of a schematic in the order of layout        |
| schcheck  | Checks a netlist for what a schematic leaves undone            |
| netdiff   | Compares two netlists by their circuits, not their names       |
| schview   | Shows a schematic sheet in a window                            |
| pcbplace  | Places the parts of a board as its source says                 |
| pcbroute  | Routes the copper of a board as its source says                |
| pcbcheck  | Checks the copper of a board against its netlist and rules     |
| pcbgerber | Writes the Gerber and drill files of a board                   |
| pcbvec    | Writes the layers of a board as plain vectors                  |
| gbrvec    | Turns a Gerber or Excellon file into plain vectors             |
| pcbview   | Shows the layers of a board in a window                        |
| vecps     | Draws vector files as pages of PostScript                      |

### Usage

To build the programs and run tests:

```sh
make            # Build the programs
make check      # Format, cppcheck and the analyzer
make tidy       # Clang-tidy, before a commit
make -C test    # Every test, each case in its budget
make -C test GROUPS='sch pcb'   # Some groups, as test/run.sh lists them
```

The formats are described in `man 5 sch`, `schsym`, `netlist`, `pcb`, `pcbfp`
and `vec`, and a walk through a board in `man 7 pcb-howto`.

The programs are in `src/`, their manual pages in `man/`, and the library in
`lib/`: the symbols of schematics and the sheet templates. The tests and their
fixtures are in `test/`.

### Contributing

- Strict ISO C99. GCC runs with all applicable warnings as errors.
- The programs link dynamically to two libraries, the system C library and libm.
  The viewers (schview, pcbview) link X11, GL and Xinerama as well.
- The code follows the [Linux coding
  style,](https://github.com/torvalds/linux/blob/master/Documentation/process/coding-style.rst)
  with a few exceptions (e.g. use `//` comments only, and braces around every
  statement body).
- Comments follow the rules of STYLE.md at
  <https://embd.cc/ai-abuse-of-the-active-voice>, esp. rules 1 and 2.
