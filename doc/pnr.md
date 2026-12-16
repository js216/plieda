# pnr: design note

The contract is in man/man1/pnr.1 and man/man5/pnrhint.5. This note
holds the reasons: what pnr is for, how it is to be built, which old
lessons it keeps and where each came from, how it is tested, and what
is still open. Nothing here is implemented yet.

## 1. What pnr is

The board source is now pure coordinates (branch pcbxy: pcb.5,
pcbsrc.c, pcbshape.c, the rewritten pcbcheck.c). The board is what its
lines say; nothing is placed or routed for it. pnr is a helper that a
designer or agent runs on such a board to fill in what is missing:

- parts of the netlist with no `part` line get one;
- nets whose copper does not join all their pads get `track` and `via`
  lines until it does.

It is written from scratch. The old tools (pcbplace, pcbroute,
src/route*.c, tag pcb-relations-last) are read only for their lessons
(section 4), not for code. Their size (about 14,000 lines of router)
came mostly from things pnr does not have: blocks and rounds, kept and
anew copper, unsettled and unmet marks in a layout file, relation
placement. With a board that owns its own copper, none of that exists.

## 2. Separation rules (agreed with the user)

1. **Append only.** pnr writes the input's bytes unchanged and then
   `part`, `track` and `via` lines (the record names of pcbxy's pcb.5).
   It never rewrites, reorders or deletes a line, and never writes any
   other statement (no `ref`, `pour`, `class`, `rule`, `text`).
   Checkable: `cmp -n $(stat -c%s in.pcb) in.pcb out.pcb`.
2. **pnr owns nothing once written.** Its lines are the board's. There
   are no marker comments, no layout file, no state. To reroute, delete
   lines and run pnr again. A rerun on a complete board appends
   nothing.
3. **Hints live in pnr's own file** (`board.pnr`, pnrhint.5): what to
   place near what, footprints of parts to place, nets to skip,
   priorities, layers, widths. The board format gains nothing for pnr.
4. **Hints name pins (PART.PIN), never net names.** Net names such as
   `reg5.led.r.2` are derived by schnet and change when the schematic
   does; a pin name is the designer's. A net is named by any pin on it.
5. **pnr runs pcbcheck on its own output and fails loudly.** It runs
   the pcbcheck program (not a library copy of it) on the result. Any
   fault means exit 1 and the source is left untouched; the result goes
   to `board.fail.pcb` for viewing.

Two consequences of rules 1, 2 and 5 together, both lessons of the old
router:

- **All or nothing.** pnr replaces the source only when every part was
  placed, every net joined and pcbcheck passes. A failed run's partial
  copper never becomes the board's, so it can never wall in what fails
  on the next run (47bb8fe: a failed round's copper walled the nets that
  failed, and every later run kept it).
- **Existing copper is fixed and trusted as drawn.** There is nothing
  to compare it with (the old stale-copper machinery, 744f9ea,
  28e7977, compared copper against statements that no longer exist).
  Copper that joins no pad of its net is an obstacle and joins nothing;
  pcbcheck faults it, so pnr's pre-check refuses the board (section 3.1).

## 3. Architecture

One program, `src/pnr.c` plus a few `src/pnr*.c` files, on the shared
library (section 5). Stages, each deterministic and on a work budget
counted in steps, not seconds (the old router's rule: the same input
gives the same output whatever the load):

### 3.1 Read and pre-check

- Read the source with pcb_read, tolerating unplaced parts (a flag; see
  section 5), and the hint file. Faults of either stop the run.
- Run pcbcheck on the input. Faults other than "no part statement
  places it" and "net in pieces" are faults pnr cannot mend; the run
  stops and names them. pcbcheck gains a flag that prints a kind word
  on each fault line, and pnr sorts the faults by it (D3).
- Number all pads, tracks, vias, pours; build a spatial index (a
  uniform bucket grid of about 2 mm) over every copper item, courtyard,
  keep-out, keepout area and drill.

### 3.2 Place

For each part to place, in order: those named by `near` first, in hint
order; then by the number of pins they share with placed parts, most
first; ties by netlist order.

- Footprint from the hint file's `footprint` statements (the board
  source no longer says a footprint for a part with no `part` line).
- Candidates: for `near`, spots out from THING on a 0.05 mm lattice in
  growing rings, on side WAY if said; else rings out from the centroid
  of the placed pads it connects to. Each of the four turns (or the one
  said) is tried; for a capacitor near a pin, the turn bringing its pad
  of the pin's net nearest that pin.
- Legal spot: courtyard clear of every courtyard of its side
  (pcb_courts_meet), of the edge (pcb_edge_dist), screw keep-outs,
  drills by rule holegap, keepout areas; pads clear of other copper by
  clearance; and its designator, placed by rule as pcbshape places it,
  clear of other ink (pnr writes no `ref` lines, rule 1, so the rule
  place must be legal).
- Score: the sum over its nets of the distance to the nearest placed
  pad of the net, plus the distance from THING for `near`. Lowest
  legal score wins. A part with no legal spot within the board is
  "no place".

Considered and set aside: quadratic/force-directed placement and
annealing. The corpus boards are placed already; pnr places a few
parts at a time (decoupling capacitors, a pull resistor), where a
greedy legal search is predictable and its result explainable.
Revisit if whole boards are to be placed.

### 3.3 Find the connections

Per net, the pieces of copper as pcbcheck forms them (union-find over
pads, track segments, vias and the kept pieces of each pour as filled,
with the graze rule and footprint `joined` records). A net of one piece
is done. Otherwise pnr joins the pieces by a minimum spanning tree over
piece-to-piece distance (Kruskal), each edge one connection from a pad
of one piece to any copper of the other. `chain` fixes the tree of its
net; `skip` drops the net. So no connection is ever made between two
things already joined (rule "no redundant links").

Connection order: `first` lines in order; then decoupling joins
(a capacitor to the pin it decouples, before the rest of its net:
6231c29); then pads with a single legal via spot; then the rest,
shortest first.

### 3.4 Route

The search proposes; exact geometry decides.

- **Lattice.** Per copper layer an octilinear lattice of pitch 0.05 mm
  (the old router's least run length), moves in 8 directions, so every
  run is along x, y or at 45 degrees by construction. Layer changes by
  via at lattice points. Cost: length, a penalty per bend, more for a
  90 degree bend (so corners can be cut later), a via cost, a cost for
  inner layers and for the bottom side.
- **Obstacles** per net class: every item of another net grown by
  clearance plus half the track width (larger of the two classes'
  clearances), drills by holegap, the edge by rule edge, keepout areas
  and screw keep-outs, `keepout` hints, and the thermal reliefs of pads
  that pours join by spokes (grown by spokewidth, so a track cannot
  starve them: f6d72b2, and the old router's eight-try starve loop).
- **Ends.** A connection starts at a pad's center with a fixed stub
  along the pad's axis to one track width past its edge (080c875), and
  ends on the target piece: the center of one of its pads (entered the
  same way), a point of one of its tracks (a tee, entered square or at
  45 degrees, not along it: 69a9f28), one of its vias, or a via placed
  inside a kept piece of a pour of the net on another layer.
- **Search.** A* with an octile heuristic, in two passes: a corridor
  search on a 1 mm lattice, then the 0.05 mm search inside the corridor
  widened by 2 mm; if that fails, the 0.05 mm search over the whole
  board within the remaining budget. (The old router's coarse cells
  missed gaps narrower than a cell; the fine pass is what decides "no
  way".)
- **Negotiation.** Connections that find no way rip up and reroute
  copper pnr laid in this run (never existing lines), PathFinder style:
  shared lattice cells gain a history cost each iteration, so the
  result does not depend on the order of the lines. Bounded by the
  budget.
- **Validation.** Every proposed track and via is turned into exact
  segments at 0.001 mm and tested with the shared clearance, holegap,
  edge, viagap, maskweb, drillgap and keepout functions, the graze rule,
  the shape rules (section 4) and, where it lies in a pour's polygon,
  a local refill of that pour to count spokes and kept pieces. A
  proposal that fails validation is blocked at the failing spot and
  searched again.

Considered and set aside:

- **Lee maze on a square grid**: simple, but 90 degree only, and slow on
  a fine grid without a heuristic.
- **Gridless shape-based routing** (Specctra/FreeRouting style): best
  results, but its geometry kernel is a project of its own. The
  lattice plus exact validation gets most of its quality at a fraction
  of the code. Revisit if lattice snapping loses ways on fine-pitch
  parts.
- **Porting pcbroute**: refused by the user; and much of it served the
  relation format.

### 3.5 Tidy

Per track pnr laid, each step validated as above, none making a track
longer: drop turns back; merge collinear runs; remove runs under
0.05 mm; replace a jog with a straight or a 45 where that leaves fewer
jogs and no more runs; cut each right-angle corner with a 45 whose legs
are up to three times the width; concentric cuts beside a cut corner of
a bus. No step may lay a run beside one of its net (9bc3731), open a
sliver or enclose a hole (18bc07b), or add an acute bend.

### 3.6 Write and gate

Append part lines (netlist order), then per net in name order its vias
and tracks, coordinates at 0.001 mm (validation already used the
rounded values). Write to a temporary file in the source's directory
(so `netlist` and `footprints/` resolve), run pcbcheck on it, then
rename over the source (or `-o`), or to `NAME.fail.pcb` on any fault.

## 4. Rules the output obeys, and where they came from

Each is a rule of pnr's output; the source is in brackets. Those
marked (c) pcbcheck checks on every board, hand-drawn or pnr's
(main's merge 0ce967c carries the graze rule, D1; the track shape is
pcbcheck's too, D2); pnr validates the rest itself.

1. **45 degree shapes only**: every run along x, y or at 45 degrees.
   (c)
   [old pcb.5 Shape; 080c875, port of plicad 25ca42f, e6f43a8]
2. **Pads entered along their axis**: a long pad (twice as long as wide)
   along its length, or across a long side where it is three times the
   track's width and the track a width clear of its ends; other pads
   along x or y; straight past the edge by the track's width before
   any bend; ending at the pad's center. (c) [old pcb.5 Shape;
   080c875]
3. **Bridges and decap joins**: two facing pads of a net joined center
   to center by one straight run where the gap is no longer than either
   pad along it and the track no wider than either across it; a
   decoupling capacitor joined straight to its pin when the centers are
   in line, before the rest of its net. [old pcb.5 Shape; 6231c29]
4. **Vias straight out of their pad**, along its axis, else along x or
   y another way; a pad with a single legal via spot gets it before any
   track can take it; a pad with no via room joins only copper that
   itself reaches the pour, never its own connection's dead end.
   [080c875, e998c33, 7ab5e83]
5. **Thermals judged exactly as pcbcheck judges them**: spokes counted
   by pcb_spokes_joined on the pours as filled with pnr's copper in,
   never an approximation. (c) [f6d72b2; pcbshape.c]
6. **Never starve a thermal**: no copper that leaves a spoked pad with
   fewer than rule spokes where it had as many before; and, new for a
   board where pours are filled after the tracks, no copper that cuts a
   pour so that a pad, via or track it joined loses the join.
   [f6d72b2, the old router's starve loop; pour islands are dropped
   silently, 33bbc9f, so a cut pour fails without a word]
7. **Joined is as pcbcheck says**: copper touching, vias and plated
   holes, pours as filled, footprint `joined` records; tie pads are of
   different nets. Pads so joined get no connection. (c) [69a9f28;
   pcbcheck.c]
8. **A graze is not a joint**: a track or via joins a pad only where
   their overlap holds a disk half as wide as the narrower of the two;
   pnr's tracks end at pad centers, and pnr never counts a graze as a
   join of existing copper. (c) [bdb5c7d, 69a9f28; restored on
   main by the merge 0ce967c, D1]
9. **No redundant links**: one connection per join of two pieces
   (spanning tree); no track beside or on copper of its net, parallel
   within the narrower width for longer than that width; a gap of
   exactly that width is no double. [9bc3731, 69a9f28, 2719883]
10. **No slivers or holes**: no copper of a net nearer other copper of
    the net than clearance without touching, no area of no copper
    enclosed by the net's copper. [18bc07b]
11. **Tidy runs**: no turn back, no run under 0.05 mm, no acute bend,
    fewest runs, never longer; right-angle corners cut at 45 where they
    fit. [a3ab4b1, 6f0d98e, 0ee72ec, old pcb.5 Shape]
12. **Widths as pcb.5 has them**: a class width is the default width,
    not a minimum; a separate per-net least width exists (the old
    `width NET W min M`), and a neck into a pad may be narrower than
    the default. pcb.5 defines all three; pnr follows it and does not
    restate it. pnr lays the default width, narrows a neck only where
    the pad needs it, and narrows a connection toward its least width
    only along the runs where the default does not fit. (c)
    [0e196a7, 8ee0c9b; D4]
13. **Tracks end on copper**: each end on a pad's center, a track or a
    via of its net; never on a pour alone, whose fill moves with every
    later edit. (c, the "ends on no copper" half) [pcbxy pcb.5]
14. **Failure is loud and leaves nothing**: a connection with no way, or
    a hint that shut the only way, is named with what stood in it, and
    nothing is written over the source. [925f690, 47bb8fe; rule 5]
15. **Placement**: courtyards never overlap on a side; parts clear of
    the edge (but a part overedge), screw keep-outs, holes by
    holegap and keepout areas; an existing part never moves; the
    designator's rule place is legal; a decoupling capacitor stands at
    the pin it decouples, turned to bring its pad nearest, its ground
    via at its ground pad. [old pcbplace.1, pcb.5 Placement, pcb-howto.7
    Practice; a7e1559, 8e97d2d]
16. **A hint that blocks fails the run**: a hint that keeps the only
    way of a connection shut is a fault naming its line, never silently
    dropped. [925f690 dropped and warned; pnr has no marks to remember
    a drop; D5]

Lessons that no longer apply, and why: blocks and rounds, kept/anew,
unsettled and unmet marks, stale block copper (744f9ea, 28e7977,
ab61089, fb22361): all were state between runs; pnr has none.
Pass/clear/hop/on (old pcb.5 Copper): replaced by `keepout` and
`layer` hints, or by drawing the track by hand.

## 5. The shared library

pcbcheck stays a separate program and the only judge. pnr links only
the board library that pcbcheck, pcbgerber, pcbvec and the rest
already share (Makefile LIB on pcbxy: util stroke schsrc pgon pcbsrc
pcbshape pcbplot):

- **src/pcbsrc.c, pcbsrc.h**: the parser (pcb_read, pcb_add_lib),
  netlist and footprints, nets and their pads (pcb_net_of, struct
  pcb_net with class width and clearance), pads where they stand
  (pcb_spot, pcb_spot_oval, pcb_part_pt), courtyards (pcb_court,
  pcb_courts_meet, pcb_court_dist), the edge (pcb_edge_dist), screw
  keep-outs (pcb_keepout, pcb_npth_keepout), soldered pads and mask
  openings (pcb_soldered, pcb_opening).
- **src/pcbshape.c**: pours as filled (pcb_pours, pcb_free_pours),
  thermals (pcb_spoked, pcb_spokes_joined, pcb_pad_pieces), drills
  (pcb_drills), keepout areas (pcb_ruleareas), the silkscreen and
  designators (pcb_silk, pcb_ref_box).
- **src/pgon.c, pgon.h**: polygon sets (pg_op, pg_open, pg_piece_at).

What pnr needs that does not exist yet as a library function:

1. **The copper model and its distances**, now static in pcbcheck.c:
   struct item, pad_item, gather, seg_dist, seg_seg, seg_box, gap,
   hole_gap, disk_gap, same_layer, and the pair test (clearance as the
   larger of the two nets' clearances, holegap). Move to a new
   `src/pcbcopper.c` used by both; pcbcheck's verdicts must not change.
2. **Connectivity**: find, join, join_pour, joined_pins, tied, as one
   function giving each item and pour piece its piece of the net.
3. **The graze rule**: in pcbcheck since the merge 0ce967c (D1); to
   be callable from the library, not static in pcbcheck.c.
4. **The shape test**: pcbcheck's check of track shape (run angles,
   pad exits, stubs; D2), callable from the library so pnr validates
   each candidate with the same test.
5. **The fault kind flag** of pcbcheck (D3), and a stable kind word for
   "part not placed" and "net in pieces".
6. **The other per-item checks** pnr validates with: drills (drillgap),
   mask (maskweb, viagap), keep_of and keepouts, end_meets, now static
   in pcbcheck.c.
7. **A local pour refill**: pcb_pours fills every pour of the board
   from the source; pnr needs to refill one pour within a window round
   a candidate, with extra items not yet in struct pcb, and get the
   same answer as the full fill there.
8. **Reading an incomplete board**: pcb_read faults each part with no
   `part` line ("no part statement places it"); pnr needs a flag that
   leaves such parts unplaced without a fault, and adds parts and
   copper to a struct pcb in memory.
9. **Footprints of unplaced parts**: the coordinate format names a
   footprint only on a `part` line, so pnr needs a footprint lookup by
   name (the reader's footprint loader, now internal to pcbsrc.c),
   keyed from pnrhint's `footprint` statements.

## 6. Test plan

No test suite goes into the repo (project rule); this is a procedure
run by hand on copies, in the scratchpad, with each pnr and pcbcheck
run inside a capped scope (`systemd-run --user --scope
--slice=heavy.slice -p MemoryMax=4G -p MemorySwapMax=0 -p
OOMPolicy=kill`).

### Corpus and its state (checked 2026-12-16)

| Board | Source (read only) | Lines |
|-------|--------------------|-------|
| front_panel | fp.pcb | 73: 13 parts, 15 tracks, 1 via, 2 pours |
| power_test | power_test.pcb | 397: 85 parts, 111 tracks, 27 vias, 4 pours |
| dsp_test | dsp_xy.pcb | 1376: 239 parts, 557 tracks, 289 vias, 21 pours, 6 layers |

front_panel and power_test are in the coordinate format, their
gerbers identical to the old tools'. dsp_test's converted board lies
in another session's scratchpad; it has everything but the inner
planes, which branch plane is adding, so until then its plane nets
are joined by pnr's own tracks and the variants that delete them say
little. Its `netlist out/dsp_test.nl` resolves in a copy of
dsp_test with dsp_xy.pcb put beside
dsp_test.pcb. Order of use: front_panel (smallest), power_test,
dsp_test (most layers, finest pitch).

### Procedure, per board

1. Copy into a scratch directory: `cp -rL BOARD_DIR $SCRATCH/NAME`
   (for dsp_test, then `cp` dsp_xy.pcb into it). Run
   pcbcheck on the copy; it must be clean, else record the faults and
   stop (pnr's gate cannot pass a board that fails without it).
2. Idempotence: `pnr NAME.pcb` on the clean copy appends nothing,
   exits 0.
3. Variants, each from a fresh copy:
   a. every `track` and `via` line deleted;
   b. the tracks and vias of one net deleted, for each net in turn
      (`awk '$1=="track"||$1=="via"' | cut -d' ' -f2 | sort -u`);
   c. a fifth of the track lines deleted, chosen by a fixed seed;
   d. the `part` lines of the decoupling capacitors and their
      tracks deleted, with a hint file of `footprint` and `near` lines
      (placement);
   e. a hint file with `skip` and `first` lines, to see them obeyed.
4. On each variant: pnr exits 0; pcbcheck on the result passes (pnr
   says so, and it is run again by hand); the input is a byte prefix of
   the output (`cmp -n`); a second pnr run appends nothing; two runs on
   the same input give identical output.
5. Quality, compared with the original board, not a pass criterion:
   track length and vias per net (`pcbcheck -l`), run time and steps
   from pnr's own report, and a look in pcbview at each net pnr laid.
6. A failure is a pnr bug or a missing rule, root-caused and fixed in
   pnr (or in the shared library, keeping pcbcheck's verdicts), then
   the whole procedure is rerun on every board.

## 7. Decisions (the user's answers to the spec's questions)

- **D1. Graze rule.** Restored in pcbcheck; main's merge 0ce967c
  carries it. pnr and pcbcheck judge joints alike.
- **D2. Track shape.** pcbcheck checks it, so hand-drawn tracks follow
  it too; pnr validates its candidates with the same test.
- **D3. Fault kinds.** pcbcheck gets a flag that prints a kind word per
  fault; pnr's pre-check and its "(before pnr)" marks use it.
- **D4. Widths.** A class width is a default, not a minimum; necks into
  pads may be narrower; a separate per-net least width exists (the old
  `width NET W min M`). pcb.5 defines them; pnr.1, pnrhint.5 and this
  note refer to it.
- **D5. A blocking hint.** A hint that blocks the only route makes pnr
  fail and name the hint.
- **D6. In place.** pnr replaces board.pcb in place on success.
- **D7. Pour nets.** A via into the pour is one way to join a pour
  net's pad, not one via per pad: it competes with tracks in the
  spanning tree like any other join.
- **D8. Placement.** Greedy placement of a few parts first; groups
  later, if ever.
