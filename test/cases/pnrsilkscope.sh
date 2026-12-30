#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrsilkscope.sh -- A case of make test: pnr -g leaves old silk faults
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrsilkscope.sh dir, from the directory of PliEDA: four
# placed resistors outside the group, two whose designators overlap
# (a silk fault the board has before), one whose designator lies where
# a hint places a part of the group, and one with no ref statement; and
# two of the group to place.  pnr -g of the group leaves the two
# overlapping designators where they are, moves the one the new part
# puts at fault (told out of the groups) and gives the fourth no ref
# statement; without -g, one of the two overlapping moves.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.g.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.g.r2
part R3 resistor value 1K footprint r0603 swap 1,2 name c.o.r1
part R4 resistor value 1K footprint r0603 swap 1,2 name c.o.r2
part R5 resistor value 1K footprint r0603 swap 1,2 name c.o.r3
part R6 resistor value 1K footprint r0603 swap 1,2 name c.o.r4
net A R1.1 R2.1
net B R1.2 R2.2
net C R3.1 R4.1
net D R3.2 R4.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 24 14
rule fiducials 0
part c.o.r1 16 3
part c.o.r2 16 6
ref c.o.r1 16 9
ref c.o.r2 16.5 9
part c.o.r3 5 3
ref c.o.r3 5 4.9
part c.o.r4 10 9
track C top 15.175 3 15.175 6
track D top 16.825 3 16.825 6
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
cat >c.pnr <<'END'
near c.g.r1 c.o.r3 up 0
END
t="$top/build/test/trun 20 300 $top/build/pnr -L $top/lib -h c.pnr"
ck="$top/build/test/trun 5 300 $top/build/pcbcheck -k -L $top/lib"
old='the designator of c.o.r1 (R3) overlaps the designator of c.o.r2 (R4)'

# The board before: the old fault, none of R5.
$ck c.pcb >chk 2>&1
grep -q "$old" chk ||
	{ echo "case pnrsilkscope: the board has no old silk fault: $(grep -m1 '^silk' chk)"; exit 1; }
! grep -q '^silk .*(R5)' chk ||
	{ echo "case pnrsilkscope: R5 at fault before: $(grep -m1 '(R5)' chk)"; exit 1; }

# With -g: the old fault stays, R5 moves, R6 gets no ref statement.
cp c.pcb g.pcb
$t -g c.g g.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrsilkscope: -g c.g status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: 2 parts placed' got ||
	{ echo "case pnrsilkscope: -g c.g: $(tail -1 got)"; exit 1; }
grep -q '^ref c.o.r1 16 9$' g.pcb && grep -q '^ref c.o.r2 16.5 9$' g.pcb &&
	! grep -q 'c.o.r[12] (R[34]): its designator moved' got ||
	{ echo "case pnrsilkscope: -g c.g moves a designator of an old fault: $(grep -m1 'c.o.r[12] ' got)"; exit 1; }
grep -q '^pnr: c.o.r3 (R5): its designator moved off a silk fault, out of the groups$' got &&
	! grep -q '^ref c.o.r3 5 4.9$' g.pcb ||
	{ echo "case pnrsilkscope: -g c.g does not move the designator of a new fault"; exit 1; }
! grep -q '^ref c.o.r4' g.pcb ||
	{ echo "case pnrsilkscope: -g c.g gives c.o.r4 a ref statement"; exit 1; }
$ck g.pcb >chk 2>&1
grep -q "$old" chk && ! grep -q '^silk .*(R5)' chk ||
	{ echo "case pnrsilkscope: the result's check: $(grep -m1 '^silk' chk)"; exit 1; }

# Without -g: one of the two overlapping designators moves.
cp c.pcb n.pcb
$t n.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrsilkscope: no -g: status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
$ck n.pcb >chk 2>&1
! grep -q "$old" chk ||
	{ echo "case pnrsilkscope: no -g leaves the old silk fault"; exit 1; }
exit 0
