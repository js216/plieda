#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# cutouts.sh -- A case of make test: many cutouts, and slots round-ended
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/cutouts.sh dir, from the directory of PliEDA: a board
# of 12 edge notches checks clean.  A notch at the left edge whose
# corners are rounded to half its height, a slot round at its end, and
# one at the bottom edge rounded to half its width, with a part and a
# track on each one's centre line clear of it: clean too.  A track run
# into the slot is past the edge, and a round of more than half a
# cutout's narrower side is a fault.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.1 R2.1
net B R1.2 R2.2
END
cat >head <<'END'
netlist c.nl
board 0 0 20 30
rule fiducials 0
ref c.r1 off
ref c.r2 off
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
t="$top/build/test/trun 5 300 $top/build/pcbcheck -k -L $top/lib"
# clean NAME: pcbcheck finds nothing on NAME.pcb.
clean() {
	$t "$1.pcb" >got 2>err
	st=$?
	[ $st = 0 ] && ! grep -q -v '^note ' got ||
		{ echo "case cutouts: $1, status $st: $(grep -v -m1 '^note ' got)"; exit 1; }
}
{
	cat head
	echo "part c.r1 10 12"
	echo "part c.r2 10 18"
	echo "track A top 9.175 12 9.175 18"
	echo "track B top 10.825 12 10.825 18"
	for y in 3 7 11 15 19 23; do
		echo "cutout -1 $y 1 $((y + 2)) round 0.5"
		echo "cutout 19 $y 21 $((y + 2)) round 0.5"
	done
} >many.pcb
clean many
{
	cat head
	echo "cutout -1 13.95 2.5 16.05 round 1.05"
	echo "cutout 8.95 -1 11.05 2 round 1.05"
	echo "part c.r1 6 15"
	echo "part c.r2 10 8"
	echo "track A top 5.175 15 5.175 5 10 5 10 8 9.175 8"
	echo "track B top 6.825 15 12 15 12 8 10.825 8"
} >slot.pcb
clean slot
{
	cat slot.pcb
	echo "track A top 5.175 15 2 15"
} >into.pcb
$t into.pcb >got 2>err
st=$?
[ $st = 1 ] && grep -q '^edge into.pcb:19: .*past the edge' got ||
	{ echo "case cutouts: a track into the slot, status $st: $(grep -v -m1 '^note ' got)"; exit 1; }
{
	cat head
	echo "cutout -1 13.95 2.5 16.05 round 1.06"
} >over.pcb
$t over.pcb >got 2>err
grep -q '^source over.pcb:13: cutout: round R from 0 to half its narrower side$' err ||
	{ echo "case cutouts: round over half a side not a fault: $(head -1 err)"; exit 1; }
exit 0
