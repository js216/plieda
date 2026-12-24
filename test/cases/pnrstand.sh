#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrstand.sh -- A case of make test: pnr -g past a fault outside
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrstand.sh dir, from the directory of PliEDA: two
# placed resistors outside the group, one with a track of its net
# ending on no copper, and two of the group to place: pnr -g of the
# group places and joins them, exits 0 and tells the standing fault
# (before pnr); without -g, or with -g of the other group, pnr stops on
# it; a like fault of a group part, or a fault of the board as a whole
# (a fab key missing), stops pnr -g of the group too.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.g.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.g.r2
part R3 resistor value 1K footprint r0603 swap 1,2 name c.o.r1
part R4 resistor value 1K footprint r0603 swap 1,2 name c.o.r2
net A R1.1 R2.1
net B R1.2 R2.2
net C R3.1 R4.1
net D R3.2 R4.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 20 12
rule fiducials 0
part c.o.r1 15 3
part c.o.r2 15 8
ref c.o.r1 off
ref c.o.r2 off
track C top 14.175 3 14.175 8
track D top 15.825 3 15.825 8
track D top 15.825 3 17.5 3
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
t="$top/build/test/trun 20 300 $top/build/pnr -L $top/lib"
stand='a track of D ends on no copper at 17.500 3.000'

# Outside the group: placed, joined, told (before pnr), exit 0.
cp c.pcb o.pcb
$t -g c.g o.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrstand: -g c.g status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q "^o.pcb:10: $stand (before pnr)\$" got ||
	{ echo "case pnrstand: -g c.g does not tell the standing fault"; exit 1; }
grep -q '^pnr: 2 parts placed, 2 tracks' got ||
	{ echo "case pnrstand: -g c.g: $(tail -1 got)"; exit 1; }
"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -k -g c.g -L "$top/lib" \
	o.pcb >chk 2>&1
st=$?
[ $st = 0 ] && ! grep -q -v '^note ' chk ||
	{ echo "case pnrstand: the group's check after, status $st: $(grep -m1 -v '^note ' chk)"; exit 1; }

# Without -g, and with -g of the group the fault is in: stopped.
for g in none c.o; do
	cp c.pcb n.pcb
	if [ $g = none ]; then
		$t n.pcb >got 2>&1
	else
		$t -g $g n.pcb >got 2>&1
	fi
	st=$?
	[ $st = 1 ] && grep -q "^n.pcb:10: $stand\$" got &&
		grep -q 'faults pnr cannot mend; nothing done' got &&
		cmp -s c.pcb n.pcb ||
		{ echo "case pnrstand: $g: status $st, not stopped: $(tail -1 got)"; exit 1; }
done

# A fault of a group part, and one of the board as a whole: stopped.
{
	cat c.pcb
	echo 'part c.g.r1 5 3'
	echo 'track A top 4.175 3 2 3'
} >p.pcb
sed '/^fab Impedance/d' c.pcb >b.pcb
for f in p b; do
	cp $f.pcb s.pcb
	$t -g c.g s.pcb >got 2>&1
	st=$?
	[ $st = 1 ] && grep -q 'faults pnr cannot mend; nothing done' got &&
		! grep -q "$stand" got && cmp -s $f.pcb s.pcb ||
		{ echo "case pnrstand: $f: status $st, not stopped: $(tail -1 got)"; exit 1; }
done
exit 0
