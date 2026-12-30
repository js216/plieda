#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrwall.sh -- A case of make test: pnr gives up soon a way into a
# wall of vias whose gaps only together they close
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrwall.sh dir, from the directory of PliEDA: a pad in
# a square 20 mm a side walled by vias of another net 1.25 mm apart on
# top, too near for a track between two of them though not one alone,
# and a track of that net round it on the bottom, and the pad it is to
# join 47 mm off outside: pnr tells no way within 1.5 s of processor
# time, not searching all the board outside before it gives up.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'X'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
part R3 resistor value 1K footprint r0603 swap 1,2 name c.r3
net A R1.1 R2.1
net B R3.2
net C R1.2
net D R2.2
net E R3.1
X
{
	cat <<'X'
netlist c.nl
board 0 0 70 26
rule fiducials 0
part c.r1 8 13
part c.r2 55 13
part c.r3 42 13
ref c.r1 off
ref c.r2 off
ref c.r3 off
X
	# The vias, 16 a side, up the left, along the top, down the right
	# and back along the bottom.
	awk 'BEGIN {
		for (k = 0; k < 64; k++) {
			s = int(k / 16)
			t = (k % 16) * 1.25
			x = s == 0 ? 45 : s == 1 ? 45 + t : s == 2 ? 65 : 65 - t
			y = s == 0 ? 3 + t : s == 1 ? 23 : s == 2 ? 23 - t : 3
			printf "via B %.3f %.3f\n", x, y
		}
	}'
	cat <<'X'
track B bottom 45 3 45 23 65 23 65 3 45 3
track B top 42.825 13 45 13
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
X
} >c.pcb
"$top/build/test/trun" 1.5 300 "$top/build/pnr" -L "$top/lib" c.pcb >got 2>&1
st=$?
[ $st = 1 ] || { echo "case pnrwall: status $st, not 1: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: A: c.r1.1 to c.r2.1: no way' got ||
	{ echo "case pnrwall: no way not told: $(grep -m1 -v ' note: ' got)"; exit 1; }
exit 0
