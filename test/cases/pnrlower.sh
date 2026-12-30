#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrlower.sh -- A case of make test: pnr bounding long searches from
# below over a wide board keeps within its memory
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrlower.sh dir, from the directory of PliEDA: as
# pnrwall, a pad walled in by vias of another net and a track of it,
# and the pad it is to join far off outside, on a board 120 by 40 mm
# that the searches widen to, each long enough to bound from below:
# pnr tells no way within 3 s of processor time and 55 MB.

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
board 0 0 120 40
rule fiducials 0
part c.r1 8 20
part c.r2 105 20
part c.r3 92 20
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
			x = s == 0 ? 95 : s == 1 ? 95 + t : s == 2 ? 115 : 115 - t
			y = s == 0 ? 10 + t : s == 1 ? 30 : s == 2 ? 30 - t : 10
			printf "via B %.3f %.3f\n", x, y
		}
	}'
	cat <<'X'
track B bottom 95 10 95 30 115 30 115 10 95 10
track B top 92.825 20 95 20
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
"$top/build/test/trun" 3 55 "$top/build/pnr" -L "$top/lib" c.pcb >got 2>&1
st=$?
msg=$(grep -m1 '^trun:' got || grep -m1 -v ' note: ' got)
[ $st = 1 ] || { echo "case pnrlower: status $st, not 1: $msg"; exit 1; }
grep -q '^pnr: A: c.r1.1 to c.r2.1: no way' got ||
	{ echo "case pnrlower: no way not told: $(grep -m1 -v ' note: ' got)"; exit 1; }
exit 0
