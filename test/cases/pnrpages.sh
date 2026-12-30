#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrpages.sh -- A case of make test: pnr searching the whole of a
# board of four layers keeps within its memory
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrpages.sh dir, from the directory of PliEDA: as
# pnrlower, a pad walled in by vias of another net and a track of it,
# and the pad it is to join far off outside, on a board of four layers
# 80 by 110 mm that the searches widen to: pnr tells no way within
# 8 s of processor time and 70 MB (it took 164 MB when the lattice
# was held whole).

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
board 0 0 80 110
layers 4
rule fiducials 0
part c.r1 8 100
part c.r2 65 20
part c.r3 52 20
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
			x = s == 0 ? 55 : s == 1 ? 55 + t : s == 2 ? 75 : 75 - t
			y = s == 0 ? 10 + t : s == 1 ? 30 : s == 2 ? 30 - t : 10
			printf "via B %.3f %.3f\n", x, y
		}
	}'
	cat <<'X'
track B bottom 55 10 55 30 75 30 75 10 55 10
track B top 52.825 20 55 20
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
fab Stackup 1 oz copper, 0.2 mm prepreg, 1.2 mm core, 0.2 mm prepreg
X
} >c.pcb
"$top/build/test/trun" 8 70 "$top/build/pnr" -L "$top/lib" c.pcb >got 2>&1
st=$?
msg=$(grep -m1 '^trun:' got || grep -m1 -v ' note: ' got)
[ $st = 1 ] || { echo "case pnrpages: status $st, not 1: $msg"; exit 1; }
grep -q '^pnr: A: c.r1.1 to c.r2.1: no way' got ||
	{ echo "case pnrpages: no way not told: $(grep -m1 -v ' note: ' got)"; exit 1; }
exit 0
