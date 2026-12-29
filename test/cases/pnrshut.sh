#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrshut.sh -- A case of make test: pnr gives up a pad no way can enter
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrshut.sh dir, from the directory of PliEDA: a pad
# ringed close by a track of another net, so that no way runs in to it,
# and the pad it is to join 40 mm off on an empty board: pnr tells no
# way, within a second of processor time, not searching the board for
# a way in to it.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
part R3 resistor value 1K footprint r0603 swap 1,2 name c.r3
net A R1.1 R2.1
net B R3.1 R3.2
net C R1.2 R2.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 60 30
rule fiducials 0
part c.r1 10 10
part c.r2 50 10
part c.r3 5 10
ref c.r1 off
ref c.r2 off
ref c.r3 off
track B top 4.175 10 5.825 10 8.425 10
track B top 8.425 10 8.425 10.825 9.925 10.825 9.925 9.175 8.425 9.175 8.425 10
track C top 10.825 10 10.825 12 50.825 12 50.825 10
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
"$top/build/test/trun" 1 300 "$top/build/pnr" -L "$top/lib" c.pcb >got 2>&1
st=$?
[ $st = 1 ] || { echo "case pnrshut: status $st, not 1: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: A: c.r1.1 to c.r2.1: no way' got ||
	{ echo "case pnrshut: no way not told: $(grep -m1 -v ' note: ' got)"; exit 1; }
exit 0
