#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrpocket.sh -- A case of make test: pnr gives up soon a way that
# would cost too much under another net's pour
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrpocket.sh dir, from the directory of PliEDA: a pad
# in a pocket walled by a wide track of another net on top, a pour of
# a third net over all the bottom, and the pad it is to join 38 mm off:
# a way out under the wall costs more than the bound, so pnr tells no
# way, within 2 s of processor time, not searching all the board within
# the bound before it gives up.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'EOF'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
part R3 resistor value 1K footprint r0603 swap 1,2 name c.r3
part R4 resistor value 1K footprint r0603 swap 1,2 name c.r4
net A R1.1 R2.1
net B R3.1 R3.2
net GND R4.1 R4.2
net C R1.2
net D R2.2
EOF
cat >c.pcb <<'EOF'
netlist c.nl
board 0 0 60 30
rule fiducials 0
part c.r1 12 15
part c.r2 50 15
part c.r3 30 4
part c.r4 40 26
ref c.r1 off
ref c.r2 off
ref c.r3 off
ref c.r4 off
track B top 29.175 4 30.825 4
track B top 29.175 4 19 4 19 7
track B top 19 7 5 7 5 23 19 23 19 7 width 6
track GND top 39.175 26 40.825 26
pour GND bottom 0 0 60 0 60 30 0 30
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
EOF
"$top/build/test/trun" 2 300 "$top/build/pnr" -L "$top/lib" c.pcb >got 2>&1
st=$?
[ $st = 1 ] || { echo "case pnrpocket: status $st, not 1: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: A: c.r1.1 to c.r2.1: no way' got ||
	{ echo "case pnrpocket: no way not told: $(grep -m1 -v ' note: ' got)"; exit 1; }
exit 0
