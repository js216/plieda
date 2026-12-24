#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# stub.sh -- A case of make test: a turn in a pad's mask opening
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/stub.sh dir, from the directory of PliEDA: a track
# that turns 0.03 mm past one pad's edge, inside its mask opening
# (rule maskmargin 0.05), and 0.1 mm past the other's, outside it, both
# under its width 0.25: pcbcheck notes the first turn and tells
# nothing of the second, no fault of either; stub, which checks pnr's
# stricter rule (pnr(1)), tells both.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.1 R2.1
net B R1.2 R2.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 10 8
rule fiducials 0
rule maskmargin 0.05
part c.r1 3 2
part c.r2 3 5
ref c.r1 off
ref c.r2 off
track A top 2.175 2 2.175 2.505 1 2.505 1 4.425 2.175 4.425 2.175 5 width 0.25
track B top 3.825 2 3.825 5
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
t="$top/build/test/trun 5 300"
$t "$top/build/pcbcheck" -k -L "$top/lib" c.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v '^note ' got ||
	{ echo "case stub: pcbcheck status $st: $(grep -v -m1 '^note ' got)"; exit 1; }
grep 'turns [0-9.]* mm past the edge' got >turns
[ "$(wc -l <turns)" = 1 ] &&
	grep -q 'c.pcb:9: note: a track of A turns 0.030 mm past the edge of .*, inside its mask opening (0.050) at 2.175 2.505$' turns ||
	{ echo "case stub: pcbcheck notes otherwise: $(head -1 turns)"; exit 1; }
$t "$top/build/test/stub" -L "$top/lib" c.pcb >got 2>err
st=$?
[ $st = 1 ] || { echo "case stub: stub status $st, not 1"; exit 1; }
cat >want <<'END'
c.pcb:9: a track of A turns 0.0300 mm past the edge of R1.1, under its width 0.250, at 2.175 2.505
c.pcb:9: a track of A turns 0.1000 mm past the edge of R2.1, under its width 0.250, at 2.175 4.425
END
cmp -s want got || { echo "case stub: stub tells otherwise: $(diff want got | grep -m1 '^[<>]')"; exit 1; }
exit 0
