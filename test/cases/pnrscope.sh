#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrscope.sh -- A case of make test: pnr -g makes the group's joins only
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrscope.sh dir, from the directory of PliEDA: a net of
# two placed resistors outside the group, not joined, and one of the
# group to place: pnr -g of the group joins its pad to one of them,
# leaves the two apart and exits 0, pcbcheck still finding the net in
# pieces; pnr of the whole board joins all three.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.g.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.o.r1
part R3 resistor value 1K footprint r0603 swap 1,2 name c.o.r2
net A R1.1 R2.1 R3.1
net B R1.2
net C R2.2
net D R3.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 30 12
rule fiducials 0
part c.o.r1 5 3
part c.o.r2 25 3
ref c.o.r1 off
ref c.o.r2 off
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
t="$top/build/test/trun 20 300 $top/build/pnr -L $top/lib"
check() {
	"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -k -L "$top/lib" \
		"$1" >chk 2>&1
	grep -c '^pieces ' chk
}

cp c.pcb g.pcb
$t -g c.g g.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrscope: -g c.g status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: 1 part placed, 1 track ' got ||
	{ echo "case pnrscope: -g c.g: $(tail -1 got)"; exit 1; }
[ "$(check g.pcb)" = 1 ] ||
	{ echo "case pnrscope: -g c.g does not leave the net in two pieces"; exit 1; }

cp c.pcb a.pcb
$t a.pcb >got 2>&1
st=$?
[ $st = 0 ] && [ "$(check a.pcb)" = 0 ] ||
	{ echo "case pnrscope: the whole board: status $st: $(tail -1 got)"; exit 1; }
exit 0
