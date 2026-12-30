#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# neckown.sh -- A case of make test: a neck starts on its net's copper
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/neckown.sh dir, from the directory of PliEDA: a
# resistor of both pins on net A, its pads joined by a track, and one
# of the group placed to join, its way a neck past the second pad: pnr -g
# of the group exits 0, pcbcheck finds no fault, and each track of A
# is needed, the net in pieces without it: the neck starts in the
# second pad, not in the first, back over the track joining them.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part C2 capacitor value 10pF footprint c0805 swap 1,2 name c.o.c2
part C4 capacitor value 10pF footprint c0201 swap 1,2 name c.o.c4
part R5 resistor value 100R footprint r1206 swap 1,2 name c.o.r5
part R6 resistor value 4.7K footprint r0201 swap 1,2 name c.o.r6
part R10 resistor value 49.9 footprint r0603 swap 1,2 name c.g.r10
part U8 reg value REF3025 footprint sot23_3 table ref3025 pins IN:1,OUT:2,GND:3 types 1:pwrin,2:pwrout,3:pwrin tablepins IN:1,OUT:2,GND:3 name c.o.u8
net A C2.1 C2.2 C4.1 R5.1 R5.2 R6.1 R6.2 R10.1 R10.2
net B C4.2
net C U8.2 U8.3
pin U8.1 -
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 36.6 24.4
layers 4
rule fiducials 0
part c.o.c2 18.3 12.2
part c.o.r5 18.3 14.35
part c.o.r6 20.35 12.2 rot 90
part c.o.c4 20.35 10.95 rot 270
part c.o.u8 21.4 14.05 rot 90
part c.g.r10 22.2 11.85
ref c.o.c2 off
ref c.o.r5 off
ref c.o.r6 off
ref c.o.c4 off
ref c.o.u8 off
ref c.g.r10 off
track A top 20.35 11.875 20.35 12.525
track A top 20.35 11.875 20.35 11.25
track A top 19.25 12.525 20.35 12.525
track A top 19.25 14.2 19.25 12.2
track A top 17.35 12.2 19.25 12.2
track A top 17.35 12.2 16.5 12.2 16.5 12.9 16.8375 13.2375
track A top 16.8375 13.2375 16.8375 14.35 width 0.15
track C top 23.3 14.05 22.6 14.05 22.35 14.3 22.35 16.325
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
fab Stackup 1 oz copper, 0.2 mm prepreg, 1.2 mm core, 0.2 mm prepreg
END
# The faults pcbcheck finds in board $1 into chk, not its notes,
# warnings and silkscreen; the count of those that are A in pieces on stdout.
check() {
	"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -k -L "$top/lib" \
		"$1" 2>&1 | grep -v -e '^note ' -e '^warning ' -e '^silk ' >chk
	grep -c '^pieces .* of A' chk
}

cp c.pcb g.pcb
"$top/build/test/trun" 20 300 "$top/build/pnr" -L "$top/lib" -g c.g g.pcb \
	>got 2>&1
st=$?
[ $st = 0 ] || { echo "case neckown: pnr status $st, not 0: $(tail -1 got)"; exit 1; }
[ "$(check g.pcb)" = 0 ] && [ ! -s chk ] ||
	{ echo "case neckown: pcbcheck finds: $(head -1 chk | cut -c1-200)"; exit 1; }
# Each track of A, by its line, the one joining the pads too.
grep -n '^track A ' g.pcb | while IFS=: read -r i l; do
	sed "${i}d" g.pcb >w.pcb
	[ "$(check w.pcb)" -gt 0 ] ||
		{ echo "case neckown: A is joined without line $i: $l"; exit 1; }
done || exit 1
grep -q -v -x -F -f c.pcb g.pcb ||
	{ echo "case neckown: pnr lays nothing"; exit 1; }
exit 0
