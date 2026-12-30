#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# rayout.sh -- A case of make test: a way ends at its goal's copper
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/rayout.sh dir, from the directory of PliEDA: net GND
# joined by hand from a transistor's pad by a track to a second
# transistor's pad and on to two capacitors, and a capacitor of a
# group to join to it, its search in a window that leaves out that
# track and the first pad.  pnr -g of the group exits 0, pcbcheck
# finds no fault, and each track of GND is needed, the net in pieces
# without it: the way ends in the second transistor's pad, not run in
# to the first from past it, along that track.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'EOF'
part C11 capacitor value 100nF footprint c0603 swap 1,2 name c.g3.p11
part C12 capacitor value 100nF footprint c0603 swap 1,2 name c.g3.p12
part C16 capacitor value 1uF footprint c0402 swap 1,2 name c.g3.p16
part C20 c_polarized value 47uF footprint tant_6032 name c.g4.p20
part Q3 s2n7002 value 2N7002 footprint sot23 pins g:1,s:2,d:3 types 1:in name c.g2.p3
part Q5 q_npn_bec value MMBT3904 footprint sot23 pins b:1,e:2,c:3 types 1:in name c.g2.p5
part Q7 q_npn_bec value MMBT3904 footprint sot23 pins b:1,e:2,c:3 types 1:in name c.g2.p7
class power width 0.3
net GND global class power C11.1 C16.1 C20.1 Q5.2 Q7.3
net N18 C11.2 C12.1 C12.2
net N4 C20.2 Q3.3 Q7.2
labels GND 5
labels N18 3
labels N4 3
pin C16.2 nc
pin Q3.1 -
pin Q3.2 nc
pin Q5.1 -
pin Q5.3 -
pin Q7.1 -
group c.g2
group c.g3
group c.g4
group board
EOF
cat >c.pcb <<'EOF'
netlist c.nl
board 0 0 53.1 45.5
rule fiducials 0
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
part c.g2.p3 35.6 22.75 rot 180
part c.g2.p7 35.6 26.15
part c.g2.p5 39.25 25.65 rot 270
ref c.g2.p3 34.5 20.25
ref c.g2.p5 41.75 25
ref c.g2.p7 32.75 27.25
track GND top 38.3 26.15 36.5375 26.15
track GND top 38.5 31.4 40.55 31.4 41.3 31.4
track GND top 38.5 31.4 38.5 29.7 38.3 29.5 38.3 26.5875
track N4 top 32.75 22.75 34.6625 22.75
track N4 top 32.75 22.75 32.75 24.95 33 25.2 34.6625 25.2
part c.g3.p11 42.05 29.5
part c.g3.p16 41.5 27.85 rot 270
part c.g3.p12 42.95 27.3 rot 90
ref c.g3.p12 41.5 23.5
ref c.g3.p11 44.75 29.5
ref c.g3.p16 40 29 rot 90
track GND top 41.5 29.5 41.5 28.33
track GND top 41.275 29.5 41.275 30.3 41.225 30.35 41.15 30.275 41.225 30.2 41.3 30.275 41.3 31.4
track N18 top 42.95 29.5 42.95 28.075
track N18 top 42.95 26.525 42.95 28.075
part c.g4.p20 41.45 21.6 rot 180
ref c.g4.p20 46.5 22.75
EOF
# The faults pcbcheck finds in board $1 into chk, not its notes,
# warnings and silkscreen; the count of those that are GND in pieces
# on stdout.
check() {
	"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -k -L "$top/lib" \
		"$1" 2>&1 | grep -v -e '^note ' -e '^warning ' -e '^silk ' >chk
	grep -c '^pieces .* of GND' chk
}

cp c.pcb g.pcb
"$top/build/test/trun" 20 300 "$top/build/pnr" -L "$top/lib" -g c.g4 g.pcb \
	>got 2>&1
st=$?
[ $st = 0 ] || { echo "case rayout: pnr status $st, not 0: $(tail -1 got)"; exit 1; }
[ "$(check g.pcb)" = 0 ] && [ ! -s chk ] ||
	{ echo "case rayout: pcbcheck finds: $(head -1 chk | cut -c1-200)"; exit 1; }
# Each track of GND, by its line, those laid by hand too.
grep -n '^track GND ' g.pcb | while IFS=: read -r i l; do
	sed "${i}d" g.pcb >w.pcb
	[ "$(check w.pcb)" -gt 0 ] ||
		{ echo "case rayout: GND is joined without line $i: $l"; exit 1; }
done || exit 1
[ "$(grep -c '^track GND ' g.pcb)" -gt "$(grep -c '^track GND ' c.pcb)" ] ||
	{ echo "case rayout: pnr lays no track of GND"; exit 1; }
exit 0
