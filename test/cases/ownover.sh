#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# ownover.sh -- A case of make test: a way starts where it crosses its own
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/ownover.sh dir, from the directory of PliEDA: net N2
# joined by hand from the first capacitor's pad round by the second to
# the transistor, and a group of two parts to place and join: its way
# from the comparator to the transistor runs past the first capacitor,
# and the way from that capacitor's pad to the header runs beside it,
# overlapping it, and crosses it.  pnr -g of the group exits 0, pcbcheck
# finds no fault, and each track of N2 is needed, the net in pieces
# without it: the way to the header starts where it crosses the other.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'EOF'
part C1 capacitor value 100nF footprint c1206 swap 1,2 name c.g1.p1
part C5 capacitor value 10pF footprint c0603 swap 1,2 name c.g1.p5
part J7 conn_01x05 value HDR5 footprint pinheader_1x05 pins Pin_1:1,Pin_2:2,Pin_3:3,Pin_4:4,Pin_5:5 name c.g2.p7
part Q2 s2n7002 value 2N7002 footprint sot23 pins g:1,s:2,d:3 types 1:in name c.g1.p2
part U6 comp2 value LM393 footprint so8 table lm393 pins INA+:3,INA-:2,OUTA:1,INB+:5,INB-:6,OUTB:7,V+:8,GND:4 types 3:in,2:in,1:oc,5:in,6:in,7:oc,8:pwrin,4:pwrin tablepins OUTA:1,INA-:2,INA+:3,GND:4,INB+:5,INB-:6,OUTB:7,V+:8 name c.g2.p6
net N10 J7.3 J7.5 U6.3
net N11 U6.1 U6.4 U6.6 U6.7
net N2 C1.1 C5.1 J7.2 Q2.1 U6.5
net N5 C1.2 C5.2
labels N10 3
labels N11 4
labels N2 5
labels N5 2
pin J7.1 -
pin J7.4 nc
pin Q2.2 nc
pin Q2.3 -
pin U6.2 nc
pin U6.8 -
group c.g1
group c.g2
group board
EOF
cat >c.pcb <<'EOF'
netlist c.nl
board 0 0 30.6 43.2
rule fiducials 0
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
part c.g1.p1 15.3 21.6
part c.g1.p5 15.3 23.5
part c.g1.p2 11.85 24.45 rot 180
ref c.g1.p1 12.25 22
ref c.g1.p5 15.3 24.95
ref c.g1.p2 11.85 26.875
track N2 top 13.825 21.6 14.775 21.6 14.775 22.45 14.525 22.7 14.525 23.5
track N2 top 14.525 23.5 12.7875 23.5
track N5 top 16.775 21.6 16.775 22.95 16.875 23.05 16.875 23.5 16.075 23.5
part c.g2.p7 10.2 19.95
part c.g2.p6 15.7 16.6 rot 90
ref c.g2.p7 10.2 22.445
ref c.g2.p6 19.25 20.75
EOF
# The faults pcbcheck finds in board $1 into chk, not its notes,
# warnings and silkscreen; the count of those that are N2 in pieces on
# stdout.
check() {
	"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -k -L "$top/lib" \
		"$1" 2>&1 | grep -v -e '^note ' -e '^warning ' -e '^silk ' >chk
	grep -c '^pieces .* of N2' chk
}

cp c.pcb g.pcb
"$top/build/test/trun" 20 300 "$top/build/pnr" -L "$top/lib" -g c.g2 g.pcb \
	>got 2>&1
st=$?
[ $st = 0 ] || { echo "case ownover: pnr status $st, not 0: $(tail -1 got)"; exit 1; }
[ "$(check g.pcb)" = 0 ] && [ ! -s chk ] ||
	{ echo "case ownover: pcbcheck finds: $(head -1 chk | cut -c1-200)"; exit 1; }
# Each track of N2, by its line, those laid by hand too.
grep -n '^track N2 ' g.pcb | while IFS=: read -r i l; do
	sed "${i}d" g.pcb >w.pcb
	[ "$(check w.pcb)" -gt 0 ] ||
		{ echo "case ownover: N2 is joined without line $i: $l"; exit 1; }
done || exit 1
[ "$(grep -c '^track N2 ' g.pcb)" -gt "$(grep -c '^track N2 ' c.pcb)" ] ||
	{ echo "case ownover: pnr lays no track of N2"; exit 1; }
exit 0
