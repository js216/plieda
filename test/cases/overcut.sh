#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# overcut.sh -- A case of make test: a way starts exactly on its own track
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/overcut.sh dir, from the directory of PliEDA: the first
# group of a random board (seed 385843700), where the way to the
# resistor's second pad runs from the net's copper along the track to
# its first pad and leaves it where that track turns.  pnr -g of the
# group exits 0, pcbcheck finds no fault but the second group
# unplaced, and no corner of a track of N2 at a right angle where a cut
# at 45 degrees fits: the way starts exactly where it leaves the track,
# not 0.000001 mm past, and its first corner is cut.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'EOF2'
part C3 c_polarized value 47uF footprint tant_6032 name c.g1.p3
part C6 capacitor value 10pF footprint c0603 swap 1,2 name c.g1.p6
part C7 c_polarized value 47uF footprint tant_6032 name c.g2.p7
part C8 capacitor value 1uF footprint c0603 swap 1,2 name c.g2.p8
part D2 diode value 1N4148 footprint sod123 name c.g1.p2
part D4 diode value 1N4148 footprint sma name c.g1.p4
part R1 resistor value 4.7K footprint r1206 swap 1,2 name c.g1.p1
part R5 pot value 10K footprint trim3314j name c.g1.p5
part U9 timer value LMC555 footprint soic8 table lmc555 pins RST:4,TRIG:2,CTL:5,OUT:3,DIS:7,THRES:6,V+:8,GND:1 types 4:in,2:in,3:out,7:oc,6:in,8:pwrin,1:pwrin tablepins GND:1,TRIG:2,OUT:3,RST:4,CTL:5,THRES:6,DIS:7,V+:8 name c.g2.p9
net N2 C3.2 R1.1 R1.2 U9.5
net N3 C3.1 D4.1 R5.1 R5.3
net N4 D2.2 D4.2
net N5 C6.2 D2.1 R5.2
net N8 C7.1 U9.2 U9.4 U9.6
labels N2 4
labels N3 4
labels N4 2
labels N5 3
labels N8 4
pin C6.1 -
pin C7.2 nc
pin C8.1 -
pin C8.2 nc
pin U9.3 nc
pin U9.7 -
pin U9.8 -
pin U9.1 nc
group c.g1
group c.g2
group board
EOF2
cat >c.pcb <<'EOF2'
netlist c.nl
board 0 0 50.1 49.0
layers 4
rule fiducials 0
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
fab Stackup 1 oz copper, 0.2 mm prepreg, 1.2 mm core, 0.2 mm prepreg
EOF2
cp c.pcb g.pcb
"$top/build/test/trun" 20 300 "$top/build/pnr" -L "$top/lib" -g c.g1 g.pcb \
	>got 2>&1
st=$?
[ $st = 0 ] || { echo "case overcut: pnr status $st, not 0: $(tail -1 got)"; exit 1; }
"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -k -L "$top/lib" g.pcb \
	>chk 2>&1
grep -v -e '^note ' -e '^warning ' -e '^silk ' -e '^unplaced .* c\.g2\.' chk \
	>bad
[ ! -s bad ] ||
	{ echo "case overcut: pcbcheck finds: $(head -1 bad | cut -c1-200)"; exit 1; }
grep 'cut at 45 degrees fits' chk >bad
[ ! -s bad ] ||
	{ echo "case overcut: $(head -1 bad | cut -c1-200)"; exit 1; }
grep '^track N2 .*[0-9]\.[0-9][0-9][0-9][0-9][0-9][1-9]\>' g.pcb >bad
[ ! -s bad ] ||
	{ echo "case overcut: a point off its place: $(head -1 bad)"; exit 1; }
exit 0
