#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# botpad.sh -- A case of make test: pads on the far side of their part
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/botpad.sh dir, from the directory of PliEDA: an edge
# jack whose lands are on both sides (pad ... bottom, pcbfp(5)), a
# resistor on each side joined to it by tracks on that side.  The
# board is clean; the Gerbers have the far lands on the far side's
# copper, mask and paste (but the one of nopaste); without the bottom
# track of the signal the bottom resistor's pad joins nothing; the
# jack on the bottom has its far lands on the top; a part of the far
# side over a far land is a courtyard fault; and pnr routes to a land
# on the far side alone, pcbcheck clean after.

top=$(pwd)
cd "$1" || exit 2
mkdir footprints
cat >footprints/edge.fp <<'END'
# edge -- an edge jack, its lands on both sides
status untested
pad 1 rect 3 0 5 1.5
pad 1 rect 3 0 5 1.5 bottom
pad 2 rect 3 2.825 5 1.35
pad 2 rect 3 -2.825 5 1.35
pad 2 rect 3 2.825 5 1.35 bottom
pad 2 rect 3 -2.825 5 1.35 bottom nopaste
court -1 -3.8 6 3.8
silk 0.15 6 -3.7 6 3.7
# the jack's body fixes its way round
pin1 none
END
grep -v '^pad 1 rect 3 0 5 1.5$' footprints/edge.fp >footprints/edgeb.fp
cat >c.nl <<'END'
part J1 resistor value J footprint edge name c.j1
part R1 resistor value 50 footprint r0603 swap 1,2 name c.r1
part R2 resistor value 50 footprint r0603 swap 1,2 name c.r2
net SIG J1.1 R1.1 R2.1
net GND J1.2 R1.2 R2.2
END
fab='fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged'
cat >c.pcb <<END
netlist c.nl
board 0 0 16 10
rule fiducials 0
part c.j1 0 5 overedge
part c.r1 9 5 rot 90
part c.r2 9 5 rot 90 bottom
ref c.j1 off
ref c.r1 off
ref c.r2 off
track SIG top 5.5 5 9 5 9 4.175
track GND top 5.5 7.825 8.5 7.825 9 7.325 9 5.825
track SIG bottom 5.5 5 9 5 9 4.175
track GND bottom 5.5 7.825 8.5 7.825 9 7.325 9 5.825
$fab
END
ck="$top/build/test/trun 5 300 $top/build/pcbcheck -L $top/lib"
gb="$top/build/test/trun 5 300 $top/build/pcbgerber -L $top/lib"
$ck c.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v ' note: ' got ||
	{ echo "case botpad: a clean board, status $st: $(grep -v -m1 ' note: ' got)"; exit 1; }

# The flashes of a Gerber, sorted: X Y in micrometres.
flashes() {
	sed -n 's/^X\([-0-9]*\)Y\([-0-9]*\)D03\*$/\1 \2/p' "$1" |
		awk '{ print $1 / 1000, $2 / 1000 }' | sort
}
mkdir g
$gb -o g c.pcb >got 2>err || { echo "case botpad: pcbgerber: $(head -1 got)"; exit 1; }
lands='3000 2175
3000 5000
3000 7825
9000 4175
9000 5825'
for f in top bottom topmask bottommask toppaste; do
	[ "$(flashes g/$f.gbr)" = "$lands" ] ||
		{ echo "case botpad: $f.gbr flashes $(flashes g/$f.gbr | tr '\n' ,)"; exit 1; }
done
[ "$(flashes g/bottompaste.gbr)" = "$(echo "$lands" | grep -v '^3000 2175$')" ] ||
	{ echo "case botpad: bottompaste.gbr flashes $(flashes g/bottompaste.gbr | tr '\n' ,)"; exit 1; }

grep -v '^track SIG bottom' c.pcb >d.pcb
$ck d.pcb >got 2>err
grep -q '^d.pcb:6: pad c.r2.1 (R2) of SIG joins no other pad of its net at 9.000 4.175$' got ||
	{ echo "case botpad: the bottom signal track gone, not told: $(grep -v -m1 ' note: ' got)"; exit 1; }

sed 's/^part c.j1 0 5 overedge$/part c.j1 16 5 rot 180 bottom overedge/; /^track/d' c.pcb >b.pcb
mkdir gb
$gb -o gb b.pcb >got 2>err || { echo "case botpad: pcbgerber of the bottom jack: $(head -1 got)"; exit 1; }
[ "$(flashes gb/bottompaste.gbr)" = "$(printf '%s\n' '13000 2175' '13000 5000' '13000 7825' '9000 4175' '9000 5825')" ] &&
	[ "$(flashes gb/toppaste.gbr)" = "$(printf '%s\n' '13000 5000' '13000 7825' '9000 4175' '9000 5825')" ] ||
	{ echo "case botpad: the bottom jack's paste: $(flashes gb/toppaste.gbr | tr '\n' ,)"; exit 1; }

sed 's/^part c.r2 9 5 rot 90 bottom$/part c.r2 3 2.5 bottom/' c.pcb >u.pcb
$ck u.pcb >got 2>err
grep -q '^u.pcb:4: pad 2 of c.j1 (J1), on the bottom, is under the courtyard of c.r2 (R2, line 6) at 3.000 2.175$' got ||
	{ echo "case botpad: a part over a far land, not told: $(grep -v -m1 ' note: ' got)"; exit 1; }

cat >p.nl <<'END'
part J1 resistor value J footprint edgeb name c.j1
part R1 resistor value 50 footprint r0603 swap 1,2 name c.r1
net SIG J1.1 R1.1
net GND J1.2 R1.2
END
cat >p.pcb <<END
netlist p.nl
board 0 0 16 10
rule fiducials 0
part c.j1 0 5 overedge
part c.r1 10 5 rot 90
$fab
END
"$top/build/test/trun" 10 300 "$top/build/pnr" -L "$top/lib" -o r.pcb p.pcb >got 2>&1 ||
	{ echo "case botpad: pnr: $(tail -1 got)"; exit 1; }
grep -q '^track SIG bottom 3 5 ' r.pcb ||
	{ echo "case botpad: pnr lays no track to the far signal land"; exit 1; }
$ck r.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v ' note: ' got ||
	{ echo "case botpad: pnr's board, status $st: $(grep -v -m1 ' note: ' got)"; exit 1; }
exit 0
