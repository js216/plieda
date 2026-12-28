#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# ovalpad.sh -- A case of make test: oval (stadium) pads of a footprint
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/ovalpad.sh dir, from the directory of PliEDA: a part of
# oval pads 0.6 by 0.25, one of them bottom.  The board is clean: a via
# of another net off the round end of a pad and a silk dot off the end
# of a mask opening keep their gaps from the stadiums, where the part
# with rect pads of the same boxes is told of both; a track ending in
# the corner of the box, out of the stadium, starts on no copper, where
# it joins the rect pad; the Gerbers draw each pad's copper, mask
# opening and paste as a round line between the centres of its ends,
# the bottom pad on the bottom; a shape word not rect, rrect, circle or
# oval is a bad pad record; pnr places the part, routes to its pads and
# leaves a clean board, and a pour joins an oval pad by its spokes.

top=$(pwd)
cd "$1" || exit 2
mkdir footprints
cat >footprints/ov.fp <<'END'
# ov -- three oval pads, one of them on the far side
status untested
pad 1 oval -0.6 0 0.6 0.25
pad 2 oval 0.6 0 0.6 0.25
pad 3 oval 0 0.6 0.25 0.6 bottom
silk 0.15 -1.25 -0.4 -1.25 0.4
silk 0.15 1.085 0.31 1.085 0.31
court -1.4 -1 1.4 1
# a part of the test, any way round
pin1 none
END
sed 's/ oval / rect /' footprints/ov.fp >footprints/ovr.fp
sed 's/^pad 2 oval/pad 2 obround/' footprints/ov.fp >footprints/ovx.fp
cat >c.nl <<'END'
part U1 resistor value U footprint ov name c.u1
net A U1.1
net B U1.2
net C U1.3
END
sed 's/footprint ov /footprint ovr /' c.nl >r.nl
sed 's/footprint ov /footprint ovx /' c.nl >x.nl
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
board 0 0 10 10
rule fiducials 0
part c.u1 5 5
ref c.u1 off
track B top 5.6 5 6.2 5 6.7 5.5 6.7 6.5 6.2 7 4.255 7 3.755 6.5 3.755 5.47
via B 3.755 5.47
$fab
END
sed 's/^netlist c.nl$/netlist r.nl/' c.pcb >r.pcb
sed 's/^netlist c.nl$/netlist x.nl/' c.pcb >x.pcb
ck="$top/build/test/trun 5 300 $top/build/pcbcheck -L $top/lib"
gb="$top/build/test/trun 5 300 $top/build/pcbgerber -L $top/lib"

# Whether the check of board $1 is clean: status 0, nothing but notes.
clean() {
	$ck "$1" >got 2>err
	st=$?
	[ $st = 0 ] && ! grep -q -v ' note: ' got ||
		{ echo "case ovalpad: $1 not clean, status $st: $(grep -v -m1 ' note: ' got)"; exit 1; }
}
clean c.pcb

$ck r.pcb >got 2>err
grep -q '^r.pcb:7: a via of B is 0.188 mm from pad c.u1.1 (U1) of A (line 4), under the clearance 0.200 at 3.928 5.297$' got ||
	{ echo "case ovalpad: the via by the rect pad, not told: $(grep -v -m1 ' note: ' got)"; exit 1; }
grep -q '^r.pcb:4: the silkscreen of c.u1 (U1) comes within rule silkgap 0.150 of the mask opening of pad c.u1.2 (U1) of B at 6.018 5.242$' got ||
	{ echo "case ovalpad: the silk by the rect opening, not told: $(grep -v -m1 ' note: ' got)"; exit 1; }

corner='s/^track B top 5.6 5 6.2 5 6.7 5.5 /track B top 5.87 5.1 6.2 5.1 6.7 5.6 /'
sed "$corner" c.pcb >k.pcb
$ck k.pcb >got 2>err
grep -q '^k.pcb:6: a track of B starts on no copper at 5.870 5.100$' got ||
	{ echo "case ovalpad: a track off the stadium, not told: $(grep -v -m1 ' note: ' got)"; exit 1; }
sed "$corner" r.pcb >kr.pcb
$ck kr.pcb >got 2>err
grep -q 'track of B' got &&
	{ echo "case ovalpad: a track into the rect pad's corner: $(grep -m1 'track of B' got)"; exit 1; }

$ck x.pcb >got 2>err
grep -q '^footprints/ovx.fp:4: a bad pad record (pcbfp(5))$' err ||
	{ echo "case ovalpad: a pad of shape obround, not told: $(head -1 err)"; exit 1; }

# The draws of the part's pads in Gerber $1, sorted: the diameter of
# the aperture, then the line from to, in micrometres.
draws() {
	awk '/^%ADD[0-9]*C,/ { d = $0; sub(/^%ADD/, "", d); n = d + 0
			sub(/^[0-9]*C,/, "", d); dia[n] = d + 0 }
		/^%TO.C,/ { part = 1 }
		/^%TD\*%$/ { part = 0 }
		/^D[0-9]*\*$/ { ap = substr($0, 2) + 0 }
		part && /D0[12]\*$/ { x = $0; sub(/^X/, "", x); y = x
			sub(/Y.*/, "", x); sub(/^[-0-9]*Y/, "", y); sub(/D.*/, "", y)
			if (/D02/) { line = dia[ap] * 1000 " " x / 1000 " " y / 1000 }
			else { print line, x / 1000, y / 1000 } }' "$1" | sort
}
mkdir g
$gb -o g c.pcb >got 2>err || { echo "case ovalpad: pcbgerber: $(head -1 got)"; exit 1; }
for f in top:250 topmask:350 toppaste:250 bottom:250 bottommask:350 bottompaste:250; do
	d=${f#*:}
	want="$d 4225 5000 4575 5000
$d 5425 5000 5775 5000"
	case $f in bottom*) want="$d 5000 5425 5000 5775" ;; esac
	[ "$(draws "g/${f%%:*}.gbr")" = "$want" ] ||
		{ echo "case ovalpad: ${f%%:*}.gbr draws $(draws "g/${f%%:*}.gbr" | tr '\n' ,)"; exit 1; }
done

cat >p.nl <<'END'
part U1 resistor value U footprint ov name c.u1
part R1 resistor value 50 footprint r0603 swap 1,2 name c.r1
net A U1.1 R1.1
net B U1.2 R1.2
net C U1.3
END
cat >p.pcb <<END
netlist p.nl
board 0 0 10 10
rule fiducials 0
part c.r1 5 7
ref c.u1 off
ref c.r1 off
$fab
END
"$top/build/test/trun" 10 300 "$top/build/pnr" -L "$top/lib" -o q.pcb p.pcb >got 2>&1 ||
	{ echo "case ovalpad: pnr: $(tail -1 got)"; exit 1; }
grep -q '^part c.u1 ' q.pcb && [ "$(grep -c '^track [AB] top ' q.pcb)" = 2 ] ||
	{ echo "case ovalpad: pnr places or routes not: $(tail -1 got)"; exit 1; }
clean q.pcb
grep -v '^track A ' q.pcb >t.pcb
echo 'pour A top 0.5 0.5 9.5 0.5 9.5 9.5 0.5 9.5' >>t.pcb
$ck t.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v ' note: ' got ||
	{ echo "case ovalpad: the pour, status $st: $(grep -v -m1 ' note: ' got)"; exit 1; }
exit 0
