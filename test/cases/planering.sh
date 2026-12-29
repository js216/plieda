#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# planering.sh -- A case of make test: a plane round a ring of cuts
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/planering.sh dir, from the directory of PliEDA: a whole
# plane of net A on the bottom, of a board of four keepouts forbidding
# pours along its edges, overlapping at the corners into a ring, and of
# a board of a ring of vias of net B round an island of A with a via of
# A in it; a pad of A and a via of A inside each ring; and a board of
# a ring of keepouts round nothing of A, whose island the plane drops.
# The copper of
# the bottom as pcbgerber draws it (read back by gbrvec) and as pcbvec
# draws it are each the plane's pieces as pcbcheck fills them and the
# vias (fillvec -v), within 0.05 mm.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
net A R1.1
net B R1.2
END
# The board of statements from stdin, NAME.pcb.
board() {
	{
		cat <<'END'
netlist c.nl
board 0 0 20 12
rule fiducials 0
part c.r1 10 6
ref c.r1 off
track A top 9.175 6 8 6
via A 8 6
track B top 10.825 6 12 6
via B 12 6
plane A bottom
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
END
		cat
	} >"$1.pcb"
}
board keep <<'END'
keepout pours bottom rect 0 0 20 2
keepout pours bottom rect 0 10 20 12
keepout pours bottom rect 0 0 2 12
keepout pours bottom rect 18 0 20 12
END
# A ring of keepouts round nothing of A: the island it closes is dropped.
board drop <<'END'
keepout pours bottom rect 13 3 18 3.5
keepout pours bottom rect 13 8.5 18 9
keepout pours bottom rect 13 3 13.5 9
keepout pours bottom rect 17.5 3 18 9
END
# Vias of B 0.6 across, 0.39 apart, round a circle of radius 2.5
# about (15.7, 6): their cuts of clearance 0.2 overlap into a ring.
awk 'BEGIN {
	for (i = 0; i < 40; i++) {
		a = 2 * 3.14159265358979 * i / 40
		printf "via B %.4f %.4f size 0.6 0.3\n", 15.7 + 2.5 * cos(a), \
		    6 + 2.5 * sin(a)
	}
	print "via A 15.7 6"
}' | board ring
for k in keep drop ring; do
	mkdir g$k v$k || exit 2
	"$top/build/test/trun" 5 300 "$top/build/pcbgerber" -L "$top/lib" \
		-o g$k $k.pcb >err 2>&1 ||
		{ echo "case planering: pcbgerber of $k: $(head -1 err)"; exit 1; }
	gb=$(grep -l '^%TF.FileFunction,Copper,L2,' g$k/* | head -1)
	[ -n "$gb" ] || { echo "case planering: no Gerber of the bottom of $k"; exit 1; }
	"$top/build/test/trun" 5 300 "$top/build/gbrvec" "$gb" >$k.gbr.vec 2>err ||
		{ echo "case planering: gbrvec of $k: $(head -1 err)"; exit 1; }
	"$top/build/test/trun" 5 300 "$top/build/pcbvec" -L "$top/lib" \
		-o v$k $k.pcb >err 2>&1 ||
		{ echo "case planering: pcbvec of $k: $(head -1 err)"; exit 1; }
	"$top/build/test/trun" 5 300 "$top/build/test/fillvec" -L "$top/lib" \
		-v $k.pcb bottom >$k.want.vec 2>err ||
		{ echo "case planering: fillvec of $k: $(head -1 err)"; exit 1; }
	for w in $k.gbr v$k/bottom; do
		"$top/build/test/vecras" cmp -r 0.01 -t 0.05 $k.want.vec \
			$w.vec >diff 2>&1 ||
			{ echo "case planering: $k: $w.vec is not the fill: $(head -1 diff)"; exit 1; }
	done
done
exit 0
