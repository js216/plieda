#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# planecusp.sh -- A case of make test: a plane between near cuts
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/planecusp.sh dir, from the directory of PliEDA: a whole
# plane of net A on the bottom, with two pairs of vias of net B whose
# cuts of clearance 0.2 just touch (1 mm apart) and just overlap (0.98
# mm apart), where the fill's chords overlap but the arcs leave a cusp
# of copper narrower than rule fillwidth.  The copper of the bottom as
# pcbgerber draws it (read back by gbrvec) and as pcbvec draws it are
# each the plane's pieces as pcbcheck fills them and the vias (fillvec
# -v), within 0.015 mm: no cusp left past what the fill holds.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
net A R1.1
net B R1.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 10 6
rule fiducials 0
part c.r1 3 3
ref c.r1 off
track A top 2.175 3 1 3
via A 1 3
track B top 3.825 3 6 3
via B 6 3
via B 6 1.4 size 0.6 0.3
via B 7 1.4 size 0.6 0.3
via B 6 4.6 size 0.6 0.3
via B 6.98 4.6 size 0.6 0.3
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
mkdir g v || exit 2
"$top/build/test/trun" 5 300 "$top/build/pcbgerber" -L "$top/lib" \
	-o g c.pcb >err 2>&1 ||
	{ echo "case planecusp: pcbgerber: $(head -1 err)"; exit 1; }
gb=$(grep -l '^%TF.FileFunction,Copper,L2,' g/* | head -1)
[ -n "$gb" ] || { echo "case planecusp: no Gerber of the bottom"; exit 1; }
"$top/build/test/trun" 5 300 "$top/build/gbrvec" "$gb" >gbr.vec 2>err ||
	{ echo "case planecusp: gbrvec: $(head -1 err)"; exit 1; }
"$top/build/test/trun" 5 300 "$top/build/pcbvec" -L "$top/lib" \
	-o v c.pcb >err 2>&1 ||
	{ echo "case planecusp: pcbvec: $(head -1 err)"; exit 1; }
"$top/build/test/trun" 5 300 "$top/build/test/fillvec" -L "$top/lib" \
	-v c.pcb bottom >want.vec 2>err ||
	{ echo "case planecusp: fillvec: $(head -1 err)"; exit 1; }
for w in gbr v/bottom; do
	"$top/build/test/vecras" cmp -r 0.002 -t 0.015 want.vec $w.vec \
		>diff 2>&1 ||
		{ echo "case planecusp: $w.vec is not the fill: $(head -1 diff)"; exit 1; }
done
exit 0
