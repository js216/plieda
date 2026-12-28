#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pourjoin.sh -- A case of make test: a pour joins a via it overlaps
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pourjoin.sh dir, from the directory of PliEDA: a plane
# of net A on the bottom, cut 0.8 round a via of net B (rule pourgap
# 0.5), and a via of A 0.4 across whose middle lies in that cut, the
# only way from one pad of A to the other.  Its middle 0.77 from the
# via of B, a good part of its ring in the plane, the plane joins it:
# pcbcheck tells no pad of A joining nothing.  Its middle 0.68 away,
# the plane only grazes it (0.08 deep, short of a disk 0.125 across,
# half the narrower of the via and rule fillwidth): pcbcheck tells the
# pad cut off.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.1 R2.1
net B R1.2 R2.2
END
# The board of the via of A at X 3, its track turning at X - 0.5.
board() {
	cat <<END
netlist c.nl
board 0 0 10 6
rule fiducials 0
rule clearance 0.15
rule pourgap 0.5
rule drill 0.2
part c.r1 3 2
part c.r2 3 4
ref c.r1 off
ref c.r2 off
track B top 3.825 2 3.825 4
track B top 3.825 3 6 3
via B 6 3
track A top 2.175 2 2.175 1.5 2.675 1 $2 1 $1 1.5 $1 3
via A $1 3 size 0.4 0.2
track A top 2.175 4 1 4
via A 1 4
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
}
board 6.77 6.27 >good.pcb
board 6.68 6.18 >graze.pcb
for k in good graze; do
	"$top/build/test/trun" 5 300 "$top/build/pcbcheck" -L "$top/lib" \
		$k.pcb >$k.out 2>err
	st=$?
	[ $st -le 1 ] && [ ! -s err ] ||
		{ echo "case pourjoin: pcbcheck of $k, status $st: $(head -1 err)"; exit 1; }
done
grep -q "join\(s no other pad\| none\)" good.out &&
	{ echo "case pourjoin: the plane joins no via it overlaps: $(grep -m 1 join good.out)"; exit 1; }
grep -q "^graze.pcb:8: pad c.r2.1 (R2) of A joins no other pad of its net" graze.out ||
	{ echo "case pourjoin: a via the plane grazes joins it"; exit 1; }
exit 0
