#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pcbcheck.sh -- A case of make test: a short and a loose end found
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pcbcheck.sh dir, from the directory of PliEDA: two
# resistors joined pad to pad by two tracks, a clean board; then a
# track of the one net across the other's, and a track ending off its
# pad: pcbcheck finds each, of its kind, at its line and place.  Then
# a via of net A that a track of A joins, tangent to the other track of
# A: pcbcheck warns of the graze, and not once a third track covers it.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.1 R2.1
net B R1.2 R2.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 10 6
rule fiducials 0
part c.r1 3 2
part c.r2 3 4
ref c.r1 off
ref c.r2 off
track A top 2.175 2 2.175 4
track B top 3.825 2 3.825 4
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
{
	cat c.pcb
	echo "track A top 2.175 3 3.825 3"
	echo "track B top 3.825 4 3.825 4.3 3.3 4.3"
} >s.pcb
cat >want <<'END'
end s.pcb:18: at 3.300 4.300
short s.pcb:17: at 3.825 3.000
END
t="$top/build/test/trun 5 300 $top/build/pcbcheck -k -L $top/lib"
$t c.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v '^note ' got ||
	{ echo "case pcbcheck: a clean board, status $st: $(grep -v -m1 '^note ' got)"; exit 1; }
$t s.pcb >got 2>err
st=$?
[ $st = 1 ] || { echo "case pcbcheck: status $st, not 1, of a board at fault"; exit 1; }
grep -v '^note ' got | sed 's/^\([a-z]* [^ ]*\) .* \(at [-0-9.]* [-0-9.]*\)$/\1 \2/' |
	sort >found
cmp -s want found || { echo "case pcbcheck: found otherwise: $(diff want found | grep -m1 '^[<>]')"; exit 1; }
{
	cat c.pcb
	echo "fab Vias tented, not filled or plugged"
	echo "rule viagap 0"
	echo "via A 1.75 3"
	echo "track A top 2.175 2 1.75 2.425 1.75 3"
} >g.pcb
$t g.pcb >got 2>err
grep -q '^warning g.pcb:8: warning: a track (line 8) only grazes a via (line 19) of A, .* at 1.962 3.000$' got ||
	{ echo "case pcbcheck: no graze told: $(grep -v -m1 '^note ' got)"; exit 1; }
{
	cat g.pcb
	echo "track A top 1.75 3 2.175 3"
} >h.pcb
$t h.pcb >got 2>err
! grep -q 'grazes' got ||
	{ echo "case pcbcheck: a covered graze told: $(grep -m1 grazes got)"; exit 1; }
exit 0
