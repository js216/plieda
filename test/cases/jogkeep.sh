#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# jogkeep.sh -- A case of make test: no way round a jog others end on
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/jogkeep.sh dir, from the directory of PliEDA: two
# resistors, the track of net A between them with a jog at the end of
# its first run, which pcbcheck notes where a way round it fits.  Then
# another track of A from a via ends on the corner the way round would
# take away, where its run at 45 degrees would only graze it: the way
# round, laid, leaves that end on no copper, a fault, so pcbcheck notes
# no way round the jog (pnr mends only what it notes).

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.2 R2.1
net B R1.1 R2.2
END
head() {
	cat <<'END'
netlist c.nl
board 0 0 10 6
rule fiducials 0
part c.r1 2 3
part c.r2 8 3.8375
ref c.r1 off
ref c.r2 off
track B top 1.175 3 1.175 1.2 8.825 1.2 8.825 3.8375
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled
END
}
jog='track A top 2.825 3 5 3 5 3.2375 5.6 3.8375 7.175 3.8375'
round='track A top 2.825 3 4.7625 3 5.6 3.8375 7.175 3.8375'
end='track A top 5 2 5 2.925'
{ head; echo "$jog"; } >c.pcb
{ head; echo "$jog"; echo "via A 5 2"; echo "$end"; } >e.pcb
{ head; echo "$round"; echo "via A 5 2"; echo "$end"; } >r.pcb
t="$top/build/test/trun 5 300 $top/build/pcbcheck -k -L $top/lib"
note='note: a track of A jogs, .* where a way round it fits at 5.000 3.000$'

$t c.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v '^note ' got ||
	{ echo "case jogkeep: the jog alone, status $st: $(grep -v -m1 '^note ' got)"; exit 1; }
grep -q "^note c.pcb:17: $note" got ||
	{ echo "case jogkeep: the jog alone, no way round noted"; exit 1; }

$t e.pcb >got 2>err
st=$?
[ $st = 0 ] && ! grep -q -v '^note ' got ||
	{ echo "case jogkeep: a track ending on it, status $st: $(grep -v -m1 '^note ' got)"; exit 1; }
! grep -q "^note e.pcb:17: $note" got ||
	{ echo "case jogkeep: a way round noted that leaves a track end on no copper"; exit 1; }

$t r.pcb >got 2>err
st=$?
[ $st = 1 ] && grep -q '^end r.pcb:19: a track of A ends on no copper at 5.000 2.925$' got ||
	{ echo "case jogkeep: the way round laid, status $st, not its end on no copper: $(grep -v -m1 '^note ' got)"; exit 1; }
exit 0
