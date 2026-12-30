#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrsilkgive.sh -- A case of make test: with -g, designators out of
# the groups give way
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrsilkgive.sh dir, from the directory of PliEDA: a
# board of gen (seed 38) with its first group placed and routed, at no
# silk fault.  pnr -g of the second group puts a part beside the
# designator of one of the first, a silk fault the board did not have
# before; that designator finds a spot only where the designator of
# another part of the first group, at no fault, gives way.  The run
# mends the fault so, and a run without -g on its result writes no
# line.

top=$(pwd)
cd "$1" || exit 2
cat >t.nl <<'END'
part C2 capacitor value 100nF footprint c0603 swap 1,2 untested symbol:capacitor name t.g1.p2
part C4 c_polarized value 47uF footprint tant_6032 untested symbol:c_polarized name t.g1.p4
part D7 led_ak value LTL-709Y footprint led_t34 table ltl-709y pins A:2,K:1 tablepins K:1,A:2 untested symbol:led_ak,table:ltl-709y name t.g2.p7
part FB8 ferrite value 600R footprint l0603 swap 1,2 untested symbol:ferrite name t.g2.p8
part FB9 ferrite value 600R footprint l0603 swap 1,2 untested symbol:ferrite name t.g2.p9
part Q1 s2n7002 value 2N7002 footprint sot23 pins g:1,s:2,d:3 types 1:in untested symbol:s2n7002 name t.g1.p1
part R3 resistor value 10K footprint r0201 swap 1,2 untested symbol:resistor name t.g1.p3
part R5 resistor value 10K footprint r0603 swap 1,2 untested symbol:resistor name t.g1.p5
part R6 resistor value 49.9 footprint melf0204 swap 1,2 untested symbol:resistor name t.g2.p6
part U10 timer value LMC555 footprint soic8 table lmc555 pins RST:4,TRIG:2,CTL:5,OUT:3,DIS:7,THRES:6,V+:8,GND:1 types 4:in,2:in,3:out,7:oc,6:in,8:pwrin,1:pwrin tablepins GND:1,TRIG:2,OUT:3,RST:4,CTL:5,THRES:6,DIS:7,V+:8 untested symbol:timer,table:lmc555 name t.g2.p10
net N10 FB8.1 FB9.2
net N2 C2.1 U10.3 U10.8
net N5 Q1.3 R3.2 R5.1
net N6 C2.2 R3.1
net N7 R6.1 U10.6
net N8 D7.1 U10.1
net N9 FB8.2 FB9.1 U10.4
labels N10 2
labels N2 3
labels N5 3
labels N6 2
labels N7 2
labels N8 2
labels N9 3
pin C4.1 -
pin C4.2 nc
pin D7.2 -
pin Q1.1 -
pin Q1.2 nc
pin R5.2 nc
pin R6.2 nc
pin U10.2 nc
pin U10.5 -
pin U10.7 -
group t.g1
group t.g2
group board
rev A
title Title Random 38
END
cat >t.pcb <<'END'
netlist t.nl
board 0 0 49.2 36.8
rule fiducials 0
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
part t.g1.p2 24.6 18.4
part t.g1.p3 26.75 18.4
part t.g1.p1 29.35 18.4 rot 180
part t.g1.p5 26.65 20.6 rot 90
part t.g1.p4 22 21
ref t.g1.p2 22.25 18.5
ref t.g1.p4 22 23.575
ref t.g1.p1 29.35 20.825
ref t.g1.p3 25.5 17
ref t.g1.p5 26.65 22.8
track N5 top 28.4125 18.4 27.075 18.4
track N5 top 27.075 18.4 27.075 18.95 26.65 18.95 26.65 19.775
track N6 top 25.375 18.4 26.425 18.4
END
t="$top/build/test/trun 20 300 $top/build/pnr -L $top/lib"
ck="$top/build/test/trun 5 300 $top/build/pcbcheck -k -L $top/lib"

# The board before: no silk fault.
$ck t.pcb >chk 2>&1
! grep -q '^silk ' chk ||
	{ echo "case pnrsilkgive: a silk fault before: $(grep -m1 '^silk ' chk)"; exit 1; }

# With -g: the new fault is mended, a designator out of the groups
# giving way.
$t -g t.g2 t.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrsilkgive: -g t.g2 status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: t.g1.p1 (Q1): its designator moved to make room for that of t.g1.p3 (R3), out of the groups$' got ||
	{ echo "case pnrsilkgive: -g t.g2: no designator gives way: $(grep -m1 '^pnr: t.g1' got)"; exit 1; }
$ck t.pcb >chk 2>&1
! grep -q '^silk ' chk ||
	{ echo "case pnrsilkgive: -g t.g2 leaves $(grep -m1 '^silk ' chk)"; exit 1; }

# Without -g, nothing more to do.
cp t.pcb n.pcb
$t n.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrsilkgive: no -g: status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
cmp -s t.pcb n.pcb ||
	{ echo "case pnrsilkgive: no -g adds $(diff t.pcb n.pcb | grep -m1 '^>')"; exit 1; }
exit 0
