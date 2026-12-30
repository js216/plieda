#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrsilkroom.sh -- A case of make test: with -g, an old silk fault
# is mended where a designator the run moves leaves room
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrsilkroom.sh dir, from the directory of PliEDA: a
# board of gen (seed 2074194557) with its first four groups placed and
# routed.  The designator of a resistor of the second group stands on a
# silk fault the board has before, its only spot beside it taken by
# the designator of a ferrite of that group.  pnr -g of the fifth group
# puts the ferrite's designator at a new fault and moves it away; the
# room it leaves lets the resistor's designator move off its old
# fault, and a run without -g on the result writes no line.

top=$(pwd)
cd "$1" || exit 2
cat >t.nl <<'END'
part C3 capacitor value 100nF footprint c0603 swap 1,2 untested symbol:capacitor name t.g1.p3
part C5 capacitor value 10pF footprint c0402 swap 1,2 untested symbol:capacitor name t.g1.p5
part C7 capacitor value 10pF footprint c0603 swap 1,2 untested symbol:capacitor name t.g1.p7
part C11 capacitor value 1uF footprint c1206 swap 1,2 untested symbol:capacitor name t.g2.p11
part C15 capacitor value 100nF footprint c0201 swap 1,2 untested symbol:capacitor name t.g3.p15
part C17 capacitor value 1uF footprint c0805 swap 1,2 untested symbol:capacitor name t.g4.p17
part C18 capacitor value 100nF footprint c0805 swap 1,2 untested symbol:capacitor name t.g4.p18
part C20 capacitor value 1uF footprint c0603 swap 1,2 untested symbol:capacitor name t.g4.p20
part D23 diode value SS14 footprint sma untested symbol:diode name t.g5.p23
part FB6 ferrite value 600R footprint l0805 swap 1,2 untested symbol:ferrite name t.g1.p6
part FB12 ferrite value 600R footprint l0603 swap 1,2 untested symbol:ferrite name t.g2.p12
part J4 conn_pot_01x03 value HDR3 footprint pinheader_1x03 pins end1:1,wiper:2,end3:3 untested symbol:conn_pot_01x03 name t.g1.p4
part J10 conn_pot_01x03 value HDR3 footprint pinheader_1x03 pins end1:1,wiper:2,end3:3 untested symbol:conn_pot_01x03 name t.g2.p10
part J19 header2 value HDR2 footprint hdr2 untested symbol:header2 name t.g4.p19
part J22 conn_01x05 value HDR5 footprint pinheader_1x05 pins Pin_1:1,Pin_2:2,Pin_3:3,Pin_4:4,Pin_5:5 untested symbol:conn_01x05 name t.g5.p22
part Q8 s2n7002 value 2N7002 footprint sot23 pins g:1,s:2,d:3 types 1:in untested symbol:s2n7002 name t.g2.p8
part Q13 q_npn_bec value MMBT3904 footprint sot23 pins b:1,e:2,c:3 types 1:in untested symbol:q_npn_bec name t.g2.p13
part Q16 q_npn_bec value MMBT3904 footprint sot23 pins b:1,e:2,c:3 types 1:in untested symbol:q_npn_bec name t.g3.p16
part R1 resistor value 4.7K footprint r2512 swap 1,2 untested symbol:resistor name t.g1.p1
part R9 resistor value 4.7K footprint r0603 swap 1,2 untested symbol:resistor name t.g2.p9
part R14 resistor value 4.7K footprint r2512 swap 1,2 untested symbol:resistor name t.g3.p14
part R21 pot value 10K footprint trim3314j untested symbol:pot name t.g5.p21
part R25 resistor value 4.7K footprint r0201 swap 1,2 untested symbol:resistor name t.g5.p25
part R26 resistor value 49.9 footprint r2512 swap 1,2 untested symbol:resistor name t.g5.p26
part R27 resistor value 10K footprint r0201 swap 1,2 untested symbol:resistor name t.g5.p27
part U2 mono2 value 74HC4538 footprint soic16 table 74hc4538 pins VCC:16,GND:8,B1:4,A1:5,CD1:3,RC1:2,Q1:6,QN1:7,CX1:1,B2:12,A2:11,CD2:13,RC2:14,Q2:10,QN2:9,CX2:15 types 16:pwrin,8:pwrin,4:in,5:in,3:in,6:out,7:out,12:in,11:in,13:in,10:out,9:out tablepins CX1:1,RC1:2,CD1:3,B1:4,A1:5,Q1:6,QN1:7,GND:8,QN2:9,Q2:10,A2:11,B2:12,CD2:13,RC2:14,CX2:15,VCC:16 untested symbol:mono2,table:74hc4538 name t.g1.p2
part U24 timer value LMC555 footprint soic8 table lmc555 pins RST:4,TRIG:2,CTL:5,OUT:3,DIS:7,THRES:6,V+:8,GND:1 types 4:in,2:in,3:out,7:oc,6:in,8:pwrin,1:pwrin tablepins GND:1,TRIG:2,OUT:3,RST:4,CTL:5,THRES:6,DIS:7,V+:8 untested symbol:timer,table:lmc555 name t.g5.p24
net N10 C3.1 U2.1 U2.5
net N12 Q8.2 R9.2
net N14 Q8.3 Q13.1 Q13.2
net N17 C15.2 Q16.2
net N18 Q16.1 R14.1
net N2 C11.1 C11.2 C15.1 C18.2 C20.1 FB6.1 FB12.1 FB12.2 J4.1 J4.2 J10.1 J10.2 J22.5 Q16.3 R1.1 R9.1 R14.2 R21.2 R21.3 R27.1 R27.2 U2.2 U2.6 U2.7 U2.10 U2.16 U24.4 U24.5 U24.6 U24.7
net N20 C18.1 J19.2
net N21 C20.2 J19.1
net N22 U24.1 U24.3
net N3 R1.2 U2.9
net N31 J22.4 R26.1
net N34 R25.2 U24.2
net N4 C3.2 C5.1 U2.12 U2.13 U2.14
net N5 U2.3 U2.8
net N7 C7.1 U2.15
net N9 C7.2 FB6.2
labels N10 3
labels N12 2
labels N14 3
labels N17 2
labels N18 2
labels N2 31
labels N20 2
labels N21 2
labels N22 2
labels N3 2
labels N31 2
labels N34 2
labels N4 5
labels N5 3
labels N7 2
labels N9 2
pin C5.2 nc
pin C17.1 -
pin C17.2 nc
pin D23.1 -
pin D23.2 nc
pin J4.3 -
pin J10.3 -
pin J22.1 -
pin J22.2 nc
pin J22.3 -
pin Q8.1 -
pin Q13.3 -
pin R21.1 -
pin R25.1 -
pin R26.2 nc
pin U2.4 -
pin U2.11 -
pin U24.8 -
group t.g1
group t.g2
group t.g3
group t.g4
group t.g5
group board
rev A
title Title Random 2074194557
END
cat >t.pcb <<'END'
netlist t.nl
board 0 0 59.2 75.8
rule fiducials 0
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
part t.g1.p3 29.6 37.9
part t.g1.p2 27.5 36.15
part t.g1.p4 23.4 27.9 rot 180
part t.g1.p1 30.5 24.3
part t.g1.p6 24.45 24.25 rot 180
part t.g1.p5 35.1 32.35
part t.g1.p7 21.8 23.6 rot 270
ref t.g1.p3 27.25 39
ref t.g1.p5 37.5 34.75 rot 90
ref t.g1.p7 21.8 25.8
ref t.g1.p6 24.45 25.825
ref t.g1.p4 20.75 35.25
ref t.g1.p1 25.75 21.75
ref t.g1.p2 27.25 37.75
track N10 top 28.825 37.9 27.75 37.9 27.5 37.65 27.5 36.15
track N10 top 27.5 36.15 26.35 36.15 26.35 31.07 27.5 31.07
via N2 29.7 36.03
via N2 31.05 36.03
track N2 top 25.5125 24.25 26.213 24.25 26.263 24.3
track N2 top 26.263 24.3 27.25 24.3 width 0.15
track N2 top 23.4 27.9 23.4 30.44
track N2 top 25.5125 24.25 24.763 24.25 23.813 25.2 23.65 25.2 23.4 25.45 23.4 27.9
track N2 top 27.5 29.8 27.5 29.25 27.5 28.53
track N2 top 27.25 24.3 27.25 26.25 26.9 26.6 26.7 26.6 26.35 26.95 26.35 28.53 27.5 28.53
track N2 top 26.92 26.58 28.65 26.58 29.95 27.88 29.95 28.28 30.2 28.53 32.9 28.53
track N2 top 27.5 34.88 28.55 34.88 29.7 36.03
track N2 bottom 29.7 36.03 31.05 36.03
track N2 top 31.05 36.03 31.05 36.15 32.9 36.15
track N2 top 28.55 34.88 30.15 33.28 30.15 28.63
track N3 top 33.75 24.3 33.75 26.35 33.15 26.35 32.9 26.6 32.9 27.26
track N4 top 34.62 32.34 32.9 32.34
track N4 top 32.9 31.07 32.9 31.62 32.9 32.34
track N4 top 32.9 32.34 32.9 32.89 32.9 33.61
track N4 top 32.9 33.61 31.85 33.61 30.375 35.085 30.375 37.9
track N5 top 27.5 33.61 28.65 33.61 28.65 27.26 27.5 27.26
via N7 22.75 26.025
via N7 31.5 34.88
track N7 top 21.8 24.375 21.8 25.075 22.75 26.025
track N7 bottom 22.75 26.025 23.4 26.675 24.35 26.675 31.5 33.825 31.5 34.88
track N7 top 31.5 34.88 32.9 34.88
track N9 top 21.8 22.825 23.1375 22.825 23.3875 23.075 23.3875 24.25
part t.g2.p11 35.35 36.15 rot 90
part t.g2.p12 34.9 28.55 rot 90
part t.g2.p10 23.4 36.55 rot 180
part t.g2.p9 35.7 30.75
part t.g2.p8 38.9 29.8 rot 270
part t.g2.p13 38.9 25.9 rot 270
ref t.g2.p11 35.35 39.175
ref t.g2.p12 36.25 28.25 rot 90
ref t.g2.p10 23.4 44.125
ref t.g2.p8 41.5 32.25
ref t.g2.p13 42 28.25
ref t.g2.p9 37 32.5
track N12 top 37.95 30.7375 37.3995 30.7375 37.35 30.688 37.288 30.75 36.525 30.75
track N14 top 38.9 28.8625 39.6 28.8625 39.85 28.6125 39.85 26.8375
track N14 top 38.9 28.8625 38.2 28.8625 37.95 28.6125 37.95 26.8375
via N2 28.65 35.6
track N2 top 34.875 29.3375 34.875 30.75
track N2 top 34.9 27.7625 34.9 29.3375
track N2 top 34.8 28.563 34.55 28.563 34.5 28.513 34.25 28.513 34.2 28.463 33.95 28.463 33.883 28.53
track N2 top 33.883 28.53 32.9 28.53 width 0.15
track N2 top 23.4 36.55 23.4 39.09
track N2 top 35.35 34.675 35.35 35.9 35.1 36.15 32.9 36.15
track N2 top 35.35 37.625 35.35 36.425 35.15 36.225
track N2 bottom 23.4 36.55 27.7 36.55 28.65 35.6
track N2 top 28.65 35.6 28.9 35.35
part t.g3.p15 35.3 26.45 rot 270
part t.g3.p16 36.8 22.25 rot 180
part t.g3.p14 38.45 36.2 rot 90
ref t.g3.p15 36.25 25.25 rot 90
ref t.g3.p16 40 23.25
ref t.g3.p14 38.45 41.225
track N17 top 35.3 26.15 37.2 26.15 37.7375 25.6125 37.7375 23.2
via N18 39.738 25.55
via N18 38.988 30.4
track N18 top 37.7375 21.3 38.738 21.3 39.738 22.3 39.738 25.55
track N18 bottom 39.738 25.55 39.738 29.65 38.988 30.4
track N18 top 38.988 30.4 38.988 31.15 38.45 31.688 38.45 32.95
via N2 36.1 26.8
via N2 38.9 23.7
track N2 top 34.9 27.7625 34.9 27.063 34.8 26.963 34.8 26.75 35.3 26.75
track N2 top 35.35 37.625 35.35 39.2 35.6 39.45 38.45 39.45
track N2 top 35.3 26.75 36.05 26.75 36.1 26.8
track N2 bottom 36.1 26.8 38.9 24 38.9 23.7
track N2 top 38.9 23.7 38.9 22.5 38.65 22.25 35.8625 22.25
part t.g4.p18 32.9 38.9 rot 270
part t.g4.p20 30.3 39.5 rot 180
part t.g4.p19 30.8 43.15 rot 90
part t.g4.p17 36.25 42.35 rot 90
ref t.g4.p17 36.25 44.775
ref t.g4.p18 29.25 41
ref t.g4.p20 26.75 40.5
ref t.g4.p19 31.12 47.935
track N2 top 35.35 37.625 34.1 37.625 34.1 37.95 32.9 37.95
track N2 top 32.9 37.95 31.6 37.95 31.075 38.475 31.075 39.5
track N20 top 32.9 39.85 32.9 45.44 32.65 45.69 30.8 45.69
track N21 top 29.525 39.5 29.525 40.35 30.55 40.35 30.8 40.6 30.8 43.15
END
t="$top/build/test/trun 20 300 $top/build/pnr -L $top/lib"
ck="$top/build/test/trun 5 300 $top/build/pcbcheck -k -L $top/lib"
old='^silk .*the designator of t.g2.p9 (R9)'

# The board before: the resistor's designator at fault.
$ck t.pcb >chk 2>&1
grep -q "$old" chk ||
	{ echo "case pnrsilkroom: no old silk fault of R9: $(grep -m1 '^silk ' chk)"; exit 1; }

# With -g: the ferrite's designator moves, then the resistor's.
$t -g t.g5 t.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrsilkroom: -g t.g5 status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: t.g2.p12 (FB12): its designator moved off a silk fault, out of the groups$' got ||
	{ echo "case pnrsilkroom: -g t.g5 does not move FB12's designator"; exit 1; }
grep -q '^pnr: t.g2.p9 (R9): its designator moved off a silk fault, out of the groups$' got ||
	{ echo "case pnrsilkroom: -g t.g5 leaves R9's designator: $(grep -m1 '(R9)' got)"; exit 1; }
$ck t.pcb >chk 2>&1
! grep -q "$old" chk ||
	{ echo "case pnrsilkroom: -g t.g5 leaves $(grep -m1 "$old" chk)"; exit 1; }

# Without -g, nothing more to do.
cp t.pcb n.pcb
$t n.pcb >got 2>&1
st=$?
[ $st = 0 ] || { echo "case pnrsilkroom: no -g: status $st, not 0: $(grep -m1 -v ' note: ' got)"; exit 1; }
cmp -s t.pcb n.pcb ||
	{ echo "case pnrsilkroom: no -g adds $(diff t.pcb n.pcb | grep -m1 '^>')"; exit 1; }
exit 0
