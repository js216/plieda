#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pnrneck.sh -- A case of make test: pnr fails a way into a necked pad soon
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pnrneck.sh dir, from the directory of PliEDA: a ground
# of width 0.5 mm to join a fine-pitch pad, entered by necks, to a
# header pad that no way within its bound reaches, a ground pour on
# the bottom: pnr places the header's group and tells that way not
# found within 10 seconds of processor time, not trying the stubs out
# of the pad whose wide copper on would touch it.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part C1 capacitor value 1uF footprint c1206 swap 1,2 untested symbol:capacitor name t.g1.p1
part D2 led value RED footprint led0805 untested symbol:led name t.g1.p2
part FB5 ferrite value 600R footprint l0603 swap 1,2 untested symbol:ferrite name t.g2.p5
part J7 header2 value HDR2 footprint hdr2 untested symbol:header2 name t.g2.p7
part J8 header2 value HDR2 footprint hdr2 untested symbol:header2 name t.g2.p8
part J9 conn_pot_01x03 value HDR3 footprint pinheader_1x03 pins end1:1,wiper:2,end3:3 untested symbol:conn_pot_01x03 name t.g2.p9
part R4 resistor value 49.9 footprint melf0204 swap 1,2 untested symbol:resistor name t.g2.p4
part R6 resistor value 49.9 footprint r1206 swap 1,2 untested symbol:resistor name t.g2.p6
part U3 busswitch8 value SN74CB3T3245 footprint tssop20 table sn74cb3t3245pwr pins B1:18,B2:17,B3:16,B4:15,B5:14,B6:13,B7:12,B8:11,A1:2,A2:3,A3:4,A4:5,A5:6,A6:7,A7:8,A8:9,GND:10,OE_N:19,VCC:20 tablepins A1:2,A2:3,A3:4,A4:5,A5:6,A6:7,A7:8,A8:9,GND:10,B1:18,B2:17,B3:16,B4:15,B5:14,B6:13,B7:12,B8:11,OE_N:19,VCC:20 untested symbol:busswitch8,table:sn74cb3t3245pwr name t.g1.p3
class power width 0.5
net GND global class power J7.2 U3.10
net N15 D2.1 U3.3
net N16 U3.18 U3.20
net N17 FB5.2 J9.2 R4.1
net N19 R4.2 R6.1
net N2 C1.2 J8.2 U3.6
net N20 J7.1 J9.1 R6.2
net N3 FB5.1 U3.14 U3.16
net N4 C1.1 U3.4 U3.9
labels GND 19
labels N15 2
labels N16 2
labels N17 3
labels N19 2
labels N2 12
labels N20 3
labels N3 7
labels N4 7
pin D2.2 -
pin J8.1 -
pin J9.3 -
pin U3.17 nc
pin U3.15 nc
pin U3.13 nc
pin U3.12 -
pin U3.11 nc
pin U3.2 -
pin U3.5 nc
pin U3.7 nc
pin U3.8 -
pin U3.19 nc
pin U3.1 nc
group t.g1
group t.g2
rev A
title pnrneck
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 89.0 120.6
rule fiducials 0
pour GND bottom 0 0 89.0 0 89.0 120.6 0 120.6
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green, both sides
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
part t.g1.p1 44.5 60.3
part t.g1.p3 47.35 64.85
part t.g1.p2 42.3 68.35 rot 90
ref t.g1.p1 41.5 62
ref t.g1.p2 42.3 70.075
ref t.g1.p3 47.35 68.95
track N15 top 44.4875 66.475 42.3 66.475
track N16 top 50.2125 66.475 49.113 66.475 49.113 67.775 50.2125 67.775
track N2 top 45.975 60.3 45.975 64.275 45.725 64.525 44.4875 64.525
track N3 top 50.2125 63.875 49.113 63.875 49.113 65.175 50.2125 65.175
track N4 top 43.025 60.3 43.025 62.325 43.275 62.575 44.4875 62.575
track N4 top 44.4875 65.825 43.388 65.825 43.388 62.675
END
"$top/build/test/trun" 10 300 "$top/build/pnr" -L "$top/lib" -g t.g2 c.pcb \
	>got 2>&1
st=$?
[ $st = 1 ] || { echo "case pnrneck: status $st, not 1: $(grep -m1 -v ' note: ' got)"; exit 1; }
grep -q '^pnr: GND: t.g2.p7.2 to t.g1.p3.10: no way' got ||
	{ echo "case pnrneck: no way not told: $(grep -m1 -v ' note: ' got)"; exit 1; }
exit 0
