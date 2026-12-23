#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# schnet.sh -- A case of make test: the nets wires make
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/schnet.sh dir, from the directory of PliEDA: wires
# joined end to end, at a corner and at a T in the middle of another;
# two crossing where neither has a point, not joined; a net named by a
# label, the others by their least pins.

top=$(pwd)
cd "$1" || exit 2
cat >w.sch <<'END'
sheet sch_a
field Rev A
page Wires
part resistor R1 w.a.r1 20 40 value 1K footprint r0603
part resistor R2 w.a.r2 30 40 value 1K footprint r0603
part resistor R3 w.a.r3 40 40 value 1K footprint r0603
part resistor R4 w.a.r4 25 30 rot 90 value 1K footprint r0603
wire 20 42 30 42
wire 30 38 40 38
wire 35 38 35 34 27 34 27 30
wire 20 38 20 30 23 30
wire 40 42 40 46 25 46 25 36
label X 25 36
END
cat >want <<'END'
net X R3.1
net w.a.r1.1 R1.1 R2.1
net w.a.r1.2 R1.2 R4.1
net w.a.r2.2 R2.2 R3.2 R4.2
END
"$top/build/test/trun" 2 300 "$top/build/schnet" -L "$top/lib" w.sch >w.nl 2>err
st=$?
[ $st = 0 ] || { echo "case schnet: schnet exits $st: $(head -1 err)"; exit 1; }
grep '^net ' w.nl >got
cmp -s want got || { echo "case schnet: nets differ: $(diff want got | grep -m1 '^[<>]')"; exit 1; }
exit 0
