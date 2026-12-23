#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# netdiff.sh -- A case of make test: netlists alike and not
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/netdiff.sh dir, from the directory of PliEDA: values
# written two ways, nets and parts named otherwise, swap pins traded:
# the same circuit; a pin moved to another net: told.

top=$(pwd)
cd "$1" || exit 2
cat >a.nl <<'END'
part R1 resistor value 499R footprint r0603 swap 1,2
part R2 resistor value 1.00K footprint r0603 swap 1,2
part C1 capacitor value 0.1uF footprint c0603 swap 1,2
net IN R1.1
net MID R1.2 R2.1 C1.1
net GND global R2.2 C1.2
END
cat >b.nl <<'END'
part R7 resistor value 499ohm footprint r0603 swap 1,2
part R2 resistor value 1k footprint r0603 swap 1,2
part C9 capacitor value 100n footprint c0603 swap 1,2
net IN R7.2
net X R7.1 R2.1 C9.2
net GND global R2.2 C9.1
END
cat >c.nl <<'END'
part R1 resistor value 499R footprint r0603 swap 1,2
part R2 resistor value 1.00K footprint r0603 swap 1,2
part C1 capacitor value 0.1uF footprint c0603 swap 1,2
net IN R1.1 C1.1
net MID R1.2 R2.1
net GND global R2.2 C1.2
END
cat >want <<'END'
net MID / MID: pin only in a.nl: C1.1
net only in c.nl: IN R1.1 C1.1
END
t="$top/build/test/trun 2 300 $top/build/netdiff"
$t a.nl b.nl >got 2>err
st=$?
[ $st = 0 ] && [ ! -s got ] ||
	{ echo "case netdiff: alike netlists differ, status $st: $(head -1 got)"; exit 1; }
$t a.nl c.nl >got 2>err
st=$?
[ $st = 1 ] || { echo "case netdiff: status $st, not 1, of netlists that differ"; exit 1; }
cmp -s want got || { echo "case netdiff: told otherwise: $(diff want got | grep -m1 '^[<>]')"; exit 1; }
exit 0
