#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# dnp.sh -- A case of make test: parts not fitted in no bill
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/dnp.sh dir, from the directory of PliEDA: two fitted
# resistors alike and three not fitted (dnp yes): two alike to them
# but of other mpns, one of a field of its own.  The bill of
# materials, the assembler's too, has one row, the fitted pair's, of
# Quantity 2 and no column of the dnp part's field; the placement list
# has the fitted two alone; schcheck tells nothing of the dnp parts
# alike of other mpns, in no bill.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1 mpn RA supplier S1 status tested
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2 mpn RA supplier S1 status tested
part R3 resistor value 1K footprint r0603 swap 1,2 dnp yes name c.r3 mpn RB supplier S2 status tested
part R4 resistor value 1K footprint r0603 swap 1,2 dnp yes name c.r4 mpn RC supplier S3 status tested
part R5 resistor value 2K footprint r0603 swap 1,2 dnp yes field lot=x name c.r5 mpn RD supplier S4 status tested
net A R1.1 R2.1 R3.1 R4.1 R5.1
net B R1.2 R2.2 R3.2 R4.2 R5.2
END
cat >c.pcb <<'END'
netlist c.nl
board 0 0 20 10
part c.r1 3 5
part c.r2 7 5
part c.r3 11 5
part c.r4 15 5
part c.r5 18 5
END
run="$top/build/test/trun 2 300"
want='Designator,Comment,Footprint,Quantity,MPN,Supplier Part #,MPN 1,MPN 1 maker,MPN 1 supplier,MPN 1 datasheet,MPN 1 errata,MPN 1 docs,MPN 1 status,Status
"R1,R2",1K,r0603,2,RA,S1,RA,,S1,,,,tested,untested footprint:r0603'
for a in '' -a; do
	$run "$top/build/pcbbom" $a -L "$top/lib" c.pcb >got 2>err ||
		{ echo "case dnp: pcbbom $a: $(head -1 err)"; exit 1; }
	[ "$(tr -d '\r' <got)" = "$want" ] ||
		{ echo "case dnp: pcbbom $a: $(tr -d '\r' <got | tr '\n' '|')"; exit 1; }
done
$run "$top/build/pcbcpl" -L "$top/lib" c.pcb >got 2>err ||
	{ echo "case dnp: pcbcpl: $(head -1 err)"; exit 1; }
[ "$(tr -d '\r' <got | cut -d, -f1 | tr '\n' ' ')" = 'Designator R1 R2 ' ] ||
	{ echo "case dnp: pcbcpl: $(tr -d '\r' <got | cut -d, -f1 | tr '\n' ' ')"; exit 1; }
$run "$top/build/schcheck" c.nl >got 2>err
grep -q 'R[345]' got &&
	{ echo "case dnp: schcheck: $(grep -m1 'R[345]' got)"; exit 1; }
exit 0
