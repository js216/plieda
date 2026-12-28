#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# covered.sh -- A case of make test: vias covered as fab Vias says
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/covered.sh dir, from the directory of PliEDA: a board
# of a via of drill 0.3 and one of drill 0.6 (over rule tentdrill
# 0.5); pcbvec's drill.vec has both covered where fab Vias says they
# are filled and capped, the small one alone where it says they are
# tented, and neither where it says they are open or says nothing.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
net A R1.1
net B R1.2
END
# The holes of drill.vec got, each "covered|open X", by its x.
holes() {
	awk '$1 == "covered" { c = 1 } $1 == "open" { c = 0 }
	     $1 == "disk" { print (c ? "covered " : "open ") $2 }' "$1"
}
for k in filled tented open none; do
	{
		echo "netlist c.nl"
		echo "board 0 0 10 6"
		echo "part c.r1 3 3"
		echo "via A 6 3 size 0.6 0.3"
		echo "via B 8 3 size 1 0.6"
		case $k in
		filled) echo "fab Vias epoxy filled and capped" ;;
		tented) echo "fab Vias tented, not filled" ;;
		open) echo "fab Vias open, not filled, not tented" ;;
		esac
	} >$k.pcb
	mkdir $k
	"$top/build/test/trun" 5 300 "$top/build/pcbvec" -L "$top/lib" \
		-o $k $k.pcb >out 2>err
	st=$?
	[ $st = 0 ] ||
		{ echo "case covered: pcbvec exits $st on $k: $(head -1 err)"; exit 1; }
	case $k in
	filled) want="covered 6.0000 covered 8.0000" ;;
	tented) want="covered 6.0000 open 8.0000" ;;
	*) want="open 6.0000 open 8.0000" ;;
	esac
	got=$(holes $k/drill.vec | tr '\n' ' ')
	[ "$got" = "$want " ] ||
		{ echo "case covered: $k: holes $got, not $want"; exit 1; }
done
exit 0
