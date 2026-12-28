#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pourgap.sh -- A case of make test: rule pourgap and a pour's gap
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pourgap.sh dir, from the directory of PliEDA: of a board
# of clearance 0.1, a pour of net A on top and one on the bottom round
# tracks, vias and pads of net B, pcbvec draws a pour with rule
# pourgap 0.2 as the board of clearance 0.2 does, and one with gap 0.4
# (rule pourgap 0.2) as the board of clearance 0.4 does; the same of
# planes; neither as the board of clearance 0.1 alone.  pcbcheck takes
# the board, and faults gap without a number, gap -1 and rule pourgap
# -1 at their lines.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.1 R2.1
net B R1.2 R2.2
END
# The board, its rules from stdin, its pours or planes (POUR TOPOPT
# BOTOPT) last.
board() {
	cat <<'END'
netlist c.nl
board 0 0 10 6
rule fiducials 0
part c.r1 3 2
part c.r2 3 4
ref c.r1 off
ref c.r2 off
track A top 2.175 2 2.175 4
track B top 3.825 2 3.825 4
track B top 3.825 3 6 3
via B 6 3
track B bottom 6 3 8 3
via B 8 3
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
fab Vias tented, not filled or plugged
END
	cat
	if [ "$1" = pour ]; then
		echo "pour A top 0 0 10 0 10 6 0 6 $2"
		echo "pour A bottom 0 0 10 0 10 6 0 6 $3"
	else
		echo "plane A top $2"
		echo "plane A bottom $3"
	fi
	echo "via A 1 1"
}
# The layer L of board B drawn by pcbvec, into B.L.
vec() {
	mkdir "$1.d" &&
		"$top/build/pcbvec" -L "$top/lib" -o "$1.d" "$1.pcb" >/dev/null 2>err ||
		{ echo "case pourgap: pcbvec of $1 fails: $(head -1 err)"; exit 1; }
}
for k in pour plane; do
	echo "rule clearance 0.1" | board $k "" "" >$k.0.pcb
	echo "rule clearance 0.2" | board $k "" "" >$k.2.pcb
	echo "rule clearance 0.4" | board $k "" "" >$k.4.pcb
	printf 'rule clearance 0.1\nrule pourgap 0.2\n' |
		board $k "gap 0.4" "" >$k.g.pcb
	for b in 0 2 4 g; do
		vec $k.$b
	done
	cmp -s $k.g.d/top.vec $k.4.d/top.vec ||
		{ echo "case pourgap: the $k of gap 0.4 is not as of clearance 0.4"; exit 1; }
	cmp -s $k.g.d/bottom.vec $k.2.d/bottom.vec ||
		{ echo "case pourgap: the $k of rule pourgap 0.2 is not as of clearance 0.2"; exit 1; }
	for l in top bottom; do
		cmp -s $k.g.d/$l.vec $k.0.d/$l.vec &&
			{ echo "case pourgap: the $k on $l keeps only the clearance 0.1"; exit 1; }
	done
	"$top/build/pcbcheck" -k -L "$top/lib" $k.g.pcb >got 2>err
	st=$?
	[ $st -le 1 ] && [ ! -s err ] ||
		{ echo "case pourgap: pcbcheck of the $k, status $st: $(head -1 err)"; exit 1; }
done
# A board with statement S (its words) last, at fault: pcbcheck tells
# the fault of the source at its line.
bad() {
	echo | board plane "" "" >f.pcb
	n=$(($(wc -l <f.pcb) + 1))
	echo "$1" >>f.pcb
	"$top/build/pcbcheck" -k -L "$top/lib" f.pcb >got 2>err
	grep -q "^source f.pcb:$n: " err ||
		{ echo "case pourgap: pcbcheck takes $1"; exit 1; }
}
bad "pour A top 0 0 10 0 10 6 gap"
bad "pour A top 0 0 10 0 10 6 gap -1"
bad "plane A top gap -1"
bad "rule pourgap -1"
exit 0
