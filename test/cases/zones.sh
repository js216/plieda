#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# zones.sh -- A case of make test: pours and planes of two nets
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/zones.sh dir, from the directory of PliEDA: of a board
# of nets A and B, each with a via on the bottom, pcbcheck faults two
# planes of the two nets overlapping as a short and 0.2 mm apart as
# under rule zonegap 0.5, at the line of the second; and a pour of A
# said before a plane of B over it as a short, and one that ends 0.3
# mm from it as under the rule.  It faults neither planes 1 mm apart
# nor a pour said after the plane, which is cut round it.  The gap of
# two zones is the largest of rule zonegap, rule pourgap and their
# gaps: pcbvec cuts a pour of gap 0.6 from one of gap 0.3, either said
# first, under rule zonegap 0.2, as under rule zonegap 0.6, and so
# under rule pourgap 0.6; not as under rule zonegap 0.7.  pcbcheck
# faults a plane 0.3 mm from a pour of gap 0.6 as under their gap, and
# not the pours cut apart.

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
net A R1.1
net B R1.2
END
# The board, its pours and planes from stdin last.
board() {
	cat <<'END'
netlist c.nl
board 0 0 10 6
rule fiducials 0
part c.r1 5 3
ref c.r1 off
track A top 4.175 3 2 3
via A 2 3
track B top 5.825 3 8 3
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
}
# check NAME KIND WORDS S1 S2: pcbcheck of the board of statements S1
# and S2 last, NAME.pcb, faults S2 with KIND and WORDS (a pattern), or
# tells no short or clearance where KIND is empty.
check() {
	printf '%s\n%s\n' "$4" "$5" | board >"$1.pcb"
	n=$(wc -l <"$1.pcb")
	"$top/build/pcbcheck" -k -L "$top/lib" "$1.pcb" >got 2>err
	st=$?
	[ $st -le 1 ] && [ ! -s err ] ||
		{ echo "case zones: pcbcheck of $1, status $st: $(head -1 err)"; exit 1; }
	if [ -z "$2" ]; then
		if grep -E '^(short|clearance) ' got >/dev/null; then
			echo "case zones: $1: $(grep -m 1 -E '^(short|clearance) ' got)"
			exit 1
		fi
	else
		grep -E "^$2 $1.pcb:$n: $3" got >/dev/null ||
			{ echo "case zones: $1 not faulted: $2 $3"; exit 1; }
	fi
}
check over short 'the plane of B touches the plane of A \(line' \
	"plane A bottom 0 0 5.05 0 5.05 6 0 6" \
	"plane B bottom 4.95 0 10 0 10 6 4.95 6"
check near clearance 'the plane of B is 0\.200 mm from the plane of A \(line [0-9]+\), under rule zonegap 0\.500' \
	"plane A bottom 0 0 4.8 0 4.8 6 0 6" \
	"plane B bottom 5 0 10 0 10 6 5 6"
check apart "" "" \
	"plane A bottom 0 0 4.5 0 4.5 6 0 6" \
	"plane B bottom 5.5 0 10 0 10 6 5.5 6"
check pourover short 'the plane of B touches the pour of A \(line' \
	"pour A bottom 0 0 10 0 10 6 0 6" \
	"plane B bottom 5.5 0 10 0 10 6 5.5 6"
check pournear clearance 'the plane of B is 0\.300 mm from the pour of A \(line [0-9]+\), under rule zonegap 0\.500' \
	"pour A bottom 0 0 5.2 0 5.2 6 0 6" \
	"plane B bottom 5.5 0 10 0 10 6 5.5 6"
check pourafter "" "" \
	"plane B bottom 5.5 0 10 0 10 6 5.5 6" \
	"pour A bottom 0 0 10 0 10 6 0 6"
check gapnear clearance 'the plane of B is 0\.300 mm from the pour of A \(line [0-9]+\), under their gap 0\.600' \
	"pour A bottom 0 0 5.2 0 5.2 6 0 6 gap 0.6
rule zonegap 0.2" \
	"plane B bottom 5.5 0 10 0 10 6 5.5 6"
# vec NAME RULES S1 S2: pcbvec of the board of rule clearance 0.6,
# RULES and pours S1 and S2 last, into NAME.d.
vec() {
	printf 'rule clearance 0.6\n%s\n%s\n%s\n' "$2" "$3" "$4" | board >"$1.pcb"
	mkdir "$1.d" &&
		"$top/build/pcbvec" -L "$top/lib" -o "$1.d" "$1.pcb" >/dev/null 2>err ||
		{ echo "case zones: pcbvec of $1 fails: $(head -1 err)"; exit 1; }
}
a3="pour A bottom 0 0 5.5 0 5.5 6 0 6 gap 0.3"
b6="pour B bottom 4.5 0 10 0 10 6 4.5 6 gap 0.6"
a6="pour A bottom 0 0 5.5 0 5.5 6 0 6 gap 0.6"
b3="pour B bottom 4.5 0 10 0 10 6 4.5 6 gap 0.3"
vec gaps "rule zonegap 0.2" "$a3" "$b6"
vec gapsr "rule zonegap 0.2" "$a6" "$b3"
vec rule "rule zonegap 0.6" "$a3" "$b6"
vec ruler "rule zonegap 0.6" "$a6" "$b3"
vec wide "rule zonegap 0.7" "$a3" "$b6"
vec pg "rule zonegap 0.2
rule pourgap 0.6" "pour A bottom 0 0 5.5 0 5.5 6 0 6" \
	"pour B bottom 4.5 0 10 0 10 6 4.5 6"
vec pgrule "rule zonegap 0.6" "pour A bottom 0 0 5.5 0 5.5 6 0 6" \
	"pour B bottom 4.5 0 10 0 10 6 4.5 6"
cmp -s gaps.d/bottom.vec rule.d/bottom.vec ||
	{ echo "case zones: pours of gaps 0.3 and 0.6 not 0.6 apart"; exit 1; }
cmp -s gapsr.d/bottom.vec ruler.d/bottom.vec ||
	{ echo "case zones: pours of gaps 0.6 and 0.3 not 0.6 apart"; exit 1; }
cmp -s gaps.d/bottom.vec wide.d/bottom.vec &&
	{ echo "case zones: pours of gaps 0.3 and 0.6 0.7 apart"; exit 1; }
cmp -s pg.d/bottom.vec pgrule.d/bottom.vec ||
	{ echo "case zones: pours under rule pourgap 0.6 not 0.6 apart"; exit 1; }
for k in gaps gapsr pg; do
	"$top/build/pcbcheck" -k -L "$top/lib" $k.pcb >got 2>err
	if grep -E '^(short|clearance) .*(pour|plane) of' got >/dev/null; then
		echo "case zones: $k: $(grep -m 1 -E '^(short|clearance) ' got)"
		exit 1
	fi
done
exit 0
