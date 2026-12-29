#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# diagexact.sh -- A case of make test: runs at 45 degrees exactly
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/diagexact.sh dir, from the directory of PliEDA: two
# placed resistors, the middle of the one half an um off the um of the
# other, so that pnr's track of net A between them, from a pad along x
# then at 45 degrees onto the other pad's line, ends off the um it
# searched on.  Each run of each track pnr lays goes along x or y or at
# 45 degrees exactly as written, as far along x as along y to the
# 0.000001 mm, not off by that half um (within pcbcheck's 0.001 mm, but
# a way round a jog beyond it, made longer, may not be).

top=$(pwd)
cd "$1" || exit 2
cat >c.nl <<'END'
part R1 resistor value 1K footprint r0603 swap 1,2 name c.r1
part R2 resistor value 1K footprint r0603 swap 1,2 name c.r2
net A R1.2 R2.1
net B R1.1 R2.2
END
for y in 4.0005 4.6005; do
	cat >c.pcb <<END
netlist c.nl
board 0 0 12 8
rule fiducials 0
part c.r1 3 3
part c.r2 8 $y
ref c.r1 off
ref c.r2 off
fab Material FR-4
fab Thickness 1.6 mm
fab Copper 1 oz
fab Finish ENIG
fab Solder mask green
fab Silkscreen white
fab Impedance none
END
	"$top/build/test/trun" 20 300 "$top/build/pnr" -L "$top/lib" c.pcb \
		>got 2>&1
	st=$?
	[ $st = 0 ] && grep -q '^track A ' c.pcb ||
		{ echo "case diagexact: R2 at y $y: pnr status $st, no track of A: $(tail -1 got)"; exit 1; }
	bad=$(awk '$1 == "track" {
		for (i = 6; i + 1 <= NF; i += 2) {
			dx = sprintf("%.0f", ($i - $(i - 2)) * 1e6) + 0
			dy = sprintf("%.0f", ($(i + 1) - $(i - 1)) * 1e6) + 0
			if (dx < 0) dx = -dx
			if (dy < 0) dy = -dy
			if (dx != 0 && dy != 0 && dx != dy) {
				print $(i - 2), $(i - 1), "to", $i, $(i + 1)
				exit
			}
		}
	}' c.pcb)
	[ -z "$bad" ] ||
		{ echo "case diagexact: R2 at y $y: a run not exactly square, $bad"; exit 1; }
done
exit 0
