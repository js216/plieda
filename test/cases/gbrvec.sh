#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# gbrvec.sh -- A case of make test: a Gerber file read back
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/gbrvec.sh dir, from the directory of PliEDA: flashes of
# a round and a rectangular aperture, a region with a hole flashed
# clear in it, and a draw; gbrvec draws them where they are, within
# 0.02 mm.

top=$(pwd)
cd "$1" || exit 2
cat >t.gbr <<'END'
%FSLAX46Y46*%
%MOMM*%
%TF.FileFunction,Copper,L1,Top*%
%ADD10C,1.000000*%
%ADD11R,2.000000X1.000000*%
%ADD12C,0.200000*%
D10*
X1000000Y1000000D03*
D11*
X5000000Y1000000D03*
G36*
X0Y3000000D02*
X2000000Y3000000D01*
X2000000Y5000000D01*
X0Y5000000D01*
X0Y3000000D01*
G37*
%LPC*%
D10*
X1000000Y4000000D03*
%LPD*%
D12*
X3000000Y3000000D02*
X6000000Y3000000D01*
M02*
END
cat >want.vec <<'END'
layer F.Cu
disk 1 1 0.5
poly 4 0.5 6 0.5 6 1.5 4 1.5
poly 0 3 2 3 2 5 0 5
clear
disk 1 4 0.5
dark
line 0.2 3 3 6 3
END
"$top/build/test/trun" 2 300 "$top/build/gbrvec" t.gbr >got.vec 2>err
st=$?
[ $st = 0 ] || { echo "case gbrvec: gbrvec exits $st: $(head -1 err)"; exit 1; }
grep -q "^layer F.Cu$" got.vec ||
	{ echo "case gbrvec: no layer record F.Cu"; exit 1; }
"$top/build/test/vecras" cmp -r 0.005 -t 0.02 want.vec got.vec >diff ||
	{ echo "case gbrvec: $(head -1 diff)"; exit 1; }
exit 0
