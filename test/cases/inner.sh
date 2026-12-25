#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# inner.sh -- A case of make test: the inner layers of an 8-layer board
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/inner.sh dir, from the directory of PliEDA: pcbvec
# draws an empty 8-layer board, In1.Cu to In6.Cu among its layers;
# pcbview knows each layer, keys inner layer N to N (its bar's button,
# its key, "layer N" on stdin), each copper layer in a color of its
# own, and takes each word of "layer WORD" plieda-view(7) names, no
# other (test/inner.c).

top=$(pwd)
cd "$1" || exit 2
: >c.nl
cat >c.pcb <<'END'
netlist c.nl
board 0 0 10 8
layers 8
END
mkdir v
"$top/build/pcbvec" -L "$top/lib" -o v c.pcb >got 2>err
st=$?
[ $st = 0 ] || { echo "case inner: pcbvec exits $st: $(head -1 err)"; exit 1; }
[ -f v/in6.vec ] && [ ! -f v/in7.vec ] ||
	{ echo "case inner: pcbvec draws other than 6 inner layers"; exit 1; }
"$top/build/test/inner" v/*.vec >out 2>err
st=$?
[ $st -le 1 ] || { echo "case inner: inner exits $st: $(head -1 err)"; exit 1; }
[ -s out ] && { sed 's/^/case inner: /' out; exit 1; }
[ $st = 0 ] || { echo "case inner: inner exits 1, telling nothing"; exit 1; }
exit 0
