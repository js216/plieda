#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# farside.sh -- A case of make test: the far side in the realistic view
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/farside.sh dir, from the directory of PliEDA: of each
# side's layers (paste, courtyard, fab, silkscreen, mask, copper),
# inner copper and the layers of no side, pcbview's realistic view
# draws from above only the top's and those of no side, from below
# only the bottom's and those of no side, its layers' view all
# (test/farside.c).

top=$(pwd)
cd "$1" || exit 2
"$top/build/test/farside" >out 2>err
st=$?
[ $st -le 1 ] || { echo "case farside: farside exits $st: $(head -1 err)"; exit 1; }
[ -s out ] && { sed 's/^/case farside: /' out; exit 1; }
[ $st = 0 ] || { echo "case farside: farside exits 1, telling nothing"; exit 1; }
exit 0
