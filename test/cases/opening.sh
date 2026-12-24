#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# opening.sh -- A case of make test: openings and growths of random sets
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/opening.sh dir, from the directory of PliEDA: pg_open
# and pg_grow of random sets lie within a micrometre of unions of fine
# stadiums (test/opening.c).

top=$(pwd)
cd "$1" || exit 2
"$top/build/test/trun" 10 300 "$top/build/test/opening" >out 2>err
st=$?
[ $st -le 1 ] || { echo "case opening: opening exits $st: $(head -1 err)"; exit 1; }
[ -s out ] && { sed 's/^/case opening: /' out; exit 1; }
exit 0
