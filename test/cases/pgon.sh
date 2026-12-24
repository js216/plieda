#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# pgon.sh -- A case of make test: polygon operations near the exact sets
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/pgon.sh dir, from the directory of PliEDA: pgcmp on
# its random cases of two seeds, each result clean and its boundary
# within 1 um of the exact one; prints the failures.

top=$(pwd)
st=0
for s in 1 2; do
	"$top/build/test/pgcmp" -s $s -n 100 >"$1/pgcmp.$s" || st=1
	grep -v '^most distance' "$1/pgcmp.$s"
done
exit $st
