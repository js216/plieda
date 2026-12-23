#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# minimize.sh -- Shrink the design of a failing seed, the failure kept
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# minimize.sh [-c] [-p PNRCPU] seed property
#
# Leaves out the parts of the seed's design one at a time (gen -x), each
# for good where seed.sh still fails the property without it, and
# prints the parts left out, and the command that shows the failure on
# what is left; -c and -p as of seed.sh.  Run from the directory of
# PliEDA, its programs built.

set -u
pnrcpu=60
c=
while [ $# -gt 2 ]; do
	case $1 in
	-c) c=-c; shift ;;
	-p) pnrcpu=$2; shift 2 ;;
	*) break ;;
	esac
done
if [ $# -ne 2 ]; then
	echo "usage: minimize.sh [-c] [-p PNRCPU] seed property" >&2
	exit 2
fi
seed=$1
prop=$2
work=$(mktemp -d) || exit 2
trap 'rm -rf "${work:?}"' EXIT
trap 'exit 2' INT TERM

# fails [LIST]: whether the seed, with the parts of LIST left out,
# fails the property.
fails() {
	rm -rf "${work:?}/d"
	mkdir "$work/d"
	sh test/seed.sh $c -p "$pnrcpu" ${1:+-x "$1"} "$seed" "$work/d" \
		>"$work/out" 2>&1
	grep -q "^seed $seed: $prop: " "$work/out"
}

if ! fails ""; then
	echo "minimize.sh: seed $seed does not fail $prop" >&2
	exit 1
fi
n=$(awk '$1 == "part" { sub(/^[A-Z]*/, "", $3); print $3 }' "$work/d/t.sch" |
	sort -n | tail -1)
out=
i=0
while [ "$i" -lt "$n" ]; do
	try=${out:+$out,}$i
	if fails "$try"; then
		out=$try
		echo "minimize.sh: without part $i, still fails" >&2
	fi
	i=$((i + 1))
done
fails "$out"
grep "^seed $seed: $prop: " "$work/out"
echo "parts left out: ${out:-none}"
echo "mkdir DIR && sh test/seed.sh ${c:+-c }-p $pnrcpu${out:+ -x $out} $seed DIR"
