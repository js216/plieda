#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# run.sh -- The tests of make test: the seeds of test/seeds, the cases
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# run.sh [-j N]
#
# Runs seed.sh on each seed of test/seeds and each case of test/cases,
# N at a time (default 8), from the directory of PliEDA, its programs
# built.  A line of test/seeds is a seed, pnr's budget of processor
# time a run for it (seconds), and the properties known to fail on it
# today, each by a bug of test/known.  Prints each failure, a line
# each, "seed SEED: PROPERTY: what" (or "case NAME: what"), then a
# count; a known failure is counted, not printed, and a known one that
# no longer fails is told, to be taken off.  A seed.sh or case that
# writes on stderr, or exits other than 0 with nothing printed or 1
# with failures, fails harness.  Exit status 1 on a failure not known.

set -u
LC_ALL=C
unset DISPLAY # no test may reach the user's screen
export LC_ALL
j=8
if [ $# -eq 2 ] && [ "$1" = -j ]; then
	j=$2
elif [ $# -ne 0 ]; then
	echo "usage: run.sh [-j N]" >&2
	exit 2
fi
for p in farside fillvec gen inner near opening pgcmp stub trun vecras; do
	[ -x build/test/$p ] || { echo "run.sh: no build/test/$p: run make test" >&2; exit 2; }
done
work=$(mktemp -d) || exit 2
trap 'rm -rf "${work:?}"' EXIT
trap 'exit 2' INT TERM

# Each seed and case in a directory of its own: the cases, then the
# seeds, the slowest first as test/seeds has them, so the jobs end
# about together.
{
	for c in test/cases/*.sh; do
		[ -f "$c" ] && echo "case $c"
	done
	awk '!/^#/ && NF { print "seed", $1, $2 }' test/seeds
} | xargs -P "$j" -L 1 sh -c '
	d=$0/$(echo "$2" | tr / _)
	mkdir "$d" || exit 2
	if [ "$1" = case ]; then
		sh "$2" "$d"
	else
		sh test/seed.sh -p "$3" "$2" "$d"
	fi >"$d.out" 2>"$d.err"
	st=$?
	# A pass exits 0 and prints nothing, a failure exits 1 and prints
	# its lines; else, or with anything on stderr, the script itself is
	# at fault.
	[ -s "$d.out" ] && out=1 || out=0
	[ -s "$d.err" ] && out=err
	case $st:$out in
	0:0 | 1:1) ;;
	*) [ "$1" = case ] && n=$(basename "$2") || n=seed.sh
		echo "$1 $2: harness: $n exits $st$(test -s "$d.err" &&
			echo ", on stderr: $(head -1 "$d.err" | cut -c1-200)")" >>"$d.out" ;;
	esac
	exit 0' "$work"

# The failures, known or not.
cat "$work"/*.out 2>/dev/null >"$work/all"
awk '
FILENAME == "test/seeds" {
	if ($0 ~ /^#/ || !NF) next
	for (i = 3; i <= NF; i++) known[$1 ": " $i] = 1
	next
}
{
	key = $2 " " $3
	sub(/:$/, "", key)
	if ($1 == "seed" && (key in known)) {
		seen[key] = 1
		nknown++
		next
	}
	print
	nbad++
}
END {
	for (k in known)
		if (!(k in seen))
			print "fixed? seed " k ": passes now; take it off test/seeds"
	printf "make test: %d failures, %d known\n", nbad, nknown
	exit nbad > 0
}' test/seeds "$work/all"
