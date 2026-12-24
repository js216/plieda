#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# fuzz.sh -- Check the properties of new random designs, without end
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# fuzz.sh [-j N] [-m MB] [-p PNRCPU] [-s SEED] dir
#
# Runs seed.sh on seed after seed, N at a time (default 8), from SEED
# on (default a random one), from the directory of PliEDA, its programs
# built, till it is stopped: on INT or TERM it lets the seeds running
# end, then exits.  Each seed whose failures are not all of
# properties test/known names is kept in dir/SEED: what seed.sh printed
# (dir/SEED/failures) and the files of its run; a seed failing known
# properties alone is a line of dir/known.log; every seed a line of
# dir/log, "SEED STATUS SECONDS".  MB, the memory all the runs at once
# may take (default 4000), is shared among them: each program a run
# starts is stopped past its share (TRUN_MAXMB of trun).  PNRCPU is
# pnr's budget of processor time a run (default 60).  A seed is kept
# with at most 100 MB of its files.

set -u
LC_ALL=C
export LC_ALL
j=8
mb=4000
pnrcpu=60
seed=
while [ $# -gt 1 ]; do
	case $1 in
	-j) j=$2; shift 2 ;;
	-m) mb=$2; shift 2 ;;
	-p) pnrcpu=$2; shift 2 ;;
	-s) seed=$2; shift 2 ;;
	*) break ;;
	esac
done
if [ $# -ne 1 ]; then
	echo "usage: fuzz.sh [-j N] [-m MB] [-p PNRCPU] [-s SEED] dir" >&2
	exit 2
fi
out=$1
for p in gen near stub trun vecras; do
	[ -x build/test/$p ] || { echo "fuzz.sh: no build/test/$p: run make test" >&2; exit 2; }
done
mkdir -p "$out" || exit 2
[ -n "$seed" ] || seed=$(od -An -N4 -tu4 /dev/urandom | tr -d ' ')
work=$(mktemp -d) || exit 2
TRUN_MAXMB=$((mb / j))
export TRUN_MAXMB
known=$(awk '!/^#/ && NF { printf "%s ", $1 }' test/known)

# One worker: seeds k, k + N, k + 2N, ... from the first.
worker() {
	s=$1
	while [ ! -f "$work/stop" ]; do
		d=$work/$s
		mkdir "$d" || exit 2
		t0=$(date +%s)
		sh test/seed.sh -p "$pnrcpu" "$s" "$d" >"$d.out" 2>&1
		st=$?
		echo "$s $st $(($(date +%s) - t0))" >>"$out/log"
		if [ $st != 0 ]; then
			props=$(awk '{ print $3 }' "$d.out" | tr -d : | sort -u)
			new=
			for p in $props; do
				case " $known " in
				*" $p "*) ;;
				*) new=1 ;;
				esac
			done
			if [ -n "$new" ]; then
				mkdir -p "$out/$s"
				cp "$d.out" "$out/$s/failures"
				if [ "$(du -sm "$d" | cut -f1)" -le 100 ]; then
					cp -R "$d/." "$out/$s/"
				fi
			else
				echo "$s" $props >>"$out/known.log"
			fi
		fi
		rm -rf "${d:?}" "$d.out"
		s=$((s + j))
	done
}

# Stopped, it lets the seeds running end, then removes its work.
trap ': >"$work/stop"; wait; rm -rf "${work:?}"; exit 0' INT TERM
k=0
while [ $k -lt "$j" ]; do
	worker $((seed + k)) &
	k=$((k + 1))
done
echo "fuzz.sh: seeds from $seed, $j at a time, into $out"
wait
