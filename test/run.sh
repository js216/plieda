#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# run.sh -- Run the tests of PliEDA
# Copyright (c) 2026 Jakob Kastelic

# Usage: test/run.sh [GROUP...]
# The groups are docs, args, sch, pcb, view and sizes; with none it
# runs all of them, on the programs in build, which test/Makefile
# builds first.  It prints ok or FAIL for each group and exits non-zero
# if any fails.  The cases of sch, pcb and view (test/schtest.sh,
# test/pcbtest.sh and test/viewtest.sh) run through build/budget, each
# script with its own file of budgets, test/SCRIPT.budget; the sizes
# group holds the source lines and the bytes of each program to theirs
# in test/size.budget.

cd "$(dirname "$0")/.." || exit 1
PROGS=$(printf 'progs:\n\t@echo $(PROGS)\n' | make -s -f Makefile -f - progs)

# README.md lists every program, and each program has a manual page in
# man/man1 whose SYNOPSIS names it and the options of its usage message
# (mancheck.sh).
docs() {
	awk -F'|' '/^\| Program/ { t = 1; next } t && /^\|-/ { next }
		t && /^\|/ { gsub(/ /, "", $2); print $2; next } t { exit }' \
		README.md | sort > build/readme.progs
	printf '%s\n' $PROGS | sort > build/progs
	cmp -s build/readme.progs build/progs || {
		echo "README.md: the program table differs from PROGS:"
		diff build/readme.progs build/progs
		return 1
	}
	test/mancheck.sh build $PROGS ||
		{ echo "FAIL manual pages"; return 1; }
}

# Each program, with stdin closed, fails with a message on stderr and
# nothing on stdout: with no arguments, with an unknown option and with
# a file that is missing.
args() {
	for p in $PROGS; do
		for a in "" "-Q build/nofile" "build/nofile build/nofile"; do
			timeout 5 build/$p $a > build/args.out \
				2> build/args.err <&-
			st=$?
			if test $st -eq 0 || test $st -ge 124; then
				echo "FAIL $p $a: exit $st"
				return 1
			fi
			if test -s build/args.out ||
				! test -s build/args.err; then
				echo "FAIL $p $a: output"
				return 1
			fi
		done
	done
}

# script NAME: test/NAME.sh on build, its cases by build/budget.
script() {
	RUN="$PWD/build/budget $PWD/test/$1.budget" sh -a test/$1.sh build
}

sch() {
	script schtest
}

pcb() {
	script pcbtest
}

view() {
	script viewtest
}

# The lines of the source of each program, and the bytes of it as built,
# stripped, held to their budgets; the library of the programs counts as
# one, lib.
sizes() {
	for p in $PROGS lib; do
		case $p in
		lib) lines=$(for l in $(printf 'l:\n\t@echo $(LIB)\n' |
			make -s -f Makefile -f - l); do
				cat src/$l.c src/$l.h; done | wc -l)
			bytes=0 ;;
		*) lines=$(wc -l < src/$p.c)
			bytes=$(wc -c < build/$p) ;;
		esac
		build/budget -v test/size.budget "$p" lines "$lines" \
			bytes "$bytes" || return 1
	done
}

all_groups="docs args sch pcb view sizes"
groups=${*:-$all_groups}
fail=0
for g in $groups; do
	case " $all_groups " in
	*" $g "*) ;;
	*)
		echo "unknown group $g"
		exit 2
		;;
	esac
	group=$g
	export group
	if $g > "build/test.$g.log" 2>&1; then
		echo "ok $g"
	else
		echo "FAIL $g"
		cat "build/test.$g.log"
		fail=1
	fi
done
exit $fail
