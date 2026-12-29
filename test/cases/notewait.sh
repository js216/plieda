#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# notewait.sh -- A case of make test: -w waits for a note's box
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# sh test/cases/notewait.sh dir, from the directory of PliEDA, with no
# display: pcbview -w and schview -w NOTES return 0 at once with no
# marker NOTES.typing.PID, and with a marker of a process gone; with
# one of a process alive they wait, and return once it is removed.

top=$(pwd)
cd "$1" || exit 2
unset DISPLAY
# A run of -w that has to end within a second or two.
quick() {
	"$top/build/test/trun" 2 100 "$top/build/$1" -w "$2" >out 2>err
	st=$?
	[ $st -eq 0 ] && [ ! -s out ] && [ ! -s err ] ||
		{ echo "case notewait: $1 -w $2: exits $st: $(head -1 err)"; exit 1; }
}
for v in pcbview schview; do
	quick $v a.notes
	quick $v "$(pwd)/a.notes"
	quick $v gone/a.notes
done
# A marker of a process gone.
sh -c 'exit 0' &
dead=$!
wait $dead
echo $dead >a.notes.typing.$dead
quick pcbview a.notes
quick schview a.notes
# A marker of a process alive (two viewers, one alive), and of another
# file of notes: -w waits for the live one alone.
sleep 30 &
live=$!
echo $live >a.notes.typing.$live
echo $live >b.notes.typing.$live
quick pcbview b2.notes
for v in pcbview schview; do
	"$top/build/$v" -w a.notes >out.$v 2>err.$v &
	eval "w_$v=\$!"
done
sleep 1
for v in pcbview schview; do
	eval "w=\$w_$v"
	kill -0 "$w" 2>/dev/null ||
		{ echo "case notewait: $v -w: ended with a live marker"; kill $live; exit 1; }
done
rm a.notes.typing.$live
for v in pcbview schview; do
	eval "w=\$w_$v"
	n=0
	while kill -0 "$w" 2>/dev/null && [ $n -lt 50 ]; do
		sleep 0.1
		n=$((n + 1))
	done
	if kill -0 "$w" 2>/dev/null; then
		kill "$w"
		kill $live
		echo "case notewait: $v -w: still waiting, marker removed"
		exit 1
	fi
	wait "$w"
	st=$?
	[ $st -eq 0 ] && [ ! -s out.$v ] && [ ! -s err.$v ] ||
		{ kill $live; echo "case notewait: $v -w: exits $st: $(head -1 err.$v)"; exit 1; }
done
kill $live
wait $live 2>/dev/null
exit 0
