#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# review.sh -- Check a board's review log against REVIEW.md
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# usage: sh review.sh [-c | -s] REVIEW LOG SOURCE...
# review(5) is the log's manual. A fault, by file and line, for each
# item of REVIEW with no record in LOG (but an item tagged [auto: ...]),
# each record that is malformed or has no
# evidence, and each item whose latest record is fail or stale: the
# board's SOURCEs differ now from its board commit. Also each notes/
# path in the evidence of an item's latest record that its board
# commit does not have, and each item listed in cite whose latest
# record, a pass, names no notes/ path. With -c, items with no record,
# stale ones and the notes/ paths are a note, counted, not a fault.
# With -s, a table of the items' latest records instead, no faults.
usage="usage: sh review.sh [-c | -s] REVIEW LOG SOURCE..."
table=0
lax=0
case $1 in
-s) table=1; shift ;;
-c) lax=1; shift ;;
esac
rev=${1:?$usage}
log=${2:?$usage}
shift 2
[ -r "$rev" ] || { echo "$rev: cannot read the checklist" >&2; exit 1; }
s=0
tab=$(printf '\t')
missing=0
old=0
uncited=0
# Items whose pass must cite a capture kept in notes/: 811, the
# fabricator's published capabilities.
cite="811"

# The items of the checklist: number, line, and what covers it, of an
# item whose text ends in [auto: CHECK].
items=$(awk '
function flush() {
	if (n != "")
		print n "\t" line "\t" a
	n = ""
}
/^[0-9]+\. / {
	flush()
	n = $0
	sub(/\..*/, "", n)
	line = FNR
	a = ""
}
/^[ \t]*$/ { flush() }
n != "" && match($0, /\[auto: [^]]*\][ \t]*$/) {
	a = substr($0, RSTART + 7)
	sub(/\][ \t]*$/, "", a)
}
END { flush() }' "$rev")

# From the log: F and a fault, or R and the latest record of an item
# (number, line, date, board commit, verdict).
parsed=""
[ ! -f "$log" ] || parsed=$(awk -v lf="$log" -v items="$items" '
BEGIN {
	n = split(items, a, "\n")
	for (i = 1; i <= n; i++) {
		split(a[i], f, "\t")
		known[f[1]] = 1
	}
}
function fault(line, msg) {
	print "F\t" lf ":" line ": " msg
}
function close_rec() {
	if (cur != "" && !ev)
		fault(curline, "item " cur " has no evidence line")
	if (cur != "")
		rec[cur] = rec[cur] "\t" paths
	cur = ""
}
/^[ \t]*$/ { next }
/^[ \t]/ {
	if (cur == "" && !skip)
		fault(FNR, "evidence with no record above it")
	skip = 1
	ev = 1
	# The notes/ paths the evidence names, less quotes, brackets and
	# trailing punctuation.
	for (i = 1; i <= NF; i++) {
		w = $i
		gsub(/^[("`\047]+|[)"`\047.,;:]+$/, "", w)
		if (w ~ /^notes\/./)
			paths = paths (paths == "" ? "" : " ") w
	}
	next
}
{
	close_rec()
	skip = 0
	if (NF != 8 || $1 != "item" || $2 !~ /^[0-9]+$/ ||
	    $3 !~ /^[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]$/ ||
	    $4 != "board" || $6 != "plieda" ||
	    $8 !~ /^(pass|fail|n\/a|auto)$/) {
		fault(FNR, "not a record: item N DATE board COMMIT " \
		    "plieda COMMIT pass|fail|n/a|auto")
		skip = 1
		next
	}
	if (!($2 in known))
		fault(FNR, "item " $2 " is not in the checklist")
	cur = $2
	curline = FNR
	ev = 0
	paths = ""
	rec[$2] = $2 "\t" FNR "\t" $3 "\t" $5 "\t" $8
}
END {
	close_rec()
	for (k in rec)
		print "R\t" rec[k]
}' "$log")

if [ "$table" = 0 ] && printf '%s\n' "$parsed" | grep -q '^F'; then
	printf '%s\n' "$parsed" | grep '^F' | cut -f2-
	s=1
fi

git=1
git rev-parse --git-dir >/dev/null 2>&1 || {
	git=0
	echo "$log: note: the board is in no git repository," \
		"so no record is checked for staleness or its notes/ files"
}

# stale COMMIT: whether the sources differ from those of COMMIT, as
# yes, no or unknown (no such commit).
stale() {
	c=$1
	shift
	git rev-parse -q --verify "$c^{commit}" >/dev/null || {
		echo unknown
		return
	}
	if git diff --quiet "$c" -- "$@"; then echo no; else echo yes; fi
}

[ "$table" = 0 ] || printf '%-6s %-8s %-10s %-12s %s\n' \
	item verdict date board state
while IFS=$tab read -r n rline a; do
	[ -n "$n" ] || continue
	r=$(printf '%s\n' "$parsed" | awk -F '\t' -v n="$n" \
		'$1 == "R" && $2 == n { print; exit }')
	if [ -z "$r" ]; then
		if [ -n "$a" ]; then
			[ "$table" = 0 ] || printf '%-6s %-8s %-10s %-12s %s\n' \
				"$n" - - - "auto ($a)"
		elif [ "$table" = 1 ]; then
			printf '%-6s %-8s %-10s %-12s %s\n' "$n" - - - missing
		elif [ "$lax" = 1 ]; then
			missing=$((missing + 1))
		else
			echo "$rev:$rline: item $n has no record in $log"
			s=1
		fi
		continue
	fi
	IFS=$tab read -r _ _ line date commit verdict paths <<EOF
$r
EOF
	st=-
	[ "$git" = 0 ] || st=$(stale "$commit" "$@")
	if [ "$table" = 1 ]; then
		case $st in
		no) state=current ;;
		yes) state=stale ;;
		unknown) state="unknown commit" ;;
		*) state=- ;;
		esac
		printf '%-6s %-8s %-10s %-12s %s\n' "$n" "$verdict" "$date" \
			"$commit" "$state"
		continue
	fi
	if [ "$verdict" = fail ]; then
		echo "$log:$line: item $n failed (the latest record)"
		s=1
	fi
	case $lax$st in
	1yes | 1unknown) old=$((old + 1)) ;;
	0yes)
		echo "$log:$line: item $n is stale: the board's sources" \
			"changed since $commit"
		s=1
		;;
	0unknown)
		echo "$log:$line: item $n names board commit $commit," \
			"which the repository does not have"
		s=1
		;;
	esac
	if [ "$st" = no ] || [ "$st" = yes ]; then
		for p in $paths; do
			git cat-file -e "$commit:./$p" 2>/dev/null && continue
			if [ "$lax" = 1 ]; then
				uncited=$((uncited + 1))
			else
				echo "$log:$line: item $n cites $p, which board" \
					"commit $commit does not have"
				s=1
			fi
		done
	fi
	case " $cite " in
	*" $n "*)
		[ "$verdict" = pass ] && [ -z "$paths" ] || continue
		if [ "$lax" = 1 ]; then
			uncited=$((uncited + 1))
		else
			echo "$log:$line: item $n passes citing no capture" \
				"kept in notes/"
			s=1
		fi
		;;
	esac
done <<EOF
$items
EOF
[ "$missing$old" = 00 ] || echo "$log: note: $missing items with no" \
	"record, $old stale; make review-status lists them"
[ "$uncited" = 0 ] || echo "$log: note: $uncited notes/ citations" \
	"missing or not committed; make review names them"
exit $s
