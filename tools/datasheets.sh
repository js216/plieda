#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# datasheets.sh -- Check that each part's datasheet is in the board
# Copyright (c) 2026 Jakob Kastelic
#
# usage: sh datasheets.sh NETLIST [DIR]
# A fault for each file a part's Datasheet field (one) or Errata field
# (a list, by commas) names that is not in DIR (default datasheets),
# but none for no datasheet, and a note for each PDF in DIR no part
# names.
nl=${1:?usage: sh datasheets.sh NETLIST [DIR]}
dir=${2:-datasheets}
[ -r "$nl" ] || { echo "$nl: cannot read the netlist" >&2; exit 1; }
named=$(awk -v nl="$nl" '
function unescape(s,  o, i, c) {
	o = ""
	for (i = 1; i <= length(s); i++) {
		c = substr(s, i, 1)
		if (c == "%" && i + 2 <= length(s)) {
			o = o sprintf("%c", hex(substr(s, i + 1, 2)))
			i += 2
		} else {
			o = o c
		}
	}
	return o
}
function hex(h,  n, i) {
	n = 0
	for (i = 1; i <= 2; i++)
		n = n * 16 + index("0123456789abcdef",
				   tolower(substr(h, i, 1))) - 1
	return n
}
$1 == "part" {
	for (i = 3; i < NF; i++)
		if ($i == "field" && index($(i + 1), "Datasheet=") == 1) {
			print FNR "\t" $2 "\tdatasheet\t" \
			    unescape(substr($(i + 1), 11))
		} else if ($i == "field" && index($(i + 1), "Errata=") == 1) {
			n = split(substr($(i + 1), 8), f, ",")
			for (j = 1; j <= n; j++)
				print FNR "\t" $2 "\terrata\t" unescape(f[j])
		}
}' "$nl")
s=0
tab=$(printf '\t')
while IFS=$tab read -r line ref kind file; do
	[ -n "$file" ] && [ "$file" != none ] || continue
	if [ ! -f "$dir/$file" ]; then
		echo "$nl:$line: part $ref names $kind $dir/$file," \
			"which is not there"
		s=1
	fi
done <<EOF
$named
EOF
for f in "$dir"/*.pdf "$dir"/*.PDF; do
	[ -f "$f" ] || continue
	b=${f#"$dir"/}
	printf '%s\n' "$named" | cut -f4 | grep -qxF -- "$b" ||
		echo "$f: note: no part names this datasheet"
done
exit $s
