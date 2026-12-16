#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# datasheets.sh -- Check that each mpn's datasheet is in the board
# Copyright (c) 2026 Jakob Kastelic
#
# usage: sh datasheets.sh NETLIST [DIR]
# A fault for each file an mpn's datasheet (one) or errata (a list, by
# commas) names that is not in DIR (default datasheets), but none for
# datasheet none, and a note for each PDF in DIR no mpn names.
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
	m = ""
	for (i = 4; i < NF; i += 2)
		if ($i == "mpn") {
			m = unescape($(i + 1))
		} else if ($i == "datasheet") {
			print FNR "\t" $2 "\t" m "\tdatasheet\t" \
			    unescape($(i + 1))
		} else if ($i == "errata") {
			n = split($(i + 1), f, ",")
			for (j = 1; j <= n; j++)
				print FNR "\t" $2 "\t" m "\terrata\t" \
				    unescape(f[j])
		}
}' "$nl")
s=0
tab=$(printf '\t')
while IFS=$tab read -r line ref mpn kind file; do
	[ -n "$file" ] && [ "$file" != none ] || continue
	if [ ! -f "$dir/$file" ]; then
		echo "$nl:$line: part $ref, mpn $mpn, names $kind" \
			"$dir/$file, which is not there"
		s=1
	fi
done <<EOF
$named
EOF
for f in "$dir"/*.pdf "$dir"/*.PDF; do
	[ -f "$f" ] || continue
	b=${f#"$dir"/}
	printf '%s\n' "$named" | cut -f5 | grep -qxF -- "$b" ||
		echo "$f: note: no mpn names this datasheet"
done
exit $s
