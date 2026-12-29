#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# seed.sh -- Check the properties of the random design of one seed
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# seed.sh [-x N,...] [-p PNRCPU] seed dir
#
# Makes the design of the seed (gen) in dir, an empty directory, runs
# every program on it and checks the properties that must hold of what
# they write.  Each property that fails is a line on stdout,
#	seed SEED: PROPERTY: what went wrong
# and the exit status is 1 if any did.  -x is passed to gen (it
# leaves parts out); -p is pnr's budget of
# processor time a run, in seconds (default 20).  B is the directory
# of the programs (default build), T of the test programs (default
# $B/test), L the library (default lib), all as seen from the
# directory of PliEDA, where it must run.

set -u
LC_ALL=C
export LC_ALL
unset DISPLAY # no test may reach the user's screen
x=
pnrcpu=20
while [ $# -gt 2 ]; do
	case $1 in
	-x) x=$2; shift 2 ;;
	-p) pnrcpu=$2; shift 2 ;;
	*) break ;;
	esac
done
if [ $# -ne 2 ]; then
	echo "usage: seed.sh [-x N,...] [-p PNRCPU] seed dir" >&2
	exit 2
fi
seed=$1
d=$2
top=$(pwd)
B=${B:-build}
T=${T:-$B/test}
L=${L:-lib}
case $B in /*) ;; *) B=$top/$B ;; esac
case $T in /*) ;; *) T=$top/$T ;; esac
case $L in /*) ;; *) L=$top/$L ;; esac
bad=0

fail() {
	echo "seed $seed: $1: $2"
	bad=1
}

# run PROPERTY CPU MB STATUSES OUT ERR program [arg]...: runs the
# program within its budget, its stdout into OUT and stderr into ERR,
# and fails PROPERTY (or budget, or crash) on a status not of STATUSES
# (a list by commas); pnr over its budget of time, or stopped by the
# kernel's limit of it (SIGXCPU or SIGKILL), fails slow.  The program's
# status is in $st.
run() {
	prop=$1 cpu=$2 mb=$3 ok=$4 out=$5 err=$6
	shift 6
	if [ "$out" = "$err" ]; then
		"$T/trun" "$cpu" "$mb" "$@" >"$out" 2>&1
	else
		"$T/trun" "$cpu" "$mb" "$@" >"$out" 2>"$err"
	fi
	st=$?
	msg=$(grep -m1 '^trun:' "$err")
	if [ "$(basename "$1")" = pnr ]; then
		case $st:$msg in
		125:*) echo "$msg" | awk '{ exit !($5 + 0 > $8 + 0) }' &&
			{ fail slow "$msg"; return 1; } ;;
		126:*"signal 9 "* | 126:*"signal 24 "*)
			fail slow "$msg"; return 1 ;;
		esac
	fi
	case $st in
	125) fail budget "$msg"; return 1 ;;
	126) fail crash "$msg"; return 1 ;;
	127) fail "$prop" "cannot run $1"; return 1 ;;
	esac
	case ,$ok, in
	*,$st,*) return 0 ;;
	esac
	fail "$prop" "$(basename "$1") exits $st: $(grep -v -m1 'warning:' "$err" | cut -c1-200)"
	return 1
}

cd "$d" || exit 2
"$T/gen" -L "$L" ${x:+-x "$x"} "$seed" . || { fail gen "gen fails"; exit 1; }

# The schematic.
run status 0.5 100 0 t.nl schnet.err "$B/schnet" -L "$L" t.sch || exit 1
run status 0.5 100 0 t.vec schdraw.err "$B/schdraw" -L "$L" t.sch
run status 0.5 100 0,1 schcheck.out schcheck.err "$B/schcheck" t.nl
run status 0.5 100 0 groups schgroups.err "$B/schgroups" -L "$L" t.sch
run status 0.5 100 0 rev schgroups.err "$B/schgroups" -L "$L" -r t.sch &&
	[ "$(cat rev)" != A ] && fail status "schgroups -r prints $(cat rev), not A"
run status 1 100 0 sch.ps vecps.err "$B/vecps" t.vec
run netdiff 0.5 100 0 self.diff netdiff.err "$B/netdiff" t.nl t.nl &&
	[ -s self.diff ] && fail netdiff "a netlist differs from itself: $(head -1 self.diff)"

# Placed and routed a group at a time; pnr's report of a run that
# fails is what pcbcheck finds in its result.
first=1
for g in $(grep -v '^board$' groups); do
	[ $first = 1 ] && cp t.pcb t.first.pcb
	run status "$pnrcpu" 100 0,1 "pnr.$g" "pnr.$g" "$B/pnr" -L "$L" -g "$g" t.pcb ||
		exit 1
	if [ "$st" = 1 ]; then
		if [ ! -f t.fail.pcb ]; then
			fail pnr "pnr -g $g fails and writes no t.fail.pcb"
			exit 1
		fi
		# What pnr tells: each fault of its result, as pcbcheck tells it.
		grep '^t\.fail\.pcb:[0-9]*: ' "pnr.$g" |
			grep -v -e ': note: ' -e ': warning: ' >told.raw
		sed 's/ (before pnr)$//; s/; laid by pnr .*//' told.raw | sort -u >told
		run status 1 100 0,1 found.k check.err "$B/pcbcheck" -k -L "$L" \
			t.fail.pcb
		grep -v -e '^note ' -e '^warning ' -e '^silk ' found.k | sort -u >found.k2
		sed 's/^[a-z]* //' found.k2 | sort -u >found
		comm -23 told found >untrue
		[ -s untrue ] && fail pnr "pnr -g $g tells a fault pcbcheck does not find: $(head -1 untrue | cut -c1-200)"
		# What pcbcheck finds and pnr does not tell: but the silkscreen,
		# only nets in pieces and decoupling capacitors too far of a net
		# (that of the first pad named) with no pin in the group, and
		# the latter with a pad of a part not placed too, which are not
		# the run's (pnr(1)); each run before made its connections, so
		# a net in pieces is this one's.
		comm -13 told found >untold
		awk -v g="$g." '
		FILENAME == "t.nl" && $1 == "part" {
			for (i = 3; i < NF; i++) if ($i == "name") {
				ref[$(i+1)] = $2; name[$2] = $(i+1)
			}
			next
		}
		FILENAME == "t.nl" && $1 == "net" {
			for (i = 3; i <= NF; i++) netof[$i] = $2
			pins[$2] = $0
			next
		}
		FILENAME == "t.fail.pcb" { if ($1 == "part") placed[$2] = 1; next }
		FILENAME == "found.k2" {
			line = $0; sub(/^[a-z]* /, "", line)
			if (!(line in untold)) next
			if ($1 == "pieces" || $1 == "decap") {
				net = ""
				for (i = 2; i <= NF && net == ""; i++) {
					p = $i; sub(/\.[^.]*$/, "", p)
					if (!(p in ref)) continue
					pin = ref[p] substr($i, length(p) + 1)
					net = pin in netof ? netof[pin] : "-"
				}
				ingroup = 0; open = 0
				n = split(pins[net], w, " ")
				for (i = 3; i <= n; i++) {
					split(w[i], q, ".")
					if (!(q[1] in name)) continue
					part = name[q[1]]
					if (index(part ".", g) == 1) ingroup = 1
					if (!(part in placed)) open = 1
				}
				if (!ingroup || (open && $1 == "decap")) next
			}
			print line
			next
		}
		{ untold[$0] = 1 }
		' untold t.nl t.fail.pcb found.k2 >missed
		[ -s missed ] && fail pnr "pnr -g $g does not tell a fault pcbcheck finds: $(head -1 missed | cut -c1-200)"
		# pnr's own copper keeps the rules (pnr(1)).
		grep '; laid by pnr ' told.raw >laid
		[ -s laid ] && fail pnrrule "pnr -g $g lays copper at fault: $(head -1 laid | cut -c1-250)"
		# Its stubs, stricter than pcbcheck (pnr(1)), as of the whole
		# board below.
		run stub 5 200 0,1 stub.out stub.err "$T/stub" -L "$L" \
			t.fail.pcb &&
			[ "$st" = 1 ] && fail stub "pnr -g $g: $(wc -l <stub.out) turns short of a stub: $(head -1 stub.out | cut -c1-200)"
		echo "pnr -g $g failed" >pnr.failed
		exit $bad
	fi
	if [ $first = 1 ]; then
		# The same input gives the same output.
		run status "$pnrcpu" 100 0 pnr.again pnr.again "$B/pnr" -L "$L" \
			-g "$g" -o t.again.pcb t.first.pcb &&
			! cmp -s t.pcb t.again.pcb &&
			fail pnr "pnr -g $g writes other lines run again on its input"
		first=0
	fi
done

# The board, whole: pcbcheck finds no fault but of the silkscreen,
# which pnr leaves (pnr(1)).
if run pcbcheck 1 100 0,1 check.k check.err "$B/pcbcheck" -k -L "$L" t.pcb; then
	grep -v -e '^note ' -e '^warning ' -e '^silk ' check.k >faults
	[ -s faults ] && fail pcbcheck "pnr's board has faults: $(head -1 faults | cut -c1-200)"
	[ -s check.err ] && fail pcbcheck "$(head -1 check.err | cut -c1-200)"
	# Copper of a net touching but soundly (pnr(1)).
	grep '^warning .* only grazes ' check.k >grazes
	[ -s grazes ] && fail graze "pnr's board has a graze: $(head -1 grazes | cut -c1-200)"
fi
# Nothing more for pnr to do: a second run writes no line.
cp t.pcb t.done.pcb
run idempotence "$pnrcpu" 100 0 pnr.done pnr.done "$B/pnr" -L "$L" t.done.pcb &&
	! cmp -s t.pcb t.done.pcb &&
	fail idempotence "pnr adds to a finished board: $(diff t.pcb t.done.pcb | grep -m1 '^>')"

# Its files.
mkdir v g gv
run status 1 100 0 pcbvec.out pcbvec.err "$B/pcbvec" -L "$L" -o v t.pcb
run status 1 100 0 pcbgerber.out pcbgerber.err "$B/pcbgerber" -L "$L" -o g t.pcb
run status 0.5 100 0 bom.csv bom.err "$B/pcbbom" -L "$L" t.pcb
run status 0.5 100 0 cpl.csv cpl.err "$B/pcbcpl" -L "$L" t.pcb
run status 1 100 0 board.ps vecps.err "$B/vecps" v/edge.vec v/top.vec v/topsilk.vec

# The copper joins what the netlist joins.
if [ -f v/top.vec ]; then
	run status 10 1000 0 copper.nl vecras.err "$T/vecras" net -r 0.02 t.nl v &&
		run copper 0.5 100 0,1 copper.diff netdiff.err "$B/netdiff" t.nl \
			copper.nl &&
		[ "$st" = 1 ] &&
		fail copper "the copper differs from the netlist: $(head -1 copper.diff)"
fi

# The Gerbers read back draw what pcbvec draws.
for f in g/*.gbr g/*.drl; do
	[ -f "$f" ] || continue
	n=$(basename "$f")
	n=${n%.*}
	[ "$n" = fab ] && continue
	run status 0.5 100 0 "gv/$n.vec" gbrvec.err "$B/gbrvec" "$f" || continue
	[ -f "v/$n.vec" ] || { fail gerber "pcbvec writes no $n.vec"; continue; }
	# The outline, a line 0.05 wide in the Gerber, is a hairline in vec.
	run gerber 20 1000 0,1 "gv/$n.diff" vecras.err "$T/vecras" cmp -r 0.01 \
		-t 0.02 -h 0.05 "v/$n.vec" "gv/$n.vec" &&
		[ "$st" = 1 ] && fail gerber "$n: $(head -1 "gv/$n.diff")"
done

# The tracks pnr lays have none of the shapes pcbcheck notes: no jog
# where a way round fits, no acute turn, no run under 0.05 mm, no right
# angle where a cut at 45 degrees fits (pnr(1)).
grep -e 'note: a track of [^ ]* jogs' -e 'note: a track of [^ ]* turns at' \
	-e 'note: a track of [^ ]* has a run' check.k >shapes
[ -s shapes ] && fail shape "$(wc -l <shapes) shape notes of pnr's tracks: $(head -1 shapes | sed 's/^note //' | cut -c1-200)"

# No copper of a net comes nearer other copper of that net than rule
# clearance without touching it (pnr(1)), measured exactly (near).
run near 5 200 0,1 near.out near.err "$T/near" -L "$L" t.pcb &&
	[ "$st" = 1 ] && fail near "$(wc -l <near.out) near misses of a net's copper: $(head -1 near.out | cut -c1-200)"

# A track runs straight past a pad's edge by its width before it turns
# (pnr(1)), stricter than pcbcheck's note of a turn in a pad's mask
# opening (pcb(5), Shape), measured exactly (stub).
run stub 5 200 0,1 stub.out stub.err "$T/stub" -L "$L" t.pcb &&
	[ "$st" = 1 ] && fail stub "$(wc -l <stub.out) turns short of a stub: $(head -1 stub.out | cut -c1-200)"

# Faults put into the finished board, one at a time: pcbcheck finds
# each.  The pads come from pcbvec's drawing of the top, a line each:
# PIN NET X Y X0 Y0 X1 Y1.
[ -s faults ] || [ ! -f v/top.vec ] && exit $bad
awk '
$1 == "part" { net = "-"; next }
$1 == "net" { net = NF > 1 ? $2 : "-"; next }
$1 == "poly" || $1 == "disk" {
	if ($1 == "disk") {
		x0 = $2 - $4; x1 = $2 + $4; y0 = $3 - $4; y1 = $3 + $4
	} else {
		x0 = x1 = $2; y0 = y1 = $3
		for (i = 2; i < NF; i += 2) {
			if ($i < x0) x0 = $i; if ($i > x1) x1 = $i
			if ($(i+1) < y0) y0 = $(i+1); if ($(i+1) > y1) y1 = $(i+1)
		}
	}
	next
}
$1 == "pin" { print $2, net, $3, $4, x0, y0, x1, y1 }
' v/top.vec >pads

# inject KINDS WHAT: pcbcheck m.pcb must find a fault of one of KINDS
# (a list by commas).
inject() {
	run status 1 100 0,1 m.k m.err "$B/pcbcheck" -k -L "$L" m.pcb || return
	for k in $(echo "$1" | tr , ' '); do
		grep -q "^$k " m.k && return
	done
	fail inject "pcbcheck finds no $1 fault in the board with $2: $(grep -v -m1 -e '^note ' -e '^warning ' m.k | cut -c1-150)"
}

# Two pads of one part side by side, the one on a net, the other on
# another or none: a track from the one to the other is a short, and
# one that stops 0.1 mm short of the other is too near it.
pair=$(awk '
{ split($1, p, "."); ref[NR] = p[1]; for (i = 1; i <= 8; i++) f[NR, i] = $i }
END {
	for (a = 1; a <= NR; a++)
		for (b = 1; b <= NR; b++) {
			if (a == b || ref[a] != ref[b] || f[a, 2] == "-" ||
			    f[a, 2] == f[b, 2])
				continue
			dx = f[b, 3] - f[a, 3]; dy = f[b, 4] - f[a, 4]
			if (dy * dy < 1e-12 && dx * dx > 0) {
				e = dx > 0 ? f[b, 5] : f[b, 7]; s = dx > 0 ? 1 : -1
				stop = e - s * 0.175
				if ((stop - f[a, 3]) * s <= 0) continue
				printf "%s %s %s %s %s %s %s %s\n", f[a, 2], f[a, 3],
				    f[a, 4], f[b, 3], f[b, 4], stop, f[a, 4], f[a, 1]
				exit
			}
			if (dx * dx < 1e-12 && dy * dy > 0) {
				e = dy > 0 ? f[b, 6] : f[b, 8]; s = dy > 0 ? 1 : -1
				stop = e - s * 0.175
				if ((stop - f[a, 4]) * s <= 0) continue
				printf "%s %s %s %s %s %s %s %s\n", f[a, 2], f[a, 3],
				    f[a, 4], f[b, 3], f[b, 4], f[a, 3], stop, f[a, 1]
				exit
			}
		}
}' pads)
if [ -n "$pair" ]; then
	set -- $pair
	{ cat t.pcb; echo "track $1 top $2 $3 $4 $5 width 0.15"; } >m.pcb
	inject short "a track of $1 from $8 across to the next pad"
	{ cat t.pcb; echo "track $1 top $2 $3 $6 $7 width 0.15"; } >m.pcb
	inject clearance,short "a track of $1 from $8 to 0.1 mm from the next pad"
fi

# A part moved so that a pad of it crosses the outline (at x 0).
set -- $(awk '
FILENAME == "t.nl" && $1 == "part" {
	for (i = 3; i < NF; i++) if ($i == "name") name[$(i+1)] = $2
	next
}
FILENAME == "pads" { split($1, p, "."); if (!(p[1] in x0) || $5 < x0[p[1]]) x0[p[1]] = $5; next }
$1 == "part" && ($2 in name) && (name[$2] in x0) {
	print FNR, $3 - x0[name[$2]] - 0.1, name[$2]; exit
}' t.nl pads t.pcb)
if [ $# = 3 ]; then
	awk -v l="$1" -v x="$2" 'NR == l { $3 = x } { print }' t.pcb >m.pcb
	inject edge "$3 moved over the left edge"
fi

# A track cut out, of a net of no pour or plane; a track narrowed under
# rule trackmin.
set -- $(awk '
$1 == "pour" || $1 == "plane" { poured[$2] = 1 }
$1 == "track" { n++; line[n] = FNR; net[n] = $2 }
END { for (i = 1; i <= n; i++) if (!(net[i] in poured)) { print line[i], net[i]; exit } }' t.pcb)
if [ $# = 2 ]; then
	# Without the track the copper no longer joins its net (pnr lays no
	# more copper than joins a net once), and pcbcheck finds it so.  A track
	# is told redundant only where pcbcheck too finds the net joined
	# without it: the raster, at 0.02 mm, closes a narrower gap.
	awk -v l="$1" 'NR != l' t.pcb >m.pcb
	mkdir mv
	if run status 1 100 0,1 m.k m.err "$B/pcbcheck" -k -L "$L" m.pcb &&
		! grep -q -e '^pieces ' -e '^end ' -e '^unjoined ' m.k &&
		run status 1 100 0 m.out m.err "$B/pcbvec" -L "$L" -o mv m.pcb &&
		run status 10 1000 0 m.nl vecras.err "$T/vecras" net -r 0.02 t.nl mv &&
		run status 0.5 100 0,1 m.diff netdiff.err "$B/netdiff" t.nl m.nl; then
		if [ "$st" = 0 ]; then
			fail redundant "pnr lays a track of $2, line $1, that its net is joined without"
		else
			inject pieces,end,unjoined "a track of $2 left out"
		fi
	fi
	awk -v l="$1" 'NR == l { sub(/ width [0-9.]*$/, ""); $0 = $0 " width 0.1" } { print }' \
		t.pcb >m.pcb
	inject width "a track of $2 0.1 mm wide"
fi

exit $bad
