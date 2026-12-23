# SPDX-License-Identifier: GPL-3.0-only
# board.mk -- the standard targets of a board built with PliEDA
# Copyright (c) 2026 Stanford Research Systems, Inc.
#
# A board's Makefile includes this file, after setting any variable
# below it wants otherwise; plieda-project(7) is its manual.

# The tree of PliEDA this file is in.
PLIEDA ?= $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
P := $(PLIEDA)/build
# The board's own libraries, searched before PliEDA's.
LIBS ?=
L := $(foreach d,$(LIBS) $(PLIEDA)/lib,-L $(d))

# The board's name: of the one schematic in the directory.
ifeq ($(origin NAME),undefined)
NAME := $(basename $(wildcard *.sch))
ifneq ($(words $(NAME)),1)
$(error NAME is not set and the directory holds $(words $(NAME)) .sch \
	files, not one: $(wildcard *.sch))
endif
endif

SCH ?= $(NAME).sch
BOARD ?= $(wildcard $(NAME).pcb)
# The board's own parts, then the libraries': a change in either remakes
# what uses them.
LIBDIRS := $(LIBS) $(PLIEDA)/lib
# Their directories too: a file taken away changes which one is used.
SYM ?= $(wildcard symbols/*.sym tables/*.tab sheets/* symbols/. tables/. \
	sheets/.) $(foreach d,$(LIBDIRS),$(wildcard $(d)/symbols/*.sym \
	$(d)/tables/*.tab $(d)/sheets/* $(d)/symbols/. $(d)/tables/. \
	$(d)/sheets/.))
PCBSRC ?= $(BOARD) $(wildcard footprints/*.fp footprints/.) \
	$(foreach d,$(LIBDIRS),$(wildcard $(d)/footprints/*.fp \
	$(d)/footprints/.))
DATASHEETS ?= datasheets

# The fields of the drawings, from the schematic.
field = $(shell sed -n 's/^$(1) //p' $(SCH) | head -1)
TITLE ?= $(or $(call field,field Board),$(call field,page))
DRAWN ?= $(call field,field Drawn)
DATE ?= $(call field,field Date)
# PDFs dated by the schematic's Date, so that a build makes the same
# bytes every time; a month and year (October 2027) is its first day.
# DATEEPOCH sets e to the date in seconds, or stops.
DATEEPOCH = e=$$(date -u -d "$(DATE)" +%s 2>/dev/null || \
	date -u -d "1 $(DATE)" +%s 2>/dev/null) || \
	{ echo "$(SCH): the Date field \"$(DATE)\" is no date" >&2; exit 1; }
PS2PDF = $(DATEEPOCH); SOURCE_DATE_EPOCH=$$e ps2pdf
# The schematic's other title fields, for the board's title block too.
FIELDS = $(filter-out Title Rev Date Drawn View File,$(shell sed -n \
	's/^field \([^ ]*\) .*/\1/p' $(SCH) | sort -u))

# The fab set: its files' prefix (REV is the board's revision there),
# the sheet of the board's drawing, and what goes in it.
F ?= $(NAME)
PCBSHEET ?= $(firstword $(wildcard sheets/pcb_a.sheet \
	$(addsuffix /sheets/pcb_a.sheet,$(LIBS) $(PLIEDA)/lib)))
FAB_CPL ?= yes
# The libraries and fields of the board's sheet, $(1) its revision.
SHEETOPTS = $(foreach d,$(CURDIR) $(abspath $(LIBS)) $(PLIEDA)/lib,-L $(d)) \
	-f "Title=$(TITLE)" -f Rev=$(1) -f "Date=$(DATE)" -f "Drawn=$(DRAWN)" \
	$(foreach k,$(FIELDS),-f "$(k)=$(call field,field $(k))") \
	-f View=top -f File=$(BOARD)

.SILENT:

# never rebuild the toolchain from here: its binaries are PliEDA's
MAKEFLAGS += --no-builtin-rules
.SUFFIXES:
$(P)/%: ;

all: out/$(NAME).pdf out/$(NAME).nl out/check

vec: out/$(NAME).vec
ps: out/$(NAME).ps
pdf: out/$(NAME).pdf
netlist: out/$(NAME).nl
check: out/check
datasheets: out/$(NAME).nl
	$(DSCHECK)

out/$(NAME).vec: $(SCH) $(P)/schdraw $(SYM)
	mkdir -p out
	$(P)/schdraw $(L) $(SCH) > $@.new && mv $@.new $@ || { rm -f $@; exit 1; }

out/$(NAME).nl: $(SCH) $(P)/schnet $(SYM)
	mkdir -p out
	$(P)/schnet $(L) $(SCH) > $@.new && mv $@.new $@

out/$(NAME).ps: out/$(NAME).vec $(P)/vecps
	$(P)/vecps -f "Title=$(TITLE)" out/$(NAME).vec > $@

out/$(NAME).pdf: out/$(NAME).ps
	$(PS2PDF) out/$(NAME).ps $@

# Each mpn's datasheet, errata and docs name files in DATASHEETS; a PDF
# there that no mpn names is a note.
DSCHECK = sh $(PLIEDA)/tools/datasheets.sh out/$(NAME).nl $(DATASHEETS)

out/datasheets.done: out/$(NAME).nl $(wildcard $(DATASHEETS)/.) \
		$(PLIEDA)/tools/datasheets.sh
	$(DSCHECK) && touch $@

# Each note made in a viewer (o) and not yet deleted: a fault, by its
# file, so no check passes while one is open. So is a delete that says
# no time, but not one written before NOTETIMED, when none had to.
NOTETIMED = 2026-12-19T03:00:00Z
NOTECHECK = s=0; for f in $$(find . -name '*.notes' -not -path './fab/*'); do \
	o=$$($(P)/schview -l -n "$$f") || exit 2; \
	[ -z "$$o" ] || { printf '%s\n' "$$o" | sed "s|^|$$f: open |"; s=1; }; \
	awk -v from=$(NOTETIMED) '$$1 != "note" { next } \
		$$4 ~ /^[0-9]+-[0-9]+-[0-9]+T[0-9]+:[0-9]+:[0-9]+Z$$/ { \
		t = $$4; next } $$3 == "delete" && t >= from { bad = 1; \
		print FILENAME ":" FNR ": note " $$2 " deleted with no time" } \
		END { exit bad }' "$$f" || s=1; \
	done; exit $$s

notes: FORCE
	$(NOTECHECK)

# The status records of the repository's history, if the board is in
# one: an mpn comes to be tested only as a dated bill of materials
# shows it.
HISTCHECK = ! git rev-parse --git-dir >/dev/null 2>&1 || \
	$(PLIEDA)/tools/hooks/commit-msg --history

# Each item of PliEDA's REVIEW.md reviewed, review(5): its latest
# record in the board's review log neither fail nor older than the
# board's sources, but an item tagged [auto: CHECK], which the checks
# of fab cover. The check, during design, holds only a fail
# or a bad record a fault; fab holds the whole.
REVIEWLOG ?= notes/review.log
REVCHECK = sh $(PLIEDA)/tools/review.sh $(1) $(PLIEDA)/REVIEW.md \
	$(REVIEWLOG) $(SCH) $(BOARD) symbols tables footprints sheets

review: FORCE
	$(call REVCHECK)
review-status: FORCE
	$(call REVCHECK,-s)

out/check: out/$(NAME).nl out/datasheets.done $(P)/schcheck FORCE
	$(P)/schcheck out/$(NAME).nl && ($(NOTECHECK)) && ($(HISTCHECK)) && \
	$(call REVCHECK,-c) && touch $@

# git refuses a commit that breaks the status records.
hooks:
	git config core.hooksPath $(PLIEDA)/tools/hooks

# The viewers' notes are kept with the board, not in out/: they are the
# log of its review, committed with it.  The board, if there is one,
# shows which parts it does not place yet.  VIEWOPTS goes to both
# viewers before the files (-name dwm@M:T; paths absolute).
VIEWOPTS ?=
view: out/$(NAME).vec
	mkdir -p notes
	$(P)/schview $(VIEWOPTS) -n notes/$(NAME).sch.notes \
	    $(if $(BOARD),-p $(BOARD)) \
	    out/$(NAME).vec

# The board's check: its findings other than notes shown, all of them
# in out/pcbcheck.out; $(1) its options (fab's -w).
PCBCHECK = $(P)/pcbcheck $(1) $(L) $(BOARD) > out/pcbcheck.out; \
	s=$$?; grep -v ': note:' out/pcbcheck.out; exit $$s
pcbcheck: out/$(NAME).nl
	$(call PCBCHECK)

gerbers:
	rm -rf out/gerber
	mkdir -p out/gerber
	$(P)/pcbgerber $(L) -n "" -o out/gerber $(BOARD)
bom:
	mkdir -p out
	$(P)/pcbbom $(L) $(BOARD) > out/$(NAME)-bom.csv
cpl:
	mkdir -p out
	$(P)/pcbcpl $(L) $(BOARD) > out/$(NAME)-cpl.csv
# The layers; a part not placed is left out and fails it (pcbvec(1)).
layers:
	find out/vec ! -type d ! -name '*.notes' -delete 2>/dev/null; true
	mkdir -p out/vec
	$(P)/pcbvec $(L) -o out/vec $(BOARD)
# The layers in pcbview, the first underneath: the bottom's, the
# copper from the bottom up, the top's, the outline, the holes and
# the fabrication drawing (hidden at first, f); round them the sheet of
# the board's drawing, its revision the netlist's if there is one.
pcbview: layers
	mkdir -p notes
	rev=$$(sed -n 's/^rev //p' out/$(NAME).nl 2>/dev/null); \
	cd out/vec && $(P)/pcbview $(VIEWOPTS) \
	    -n $(abspath notes/$(NAME).pcb.notes) \
	    $(if $(PCBSHEET),-S $(abspath $(PCBSHEET)) \
	    $(call SHEETOPTS,$$rev)) \
	    $$(for f in bottompaste bottommask \
	    bottomcourt bottomsilk bottom in9 in8 in7 in6 in5 in4 in3 in2 in1 \
	    top topsilk topcourt topmask toppaste edge drill fab; do \
	    [ -f $$f.vec ] && echo $$f.vec; done)

# fab/ is rebuilt whenever the board, its footprints, the netlist or the
# schematic change, and only when the board's checks pass with no
# warning and its whole review passes. prefab builds the same set into
# out/prefab, by the same gates but the review, and never touches fab/.
FABSRC = $(PCBSRC) out/$(NAME).nl out/$(NAME).pdf $(wildcard $(PCBSHEET)) \
	out/datasheets.done $(P)/schcheck \
	$(P)/pcbcheck $(P)/pcbgerber $(P)/pcbbom $(P)/pcbvec $(P)/vecps
define FABGATES
$(NOTECHECK)
$(P)/schcheck -w out/$(NAME).nl
$(call PCBCHECK,-w)
endef
# The set into the folder $(1), its revision the netlist's.
FABINTO = rev=$$(sed -n 's/^rev //p' out/$(NAME).nl) && test -n "$$rev" && \
	$(MAKE) --no-print-directory fabset REV=$$rev FABDIR=$(1)

fab: out/fab.done
out/fab.done: $(FABSRC) $(PLIEDA)/REVIEW.md $(PLIEDA)/tools/review.sh
	$(FABGATES)
	$(call REVCHECK)
	$(call FABINTO,fab)
	touch $@

prefab: out/prefab.done
out/prefab.done: $(FABSRC)
	$(FABGATES)
	$(call FABINTO,out/prefab)
	touch $@

# The set, into FABDIR: built aside in out/fab and swapped in whole,
# the dated bills of materials of builds ordered in FABDIR kept. Built
# in one place for every FABDIR: ps2pdf puts the path of a PDF into
# its ID, and fab and prefab must make the same bytes.
# The board's drawing has the same pages for every board: the
# fabrication drawing, the copper from the top through each inner layer
# there is to the bottom, the silkscreens, masks and pastes, and the
# board as made from the top and from the bottom, on one page if the
# two fit there side by side or one above the other, else on two.
FABDIR = fab
fabset:
	rm -rf out/fab
	mkdir -p out/fab/gerber
	$(P)/pcbgerber $(L) -n "" -o out/fab/gerber $(BOARD)
	$(P)/pcbbom $(L) $(BOARD) > out/fab/$(F)-bom.csv
	$(if $(filter yes,$(FAB_CPL)),$(P)/pcbcpl $(L) $(BOARD) > out/fab/$(F)-cpl.csv)
	$(if $(filter yes,$(FAB_CPL)),$(P)/pcbbom -a $(L) $(BOARD) > out/fab/$(F)-asm-bom.csv)
	cp out/$(NAME).pdf out/fab/$(F)-sch.pdf
	find out/vec ! -type d ! -name '*.notes' -delete 2>/dev/null; true
	mkdir -p out/vec
	$(P)/pcbvec $(L) -o out/vec $(BOARD)
	cd out/vec && $(P)/vecps -b -s $(abspath $(PCBSHEET)) \
	    $(call SHEETOPTS,$(REV)) fab.vec:Layer=Fab top.vec:Layer=F.Cu \
	    $$(n=1; while [ -f in$$n.vec ]; do \
	    echo in$$n.vec:Layer=In$$n.Cu; n=$$((n + 1)); done) \
	    bottom.vec:Layer=B.Cu \
	    topsilk.vec:Layer=F.Silkscreen bottomsilk.vec:Layer=B.Silkscreen \
	    topmask.vec:Layer=F.Mask bottommask.vec:Layer=B.Mask \
	    toppaste.vec:Layer=F.Paste bottompaste.vec:Layer=B.Paste \
	    edge.vec drill.vec real:both > ../pcb.ps
	$(PS2PDF) out/pcb.ps out/fab/$(F)-pcb.pdf
	$(DATEEPOCH); cd out/fab/gerber && touch -d "@$$e" * && \
	    zip -q -X ../$(F)-gerber.zip *
	for f in $(FABDIR)/*-bom-[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9].csv; do \
	    [ ! -f "$$f" ] || cp -p "$$f" out/fab/ || exit 1; done
	d='$(FABDIR)' && rm -rf "$${d:?}" && mv out/fab "$$d"

# The viewers' notes stay: they are open work, not output.
clean:
	find out ! -type d ! -name '*.notes' -delete 2>/dev/null; \
	find out -type d -empty -delete 2>/dev/null; true

FORCE:

.PHONY: all vec ps pdf netlist check datasheets notes review \
	review-status hooks view pcbcheck gerbers bom cpl layers pcbview \
	fab prefab fabset clean FORCE
