PROGS := schdraw schnet schcheck schgroups netdiff pcbcheck pnr pcbgerber \
	pcbvec pcbbom pcbcpl gbrvec vecps schview pcbview

LIB := util stroke schsrc pgon pcbsrc pcbsheet pcbshape pcbcopper pcbplot pcbfab vgview vecgl

CFLAGS := -std=c99 -D_XOPEN_SOURCE=700 -pedantic-errors -Werror \
	-Wall -Wextra -Wshadow -Wconversion -Wundef -Wformat=2 -Wcast-qual \
	-Wwrite-strings -Wstrict-prototypes -Wmissing-prototypes \
	-Wold-style-definition -Wvla -Wlogical-op -Wduplicated-cond \
	-fsanitize=undefined -fsanitize-trap=all \
	-fno-omit-frame-pointer -g -O2 -MMD -MP

LDLIBS := -lX11 -lGL -lm

LDFLAGS := -Wl,--as-needed

# The monitors, of vgview.o, which the viewers link.
build/schview build/pcbview: LDLIBS += -lXinerama

all: $(addprefix build/,$(PROGS))

# pnr is two files of its own.
build/pnr: build/pnrroute.o

# The version the outputs name: of the tree built, -dirty with changes
# not committed.  Rewritten only when it changes.
VERSION := $(shell git -C $(CURDIR) describe --always --dirty 2>/dev/null \
	|| echo unknown)
VERSION_LINE := \#define PLIEDA_VERSION "$(VERSION)"
ifneq ($(VERSION_LINE),$(shell cat build/version.h 2>/dev/null))
build/version.h: FORCE
endif
build/version.h:
	@mkdir -p build
	echo '$(VERSION_LINE)' > $@

build/pcbgerber.o build/vecps.o: build/version.h
build/pcbgerber.o build/vecps.o: CFLAGS += -iquote build

build/%.o: src/%.c
	@mkdir -p build
	$(CC) $(CFLAGS) -c $< -o $@

build/libplieda.a: $(addprefix build/,$(addsuffix .o,$(LIB)))
	ar rcs $@ $^

build/%: build/%.o build/libplieda.a
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

# The programs of the tests in test/, for make test; not installed.
TESTPROGS := gen near stub trun vecras
TESTJOBS := 8

build/test/%: test/%.c build/libplieda.a
	@mkdir -p build/test
	$(CC) $(CFLAGS) -iquote src $(LDFLAGS) $< build/libplieda.a -lm -o $@

test: all $(addprefix build/test/,$(TESTPROGS))
	sh test/run.sh -j $(TESTJOBS)

# Static Code Analysis

SRCS := $(wildcard src/*.c)
HDRS := $(wildcard src/*.h)

check: format cppcheck analyze status
	@echo "check: all passed"

analyze: $(patsubst src/%.c,build/analyze/%.o,$(SRCS))

# One file at a time, under a 4G memory cap: the analyzer takes up to
# 1.8G, on pcbsrc.c, but has taken 3.5G on one file before (the
# relation-based schdraw.c) and 4G (pcbroute in one file).
.NOTPARALLEL: analyze

# Without the sanitizer: its checks of the arguments, inserted after
# the code has used them, read to the analyzer as checks for NULL too
# late.
ANALYZE_CFLAGS = $(filter-out -fsanitize%,$(CFLAGS)) -fanalyzer

build/analyze/pcbgerber.o build/analyze/vecps.o: build/version.h
build/analyze/pcbgerber.o build/analyze/vecps.o: CFLAGS += -iquote build

build/analyze/%.o: src/%.c
	@mkdir -p build/analyze
	$(CC) $(ANALYZE_CFLAGS) -c $< -o $@

format:
	clang-format --dry-run -Werror $(SRCS) $(HDRS)

cppcheck:
	cppcheck --enable=warning,style,performance,portability,unusedFunction \
		--inconclusive --std=c99 --force --quiet --error-exitcode=1 \
		--check-level=exhaustive $(SRCS)

tidy:
	rm -rf build/tidy build/compile_commands.json
	mkdir -p build/tidy
	bear --output build/compile_commands.json -- \
		$(MAKE) --no-print-directory tidy-objs
	run-clang-tidy -quiet -p build $(SRCS)

tidy-objs: $(patsubst src/%.c,build/tidy/%.o,$(SRCS))

build/tidy/%.o: src/%.c
	clang -std=c99 -D_XOPEN_SOURCE=700 -c $< -o $@

# The library parts' status records, through all history
# (schsym(5)); hooks makes git refuse a commit that breaks them.
status:
	tools/hooks/commit-msg --history

hooks:
	git config core.hooksPath tools/hooks

clean:
	rm -rf build

.PHONY: FORCE all check format cppcheck analyze status hooks tidy tidy-objs \
	clean test

-include $(wildcard build/*.d build/test/*.d)
