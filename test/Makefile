# The tests of PliEDA.  make here builds the programs (../Makefile, into
# ../build) and the programs the tests need, then
# runs run.sh: every group, or those named in GROUPS.
#
# make                       every test
# make GROUPS='sch pcb'      some groups, as run.sh lists them

B := ../build
CFLAGS := -std=c99 -pedantic-errors -Werror -Wall -Wextra

run: $(B)/budget $(B)/xkey $(B)/schconn
	cd .. && sh test/run.sh $(GROUPS)

progs:
	$(MAKE) -C .. all

# A runner that holds each case to its budget.
$(B)/budget: budget.c | progs
	$(CC) $(CFLAGS) $< -o $@

# A sender of keys and the mouse to a window, by XTest.
$(B)/xkey: xkey.c | progs
	$(CC) $(CFLAGS) $< -lXtst -lXdamage -lX11 -o $@

# A checker of a drawing against its netlist.
$(B)/schconn: schconn.c | progs
	$(CC) $(CFLAGS) $< -lm -o $@

.PHONY: run progs
