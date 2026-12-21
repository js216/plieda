# sot563 -- SOT-563, 6 leads, 0.3 wide (TI DRL0006A)
status untested
pad 1 rrect -0.7125 0.5 0.675 0.3
pad 2 rrect -0.7125 0 0.675 0.3
pad 3 rrect -0.7125 -0.5 0.675 0.3
pad 4 rrect 0.7125 -0.5 0.675 0.3
pad 5 rrect 0.7125 0 0.675 0.3
pad 6 rrect 0.7125 0.5 0.675 0.3
# pin 1: a bar above it
silk 0.15 -1.05 1.0 -0.55 1.0
court -1.2 -0.95 1.2 0.95
# the supplier's placement stands the part with pin 1 bottom right: a
# half turn from this zero
assembly at 0 0 rot 180
