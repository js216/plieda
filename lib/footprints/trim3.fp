# trim3 -- a single-turn trimmer, three leads 0.1 in apart in line,
# pin 1 at the origin, the wiper, pin 2, in the middle
status untested
hole 1 0 0 1.52 0.81
hole 2 2.54 0 1.52 0.81
hole 3 5.08 0 1.52 0.81
court -1.5 -2.6 6.58 2.6
assembly at 2.54 0 rot 0
# pin 1 marked by a dot beside its land
silk 0.5 -1.20 -1.30 -1.20 -1.30
# lead: 0.5 square, the usual single-turn trimmer's (no datasheet)
lead 0.5 square
