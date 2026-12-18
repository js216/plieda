# psw -- the C&K NE18 2U push-button power switch, PC pins, per the
# NE18 datasheet: rows 6.00 apart, the throws 12.55 apart across, the
# commons, 2 and 5, 10.00 apart, holes 1.3; body out past the board edge
status untested
hole 1 0 0 2.9 1.3
hole 2 6 -1.275 2.9 1.3
hole 3 12 0 2.9 1.3
hole 4 0 -12.55 2.9 1.3
hole 5 6 -11.275 2.9 1.3
hole 6 12 -12.55 2.9 1.3
court -4.2 -14.6 36.4 1.83
assembly at 6 -6.275 rot 0
# pin 1 marked by a dot beside its land
silk 0.5 -2.20 1.00 -2.20 1.00
# lead: PC pins 1.0 by 0.4, the NE18 drawing (NE1839EE)
lead 1.0 rect 0.4
# pin1 none: its body out past the board edge fixes its way round
pin1 none
