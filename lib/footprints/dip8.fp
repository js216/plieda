# dip8 -- 8-pin DIP, 0.3 in rows, 0.1 in pitch: pin 1 at the origin,
# pins 1 to 4 down the left row, 5 to 8 up the right; 1.47 mm lands,
# 0.81 mm drills, as the old board had them
status untested
hole 1 0 0 1.47 0.81
hole 2 0 -2.54 1.47 0.81
hole 3 0 -5.08 1.47 0.81
hole 4 0 -7.62 1.47 0.81
hole 5 7.62 -7.62 1.47 0.81
hole 6 7.62 -5.08 1.47 0.81
hole 7 7.62 -2.54 1.47 0.81
hole 8 7.62 0 1.47 0.81
court -1.0 -8.6 8.62 1.0
silk 0.15 1.2 1.0 3.0 1.0 3.81 0.2 4.62 1.0 6.42 1.0
silk 0.15 1.2 -8.6 6.42 -8.6
assembly at 3.81 -3.81 rot 0
# pin 1 marked by a dot beside its land, as well as the notch
silk 0.5 -1.20 1.10 -1.20 1.10
# lead: 0.46 by 0.25, the usual DIP lead below its shoulder (no datasheet)
lead 0.46 rect 0.25
