# dip16 -- 16-pin DIP, 0.3 in rows, 0.1 in pitch: pin 1 at the origin,
# pins 1 to 8 down the left row, 9 to 16 up the right
status untested
hole 1 0 -0 1.47 0.81
hole 2 0 -2.54 1.47 0.81
hole 3 0 -5.08 1.47 0.81
hole 4 0 -7.62 1.47 0.81
hole 5 0 -10.16 1.47 0.81
hole 6 0 -12.7 1.47 0.81
hole 7 0 -15.24 1.47 0.81
hole 8 0 -17.78 1.47 0.81
hole 9 7.62 -17.78 1.47 0.81
hole 10 7.62 -15.24 1.47 0.81
hole 11 7.62 -12.7 1.47 0.81
hole 12 7.62 -10.16 1.47 0.81
hole 13 7.62 -7.62 1.47 0.81
hole 14 7.62 -5.08 1.47 0.81
hole 15 7.62 -2.54 1.47 0.81
hole 16 7.62 -0 1.47 0.81
court -1.0 -18.78 8.62 1.0
silk 0.15 1.2 1.0 3.0 1.0 3.81 0.2 4.62 1.0 6.42 1.0
silk 0.15 1.2 -18.78 6.42 -18.78
assembly at 3.81 -8.89 rot 0
# pin 1 marked by a dot beside its land, as well as the notch
silk 0.5 -1.20 1.10 -1.20 1.10
# lead: 0.46 by 0.25, the usual DIP lead below its shoulder (no datasheet)
lead 0.46 rect 0.25
