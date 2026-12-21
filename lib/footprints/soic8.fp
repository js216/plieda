# soic8 -- SOIC-8, 3.9 mm body 4.9 mm long, 1.27 mm pitch (IPC-7351
# nominal): pin 1 at the origin, pins 1 to 4 down the left row,
# 5 to 8 up the right, rows 5.4 mm apart
status untested
pad 1 rrect 0 0 1.55 0.6
pad 2 rrect 0 -1.270 1.55 0.6
pad 3 rrect 0 -2.540 1.55 0.6
pad 4 rrect 0 -3.810 1.55 0.6
pad 5 rrect 5.4 -3.810 1.55 0.6
pad 6 rrect 5.4 -2.540 1.55 0.6
pad 7 rrect 5.4 -1.270 1.55 0.6
pad 8 rrect 5.4 0 1.55 0.6
# courtyard 0.5 mm round the pads (IPC-7351 level A), room for the fill
court -1.275 -4.855 6.675 1.045
silk 0.15 -0.8 0.645 4.45 0.645
silk 0.15 0.95 -4.455 4.45 -4.455
# the supplier's placement stands the part with its rows across, pin 1
# bottom left: a quarter turn counterclockwise from this zero
assembly at 2.7 -1.905 rot -90
# pin 1 marked by a dot outside its corner
silk 0.5 -1.30 1.00 -1.30 1.00
