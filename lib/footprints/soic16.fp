# soic16 -- SOIC-16, 3.9 mm body 9.9 mm long, 1.27 mm pitch (IPC-7351
# nominal): pin 1 at the origin, pins 1 to 8 down the left row,
# 9 to 16 up the right, rows 5.4 mm apart
status untested
pad 1 rrect 0 0 1.55 0.6
pad 2 rrect 0 -1.270 1.55 0.6
pad 3 rrect 0 -2.540 1.55 0.6
pad 4 rrect 0 -3.810 1.55 0.6
pad 5 rrect 0 -5.080 1.55 0.6
pad 6 rrect 0 -6.350 1.55 0.6
pad 7 rrect 0 -7.620 1.55 0.6
pad 8 rrect 0 -8.890 1.55 0.6
pad 9 rrect 5.4 -8.890 1.55 0.6
pad 10 rrect 5.4 -7.620 1.55 0.6
pad 11 rrect 5.4 -6.350 1.55 0.6
pad 12 rrect 5.4 -5.080 1.55 0.6
pad 13 rrect 5.4 -3.810 1.55 0.6
pad 14 rrect 5.4 -2.540 1.55 0.6
pad 15 rrect 5.4 -1.270 1.55 0.6
pad 16 rrect 5.4 0 1.55 0.6
# courtyard 0.5 mm round the pads (IPC-7351 level A), room for the fill
court -1.275 -9.895 6.675 1.005
silk 0.15 -0.8 0.605 4.45 0.605
silk 0.15 0.95 -9.495 4.45 -9.495
# the supplier's placement stands the part with its rows across, pin 1
# bottom left: a quarter turn counterclockwise from this zero
assembly at 2.7 -4.445 rot -90
# pin 1 marked by a dot outside its corner
silk 0.5 -1.30 1.00 -1.30 1.00
