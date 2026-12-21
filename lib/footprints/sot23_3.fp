# sot23_3 -- SOT-23, 3 leads: pin 1 at the origin, pin 2 below it,
# pin 3 across (IPC-7351 nominal, as KiCad's SOT-23)
status untested
pad 1 rrect 0 0 1.325 0.6
pad 2 rrect 0 -1.9 1.325 0.6
pad 3 rrect 2.275 -0.95 1.325 0.6
# courtyards 0.5 mm round the pads (IPC-7351 level A), room for the fill
court -1.16 -2.7 3.44 0.8
# the supplier's placement stands the part with pins 1 and 2 right,
# pin 1 bottom right: a half turn from this zero
assembly at 1.1375 -0.95 rot 180
# pin 1 marked by a dot outside its corner
silk 0.5 -0.90 0.95 -0.90 0.95
