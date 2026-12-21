# trim3314j -- Bourns 3314J SMD trimmer, top view, pin 1 at the origin,
# terminal 3 right of it, the wiper below, after the datasheet's
# recommended PCB layout for the 3314J-1: terminals 1 (CCW) and 3 (CW)
# 2.3 mm apart, 1.3 x 2.0 mm pads; the wiper, 2, a 2.0 mm square pad
# centred between them, 4.0 mm from their row. The body is 5.0 mm
# square with its leads, from 0.5 mm above the terminals' row to 0.5 mm
# below the wiper; the courtyard keeps 0.25 mm round it and the pads
status untested
pad 1 rect 0 0 1.3 2.0
pad 3 rect 2.3 0 1.3 2.0
pad 2 rect 1.15 -4.0 2.0 2.0
court -1.6 -5.25 3.9 1.25
# the supplier's placement stands the part as the datasheet's top view,
# the wiper above, pin 1 bottom right: a half turn from this zero
assembly at 1.15 -2.0 rot 180
# pin 1 marked by a dot beside its pad
silk 0.5 -1.3 0.6 -1.3 0.6
