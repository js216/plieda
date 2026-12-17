# trim3314j -- Bourns 3314J SMD trimmer, top view, pin 1 at the origin,
# terminal 3 right of it, the wiper below, after the datasheet's
# recommended PCB layout: terminals 1 (CCW) and 3 (CW) 2.54 mm apart,
# 1.3 x 2.01 mm pads; the wiper, 2, a 2.01 mm square pad centred
# between them, 3.48 mm from their row. The body is 4.5 mm square,
# 5.76 mm deep with its leads; the courtyard covers that with 0.25 mm
# to spare
status untested
pad 1 rect 0 0 1.3 2.01
pad 3 rect 2.54 0 1.3 2.01
pad 2 rect 1.27 -3.48 2.01 2.01
court -1.23 -4.87 3.77 1.39
assembly at 1.27 -1.74 rot 0
# pin 1 marked by a dot beside its pad
silk 0.5 -1.3 0.6 -1.3 0.6
