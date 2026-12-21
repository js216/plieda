# dfn6ep -- DFN-6, 2 x 2 mm, 0.65 mm pitch, exposed pad 7 (onsemi
# UDFN6 case 517AB): onsemi's land pattern, pads 0.47 by 0.40 on rows
# 2.30 across, the exposed pad 0.95 by 1.70, long along the rows.
# The exposed pad is ground: one plated via of 0.2 mm in its middle ties it
# to the ground plane, paste in two windows either side of it (42 %).
status untested
pad 1 rect -0.915 0.65 0.47 0.4
pad 2 rect -0.915 0 0.47 0.4
pad 3 rect -0.915 -0.65 0.47 0.4
pad 4 rect 0.915 -0.65 0.47 0.4
pad 5 rect 0.915 0 0.47 0.4
pad 6 rect 0.915 0.65 0.47 0.4
pad 7 rect 0 0 0.95 1.7 nopaste
pad 7 rect 0 0.525 0.75 0.45
pad 7 rect 0 -0.525 0.75 0.45
hole 7 0 0 0.5 0.2
joined 7
# pin 1: a bar outside its end of the row
silk 0.15 -1.45 0.45 -1.45 0.9
court -1.55 -1.25 1.55 1.25
hot 7
# the supplier's placement stands the part with its rows across: a
# quarter turn counterclockwise from this zero
assembly at 0 0 rot -90
