# sw_b3f -- Omron B3F-1052, a 6 by 6 mm through-hole tactile switch: the
# pins 6.5 mm apart across the body are joined inside it, the button
# closes the upper pair onto the lower
status untested
hole 1 -3.25 2.25 1.7 1.0
hole 1 3.25 2.25 1.7 1.0
hole 2 -3.25 -2.25 1.7 1.0
hole 2 3.25 -2.25 1.7 1.0
joined 1 2
court -4.1 -3.25 4.1 3.25
silk 0.15 -2.2 3.1 2.2 3.1
silk 0.15 -2.2 -3.1 2.2 -3.1
# lead: terminals 0.7 by 0.3, the Omron B3F drawing
lead 0.7 rect 0.3
# pin1 none: turned half round it is the same switch, pins 1 and 2
# trading, and no other way round fits its holes
pin1 none
