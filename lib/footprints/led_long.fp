# led_long -- the old board's rectangular LED: leads 0.1 in apart, the
# anode, pin 2, at the origin, the cathode, pin 1, left of it, the body
# 3.8 by 6.4 mm (pin 1 the cathode, as every LED of the library)
status untested
hole 2 0 0 1.27 0.64
hole 1 -2.54 0 1.27 0.64
court -4.44 -1.9 1.9 1.9
assembly at -1.27 0 rot 0
# the cathode, pin 1, marked by the bar past its end, as on the chip LED
silk 0.15 -3.6 1.2 -3.6 -1.2
# lead: 0.5 square, the usual rectangular LED's (no datasheet)
lead 0.5 square
