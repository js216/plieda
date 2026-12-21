# led_t34 -- A T-3/4 (2 mm) through-hole LED, leads 2.54 mm apart along
# x: pin 1, the cathode, left, a tick above it, pin 2, the anode, right;
# 0.9 mm drills in 1.8 mm lands, as KiCad's LED_D1.8mm_W3.3mm_H2.4mm
# (leads 0.45 mm square, 0.64 mm across the corners)
status untested
hole 2 1.27 0 1.8 0.9
hole 1 -1.27 0 1.8 0.9 rect
court -2.42 -1.3 2.42 1.3
silk 0.15 -1.27 1.5 -1.27 1.2
# lead: 0.45 square, LiteOn LTL-709Y
lead 0.45 square
# pin 1 marked by a dot outside the body beside it
silk 0.5 -2.85 0.00 -2.85 0.00
