# sot223 -- SOT-223, its three pins along the left side, pin 1 on top, and
# its tab on the right, of one pin with the middle one: pin 2
# Paste on the tab in a 2 x 2 pane of 0.85 x 1.65 mm windows, 74 % of
# it, after TI's DCY0004A stencil example (77 % at 0.125 mm).
status untested
pad 1 rrect -3.15 2.3 2 1.5
pad 2 rrect -3.15 0 2 1.5
pad 3 rrect -3.15 -2.3 2 1.5
pad 2 rrect 3.15 0 2 3.8 nopaste
pad 2 rect 2.625 0.925 0.85 1.65
pad 2 rect 3.675 0.925 0.85 1.65
pad 2 rect 2.625 -0.925 0.85 1.65
pad 2 rect 3.675 -0.925 0.85 1.65
court -4.4 -3.6 4.4 3.6
silk 0.15 -4.2 3.4 -2.1 3.4
hot 2
