# to220 -- TO-220 of three leads 2.54 mm apart, standing: pin 1 at the
# origin, the body 10.16 wide and 4.57 thick, the back of its tab 2.67
# from the leads toward +y, its front 1.27 in from there (TI NDE0003B,
# ST L79's TO-220: the most of each maker's tolerances in the
# courtyard)
status untested
hole 1 0 0 1.905 1.3 rect 2
hole 2 2.54 0 1.905 1.3
hole 3 5.08 0 1.905 1.3
court -2.98 -2.66 8.06 3.17
assembly at 2.54 0.38 rot 0
# the body's outline, and the front of the tab
silk 0.15 -2.66 -2.02 7.74 -2.02 7.74 2.79 -2.66 2.79 -2.66 -2.02
silk 0.15 -2.66 1.4 7.74 1.4
# lead: at most 0.94 by 0.70 (TI NDE0003B 0.94 wide, ST L79 0.70 thick)
lead 0.94 rect 0.7
# pin 1 marked by a dot inside the body beside it
silk 0.5 -1.85 0.00 -1.85 0.00
