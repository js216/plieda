# tc4_1t -- Mini-Circuits TC4-1T RF transformer
# Case AT224-1A, top view: pins 1, 2, 3 along the top, left to right;
# under them the primary, its dot (the datasheet's pin 6) as pad 4 on
# the left, pad 5 (the datasheet's 4) on the right.
status untested
pad 1 rect -1.27 1.59 0.76 1.65
pad 2 rect 0 1.59 0.76 1.65
pad 3 rect 1.27 1.59 0.76 1.65
pad 4 rect -1.27 -1.59 0.76 1.65
pad 5 rect 1.27 -1.59 0.76 1.65
# pin 1: a bar outside its end of the row
silk 0.15 -1.95 1.0 -1.95 2.2
court -2.16 -2.67 2.16 2.67
