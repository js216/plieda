# fhp_10 -- the Samtec FHP-10-01-T-S socket strip, 10 positions 0.156
# in apart, through hole, per Samtec's FHP drawing: each contact two
# tails, 0.097 in apart, across the row; pin 1 at the left, the body
# 0.200 in wide, the origin in its middle
status untested
hole 1 -17.8308 -1.2319 2.4 1.4 rect
hole 1 -17.8308 1.2319 2.4 1.4 rect
hole 2 -13.8684 -1.2319 2.4 1.4
hole 2 -13.8684 1.2319 2.4 1.4
hole 3 -9.906 -1.2319 2.4 1.4
hole 3 -9.906 1.2319 2.4 1.4
hole 4 -5.9436 -1.2319 2.4 1.4
hole 4 -5.9436 1.2319 2.4 1.4
hole 5 -1.9812 -1.2319 2.4 1.4
hole 5 -1.9812 1.2319 2.4 1.4
hole 6 1.9812 -1.2319 2.4 1.4
hole 6 1.9812 1.2319 2.4 1.4
hole 7 5.9436 -1.2319 2.4 1.4
hole 7 5.9436 1.2319 2.4 1.4
hole 8 9.906 -1.2319 2.4 1.4
hole 8 9.906 1.2319 2.4 1.4
hole 9 13.8684 -1.2319 2.4 1.4
hole 9 13.8684 1.2319 2.4 1.4
hole 10 17.8308 -1.2319 2.4 1.4
hole 10 17.8308 1.2319 2.4 1.4
# the two tails of a contact are one piece
joined 1 2 3 4 5 6 7 8 9 10
court -20.06 -2.79 20.06 2.79
# the body's ends
silk 0.15 -19.93 -2.2 -19.93 2.2
silk 0.15 19.93 -2.2 19.93 2.2
# lead: two tails a contact, 0.045 by 0.018 in (Samtec FHP drawing)
lead 1.14 rect 0.46
# pin 1 marked by a dot past its end of the body
silk 0.5 -20.6 0.00 -20.6 0.00
