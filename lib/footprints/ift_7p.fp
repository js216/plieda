# ift_7p -- the 7 mm IF transformer, Toko's type 7P and its like: five
# pins and its can's two shield lugs, S.  From a KiCad footprint of a
# board, its slots for the lugs made round; agrees with the drawing of
# Toko's catalog (p. 113): pins on a 4.5 mm square, the can 7.5 at most,
# the lugs in the middle of the two sides with no pins.  Their distance
# is not given there: the 2.2 holes leave them slack
status untested
hole 1 0 0 1.2 0.75 rect 1.2
hole 2 2.25 0 1.2 0.75
hole 3 4.5 0 1.2 0.75
hole 4 4.5 -4.5 1.2 0.75
hole 6 0 -4.5 1.2 0.75
hole S 5.65 -2.25 2.8 2.2
hole S -1.15 -2.25 2.8 2.2
court -2.8 -6.5 7.3 2
assembly at 2.25 -2.25 rot 0
silk 0.15 6.11 1.61 6.11 -0.55
silk 0.15 5.25 1.61 6.11 0.75
silk 0.15 -1.61 1.61 6.11 1.61
silk 0.15 -1.61 -0.55 -1.61 1.61
silk 0.15 6.11 -3.95 6.11 -6.11
silk 0.15 6.11 -6.11 -1.61 -6.11
silk 0.15 -1.61 -6.11 -1.61 -3.95
# lead: pins 0.5 round and the lugs 1 wide, of that drawing; the lugs'
# thickness, 0.3, is a usual can's (not given)
lead 0.5
lead 1 rect 0.3 S
# pin 1 marked by a dot outside the can beside it
silk 0.5 0.00 2.25 0.00 2.25
