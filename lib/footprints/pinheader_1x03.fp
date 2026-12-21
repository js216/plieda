# pinheader_1x03 -- A header of 3 pins in a row, 2.54 mm apart, through
# hole: pin 1 at the origin, the row going down
status untested
hole 1 0 0 1.7 1 rect
hole 2 0 -2.54 1.7 1
hole 3 0 -5.08 1.7 1
court -1.8 -6.85 1.8 1.8
assembly at 0 -2.54 rot 0
silk 0.15 -1.33 -1.27 -1.33 -6.41 1.33 -6.41 1.33 -1.27 -1.33 -1.27
silk 0.15 0 1.33 -1.33 1.33 -1.33 0
# lead: 0.64 square, the BOOMELE 2.54-1xNA drawing
lead 0.64 square
# pin 1 marked by a dot outside the body beside it
silk 0.5 -1.95 0.00 -1.95 0.00
