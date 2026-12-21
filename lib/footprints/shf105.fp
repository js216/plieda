# shf105 -- Samtec SHF-105-01-L-D-TH, 2 x 5 shrouded header, 1.27 mm pitch:
# odd pins in the left column, pin 1 at the top
# 0.65 mm drills in 1.05 mm lands: a 0.2 ring, the fab's recommended
# least on more than 2 layers (Samtec gives no land; KiCad's 1.27 mm
# headers use 1.0)
status untested
hole 1 -0.635 2.54 1.05 0.65 rect
hole 2 0.635 2.54 1.05 0.65
hole 3 -0.635 1.27 1.05 0.65
hole 4 0.635 1.27 1.05 0.65
hole 5 -0.635 0 1.05 0.65
hole 6 0.635 0 1.05 0.65
hole 7 -0.635 -1.27 1.05 0.65
hole 8 0.635 -1.27 1.05 0.65
hole 9 -0.635 -2.54 1.05 0.65
hole 10 0.635 -2.54 1.05 0.65
# the shroud, 12.7 long (Samtec: pins per row x 1.27 + 6.35); its
# width, 5.6, scaled from Samtec's end view, which gives no figure
silk 0.15 -2.9 6.45 -2.9 -6.45 2.9 -6.45 2.9 6.45 -2.9 6.45
# pin 1: a bar left of the shroud beside it
silk 0.15 -3.15 3 -3.15 2.1
court -3.05 -6.6 3.05 6.6
# lead: 0.4 square, the usual 1.27 mm header tail (Samtec gives none)
lead 0.4 square
# pin 1 marked by a dot outside the shroud beside it
silk 0.5 -3.75 2.54 -3.75 2.54
# the supplier's footprint of the part has the rows across, pin 1
# bottom left: a quarter turn counterclockwise from this zero, about
# the same centre
assembly at 0 0 rot -90
