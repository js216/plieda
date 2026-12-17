# shf105 -- Samtec SHF-105-01-L-D-TH, 2 x 5 shrouded header, 1.27 mm pitch
status untested
hole 1 -2.54 -0.635 1 0.65
hole 2 -2.54 0.635 1 0.65
hole 3 -1.27 -0.635 1 0.65
hole 4 -1.27 0.635 1 0.65
hole 5 0 -0.635 1 0.65
hole 6 0 0.635 1 0.65
hole 7 1.27 -0.635 1 0.65
hole 8 1.27 0.635 1 0.65
hole 9 2.54 -0.635 1 0.65
hole 10 2.54 0.635 1 0.65
# the shroud, 12.7 long (Samtec: pins per row x 1.27 + 6.35); its
# width, 5.6, scaled from Samtec's end view, which gives no figure
silk 0.15 -6.45 -2.9 6.45 -2.9 6.45 2.9 -6.45 2.9 -6.45 -2.9
# pin 1: a bar below the shroud under it
silk 0.15 -3.0 -3.15 -2.1 -3.15
court -6.6 -3.05 6.6 3.05
assembly at 0 0 rot 0
