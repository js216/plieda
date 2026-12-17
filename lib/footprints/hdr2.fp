# hdr2 -- TE MTA-100 640456-2 two-pin header for the fan, pin 1 at the
# origin, from TE's drawing: holes 1.10 mm on 2.54 mm, so the finished
# hole stays in TE's 1.02 to 1.27 mm after the fab's +0.13/-0.08
# tolerance (the .025 in square post is 0.94 mm across its corners),
# in 1.65 mm lands (a 0.275 ring); the housing
# 5.08 mm along the row and 5.72 mm across, the row 2.54 mm from its
# front and 3.18 mm from its back, the latch and polarizing wall side
# (+y); the courtyard 0.25 mm round the housing
status untested
hole 1 0 0 1.65 1.10
hole 2 2.54 0 1.65 1.10
court -1.52 -2.79 4.06 3.43
silk 0.15 -1.27 -2.54 3.81 -2.54 3.81 3.18 -1.27 3.18 -1.27 -2.54
silk 0.15 -1.27 2.5 3.81 2.5
assembly at 1.27 0.32 rot 0
# pin 1 marked by a dot outside the housing beside it
silk 0.5 -1.90 0.00 -1.90 0.00
# lead: .025 in (0.635) square post, TE's 640456 drawing
lead 0.635 square
