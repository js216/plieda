# hdr2 -- TE MTA-100 640456-2 two-pin header for the fan, pin 1 at the
# origin, the row going right, from TE's drawing: holes 1.10 mm on
# 2.54 mm, so the finished hole stays in TE's 1.02 to 1.27 mm after
# the fab's +0.13/-0.08 tolerance (the .025 in square post is 0.94 mm
# across its corners), in 1.65 mm lands (a 0.275 ring); the housing
# 5.08 mm along the row and 5.72 mm across, the row 2.54 mm from its
# front and 3.18 mm from its back (.125 REF in the top view). The
# drawing (third angle) marks POST NO 1 at the right end of its front
# view, and its top view and side view put the polarizing wall and
# latch at the back: seen from the top with pin 1 left of pin 2, the
# wall is at the front (-y); the courtyard 0.25 mm round the housing
status untested
hole 1 0 0 1.65 1.10 rect
hole 2 2.54 0 1.65 1.10
court -1.52 -3.43 4.06 2.79
silk 0.15 -1.27 -3.18 3.81 -3.18 3.81 2.54 -1.27 2.54 -1.27 -3.18
silk 0.15 -1.27 -2.5 3.81 -2.5
# placed by the middle of the pin row, where the supplier's footprint
# of the part has its origin; its housing outline matches ours at
# zero (the 3.18 mm side at -y), so no turn
assembly at 1.27 0 rot 0
# pin 1 marked by a dot outside the housing beside it
silk 0.5 -1.90 0.00 -1.90 0.00
# lead: .025 in (0.635) square post, TE's 640456 drawing
lead 0.635 square
