# nettie2 -- a net tie: two touching pads joined by their own copper,
# the one place two nets may meet; copper under the mask, not a land
status untested
pad 1 rect -0.5 0 1.0 1.0 nopaste mask none
pad 2 rect 0.5 0 1.0 1.0 nopaste mask none
tie 1 2
court -1.25 -0.75 1.25 0.75
bom no
cpl no
