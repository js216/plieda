# son10_4x4 -- WSON-10, 4 by 4 mm, 0.8 mm pitch, exposed pad 11, 2.6 by
# 3 mm (TI DPR0010A): TI's land pattern, pads 0.6 by 0.3 on rows 3.8
# apart, pin 1 at the top of the left row; the exposed pad's paste in
# four windows of 1.15 by 1.31 (TI's stencil, 77 %); its vias are the
# board's (hot)
status untested
pad 1 rect -1.9 1.6 0.6 0.3
pad 2 rect -1.9 0.8 0.6 0.3
pad 3 rect -1.9 0 0.6 0.3
pad 4 rect -1.9 -0.8 0.6 0.3
pad 5 rect -1.9 -1.6 0.6 0.3
pad 6 rect 1.9 -1.6 0.6 0.3
pad 7 rect 1.9 -0.8 0.6 0.3
pad 8 rect 1.9 0 0.6 0.3
pad 9 rect 1.9 0.8 0.6 0.3
pad 10 rect 1.9 1.6 0.6 0.3
pad 11 rect 0 0 2.6 3 nopaste
pad 11 rect -0.68 0.76 1.15 1.31
pad 11 rect 0.68 0.76 1.15 1.31
pad 11 rect -0.68 -0.76 1.15 1.31
pad 11 rect 0.68 -0.76 1.15 1.31
court -2.45 -2.3 2.45 2.3
hot 11
# the body's top and bottom edges, and pin 1 marked by a dot above
# the left row's top end
silk 0.15 -1.2 2.15 1.2 2.15
silk 0.15 -1.2 -2.15 1.2 -2.15
silk 0.3 -1.9 2.3 -1.9 2.3
