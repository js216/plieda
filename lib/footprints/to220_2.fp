# to220_2 -- a two-lead TO-220 power resistor standing on its tab
# against the heat sink, leads 0.2 in apart, pin 1 at the origin
status untested
hole 1 0 0 2.03 1.02
hole 2 5.08 0 2.03 1.02
court -2.6 -2.4 7.68 2.4
assembly at 2.54 0 rot 0
# lead: 0.72 wide, the Bourns PWR220T-35 drawing; 0.5 thick, the usual TO-220's (not given)
lead 0.72 rect 0.5
# pin1 none: a resistor, its two leads may trade
pin1 none
# silk: the body, 10.1 mm wide and 4.0 deep (its leads 2.25 from the
# tab's face), drawn the same either way round, as the part may turn
silk 0.15 -2.52 -2.3 7.6 -2.3 7.6 2.3 -2.52 2.3 -2.52 -2.3
