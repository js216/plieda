# nano -- An Arduino Nano, or a module of its outline, on two rows of
# 15 socket pins, 2.54 mm apart, the rows 15.24 mm apart, through hole.
# Pin 1 (D1/TX) at the origin, pins 1 to 15 going down; pin 16 (D13)
# opposite pin 15, pins 16 to 30 going back up, so pin 30 (VIN) is
# opposite pin 1.  The module is 17.78 by 43.18 mm; its USB connector
# is at the end of pins 15 and 16 and overhangs that end by about
# 1.5 mm, marked on the silkscreen.  Not yet proven on a built board.
status untested
hole 1 0 0 1.7 1
hole 2 0 -2.54 1.7 1
hole 3 0 -5.08 1.7 1
hole 4 0 -7.62 1.7 1
hole 5 0 -10.16 1.7 1
hole 6 0 -12.7 1.7 1
hole 7 0 -15.24 1.7 1
hole 8 0 -17.78 1.7 1
hole 9 0 -20.32 1.7 1
hole 10 0 -22.86 1.7 1
hole 11 0 -25.4 1.7 1
hole 12 0 -27.94 1.7 1
hole 13 0 -30.48 1.7 1
hole 14 0 -33.02 1.7 1
hole 15 0 -35.56 1.7 1
hole 16 15.24 -35.56 1.7 1
hole 17 15.24 -33.02 1.7 1
hole 18 15.24 -30.48 1.7 1
hole 19 15.24 -27.94 1.7 1
hole 20 15.24 -25.4 1.7 1
hole 21 15.24 -22.86 1.7 1
hole 22 15.24 -20.32 1.7 1
hole 23 15.24 -17.78 1.7 1
hole 24 15.24 -15.24 1.7 1
hole 25 15.24 -12.7 1.7 1
hole 26 15.24 -10.16 1.7 1
hole 27 15.24 -7.62 1.7 1
hole 28 15.24 -5.08 1.7 1
hole 29 15.24 -2.54 1.7 1
hole 30 15.24 0 1.7 1
court -1.52 -41.12 16.76 4.06
assembly at 7.62 -17.78 rot 0
silk 0.15 -1.27 3.81 16.51 3.81 16.51 -39.37 -1.27 -39.37 -1.27 3.81
silk 0.15 3.81 -39.37 3.81 -33.6 11.43 -33.6 11.43 -39.37
silk 0.15 -1.6 1.27 -1.6 -1.27
# lead: 0.64 square, the Nano's header pins (no datasheet)
lead 0.64 square
