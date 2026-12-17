# fid1mm -- a global fiducial: a round copper dot of 1.0 mm, no paste,
# its mask open 2.0 mm across (0.5 mm past the dot all round),
# in a clear circle of 3.0 mm that no track, via or pour of its side
# enters; not assembled, not on the bill of materials nor placement list
status untested
pad 1 circle 0 0 1 1 nopaste mask 0.5
court circle 0 0 1.5
keepout tracks vias pours top poly 1.5 0 1.06 1.06 0 1.5 -1.06 1.06 -1.5 0 -1.06 -1.06 0 -1.5 1.06 -1.06
bom no
cpl no
