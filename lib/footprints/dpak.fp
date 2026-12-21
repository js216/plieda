# dpak -- TO-252 (DPAK), as the 78M05: the input lead, pin 1, at the
# origin, the output lead, pin 3, 4.57 mm below; the tab, pin 2, right
# of them. Pads after onsemi's recommended mounting footprint for case
# 369C (98AON10527D): 1.6 x 3.0 mm lead pads, 6.17 mm over both; the
# tab pad 6.2 mm along the leads by 5.8 mm across, 2.58 mm beyond the
# lead pads, centred on them. The body is 6.54 mm across; the courtyard
# keeps 0.25 mm round it and the pads.
# Paste on the tab in a 3 x 3 pane of 1.6 x 1.5 mm windows, 60 % of it.
status untested
pad 1 rect 0 0 3.0 1.6
pad 3 rect 0 -4.57 3.0 1.6
pad 2 rect 7.18 -2.285 6.2 5.8 nopaste
pad 2 rect 5.11 -4.22 1.6 1.5
pad 2 rect 7.18 -4.22 1.6 1.5
pad 2 rect 9.25 -4.22 1.6 1.5
pad 2 rect 5.11 -2.285 1.6 1.5
pad 2 rect 7.18 -2.285 1.6 1.5
pad 2 rect 9.25 -2.285 1.6 1.5
pad 2 rect 5.11 -0.35 1.6 1.5
pad 2 rect 7.18 -0.35 1.6 1.5
pad 2 rect 9.25 -0.35 1.6 1.5
court -1.75 -5.805 10.53 1.235
# the supplier's placement stands the part with its leads right, pin 1
# bottom right: a half turn from this zero
assembly at 4.39 -2.285 rot 180
# pin 1, the input, marked by a dot outside its lead end
silk 0.5 -1.2 1.4 -1.2 1.4
hot 2
