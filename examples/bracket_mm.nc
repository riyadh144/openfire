(Typical plasma CAM output, metric: outline with rounded corners, then a hole, then lead-out)
%
G21 G90 G17 G40 G49 G80 G94
G0 X5 Y-3
M3
G4 P0.4
G1 X5 Y0 F1500
G1 X40 Y0
G3 X45 Y5 R5
G1 X45 Y20
G3 X40 Y25 I-5 J0
G1 X5 Y25
G3 X0 Y20 R5
G1 X0 Y5
G3 X5 Y0 I5 J0
G1 X8 Y-2
M5
G0 X25 Y12.5
M3
G4 P0.4
G2 X25 Y12.5 I-4 J0 F800
M5
G0 X0 Y0
M30
%
