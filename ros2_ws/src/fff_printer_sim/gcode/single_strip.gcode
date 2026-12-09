; Single strip: 60 mm straight bead, one layer
; bead 0.45 x 0.2 mm, 1.75 mm PLA, E per mm = 0.03742
; 1 layer
G21 ; mm
G90 ; absolute XYZ
M82 ; absolute E
M140 S60
M104 S210
G28
G1 Z5 F600
G92 E0
G1 X95 Y125 F6000
G1 Z0.20 F600
G1 X155 Y125 E2.24506 F1200
M107
G1 Z10.20 F600
G1 X10 Y230 F6000
M104 S0
M140 S0
