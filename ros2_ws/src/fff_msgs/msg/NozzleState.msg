# Commanded extrusion state at the nozzle tip, published by the G-code player.
# This is the robot-host -> thermo-fluid interface: everything a strip/bead model
# needs about the moving source, time-aligned in one message.
# Units are SI except where noted, because slicer and rheology data use mm.

std_msgs/Header header             # frame_id = print_origin (bed corner, bed surface)

geometry_msgs/Point position       # nozzle tip [m] (commanded; simulated axes: /joint_states)
geometry_msgs/Vector3 velocity     # nozzle tip velocity [m/s]

bool extruding                     # true while the extruder feeds filament (flow > 0)
float64 filament_feed_rate         # filament speed into the hot end [mm/s] (negative = retract)
float64 volumetric_flow_rate       # feed x filament area [mm^3/s]: melt flow out of the nozzle,
                                   # except during an unretract, which only refills the nozzle
float64 filament_diameter          # [mm]
float64 nozzle_diameter            # [mm]
float64 layer_height               # current layer height [mm] (0 if unknown)

float64 nozzle_temperature_target  # [degC] from M104/M109
float64 bed_temperature_target     # [degC] from M140/M190
float64 fan_speed                  # part-cooling fan duty 0..1 from M106/M107

int32 layer                        # 0-based layer index (-1 before the first layer)
int32 gcode_line                   # source line of the move being executed (1-based)
