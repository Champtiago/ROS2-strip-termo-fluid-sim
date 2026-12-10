# Strand behind the nozzle from the coupled CFD (cfd_bridge, ./run.sh coupled), one per
# preCICE time window. SI units except where noted.

std_msgs/Header header            # stamp = end of the time window (simulation time)

float64 probe_distance            # behind the nozzle axis [m]
float64 temperature               # polymer-weighted mean strand temperature there [degC]
                                  # (NaN until the strand reaches it)
float64 area                      # strand cross-section there [mm^2]

# what the CFD ran with during the window
float64 flow_rate                 # [mm^3/s]
float64 print_speed               # [m/s]
float64 melt_temperature          # [degC]
