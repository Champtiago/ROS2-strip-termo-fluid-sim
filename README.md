# ROS2-strip-termo-fluid-sim

Simulation of a single FFF/FDM filament strip (melting, nozzle flow, deposition, cooling,
Tg/crystallization, layer bonding) driven by a simulated printer in ROS 2.

This first piece is the **robot host**: a 3D printer that plays G-code in ROS 2 and publishes
where the nozzle is and how much melt is coming out of it. The offline CFD solver and the real-time
thermal model are not here yet. A placeholder cooling model colours the deposited bead so the
pipeline is visible end to end.

## Quick start

Needs Docker and an X server (XWayland on a Wayland desktop works). Everything else is in
the image.

```bash
./run.sh                 # lite: ideal axes + RViz, no physics engine (default)
./run.sh gazebo          # the same printer simulated in Gazebo Harmonic, plus RViz
./run.sh view            # URDF viewer with joint sliders
./run.sh --gcode ~/prints/part.gcode          # play your own sliced file
./run.sh --printer my_printer.cfg             # simulate your own printer (see below)
./run.sh lite time_scale:=3                   # 3x faster playback
./run.sh exec ros2 topic echo /printer/nozzle_cmd   # look inside a running sim
./run.sh --help
```

The first run builds the image: `fff-sim:lite` is about 2 GB, and `fff-sim:gazebo` is about 5 GB.
Later runs start in seconds. The ROS workspace (`ros2_ws/`) is mounted into the container
and rebuilt incrementally on every start, so editing code never needs an image rebuild.

| Mode | Printer axes come from | Cost, measured on the dev laptop |
|---|---|---|
| `lite` | the G-code player itself (ideal axes, speed-capped by the planner) | ~0.5 core for the ROS nodes, plus RViz |
| `gazebo` | gz-sim physics with joint controllers, bridged by `ros_gz` | ~1.5 cores headless at real-time factor 1.0; ~2 cores with the Gazebo and RViz windows, at real-time factor 0.94 |
| `--headless` | either, with no windows at all | for CI or remote machines; inspect with `./run.sh exec` |

Developed on a laptop with an Intel HD 620, 4 threads and Ubuntu 24.04 on Wayland. RViz renders on
the iGPU through `/dev/dri`, and with the NVIDIA container runtime `run.sh` uses `--gpus all`.

## Your own printer

The printer's build volume, axis speed caps, nozzle and filament diameters come from a
profile. The frame, joint limits and G-code playback all follow it.

- **Bambu Studio, OrcaSlicer or PrusaSlicer:** slice anything for your printer, export the plain
  G-code (in Bambu Studio: Export G-code, not the `.gcode.3mf`), and run
  `./run.sh --gcode part.gcode`. Sliced G-code carries the printer settings, so the sim reads them
  from there. It works for stock and custom printers alike.
- **Any other printer:** copy
  [`config/printer_example.cfg`](ros2_ws/src/fff_printer_sim/config/printer_example.cfg),
  change the numbers, then run `./run.sh --printer my_printer.cfg --gcode part.gcode`.
- `--printer` also takes a G-code sliced for another printer, a slicer preset `.json`, or
  `project_settings.config` from inside a `.3mf` project. A preset that inherits from another
  only holds its overrides, so missing values keep the defaults.

The launch log prints what was loaded, for example
`printer: bed 180 x 180 x 180 mm, max speed xy 500 z 12 e 30 mm/s, ...`. With no profile, the sim
uses a generic 250 mm printer. Every printer is drawn as the same fixed-bed gantry, scaled to its
bed. CoreXY and bed-slinger motion are not modelled, which doesn't change the nozzle path relative
to the bed.

## What is simulated

```
G-code ──> gcode_player ──/printer/joint_cmd/{x,y,z,e}──> Gazebo joint controllers ──┐
              │     └──── /joint_states (lite: the player publishes the axes itself) ─┤
              │                                                                      v
              │                                     /joint_states (x, y, z, e from one sim step)
              │                                         │                     │
              │                              robot_state_publisher      strip_tracker ──> /strip/markers
              │                                    (TF, RViz)                 ^
              └──── /printer/nozzle_cmd (fff_msgs/NozzleState) ───────────────┘
                    (layer height, temperatures, fan)
```

- **Printer** (`fff_printer_description`): a generic fixed-bed Cartesian gantry with a 250 mm cube
  build volume and a Bowden extruder, made of primitives only. The bed never moves, so a deposited
  strip stays put in the world frame. Joint values are G-code coordinates in metres: with all joints
  at 0 the nozzle tip touches the bed at frame `print_origin`. `e_joint` is the filament feed, an
  axis like X, Y and Z, so motion and extrusion come out of the same simulation step.
- **gcode_player**: parses G0/G1/G2/G3/G4/G28/G90/G91/G92/M82/M83 plus temperature and fan
  M-codes, and plays the moves at constant feed with per-axis speed caps. There is no acceleration
  planning. It never lets one setpoint straddle an extrusion on/off edge, and lands a sample exactly
  on each edge, so bead ends are exact. It runs on the node clock, so in Gazebo mode playback follows
  sim time: a slow machine slows the print instead of breaking it.
- **strip_tracker**: builds the bead from `/joint_states`. Only filament past the high-water mark
  counts as deposited (an unretract refills the nozzle), and bead width is mass-conserving:
  `w = volume / (segment length * layer height)`. The colour comes from a **placeholder** lumped
  cooling model, `dT/dt = -h P / (rho c A) (T - T_amb)`, with fan-dependent `h`. Red to yellow means
  above Tg, blue means glassy. The model has no conduction to the bed or the previous layer, no
  reheating and no latent heat. It holds the slot where the real-time reduced-order model will go.
  Material parameters are ROS parameters, with PLA defaults.

Checked in both modes: the sample tower deposits 108.0 mm³ against the 108.0 mm³ the G-code
feeds, on exactly 15 layer heights. This holds for the default printer, a 180 mm printer read from
a Bambu-style G-code header, and a 300 × 200 × 400 mm custom profile.

## Interface for the thermo-fluid layers

| Topic / frame | Type | Content |
|---|---|---|
| `/printer/nozzle_cmd` | `fff_msgs/NozzleState` | commanded tip position and velocity, `extruding`, filament feed [mm/s], volumetric flow [mm³/s], layer height and index, nozzle and bed temperature targets, fan duty, source G-code line |
| `/joint_states` | `sensor_msgs/JointState` | simulated axes: `x_joint`, `y_joint`, `z_joint` (= tip position in `print_origin`) and `e_joint` (cumulative filament) [m] |
| TF `print_origin` → `nozzle_tip` | tf2 | simulated tip pose |
| `/printer/joint_cmd/{x,y,z,e}` | `std_msgs/Float64` | axis setpoints [m] (Gazebo mode); anything can drive the printer through these |
| `/strip/markers` | `visualization_msgs/MarkerArray` | deposited bead, coloured by temperature, plus a stats label |
| `/clock` | `rosgraph_msgs/Clock` | sim time at 100 Hz (Gazebo mode only) |

## Layout

```
run.sh                          entry point (builds the images, handles X11/GPU, mounts the workspace)
docker/Dockerfile               BASE=lite-base | gazebo-base (ROS 2 Jazzy, Gazebo Harmonic)
docker/entrypoint.sh            colcon build + source, then run the command
ros2_ws/src/fff_msgs            NozzleState.msg
ros2_ws/src/fff_printer_description   URDF/xacro, RViz config, view launch
ros2_ws/src/fff_printer_sim     nodes, launch files, Gazebo world, bridge config, sample G-code,
                                printer profiles (printer.py, config/printer_example.cfg)
```

Sample G-code: `square_tower.gcode` (20 mm single-wall square, 15 layers, about 40 s) and
`single_strip.gcode` (one 60 mm straight bead at 20 mm/s, the reference case for strip studies).
RViz has saved views (Views panel) for the whole printer and a close-up of the bed centre.

## Tips for slow machines and troubleshooting

- Use `lite` for day-to-day work. Gazebo adds the physics host and the `/clock` that later layers
  will use.
- Gazebo too slow: try `render_engine:=ogre` (Ogre 1), `gui:=false` (keep RViz), or both.
- `rate:=25` halves the setpoint rate (default 50 Hz) if the ROS nodes are the bottleneck.
- Black or crashing windows: `--software-gl` forces Mesa's software renderer.
- `cannot open display`: run `xhost +SI:localuser:$USER` once in your desktop session. `run.sh`
  tries this itself.
- Unit tests: `./run.sh test`.

## Gazebo notes and known limitations

These Gazebo Harmonic behaviours are handled in the code:
- **gz-transport discovery** is pinned to loopback (`GZ_IP=127.0.0.1` in the image). Otherwise, with
  `--net host`, the spawner never finds the world.
- **Gravity is off on the moving gantry links.** With gravity on, DART never applied the velocity
  command to the vertical axis. Lead-screw Z and belt X/Y axes hold position anyway.
- **Joint velocity limits in the URDF are 10× the profile's speed caps.** The planner enforces the
  real caps. With tight limits, one axis trailed the others within a setpoint period.
- **Gazebo's 500 Hz `/clock` is republished at 100 Hz** (`topic_tools throttle`) to keep the Python
  nodes light.

Known limitation: in Gazebo mode the four axis setpoints travel as separate bridged topics.
Occasionally X/Y/Z reach the physics one step before E, so a bead can start or end one setpoint
(about 0.4 mm at 20 mm/s) late. Volume is still conserved. Lite mode is exact.

## Next steps

Planned from the research outline:
1. Offline truth solver (OpenFOAM, with rheoTool for die swell, or Kratos PFEM) set up for the
   `single_strip.gcode` case, validated against published strip studies and NIST IR data.
2. A real-time reduced-order thermal model in place of the placeholder in `strip_tracker`.
3. Coupling through preCICE or `fmi_adapter`, with `/printer/nozzle_cmd`, `/joint_states` and
   `/clock` as the inputs.
