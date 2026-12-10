# ROS2-strip-termo-fluid-sim

Simulation of a single FFF/FDM filament strip (melting, nozzle flow, deposition, cooling,
Tg/crystallization, layer bonding) driven by a simulated printer in ROS 2.

![The lite printer laying the sample tower in RViz, with the live physics readout beside the print](docs/images/printer_tower.png)

The four layers:
1. **Robot host:** a 3D printer that plays G-code in ROS 2 (lite or Gazebo) and publishes where the
   nozzle is and how much melt comes out of it.
2. **Offline truth solver:** an OpenFOAM CFD of one deposited strand, with Cross-WLF viscosity, heat
   transfer and a moving bed under the nozzle (`./run.sh foam`).
3. **Real-time layer in ROS:** reduced-order models for melting in the hot end, nozzle pressure,
   strip cooling with reheating by the next layer, glass transition, crystallization and weld
   healing, run on every deposited segment.
4. **Coupling:** the printer and the CFD run together through preCICE (`./run.sh coupled`). The
   printer waits for the CFD every time window and gets the strand temperature back.

## What has been built

All four layers run, on a laptop with integrated graphics, in Docker.

**A printer that plays G-code.** A generic 250 mm gantry printer plays sliced G-code in ROS 2.
Your own printer works too, read from a slicer profile. Lite mode moves ideal axes and is light
enough for a laptop; Gazebo mode simulates the same printer with physics joints. Moves follow
trapezoidal speed profiles with lookahead, as Klipper plans them, and the extruder feeds in step
with the nozzle.

<img src="docs/images/gazebo.png" alt="The same printer simulated in Gazebo Harmonic" width="60%">

**Physics on every deposited segment.** The strip tracker turns the nozzle path and the filament
feed into a bead, one segment at a time, with a width that conserves the extruded volume.
- **Cooling:** each segment cools by air, radiation and contact with the bed, the layer below and
  the line beside it.
- **Reheating:** it heats up again when a new strand lands on it or is laid next to it.
- **Material state:** it crosses the glass transition, crystallizes slowly and heals its welds.

RViz colours the bead by temperature, weld or crystallinity while the print runs.

<img src="docs/images/tower_closeup.png" alt="The tower mid-print: the newest layers are yellow to red, the older ones blue" width="56%"> <img src="docs/images/raster_patch.png" alt="The raster patch while its second layer goes down across the first" width="42%">

*Left: the sample tower mid-print. The newest layers are still above the glass transition (yellow
to red); the older ones have set (blue). Right: `raster_patch.gcode` while its second layer goes
down across the first. Lines laid side by side share heat and weld to each other.*

**An offline CFD of one strand.** OpenFOAM simulates the melt leaving the nozzle onto a moving bed,
with a free surface, a shear-thinning Cross-WLF melt and heat transfer. It gives the strand's
shape and its cooling over the first 0.3 s.

![The CFD strand: temperature inside the polymer as it leaves the nozzle and cools on the moving bed](docs/images/cfd_strand.png)

**Printer and CFD coupled.** With `./run.sh coupled` the two run together through preCICE. Every
20 ms window, the printer's clock waits for the CFD. The printer sends the flow, the speed and the
melt temperature, and gets the strand temperature back.

**Checked against a real strand.** A thermocouple measurement of one PLA filament (Vanaei et al.
2021) ships with the repository. Fitted to it, the real-time model follows the measured cooling
within 4.8 K over the first 10 s. The CFD assumes perfect contact with the bed and cools about
ten times too fast; that gap is the main open problem.

![One PLA strand cooling on a 60 °C bed: measured points, the fitted real-time model, the ideal-contact model and the CFD](docs/images/calibration.png)

How far to trust it:
- **Single strand on the bed:** fitted to one measurement, the real-time cooling stays within about
  5 K of it. Other materials, beds and nozzles need their own fit (`./run.sh calibrate`).
- **Whole prints:** temperatures, reheating and weld trends are qualitative. Contact between
  strands, side contact and weld healing use ideal-contact values that no measurement has checked
  yet.
- **CFD:** it gives the strand's shape and the ideal-contact limit of its cooling.

**A strand lab** (`./run.sh lab`) isolates one vertical strand. You drag a heat source and a
cooling jet along it in RViz and watch its material state respond.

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
./run.sh exec ros2 param set /strip_tracker color_by weld   # colour by weld (or crystallinity)
./run.sh foam                                 # offline CFD of the single-strip reference case
./run.sh lab                                  # one vertical PLA strand, drag a heater and a cooler
./run.sh coupled end_s:=0.5                   # printer + CFD coupled through preCICE
./run.sh calibrate                            # fit the strip model to a measured cooling curve
./run.sh --help
```

The first run builds the image: `fff-sim:lite` is about 2 GB, `fff-sim:gazebo` about 5 GB and
`fff-sim:foam` (ROS + OpenFOAM 12 + preCICE 3) about 4.6 GB.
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

The printer's build volume, axis speed caps, acceleration, nozzle and filament diameters come
from a profile. The frame, joint limits and G-code playback all follow it.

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
- **gcode_player**: parses G0/G1/G2/G3/G4/G28/G90/G91/G92/M82/M83/M204 plus temperature and fan
  M-codes. It plays the moves with per-axis speed caps and trapezoidal speed profiles planned with
  lookahead, as [Klipper](https://www.klipper3d.org/Kinematics.html) does:
  - The acceleration is the profile's `acceleration` until the G-code's M204 changes it (sliced
    G-code does this per feature), capped by `max_accel_z` along Z.
  - Corners slow to the junction speed of Klipper's `square_corner_velocity` model.
  - Extrusion follows the nozzle speed, so the flow drops in corners.
  - `acceleration = 0` plays the moves at constant feed.

  On the sample tower, acceleration stretches the print from 38.6 s to 42.0 s. The player never
  lets one setpoint straddle an extrusion on/off edge, and lands a sample exactly on each edge, so
  bead ends are exact. It runs on the node clock, so in Gazebo mode playback follows sim time: a
  slow machine slows the print instead of breaking it.

  ![Nozzle speed through one tower layer: constant feed against acceleration planning, which slows each corner to 5 mm/s](docs/images/acceleration.png)
- **strip_tracker**: builds the bead from `/joint_states`. Only filament past the high-water mark
  counts as deposited (an unretract refills the nozzle), and bead width is mass-conserving:
  `w = volume / (segment length * layer height)`. Each segment then runs through the real-time
  models below.

## Real-time layer (`fff_printer_sim/physics.py`)

Plain numpy, no ROS, unit-tested; the tracker calls it at 4 Hz.

| Model | What it computes |
|---|---|
| Cross-WLF melt | `eta0 = D1 exp(-A1 (T - D2) / (A2 + T - D2))`, `eta = eta0 / (1 + (eta0 rate / tau*)^(1-n))` |
| Hot-end melting | exit melt temperature of plug flow through the heated zone (wall at the set point, Nu 5.78), fed with the flow averaged over 2 s. It shows the volumetric flow limit: about 210 °C at 2 mm³/s, but 167 °C at 10 and 140 °C at 15 mm³/s |
| Nozzle flow | pressure drop through the bore, 118° cone and capillary: 0.7 MPa at 2 mm³/s, 3.2 MPa at 10 |
| Strip cooling | one node per segment: air convection (fan), radiation, conduction to the bed or the strand below and to the parallel line beside it in the same layer. A new strand reheats the ones it touches, and touching lines shield each other's sides from the air. Exponential-Euler sub-steps, exact for a single segment |
| Glass transition | segments above Tg count as soft (red to yellow), below as glassy (blue) |
| Crystallization | Nakamura with a Gaussian (Ziabicki) rate. Slow for PLA, as in practice |
| Weld healing | reptation healing `D = (int dt / t_rep(T_interface))^(1/4)` above Tg, with t_rep shifted by WLF, for each bond to the strand below and to the line beside. It measures healing across the contact, not the contact's width (neck growth) |

The label in RViz sits beside the print. It shows melt temperature, nozzle pressure, segments above
Tg, the weakest and mean weld once set (to the layer below and to the line beside), and peak
crystallinity. It is the marker namespace `label`, which the display's Namespaces list in RViz can
hide. `color_by`
switches the bead colours between `temperature`, `weld` (to the layer below) and `crystallinity`
while the sim runs.
- **Sample tower:** the welds come out at 0.6–0.7, weakest at each layer's start corner, where the
  layer below is oldest.
- **`raster_patch.gcode`:** 264 of the 298 segments in each layer lie beside an older line. Those
  side welds heal fully, since the next line arrives within a second.
- **Cost:** a 20,000-segment print with a line beside almost every segment takes 16 ms per update.

The material and hot-end numbers (`physics.PLA`, `physics.HOTEND`) are **illustrative PLA-like and
E3D-V6-like values, not a fitted grade**. Every one is a `strip_tracker` ROS parameter: replace
them with your grade's Cross-WLF (Moldflow) and DSC data. The exception is `bed_contact`, fitted
to a measured strand (below). `strand_contact` and `side_contact` stay at 1, ideal contact, until
multi-layer data calibrates them.

### Calibration against a measured strand

[`data/vanaei2021_single_filament.csv`](ros2_ws/src/fff_printer_sim/data/vanaei2021_single_filament.csv)
is the cooling curve of one PLA filament on a 60 °C platform, from Vanaei et al., J. Appl. Polym.
Sci. 2021, [doi:10.1002/app.49747](https://doi.org/10.1002/app.49747), Fig. 5:
- **Measurement:** an 80 µm thermocouple, 5 mm from the start of the line.
- **Conditions:** those of `single_strip.gcode`: 210 °C nozzle, 0.2 mm layer, 20 mm/s.
- **Digitising:** about ±0.05 s and ±0.5 °C.

`./run.sh calibrate` fits `bed_contact` to its first 10 s:

| `bed_contact` | RMSE over the first 10 s |
|---|---|
| 1, ideal contact (the old default) | 53 K |
| 1.8, fitted to the CFD | 60 K |
| 0.11, fitted to the measurement (the default now) | 4.8 K |

The fitted model misses the measured drop in the first 0.3 s, and runs 3–5 K cold from 5 to 10 s.
The paper attributes the slower tail to the heat of crystallization, which the model lacks. Air
cooling isn't fitted, as the test's chamber temperature isn't reported.

To fit your own curve, put a CSV with columns `age_s,T_C` under `ros2_ws/` and run
`./run.sh calibrate measured:=/ws/my_curve.csv`. Options such as `bed_temperature:=` and
`width_mm:=` describe your test (see `calibrate.py`).

Not modelled yet:
- neck growth: the contact width between touching beads is fixed;
- latent heat of crystallization;
- the pressure-advance lag between filament feed and melt outflow;
- flow-induced disentanglement.

## Strand lab (`./run.sh lab`)

<img src="docs/images/strand_lab.png" alt="The strand lab: a vertical strand coloured by state, with the heat source and cooling jet handles" width="60%">

One vertical PLA strand (30 mm long, 0.4 mm across, 60 segments) with a heat source and a cooling
jet. Drag any of three handles in RViz with the Interact tool:
- **red ball:** the heat source, hot gas at 250 °C;
- **blue ball:** the cooling jet, 20 °C;
- **grey block:** the strand's base.

All three move independently: move the points along the strand, or the strand past the points.
The translucent halos show each point's reach. Every segment heats, softens, melts, cools,
crystallizes and hardens from where the points are:

| Colour (`color_by state`, default) | Meaning |
|---|---|
| red | liquid, above the melting point (155 °C) |
| orange | rubbery, between Tg (60 °C) and the melting point |
| blue | glassy, hardened below Tg |

`color_by` can also be `temperature` or `crystallinity`. The label shows the temperature range,
where the hottest point is, the segment counts per state, and peak crystallinity.

```bash
./run.sh exec ros2 param set /strand_lab heater_z 0.01        # heat source 10 mm up the strand
./run.sh exec ros2 param set /strand_lab heater_temperature 300.0
./run.sh exec ros2 param set /strand_lab cooler_h 0.0         # cooling jet off
./run.sh exec ros2 param set /strand_lab strand_x 0.005       # move the strand instead
./run.sh exec ros2 param set /strand_lab reset 210.0          # re-melt the whole strand
./run.sh exec ros2 param set /strand_lab time_scale 5.0       # run 5x faster
```

The model is `physics.Rod`, one lumped node per segment:
- conduction along the strand, with insulated ends;
- radiation, and still air (`h_free`);
- for each point: gas at `<point>_temperature` blowing with coefficient `<point>_h`, falling off with
  distance as a Gaussian of `<point>_radius`;
- the same Nakamura crystallization as the strip, with crystals melting again above the melting
  point.

Every PLA value is a parameter, as in `strip_tracker`. The size and number of segments are read at
start.

Limits:
- **No mechanics.** A liquid stretch doesn't sag, drip or neck; that needs the CFD layer.
- **One temperature per segment.** At 0.4 mm the core and the surface are within a few kelvin, but
  thicker strands would need a radial model.

## Offline truth solver (`./run.sh foam`)

`ros2_ws/src/fff_printer_sim/foam/strip.py` builds and runs an OpenFOAM 12 case for one strand
and post-processes it:

- **Case.** The process comes from the longest extrusion move of a G-code: speed, flow, layer
  height, nozzle and bed temperatures. The default is `single_strip.gcode`; pass yours with `--gcode`.
  The melt enters at the hot-end exit temperature from the real-time model.
- **Frame and mesh.** The case runs in the nozzle frame, where the strand flow is steady: the bed
  slides under a fixed nozzle at the print speed, so no moving mesh is needed. The domain is half of
  it, by symmetry, with the nozzle tip carved out of a block mesh.
- **Physics.**
  - two-phase VoF (`compressibleVoF`, polymer and air) with the energy equation;
  - Cross-WLF viscosity: a WLF zero-shear table times OpenFOAM's Cross model;
  - a heated bed, a hot nozzle and still air. By default the air is 100× heavier than real, with
    real heat capacity per volume and conductivity: it cools the strand like air, and only its
    inertia is fake (`air_mass:=1` for real air);
  - no gravity, and surface tension at 1% of PLA's (`sigma:=3.5e-4`). For a 0.2 mm strand both are
    hundreds to thousands of times weaker than the viscous stresses. Turning gravity off removed
    fake air jets (up to 1.5 m/s) driven by its unbalanced pressure step at the PLA/air interface.
    To restore them, pass `sigma:=0.035` and set `g` in `foam/template/constant/g`.
- **Output.** `ros2_ws/foam_runs/strip/strand.csv` gives width, height, area, mean and surface
  temperature against distance and age behind the nozzle. The script prints the mass-conservation
  ratio (strand area × speed / flow).
- **Comparison.** It compares the mean strand temperature with the real-time model and fits
  `bed_contact`. To use the fit, pass it to `strip_tracker`.

```bash
./run.sh foam                                  # light: coarse mesh, heavy air (~1.5 min here)
./run.sh foam cells_per_d:=8 air_mass:=1       # reference: finer mesh, real air (~2 h here)
./run.sh foam cells_per_d:=12 length_mm:=10 np:=3   # finer and longer, 3 MPI ranks
./run.sh foam --gcode part.gcode wlf_d1:=3e12 cross_n:=0.25   # your process and material
./run.sh foam measured:=/ws/ir_data.csv        # error against your data (CSV: age_s,T_C)
```

Results for `single_strip.gcode` with the PLA defaults. Mesh is cells per nozzle diameter; air is
the `air_mass` factor.

| | light (default): mesh 6, air ×100 | mesh 6, real air | reference: mesh 8, real air |
|---|---|---|---|
| run time on this laptop | 1 min 37 s | 1 min 50 s | 2 h |
| strand width × height | 0.56 × 0.17 mm | 0.56 × 0.17 mm | 0.50 × 0.19 mm |
| volume carried (vs fed) | 100% | 100% | 96% |
| real-time model error, `bed_contact` 1 | 25 K | 25 K | 28 K |
| fitted `bed_contact` (error) | 1.8 (6.6 K) | 1.8 (6.6 K) | 2.0 (5.7 K) |

The light default is within about 10% of the reference on shape and on the fitted contact. Heavy
air changes temperatures by at most 5 K. Against the CFD, the real-time model needs a `bed_contact`
of about 2 in all three runs.

Against the measured strand it needs 0.11 (see
[Calibration](#calibration-against-a-measured-strand)). The CFD cools about ten times faster than
the measurement: it reaches 89 °C at 0.29 s, which the measured strand takes about 3.4 s to reach.
Its bed is an isothermal wall in perfect contact, so its fit is the ideal-contact limit, and the
default is the measured fit. The CFD also keeps a thin air film under the middle of the strand on
the bed, a VoF artefact, which slows its bed cooling a little.

Known limitation of finer meshes: from about t = 0.1 s, air in the corner between the nozzle's back
wall and the strand top oscillates at about 0.5 m/s. It drags the melt surface's interface cells
with it, though the melt's own speed stays under 0.1 m/s. This caps the time step at 2–3×10⁻⁵ s,
which is where the 2 hours go.
- **Which meshes:** mesh 6 doesn't show it. Mesh 7 does, even with heavy air, which would make it
  about 50 minutes.
- **On the reference mesh:** heavy air helps only 1.6×.
- **Five changes that did not help:**
  - a contact angle on the bed;
  - 100× thicker air;
  - a 10⁴ Pa·s viscosity cap;
  - `maxCo` 2;
  - lower surface tension.

Next to try: finer cells at the nozzle edge only, or a sharper interface scheme (isoAdvector).

One measured curve ships, the Vanaei filament above. Compare a CFD run with it:

```bash
./run.sh foam measured:=/ws/src/fff_printer_sim/data/vanaei2021_single_filament.csv
```

The comparison prints the CFD's error over its simulated time, and the real-time model's error over
the whole 40 s with the default and the CFD-fitted `bed_contact`: 3.6 K and 37 K on the light run.
A CSV of your own goes under `ros2_ws/` (mounted at `/ws`). The surface temperature (`T_top_C`) is
the one to compare with infrared.

Other studies with data worth digitising:
- Galloway et al. 2024, a Leeds study (Ansys Fluent, moving nozzle, Cross-WLF);
- the DTU/Spangenberg strand-shape work;
- NIST's Seppala/Migler infrared thermography (Addit. Manuf. 2016; Soft Matter 2017).

Not covered yet:
- **Viscoelastic die swell.** OpenFOAM 12's built-in Giesekus/PTT models can stand in for rheoTool;
  see the comment in `momentumTransport.polymer`.
- **Fan-driven convection.** The air in the CFD is still.
- **Longer cooling histories.** These need a longer domain (`length_mm:=`).
- **Alternative solvers.** Kratos PFEM, an ITHACA-FV reduced model, and Warp/Newton GPU particles
  are not set up. ITHACA-FV targets other OpenFOAM releases, and Warp/Newton want a CUDA GPU, which
  this laptop lacks.

Checked in both modes: the sample tower deposits 108.0 mm³ against the 108.0 mm³ the G-code
feeds, on exactly 15 layer heights. This holds for the default printer, a 180 mm printer read from
a Bambu-style G-code header, and a 300 × 200 × 400 mm custom profile. It holds again with
acceleration on, and the single wall gets no side bonds. `raster_patch.gcode` deposits 43.2 mm³ of
the 43.2 mm³ fed (lite).

## Coupled CFD (`./run.sh coupled`)

The lite printer and the OpenFOAM strand case from the previous section run together, coupled
through [preCICE](https://precice.org) 3.3. While the strand is extruded, the printer waits for
the CFD every time window (20 ms of print time):

```
gcode_player ──/printer/nozzle_cmd──> cfd_bridge ══ preCICE ══> OpenFOAM (fffPrecice function object)
     ^  strip_tracker, RViz              │    ^                   inlet flow, melt temperature, bed speed
     └── (use_sim_time) ───── /clock ────┘    ╚══ strand temperature and section at the probe
                                     /cfd/strand, probe label on /strip/markers
```

Each window:
- **Printer to CFD:** the flow and print speed from the latest `/printer/nozzle_cmd`, and the melt
  temperature that `physics.melt_exit_temperature` gives for that flow and nozzle set point. The
  function object puts them on the inlet and bed patches.
- **CFD to printer:** the strand's mean temperature and cross-section on the cell column at
  `probe_mm` behind the nozzle (default 4.5 mm). `cfd_bridge` publishes them on `/cfd/strand`
  (`fff_msgs/CfdStrand`) and labels the probe point on the bead in RViz.
- **Clock:** `cfd_bridge` owns `/clock`. It runs in real time until the first extrusion, then moves
  one window at a time as the CFD finishes each, and goes back to real time when the CFD ends. The
  G-code player, strip tracker and RViz run on sim time, so the print slows to the CFD's pace
  instead of running ahead of it.

```bash
./run.sh coupled                         # single_strip.gcode, the whole 3 s strand
./run.sh coupled end_s:=0.5              # only its first 0.5 s
./run.sh coupled probe_mm:=3 cells_per_d:=8   # any strip.py option passes through
./run.sh exec ros2 topic echo /cfd/strand
```

`end_s:=0.5` takes about 1.5 minutes on this laptop, so the whole strand takes about 8. When the
CFD ends, `strip.py` post-processes the case as in offline mode (`foam_runs/coupled/strand.csv`).
For `end_s:=0.5` it gives the same strand and fit as the offline light run: 0.561 × 0.168 mm,
mass ratio 0.998, fitted `bed_contact` 1.77.

Why this way:
- **Not the official preCICE OpenFOAM adapter.** Since v1.3.0 (the first for preCICE 3) it only
  supports the OpenCFD/ESI variant, and its docs list OpenFOAM.org 12 as not ported yet.
  `foam/fffPrecice/fffPrecice.C` is a small function object for this case instead. The first coupled
  run compiles it against OpenFOAM 12 into `ros2_ws/build/fffPrecice`. It lands the time steps on
  the window ends through OpenFOAM's `timeToNextAction`.
- **Not `fmi_adapter`.** It runs FMUs (exported Modelica-style models) as ROS nodes. There's no
  Jazzy package, and a CFD solver isn't an FMU. It would suit the real-time models, if they were
  exported as FMUs.

Limits:
- Explicit coupling: one exchange per window, no iterations. That is enough here, because the
  printer's command doesn't depend on the strand.
- The case is the straight strand of the G-code's longest move, in the nozzle frame. Coupling starts
  at the first extrusion, so use strand-like G-code such as `single_strip.gcode`. Changes of speed,
  flow and nozzle temperature during the move reach the CFD; turns don't.
- Serial OpenFOAM only.
- The real-time strip model shows the CFD values but doesn't use them. The `bed_contact` fit printed
  at the end is the CFD's ideal-contact limit; the default comes from the measured strand.

## Interface for the thermo-fluid layers

| Topic / frame | Type | Content |
|---|---|---|
| `/printer/nozzle_cmd` | `fff_msgs/NozzleState` | commanded tip position and velocity, `extruding`, filament feed [mm/s], volumetric flow [mm³/s], layer height and index, nozzle and bed temperature targets, fan duty, source G-code line |
| `/joint_states` | `sensor_msgs/JointState` | simulated axes: `x_joint`, `y_joint`, `z_joint` (= tip position in `print_origin`) and `e_joint` (cumulative filament) [m] |
| TF `print_origin` → `nozzle_tip` | tf2 | simulated tip pose |
| `/printer/joint_cmd/{x,y,z,e}` | `std_msgs/Float64` | axis setpoints [m] (Gazebo mode); anything can drive the printer through these |
| `/strip/markers` | `visualization_msgs/MarkerArray` | deposited bead coloured by temperature, weld or crystallinity (`color_by`), plus a stats label |
| `/clock` | `rosgraph_msgs/Clock` | sim time: 100 Hz in Gazebo mode; from `cfd_bridge` in coupled mode |
| `/cfd/strand` | `fff_msgs/CfdStrand` | coupled mode, once per window: strand temperature and section at the probe, and the flow, speed and melt temperature the CFD ran with |

## Layout

```
run.sh                          entry point (builds the images, handles X11/GPU, mounts the workspace)
docker/Dockerfile               BASE=lite-base | gazebo-base | foam-base (ROS 2 Jazzy,
                                Gazebo Harmonic, OpenFOAM 12 + preCICE 3)
docker/entrypoint.sh            colcon build + source, then run the command
ros2_ws/src/fff_msgs            NozzleState.msg, CfdStrand.msg
ros2_ws/src/fff_printer_description   URDF/xacro, RViz config, view launch
ros2_ws/src/fff_printer_sim     nodes, launch files, Gazebo world, bridge config, sample G-code,
                                printer profiles (printer.py, config/printer_example.cfg),
                                real-time physics (physics.py), measured cooling curve and its
                                fit (data/, calibrate.py), strand lab (strand_lab.py,
                                launch/lab.launch.py, rviz/strand_lab.rviz), OpenFOAM strand case (foam/),
                                preCICE coupling (cfd_bridge.py, launch/coupled.launch.py,
                                foam/fffPrecice/, foam/template/precice-config.xml)
ros2_ws/foam_runs/              CFD results (not in git)
docs/images/                    README screenshots and figures
```

Sample G-code: `square_tower.gcode` (20 mm single-wall square, 15 layers, about 40 s),
`raster_patch.gcode` (10 mm square of side-by-side lines, two crossed layers, about 20 s) and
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
1. Close the tenfold gap between the CFD's bed cooling and the measured strand, for example with a
   contact resistance on the CFD's bed. Fit air cooling once a test with a known chamber
   temperature is digitised.
2. Feed the coupled CFD's strand temperatures into the real-time model while printing, fitting
   `bed_contact` online instead of only showing them.
3. A multi-layer CFD case, or measured data, to calibrate `strand_contact`, `side_contact` and weld
   healing, as the single strand only calibrates `bed_contact`.
