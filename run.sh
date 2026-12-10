#!/usr/bin/env bash
# Run the FFF printer simulation in Docker. See README.md.
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: ./run.sh [MODE] [OPTIONS] [launch_arg:=value ...]

Modes
  lite     (default) G-code player as ideal axes + strip tracker + RViz.
           No physics engine: the light option for laptops / integrated GPUs.
  gazebo   same nodes, with the printer simulated in Gazebo Harmonic (gz-sim).
  view     URDF viewer: RViz + joint sliders.
  lab      strand lab: one vertical PLA strand with a heat source and a cooling jet you
           drag in RViz (see fff_printer_sim/strand_lab.py).
  shell    interactive bash in a new container (workspace built and sourced).
  exec     shell (or a command) inside the running sim:  ./run.sh exec ros2 topic list
  foam     offline OpenFOAM CFD of one strand (layer 2), from the --gcode file or
           single_strip.gcode; options as key:=value, see
           ros2_ws/src/fff_printer_sim/foam/strip.py. Results in ros2_ws/foam_runs/.
  coupled  lite sim coupled to that CFD through preCICE: the printer waits for the CFD
           each time window and gets the strand temperature back (default G-code
           single_strip.gcode; strip.py options pass through). Case in foam_runs/coupled.
  calibrate  fit the real-time strip model's bed contact to a measured cooling curve
           (default: one PLA filament from Vanaei et al. 2021, data/; your own with
           measured:=/ws/... for a CSV under ros2_ws/). Runs next to the sim.
  test     run the unit tests.
  build    build all Docker images and exit.

Options
  --gcode FILE    play your own G-code (its folder is mounted read-only)
  --printer FILE  your printer: a key = value file (copy
                  ros2_ws/src/fff_printer_sim/config/printer_example.cfg), G-code sliced by
                  Bambu Studio / OrcaSlicer / PrusaSlicer, or a slicer preset .json.
                  Default: read from the --gcode file, else a generic 250 mm printer.
  --headless      no windows (RViz off, Gazebo server only)
  --software-gl   force Mesa software rendering if the GPU path fails
  --rebuild       rebuild the Docker image first
  -h, --help      show this help

Launch arguments pass through, for example:
  ./run.sh lite time_scale:=3.0
  ./run.sh gazebo render_engine:=ogre     # Ogre 1, lighter on old iGPUs
  ./run.sh gazebo gui:=false              # Gazebo physics without its 3D window
EOF
}

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE=fff-sim
NAME=fff-sim
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
tty=(-i)
[[ -t 0 && -t 1 ]] && tty=(-it)

mode=lite
if [[ $# -gt 0 && $1 != -* && $1 != *:=* ]]; then mode=$1; shift; fi

if [[ $mode == exec ]]; then
    if [[ $# -eq 0 ]]; then exec docker exec "${tty[@]}" "$NAME" bash; fi
    exec docker exec "${tty[@]}" "$NAME" bash -ic "$*"
fi

headless=0 software=0 rebuild=0 gcode="" printer="" launch_args=()
while [[ $# -gt 0 ]]; do
    case $1 in
        --gcode)
            [[ $# -ge 2 && -f $2 ]] || { echo "--gcode needs an existing file" >&2; exit 2; }
            gcode=$(realpath "$2"); shift ;;
        --printer)
            [[ $# -ge 2 && -f $2 ]] || { echo "--printer needs an existing file" >&2; exit 2; }
            printer=$(realpath "$2"); shift ;;
        --headless) headless=1 ;;
        --software-gl) software=1 ;;
        --rebuild) rebuild=1 ;;
        -h|--help) usage; exit 0 ;;
        *:=*) launch_args+=("$1") ;;
        *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
    esac
    shift
done

build_image() {
    echo "Building $IMAGE:$1 (the first build downloads ROS 2 and takes a while)..."
    docker build -t "$IMAGE:$1" --build-arg BASE="$1-base" \
        --build-arg ROS_DISTRO="$ROS_DISTRO" \
        --build-arg USER_UID="$(id -u)" --build-arg USER_GID="$(id -g)" \
        "$REPO/docker"
}

case $mode in
    lite|view|test|lab) target=lite ;;
    gazebo) target=gazebo ;;
    foam) target=foam; NAME=fff-foam ;;    # runs alongside the sim
    calibrate) target=lite; NAME=fff-calibrate ;;
    coupled) target=foam ;;
    shell) target=gazebo; docker image inspect "$IMAGE:gazebo" >/dev/null 2>&1 || target=lite ;;
    build) build_image lite; build_image gazebo; build_image foam; exit 0 ;;
    help) usage; exit 0 ;;
    *) echo "unknown mode: $mode" >&2; usage >&2; exit 2 ;;
esac

if [[ $rebuild == 1 ]] || ! docker image inspect "$IMAGE:$target" >/dev/null 2>&1; then
    build_image "$target"
fi

if [[ -n $(docker ps -q --filter "name=^${NAME}\$") ]]; then
    echo "The sim is already running. Use './run.sh exec' for another shell, or 'docker stop $NAME'." >&2
    exit 1
fi

args=(--rm --init --name "$NAME" --net host --ipc host "${tty[@]}"
      -v "$REPO/ros2_ws:/ws"
      -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}")
[[ -n ${ROS_AUTOMATIC_DISCOVERY_RANGE:-} ]] && args+=(-e ROS_AUTOMATIC_DISCOVERY_RANGE)

# Windows go to the host X server (XWayland on Wayland desktops).
[[ $mode == test || $mode == foam || $mode == calibrate ]] && headless=1
if [[ $headless == 0 && -z ${DISPLAY:-} ]]; then
    echo "DISPLAY is not set, running headless." >&2
    headless=1
fi
if [[ $headless == 0 ]]; then
    xhost "+SI:localuser:$(id -un)" >/dev/null 2>&1 || true
    args+=(-e DISPLAY -e QT_QPA_PLATFORM=xcb -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -n ${XAUTHORITY:-} && -f $XAUTHORITY ]]; then
        args+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY:/tmp/.Xauthority:ro")
    fi
fi

# GPU: NVIDIA runtime if present, else the kernel DRI devices (Intel/AMD), else software.
if [[ $software == 1 ]]; then
    args+=(-e LIBGL_ALWAYS_SOFTWARE=1)
elif docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then
    args+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
elif [[ -d /dev/dri ]]; then
    args+=(--device /dev/dri)
    for gid in $(stat -c %g /dev/dri/card* /dev/dri/renderD* 2>/dev/null | sort -u); do
        args+=(--group-add "$gid")
    done
fi

if [[ -n $gcode ]]; then
    args+=(-v "$(dirname "$gcode"):/gcode:ro")
    launch_args+=("gcode:=/gcode/$(basename "$gcode")")
fi
if [[ -n $printer ]]; then
    args+=(-v "$(dirname "$printer"):/printer:ro")
    launch_args+=("printer:=/printer/$(basename "$printer")")
fi

if [[ $headless == 1 ]]; then
    case $mode in
        lite|lab|coupled) launch_args+=(rviz:=false) ;;
        gazebo) launch_args+=(rviz:=false gui:=false) ;;
    esac
fi

case $mode in
    lite)   cmd=(ros2 launch fff_printer_sim lite.launch.py "${launch_args[@]}") ;;
    gazebo) cmd=(ros2 launch fff_printer_sim gazebo.launch.py "${launch_args[@]}") ;;
    view)   cmd=(ros2 launch fff_printer_description view.launch.py "${launch_args[@]}") ;;
    lab)    cmd=(ros2 launch fff_printer_sim lab.launch.py "${launch_args[@]}") ;;
    coupled) cmd=(ros2 launch fff_printer_sim coupled.launch.py "${launch_args[@]}") ;;
    shell)  cmd=(bash) ;;
    test)   cmd=(python3 -m pytest -q -p no:cacheprovider src/fff_printer_sim/test) ;;
    foam)   cmd=(python3 src/fff_printer_sim/foam/strip.py "${launch_args[@]}") ;;
    calibrate) cmd=(ros2 run fff_printer_sim calibrate "${launch_args[@]}") ;;
esac

exec docker run "${args[@]}" "$IMAGE:$target" "${cmd[@]}"
