#!/bin/bash
# Build the mounted workspace, then run the command with everything sourced.
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [ -d /ws/src ] && [ -z "${SKIP_BUILD:-}" ]; then
    cd /ws
    echo "[entrypoint] colcon build (set SKIP_BUILD=1 to skip)"
    if ! colcon build --symlink-install --event-handlers console_cohesion- status- summary+ ; then
        echo "[entrypoint] colcon build failed, see /ws/log/latest_build" >&2
        exit 1
    fi
fi

[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
# OpenFOAM (foam image only). Its bashrc fails under set -e and parses the script's
# arguments, so it is sourced with none.
set +e
cmd=("$@"); set --
for f in /opt/openfoam*/etc/bashrc; do [ -f "$f" ] && source "$f"; done
set -- "${cmd[@]}"
exec "$@"
