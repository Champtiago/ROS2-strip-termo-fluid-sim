# FFF printer simulation image. Build with run.sh, or by hand:
#   docker build --build-arg BASE=lite-base   -t fff-sim:lite   docker/
#   docker build --build-arg BASE=gazebo-base -t fff-sim:gazebo docker/
#   lite   : ROS 2 + RViz + kinematic axis sim (no physics engine; runs on weak laptops)
#   gazebo : lite + Gazebo (Harmonic on Jazzy) via ros_gz
#   foam   : lite + OpenFOAM (Foundation) for the offline strand solver (run.sh foam)
# The ROS workspace is NOT baked in: run.sh mounts ros2_ws/ at /ws and the
# entrypoint builds it on start, so source edits never need an image rebuild.
ARG ROS_DISTRO=jazzy
ARG BASE=lite-base

# ---- heavy system layers first: user/entrypoint changes never re-download them ----
FROM ros:${ROS_DISTRO}-ros-base AS lite-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rviz2 \
        ros-${ROS_DISTRO}-xacro \
        ros-${ROS_DISTRO}-robot-state-publisher \
        ros-${ROS_DISTRO}-joint-state-publisher-gui \
        python3-colcon-common-extensions \
        libgl1-mesa-dri mesa-utils \
    && rm -rf /var/lib/apt/lists/*

FROM lite-base AS gazebo-base
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-ros-gz \
    && rm -rf /var/lib/apt/lists/*
# topic_tools throttles Gazebo's 500 Hz /clock for the Python nodes (see gazebo.launch.py).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-topic-tools \
    && rm -rf /var/lib/apt/lists/*

# Offline truth solver. Pinned to a release: case files change syntax between versions.
FROM lite-base AS foam-base
ARG OPENFOAM=12
RUN apt-get update && apt-get install -y --no-install-recommends wget ca-certificates \
    && wget -qO /etc/apt/trusted.gpg.d/openfoam.asc https://dl.openfoam.org/gpg.key \
    && echo "deb http://dl.openfoam.org/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" \
        > /etc/apt/sources.list.d/openfoam.list \
    && apt-get update && apt-get install -y --no-install-recommends openfoam${OPENFOAM} \
    && rm -rf /var/lib/apt/lists/*

# ---- final image on any base ----
FROM ${BASE}
ARG USER_UID=1000
ARG USER_GID=1000

# Unprivileged user whose UID/GID match the host user, so files written to the
# mounted workspace (build/, install/, log/) stay owned by you. .hushlogin stops
# bash complaining about the host GPU group having no name in the container.
RUN if getent passwd "${USER_UID}" >/dev/null; then userdel -r "$(getent passwd "${USER_UID}" | cut -d: -f1)"; fi \
    && if ! getent group "${USER_GID}" >/dev/null; then groupadd -g "${USER_GID}" sim; fi \
    && useradd -m -s /bin/bash -u "${USER_UID}" -g "${USER_GID}" -G video sim \
    && printf '%s\n' \
        "source /opt/ros/${ROS_DISTRO}/setup.bash" \
        '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/sim/.bashrc \
    && install -o sim -m 644 /dev/null /home/sim/.hushlogin

# Keep ROS (DDS) and Gazebo (gz-transport) discovery on this machine. With --net host
# gz-transport otherwise multicasts on the Wi-Fi/LAN interface and its processes never
# find each other (ros_gz_sim create waits forever for /world/<name>/create).
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    GZ_IP=127.0.0.1 \
    QT_X11_NO_MITSHM=1

COPY entrypoint.sh /entrypoint.sh
USER sim
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
