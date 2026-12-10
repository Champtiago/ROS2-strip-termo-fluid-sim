# FFF printer simulation image. Build with run.sh, or by hand:
#   docker build --build-arg BASE=lite-base   -t fff-sim:lite   docker/
#   docker build --build-arg BASE=gazebo-base -t fff-sim:gazebo docker/
#   lite   : ROS 2 + RViz + kinematic axis sim (no physics engine; runs on weak laptops)
#   gazebo : lite + Gazebo (Harmonic on Jazzy) via ros_gz
#   foam   : lite + OpenFOAM (Foundation) for the offline strand solver (run.sh foam)
# The workspace is not in the image: run.sh mounts ros2_ws/ at /ws and the entrypoint builds it.
ARG ROS_DISTRO=jazzy
ARG BASE=lite-base

# System packages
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
# topic_tools throttles /clock (gazebo.launch.py)
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-topic-tools \
    && rm -rf /var/lib/apt/lists/*

# OpenFOAM, pinned: case file syntax changes between releases
FROM lite-base AS foam-base
ARG OPENFOAM=12
RUN apt-get update && apt-get install -y --no-install-recommends wget ca-certificates \
    && wget -qO /etc/apt/trusted.gpg.d/openfoam.asc https://dl.openfoam.org/gpg.key \
    && echo "deb http://dl.openfoam.org/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" \
        > /etc/apt/sources.list.d/openfoam.list \
    && apt-get update && apt-get install -y --no-install-recommends openfoam${OPENFOAM} \
    && rm -rf /var/lib/apt/lists/*
# preCICE for ./run.sh coupled: the C++ library (function object foam/fffPrecice, built
# at run time) and its Python bindings (cfd_bridge node)
ARG PRECICE=3.3.1
RUN apt-get update && wget -qO /tmp/precice.deb "https://github.com/precice/precice/releases/download/v${PRECICE}/libprecice3_${PRECICE}_$(. /etc/os-release && echo $VERSION_CODENAME).deb" \
    && apt-get install -y --no-install-recommends /tmp/precice.deb python3-pip python3-dev pkg-config \
    && pip install --no-cache-dir --break-system-packages pyprecice==${PRECICE} \
    && rm -rf /tmp/precice.deb /var/lib/apt/lists/*

# Final image
FROM ${BASE}
ARG USER_UID=1000
ARG USER_GID=1000

# User with the host UID/GID, so build output in the mounted workspace belongs to the host
# user. .hushlogin silences the warning about the unnamed GPU group.
RUN if getent passwd "${USER_UID}" >/dev/null; then userdel -r "$(getent passwd "${USER_UID}" | cut -d: -f1)"; fi \
    && if ! getent group "${USER_GID}" >/dev/null; then groupadd -g "${USER_GID}" sim; fi \
    && useradd -m -s /bin/bash -u "${USER_UID}" -g "${USER_GID}" -G video sim \
    && printf '%s\n' \
        "source /opt/ros/${ROS_DISTRO}/setup.bash" \
        '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/sim/.bashrc \
    && install -o sim -m 644 /dev/null /home/sim/.hushlogin

# Keep DDS and gz-transport discovery on loopback. With --net host gz-transport otherwise
# multicasts on the LAN and ros_gz_sim create never finds the world.
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    GZ_IP=127.0.0.1 \
    QT_X11_NO_MITSHM=1

COPY entrypoint.sh /entrypoint.sh
USER sim
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
