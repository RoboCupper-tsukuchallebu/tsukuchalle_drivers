# syntax=docker/dockerfile:1
# Build context is the repository root (ros2/ddt_diff_drive/ddt_diff_drive/ddt_bridge.py links to host/).
# Base digest taken 2026-11-06 (docker buildx imagetools inspect ros:jazzy-ros-base-noble).
# urg_node2 (Hokuyo's ROS 2 driver for the UTM-30LX) is not in the Jazzy apt repository: the source is fetched at pinned
# commits (urg_node2 f02d8af, 2024-11-14, main; its submodule urg_library e41455c, 1.2.7) in a throw-away stage, so git
# stays out of the final image. `checkout` fails if a SHA is missing; the .git directories are not copied on.
FROM ros:jazzy-ros-base-noble@sha256:8eed0a4669bbf43ee331878a4c39bd8ebddea8e3312a58b4fae8edb14526b617 AS urg-node2-source
ARG URG_NODE2_COMMIT=f02d8af22db2a4322217f4c5803494f4ca2903ff
ARG URG_LIBRARY_COMMIT=e41455c7858d24a39332a79412ecb6cfc716839b
RUN apt-get update && apt-get install -y --no-install-recommends git && rm -rf /var/lib/apt/lists/*
RUN git clone --quiet https://github.com/Hokuyo-aut/urg_node2.git /urg_node2 \
    && git -C /urg_node2 checkout --quiet "${URG_NODE2_COMMIT}" \
    && git -C /urg_node2 submodule update --init --quiet \
    && test "$(git -C /urg_node2/urg_library rev-parse HEAD)" = "${URG_LIBRARY_COMMIT}" \
    && rm -rf /urg_node2/.git /urg_node2/urg_library/.git

FROM ros:jazzy-ros-base-noble@sha256:8eed0a4669bbf43ee331878a4c39bd8ebddea8e3312a58b4fae8edb14526b617

# Fast DDS is configured by /fastdds_profiles.xml (ros2/dds/, copied into every tsukuchalle image):
# SHM with a 16 MiB segment plus UDPv4 on 127.0.0.1 only, no multicast, so best-effort 1.5 MB point
# clouds do not overflow and nothing reaches the LAN. The transports and the discovery range must come
# from the XML and ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT, not from LOCALHOST: LOCALHOST makes
# rmw_fastrtps add a default 512 KiB SHM transport after reading the XML. (Its UDP listens on all
# interfaces; it stays off the LAN only because it has no multicast and its peer is 127.0.0.1.)
# Containers need `ipc: host`, `pid: host` and `network_mode: host` (compose does; `docker run` needs `--ipc host --pid host`).
# SHM files in /dev/shm belong to the uid that made them (0644, umask does not help), so every ROS
# process on the host must run as the same uid (compose `user:`, TSUKUCHALLE_UID); /dds_check.sh stops a
# mismatch. ROS_LOG_DIR / ROS_HOME are under /tmp because uid 1000 cannot write to / or a missing HOME.
ENV ROS_DOMAIN_ID=42 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
    FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_profiles.xml \
    ROS_LOG_DIR=/tmp/ros_log \
    ROS_HOME=/tmp/ros_home

# The ROS apt repository drops old versions, so the ROS packages are not pinned.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        ros-jazzy-diagnostic-updater \
        ros-jazzy-joy \
        ros-jazzy-laser-proc \
        ros-jazzy-teleop-twist-joy \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-twist-mux \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY host host
COPY ros2 ros2
COPY --from=urg-node2-source /urg_node2 third_party/urg_node2
# ros2/velodyne/ holds a package of the Velodyne image; this image builds ddt_diff_drive, tsukuchalle_host_monitor,
# tsukuchalle_teleop and tsukuchalle_hokuyo (the launch file of urg_node2, built just before as third_party/urg_node2).
# urg_node2's own tests need a sensor, so BUILD_TESTING is off. Its C code (urg_library) builds with warnings under gcc 13.
RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --base-paths third_party --packages-select urg_node2 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && colcon build --base-paths ros2 --packages-select ddt_diff_drive tsukuchalle_host_monitor tsukuchalle_teleop tsukuchalle_hokuyo

# Last, so editing them does not rebuild the layers above.
COPY --chmod=0644 ros2/dds/fastdds_profiles.xml /fastdds_profiles.xml
COPY --chmod=0755 ros2/dds/dds_check.sh /dds_check.sh
ENTRYPOINT ["/dds_check.sh", "/ws/ros2/docker-entrypoint.sh"]
# Exec the node directly: `ros2 run` would sit between PID 1 and the node and swallow SIGTERM.
CMD ["/ws/install/ddt_diff_drive/lib/ddt_diff_drive/diff_drive_node", "--ros-args", "--params-file", "/ws/install/ddt_diff_drive/share/ddt_diff_drive/config/diff_drive.yaml"]
