# OpenVINS (MSCKF visual-inertial odometry, ROS 2 Humble) as a separate
# sidecar container, mirroring docker/orb_slam3. Run alongside the sim with
#   ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=openvins ...
# Not folded into the main colcon workspace: OpenVINS is GPLv3 (the main
# rosnav_bot image stays license-clean) and needs a from-source build.
#
# Build:  docker build -t rosnav_openvins:humble -f docker/openvins/Dockerfile .
# Run:    docker compose up openvins
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
ARG BUILD_JOBS=4
# Pin by tag/commit for reproducible builds.
ARG OPENVINS_REF=master

RUN apt-get update && apt-get install -y --no-install-recommends \
    git build-essential cmake libeigen3-dev libboost-all-dev libceres-dev \
    python3-colcon-common-extensions \
    ros-humble-cv-bridge ros-humble-image-transport ros-humble-tf2-ros \
    ros-humble-rviz2 \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /root/catkin_ws/src && \
    git clone https://github.com/rpng/open_vins.git /root/catkin_ws/src/open_vins && \
    cd /root/catkin_ws/src/open_vins && git checkout ${OPENVINS_REF}

# rosnav_bot's camera/IMU config replaces the stock EuRoC one.
COPY docker/openvins/params/ /root/catkin_ws/src/open_vins/config/rosnav/

RUN . /opt/ros/humble/setup.sh && cd /root/catkin_ws && \
    colcon build --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --parallel-workers ${BUILD_JOBS}

COPY docker/openvins/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
# use_sim_time via the launch arg; publishes /ov_msckf/poseimu consumed by
# rosnav_bot's openvins_pose_bridge.py
CMD ["ros2", "launch", "ov_msckf", "subscribe.launch.py", \
     "config_path:=/root/catkin_ws/src/open_vins/config/rosnav/estimator_config.yaml", \
     "use_stereo:=false", "max_cameras:=1", "rviz_enable:=false"]
