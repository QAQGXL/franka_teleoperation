FROM ros:humble-ros-base-jammy@sha256:860e53793ccf575e5369b5e9a19939de2bfcfb46a299954d06f54f2af54fed19
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends software-properties-common \
    && add-apt-repository --yes universe \
    && apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake git python3-colcon-common-extensions python3-rosdep python3-vcstool \
    libpoco-dev nlohmann-json3-dev libtinyxml2-dev \
    ros-humble-ament-index-cpp ros-humble-tinyxml2-vendor \
    ros-humble-desktop \
    ros-humble-controller-interface ros-humble-pluginlib ros-humble-geometry-msgs ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
    ros-humble-joint-state-publisher ros-humble-joint-state-broadcaster ros-humble-robot-state-publisher ros-humble-joint-trajectory-controller \
    ros-humble-rviz2 ros-humble-moveit ros-humble-moveit-ros-planning-interface \
    ros-humble-plotjuggler-ros \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY third_party.repos ./
COPY scripts/fetch_teleop_dependencies.sh scripts/apply_teleop_dependency_patches.sh scripts/
COPY patches/libfranka-0.9.2-*.patch patches/
RUN bash scripts/fetch_teleop_dependencies.sh

COPY src/ /ws/src/
RUN source /opt/ros/humble/setup.bash \
    && (rosdep init || test -f /etc/ros/rosdep/sources.list.d/20-default.list) \
    && apt-get update && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro humble -y \
           --skip-keys ament_cmake_clang_format \
    && colcon build --base-paths src --install-base /opt/teleop/install \
           --packages-up-to teleop_bringup --executor sequential \
           --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf /var/lib/apt/lists/* \
    && echo 'source /opt/teleop/install/setup.bash' >> /root/.bashrc
CMD ["bash"]
