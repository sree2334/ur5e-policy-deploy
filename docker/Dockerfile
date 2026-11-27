# Dev image for the ROS 2 parts (ros2_ws, sim). chunk_core itself only needs CMake and GoogleTest.
FROM osrf/ros:jazzy-desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ur-description ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
      libeigen3-dev libgtest-dev clang-format python3-pip \
    && rm -rf /var/lib/apt/lists/*
# mujoco_ros2_control and the MuJoCo Menagerie UR5e are added with the sim/ milestone.
WORKDIR /ws
