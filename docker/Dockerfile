# FleetForge development/CI image: ROS 2 Humble (Ubuntu 22.04) + OpenCV 4.5 (with aruco) + C++ tooling. $0: all packages from public apt/Docker Hub.
FROM ros:humble-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake ninja-build git ca-certificates curl \
    libopencv-dev libopencv-contrib-dev \
    clang clang-tidy clang-format lcov gcovr gdb \
    python3-pip python3-colcon-common-extensions \
    ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-nav-msgs ros-humble-sensor-msgs \
    ros-humble-geometry-msgs ros-humble-rclcpp-action ros-humble-xacro ros-humble-robot-state-publisher \
    ros-humble-urdf ros-humble-ament-cmake-gtest ros-humble-launch-testing-ament-cmake \
    && rm -rf /var/lib/apt/lists/*
# RViz2 under Xvfb (software GL) for headless visual checks
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-rviz2 xvfb libgl1-mesa-dri imagemagick x11-utils && rm -rf /var/lib/apt/lists/*
WORKDIR /work
