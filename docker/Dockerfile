# Development image: ROS 2 Jazzy plus what the packages and their tests need.
FROM docker.io/library/ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-bleak python3-flake8 python3-pytest liburdfdom-tools \
      ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-common \
      ros-jazzy-launch-testing-ament-cmake ros-jazzy-launch-testing-ros \
      ros-jazzy-joint-state-publisher ros-jazzy-robot-state-publisher \
      ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
