#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
/usr/bin/python3 "$root/jetson/check_environment.py"
sudo apt-get update
sudo apt-get install -y \
    build-essential cmake git pkg-config libopencv-dev libeigen3-dev \
    libyaml-cpp-dev libfmt-dev libspdlog-dev nlohmann-json3-dev \
    python3-colcon-common-extensions python3-numpy python3-opencv python3-yaml python3-pytest \
    ros-humble-cv-bridge ros-humble-image-transport ros-humble-image-transport-plugins \
    ros-humble-message-filters ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
    ros-humble-visualization-msgs ros-humble-camera-calibration ros-humble-camera-info-manager \
    ros-humble-rosbag2-storage-default-plugins ros-humble-ament-cmake-gtest \
    ros-humble-ament-cmake-auto ros-humble-ament-lint-auto ros-humble-ament-lint-common ros-humble-ament-cmake-clang-format
