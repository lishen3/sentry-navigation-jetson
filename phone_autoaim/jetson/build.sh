#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
/usr/bin/python3 jetson/check_environment.py
jobs=${SENTRY_BUILD_JOBS:-2}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || { echo 'SENTRY_BUILD_JOBS 必须是正整数' >&2; exit 2; }
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
colcon --log-base runtime/jetson/log build --base-paths src \
    --build-base runtime/jetson/build --install-base runtime/jetson/install \
    --packages-select auto_aim_interfaces armor_detector_opencv sentry_daheng_camera sentry_real_vision sentry_tongji_autoaim \
    --symlink-install --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DSENTRY_WITH_OPENVINO=OFF -DBUILD_TESTING=ON
printf '\n编译完成。请配置 ARM64 Galaxy SDK 和本机相机标定，再按 README.md 检查和启动。\n'
