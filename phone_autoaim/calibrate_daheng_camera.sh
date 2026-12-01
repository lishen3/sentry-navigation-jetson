#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$root"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
source "$root/scripts/env.sh"
if [[ -f "$root/.deps/ros_camera_calibration/env.sh" ]]; then
    source "$root/.deps/ros_camera_calibration/env.sh"
fi
exec /usr/bin/python3 "$root/scripts/run_daheng_calibration.py" "$@"
