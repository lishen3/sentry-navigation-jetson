#!/usr/bin/env bash
# Source only the system ROS and this standalone phone workspace.
export SENTRY_AUTONOMY_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    printf '需要 ROS 2 Humble：请先阅读 phone_autoaim/README.md。\n' >&2
    return 2
fi
if [[ ! -f "$SENTRY_AUTONOMY_ROOT/runtime/jetson/install/local_setup.bash" ]]; then
    printf '尚未编译手机版，请在 phone_autoaim 目录执行 bash jetson/build.sh。\n' >&2
    return 2
fi
source /opt/ros/humble/setup.bash
source "$SENTRY_AUTONOMY_ROOT/runtime/jetson/install/local_setup.bash"
