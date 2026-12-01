#!/usr/bin/env bash
# Optional paths refer to the official vendor SDK installed separately.
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
if [[ -f "$SENTRY_AUTONOMY_ROOT/.deps/galaxy/env.sh" ]]; then
    source "$SENTRY_AUTONOMY_ROOT/.deps/galaxy/env.sh"
fi
if [[ -f "$SENTRY_AUTONOMY_ROOT/.deps/ros_camera_calibration/env.sh" ]]; then
    source "$SENTRY_AUTONOMY_ROOT/.deps/ros_camera_calibration/env.sh"
fi
if [[ -n "${DAHENG_GXIPY_PATH:-}" ]]; then
    [[ -f "$DAHENG_GXIPY_PATH/gxipy/__init__.py" ]] || { printf 'DAHENG_GXIPY_PATH 应指向包含 gxipy/ 的目录。\n' >&2; return 2; }
    export PYTHONPATH="$DAHENG_GXIPY_PATH:$PYTHONPATH"
fi
if [[ -n "${DAHENG_GALAXY_LIB_DIR:-}" ]]; then
    [[ -d "$DAHENG_GALAXY_LIB_DIR" ]] || { printf 'DAHENG_GALAXY_LIB_DIR 目录不存在。\n' >&2; return 2; }
    export LD_LIBRARY_PATH="$DAHENG_GALAXY_LIB_DIR:${LD_LIBRARY_PATH:-}"
fi
