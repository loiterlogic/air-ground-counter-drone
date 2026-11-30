#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
if [[ "${AGC_DEV:-0}" == 1 ]]; then
    colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
fi
if [[ -f "${AGC_ROOT}/install/setup.bash" ]]; then
    source "${AGC_ROOT}/install/setup.bash"
fi
if [[ -n "${AGC_CONTAINER_RENDER_CHECK:-}" ]]; then
    exec python3 "${AGC_ROOT}/docker/container_render_guard.py" "$@"
fi
exec "$@"
