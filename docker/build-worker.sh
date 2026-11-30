#!/usr/bin/env bash
set -eo pipefail

# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
mixins=(fast-ninja)
for linker in mold lld; do
    if command -v "$linker" >/dev/null; then
        mixins+=("linker-$linker")
        break
    fi
done
# colcon-cmake otherwise appends -jN, overriding CMAKE_BUILD_PARALLEL_LEVEL for Ninja.
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
options=(--parallel-workers 2 --mixin-files cmake/colcon_mixins/fast.mixin --mixin "${mixins[@]}")
if [[ ${1:?} == px4-underlay ]]; then
    colcon build --base-paths src/px4_msgs --build-base build-px4 \
        --install-base install/px4_msgs --merge-install "${options[@]}" \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF
else
    # Record the px4 prefix in the overlay setup chain. Keep the install tree
    # isolated by package so the existing workspace gates still see px4_msgs.
    # shellcheck source=/dev/null
    source install/px4_msgs/setup.bash
    colcon build --base-paths src --packages-ignore px4_msgs "${options[@]}" \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo "-DBUILD_TESTING=$1"
fi
