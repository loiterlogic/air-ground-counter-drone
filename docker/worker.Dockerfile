# syntax=docker/dockerfile:1
# The verify target and legacy bind-mounted workers need no toolchain image.
ARG AGC_TOOLCHAIN_IMAGE=no-toolchain
FROM scratch AS no-toolchain
COPY docker/toolchain.Dockerfile /opt/agc-toolchain/.unpopulated
FROM ${AGC_TOOLCHAIN_IMAGE} AS toolchain

# Jazzy Desktop Full on Noble includes Gazebo Harmonic and the Mesa userspace.
FROM registry.hub.docker.com/osrf/ros:jazzy-desktop-full-noble@sha256:4b7472825d2789f67435d401b6e0fe247b1bf1a5b6182b357f0c967a00f38185 AS dependencies
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG AGC_UBUNTU_APT_MIRROR=https://mirrors.edge.kernel.org/ubuntu
COPY docker/runtime-apt.lock /opt/agc-runtime-apt.lock
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    for source in /etc/apt/sources.list /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources; do \
      if [[ -f "$source" ]]; then \
        sed -i -E "s#https?://(archive|security)\.ubuntu\.com/ubuntu/?#${AGC_UBUNTU_APT_MIRROR}#g" "$source" || exit; \
      fi; \
    done \
  && rm -f /etc/apt/apt.conf.d/docker-clean \
  && printf '%s\n' 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache \
  && apt-get update -o APT::Update::Error-Mode=any \
  && mapfile -t packages < /opt/agc-runtime-apt.lock \
  && apt-get install -y --no-install-recommends "${packages[@]}" \
       ros-jazzy-fastcdr ros-jazzy-fastrtps \
       ros-jazzy-gz-msgs-vendor ros-jazzy-gz-transport-vendor \
       ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-navfn-planner ros-jazzy-rosbag2-storage-mcap \
  && source /opt/ros/jazzy/setup.bash \
  && python3 -c 'import gz.msgs10.boolean_pb2, gz.transport13' \
  && command -v glxinfo >/dev/null && command -v eglinfo >/dev/null && command -v xdpyinfo >/dev/null
COPY docker/dpkg-inventory.sh /opt/agc-dpkg-inventory.sh

WORKDIR /workspace/AGC
ENV AGC_ROOT=/workspace/AGC
COPY docker/worker-entrypoint.sh /opt/agc-worker-entrypoint.sh
ENTRYPOINT ["/bin/bash", "/opt/agc-worker-entrypoint.sh"]
CMD ["python3", "scripts/tools/episode_runner.py", "--help"]

FROM dependencies AS build-tools
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt-get update -o APT::Update::Error-Mode=any \
  && { if apt-cache show mold >/dev/null 2>&1; then linker=mold; else linker=lld; fi; } \
  && apt-get install -y --no-install-recommends build-essential libeigen3-dev \
      git ninja-build ccache "$linker" python3-colcon-common-extensions python3-colcon-mixin python3-pytest \
      ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest ros-jazzy-xacro python3-markdown-it
ENV CCACHE_DIR=/root/.ccache CCACHE_BASEDIR=/workspace/AGC \
    CCACHE_SLOPPINESS=time_macros,include_file_mtime

# Build the pinned interfaces before copying unrelated AGC packages into the cache key.
FROM build-tools AS px4-underlay
COPY src/px4_msgs/ src/px4_msgs/
COPY cmake/colcon_mixins/fast.mixin cmake/colcon_mixins/fast.mixin
COPY docker/build-worker.sh /opt/agc-build-worker.sh
RUN --mount=type=cache,target=/root/.ccache,sharing=locked \
    bash /opt/agc-build-worker.sh px4-underlay

FROM build-tools AS source
COPY --from=px4-underlay /workspace/AGC/install/px4_msgs/ install/px4_msgs/
COPY src/ src/
COPY cmake/ cmake/
COPY docker/build-worker.sh /opt/agc-build-worker.sh

FROM source AS build
ARG BUILD_TESTING=OFF
RUN --mount=type=cache,target=/root/.ccache,sharing=locked \
    bash /opt/agc-build-worker.sh "$BUILD_TESTING"

FROM source AS verify
RUN --mount=type=cache,target=/root/.ccache,sharing=locked \
    bash /opt/agc-build-worker.sh ON
COPY . .
# The shell-syntax gate uses the Git index, not the host's history or ignored files.
RUN git init -q && git add -- . \
  && bash /opt/agc-dpkg-inventory.sh > /opt/agc-runtime-packages.txt \
  && test -s /opt/agc-runtime-packages.txt \
  && source install/setup.bash \
  && test "$(ros2 pkg prefix px4_msgs)" = "$AGC_ROOT/install/px4_msgs"
CMD ["bash", "scripts/run/verify_in_docker.sh", "--inside"]

FROM build-tools AS development
COPY . .

FROM dependencies AS runtime
COPY --from=build /workspace/AGC/install/ install/
# The evaluation runner reads scenario registries and checks from the source tree.
COPY . .
COPY --from=toolchain /opt/agc-toolchain /opt/agc-toolchain
ENV AGC_XRCE_AGENT=/opt/agc-toolchain/Micro-XRCE-DDS-Agent-2.4.3/build_ros/MicroXRCEAgent
# Launch and isolation helpers still resolve PX4 relative to AGC_ROOT/toolchain.
RUN bash /opt/agc-dpkg-inventory.sh > /opt/agc-runtime-packages.txt \
  && test -s /opt/agc-runtime-packages.txt \
  && source install/setup.bash \
  && test "$(ros2 pkg prefix px4_msgs)" = "$AGC_ROOT/install/px4_msgs" \
  && ln -s /opt/agc-toolchain /workspace/AGC/toolchain \
  && if [[ ! -f /opt/agc-toolchain/.unpopulated ]]; then \
       source /opt/ros/jazzy/setup.bash \
       && test -s /opt/agc-toolchain/build-manifest.json \
       && python3 scripts/tools/toolchain_root_check.py \
       && for binary in /opt/agc-toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4 \
                        "$AGC_XRCE_AGENT"; do \
            links=$(ldd -r "$binary" 2>&1) || { printf '%s\n' "$links" >&2; exit 1; }; \
            if [[ "$links" == *'not found'* || "$links" == *'undefined symbol'* ]]; then \
              printf '%s\n' "$links" >&2; exit 1; \
            fi; \
          done; \
     fi
