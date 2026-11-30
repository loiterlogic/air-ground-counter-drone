# syntax=docker/dockerfile:1
# Keep this base digest equal to worker.Dockerfile; its Jazzy vendors supply the ABI.
FROM registry.hub.docker.com/osrf/ros:jazzy-desktop-full-noble@sha256:4b7472825d2789f67435d401b6e0fe247b1bf1a5b6182b357f0c967a00f38185 AS builder
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG AGC_UBUNTU_APT_MIRROR=https://mirrors.edge.kernel.org/ubuntu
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
  && apt-get install -y --no-install-recommends \
       build-essential ca-certificates cmake git libeigen3-dev libprotobuf-dev libssl-dev \
       libtinyxml2-dev ninja-build pkg-config protobuf-compiler python3-dev python3-empy=3.3.4-2 \
       python3-future python3-jinja2 python3-kconfiglib python3-lxml python3-numpy \
       python3-packaging python3-pip python3-yaml ros-jazzy-gz-msgs-vendor \
       ros-jazzy-gz-transport-vendor xz-utils

WORKDIR /build/agc
COPY toolchain/README.md toolchain/README.md
COPY docs/toolchain/ docs/toolchain/
COPY scripts/tools/toolchain_pin_check.py scripts/tools/toolchain_pin_check.py
COPY docker/build-toolchain.py docker/build-toolchain.py
COPY docker/dpkg-inventory.sh docker/dpkg-inventory.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt-get update -o APT::Update::Error-Mode=any \
  && python3 docker/build-toolchain.py install-deps

ARG AGC_TOOLCHAIN_BUILD_JOBS=2
RUN source /opt/ros/jazzy/setup.bash \
  && export PYTHONPATH="/opt/agc-build-python${PYTHONPATH:+:$PYTHONPATH}" \
  && python3 -c 'import em, future, genmsg.template_tools, jinja2, kconfiglib, lxml, yaml; assert em.__version__ == "3.3.4"' \
  && python3 docker/build-toolchain.py

# This is a payload image for COPY --from, not a standalone runtime.
FROM scratch AS runtime
COPY --from=builder /out/opt/agc-toolchain /opt/agc-toolchain
