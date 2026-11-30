#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
cd "$root"
if [[ $# == 1 && $1 == --inside ]]; then
    export AGC_LIGHTWEIGHT_VERIFY=1
    # `run_demo.sh test` sources ROS itself; the final episode needs it too, and
    # invoking this branch directly bypasses the image ENTRYPOINT.
    set +u
    # shellcheck source=/dev/null
    source /opt/ros/jazzy/setup.bash
    if [[ -f "$root/install/setup.bash" ]]; then
        # shellcheck source=/dev/null
        source "$root/install/setup.bash"
    fi
    set -u
    # The PX4 source/binary gate is intentionally out of scope in this image.
    inventory=$(bash /opt/agc-dpkg-inventory.sh | sha256sum)
    built_inventory=$(sha256sum /opt/agc-runtime-packages.txt)
    if [[ ${inventory%% *} != "${built_inventory%% *}" ]]; then
        echo 'Installed packages differ from the verify image build manifest.' >&2
        exit 1
    fi
    ./run_demo.sh test --only entry --only geometry --only config --only deps \
        --only messages --only offline --only dds --only buildtype
    ./run_demo.sh test --only cpp_unit
    exec timeout -k 15s 300s python3 scripts/tools/episode_runner.py \
        --backend lightweight --mode headless --scenes custom --seeds 0 \
        --world-map empty_field --step-mode lockstep_sync --sim-rtf 2.0 \
        --campaign container-verify --blackbox off
fi
if [[ $# != 0 ]]; then
    echo 'Usage: bash scripts/run/verify_in_docker.sh' >&2
    exit 2
fi
command -v docker >/dev/null || { echo 'Docker with BuildKit is required.' >&2; exit 2; }
image=${AGC_VERIFY_IMAGE:-agc-worker-verify:local}
image_id=$(DOCKER_BUILDKIT=1 docker build --quiet --load --platform linux/amd64 \
    -f docker/worker.Dockerfile --target verify -t "$image" .)
if [[ ! $image_id =~ ^sha256:[0-9a-f]{64}$ ]]; then
    echo 'Docker did not return the immutable verify image ID.' >&2
    exit 1
fi
# DDS needs a multicast-capable interface, but no other test or external route.
read -r owner < /proc/sys/kernel/random/uuid
network=$(docker network create --driver bridge --internal \
    --label "agc.verify.owner=$owner" "agc-verify-$owner")
if [[ ! $network =~ ^[0-9a-f]{64}$ ]]; then
    echo 'Docker did not return the owned verify network ID.' >&2
    exit 1
fi
cleanup() {
    local rc=$?
    if ! docker network rm -- "$network" >/dev/null; then
        echo "Failed to remove verify network $network" >&2
        if (( rc == 0 )); then rc=1; fi
    fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
docker run --rm --pull=never --init --shm-size 2gb --network "$network" \
    -e ROS_DOMAIN_ID=0 -e AGC_DDS_TRANSPORT_POLICY=subnet-shm \
    -e LIBGL_ALWAYS_SOFTWARE=1 "$image_id"
