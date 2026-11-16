#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
image="${SIMULATOR_IMAGE:-oulu-simulator:latest}"

docker build \
    --build-arg "PX4_BUILD_JOBS=${PX4_BUILD_JOBS:-2}" \
    --tag "$image" \
    "$root"
