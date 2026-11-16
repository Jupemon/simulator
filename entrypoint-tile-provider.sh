#!/usr/bin/env bash
set -Eeuo pipefail

set +u
source /opt/ros/jazzy/setup.bash
if [ -f /opt/simulator/ros2_ws/install/setup.bash ]; then
  source /opt/simulator/ros2_ws/install/setup.bash
fi
if [ -f /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh ]; then
  source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
fi
set -u

cd /opt/simulator/apps/tile-provider

exec env \
  TILE_PROVIDER_PORT=${TILE_PROVIDER_PORT:-8082} \
  TILE_CACHE_DIR=${TILE_CACHE_DIR:-/var/cache/tile-provider} \
  TILE_CACHE_TTL_MS=${TILE_CACHE_TTL_MS:-604800000} \
  GZ_WORLD=${GZ_WORLD:-default} \
  DRONE_DISCOVERY_MS=${DRONE_DISCOVERY_MS:-5000} \
  BASE_ZOOM=${BASE_ZOOM:-15} \
  node server.js
