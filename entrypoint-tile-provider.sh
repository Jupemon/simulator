#!/usr/bin/env bash
set -Eeuo pipefail

RUN_LOG_DIR="${LAST_SIM_RUN_LOG_DIR:-/var/log/last_sim_run_logs}"
mkdir -p "$RUN_LOG_DIR"
RUN_LOG_FILE="$RUN_LOG_DIR/tile-provider.log"
: > "$RUN_LOG_FILE"
exec > >(tee -a "$RUN_LOG_FILE") 2>&1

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
  GZ_WORLD=${GZ_WORLD:-Oulu_market_square} \
  DRONE_DISCOVERY_MS=${DRONE_DISCOVERY_MS:-5000} \
  BASE_ZOOM=${BASE_ZOOM:-15} \
  node server.js
