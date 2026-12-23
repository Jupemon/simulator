#!/usr/bin/env bash
set -Eeuo pipefail

RUN_LOG_DIR="${LAST_SIM_RUN_LOG_DIR:-/var/log/last_sim_run_logs}"
mkdir -p "$RUN_LOG_DIR"
RUN_LOG_FILE="$RUN_LOG_DIR/super-mega-drone-rpg.log"
: > "$RUN_LOG_FILE"
exec > >(tee -a "$RUN_LOG_FILE") 2>&1

cd /opt/simulator/apps/super-mega-drone-rpg

node ./clear-player-tracks.mjs

exec env \
  PORT=${PORT:-8091} \
  SIMULATOR_ASSETS_PATH=${SIMULATOR_ASSETS_PATH:-/opt/simulator/assets} \
  OSRM_URL=${OSRM_URL:-https://router.project-osrm.org} \
  SSL_KEY_PATH=${SSL_KEY_PATH:-} \
  SSL_CERT_PATH=${SSL_CERT_PATH:-} \
  node server.js
