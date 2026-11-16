#!/usr/bin/env bash
set -Eeuo pipefail

if ! command -v docker >/dev/null 2>&1; then
  echo "WARNING: docker CLI not found in image; drone-master cannot start/stop PX4 containers." >&2
fi

cd /opt/simulator/apps/drone-master

exec env \
  PORT=${PORT:-8081} \
  GZ_WORLD=${GZ_WORLD:-default} \
  MAP_MIN_X=${MAP_MIN_X:-0} \
  MAP_MIN_Y=${MAP_MIN_Y:-0} \
  MAP_MAX_X=${MAP_MAX_X:-1650} \
  MAP_MAX_Y=${MAP_MAX_Y:-1250} \
  PX4_DIR=${PX4_DIR:-/opt/PX4-Autopilot} \
  LOG_DIR=${LOG_DIR:-/var/log/oulu-simulation} \
  DRONE_POLL_MS=${DRONE_POLL_MS:-1000} \
  QGC_HOST=${QGC_HOST:-127.0.0.1} \
  PX4_IMAGE=${PX4_IMAGE:-simulator} \
  SSL_KEY_PATH=${SSL_KEY_PATH:-} \
  SSL_CERT_PATH=${SSL_CERT_PATH:-} \
  node server.js
