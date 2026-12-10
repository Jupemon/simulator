#!/usr/bin/env bash
set -Eeuo pipefail

cd /opt/simulator/apps/super-mega-drone-rpg-maker

exec env \
  PORT=${PORT:-8092} \
  SIMULATOR_ASSETS_PATH=${SIMULATOR_ASSETS_PATH:-/opt/simulator/assets} \
  MAP_OBJECTS_DIR=${MAP_OBJECTS_DIR:-/opt/simulator/map_objects} \
  SSL_KEY_PATH=${SSL_KEY_PATH:-} \
  SSL_CERT_PATH=${SSL_CERT_PATH:-} \
  node server.js
