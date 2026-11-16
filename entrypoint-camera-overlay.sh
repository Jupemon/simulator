#!/usr/bin/env bash
set -Eeuo pipefail

cd /opt/simulator/apps/camera-overlay

exec python3 videooverlay.py \
  --input-port 5600 \
  --output-host "${QGC_HOST:-127.0.0.1}" \
  --output-port 5601
