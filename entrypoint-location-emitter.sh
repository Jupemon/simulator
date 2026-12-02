#!/usr/bin/env bash
set -Eeuo pipefail

set +u
source /opt/ros/jazzy/setup.bash
source /opt/simulator/ros2_ws/install/setup.bash
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

cd /opt/simulator/apps/location-emitter

exec env \
  VIDEO_ENABLED=false \
  VIDEO_FORWARD_TARGETS=off \
  PORT=8080 \
  SSL_KEY_PATH=${SSL_KEY_PATH:-} \
  SSL_CERT_PATH=${SSL_CERT_PATH:-} \
  node server.js
