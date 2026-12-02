#!/usr/bin/env bash
set -Eeuo pipefail

set +u
source /opt/ros/jazzy/setup.bash
source /opt/simulator/ros2_ws/install/setup.bash
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

cd /opt/simulator/apps/monitor

exec .venv/bin/python gm_app.py \
  --model x500_mono_cam_0 \
  --world "${GZ_WORLD:-Oulu_market_square}" \
  --mavlink udpin://0.0.0.0:14550 \
  --actor walker \
  --world-sdf "${GZ_WORLD_SDF:-/opt/simulator/assets/Oulu_market_square/Oulu_market_square.world}" \
  --heartbeat-timeout 120
