#!/usr/bin/env bash
set -Eeuo pipefail

RUN_LOG_DIR="${LAST_SIM_RUN_LOG_DIR:-/var/log/last_sim_run_logs}"
mkdir -p "$RUN_LOG_DIR"
RUN_LOG_FILE="$RUN_LOG_DIR/walker-${WALKER_ACTOR_ID:-walker}.log"
: > "$RUN_LOG_FILE"
exec > >(tee -a "$RUN_LOG_FILE") 2>&1

set +u
source /opt/ros/jazzy/setup.bash
[ -f /opt/simulator/ros2_ws/install/setup.bash ] && source /opt/simulator/ros2_ws/install/setup.bash
[ -f /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh ] && source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

export GZ_PARTITION="${GZ_PARTITION:-oulu-simulation}"
export GZ_WORLD="${GZ_WORLD:-default}"
export WALKER_ACTOR_ID="${WALKER_ACTOR_ID:-walker_0}"
export WALKER_PORT="${WALKER_PORT:-8090}"

echo "[${WALKER_ACTOR_ID}] Waiting for Gazebo..."
for i in $(seq 1 180); do
  if gz service -i -s "/world/${GZ_WORLD}/scene/info" >/dev/null 2>&1 || gz service -i -s /world/default/scene/info >/dev/null 2>&1; then
    echo "[${WALKER_ACTOR_ID}] Gazebo is ready."
    break
  fi
  sleep 1
done

exec python3 /opt/simulator/apps/walker/walker_service.py
