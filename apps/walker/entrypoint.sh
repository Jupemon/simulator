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
export GZ_WORLD="${GZ_WORLD:-Oulu_market_square}"
export WALKER_ACTOR_ID="${WALKER_ACTOR_ID:-walker_0}"
export WALKER_PORT="${WALKER_PORT:-8090}"

cleanup() {
  local exit_status=$?
  trap - EXIT SIGINT SIGTERM
  echo "[${WALKER_ACTOR_ID}] Exiting (status $exit_status); cleaning up..."
  export GZ_PARTITION="${GZ_PARTITION:-oulu-simulation}"
  local gz_bin="${GZ_BIN:-gz}"
  if command -v "$gz_bin" >/dev/null 2>&1; then
    local remove_request="type: 8, name: \"${WALKER_ACTOR_ID}\""
    local remove_response
    if remove_response=$("$gz_bin" service \
      -s "/world/${GZ_WORLD}/remove" \
      --reqtype gz.msgs.Entity \
      --reptype gz.msgs.Boolean \
      --timeout 5000 \
      --req "$remove_request" 2>&1) && printf '%s' "$remove_response" | grep -Eqi 'data:[[:space:]]*true'; then
      echo "[${WALKER_ACTOR_ID}] Gazebo removed actor ${WALKER_ACTOR_ID}"
    else
      echo "[${WALKER_ACTOR_ID}] WARNING: Gazebo did not confirm removal of ${WALKER_ACTOR_ID}: ${remove_response:-no response}"
    fi
  else
    echo "[${WALKER_ACTOR_ID}] gz CLI not found; could not remove Gazebo actor ${WALKER_ACTOR_ID}"
  fi

  if [ -n "${DRONE_MASTER_URL:-}" ]; then
    local dm_url="${DRONE_MASTER_URL%/}/api/actors/${WALKER_ACTOR_ID}?source=entrypoint"
    if curl -ksS --max-time 5 -X DELETE "$dm_url" >/dev/null 2>&1; then
      echo "[${WALKER_ACTOR_ID}] Deregistered from drone master"
    else
      echo "[${WALKER_ACTOR_ID}] WARNING: Failed to deregister from drone master at $dm_url"
    fi
  fi

  if [ -n "${GAIT_PID:-}" ]; then
    kill "$GAIT_PID" 2>/dev/null || true
    wait "$GAIT_PID" 2>/dev/null || true
  fi

  if [ -n "${CHILD_PID:-}" ]; then
    kill "$CHILD_PID" 2>/dev/null || true
    wait "$CHILD_PID" 2>/dev/null || true
  fi

  echo "[${WALKER_ACTOR_ID}] Cleanup complete."
  exit "$exit_status"
}

echo "[${WALKER_ACTOR_ID}] Waiting for Gazebo..."
for i in $(seq 1 180); do
  if gz service -i -s "/world/${GZ_WORLD}/scene/info" >/dev/null 2>&1 || gz service -i -s /world/default/scene/info >/dev/null 2>&1; then
    echo "[${WALKER_ACTOR_ID}] Gazebo is ready."
    break
  fi
  sleep 1
done

trap cleanup EXIT
trap 'exit 130' SIGINT
trap 'exit 143' SIGTERM

python3 /opt/simulator/apps/walker/gait_controller.py &
GAIT_PID=$!

python3 /opt/simulator/apps/walker/walker_service.py &
CHILD_PID=$!
wait "$CHILD_PID"
