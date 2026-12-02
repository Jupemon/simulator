#!/usr/bin/env bash
set -Eeuo pipefail

set +u
source /opt/ros/jazzy/setup.bash
source /opt/simulator/ros2_ws/install/setup.bash
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

export GZ_PARTITION="${GZ_PARTITION:-oulu-simulation}"
export GZ_SIM_RESOURCE_PATH="/opt/simulator/assets/oulu_city:$(ros2 pkg prefix --share gazebo_ros_actor_plugin)/config/moonwalk:$(ros2 pkg prefix --share gazebo_ros_actor_plugin)/config/skins:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$(ros2 pkg prefix gazebo_ros_actor_plugin)/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"

QGC_HOST="${QGC_HOST:-127.0.0.1}"
LOG_DIR="${LOG_DIR:-/var/log/oulu-simulation}"
mkdir -p "$LOG_DIR"

echo "Starting Gazebo headless..."
WORLD_SDF="${GZ_WORLD_SDF:-/opt/simulator/assets/Oulu_market_square/Oulu_market_square.world}"
if [ ! -f "$WORLD_SDF" ]; then
  echo "Gazebo world file not found: $WORLD_SDF" >&2
  exit 2
fi
ros2 launch gazebo_ros_actor_plugin sim.launch.py \
  world:="$WORLD_SDF" \
  headless:=True \
  > "$LOG_DIR/gazebo.log" 2>&1 &
GAZEBO_PID=$!

GZ_WORLD_NAME="${GZ_WORLD:-Oulu_market_square}"
echo "Waiting for Gazebo to be ready..."
for i in $(seq 1 180); do
  if gz service -i -s "/world/${GZ_WORLD_NAME}/scene/info" >/dev/null 2>&1; then
    echo "Gazebo is ready."
    break
  fi
  if ! kill -0 "$GAZEBO_PID" 2>/dev/null; then
    echo "Gazebo process exited unexpectedly."
    exit 1
  fi
  sleep 1
done

cd /opt/PX4-Autopilot
export PX4_GZ_STANDALONE=1
export PX4_GZ_MODEL_POSE="${PX4_GZ_MODEL_POSE:-5,20,30,0,0,0}"

# Insert the MAVLink start command into PX4's rcS startup script before boot_complete,
# so PX4 automatically starts the MAVLink link to QGC on boot.
# This replaces the old tmux send-keys approach.
RCS_FILE="/opt/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/rcS"
if [ -f "$RCS_FILE" ]; then
    # Insert before boot_complete so it runs during startup, not after
    if grep -q "^boot_complete" "$RCS_FILE"; then
        sed -i "/^boot_complete/i\mavlink start -u 18571 -o 14550 -t ${QGC_HOST}" "$RCS_FILE"
    else
        echo "mavlink start -u 18571 -o 14550 -t ${QGC_HOST}" >> "$RCS_FILE"
    fi
else
    echo "WARNING: $RCS_FILE not found; MAVLink will not start automatically."
fi

echo "Starting PX4..."

exec env PX4_GZ_MODEL_POSE="$PX4_GZ_MODEL_POSE" make px4_sitl gz_x500_mono_cam \
  > "$LOG_DIR/px4.log" 2>&1
