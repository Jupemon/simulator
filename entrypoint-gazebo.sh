#!/usr/bin/env bash
set -Eeuo pipefail

RUN_LOG_DIR="${LAST_SIM_RUN_LOG_DIR:-/var/log/last_sim_run_logs}"
mkdir -p "$RUN_LOG_DIR"
RUN_LOG_CLEAR_MARKER="/tmp/last_sim_run_logs_cleared"
if [ ! -e "$RUN_LOG_CLEAR_MARKER" ]; then
  find "$RUN_LOG_DIR" -mindepth 1 -maxdepth 1 -type f -delete
  : > "$RUN_LOG_CLEAR_MARKER"
fi
RUN_LOG_FILE="$RUN_LOG_DIR/gazebo.log"
: > "$RUN_LOG_FILE"
exec > >(tee -a "$RUN_LOG_FILE") 2>&1

set +u
source /opt/ros/jazzy/setup.bash
source /opt/simulator/ros2_ws/install/setup.bash
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

export GZ_PARTITION="${GZ_PARTITION:-oulu-simulation}"
export GZ_SIM_RESOURCE_PATH="/opt/simulator/assets/oulu_city:$(ros2 pkg prefix --share gazebo_ros_actor_plugin)/config/moonwalk:$(ros2 pkg prefix --share gazebo_ros_actor_plugin)/config/skins:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$(ros2 pkg prefix gazebo_ros_actor_plugin)/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"

LOG_DIR="${LOG_DIR:-/var/log/oulu-simulation}"
mkdir -p "$LOG_DIR"
WORLD_SDF="${GZ_WORLD_SDF:-/opt/simulator/assets/oulu_city/oulu_terrain.sdf}"
if [ ! -f "$WORLD_SDF" ]; then
  echo "Gazebo world file not found: $WORLD_SDF" >&2
  echo "Set GZ_WORLD_SDF to a path inside the container." >&2
  exit 2
fi

# GAZEBO_GUI=true  -> show the Gazebo GUI window
# GAZEBO_GUI=false -> run headless (no GUI)
if [ "${GAZEBO_GUI:-false}" = "true" ]; then
  echo "Starting Gazebo with GUI..."
  exec ros2 launch gazebo_ros_actor_plugin sim.launch.py \
    world:="$WORLD_SDF" \
    headless:=False
else
  echo "Starting Gazebo headless..."
  exec ros2 launch gazebo_ros_actor_plugin sim.launch.py \
    world:="$WORLD_SDF" \
    headless:=True
fi
