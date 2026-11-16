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

LOG_DIR="${LOG_DIR:-/var/log/oulu-simulation}"
mkdir -p "$LOG_DIR"

# GAZEBO_GUI=true  -> show the Gazebo GUI window
# GAZEBO_GUI=false -> run headless (no GUI)
if [ "${GAZEBO_GUI:-false}" = "true" ]; then
  echo "Starting Gazebo with GUI..."
  exec ros2 launch gazebo_ros_actor_plugin sim.launch.py \
    world:=/opt/simulator/assets/oulu_city/oulu_terrain.sdf \
    headless:=False
else
  echo "Starting Gazebo headless..."
  exec ros2 launch gazebo_ros_actor_plugin sim.launch.py \
    world:=/opt/simulator/assets/oulu_city/oulu_terrain.sdf \
    headless:=True
fi
