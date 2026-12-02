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
# Make the PX4 GstCameraSystem Gazebo plugin discoverable so it can stream
# the onboard camera as RTP/H.264 over UDP (consumed by the drone container's
# video_text_overlay on port 5600).
export GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins:$(ros2 pkg prefix gazebo_ros_actor_plugin)/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"

LOG_DIR="${LOG_DIR:-/var/log/oulu-simulation}"
mkdir -p "$LOG_DIR"
WORLD_SDF="${GZ_WORLD_SDF:-/opt/simulator/assets/Oulu_market_square/Oulu_market_square.world}"
if [ ! -f "$WORLD_SDF" ]; then
  echo "Gazebo world file not found: $WORLD_SDF" >&2
  echo "Set GZ_WORLD_SDF to a path inside the container." >&2
  exit 2
fi

# ---------------------------------------------------------------------------
# Inject the GstCameraSystem Gazebo plugin into whatever world SDF is loaded,
# so the onboard camera is streamed as RTP/H.264 over UDP to port 5600
# (consumed by the drone container's video_text_overlay.py).
# Works for every world under assets/ without modifying the read-only assets.
# ---------------------------------------------------------------------------
WORLD_DIR="$(dirname "$WORLD_SDF")"
INJECTED_WORLD="/tmp/injected_gazebo_world.sdf"
cp "$WORLD_SDF" "$INJECTED_WORLD"
python3 - "$INJECTED_WORLD" << 'PYEOF'
import sys

path = sys.argv[1]
plugin_block = '''
        <!-- Plugin for streaming the onboard camera as RTP/H.264 over UDP.
             Streams to 127.0.0.1:5600, received by the drone container's
             video_text_overlay.py (all containers share host networking). -->
        <plugin
                filename="libGstCameraSystem.so"
                name="custom::GstCameraSystem">
            <udpHost>127.0.0.1</udpHost>
            <udpPort>5600</udpPort>
        </plugin>
'''

with open(path, "r") as f:
    content = f.read()

if 'name="custom::GstCameraSystem"' in content:
    print("GstCameraSystem already present in world, skipping injection.")
else:
    # Insert before the first <light tag (after all system plugins, before scene content).
    marker = "<light"
    idx = content.find(marker)
    if idx == -1:
        # Fallback: append before </world>
        marker = "</world>"
        idx = content.rfind(marker)
    if idx != -1:
        content = content[:idx] + plugin_block + content[idx:]
        with open(path, "w") as f:
            f.write(content)
        print("Injected GstCameraSystem plugin into world SDF.")
    else:
        print("WARNING: Could not find insertion point in world SDF; video may not stream.", file=sys.stderr)
PYEOF

# Ensure Gazebo can resolve relative asset paths (meshes etc.) referenced by
# the original world file, now that we're loading a copy from /tmp.
export GZ_SIM_RESOURCE_PATH="${WORLD_DIR}:${GZ_SIM_RESOURCE_PATH:-}"
export WORLD_SDF="$INJECTED_WORLD"
echo "Gazebo world: $WORLD_SDF"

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
