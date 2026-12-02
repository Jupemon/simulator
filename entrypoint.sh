#!/usr/bin/env bash
set -Eeuo pipefail

readonly session="${OULU_SIMULATION_SESSION:-oulu_px4_container}"
readonly px4_root="${PX4_DIR:-/opt/PX4-Autopilot}"
readonly simulator_dir="${SIMULATOR_DIR:-/opt/simulator}"
readonly world_file="${GZ_WORLD_SDF:-$simulator_dir/assets/Oulu_market_square/Oulu_market_square.world}"
readonly gz_world="${GZ_WORLD:-Oulu_market_square}"
readonly log_dir=/var/log/oulu-simulation
readonly ros_setup=/opt/ros/jazzy/setup.bash
readonly workspace_setup="$simulator_dir/ros2_ws/install/setup.bash"
readonly gz_setup="$px4_root/build/px4_sitl_default/rootfs/gz_env.sh"
readonly actor_share="$simulator_dir/ros2_ws/install/share/gazebo_ros_actor_plugin"
readonly qgc_host="${QGC_HOST:-127.0.0.1}"

[[ "$session" =~ ^[A-Za-z0-9_-]+$ ]] || {
    echo "OULU_SIMULATION_SESSION may contain only letters, numbers, underscores, and hyphens."
    exit 2
}
[[ "$qgc_host" =~ ^[A-Za-z0-9.-]+$ ]] || {
    echo "QGC_HOST must be an IPv4 address or DNS hostname."
    exit 2
}

mkdir -p "$log_dir"
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /opt/simulator/ros2_ws/install/setup.bash
# shellcheck disable=SC1091
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u
export GZ_PARTITION="${GZ_PARTITION:-oulu-simulation}"
export GZ_SIM_RESOURCE_PATH="$simulator_dir/assets/oulu_city:$actor_share/config/moonwalk:$actor_share/config/skins:${GZ_SIM_RESOURCE_PATH:-}"

tmux has-session -t "$session" 2>/dev/null && {
    echo "tmux session $session already exists."
    exit 1
}

tmux_shell_command() {
    printf 'bash --noprofile --norc -lc %q' "$1"
}

pipe_window() {
    local name=$1 pipe_command
    printf -v pipe_command 'cat >> %q' "$log_dir/$name.log"
    tmux pipe-pane -o -t "$session:$name.0" "$pipe_command"
}

start_window() {
    local name=$1 directory=$2 script=$3
    tmux new-window -d -t "$session" -n "$name" -c "$directory" sleep infinity
    tmux set-window-option -t "$session:$name" remain-on-exit on
    pipe_window "$name"
    tmux respawn-pane -k -c "$directory" -t "$session:$name.0" \
        "$(tmux_shell_command "$script")"
}

wait_for_gazebo() {
    local attempt
    echo "Waiting for Gazebo world..."
    for ((attempt = 0; attempt < 180; attempt++)); do
        if gz service -i -s "/world/${gz_world}/scene/info" 2>/dev/null | grep -q "Service providers"; then
            return 0
        fi
        sleep 1
    done
    echo "Gazebo did not become ready; inspect tmux window gazebo."
    return 1
}

wait_for_location_emitter() {
    local attempt health_url=http://127.0.0.1:8080/health
    if [ -n "${SSL_KEY_PATH:-}" ] && [ -n "${SSL_CERT_PATH:-}" ] \
        && [ -r "${SSL_KEY_PATH}" ] && [ -r "${SSL_CERT_PATH}" ]; then
        health_url=https://127.0.0.1:8080/health
    fi
    echo "Waiting for location emitter..."
    for ((attempt = 0; attempt < 120; attempt++)); do
        if curl --silent --fail --insecure "$health_url" >/dev/null; then
            return 0
        fi
        sleep 0.5
    done
    echo "Location emitter did not become ready; inspect tmux window location-emitter."
    return 1
}

wait_for_px4() {
    local attempt pane
    echo "Waiting for PX4 shell..."
    for ((attempt = 0; attempt < 600; attempt++)); do
        pane="$(tmux capture-pane -p -t "$session:0.0" -S -30 2>/dev/null)" || break
        case "$pane" in
            *"pxh>"*) return 0 ;;
        esac
        sleep 0.5
    done
    echo "PX4 did not reach its shell prompt; inspect tmux window px4."
    return 1
}

wait_for_camera_overlay() {
    local attempt code
    echo "Waiting for camera overlay..."
    for ((attempt = 0; attempt < 40; attempt++)); do
        code="$(curl --silent --output /dev/null --write-out '%{http_code}' \
            --request POST --header 'Content-Type: application/json' \
            --data '{"text":""}' http://127.0.0.1:8762/status 2>/dev/null || true)"
        if [ "$code" = 204 ]; then
            return 0
        fi
        sleep 0.25
    done
    echo "Camera overlay did not become ready; inspect tmux window camera-overlay."
    return 1
}

cleanup() {
    tmux kill-session -t "$session" 2>/dev/null || true
}

trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

tmux new-session -d -s "$session" -n px4 -c "$px4_root" sleep infinity
tmux set-window-option -t "$session:px4" remain-on-exit on
pipe_window px4

printf -v px4_inner 'source %q && exec env PX4_GZ_STANDALONE=1 PX4_GZ_MODEL_POSE=5,20,30,0,0,0 PX4_VIDEO_HOST_IP=127.0.0.1 make px4_sitl gz_x500_mono_cam' "$gz_setup"
printf -v px4_script 'cd %q && source %q && exec setsid --fork --wait bash -lc %q' "$px4_root" "$gz_setup" "$px4_inner"
tmux respawn-pane -k -c "$px4_root" -t "$session:0.0" \
    "$(tmux_shell_command "$px4_script")"

printf -v world_script "source %q && source %q && source %q && export GZ_PARTITION=%q && export GZ_SIM_RESOURCE_PATH=%q:%q:%q:\${GZ_SIM_RESOURCE_PATH:-} && exec ros2 launch gazebo_ros_actor_plugin sim.launch.py world:=%q headless:=True" \
    "$ros_setup" "$workspace_setup" "$gz_setup" "$GZ_PARTITION" \
    "$simulator_dir/assets/oulu_city" \
    "$actor_share/config/moonwalk" \
    "$actor_share/config/skins" \
    "$world_file"
start_window gazebo "$px4_root" "$world_script"

qgc_command="mavlink start -u 18571 -o 14550 -t $qgc_host"
printf -v location_script 'cd %q && source %q && source %q && source %q && exec env VIDEO_ENABLED=false VIDEO_FORWARD_TARGETS=%q PX4_MAVLINK_COMMAND=%q PX4_TMUX_SESSION=%q PX4_DIR=%q PX4_GZ_ENV=%q node server.js' \
    "$simulator_dir/apps/location-emitter" "$ros_setup" "$workspace_setup" "$gz_setup" \
    "$qgc_host:5600" "$qgc_command" "$session" "$px4_root" "$gz_setup"
start_window location-emitter "$simulator_dir/apps/location-emitter" "$location_script"

wait_for_location_emitter
wait_for_gazebo
wait_for_px4
tmux send-keys -t "$session:0.0" -l "$qgc_command"
tmux send-keys -t "$session:0.0" Enter

printf -v camera_script 'cd %q && exec /usr/bin/python3 videooverlay.py --output-host %q --output-port 5601' \
    "$simulator_dir/apps/camera-overlay" "$qgc_host"
start_window camera-overlay "$simulator_dir/apps/camera-overlay" "$camera_script"
wait_for_camera_overlay

printf -v monitor_script 'cd %q && source %q && source %q && source %q && exec %q gm_app.py --model x500_mono_cam_0 --world %q --mavlink udpin://0.0.0.0:14550 --actor walker --world-sdf %q --px4-tmux-session %q --heartbeat-timeout 120' \
    "$simulator_dir/apps/monitor" "$ros_setup" "$workspace_setup" "$gz_setup" \
    "$simulator_dir/apps/monitor/.venv/bin/python" "$gz_world" "$world_file" "$session"
start_window monitor "$simulator_dir/apps/monitor" "$monitor_script"

tmux select-window -t "$session:0"
echo "Simulation is running in Docker tmux session $session."
protocol=http
if [ -n "${SSL_KEY_PATH:-}" ] && [ -n "${SSL_CERT_PATH:-}" ] \
    && [ -r "${SSL_KEY_PATH}" ] && [ -r "${SSL_CERT_PATH}" ]; then
    protocol=https
fi
echo "Web dashboard: $protocol://localhost:8080"
echo "QGroundControl target: $qgc_host"
echo "Logs: $log_dir"

while :; do
    sleep 3600 &
    wait "$!"
done
