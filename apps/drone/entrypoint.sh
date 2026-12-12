#!/usr/bin/env bash
set -Eeuo pipefail

RUN_LOG_DIR="${LAST_SIM_RUN_LOG_DIR:-/var/log/last_sim_run_logs}"
mkdir -p "$RUN_LOG_DIR"
RUN_LOG_FILE="$RUN_LOG_DIR/drone-${DRONE_NAME:-drone}.log"
: > "$RUN_LOG_FILE"
exec > >(tee -a "$RUN_LOG_FILE") 2>&1

set +u
source /opt/ros/jazzy/setup.bash
source /opt/simulator/ros2_ws/install/setup.bash
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

# ---------------------------------------------------------------------------
# Configuration from environment variables
# ---------------------------------------------------------------------------
DRONE_MODEL="${DRONE_MODEL:-x500_mono_cam}"
# PX4_GZ_MODEL_POSE is passed by drone-master with the correct spawn position
DRONE_POSE="${PX4_GZ_MODEL_POSE:-${DRONE_POSE:-5,20,30,0,0,0}}"
DRONE_INSTANCE="${DRONE_INSTANCE:-0}"
DRONE_GAZEBO_MODEL_NAME="${DRONE_GAZEBO_MODEL_NAME:-${DRONE_MODEL}_${DRONE_INSTANCE}}"
# MAV_SYS_ID uniquely identifies this drone on the MAVLink network.
# drone-master passes a unique value per spawned container; for docker-compose
# launches the user sets it in the environment block.  Falls back to instance+1.
MAV_SYS_ID="${MAV_SYS_ID:-$((DRONE_INSTANCE + 1))}"
QGC_HOST="${QGC_HOST:-127.0.0.1}"
VIDEO_INPUT_PORT="${VIDEO_INPUT_PORT:-5600}"
VIDEO_OUTPUT_PORT="${VIDEO_OUTPUT_PORT:-5600}"
TCP_COMMAND_PORT="${TCP_COMMAND_PORT:-9999}"
LOG_DIR="${LOG_DIR:-/var/log/oulu-simulation}"
DRONE_NAME="${DRONE_NAME:-drone}"

# LD_LIBRARY_PATH is needed for gz to find shared libraries
export LD_LIBRARY_PATH=/opt/ros/jazzy/opt/gz_sim_vendor/lib:/opt/ros/jazzy/opt/gz_transport_vendor/lib:/opt/ros/jazzy/opt/gz_msgs_vendor/lib:/opt/ros/jazzy/opt/gz_gui_vendor/lib:${LD_LIBRARY_PATH:-}

# Drone models that have an onboard camera and can stream video
CAMERA_MODELS=(
  x500_depth
  x500_flow
  x500_gimbal
  x500_mono_cam
  x500_mono_cam_down
  x500_vision
)

has_camera=false
for cam_model in "${CAMERA_MODELS[@]}"; do
  if [ "$DRONE_MODEL" = "$cam_model" ]; then
    has_camera=true
    break
  fi
done

mkdir -p "$LOG_DIR"
cd /opt/PX4-Autopilot
export PX4_GZ_STANDALONE=1
# PX4_GZ_MODEL_POSE is passed by drone-master with the correct spawn position.
# DRONE_POSE is kept as fallback for backward compatibility.
export PX4_GZ_MODEL_POSE="${PX4_GZ_MODEL_POSE:-$DRONE_POSE}"
# Ensure each PX4 instance spawns/attaches to a unique Gazebo model entity.
export PX4_GZ_MODEL="${PX4_GZ_MODEL:-$DRONE_MODEL}"
export PX4_GZ_MODEL_NAME="${PX4_GZ_MODEL_NAME:-$DRONE_GAZEBO_MODEL_NAME}"
export PX4_GZ_WORLD="${PX4_GZ_WORLD:-${GZ_WORLD:-Oulu_market_square}}"
echo "[$DRONE_NAME] PX4 Gazebo config: model=$PX4_GZ_MODEL model_name=$PX4_GZ_MODEL_NAME world=$PX4_GZ_WORLD instance=$DRONE_INSTANCE mav_sys_id=$MAV_SYS_ID pose=$PX4_GZ_MODEL_POSE"

# ---------------------------------------------------------------------------
# 1. Wait for Gazebo to be ready
# ---------------------------------------------------------------------------
echo "[$DRONE_NAME] Waiting for Gazebo to be ready..."
for i in $(seq 1 180); do
  if gz service -i -s "/world/${PX4_GZ_WORLD}/scene/info" >/dev/null 2>&1; then
    echo "[$DRONE_NAME] Gazebo is ready."
    break
  fi
  sleep 1
done

# ---------------------------------------------------------------------------
# 2. Insert MAVLink command into PX4's rcS and patch MAV_SYS_ID
# ---------------------------------------------------------------------------
RCS_FILE="/opt/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/rcS"

# Use environment variables for ports so multiple drone containers
# don't conflict on network_mode: host.
MAVLINK_LOCAL_PORT="${MAVLINK_LOCAL_PORT:-18571}"
MAVLINK_REMOTE_PORT="${MAVLINK_REMOTE_PORT:-14550}"
MAVLINK_CMD="mavlink start -u ${MAVLINK_LOCAL_PORT} -o ${MAVLINK_REMOTE_PORT} -t ${QGC_HOST}"

# Second MAVLink stream for drone-master (co-located on same host).
# Drone-master binds its receive port and also sends heartbeats to the
# command port so PX4 streams telemetry back alongside QGC.
DM_MAVLINK_LOCAL_PORT="${DM_MAVLINK_LOCAL_PORT:-$((18600 + DRONE_INSTANCE * 10))}"
DM_MAVLINK_REMOTE_PORT="${DM_MAVLINK_REMOTE_PORT:-$((14600 + DRONE_INSTANCE * 10))}"
DM_MAVLINK_CMD="mavlink start -u ${DM_MAVLINK_LOCAL_PORT} -o ${DM_MAVLINK_REMOTE_PORT} -t 127.0.0.1"

if [ -f "$RCS_FILE" ]; then
    if grep -qF "$MAVLINK_CMD" "$RCS_FILE"; then
        echo "MAVLink command already in rcS, skipping."
    elif grep -q "^boot_complete" "$RCS_FILE"; then
        sed -i "/^boot_complete/i\\${MAVLINK_CMD}" "$RCS_FILE"
        echo "Inserted MAVLink command into rcS."
    else
        echo "${MAVLINK_CMD}" >> "$RCS_FILE"
        echo "Appended MAVLink command to rcS."
    fi

    if grep -qF "$DM_MAVLINK_CMD" "$RCS_FILE"; then
        echo "Drone-master MAVLink command already in rcS, skipping."
    elif grep -q "^boot_complete" "$RCS_FILE"; then
        sed -i "/^boot_complete/i\\${DM_MAVLINK_CMD}" "$RCS_FILE"
        echo "Inserted drone-master MAVLink command into rcS."
    else
        echo "${DM_MAVLINK_CMD}" >> "$RCS_FILE"
        echo "Appended drone-master MAVLink command to rcS."
    fi

    # Patch rcS so MAV_SYS_ID honours the environment variable instead of
    # always using px4_instance+1 (which is 1 in every container).
    if grep -q 'param set MAV_SYS_ID' "$RCS_FILE"; then
        sed -i 's/param set MAV_SYS_ID .*/param set MAV_SYS_ID ${MAV_SYS_ID:-$((px4_instance+1))}/' "$RCS_FILE"
        echo "[$DRONE_NAME] Patched MAV_SYS_ID in rcS (MAV_SYS_ID=${MAV_SYS_ID})"
    fi
else
    echo "WARNING: $RCS_FILE not found; MAVLink will not start automatically."
fi

# ---------------------------------------------------------------------------
# PTY setup: FIFO for sending commands into PX4's PTY stdin
# ---------------------------------------------------------------------------
PTY_INPUT_FIFO="/tmp/px4_pty_input_${DRONE_NAME}"
rm -f "$PTY_INPUT_FIFO"
mkfifo -m 666 "$PTY_INPUT_FIFO"

# PTY output log for monitoring "ready for takeoff" and other shell output
PTY_OUTPUT_LOG="${LOG_DIR}/px4_pty_${DRONE_NAME}.log"
rm -f "$PTY_OUTPUT_LOG"

# ---------------------------------------------------------------------------
# 3. TCP command relay: receives TCP commands, writes them to the PTY input FIFO
# ---------------------------------------------------------------------------
cat > "/tmp/px4_cmd_relay_${DRONE_NAME}.py" << 'PYEOF'
import socket
import threading
import os
import sys

fifo_path = os.environ.get('PX4_PTY_INPUT_FIFO', '/tmp/px4_pty_input_drone')
tcp_port = int(os.environ.get('TCP_COMMAND_PORT', '9999'))

def write_to_fifo(data):
    try:
        # O_NONBLOCK so we don't block if no reader is attached yet
        fd = os.open(fifo_path, os.O_WRONLY | os.O_NONBLOCK)
        try:
            os.write(fd, data.encode('utf-8', errors='replace'))
        finally:
            os.close(fd)
    except Exception as e:
        print(f"FIFO write error: {e}", file=sys.stderr)

def handle_client(conn, addr):
    try:
        while True:
            data = conn.recv(4096)
            if not data:
                break
            write_to_fifo(data.decode('utf-8', errors='replace'))
    except Exception:
        pass
    finally:
        conn.close()

server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(('0.0.0.0', tcp_port))
server.listen(5)
print(f"PX4 command relay listening on port {tcp_port}", flush=True)

while True:
    try:
        conn, addr = server.accept()
        threading.Thread(target=handle_client, args=(conn, addr), daemon=True).start()
    except Exception:
        break
PYEOF

export PX4_PTY_INPUT_FIFO="$PTY_INPUT_FIFO"
export TCP_COMMAND_PORT
python3 "/tmp/px4_cmd_relay_${DRONE_NAME}.py" &
RELAY_PID=$!

# Keepalive writer: keeps the FIFO open for writing so the reader (script/PX4)
# never gets EOF on stdin.
(
  exec 3>"$PTY_INPUT_FIFO"
  while true; do sleep 3600; done
) &
KEEPALIVE_PID=$!

# ---------------------------------------------------------------------------
# 5. Start video_text_overlay app (only if the drone model has a camera)
# ---------------------------------------------------------------------------
VIDEO_PID=""
VIDEO_CONTROLS_PID=""
if [ "$has_camera" = true ]; then
  echo "[$DRONE_NAME] Model $DRONE_MODEL has camera; starting video_text_overlay (in=$VIDEO_INPUT_PORT -> ${QGC_HOST}:${VIDEO_OUTPUT_PORT})"
  OVERLAY_EXTRA_ARGS=()
  if [ -n "${VIDEO_EXTRA_OUTPUT_HOST:-}" ] && [ -n "${VIDEO_EXTRA_OUTPUT_PORT:-}" ]; then
    OVERLAY_EXTRA_ARGS+=(--extra-output-host "${VIDEO_EXTRA_OUTPUT_HOST}" --extra-output-port "${VIDEO_EXTRA_OUTPUT_PORT}")
  fi
  python3 /opt/simulator/apps/drone/video_text_overlay.py \
    --input-port "$VIDEO_INPUT_PORT" \
    --output-host "$QGC_HOST" \
    --output-port "$VIDEO_OUTPUT_PORT" \
    "${OVERLAY_EXTRA_ARGS[@]}" \
    --port-number "$VIDEO_OUTPUT_PORT" \
    --status-port $((VIDEO_INPUT_PORT + 1000)) \
    &
  VIDEO_PID=$!

  # Advertise the camera/video stream to QGC via MAVLink camera component.
  # Same MAV_SYS_ID as PX4, different component ID, so QGC associates the
  # stream with this drone.
  STREAM_NAME="${DRONE_GAZEBO_MODEL_NAME:-${DRONE_NAME}}"
  STREAM_URI="udp://0.0.0.0:${VIDEO_OUTPUT_PORT}"
  VIDEO_CONTROLS_EXTRA_ARGS=()
  if [ -n "${VIDEO_CONTROLS_EXTRA_HOST:-}" ] && [ -n "${VIDEO_CONTROLS_EXTRA_PORT:-}" ]; then
    VIDEO_CONTROLS_EXTRA_ARGS+=(--extra-host "${VIDEO_CONTROLS_EXTRA_HOST}" --extra-port "${VIDEO_CONTROLS_EXTRA_PORT}")
  fi
  echo "[$DRONE_NAME] Starting video_controls (sysid=${MAV_SYS_ID}, stream=${STREAM_NAME}, uri=${STREAM_URI}, extra=${VIDEO_CONTROLS_EXTRA_HOST:-none}:${VIDEO_CONTROLS_EXTRA_PORT:-none})"
  python3 /opt/simulator/apps/drone/video_controls.py \
    --sys-id "$MAV_SYS_ID" \
    --qgc-host "$QGC_HOST" \
    --qgc-port "${MAVLINK_REMOTE_PORT}" \
    --stream-name "$STREAM_NAME" \
    --stream-uri "$STREAM_URI" \
    --drone-id "$DRONE_NAME" \
    "${VIDEO_CONTROLS_EXTRA_ARGS[@]}" \
    &
  VIDEO_CONTROLS_PID=$!
else
  echo "[$DRONE_NAME] Model $DRONE_MODEL has no camera; skipping video_text_overlay and video_controls"
fi

# ---------------------------------------------------------------------------
# 6. Start crash_monitor app (optional)
# ---------------------------------------------------------------------------
CRASH_PID=""
CRASH_MONITOR_ENABLED="${CRASH_MONITOR_ENABLED:-true}"
if [ "$CRASH_MONITOR_ENABLED" = "true" ]; then
  echo "[$DRONE_NAME] Starting crash_monitor..."
  python3 /opt/simulator/apps/drone/crash_monitor.py \
    --model "$DRONE_MODEL" \
    --gazebo-model "$DRONE_GAZEBO_MODEL_NAME" \
    --pose "$DRONE_POSE" \
    --world "$PX4_GZ_WORLD" \
    --overlay-host "127.0.0.1" \
    --overlay-port $((VIDEO_INPUT_PORT + 1000)) \
    &
  CRASH_PID=$!
else
  echo "[$DRONE_NAME] Crash monitor disabled via CRASH_MONITOR_ENABLED=false"
fi

# ---------------------------------------------------------------------------
# 6b. Start flight-state snapshot monitor (optional)
# ---------------------------------------------------------------------------
FLIGHT_STATE_SNAPSHOT_PID=""
FLIGHT_STATE_SNAPSHOT_ENABLED="${FLIGHT_STATE_SNAPSHOT_ENABLED:-true}"
if [ "$FLIGHT_STATE_SNAPSHOT_ENABLED" = "true" ]; then
  SNAPSHOT_DEFAULT_PATH="/opt/simulator/drone_state/drone_state_snapshot.json"
  REENTRY_SNAPSHOT_DEFAULT_PATH="/opt/simulator/drone_state/${DRONE_NAME}/drone_state_reentry_snapshot.json"
  VIRTUAL_TARGET_DEFAULT_PATH="/opt/simulator/drone_state/${DRONE_NAME}/virtual_target.json"
  EXTRA_SNAPSHOT_ARGS=()
  if [ "${DESPAWN_ON_EXIT:-false}" = "true" ]; then
    EXTRA_SNAPSHOT_ARGS+=(--despawn-on-exit)
  fi
  echo "[$DRONE_NAME] Starting flight_state_snapshot monitor..."
  python3 /opt/simulator/apps/drone/flight_state_snapshot.py \
    --drone-id "$DRONE_NAME" \
    --gazebo-model "$DRONE_GAZEBO_MODEL_NAME" \
    --world-sdf "${GZ_WORLD_SDF:-}" \
    --world-id "$PX4_GZ_WORLD" \
    --origin-world-id "${DRONE_ORIGIN_WORLD_ID:-$PX4_GZ_WORLD}" \
    --snapshot-path "${DRONE_STATE_SNAPSHOT_PATH:-$SNAPSHOT_DEFAULT_PATH}" \
    --reentry-snapshot-path "${DRONE_REENTRY_SNAPSHOT_PATH:-$REENTRY_SNAPSHOT_DEFAULT_PATH}" \
    --virtual-target-file "${DRONE_VIRTUAL_TARGET_FILE:-$VIRTUAL_TARGET_DEFAULT_PATH}" \
    --pty-log "$PTY_OUTPUT_LOG" \
    --tcp-host "127.0.0.1" \
    --tcp-port "$TCP_COMMAND_PORT" \
    "${EXTRA_SNAPSHOT_ARGS[@]}" \
    &
  FLIGHT_STATE_SNAPSHOT_PID=$!
else
  echo "[$DRONE_NAME] Flight-state snapshot monitor disabled via FLIGHT_STATE_SNAPSHOT_ENABLED=false"
fi

# ---------------------------------------------------------------------------
# 4. Launch PX4 SITL inside a PTY (script command)
# ---------------------------------------------------------------------------
echo "[$DRONE_NAME] Starting PX4 SITL in PTY: gz_${DRONE_MODEL} at pose $DRONE_POSE"

script -q -c "env PX4_GZ_MODEL_POSE=\"${PX4_GZ_MODEL_POSE}\" PX4_GZ_MODEL=\"${PX4_GZ_MODEL}\" PX4_GZ_MODEL_NAME=\"${PX4_GZ_MODEL_NAME}\" PX4_GZ_WORLD=\"${PX4_GZ_WORLD}\" MAV_SYS_ID=\"${MAV_SYS_ID}\" make px4_sitl gz_${DRONE_MODEL}" /dev/null \
  < "$PTY_INPUT_FIFO" \
  > >(tee -a "$PTY_OUTPUT_LOG") 2>&1 &
PX4_PID=$!

# Wait for "PX4 ready for takeoff" in PTY output
READY=false
for i in $(seq 1 360); do
  if grep -qi "ready for takeoff" "$PTY_OUTPUT_LOG" 2>/dev/null; then
    READY=true
    echo "[$DRONE_NAME] PX4 ready for takeoff detected."
    break
  fi
  if ! kill -0 "$PX4_PID" 2>/dev/null; then
    echo "[$DRONE_NAME] PX4 process exited unexpectedly."
    break
  fi
  sleep 1
done

if [ "$READY" = false ]; then
  echo "[$DRONE_NAME] WARNING: PX4 did not reach 'ready for takeoff' within timeout."
else
  echo "[$DRONE_NAME] Applying PX4 params: NAV_RCL_ACT=7"
  printf 'param set NAV_RCL_ACT 7\n' > "$PTY_INPUT_FIFO" || true
  sleep 1

  # ---------------------------------------------------------------------------
  # Geofence is now uploaded over the MAVLink mission protocol by drone-master
  # via the per-drone telemetry client (MAV_MISSION_TYPE_FENCE), not through
  # obsolete GFENCE_* PX4 parameters (which no longer exist in PX4).
  # ---------------------------------------------------------------------------

  printf 'param save\n' > "$PTY_INPUT_FIFO" || true
fi

# ---------------------------------------------------------------------------
# Cleanup on termination: delete drone from Gazebo, kill all background procs
# ---------------------------------------------------------------------------
cleanup() {
    local exit_status=$?
    trap - EXIT SIGINT SIGTERM
    echo "[$DRONE_NAME] Exiting (status $exit_status); cleaning up..."
    export GZ_PARTITION="${GZ_PARTITION:-oulu-simulation}"
    local gz_bin="${GZ_BIN:-gz}"
    if command -v "$gz_bin" >/dev/null 2>&1; then
      local remove_request="type: 2, name: \"${DRONE_GAZEBO_MODEL_NAME}\""
      local remove_response
      if remove_response=$("$gz_bin" service \
        -s "/world/${PX4_GZ_WORLD}/remove" \
        --reqtype gz.msgs.Entity \
        --reptype gz.msgs.Boolean \
        --timeout 5000 \
        --req "$remove_request" 2>&1) && printf '%s' "$remove_response" | grep -Eqi 'data:[[:space:]]*true'; then
        echo "[$DRONE_NAME] Gazebo removed model ${DRONE_GAZEBO_MODEL_NAME}"
      else
        echo "[$DRONE_NAME] ERROR: Gazebo did not confirm removal of ${DRONE_GAZEBO_MODEL_NAME}: ${remove_response:-no response}"
      fi
    else
      echo "[$DRONE_NAME] gz CLI not found; could not remove Gazebo model ${DRONE_GAZEBO_MODEL_NAME}"
    fi

    if [ -n "${DRONE_MASTER_URL:-}" ]; then
      local dm_url="${DRONE_MASTER_URL%/}/api/drones/${DRONE_MODEL}/${DRONE_INSTANCE}?source=entrypoint"
      if curl -ksS --max-time 5 -X DELETE "$dm_url" >/dev/null 2>&1; then
        echo "[$DRONE_NAME] Deregistered from drone master"
      else
        echo "[$DRONE_NAME] WARNING: Failed to deregister from drone master at $dm_url"
      fi
    fi

    if [ -n "${FLIGHT_STATE_SNAPSHOT_PID:-}" ]; then
      kill "$FLIGHT_STATE_SNAPSHOT_PID" 2>/dev/null || true
    fi
    if [ -n "$CRASH_PID" ]; then
      kill "$CRASH_PID" 2>/dev/null || true
    fi
    kill ${RELAY_PID:-} ${KEEPALIVE_PID:-} ${PX4_PID:-} 2>/dev/null || true
    if [ -n "$VIDEO_PID" ]; then
      kill "$VIDEO_PID" 2>/dev/null || true
    fi
    if [ -n "$VIDEO_CONTROLS_PID" ]; then
      kill "$VIDEO_CONTROLS_PID" 2>/dev/null || true
    fi

    rm -f "$PTY_INPUT_FIFO" 2>/dev/null || true

    echo "[$DRONE_NAME] Cleanup complete."
    exit "$exit_status"
}

trap cleanup EXIT
trap 'exit 130' SIGINT
trap 'exit 143' SIGTERM

# Wait for PX4 to finish
wait $PX4_PID
