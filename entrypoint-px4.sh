#!/usr/bin/env bash
set -Eeuo pipefail

set +u
source /opt/ros/jazzy/setup.bash
source /opt/simulator/ros2_ws/install/setup.bash
source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
set -u

QGC_HOST="${QGC_HOST:-127.0.0.1}"
LOG_DIR="${LOG_DIR:-/var/log/oulu-simulation}"
PX4_CMD_FIFO="/tmp/px4_cmd_in"
mkdir -p "$LOG_DIR"

cd /opt/PX4-Autopilot
export PX4_GZ_STANDALONE=1
export PX4_GZ_MODEL_POSE="${PX4_GZ_MODEL_POSE:-5,20,30,0,0,0}"

GZ_WORLD_NAME="${GZ_WORLD:-Oulu_market_square}"
echo "Waiting for Gazebo to be ready..."
for i in $(seq 1 180); do
  if gz service -i -s "/world/${GZ_WORLD_NAME}/scene/info" >/dev/null 2>&1; then
    echo "Gazebo is ready."
    break
  fi
  sleep 1
done

# Insert MAVLink start command into PX4's rcS before boot_complete.
RCS_FILE="/opt/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/rcS"
MAVLINK_CMD="mavlink start -u 18571 -o 14550 -t ${QGC_HOST}"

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
else
    echo "WARNING: $RCS_FILE not found; MAVLink will not start automatically."
fi

# Create command FIFO for sending PX4 shell commands from outside the container
if [ ! -p "$PX4_CMD_FIFO" ]; then
    mkfifo -m 666 "$PX4_CMD_FIFO"
fi

# Start a Python TCP command relay that forwards received commands to the FIFO
cat > /tmp/px4_cmd_relay.py << 'PYEOF'
import socket
import threading
import os
import sys

fifo_path = '/tmp/px4_cmd_in'
if not os.path.exists(fifo_path):
    os.mkfifo(fifo_path, 0o666)

def write_to_fifo(data):
    try:
        with open(fifo_path, 'w') as f:
            f.write(data)
            f.flush()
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
server.bind(('0.0.0.0', 9999))
server.listen(5)
print(f"PX4 command relay listening on port 9999", flush=True)

while True:
    try:
        conn, addr = server.accept()
        threading.Thread(target=handle_client, args=(conn, addr), daemon=True).start()
    except Exception:
        break
PYEOF

# Start TCP relay in background
python3 /tmp/px4_cmd_relay.py &
RELAY_PID=$!

# Start PX4 with stdin from the command FIFO.
# Both PX4 (reader) and keepalive (writer) are backgrounded so the kernel
# can match them up on the FIFO without blocking the shell.
(
  exec 3>"$PX4_CMD_FIFO"
  while true; do sleep 3600; done
) &
KEEPALIVE_PID=$!

PX4_GZ_MODEL="${PX4_GZ_MODEL:-x500_mono_cam}"
env PX4_GZ_MODEL_POSE="$PX4_GZ_MODEL_POSE" make px4_sitl "gz_${PX4_GZ_MODEL}" \
  < "$PX4_CMD_FIFO" > "$LOG_DIR/px4.log" 2>&1 &
PX4_PID=$!
echo "PX4 started with PID $PX4_PID"

echo "QGC_HOST=$QGC_HOST"
echo "PX4 command relay listening on port 9999"

# Wait for PX4 to finish
wait $PX4_PID
