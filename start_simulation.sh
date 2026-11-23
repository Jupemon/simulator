#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly root

command -v docker >/dev/null || {
    echo "Docker is not installed or not on PATH."
    exit 1
}
docker info >/dev/null 2>&1 || {
    echo "Cannot access the Docker daemon. Start it and ensure your user can access its socket."
    exit 1
}

if ! docker compose version >/dev/null 2>&1; then
    echo "Docker Compose is not available."
    exit 1
fi

mkdir -p "$root/logs"
LAST_SIM_RUN_LOG_HOST_DIR="$root/last_sim_run_logs"
export LAST_SIM_RUN_LOG_HOST_DIR
mkdir -p "$LAST_SIM_RUN_LOG_HOST_DIR"
find "$LAST_SIM_RUN_LOG_HOST_DIR" -mindepth 1 -maxdepth 1 -type f -delete

# Grant Docker containers access to the local X11 display so Gazebo GUI can open a window.
if command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

TERMINAL_PIDS_FILE="$root/.terminal-pids"
: > "$TERMINAL_PIDS_FILE"

echo "Building and starting simulation with Docker Compose..."
echo "  QGC_HOST: ${QGC_HOST:-192.168.1.116}"

docker compose -f "$root/docker-compose.yml" --env-file "$root/.env" up --build -d

# Source .env so SHOW_TERMINALS is available as a shell variable
if [ -f "$root/.env" ]; then
  # shellcheck disable=SC1091
  set +u
  source "$root/.env"
  set -u
fi

# Wait until a container is actually running (status contains "Up")
wait_for_container() {
  local svc="$1"
  local container=""
  for i in $(seq 1 30); do
    container="$(docker compose -f "$root/docker-compose.yml" ps -q "$svc" 2>/dev/null | head -n1)"
    if [ -n "$container" ]; then
      local status
      status="$(docker compose -f "$root/docker-compose.yml" ps --format "{{.Status}}" "$svc" 2>/dev/null | head -n1)"
      if echo "$status" | grep -q "Up"; then
        echo "$container"
        return 0
      fi
    fi
    sleep 1
  done
  echo ""
  return 1
}

# Open interactive container terminals if SHOW_TERMINALS=TRUE
# Uses `docker attach` so you see the program output (Gazebo, PX4, etc.)
open_terminal_for_service() {
  local svc="$1"
  local container
  container="$(wait_for_container "$svc")"
  if [ -z "$container" ]; then
    echo "  Container for '$svc' not running, skipping terminal."
    return
  fi

  # Choose the best way to view each container's output:
  # - PX4 writes to a log file inside the container, so tail that file.
  # - Everything else: `docker logs -f` reliably shows stdout/stderr from the
  #   container's entrypoint (Node.js, Python, etc.) without attach timing issues.
  local attach_cmd
  if [ "$svc" = "px4" ]; then
    attach_cmd="docker exec -it '$container' tail -f /var/log/oulu-simulation/px4.log"
  else
    attach_cmd="docker logs -f '$container'"
  fi

  local term_cmd=""
  if command -v gnome-terminal >/dev/null 2>&1; then
    term_cmd="gnome-terminal --title='$svc' -- bash -c '$attach_cmd; exec bash'"
  elif command -v xterm >/dev/null 2>&1; then
    term_cmd="xterm -title '$svc' -e '$attach_cmd'"
  elif command -v konsole >/dev/null 2>&1; then
    term_cmd="konsole --title '$svc' -e '$attach_cmd'"
  else
    echo "  No supported terminal emulator (gnome-terminal, xterm, konsole) found; skipping terminal for '$svc'."
    return
  fi

  # Launch in background and record PID + service name so stop_simulation.sh can close it.
  eval "$term_cmd" &
  echo "$! $svc" >> "$TERMINAL_PIDS_FILE"
}

if [ "${SHOW_TERMINALS:-FALSE}" = "TRUE" ]; then
  echo ""
  echo "SHOW_TERMINALS=TRUE — opening container terminals..."
  for svc in gazebo px4 tile-provider drone-master camera-overlay monitor; do
    open_terminal_for_service "$svc"
  done
  echo "  Terminals launched for: gazebo, px4, tile-provider, drone-master, camera-overlay, monitor"
fi

echo ""
echo "Simulation started."
echo "  Web dashboard: http://localhost:8080"
echo "  Drone Master:  http://localhost:8081"
echo "  Tile Provider: http://localhost:8082"
echo "  QGC target: ${QGC_HOST:-192.168.1.116}"
echo "  View logs: docker compose -f $root/docker-compose.yml logs -f"
echo "  Stop: ./stop_simulation.sh"
