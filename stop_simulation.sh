#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly root

STOPPED_CONTAINERS=()

add_stopped_container() {
    local name="$1"
    [ -z "$name" ] && return 0
    local existing
    for existing in "${STOPPED_CONTAINERS[@]:-}"; do
        [ "$existing" = "$name" ] && return 0
    done
    STOPPED_CONTAINERS+=("$name")
}

# ---------------------------------------------------------------------------
# 1. Stop Docker Compose services (gazebo, drone-master, location-emitter, etc.)
# ---------------------------------------------------------------------------
if command -v docker >/dev/null 2>&1; then
    echo "Stopping Docker Compose services..."

    # Capture compose containers that are running before stopping them.
    while IFS= read -r name; do
        [ -z "$name" ] && continue
        add_stopped_container "$name"
    done < <(docker compose -f "$root/docker-compose.yml" ps --status running --format '{{.Name}}' 2>/dev/null || true)

    docker compose -f "$root/docker-compose.yml" stop 2>/dev/null || true
fi

# ---------------------------------------------------------------------------
# 2. Stop any drone containers spawned via the Docker API
#    (containers named like simulator-drone-<instance> or legacy oulu-*-drone-<instance>)
# ---------------------------------------------------------------------------
echo "Stopping drone containers spawned via API..."

# Collect running spawned drone containers by known naming patterns.
# Use `docker stop` only so containers remain available for log inspection.
DRONE_CONTAINERS="$(
    {
        docker ps --filter "name=simulator-drone-" --format "{{.Names}}" 2>/dev/null || true
        docker ps --filter "name=-drone-" --format "{{.Names}}" 2>/dev/null | grep '^oulu-' || true
    } | awk 'NF && !seen[$0]++'
)"

if [ -n "$DRONE_CONTAINERS" ]; then
    while IFS= read -r name; do
        [ -z "$name" ] && continue
        echo "  Stopping $name..."
        if docker stop "$name" >/dev/null 2>&1; then
            add_stopped_container "$name"
        else
            # If it was running when listed but stop failed/raced, still report intent.
            add_stopped_container "$name"
        fi
    done <<< "$DRONE_CONTAINERS"
fi

# ---------------------------------------------------------------------------
# 2b. Stop walker containers spawned via the Docker API
#     (containers named like simulator-walker-<instance>)
# ---------------------------------------------------------------------------
echo "Stopping walker containers spawned via API..."
WALKER_CONTAINERS="$(
    docker ps --filter "name=simulator-walker-" --format "{{.Names}}" 2>/dev/null | awk 'NF && !seen[$0]++'
)"

if [ -n "$WALKER_CONTAINERS" ]; then
    while IFS= read -r name; do
        [ -z "$name" ] && continue
        echo "  Stopping $name..."
        if docker stop "$name" >/dev/null 2>&1; then
            add_stopped_container "$name"
        else
            add_stopped_container "$name"
        fi
    done <<< "$WALKER_CONTAINERS"
fi

# ---------------------------------------------------------------------------
# 3. Stop Gazebo containers started by the terrain generator
#    (identified by the Docker label set by /start-gazebo-world)
# ---------------------------------------------------------------------------
echo "Stopping Gazebo terrain-world containers..."
TERRAIN_GAZEBO_CONTAINERS="$(docker ps \
    --filter "label=com.simulator.generated-world" \
    --format "{{.Names}}" 2>/dev/null || true)"

if [ -n "$TERRAIN_GAZEBO_CONTAINERS" ]; then
    while IFS= read -r name; do
        [ -z "$name" ] && continue
        echo "  Stopping $name..."
        if docker stop "$name" >/dev/null 2>&1; then
            add_stopped_container "$name"
        else
            # It may have exited after docker ps listed it.
            add_stopped_container "$name"
        fi
    done <<< "$TERRAIN_GAZEBO_CONTAINERS"
fi

# ---------------------------------------------------------------------------
# 3b. Stop any other Gazebo containers created/managed by simulator tools
#     (e.g. drone-master world selection or standalone simulator-gazebo containers)
# ---------------------------------------------------------------------------
echo "Stopping simulator Gazebo containers..."
GAZEBO_CONTAINERS="$(
    {
        docker ps --filter "name=simulator-gazebo" --format "{{.Names}}" 2>/dev/null || true
        docker ps --filter "label=com.simulator.managed-by" --format "{{.Names}}" 2>/dev/null || true
        docker ps --filter "label=com.simulator.world" --format "{{.Names}}" 2>/dev/null || true
    } | awk 'NF && !seen[$0]++'
)"

if [ -n "$GAZEBO_CONTAINERS" ]; then
    while IFS= read -r name; do
        [ -z "$name" ] && continue
        echo "  Stopping $name..."
        if docker stop "$name" >/dev/null 2>&1; then
            add_stopped_container "$name"
        else
            add_stopped_container "$name"
        fi
    done <<< "$GAZEBO_CONTAINERS"
fi

# ---------------------------------------------------------------------------
# 4. Kill any leftover terminal processes attached to container logs
# ---------------------------------------------------------------------------
echo "Cleaning up terminal processes..."
pkill -f "docker exec.*tail -f.*px4.log" 2>/dev/null || true
pkill -f "docker logs -f.*simulator-" 2>/dev/null || true
pkill -f "tmux attach.*simulator-" 2>/dev/null || true

# ---------------------------------------------------------------------------
# 5. Done
# ---------------------------------------------------------------------------
echo ""
echo "========================================================================"
echo "Simulation containers stopped."
echo "  Containers are preserved (not removed), so logs remain available."
echo "  Start again with: ./start_simulation.sh"
echo ""
echo "  Stopped containers:"
if [ "${#STOPPED_CONTAINERS[@]}" -eq 0 ]; then
    echo "    (none running at stop time)"
else
    for name in "${STOPPED_CONTAINERS[@]}"; do
        echo "    - $name"
    done
fi
echo ""
echo "  View stopped containers:"
echo "    docker ps -a --filter 'name=simulator-'"
echo "    docker ps -a --filter 'name=-drone-'"
echo "    docker ps -a --filter 'name=simulator-walker-'"
echo ""
echo "  View logs from stopped containers:"
echo "    docker logs <container-name>"
echo "    Example:  docker logs simulator-drone-master-1"
echo "    Example:  docker logs simulator-drone-0"
echo "    Example:  docker logs simulator-walker-0"
echo ""
echo "  Or view compose service logs:"
echo "    docker compose logs drone-master"
echo "    docker compose logs gazebo"
echo "========================================================================"
