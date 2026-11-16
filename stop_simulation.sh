#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly root

# ---------------------------------------------------------------------------
# 1. Stop Docker Compose services (gazebo, drone-master, location-emitter, etc.)
# ---------------------------------------------------------------------------
if command -v docker >/dev/null 2>&1; then
    echo "Stopping Docker Compose services..."
    docker compose -f "$root/docker-compose.yml" stop 2>/dev/null || true
fi

# ---------------------------------------------------------------------------
# 2. Stop any drone containers spawned via the Docker API
#    (containers named like simulator-drone-<instance> or legacy oulu-*-drone-<instance>)
# ---------------------------------------------------------------------------
echo "Stopping drone containers spawned via API..."

# Collect spawned drone containers by known naming patterns.
# Use `docker stop` only so containers remain available for log inspection.
DRONE_CONTAINERS="$(
    {
        docker ps -a --filter "name=simulator-drone-" --format "{{.Names}}" 2>/dev/null || true
        docker ps -a --filter "name=-drone-" --format "{{.Names}}" 2>/dev/null | grep '^oulu-' || true
    } | awk 'NF && !seen[$0]++'
)"

if [ -n "$DRONE_CONTAINERS" ]; then
    echo "$DRONE_CONTAINERS" | while read -r name; do
        [ -z "$name" ] && continue
        echo "  Stopping $name..."
        docker stop "$name" >/dev/null 2>&1 || true
    done
fi

# ---------------------------------------------------------------------------
# 3. Kill any leftover terminal processes attached to container logs
# ---------------------------------------------------------------------------
echo "Cleaning up terminal processes..."
pkill -f "docker exec.*tail -f.*px4.log" 2>/dev/null || true
pkill -f "docker logs -f.*simulator-" 2>/dev/null || true
pkill -f "tmux attach.*simulator-" 2>/dev/null || true

# ---------------------------------------------------------------------------
# 4. Done
# ---------------------------------------------------------------------------
echo ""
echo "========================================================================"
echo "Simulation containers stopped."
echo "  Containers are preserved (not removed), so logs remain available."
echo "  Start again with: ./start_simulation.sh"
echo ""
echo "  View stopped containers:"
echo "    docker ps -a --filter 'name=simulator-'"
echo "    docker ps -a --filter 'name=-drone-'"
echo ""
echo "  View logs from stopped containers:"
echo "    docker logs <container-name>"
echo "    Example:  docker logs simulator-drone-master-1"
echo "    Example:  docker logs simulator-drone-0"
echo ""
echo "  Or view compose service logs:"
echo "    docker compose logs drone-master"
echo "    docker compose logs gazebo"
echo "========================================================================"