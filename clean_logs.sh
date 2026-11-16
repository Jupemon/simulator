#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly root

log_dir="$root/logs"

if [ ! -d "$log_dir" ]; then
  echo "No logs directory at $log_dir — nothing to delete."
  exit 0
fi

# Stop containers first so they don't write while we're deleting
if docker compose -f "$root/docker-compose.yml" ps -q 2>/dev/null | grep -q .; then
  echo "Stopping containers so logs can be deleted safely..."
  docker compose -f "$root/docker-compose.yml" stop 2>/dev/null || true
fi

# Delete the entire logs directory
rm -rf "$log_dir"
echo "Deleted $log_dir"

echo "Done. The logs/ directory will be recreated on next ./start_simulation.sh."
