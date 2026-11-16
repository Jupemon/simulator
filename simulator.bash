_OULU_SIMULATOR_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

start_simulation() {
    "$_OULU_SIMULATOR_ROOT/start_simulation.sh" "$@"
}

stop_simulation() {
    "$_OULU_SIMULATOR_ROOT/stop_simulation.sh" "$@"
}
