# Oulu PX4/Gazebo simulator

This folder packages the programs launched by `start_simulation`: PX4 SITL,
Gazebo Harmonic, the ROS 2 actor plugin/bridge, the location-emitter dashboard,
the MAVSDK monitor, the camera overlay, and the map tile provider. Gazebo runs
headlessly in one Docker container. The Oulu world and its mesh are included.

## Demo

Development process (video): [https://youtu.be/DU8JAKvToTw](https://youtu.be/DU8JAKvToTw)

## Run

Install Docker, then run `start_simulation` in a new Bash shell after sourcing
`~/.bashrc`, or run `./start_simulation.sh` from this folder. To enable the
same commands on another computer, add `source /path/to/simulator/simulator.bash`
to that user's `.bashrc`. The first run
downloads the pinned PX4 revision and builds PX4 and the ROS plugin; it needs
internet access, several GB of free disk space, and can take a while. Later
runs reuse the image. Use `./build_simulation.sh` to rebuild it after changing
the packaged sources.

Open `http://localhost:8080` for the dashboard. On interactive startup, the
launcher asks whether QGroundControl is on the simulation computer. Answer
`y` to send MAVLink and video to that computer, or `n` and enter the other
computer's IP/hostname (default: `192.168.1.205`). For a non-interactive run,
set `QGC_HOST` to the desired target; it defaults to `127.0.0.1` (localhost, the same computer running the simulation).

```bash
QGC_HOST=192.168.1.20 start_simulation
```

The attached terminal is the simulation's tmux session. Use `Ctrl-b d` to
detach; reconnect with `docker exec -it oulu-simulator tmux attach-session -t
oulu_px4_container`. Stop it with `stop_simulation`. Console logs are saved
in the `logs/` folder beside the launcher scripts.

### Default Gazebo world

The simulator includes **Oulu_market_square** as its default Gazebo world. A
fresh clone can be started without any `.env` world configuration.

Built-in defaults:

- `GZ_WORLD=Oulu_market_square`
- `GZ_WORLD_SDF=/opt/simulator/assets/Oulu_market_square/Oulu_market_square.world`

For advanced or scenario-specific setups, these values can be overridden through
Docker Compose environment configuration (for example, a scenario-specific
Compose file) without modifying the shared configuration. If you override them,
`GZ_WORLD` must match the `<world name="...">` in the selected SDF, and
`GZ_WORLD_SDF` must point to that SDF inside the container. Recreate any
already-running drone containers so they receive the matching world name.

Web services use HTTPS when both `SSL_KEY_PATH` and `SSL_CERT_PATH` are set to
readable certificate and key files inside the container. If either variable is
empty, or the configured files cannot be read, the services fall back to HTTP
and log a warning. For local HTTPS, place certificate files in `./certs/` (the
directory is mounted read-only at `/opt/simulator/certs` when present) and set
`SSL_KEY_PATH` and `SSL_CERT_PATH` to the corresponding container paths. Do not
commit certificate or key files to Git.

## Map tile provider

The simulator runs a `tile-provider` container that acts as a middleware between
QGroundControl and the Google Maps tile service. QGroundControl is pointed at
the local tile provider instead of Google, and the provider fetches tiles from
Google and caches them on disk.

- Tile provider: `http://localhost:8082` (health check: `http://localhost:8082/health`)

After starting the simulation, configure QGroundControl's custom map tile
provider to use the middleware, for example:

```
http://localhost:8082/vt/lyrs=m&x={x}&y={y}&z={z}
```

Satellite imagery is served with:

```
http://localhost:8082/vt/lyrs=s&x={x}&y={y}&z={z}
```

Replace `localhost` with the simulation computer's LAN IP to reach the tile
provider from a QGroundControl instance running on another machine, e.g.
`http://192.168.1.205:8082/vt/lyrs=m&x={x}&y={y}&z={z}`.

Tiles are cached on disk under the `cache/` folder (one week by default; override
with `TILE_CACHE_TTL_MS`) and refreshed automatically.

The tile provider does not serve black placeholder tiles. When QGroundControl
requests a map tile, the request is held open until the tile becomes
"discoverable" (at or more zoomed in than `BASE_ZOOM`, default `15`). A tile is
discoverable when the tracked drone’s GPS position is within that tile’s
boundaries, or when the sibling-quad rule is satisfied: tiles form 2x2 sibling
groups under the same parent tile, and once at least 2 of the 4 sibling tiles at a
given zoom level have been provided/discovered, the remaining siblings in that
quad can be provided instantly when requested. The provider tracks all tiles it
has provided to QGroundControl. Once discoverable, the request is resolved and the
real tile is fetched from Google (or served from cache) and returned; otherwise it
remains pending. `GET /health` reports `trackedDrones`, current drone GPS
positions, `pendingTileRequests`, and `discoveredTiles`.

Drone positions are tracked by subscribing to Gazebo navsat sensor topics inside
the tile-provider container, for example:
`/world/Oulu_market_square/model/x500_mono_cam_0/link/base_link/sensor/navsat_sensor/navsat`
(latitude/longitude are read directly from `gz topic -e`). The provider
periodically discovers drone navsat topics in the configured `GZ_WORLD`
(discovery interval `DRONE_DISCOVERY_MS`). Ensure the tile-provider has access to
the Gazebo transport/partition (same `GZ_PARTITION` as the simulation).

The dashboard has no authentication and can create/delete simulated drones.
Expose it only to a trusted network; do not forward its port from your router.
