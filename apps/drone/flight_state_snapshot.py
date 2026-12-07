#!/usr/bin/env python3
"""Monitor drone position and save a PX4 flight-state snapshot on boundary exit.

The utility watches the drone's Gazebo world pose, converts it to geographic
coordinates using the active world's georeference, and detects when the drone
leaves the configured simulation boundary (preferably a geographic polygon from
Drone Master's world_footprint.geojson). On an inside->outside transition it
collects PX4 uORB telemetry through the existing PX4 shell command relay and
writes a JSON snapshot atomically.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import re
import socket
import subprocess
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

LOG = logging.getLogger("flight_state_snapshot")

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07|\r")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-id", default=os.environ.get("DRONE_NAME", "drone"))
    parser.add_argument("--gazebo-model", default=os.environ.get("DRONE_GAZEBO_MODEL_NAME") or os.environ.get("PX4_GZ_MODEL_NAME"))
    parser.add_argument("--world-sdf", default=os.environ.get("GZ_WORLD_SDF", ""))
    parser.add_argument("--world-id", default=os.environ.get("GZ_WORLD", ""))
    parser.add_argument("--origin-world-id", default=os.environ.get("DRONE_ORIGIN_WORLD_ID") or os.environ.get("GZ_WORLD", ""))
    parser.add_argument("--footprint-json", default=os.environ.get("GZ_WORLD_FOOTPRINT_JSON", ""))
    parser.add_argument("--snapshot-path", default=os.environ.get("DRONE_STATE_SNAPSHOT_PATH")
                        or os.environ.get("SNAPSHOT_PATH")
                        or "")
    parser.add_argument("--snapshot-dir", default=os.environ.get("DRONE_STATE_DIR", "/opt/simulator/drone_state"))
    parser.add_argument("--pty-log", default=os.environ.get("PX4_PTY_LOG", ""))
    parser.add_argument("--tcp-host", default=os.environ.get("PX4_CMD_HOST", "127.0.0.1"))
    parser.add_argument("--tcp-port", type=int, default=int(os.environ.get("TCP_COMMAND_PORT", "9999")))
    parser.add_argument("--poll-interval", type=float, default=float(os.environ.get("SNAPSHOT_POLL_INTERVAL_SECONDS", "1.0")))
    parser.add_argument("--command-timeout", type=float, default=float(os.environ.get("PX4_COMMAND_TIMEOUT_SECONDS", "3.0")))
    parser.add_argument("--snapshot-retry-seconds", type=float, default=float(os.environ.get("SNAPSHOT_RETRY_SECONDS", "15.0")))
    parser.add_argument("--stale-after-seconds", type=float, default=float(os.environ.get("SNAPSHOT_STALE_AFTER_SECONDS", "5.0")))
    parser.add_argument("--log-level", default=os.environ.get("SNAPSHOT_LOG_LEVEL", "INFO"))
    parser.add_argument("--despawn-on-exit", action="store_true", default=os.environ.get("DESPAWN_ON_EXIT", "false").lower() == "true")
    parser.add_argument("--reentry-snapshot-path", default=os.environ.get("DRONE_REENTRY_SNAPSHOT_PATH", ""))
    parser.add_argument("--virtual-target-file", default=os.environ.get("DRONE_VIRTUAL_TARGET_FILE", ""))
    parser.add_argument("--virtual-speed-mps", type=float, default=float(os.environ.get("DRONE_VIRTUAL_SPEED_MPS", "10")))
    return parser.parse_args()


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _float(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return number


def _strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text).replace("\x00", "")


def xml_value(xml: str, tag: str) -> str | None:
    match = re.search(rf"<{re.escape(tag)}>([\s\S]*?)</{re.escape(tag)}>", xml, re.IGNORECASE)
    return match.group(1).strip() if match else None


def load_georef(world_sdf: str) -> dict[str, Any] | None:
    env_lat = _float(os.environ.get("MAP_ORIGIN_LAT"))
    env_lon = _float(os.environ.get("MAP_ORIGIN_LON"))
    if env_lat is not None and env_lon is not None:
        return {
            "origin_lat": env_lat,
            "origin_lon": env_lon,
            "elevation": _float(os.environ.get("MAP_ELEVATION")) or 0.0,
            "heading_deg": _float(os.environ.get("MAP_HEADING")) or 0.0,
            "source": "env",
        }

    if not world_sdf:
        return None
    path = Path(world_sdf)
    if not path.is_file():
        return None
    sdf = path.read_text(encoding="utf-8", errors="replace")
    spherical = re.search(r"<spherical_coordinates>([\s\S]*?)</spherical_coordinates>", sdf, re.IGNORECASE)
    if not spherical:
        return None
    block = spherical.group(1)
    lat = _float(xml_value(block, "latitude_deg"))
    lon = _float(xml_value(block, "longitude_deg"))
    if lat is None or lon is None:
        return None
    return {
        "origin_lat": lat,
        "origin_lon": lon,
        "elevation": _float(xml_value(block, "elevation")) or 0.0,
        "heading_deg": _float(xml_value(block, "heading_deg")) or 0.0,
        "source": str(path),
    }


def compute_georef(georef: dict[str, Any]) -> dict[str, Any] | None:
    if not georef:
        return None
    lat = georef.get("origin_lat")
    lon = georef.get("origin_lon")
    if lat is None or lon is None:
        return None
    lat_rad = math.radians(float(lat))
    sin_lat = math.sin(lat_rad)
    eccentricity_squared = 6.69437999014e-3
    denominator = math.sqrt(1 - eccentricity_squared * sin_lat * sin_lat)
    prime_vertical = 6378137 / denominator
    meridional = 6378137 * (1 - eccentricity_squared) / (denominator ** 3)
    return {
        **georef,
        "lat_rad": lat_rad,
        "prime_vertical": prime_vertical,
        "meridional": meridional,
    }


def gazebo_to_gps(georef: dict[str, Any] | None, x: float, y: float) -> dict[str, float] | None:
    if not georef:
        return None
    origin_lat = _float(georef.get("origin_lat"))
    origin_lon = _float(georef.get("origin_lon"))
    lat_rad = _float(georef.get("lat_rad"))
    prime_vertical = _float(georef.get("prime_vertical"))
    meridional = _float(georef.get("meridional"))
    elevation = _float(georef.get("elevation")) or 0.0
    heading = math.radians(_float(georef.get("heading_deg")) or 0.0)
    if None in (origin_lat, origin_lon, lat_rad, prime_vertical, meridional):
        return None
    east = x * math.cos(heading) - y * math.sin(heading)
    north = x * math.sin(heading) + y * math.cos(heading)
    lat = origin_lat + north / (meridional + elevation) * 180.0 / math.pi
    lon = origin_lon + east / ((prime_vertical + elevation) * math.cos(lat_rad)) * 180.0 / math.pi
    return {"latitude": lat, "longitude": lon}


def _normalize_lon_lat(point: Any) -> list[float] | None:
    if not isinstance(point, (list, tuple)) or len(point) < 2:
        return None
    lon = _float(point[0])
    lat = _float(point[1])
    if lon is None or lat is None:
        return None
    if abs(lat) > 90 or abs(lon) > 180:
        return None
    return [lon, lat]


def _extract_polygon_rings(geometry: Any) -> list[list[list[float]]]:
    if not isinstance(geometry, dict):
        return []
    gtype = geometry.get("type")
    coords = geometry.get("coordinates")
    if gtype == "Feature":
        return _extract_polygon_rings(geometry.get("geometry"))
    if gtype == "FeatureCollection":
        rings: list[list[list[float]]] = []
        for feature in geometry.get("features") or []:
            rings.extend(_extract_polygon_rings(feature))
        return rings
    if gtype == "Polygon" and isinstance(coords, list) and coords:
        ring = [_normalize_lon_lat(p) for p in coords[0]]
        clean = [p for p in ring if p is not None]
        return [clean] if len(clean) >= 4 else []
    if gtype == "MultiPolygon" and isinstance(coords, list):
        rings = []
        for poly in coords:
            if isinstance(poly, list) and poly:
                ring = [_normalize_lon_lat(p) for p in poly[0]]
                clean = [p for p in ring if p is not None]
                if len(clean) >= 4:
                    rings.append(clean)
        return rings
    return []


def _ring_bbox(ring: list[list[float]]) -> dict[str, float]:
    lons = [p[0] for p in ring]
    lats = [p[1] for p in ring]
    return {
        "min_lon": min(lons),
        "max_lon": max(lons),
        "min_lat": min(lats),
        "max_lat": max(lats),
    }


def load_boundary(world_sdf: str, footprint_json: str) -> dict[str, Any] | None:
    # 1) Explicit inline GeoJSON / polygon JSON.
    if footprint_json:
        try:
            data = json.loads(footprint_json)
            rings = _extract_polygon_rings(data)
            if rings:
                return {
                    "type": "polygon",
                    "rings": rings,
                    "bbox": _ring_bbox(rings[0]),
                    "source": "env:GZ_WORLD_FOOTPRINT_JSON",
                }
        except Exception as exc:
            LOG.warning("Invalid GZ_WORLD_FOOTPRINT_JSON: %s", exc)

    # 2) world_footprint.geojson next to the world SDF.
    if world_sdf:
        footprint_path = Path(world_sdf).with_name("world_footprint.geojson")
        if footprint_path.is_file():
            try:
                data = json.loads(footprint_path.read_text(encoding="utf-8", errors="replace"))
                rings = _extract_polygon_rings(data)
                if rings:
                    return {
                        "type": "polygon",
                        "rings": rings,
                        "bbox": _ring_bbox(rings[0]),
                        "source": str(footprint_path),
                    }
                LOG.warning("Footprint file had no usable polygon: %s", footprint_path)
            except Exception as exc:
                LOG.warning("Failed to read footprint %s: %s", footprint_path, exc)

    # 3) Fallback: derive rectangle from SDF terrain heightmap + spherical origin.
    if world_sdf:
        rect = _boundary_from_sdf_rectangle(world_sdf)
        if rect:
            return rect

    return None


def _boundary_from_sdf_rectangle(world_sdf: str) -> dict[str, Any] | None:
    path = Path(world_sdf)
    if not path.is_file():
        return None
    try:
        sdf = path.read_text(encoding="utf-8", errors="replace")
    except Exception:
        return None

    spherical = re.search(r"<spherical_coordinates>([\s\S]*?)</spherical_coordinates>", sdf, re.IGNORECASE)
    terrain = re.search(r"<visual\s+name=[\"']ground_visual[\"'][\s\S]*?<heightmap>([\s\S]*?)</heightmap>", sdf, re.IGNORECASE)
    if not terrain:
        terrain = re.search(r"<heightmap>([\s\S]*?)</heightmap>", sdf, re.IGNORECASE)
    if not spherical or not terrain:
        return None

    sblock = spherical.group(1)
    tblock = terrain.group(1)
    # Remove nested texture/ comments so we get heightmap-level size/pos.
    tclean = re.sub(r"<!--[\s\S]*?-->", "", tblock)
    tclean = re.sub(r"<texture[\s\S]*?</texture>", "", tclean, flags=re.IGNORECASE)
    origin_lat = _float(xml_value(sblock, "latitude_deg"))
    origin_lon = _float(xml_value(sblock, "longitude_deg"))
    elevation = _float(xml_value(sblock, "elevation")) or 0.0
    heading_deg = _float(xml_value(sblock, "heading_deg")) or 0.0
    size_text = (xml_value(tclean, "size") or "").split()
    pos_text = (xml_value(tclean, "pos") or "0 0 0").split()
    if origin_lat is None or origin_lon is None or len(size_text) < 2 or len(pos_text) < 2:
        return None
    size_x = _float(size_text[0])
    size_y = _float(size_text[1])
    pos_x = _float(pos_text[0])
    pos_y = _float(pos_text[1])
    if None in (size_x, size_y, pos_x, pos_y) or size_x <= 0 or size_y <= 0:
        return None

    georef = compute_georef({
        "origin_lat": origin_lat,
        "origin_lon": origin_lon,
        "elevation": elevation,
        "heading_deg": heading_deg,
    })
    if not georef:
        return None
    min_x = pos_x - size_x / 2
    max_x = pos_x + size_x / 2
    min_y = pos_y - size_y / 2
    max_y = pos_y + size_y / 2
    corners = [
        gazebo_to_gps(georef, min_x, min_y),
        gazebo_to_gps(georef, max_x, min_y),
        gazebo_to_gps(georef, max_x, max_y),
        gazebo_to_gps(georef, min_x, max_y),
    ]
    if any(c is None for c in corners):
        return None
    ring = [[c["longitude"], c["latitude"]] for c in corners]  # type: ignore[index]
    ring.append(ring[0])
    return {
        "type": "polygon",
        "rings": [ring],
        "bbox": _ring_bbox(ring),
        "source": f"sdf-rectangle:{path}",
    }


def point_in_ring(lon: float, lat: float, ring: list[list[float]]) -> bool:
    # Ray casting. Treat boundary as inside.
    inside = False
    n = len(ring)
    if n < 3:
        return False
    # Boundary check with small epsilon
    eps = 1e-12
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        if _point_on_segment(lon, lat, x1, y1, x2, y2, eps):
            return True
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        intersects = ((yi > lat) != (yj > lat)) and (
            lon < (xj - xi) * (lat - yi) / ((yj - yi) or 1e-30) + xi
        )
        if intersects:
            inside = not inside
        j = i
    return inside


def _point_on_segment(px: float, py: float, x1: float, y1: float, x2: float, y2: float, eps: float) -> bool:
    cross = (px - x1) * (y2 - y1) - (py - y1) * (x2 - x1)
    if abs(cross) > eps * max(1.0, abs(x1), abs(y1), abs(x2), abs(y2)):
        return False
    dot = (px - x1) * (px - x2) + (py - y1) * (py - y2)
    return dot <= eps


def point_in_boundary(lon: float, lat: float, boundary: dict[str, Any]) -> bool:
    rings = boundary.get("rings") or []
    # Support one or more polygons/rings; first match wins.
    for ring in rings:
        if isinstance(ring, list) and point_in_ring(lon, lat, ring):
            return True
    return False


def despawn_gazebo_model(model_name: str, world: str) -> bool:
    if not model_name or not world:
        LOG.warning("Cannot despawn model: model_name/world missing")
        return False
    try:
        result = subprocess.run(
            [
                "gz", "service",
                "-s", f"/world/{world}/remove",
                "--reqtype", "gz.msgs.Entity",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", f'type: 2, name: "{model_name}"',
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )
    except Exception as exc:
        LOG.error("Gazebo despawn failed for %s: %s", model_name, exc)
        return False
    ok = result.returncode == 0 and "data: true" in (result.stdout or "").lower()
    if ok:
        LOG.info("[FlightStateSnapshot] Despawned Gazebo model %s from world %s", model_name, world)
    else:
        LOG.error("[FlightStateSnapshot] Gazebo despawn not confirmed for %s: %s %s", model_name, (result.stdout or '').strip(), (result.stderr or '').strip())
    return ok


def read_gazebo_pose(model_name: str, timeout: float = 5.0) -> dict[str, float] | None:
    if not model_name:
        return None
    try:
        result = subprocess.run(
            ["gz", "model", "-m", model_name, "--pose"],
            capture_output=True,
            text=True,
            timeout=timeout,
        )
    except (subprocess.TimeoutExpired, FileNotFoundError, OSError) as exc:
        LOG.debug("gz model --pose failed for %s: %s", model_name, exc)
        return None

    if result.returncode != 0:
        return None
    output = _strip_ansi(result.stdout.strip())
    if not output or "No model named" in output:
        return None

    # Name check (best-effort): avoid confusing another model.
    name_match = re.search(r"-\s*Name:\s*(\S+)", output)
    if name_match and name_match.group(1) != model_name:
        return None

    match = re.search(
        r"XYZ\s*\(m\)\s*\]\s*\[\s*RPY\s*\(rad\)\s*\]\s*:\s*\[\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s*\]\s*\[\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)",
        output,
    )
    if not match:
        # Fallback: some gz versions format differently.
        match = re.search(
            r"Pose\s*\[.*?\]\s*:\s*\[\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s*\]\s*\[\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)",
            output,
        )
    if not match:
        return None
    try:
        x, y, z, roll, pitch, yaw = (float(match.group(i)) for i in range(1, 7))
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in (x, y, z, roll, pitch, yaw)):
        return None
    return {
        "x": x,
        "y": y,
        "z": z,
        "roll_rad": roll,
        "pitch_rad": pitch,
        "yaw_rad": yaw,
        "heading_deg": (90.0 - math.degrees(yaw) + 360.0) % 360.0,
    }


class Px4ShellCollector:
    def __init__(self, tcp_host: str, tcp_port: int, pty_log_path: str, timeout: float = 3.0):
        self.tcp_host = tcp_host
        self.tcp_port = tcp_port
        self.pty_log_path = Path(pty_log_path) if pty_log_path else None
        self.timeout = timeout

    def available(self) -> bool:
        return self.pty_log_path is not None and self.pty_log_path.is_file()

    def send_command(self, command: str) -> None:
        payload = command if command.endswith("\n") else command + "\n"
        with socket.create_connection((self.tcp_host, self.tcp_port), timeout=self.timeout) as sock:
            sock.sendall(payload.encode("utf-8", errors="replace"))

    def _read_new(self, offset: int) -> str:
        if not self.pty_log_path or not self.pty_log_path.is_file():
            return ""
        try:
            with self.pty_log_path.open("rb") as handle:
                handle.seek(offset)
                data = handle.read()
        except OSError:
            return ""
        return data.decode("utf-8", errors="replace")

    def _log_size(self) -> int:
        if not self.pty_log_path or not self.pty_log_path.exists():
            return 0
        try:
            return self.pty_log_path.stat().st_size
        except OSError:
            return 0

    def capture_listener(self, topic: str, count: int = 1, timeout: float | None = None) -> dict[str, Any]:
        timeout = self.timeout if timeout is None else timeout
        if not self.available():
            return {"topic": topic, "ok": False, "error": f"PTY log not available: {self.pty_log_path}"}

        offset = self._log_size()
        # PX4 listener syntax: listener <topic_name> [num_messages]
        command = f"listener {topic} {count}"
        try:
            self.send_command(command)
        except Exception as exc:
            return {"topic": topic, "ok": False, "error": f"Failed to send command '{command}': {exc}"}

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.1)
            cleaned = _strip_ansi(self._read_new(offset))
            parsed = parse_listener_output(cleaned, topic)
            if parsed.get("ok"):
                return parsed
            # Detect explicit error cases
            lower = cleaned.lower()
            if "never published" in lower and topic.lower() in lower:
                return {"topic": topic, "ok": False, "error": f"Topic '{topic}' was never published", "raw": cleaned[-2000:]}
            if "unknown command" in lower:
                return {"topic": topic, "ok": False, "error": f"PX4 shell reported unknown command for '{command}'", "raw": cleaned[-2000:]}
        cleaned = _strip_ansi(self._read_new(offset))
        parsed = parse_listener_output(cleaned, topic)
        if parsed.get("ok"):
            return parsed
        return {
            "topic": topic,
            "ok": False,
            "error": f"Timed out after {timeout:.1f}s waiting for listener output for '{topic}'",
            "raw": cleaned[-2000:],
        }

    def capture_param(self, name: str, timeout: float | None = None) -> dict[str, Any]:
        timeout = self.timeout if timeout is None else timeout
        if not self.available():
            return {"name": name, "ok": False, "error": f"PTY log not available: {self.pty_log_path}"}
        offset = self._log_size()
        command = f"param show {name}"
        try:
            self.send_command(command)
        except Exception as exc:
            return {"name": name, "ok": False, "error": f"Failed to send command '{command}': {exc}"}
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.1)
            cleaned = _strip_ansi(self._read_new(offset))
            # Example: "SYS_AUTOSTART: curr: 4001"
            m = re.search(rf"^{re.escape(name)}\s*:\s*curr:\s*([^\s]+)", cleaned, re.MULTILINE)
            if m:
                value: Any = m.group(1)
                num = _float(value)
                if num is not None and num.is_integer():
                    value = int(num)
                elif num is not None:
                    value = num
                return {"name": name, "ok": True, "value": value}
            if re.search(rf"(Parameter|param)\s+{re.escape(name)}\s+not\s+found", cleaned, re.IGNORECASE):
                return {"name": name, "ok": False, "error": f"Parameter {name} not found"}
        cleaned = _strip_ansi(self._read_new(offset))
        return {"name": name, "ok": False, "error": f"Timed out after {timeout:.1f}s waiting for '{name}'", "raw": cleaned[-1000:]}


def _parse_scalar(raw: str) -> Any:
    value = raw.strip()
    # Strip trailing unit/comment like "(0.012 seconds ago)" or "(Roll: ... )"
    # but keep the main value before the trailing parenthesized comment.
    m = re.match(r"^(.*?)\s+\([^)]*\)\s*$", value)
    if m and m.group(1).strip():
        value = m.group(1).strip()

    if value.lower() in {"true", "false"}:
        return value.lower() == "true"

    # Bracketed list: [1.0, 2.0, 3.0]
    if value.startswith("[") and value.endswith("]"):
        inner = value[1:-1].strip()
        if not inner:
            return []
        parts = [p for p in re.split(r"[\s,]+", inner) if p != ""]
        parsed_parts = [_parse_scalar(p) for p in parts]
        return parsed_parts

    # integer or float
    if re.fullmatch(r"[+-]?\d+", value):
        try:
            return int(value)
        except ValueError:
            pass
    if re.fullmatch(r"[+-]?(?:\d+\.\d*|\d*\.\d+|\d+)(?:[eE][+-]?\d+)?", value):
        num = _float(value)
        if num is not None:
            return num
    return value


def parse_listener_output(text: str, topic: str) -> dict[str, Any]:
    if not text:
        return {"topic": topic, "ok": False, "error": "no output"}
    lines = text.splitlines()
    # Find the last occurrence of this topic block (in case log contains older ones).
    start_indices: list[int] = []
    for i, line in enumerate(lines):
        stripped = line.strip()
        if stripped.lower().startswith("topic:") and topic.lower() in stripped.lower():
            start_indices.append(i)
        # Some formats print "vehicle_global_position_s" / topic name directly
        elif stripped == topic or stripped.startswith(topic + " "):
            # Avoid matching command echo "listener topic 1"
            if not stripped.lower().startswith("listener "):
                start_indices.append(i)
    if not start_indices:
        return {"topic": topic, "ok": False, "error": "topic header not found"}

    # Use the last block.
    start = start_indices[-1]
    block: dict[str, Any] = {}
    saw_field = False
    for line in lines[start + 1:]:
        stripped = line.strip()
        if not stripped:
            if saw_field:
                # Allow blank lines inside; but don't break immediately.
                continue
            continue
        # Stop at next topic/prompt/command echo.
        if stripped.lower().startswith("topic:") and saw_field:
            break
        if stripped.startswith("pxh>") or stripped.startswith("nsh>"):
            break
        if stripped.lower().startswith("listener ") and saw_field:
            break
        # Match "key: value"
        m = re.match(r"^([A-Za-z_][A-Za-z0-9_\[\]]*)\s*:\s*(.*)$", stripped)
        if not m:
            # A bare line like "vehicle_global_position_s" is fine to skip
            continue
        key = m.group(1)
        raw_value = m.group(2).strip()
        saw_field = True

        # Array field like q[4]: v1, v2, v3, v4  OR q[0]: v
        arr_m = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\[(\d+)\]$", key)
        if arr_m:
            base = arr_m.group(1)
            idx = int(arr_m.group(2))
            # Value may be comma/space separated list for whole-array print
            if "," in raw_value or (" " in raw_value and raw_value.strip() != ""):
                parts = [p for p in re.split(r"[\s,]+", raw_value) if p != ""]
                if len(parts) > 1:
                    block[base] = [_parse_scalar(p) for p in parts]
                    continue
            # Single indexed value
            arr = block.setdefault(base, [])
            if not isinstance(arr, list):
                arr = []
                block[base] = arr
            # Ensure size
            while len(arr) <= idx:
                arr.append(None)
            arr[idx] = _parse_scalar(raw_value)
            continue

        block[key] = _parse_scalar(raw_value)

    if not saw_field:
        return {"topic": topic, "ok": False, "error": "no fields parsed"}
    return {"topic": topic, "ok": True, "data": block}


PX4_NAV_STATE_NAMES = {
    0: "Manual",
    1: "Altitude",
    2: "Position",
    3: "Mission",
    4: "Hold",
    5: "RTL",
    6: "Slow",
    7: "Free5",
    8: "Free4",
    9: "Free3",
    10: "Acro",
    11: "Free2",
    12: "Descend",
    13: "Termination",
    14: "Offboard",
    15: "Stabilized",
    16: "Free1",
    17: "Takeoff",
    18: "Land",
    19: "Target",
    20: "LocalPosition",
    21: "FollowTarget",
    22: "PrecisionLand",
    23: "Orbit",
    24: "VTOLTakeoff",
    25: "External1",
    26: "External2",
    27: "External3",
    28: "External4",
    29: "External5",
    30: "External6",
    31: "External7",
    32: "External8",
}

PX4_ARMING_STATE_NAMES = {
    1: "disarmed",
    2: "armed",
}


def nav_state_name(value: Any) -> str | None:
    if value is None:
        return None
    try:
        return PX4_NAV_STATE_NAMES.get(int(value), f"unknown({int(value)})")
    except (TypeError, ValueError):
        return str(value)


def _safe_get(data: dict[str, Any] | None, *keys: str) -> Any:
    if not isinstance(data, dict):
        return None
    for key in keys:
        if key in data:
            return data[key]
    return None


def _is_valid_lat_lon(lat: Any, lon: Any) -> bool:
    latf = _float(lat)
    lonf = _float(lon)
    return latf is not None and lonf is not None and abs(latf) <= 90 and abs(lonf) <= 180 and not (latf == 0.0 and lonf == 0.0)


def collect_snapshot(
    *,
    drone_id: str,
    origin_world_id: str,
    active_world_id: str | None,
    boundary_source: str | None,
    gazebo_pose: dict[str, float] | None,
    gps_from_gazebo: dict[str, float] | None,
    inside_before_exit: bool | None,
    collector: Px4ShellCollector,
    command_timeout: float,
) -> dict[str, Any]:
    topics = [
        "vehicle_global_position",
        "vehicle_local_position",
        "vehicle_attitude",
        "vehicle_angular_velocity",
        "vehicle_status",
        "vehicle_control_mode",
        "vehicle_land_detected",
        "vehicle_odometry",
    ]

    topic_results: dict[str, Any] = {}
    for topic in topics:
        result = collector.capture_listener(topic, count=1, timeout=command_timeout)
        topic_results[topic] = result
        if result.get("ok"):
            LOG.info("[FlightStateSnapshot] Captured %s", topic)
        else:
            LOG.warning("[FlightStateSnapshot] Failed to capture %s: %s", topic, result.get("error"))

    # PX4 params / identity
    mav_sys_id = _float(os.environ.get("MAV_SYS_ID"))
    mav_sys_id_int = int(mav_sys_id) if mav_sys_id is not None and mav_sys_id.is_integer() else None
    autostart = None
    autostart_result = collector.capture_param("SYS_AUTOSTART", timeout=min(command_timeout, 2.0))
    if autostart_result.get("ok"):
        autostart = autostart_result.get("value")
    else:
        LOG.warning("[FlightStateSnapshot] SYS_AUTOSTART unavailable: %s", autostart_result.get("error"))

    # Convenience accessors
    gpos = topic_results.get("vehicle_global_position", {}).get("data") if topic_results.get("vehicle_global_position", {}).get("ok") else None
    lpos = topic_results.get("vehicle_local_position", {}).get("data") if topic_results.get("vehicle_local_position", {}).get("ok") else None
    att = topic_results.get("vehicle_attitude", {}).get("data") if topic_results.get("vehicle_attitude", {}).get("ok") else None
    ang = topic_results.get("vehicle_angular_velocity", {}).get("data") if topic_results.get("vehicle_angular_velocity", {}).get("ok") else None
    status = topic_results.get("vehicle_status", {}).get("data") if topic_results.get("vehicle_status", {}).get("ok") else None
    cmode = topic_results.get("vehicle_control_mode", {}).get("data") if topic_results.get("vehicle_control_mode", {}).get("ok") else None
    land = topic_results.get("vehicle_land_detected", {}).get("data") if topic_results.get("vehicle_land_detected", {}).get("ok") else None
    odom = topic_results.get("vehicle_odometry", {}).get("data") if topic_results.get("vehicle_odometry", {}).get("ok") else None

    # Position: prefer PX4 global position, fallback to gazebo-derived GPS for lat/lon only when PX4 missing.
    px4_lat = _safe_get(gpos, "lat")
    px4_lon = _safe_get(gpos, "lon")
    px4_alt = _safe_get(gpos, "alt")
    px4_alt_ellipsoid = _safe_get(gpos, "alt_ellipsoid")
    px4_terrain_alt = _safe_get(gpos, "terrain_alt")
    px4_lat_lon_valid = _safe_get(gpos, "lat_lon_valid")
    px4_alt_valid = _safe_get(gpos, "alt_valid")

    position: dict[str, Any] = {
        "latitude": px4_lat if _is_valid_lat_lon(px4_lat, px4_lon) else (gps_from_gazebo or {}).get("latitude"),
        "longitude": px4_lon if _is_valid_lat_lon(px4_lat, px4_lon) else (gps_from_gazebo or {}).get("longitude"),
        "altitude_amsl": px4_alt,
        "altitude_ellipsoid": px4_alt_ellipsoid,
        "terrain_altitude": px4_terrain_alt,
        "lat_lon_valid": px4_lat_lon_valid,
        "alt_valid": px4_alt_valid,
        "source": "vehicle_global_position" if _is_valid_lat_lon(px4_lat, px4_lon) else ("gazebo_georef" if gps_from_gazebo else None),
    }
    if position["latitude"] is None or position["longitude"] is None:
        LOG.warning("[FlightStateSnapshot] GPS position unavailable (PX4 global position missing/invalid and no gazebo georef)")
    else:
        LOG.info("[FlightStateSnapshot] GPS position captured")

    # Orientation
    q = _safe_get(att, "q")
    quat = None
    if isinstance(q, list) and len(q) >= 4 and all(_float(v) is not None for v in q[:4]):
        quat = {
            "w": float(q[0]),
            "x": float(q[1]),
            "y": float(q[2]),
            "z": float(q[3]),
        }
    heading_rad = _safe_get(lpos, "heading")
    heading_deg = (math.degrees(float(heading_rad)) % 360.0) if _float(heading_rad) is not None else None
    orientation = {
        "quaternion": quat,
        "heading_degrees": heading_deg,
        "heading_radians": float(heading_rad) if _float(heading_rad) is not None else None,
        "source": "vehicle_attitude" if quat else None,
    }
    if quat is not None:
        LOG.info("[FlightStateSnapshot] Orientation captured")
    else:
        LOG.warning("[FlightStateSnapshot] Orientation quaternion unavailable")

    # Velocity
    velocity = {
        "north": _safe_get(lpos, "vx"),
        "east": _safe_get(lpos, "vy"),
        "down": _safe_get(lpos, "vz"),
        "source": "vehicle_local_position" if lpos else None,
    }
    if lpos and any(velocity.get(k) is not None for k in ("north", "east", "down")):
        LOG.info("[FlightStateSnapshot] Velocity captured")
    else:
        LOG.warning("[FlightStateSnapshot] Velocity unavailable")

    # Angular velocity
    ang_xyz = _safe_get(ang, "xyz")
    angular_velocity = {
        "x": float(ang_xyz[0]) if isinstance(ang_xyz, list) and len(ang_xyz) >= 3 and _float(ang_xyz[0]) is not None else None,
        "y": float(ang_xyz[1]) if isinstance(ang_xyz, list) and len(ang_xyz) >= 3 and _float(ang_xyz[1]) is not None else None,
        "z": float(ang_xyz[2]) if isinstance(ang_xyz, list) and len(ang_xyz) >= 3 and _float(ang_xyz[2]) is not None else None,
        "xyz": ang_xyz if isinstance(ang_xyz, list) else None,
        "source": "vehicle_angular_velocity" if isinstance(ang_xyz, list) else None,
    }
    if angular_velocity["x"] is None and isinstance(_safe_get(odom, "angular_velocity"), list):
        ov = _safe_get(odom, "angular_velocity")
        if len(ov) >= 3:
            angular_velocity = {
                "x": _float(ov[0]),
                "y": _float(ov[1]),
                "z": _float(ov[2]),
                "source": "vehicle_odometry.angular_velocity",
            }

    # Flight state
    arming_state = _safe_get(status, "arming_state")
    nav_state = _safe_get(status, "nav_state")
    nav_state_user = _safe_get(status, "nav_state_user_intention")
    failsafe = _safe_get(status, "failsafe")
    flag_armed = _safe_get(cmode, "flag_armed")
    was_armed = flag_armed if isinstance(flag_armed, bool) else (int(arming_state) == 2 if _float(arming_state) is not None else None)
    landed = _safe_get(land, "landed")
    maybe_landed = _safe_get(land, "maybe_landed")
    ground_contact = _safe_get(land, "ground_contact")
    was_airborne = (not landed) if isinstance(landed, bool) else None

    flight_state = {
        "was_armed": was_armed,
        "was_airborne": was_airborne,
        "flight_mode": nav_state_name(nav_state_user if nav_state_user is not None else nav_state),
        "nav_state": nav_state,
        "nav_state_user_intention": nav_state_user,
        "arming_state": arming_state,
        "arming_state_name": PX4_ARMING_STATE_NAMES.get(int(arming_state), None) if _float(arming_state) is not None else None,
        "failsafe": failsafe,
        "landed": landed,
        "maybe_landed": maybe_landed,
        "ground_contact": ground_contact,
        "control_mode": {
            "flag_armed": _safe_get(cmode, "flag_armed"),
            "flag_multicopter_position_control_enabled": _safe_get(cmode, "flag_multicopter_position_control_enabled"),
            "flag_control_auto_enabled": _safe_get(cmode, "flag_control_auto_enabled"),
            "flag_control_offboard_enabled": _safe_get(cmode, "flag_control_offboard_enabled"),
            "flag_control_position_enabled": _safe_get(cmode, "flag_control_position_enabled"),
            "flag_control_velocity_enabled": _safe_get(cmode, "flag_control_velocity_enabled"),
            "flag_control_attitude_enabled": _safe_get(cmode, "flag_control_attitude_enabled"),
        } if cmode else None,
        "source": "vehicle_status/vehicle_control_mode/vehicle_land_detected",
    }

    local_position = {
        "x": _safe_get(lpos, "x"),
        "y": _safe_get(lpos, "y"),
        "z": _safe_get(lpos, "z"),
        "vx": _safe_get(lpos, "vx"),
        "vy": _safe_get(lpos, "vy"),
        "vz": _safe_get(lpos, "vz"),
        "heading": _safe_get(lpos, "heading"),
        "ref_lat": _safe_get(lpos, "ref_lat"),
        "ref_lon": _safe_get(lpos, "ref_lon"),
        "ref_alt": _safe_get(lpos, "ref_alt"),
        "xy_valid": _safe_get(lpos, "xy_valid"),
        "z_valid": _safe_get(lpos, "z_valid"),
        "v_xy_valid": _safe_get(lpos, "v_xy_valid"),
        "v_z_valid": _safe_get(lpos, "v_z_valid"),
        "dist_bottom": _safe_get(lpos, "dist_bottom"),
        "dist_bottom_valid": _safe_get(lpos, "dist_bottom_valid"),
        "source": "vehicle_local_position" if lpos else None,
    }

    odom_block = None
    if odom:
        odom_block = {
            "position": _safe_get(odom, "position"),
            "q": _safe_get(odom, "q"),
            "velocity": _safe_get(odom, "velocity"),
            "angular_velocity": _safe_get(odom, "angular_velocity"),
            "pose_frame": _safe_get(odom, "pose_frame"),
            "velocity_frame": _safe_get(odom, "velocity_frame"),
            "quality": _safe_get(odom, "quality"),
            "source": "vehicle_odometry",
        }

    # Validation summary
    missing = []
    if position.get("latitude") is None or position.get("longitude") is None:
        missing.append("position.latitude/longitude")
    if quat is None:
        missing.append("orientation.quaternion")
    if velocity.get("north") is None or velocity.get("east") is None or velocity.get("down") is None:
        missing.append("velocity.ned")
    if was_armed is None:
        missing.append("flight_state.was_armed")
    if was_airborne is None:
        missing.append("flight_state.was_airborne")

    snapshot = {
        "schema_version": 1,
        "drone_id": drone_id,
        "origin_world_id": origin_world_id,
        "active_world_id": active_world_id,
        "snapshot_timestamp": utc_now(),
        "simulation_state": "outside",
        "boundary": {
            "crossed": True,
            "was_inside_before_exit": inside_before_exit,
            "source": boundary_source,
        },
        "position": position,
        "orientation": orientation,
        "velocity": velocity,
        "angular_velocity": angular_velocity,
        "flight_state": flight_state,
        "local_position": local_position,
        "odometry": odom_block,
        "px4": {
            "system_id": mav_sys_id_int if mav_sys_id_int is not None else os.environ.get("MAV_SYS_ID"),
            "autostart": autostart,
            "autostart_source": "param_show" if autostart_result.get("ok") else None,
        },
        "gazebo_pose": gazebo_pose,
        "telemetry_capture": {
            "topics": {name: {"ok": bool(res.get("ok")), "error": res.get("error")} for name, res in topic_results.items()},
            "missing_essential_fields": missing,
            "complete": len(missing) == 0,
        },
    }
    return snapshot


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2, sort_keys=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_path, path)
        # fsync directory for durability
        try:
            dir_fd = os.open(str(path.parent), os.O_DIRECTORY)
        except OSError:
            dir_fd = None
        if dir_fd is not None:
            try:
                os.fsync(dir_fd)
            finally:
                os.close(dir_fd)
    except Exception:
        try:
            if tmp_path.exists():
                tmp_path.unlink()
        except Exception:
            pass
        raise


def _default_snapshot_path(snapshot_dir: str, drone_id: str) -> Path:
    # Task-suggested default path. When multiple drones share a mounted snapshot
    # directory, set DRONE_STATE_SNAPSHOT_PATH per drone to avoid collisions.
    _ = drone_id
    return Path(snapshot_dir) / "drone_state_snapshot.json"


def _resolve_snapshot_path(args: argparse.Namespace) -> Path:
    if args.snapshot_path:
        return Path(args.snapshot_path)
    return _default_snapshot_path(args.snapshot_dir, args.drone_id)


def _load_existing_snapshot_origin(path: Path) -> str | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8", errors="replace"))
    except Exception:
        return None
    value = data.get("origin_world_id")
    return str(value) if value else None


def build_runtime_config(args: argparse.Namespace) -> dict[str, Any]:
    drone_id = args.drone_id
    gazebo_model = args.gazebo_model or drone_id
    world_sdf = args.world_sdf
    world_id = args.world_id or (Path(world_sdf).stem if world_sdf else "")
    origin_world_id = args.origin_world_id or world_id
    snapshot_path = _resolve_snapshot_path(args)
    existing_origin = _load_existing_snapshot_origin(snapshot_path)
    if existing_origin:
        # Preserve original world ID permanently.
        origin_world_id = existing_origin

    pty_log = args.pty_log
    if not pty_log:
        pty_log = f"/var/log/oulu-simulation/px4_pty_{drone_id}.log"

    georef = compute_georef(load_georef(world_sdf) or {})
    boundary = load_boundary(world_sdf, args.footprint_json)
    return {
        "drone_id": drone_id,
        "gazebo_model": gazebo_model,
        "world_sdf": world_sdf,
        "world_id": world_id,
        "origin_world_id": origin_world_id,
        "snapshot_path": snapshot_path,
        "pty_log": pty_log,
        "georef": georef,
        "boundary": boundary,
    }


def _has_essential_telemetry(snapshot: dict[str, Any]) -> bool:
    missing = snapshot.get("telemetry_capture", {}).get("missing_essential_fields", [])
    return isinstance(missing, list) and len(missing) == 0


def main() -> int:
    args = parse_args()
    logging.basicConfig(
        level=getattr(logging, str(args.log_level).upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(message)s",
    )

    cfg = build_runtime_config(args)
    drone_id = cfg["drone_id"]
    gazebo_model = cfg["gazebo_model"]
    world_id = cfg["world_id"]
    origin_world_id = cfg["origin_world_id"]
    snapshot_path: Path = cfg["snapshot_path"]
    georef = cfg["georef"]
    boundary = cfg["boundary"]

    LOG.info("[FlightStateSnapshot] Monitoring %s", drone_id)
    LOG.info("[FlightStateSnapshot] Current world: %s", world_id or "(unknown)")
    LOG.info("[FlightStateSnapshot] Origin world: %s", origin_world_id or "(unknown)")
    LOG.info("[FlightStateSnapshot] Gazebo model: %s", gazebo_model)
    LOG.info("[FlightStateSnapshot] Snapshot path: %s", snapshot_path)
    LOG.info("[FlightStateSnapshot] PX4 PTY log: %s", cfg["pty_log"])
    LOG.info("[FlightStateSnapshot] PX4 command relay: %s:%s", args.tcp_host, args.tcp_port)

    if georef:
        LOG.info(
            "[FlightStateSnapshot] Georef loaded (origin=%s,%s heading=%s source=%s)",
            georef.get("origin_lat"),
            georef.get("origin_lon"),
            georef.get("heading_deg"),
            georef.get("source"),
        )
    else:
        LOG.warning("[FlightStateSnapshot] No geographic georef available; GPS boundary checks may be unavailable")

    if boundary:
        LOG.info(
            "[FlightStateSnapshot] Boundary loaded (type=%s rings=%s source=%s)",
            boundary.get("type"),
            len(boundary.get("rings") or []),
            boundary.get("source"),
        )
    else:
        LOG.error("[FlightStateSnapshot] No simulation boundary configured; cannot detect exits")
        LOG.error("[FlightStateSnapshot] Provide a world footprint (world_footprint.geojson), valid GZ_WORLD_SDF, or GZ_WORLD_FOOTPRINT_JSON")

    collector = Px4ShellCollector(args.tcp_host, args.tcp_port, cfg["pty_log"], timeout=args.command_timeout)

    was_inside: bool | None = None
    snapshot_saved_for_current_exit = False
    snapshot_in_progress = False
    last_missing_telemetry_log = 0.0
    last_outside_without_snapshot = 0.0
    consecutive_pose_failures = 0
    virtual_mode = False
    virtual_gps: dict[str, float] | None = None
    virtual_heading_deg = 0.0
    virtual_altitude = 0.0
    last_saved_exit_snapshot: dict[str, Any] | None = None

    reentry_snapshot_path = Path(args.reentry_snapshot_path) if args.reentry_snapshot_path else snapshot_path.with_name("drone_state_reentry_snapshot.json")

    while True:
        loop_started = time.monotonic()
        try:
            pose = None
            gps = None
            if not virtual_mode:
                pose = read_gazebo_pose(gazebo_model, timeout=5.0)
                if pose is None:
                    consecutive_pose_failures += 1
                    if consecutive_pose_failures == 1 or consecutive_pose_failures % 30 == 0:
                        LOG.warning("[FlightStateSnapshot] Gazebo pose unavailable for %s (failure #%s)", gazebo_model, consecutive_pose_failures)
                    time.sleep(args.poll_interval)
                    continue
                consecutive_pose_failures = 0
                gps = gazebo_to_gps(georef, pose["x"], pose["y"])
            else:
                # Virtual mode: keep moving toward optional target file, no Gazebo entity.
                if virtual_gps and args.virtual_target_file:
                    try:
                        target_path = Path(args.virtual_target_file)
                        if target_path.is_file():
                            tgt = json.loads(target_path.read_text(encoding="utf-8", errors="replace"))
                            tlat = _float(tgt.get("lat"))
                            tlon = _float(tgt.get("lon"))
                            if tlat is not None and tlon is not None:
                                # Simple stepped movement in lat/lon space.
                                dlat = tlat - virtual_gps["latitude"]
                                dlon = tlon - virtual_gps["longitude"]
                                # Approx meters
                                m_north = dlat * 111320.0
                                m_east = dlon * 111320.0 * math.cos(math.radians(virtual_gps["latitude"]))
                                dist = math.hypot(m_north, m_east)
                                step = max(0.1, args.virtual_speed_mps) * max(0.1, args.poll_interval)
                                if dist <= step or dist < 0.5:
                                    virtual_gps = {"latitude": tlat, "longitude": tlon}
                                else:
                                    frac = step / dist
                                    virtual_gps = {
                                        "latitude": virtual_gps["latitude"] + dlat * frac,
                                        "longitude": virtual_gps["longitude"] + dlon * frac,
                                    }
                                virtual_heading_deg = (math.degrees(math.atan2(m_east, m_north)) + 360.0) % 360.0
                    except Exception as exc:
                        LOG.debug("Virtual target update failed: %s", exc)
                gps = virtual_gps

            inside: bool | None = None
            if boundary and gps and _is_valid_lat_lon(gps.get("latitude"), gps.get("longitude")):
                inside = point_in_boundary(float(gps["longitude"]), float(gps["latitude"]), boundary)
            elif boundary and not gps:
                # Boundary is geographic but we have no georef; cannot evaluate safely.
                if time.monotonic() - last_missing_telemetry_log > 10:
                    LOG.warning("[FlightStateSnapshot] Cannot evaluate geographic boundary: missing georef/GPS conversion")
                    last_missing_telemetry_log = time.monotonic()
            elif boundary is None:
                # No boundary.
                pass

            if inside is True:
                if was_inside is False:
                    LOG.info("[FlightStateSnapshot] Drone re-entered simulation boundaries")
                    # Generate a spawn-ready snapshot for re-entry (Step 1 support).
                    if last_saved_exit_snapshot or virtual_mode:
                        reentry = dict(last_saved_exit_snapshot or {})
                        reentry["schema_version"] = 1
                        reentry["drone_id"] = drone_id
                        reentry["origin_world_id"] = origin_world_id
                        reentry["active_world_id"] = world_id or origin_world_id
                        reentry["snapshot_timestamp"] = utc_now()
                        reentry["simulation_state"] = "inside_reentry"
                        reentry["boundary"] = {"crossed": True, "was_inside_before_exit": False, "source": (boundary or {}).get("source"), "event": "reentry"}
                        if gps and _is_valid_lat_lon(gps.get("latitude"), gps.get("longitude")):
                            reentry.setdefault("position", {})
                            reentry["position"]["latitude"] = gps["latitude"]
                            reentry["position"]["longitude"] = gps["longitude"]
                            reentry["position"]["source"] = "virtual_gps"
                        reentry.setdefault("orientation", {})
                        reentry["orientation"]["heading_degrees"] = virtual_heading_deg
                        try:
                            atomic_write_json(reentry_snapshot_path, reentry)
                            LOG.info("[FlightStateSnapshot] Re-entry snapshot saved: %s", reentry_snapshot_path)
                        except Exception as exc:
                            LOG.error("[FlightStateSnapshot] Failed to save re-entry snapshot: %s", exc)
                LOG.debug("[FlightStateSnapshot] Drone position is inside simulation boundaries (lat=%s lon=%s)",
                          (gps or {}).get("latitude"), (gps or {}).get("longitude"))
                was_inside = True
                snapshot_saved_for_current_exit = False
            elif inside is False:
                if was_inside is True:
                    LOG.warning("[FlightStateSnapshot] Drone exited simulation boundaries")
                # Trigger only on an actual inside->outside transition.
                is_exit_transition = (was_inside is True) and not snapshot_saved_for_current_exit
                if is_exit_transition and not snapshot_in_progress:
                    snapshot_in_progress = True
                    try:
                        LOG.info("[FlightStateSnapshot] Collecting PX4 flight-state telemetry")
                        deadline = time.monotonic() + max(0.0, args.snapshot_retry_seconds)
                        attempt = 0
                        last_snapshot: dict[str, Any] | None = None
                        while True:
                            attempt += 1
                            if attempt > 1:
                                LOG.warning("[FlightStateSnapshot] Retrying telemetry capture (%s)", attempt)
                            snapshot = collect_snapshot(
                                drone_id=drone_id,
                                origin_world_id=origin_world_id,
                                active_world_id=None,
                                boundary_source=(boundary or {}).get("source"),
                                gazebo_pose=pose,
                                gps_from_gazebo=gps,
                                inside_before_exit=was_inside,
                                collector=collector,
                                command_timeout=args.command_timeout,
                            )
                            last_snapshot = snapshot
                            # Essential: position and orientation (per task).
                            missing = snapshot.get("telemetry_capture", {}).get("missing_essential_fields", [])
                            essential_missing = [m for m in missing if m in ("position.latitude/longitude", "orientation.quaternion")]
                            if not essential_missing:
                                break
                            if time.monotonic() >= deadline:
                                LOG.error("[FlightStateSnapshot] Essential telemetry unavailable after retries: %s", essential_missing)
                                break
                            time.sleep(min(1.0, args.poll_interval))

                        if last_snapshot is None:
                            LOG.error("[FlightStateSnapshot] No snapshot collected")
                        else:
                            missing = last_snapshot.get("telemetry_capture", {}).get("missing_essential_fields", [])
                            essential_missing = [m for m in missing if m in ("position.latitude/longitude", "orientation.quaternion")]
                            if essential_missing:
                                LOG.error("[FlightStateSnapshot] Snapshot NOT saved; essential fields missing: %s", essential_missing)
                                # do not mark saved; allow retry on next loop while still outside
                                last_outside_without_snapshot = time.monotonic()
                            else:
                                last_snapshot["telemetry_capture"]["retry_attempts"] = attempt
                                atomic_write_json(snapshot_path, last_snapshot)
                                snapshot_saved_for_current_exit = True
                                last_saved_exit_snapshot = last_snapshot
                                LOG.info("[FlightStateSnapshot] Snapshot saved successfully: %s", snapshot_path)
                                if args.despawn_on_exit:
                                    LOG.warning("[FlightStateSnapshot] Despawning Gazebo model %s after boundary exit", gazebo_model)
                                    despawn_gazebo_model(gazebo_model, args.world_id or world_id)
                                    # Switch to virtual tracking mode (no gazebo entity).
                                    if gps and _is_valid_lat_lon(gps.get("latitude"), gps.get("longitude")):
                                        virtual_gps = {"latitude": float(gps["latitude"]), "longitude": float(gps["longitude"])}
                                    virtual_heading_deg = float((pose or {}).get("heading_deg") or 0.0)
                                    virtual_altitude = float((pose or {}).get("z") or 0.0)
                                    virtual_mode = True
                                    LOG.info("[FlightStateSnapshot] Entered virtual outside-map mode (GPS tracking / re-entry snapshot)")
                    finally:
                        snapshot_in_progress = False
                elif inside is False and was_inside is False and not snapshot_saved_for_current_exit:
                    # Previous exit attempt failed after bounded retries. Do not spam repeated snapshots.
                    # A new snapshot will be attempted only after re-entering and exiting again.
                    pass
                was_inside = False
            else:
                # Unknown (no boundary / no gps)
                pass

        except Exception as exc:
            LOG.exception("[FlightStateSnapshot] Monitoring loop error: %s", exc)

        elapsed = time.monotonic() - loop_started
        sleep_for = max(0.1, args.poll_interval - elapsed)
        time.sleep(sleep_for)


if __name__ == "__main__":
    raise SystemExit(main())
