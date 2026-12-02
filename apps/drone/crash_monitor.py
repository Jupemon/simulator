#!/usr/bin/env python3
"""Crash monitor: watches a drone's Gazebo pose, detects stuck conditions,
and triggers a countdown + pose reset via the video_text_overlay app."""

from __future__ import annotations

import argparse
import json
import logging
import os
import subprocess
import time
import urllib.error
import urllib.request

LOG = logging.getLogger("crashmonitor")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, help="PX4 model name (e.g. x500_mono_cam)")
    parser.add_argument("--gazebo-model", required=True, help="Gazebo model name (e.g. x500_mono_cam_0)")
    parser.add_argument("--pose", required=True,
                        help="Spawn pose as x,y,z,roll,pitch,yaw (e.g. 5,20,30,0,0,0)")
    parser.add_argument("--overlay-host", default="127.0.0.1",
                        help="video_text_overlay status HTTP host")
    parser.add_argument("--overlay-port", type=int, default=8762,
                        help="video_text_overlay status HTTP port")
    parser.add_argument("--still-seconds", type=float, default=10.0,
                        help="Seconds drone must be motionless before countdown starts")
    parser.add_argument("--min-height", type=float, default=0.5,
                        help="Z height above which drone is considered airborne")
    parser.add_argument("--world", default=os.environ.get("GZ_WORLD", "Oulu_market_square"),
                        help="Gazebo world name")
    return parser.parse_args()


def read_pose(model: str) -> tuple[float, float, float] | None:
    """Run `gz model -m <model> --pose` and parse XYZ position."""
    try:
        result = subprocess.run(
            ["gz", "model", "-m", model, "--pose"],
            capture_output=True, text=True, timeout=5,
        )
        if result.returncode != 0:
            return None
        line = result.stdout.strip()
        # Format: Pose [ XYZ (m) ] [ RPY (rad) ]: [ x y z ] [ r p y ]
        import re
        match = re.search(
            r"XYZ\s*\(m\)\s*\]\s*\[\s*RPY\s*\(rad\)\s*\]\s*:\s*\[\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)",
            line,
        )
        if not match:
            return None
        return float(match.group(1)), float(match.group(2)), float(match.group(3))
    except (subprocess.TimeoutExpired, FileNotFoundError, ValueError, OSError):
        return None


def reset_pose(model: str, pose_str: str, world: str) -> bool:
    """Reset the drone's pose in Gazebo using the set_pose service."""
    parts = pose_str.split(",")
    if len(parts) < 3:
        LOG.error("Invalid pose string: %s", pose_str)
        return False
    x, y, z = parts[0], parts[1], parts[2]
    req = (
        f"name: {json.dumps(model)} "
        f"position {{ x: {x} y: {y} z: {z} }} "
        f"orientation {{ w: 1 }}"
    )
    try:
        result = subprocess.run(
            [
                "gz", "service", "-s", f"/world/{world}/set_pose",
                "--reqtype", "gz.msgs.Pose",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", req,
            ],
            capture_output=True, text=True, timeout=10,
        )
        success = "data: true" in result.stdout
        if success:
            LOG.info("Reset drone %s to pose %s", model, pose_str)
        else:
            LOG.warning("Pose reset failed: %s", result.stderr.strip() or result.stdout.strip())
        return success
    except (subprocess.TimeoutExpired, OSError) as exc:
        LOG.error("Pose reset error: %s", exc)
        return False


def send_overlay_text(host: str, port: int, text: str) -> None:
    """POST status text to video_text_overlay's /status endpoint."""
    payload = json.dumps({"text": text}).encode("utf-8")
    req = urllib.request.Request(
        f"http://{host}:{port}/status",
        data=payload,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=2) as resp:
            if resp.status != 204:
                LOG.warning("Overlay status returned %s", resp.status)
    except (urllib.error.URLError, OSError) as exc:
        LOG.debug("Could not reach overlay status server: %s", exc)


def main() -> int:
    args = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    LOG.info("Crash monitor started for Gazebo model %s (spawn pose: %s)", args.gazebo_model, args.pose)

    # Parse spawn pose for spawn-position check
    spawn_pose_parts = args.pose.split(",")
    spawn_x = float(spawn_pose_parts[0])
    spawn_y = float(spawn_pose_parts[1])
    spawn_z = float(spawn_pose_parts[2])

    last_pos: tuple[float, float, float] | None = None
    still_since: float | None = None
    countdown_active = False
    countdown_value = 0

    while True:
        pos = read_pose(args.gazebo_model)
        if pos is None:
            time.sleep(0.5)
            continue

        x, y, z = pos
        airborne = z > args.min_height

        # If drone is at spawn position, skip crash detection entirely
        dx_spawn = x - spawn_x
        dy_spawn = y - spawn_y
        dz_spawn = z - spawn_z
        dist_to_spawn = (dx_spawn * dx_spawn + dy_spawn * dy_spawn + dz_spawn * dz_spawn) ** 0.5
        if dist_to_spawn < 1.0:  # within 1 meter of spawn point
            # Reset any active countdown if we're back at spawn
            if countdown_active:
                countdown_active = False
                countdown_value = 0
                send_overlay_text(args.overlay_host, args.overlay_port, "")
                LOG.info("Drone %s returned to spawn position; crash recovery cancelled.", args.gazebo_model)
            last_pos = pos
            time.sleep(0.5)
            continue

        if last_pos is not None:
            dx = x - last_pos[0]
            dy = y - last_pos[1]
            dz = z - last_pos[2]
            moved = (dx * dx + dy * dy + dz * dz) > 0.01  # >1cm movement

            if moved:
                still_since = None
                if countdown_active:
                    countdown_active = False
                    countdown_value = 0
                    send_overlay_text(args.overlay_host, args.overlay_port, "")
                    LOG.info("Drone moved again; countdown cancelled.")
            else:
                if still_since is None:
                    still_since = time.monotonic()
                elif time.monotonic() - still_since >= args.still_seconds and airborne:
                    if not countdown_active:
                        countdown_active = True
                        countdown_value = 10
                        LOG.warning("Drone %s stuck airborne for %.0fs; starting countdown",
                                    args.gazebo_model, args.still_seconds)

        last_pos = pos

        if countdown_active:
            send_overlay_text(args.overlay_host, args.overlay_port, f"CRASH RECOVERY: {countdown_value}s")
            time.sleep(1.0)
            countdown_value -= 1
            if countdown_value <= 0:
                LOG.warning("Countdown finished; resetting drone %s to spawn pose", args.gazebo_model)
                reset_pose(args.gazebo_model, args.pose, args.world)
                countdown_active = False
                countdown_value = 0
                send_overlay_text(args.overlay_host, args.overlay_port, "")
        else:
            time.sleep(0.5)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
