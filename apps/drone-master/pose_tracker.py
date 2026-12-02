#!/usr/bin/env python3
"""
Gazebo pose tracker for drone-master.

Subscribes to /world/<world>/pose/info using Gazebo Transport Python bindings
when available, otherwise falls back to consuming `gz topic -e` output.
Pose updates are pushed to the drone-master HTTP API.
"""

import argparse
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import urllib.request
from typing import Dict, Optional


def quat_to_heading_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (90.0 - math.degrees(yaw) + 360.0) % 360.0


class PosePublisher:
    def __init__(self, endpoint: str, min_interval: float = 0.2):
        self.endpoint = endpoint
        self.min_interval = min_interval
        self._lock = threading.Lock()
        self._latest: Dict[str, dict] = {}
        self._last_sent = 0.0

    def update(self, name: str, x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float):
        pose = {
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "heading": quat_to_heading_deg(qx, qy, qz, qw),
            "updatedAt": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        }
        with self._lock:
            self._latest[name] = pose

    def flush_loop(self):
        while True:
            time.sleep(self.min_interval)
            self.flush()

    def flush(self):
        with self._lock:
            if not self._latest:
                return
            now = time.time()
            if now - self._last_sent < self.min_interval:
                return
            payload = {"poses": self._latest.copy()}
            self._last_sent = now
        try:
            data = json.dumps(payload).encode("utf-8")
            req = urllib.request.Request(
                self.endpoint,
                data=data,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=2):
                pass
        except Exception as e:
            # Keep running; server may not be ready yet.
            print(f"[pose_tracker] POST failed: {e}", file=sys.stderr, flush=True)


def try_gz_transport(world: str, publisher: PosePublisher) -> bool:
    """Try subscribing via Gazebo Transport Python bindings."""
    transport = None
    PoseV = None

    # Try common module names across Gazebo distributions.
    for mod in ("gz.transport13", "gz.transport14", "gz.transport12", "gz.transport", "gz.transport17"):
        try:
            transport = __import__(mod, fromlist=["Node"])
            break
        except Exception:
            continue
    if transport is None:
        return False

    for mod in ("gz.msgs10.pose_v_pb2", "gz.msgs11.pose_v_pb2", "gz.msgs9.pose_v_pb2", "gz.msgs.pose_v_pb2"):
        try:
            m = __import__(mod, fromlist=["Pose_V"])
            PoseV = getattr(m, "Pose_V")
            break
        except Exception:
            continue
    if PoseV is None:
        # Some bindings expose msg types differently; fallback.
        return False

    Node = getattr(transport, "Node", None)
    if Node is None:
        return False

    topic = f"/world/{world}/pose/info"
    node = Node()

    def cb(msg: "PoseV"):
        try:
            for p in msg.pose:
                name = getattr(p, "name", "")
                if not name:
                    continue
                pos = p.position
                ori = p.orientation
                publisher.update(name, pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w)
        except Exception as e:
            print(f"[pose_tracker] callback error: {e}", file=sys.stderr, flush=True)

    # Different binding styles: subscribe(topic, callback, msg_type) or subscribe(msg_type, topic, callback)
    subscribed = False
    for args in ((topic, cb, PoseV), (PoseV, topic, cb)):
        try:
            node.subscribe(*args)
            subscribed = True
            break
        except Exception:
            continue
    if not subscribed:
        return False

    print(f"[pose_tracker] subscribed via gz.transport to {topic}", flush=True)
    while True:
        time.sleep(1)


POSE_BLOCK_RE = re.compile(r"pose\s*\{", re.IGNORECASE)
NAME_RE = re.compile(r'name:\s*"([^"]+)"')
POS_RE = re.compile(r"position\s*\{[^}]*?x:\s*(-?[0-9eE+\-.]+)[^}]*?y:\s*(-?[0-9eE+\-.]+)[^}]*?z:\s*(-?[0-9eE+\-.]+)", re.DOTALL)
ORI_RE = re.compile(r"orientation\s*\{[^}]*?x:\s*(-?[0-9eE+\-.]+)[^}]*?y:\s*(-?[0-9eE+\-.]+)[^}]*?z:\s*(-?[0-9eE+\-.]+)[^}]*?w:\s*(-?[0-9eE+\-.]+)", re.DOTALL)


def parse_and_publish_posev_text(text: str, publisher: PosePublisher):
    # Parse pose blocks from Pose_V text output.
    idx = 0
    while True:
        m = POSE_BLOCK_RE.search(text, idx)
        if not m:
            break
        start = m.start()
        # naive brace matching for this block
        depth = 0
        i = m.end() - 1
        end = None
        while i < len(text):
            c = text[i]
            if c == '{':
                depth += 1
            elif c == '}':
                depth -= 1
                if depth == 0:
                    end = i + 1
                    break
            i += 1
        if end is None:
            break
        block = text[start:end]
        idx = end
        nm = NAME_RE.search(block)
        pm = POS_RE.search(block)
        om = ORI_RE.search(block)
        if not (nm and pm and om):
            continue
        try:
            publisher.update(
                nm.group(1),
                float(pm.group(1)), float(pm.group(2)), float(pm.group(3)),
                float(om.group(1)), float(om.group(2)), float(om.group(3)), float(om.group(4)),
            )
        except Exception:
            continue


def run_gz_topic_fallback(world: str, publisher: PosePublisher):
    topic = f"/world/{world}/pose/info"
    env = os.environ.copy()
    env.setdefault("GZ_PARTITION", "oulu-simulation")

    # Try to source Gazebo env if available, then run continuous topic echo.
    cmd = (
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; "
        "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh >/dev/null 2>&1 || true; "
        "export LD_LIBRARY_PATH=/opt/ros/jazzy/opt/gz_sim_vendor/lib:"
        "/opt/ros/jazzy/opt/gz_transport_vendor/lib:"
        "/opt/ros/jazzy/opt/gz_msgs_vendor/lib:"
        "/opt/ros/jazzy/opt/gz_gui_vendor/lib:${LD_LIBRARY_PATH:-}; "
        f"exec gz topic -e -t {topic}"
    )
    print(f"[pose_tracker] using gz topic fallback: {topic}", flush=True)
    while True:
        try:
            proc = subprocess.Popen(
                ["bash", "-lc", cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
                env=env,
            )
        except Exception as e:
            print(f"[pose_tracker] failed to start gz topic: {e}", file=sys.stderr, flush=True)
            time.sleep(2)
            continue

        buf = ""
        try:
            assert proc.stdout is not None
            for line in proc.stdout:
                buf += line
                # Pose_V messages can be large; parse when buffer grows.
                if len(buf) > 65536 or line.strip() == "}":
                    parse_and_publish_posev_text(buf, publisher)
                    # keep tail to handle split blocks
                    if len(buf) > 131072:
                        buf = buf[-65536:]
        except Exception as e:
            print(f"[pose_tracker] stream error: {e}", file=sys.stderr, flush=True)
        finally:
            try:
                proc.kill()
            except Exception:
                pass
            try:
                proc.wait(timeout=2)
            except Exception:
                pass
        time.sleep(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=os.environ.get("GZ_WORLD", "Oulu_market_square"))
    ap.add_argument("--endpoint", default=os.environ.get("POSE_ENDPOINT", "http://127.0.0.1:8081/api/internal/poses"))
    ap.add_argument("--interval", type=float, default=float(os.environ.get("POSE_PUSH_INTERVAL", "0.2")))
    args = ap.parse_args()

    publisher = PosePublisher(args.endpoint, min_interval=args.interval)
    t = threading.Thread(target=publisher.flush_loop, daemon=True)
    t.start()

    if not try_gz_transport(args.world, publisher):
        run_gz_topic_fallback(args.world, publisher)


if __name__ == "__main__":
    main()
