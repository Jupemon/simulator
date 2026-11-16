#!/usr/bin/env python3
"""Interactive PX4/Gazebo supervisor starter.

MAVLink is used to confirm a PX4 connection and to observe whether manual stick
input reaches the vehicle's attitude. Model repositioning is performed through
Gazebo's Transport set_pose service; MAVLink itself cannot teleport a model
inside Gazebo.

Automatic crash recovery: once the drone has left its startup position, the app
looks for it to stay still for a while, then checks for contact and whether
manual controller input changes its attitude. If it does not, the app counts
down before returning the Gazebo model to its startup pose.
"""

from __future__ import annotations

import asyncio
import argparse
import json
import math
import re
import select
import shutil
import subprocess
import sys
import threading
import time
from contextlib import suppress
from dataclasses import dataclass, field
from pathlib import Path
from xml.etree import ElementTree
from urllib.request import Request, urlopen
import zlib

MANUAL_AXES = ("roll", "pitch", "yaw")
RC_CHANNEL_INDEX = {"roll": 1, "pitch": 2, "yaw": 4}
ACTOR_REPORT_INTERVAL = 1.0
ACTOR_POSE_TIMEOUT = 3.0
CONTACT_LINKS = ("base_link", "rotor_0", "rotor_1", "rotor_2", "rotor_3")


@dataclass
class Config:
    mavlink: str
    world: str
    model: str
    heartbeat_timeout: float | None
    service_timeout: int
    moving_speed: float
    response_window: float
    input_threshold: float
    attitude_threshold: float
    failed_inputs: int
    countdown: int
    overlay_url: str
    stopped_duration: float
    home_radius: float = 0.5
    stationary_distance: float = 0.25
    contact_topics: list[str] = field(default_factory=list)
    contact_model_prefix: str | None = None
    actor_name: str | None = None
    world_sdf: str | None = None
    actor_topic: str = "/walker/pose"
    px4_tmux_session: str | None = None


@dataclass(frozen=True)
class ModelPose:
    model: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]


def parse_model_pose_message(payload: str, model: str) -> ModelPose | None:
    message = json.loads(payload)
    poses = message.get("pose", [])
    if isinstance(poses, dict):
        poses = [poses]
    for pose in poses:
        if pose.get("name") != model:
            continue
        position = pose["position"]
        orientation = pose["orientation"]
        values = (
            float(position["x"]), float(position["y"]), float(position["z"]),
            float(orientation["w"]), float(orientation["x"]),
            float(orientation["y"]), float(orientation["z"]),
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"Gazebo pose for model {model!r} contains non-finite values.")
        return ModelPose(model, values[:3], values[3:])
    return None


def parse_numbered_model_pose(message: dict, model_pattern: re.Pattern) -> ModelPose | None:
    poses = message.get("pose", [])
    if isinstance(poses, dict):
        poses = [poses]
    selected = None
    selected_instance = -1
    for candidate in poses:
        if not isinstance(candidate, dict):
            continue
        match = model_pattern.fullmatch(candidate.get("name", ""))
        if match and int(match.group(1)) > selected_instance:
            selected = candidate
            selected_instance = int(match.group(1))
    if selected is None:
        return None
    return parse_model_pose_message(json.dumps({"pose": [selected]}), selected["name"])


def contact_topics_for_model(world: str, model: str) -> list[str]:
    return [
        f"/world/{world}/model/{model}/link/{link}/sensor/body_contact/contact"
        for link in CONTACT_LINKS
    ]


class ModelPoseMonitor:
    """Track a model's live world pose from Gazebo's Pose_V topic."""

    def __init__(self, world: str, model: str):
        self.topic = f"/world/{world}/pose/info"
        self.model = model
        match = re.fullmatch(r"(.+)_\d+", model)
        self.model_prefix = match.group(1) if match else None
        self._model_pattern = (
            re.compile(rf"^{re.escape(self.model_prefix)}_(\d+)$")
            if self.model_prefix else None
        )
        self._lock = threading.Lock()
        self._condition = threading.Condition(self._lock)
        self._pose: ModelPose | None = None
        self._pose_at: float | None = None
        self._active_model: str | None = None
        self._stop = threading.Event()
        self._process: subprocess.Popen[str] | None = None
        self._thread = threading.Thread(target=self._subscribe, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _subscribe(self) -> None:
        while not self._stop.is_set():
            try:
                process = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", self.topic, "--json-output"],
                    stdout=subprocess.PIPE,
                    text=True,
                    bufsize=1,
                )
            except OSError as exc:
                print(f"Gazebo pose subscription could not start: {exc}; retrying.")
                self._stop.wait(1.0)
                continue
            self._process = process
            if self._stop.is_set() and process.poll() is None:
                process.terminate()
            print(f"Listening for Gazebo model pose on {self.topic}.")
            assert process.stdout is not None
            decoder = json.JSONDecoder()
            json_buffer = ""
            for line in process.stdout:
                json_buffer += line
                while json_buffer.strip():
                    json_buffer = json_buffer.lstrip()
                    if not json_buffer.startswith("{"):
                        json_buffer = json_buffer[json_buffer.find("{"):] \
                            if "{" in json_buffer else ""
                        if not json_buffer:
                            break
                    try:
                        message, consumed = decoder.raw_decode(json_buffer)
                    except json.JSONDecodeError:
                        if len(json_buffer) > 1_000_000:
                            print(f"Gazebo pose message for {self.model!r} exceeded 1 MB; skipping it.")
                            json_buffer = ""
                        break
                    json_buffer = json_buffer[consumed:]
                    try:
                        if self._model_pattern:
                            pose = parse_numbered_model_pose(message, self._model_pattern)
                        else:
                            pose = parse_model_pose_message(json.dumps(message), self.model)
                    except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
                        print(f"Could not read Gazebo pose message for {self.model!r}: {exc}")
                        continue
                    if pose is not None:
                        with self._condition:
                            if pose.model != self._active_model:
                                print(f"Tracking Gazebo model {pose.model!r}.")
                            self._active_model = pose.model
                            self._pose = pose
                            self._pose_at = time.monotonic()
                            self._condition.notify_all()
                    elif self._model_pattern:
                        with self._condition:
                            if self._active_model is not None:
                                print(f"Waiting for Gazebo model family {self.model_prefix!r}.")
                            self._active_model = None
                            self._pose = None
                            self._pose_at = None
                            self._condition.notify_all()
            process.wait()
            process.stdout.close()
            if self._process is process:
                self._process = None
            if not self._stop.is_set():
                print(f"Gazebo pose subscriber exited (status {process.returncode}); retrying in 1s.")
                self._stop.wait(1.0)

    def wait_for_stable_pose(
        self,
        timeout: float,
        stable_duration: float = 2.0,
        max_drift: float = 0.05,
    ) -> tuple[ModelPose, float]:
        deadline = time.monotonic() + timeout
        stable_since = None
        anchor_position = None
        stable_pose = None
        stable_pose_at = None
        stable_model = None
        with self._condition:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(
                        f"Could not capture a stable startup pose for model {self.model!r} "
                        f"on {self.topic} within {timeout:g}s."
                    )
                self._condition.wait(min(remaining, 0.1))
                if self._pose is None or self._pose_at is None:
                    continue
                if time.monotonic() - self._pose_at > 1.5:
                    stable_since = None
                    anchor_position = None
                    continue
                if self._pose.model != stable_model:
                    stable_model = self._pose.model
                    anchor_position = self._pose.position
                    stable_since = self._pose_at
                elif anchor_position is None or math.dist(self._pose.position, anchor_position) > max_drift:
                    anchor_position = self._pose.position
                    stable_since = self._pose_at
                stable_pose = self._pose
                stable_pose_at = self._pose_at
                if stable_since is not None and stable_pose_at - stable_since >= stable_duration:
                    return stable_pose, stable_pose_at

    def latest_pose(self) -> tuple[ModelPose | None, float | None]:
        with self._lock:
            return self._pose, self._pose_at

    def active_model(self) -> str | None:
        with self._lock:
            return self._active_model

    def close(self) -> None:
        self._stop.set()
        process = self._process
        if process is not None and process.poll() is None:
            process.terminate()
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)


class ContactMonitor:
    """Read the active model's Gazebo Contacts topics concurrently."""

    def __init__(
        self,
        topics: list[str],
        world: str,
        model_prefix: str | None = None,
    ):
        self.world = world
        self.model_prefix = model_prefix
        self.last_contact_at: float | None = None
        self.last_contact_topic: str | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._desired_topics: set[str] = set()
        self._processes: dict[str, subprocess.Popen[str]] = {}
        self._threads: dict[str, threading.Thread] = {}
        self.set_topics([] if model_prefix else topics)

    def set_model(self, model: str | None) -> None:
        if self.model_prefix is None:
            return
        topics = [] if model is None else contact_topics_for_model(self.world, model)
        self.set_topics(topics)

    def set_topics(self, topics: list[str]) -> None:
        desired = set(dict.fromkeys(topics))
        with self._lock:
            removed = self._desired_topics - desired
            added = desired - self._desired_topics
            self._desired_topics = desired
            processes = [self._processes.pop(topic) for topic in removed if topic in self._processes]
            removed_threads = [self._threads.pop(topic) for topic in removed if topic in self._threads]
            for topic in removed:
                if self.last_contact_topic == topic:
                    self.last_contact_at = None
                    self.last_contact_topic = None
            new_threads = []
            for topic in added:
                thread = threading.Thread(target=self._subscribe, args=(topic,), daemon=True)
                self._threads[topic] = thread
                new_threads.append(thread)
        for process in processes:
            if process.poll() is None:
                process.terminate()
        for thread in removed_threads:
            thread.join(timeout=1.0)
        for thread in new_threads:
            thread.start()

    def _topic_is_desired(self, topic: str) -> bool:
        with self._lock:
            return topic in self._desired_topics

    def _subscribe(self, topic: str) -> None:
        while not self._stop.is_set() and self._topic_is_desired(topic):
            try:
                process = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", topic],
                    stdout=subprocess.PIPE,
                    text=True,
                    bufsize=1,
                )
            except OSError as exc:
                print(f"Gazebo contact subscription for {topic} could not start: {exc}; retrying.")
                self._stop.wait(1.0)
                continue

            with self._lock:
                if topic not in self._desired_topics:
                    process.terminate()
                else:
                    self._processes[topic] = process
            print(f"Listening for Gazebo contacts on {topic}.")
            assert process.stdout is not None
            for line in process.stdout:
                # A non-empty gz.msgs.Contacts message contains repeated Contact fields.
                if "contact {" in line and self._topic_is_desired(topic):
                    with self._lock:
                        self.last_contact_at = time.monotonic()
                        self.last_contact_topic = topic
            process.wait()
            process.stdout.close()
            with self._lock:
                if self._processes.get(topic) is process:
                    self._processes.pop(topic, None)
            if not self._stop.is_set() and self._topic_is_desired(topic):
                print(f"Gazebo contact subscriber for {topic} exited (status {process.returncode}); retrying in 1s.")
                self._stop.wait(1.0)
        with self._lock:
            if self._threads.get(topic) is threading.current_thread():
                self._threads.pop(topic, None)

    def active_topic(self, now: float, freshness: float = 0.5) -> str | None:
        with self._lock:
            last_contact_at = self.last_contact_at
            last_contact_topic = self.last_contact_topic
        if last_contact_at is not None and now - last_contact_at <= freshness:
            return last_contact_topic
        return None

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            processes = list(self._processes.values())
            threads = list(self._threads.values())
        for process in processes:
            if process.poll() is None:
                process.terminate()
        for process in processes:
            if process.poll() is None:
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        for thread in threads:
            thread.join(timeout=1.0)


@dataclass(frozen=True)
class SphericalOrigin:
    latitude_deg: float
    longitude_deg: float
    elevation_m: float
    heading_deg: float


class ActorPoseMonitor:
    """Track an actor from its ROS 2 geometry_msgs/Pose topic."""

    def __init__(self, topic: str, actor_name: str):
        try:
            import rclpy
            from geometry_msgs.msg import Pose
            from rclpy.executors import SingleThreadedExecutor
        except ImportError as exc:
            raise RuntimeError(
                "ROS 2 Python packages are unavailable. Source the ROS 2 environment "
                "and install the monitor's Python requirements."
            ) from exc

        self._rclpy = rclpy
        self.actor_name = actor_name
        self.topic = topic
        self._lock = threading.Lock()
        self._pose: tuple[float, float, float] | None = None
        self._updated_at: float | None = None
        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = rclpy.create_node("gm_actor_pose_monitor")
        self._subscription = self._node.create_subscription(
            Pose, self.topic, self._on_pose, 10
        )
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _on_pose(self, message) -> None:
        values = (
            float(message.position.x),
            float(message.position.y),
            float(message.position.z),
        )
        if all(math.isfinite(value) for value in values):
            with self._lock:
                self._pose = values
                self._updated_at = time.monotonic()

    def latest_pose(self) -> tuple[tuple[float, float, float] | None, float | None]:
        with self._lock:
            return self._pose, self._updated_at

    def close(self) -> None:
        self._executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=1.0)
        self._executor.remove_node(self._node)
        self._node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()


def load_spherical_origin(world_sdf: str) -> SphericalOrigin:
    try:
        root = ElementTree.parse(Path(world_sdf)).getroot()
    except (OSError, ElementTree.ParseError) as exc:
        raise RuntimeError(f"Could not read world SDF {world_sdf!r}: {exc}") from exc

    spherical = root.find("./world/spherical_coordinates")
    if spherical is None or spherical.findtext("world_frame_orientation") != "ENU":
        raise RuntimeError("The world SDF must define ENU spherical coordinates.")

    try:
        origin = SphericalOrigin(
            latitude_deg=float(spherical.findtext("latitude_deg")),
            longitude_deg=float(spherical.findtext("longitude_deg")),
            elevation_m=float(spherical.findtext("elevation")),
            heading_deg=float(spherical.findtext("heading_deg", "0")),
        )
    except (TypeError, ValueError) as exc:
        raise RuntimeError("The world SDF has invalid spherical-coordinate values.") from exc
    if not all(math.isfinite(value) for value in (
            origin.latitude_deg, origin.longitude_deg, origin.elevation_m, origin.heading_deg)):
        raise RuntimeError("The world SDF has non-finite spherical-coordinate values.")
    if not -90.0 <= origin.latitude_deg <= 90.0 or not -180.0 <= origin.longitude_deg <= 180.0:
        raise RuntimeError("The world SDF has latitude or longitude outside valid ranges.")
    return origin


def gazebo_position_to_gps(origin: SphericalOrigin, x: float, y: float, z: float) -> tuple[int, int, int]:
    heading = math.radians(origin.heading_deg)
    east = x * math.cos(heading) - y * math.sin(heading)
    north = x * math.sin(heading) + y * math.cos(heading)
    latitude = math.radians(origin.latitude_deg)
    sin_latitude = math.sin(latitude)
    wgs84_a = 6378137.0
    wgs84_e2 = 6.69437999014e-3
    denominator = math.sqrt(1.0 - wgs84_e2 * sin_latitude * sin_latitude)
    prime_vertical_radius = wgs84_a / denominator
    meridional_radius = wgs84_a * (1.0 - wgs84_e2) / denominator**3
    latitude_deg = origin.latitude_deg + math.degrees(north / (meridional_radius + origin.elevation_m))
    longitude_deg = origin.longitude_deg + math.degrees(
        east / ((prime_vertical_radius + origin.elevation_m) * math.cos(latitude))
    )
    altitude_m = origin.elevation_m + z
    return round(latitude_deg * 1e7), round(longitude_deg * 1e7), round(altitude_m * 1000.0)


async def send_actor_adsb(mavlink_direct, origin: SphericalOrigin, actor_name: str,
                          pose: tuple[float, float, float],
                          velocity: tuple[float, float, float]) -> None:
    lat, lon, altitude = gazebo_position_to_gps(origin, *pose)
    east_velocity, north_velocity, up_velocity = velocity
    horizontal_speed = math.hypot(east_velocity, north_velocity)
    heading = math.degrees(math.atan2(east_velocity, north_velocity)) % 360.0
    callsign = actor_name.upper().encode("ascii", errors="replace")[:8].decode("ascii")
    icao_address = zlib.crc32(actor_name.encode("utf-8")) & 0xFFFFFF or 1
    from mavsdk_grpc.mavlink_direct import MavlinkMessage

    fields = {
        "ICAO_address": icao_address,
        "lat": lat,
        "lon": lon,
        "altitude_type": 0,
        "altitude": altitude,
        "heading": round(heading * 100.0),
        "hor_velocity": min(round(horizontal_speed * 100.0), 0xFFFF),
        "ver_velocity": max(-0x8000, min(round(up_velocity * 100.0), 0x7FFF)),
        "callsign": callsign,
        "emitter_type": 14,
        "tslc": 0,
        "flags": 31,
        "squawk": 0,
    }
    await mavlink_direct.send_message(
        MavlinkMessage(
            "ADSB_VEHICLE", 245, 190, 0, 0,
            json.dumps(fields),
        )
    )


def mavsdk_connection_address(endpoint: str) -> str:
    for scheme in ("udpin", "udpout", "tcpin", "tcpout"):
        prefix = f"{scheme}:"
        if endpoint.startswith(prefix) and not endpoint.startswith(f"{scheme}://"):
            return f"{scheme}://{endpoint[len(prefix):]}"
    return endpoint


class MavsdkTelemetry:
    """Keep MAVSDK telemetry streams in a thread-safe snapshot for the CLI loop."""

    def __init__(self, endpoint: str, timeout: float | None):
        self.endpoint = mavsdk_connection_address(endpoint)
        self.timeout = timeout
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._snapshot = {
            "connected": False,
            "armed": False,
            "speed": None,
            "last_velocity_at": None,
            "landed_state": None,
            "attitude": None,
            "rc_values": None,
        }
        self._error: BaseException | None = None
        self._loop = None
        self._mavlink_direct = None
        self._thread = threading.Thread(
            target=self._thread_main, name="mavsdk-telemetry", daemon=True
        )

    def start(self) -> None:
        self._thread.start()
        if not self._ready.wait(self.timeout):
            self.close()
            raise RuntimeError(
                f"No MAVSDK autopilot connection received within {self.timeout:g}s."
            )
        self.raise_if_failed()

    def _thread_main(self) -> None:
        try:
            asyncio.run(self._run())
        except BaseException as exc:
            self._error = exc
            self._ready.set()

    async def _run(self) -> None:
        try:
            from mavsdk_grpc import System
        except ImportError as exc:
            raise RuntimeError(
                "Missing MAVSDK dependency. Install with: "
                "python3 -m pip install -r requirements.txt"
            ) from exc

        drone = System()
        await drone.connect(system_address=self.endpoint)
        self._loop = asyncio.get_running_loop()
        self._mavlink_direct = drone.mavlink_direct
        print(f"Connecting to PX4 over MAVSDK at {self.endpoint} …")

        async def wait_for_connection() -> None:
            async for state in drone.core.connection_state():
                if state.is_connected:
                    self._update(connected=True)
                    return

        await asyncio.wait_for(wait_for_connection(), timeout=self.timeout)
        print("Connected to PX4 through MAVSDK.")
        self._ready.set()

        tasks = [
            asyncio.create_task(self._watch_connection(drone)),
            asyncio.create_task(self._watch_armed(drone)),
            asyncio.create_task(self._watch_velocity(drone)),
            asyncio.create_task(self._watch_landed_state(drone)),
            asyncio.create_task(self._watch_attitude(drone)),
            asyncio.create_task(self._watch_rc_channels(drone, "RC_CHANNELS")),
            asyncio.create_task(self._watch_rc_channels(drone, "RC_CHANNELS_RAW")),
        ]
        stop_task = asyncio.create_task(self._wait_for_stop())
        done, pending = await asyncio.wait(
            [*tasks, stop_task], return_when=asyncio.FIRST_COMPLETED
        )
        for task in done:
            if task is not stop_task:
                exception = task.exception()
                if exception is not None:
                    raise exception
                if not self._stop.is_set():
                    raise RuntimeError("A MAVSDK telemetry stream ended unexpectedly.")
        for task in pending:
            task.cancel()
        for task in pending:
            with suppress(asyncio.CancelledError):
                await task

    async def _watch_connection(self, drone) -> None:
        async for state in drone.core.connection_state():
            if state.is_connected:
                self._update(connected=True)
            else:
                self._update(
                    connected=False,
                    armed=False,
                    speed=None,
                    last_velocity_at=None,
                    landed_state=None,
                    attitude=None,
                    rc_values=None,
                )

    async def _wait_for_stop(self) -> None:
        while not self._stop.is_set():
            await asyncio.sleep(0.1)

    def _update(self, **values) -> None:
        with self._lock:
            self._snapshot.update(values)

    async def _watch_armed(self, drone) -> None:
        async for armed in drone.telemetry.armed():
            self._update(armed=armed)

    async def _watch_velocity(self, drone) -> None:
        async for velocity in drone.telemetry.velocity_ned():
            speed = math.sqrt(
                velocity.north_m_s ** 2
                + velocity.east_m_s ** 2
                + velocity.down_m_s ** 2
            )
            self._update(speed=speed, last_velocity_at=time.monotonic())

    async def _watch_landed_state(self, drone) -> None:
        state_values = {
            "UNKNOWN": 0, "ON_GROUND": 1, "IN_AIR": 2,
            "TAKING_OFF": 3, "LANDING": 4,
        }
        async for state in drone.telemetry.landed_state():
            self._update(landed_state=state_values.get(state.name))

    async def _watch_attitude(self, drone) -> None:
        async for attitude in drone.telemetry.attitude_euler():
            self._update(attitude={
                "roll": math.radians(attitude.roll_deg),
                "pitch": math.radians(attitude.pitch_deg),
                "yaw": math.radians(attitude.yaw_deg),
            })

    async def _watch_rc_channels(self, drone, message_name: str) -> None:
        async for message in drone.mavlink_direct.message(message_name):
            fields = json.loads(message.fields_json)
            channel_fields = ("chan1_raw", "chan2_raw", "chan4_raw")
            missing = [field for field in channel_fields if field not in fields]
            if missing:
                raise RuntimeError(
                    f"MAVSDK {message_name} message omitted channel field(s): "
                    f"{', '.join(missing)}"
                )
            channels = {
                "roll": int(fields["chan1_raw"]),
                "pitch": int(fields["chan2_raw"]),
                "yaw": int(fields["chan4_raw"]),
            }
            self._update(rc_values=channels)

    def snapshot(self) -> dict:
        with self._lock:
            return dict(self._snapshot)

    def raise_if_failed(self) -> None:
        if self._error is not None:
            raise RuntimeError(f"MAVSDK telemetry failed: {self._error}") from self._error

    def send_actor(self, origin: SphericalOrigin, actor_name: str,
                   pose: tuple[float, float, float],
                   velocity: tuple[float, float, float]) -> None:
        if self._loop is None or self._mavlink_direct is None:
            raise RuntimeError("MAVSDK is not connected; cannot send ADS-B actor report.")
        future = asyncio.run_coroutine_threadsafe(
            send_actor_adsb(self._mavlink_direct, origin, actor_name, pose, velocity),
            self._loop,
        )
        future.result(timeout=3.0)

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)


def make_pose_request(
    model: str,
    x: float,
    y: float,
    z: float,
    yaw: float,
    orientation: tuple[float, float, float, float] | None = None,
) -> str:
    # Pose uses a quaternion. A yaw-only rotation has q=(cos(yaw/2), 0, 0, sin(yaw/2)).
    # A zero yaw is sent as a plain identity quaternion using the same request
    # format that has been verified to reposition the model in the running
    # Gazebo instance.
    if orientation is not None:
        orientation_text = (
            f"w: {orientation[0]:.9f} x: {orientation[1]:.9f} "
            f"y: {orientation[2]:.9f} z: {orientation[3]:.9f}"
        )
    elif abs(math.radians(yaw)) < 1e-9:
        orientation_text = "w: 1"
    else:
        half_yaw = math.radians(yaw) / 2.0
        qw, qz = math.cos(half_yaw), math.sin(half_yaw)
        orientation_text = f"w: {qw:.9f} x: 0 y: 0 z: {qz:.9f}"
    return (
        f'name: {json.dumps(model)} '
        f'position {{ x: {x:g} y: {y:g} z: {z:g} }} '
        f'orientation {{ {orientation_text} }}'
    )


def move_model(
    config: Config,
    model: str,
    x: float,
    y: float,
    z: float,
    yaw: float,
    orientation: tuple[float, float, float, float] | None = None,
) -> None:
    if not shutil.which("gz"):
        raise RuntimeError("Gazebo CLI 'gz' was not found. Source your Gazebo environment first.")
    service = f"/world/{config.world}/set_pose"
    request = make_pose_request(model, x, y, z, yaw, orientation)
    command = [
        "gz", "service", "-s", service,
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", str(config.service_timeout),
        "--req", request,
    ]
    print(f"Moving model {model!r} in world {config.world!r} to x={x:g}, y={y:g}, z={z:g}, yaw={yaw:g}° …")
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=config.service_timeout / 1000 + 3)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Gazebo set_pose request timed out.") from exc
    output = (result.stdout + result.stderr).strip()
    if result.returncode != 0:
        raise RuntimeError(output or f"gz service exited with status {result.returncode}.")
    if "data: true" not in output.lower() and "true" not in output.lower():
        raise RuntimeError(f"Gazebo did not confirm the pose change. Response: {output or '(empty)'}")
    print(f"Gazebo confirmed the pose change. {output}".rstrip())


def set_overlay_status(url: str, text: str) -> None:
    if not url:
        return
    request = Request(
        url,
        data=json.dumps({"text": text}).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urlopen(request, timeout=0.5) as response:
            response.read()
    except OSError as exc:
        print(f"Video overlay status unavailable: {exc}")


def parse_move(parts: list[str]) -> tuple[float, float, float, float]:
    if len(parts) not in (4, 5):
        raise ValueError("Usage: move X Y Z [YAW_DEGREES]")
    try:
        values = [float(part) for part in parts[1:]]
    except ValueError as exc:
        raise ValueError("Coordinates and yaw must be numbers.") from exc
    if len(values) == 3:
        values.append(0.0)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Coordinates and yaw must be finite numbers.")
    return values[0], values[1], values[2], values[3]


def send_px4_shell_command(session: str, command: str) -> str:
    if not re.fullmatch(r"oulu_px4_[A-Za-z0-9_-]+", session):
        raise ValueError("PX4 shell access requires an oulu_px4_* tmux session.")
    if not command or any(char in command for char in "\r\n\x00"):
        raise ValueError("Enter one non-empty PX4 shell command on a single line.")
    if not shutil.which("tmux"):
        raise RuntimeError("tmux is not installed. Install it with: sudo apt install tmux")

    target = f"{session}:0.0"
    try:
        subprocess.run(["tmux", "has-session", "-t", session], check=True,
                       capture_output=True, text=True, timeout=2.0)
        before = subprocess.run(
            ["tmux", "capture-pane", "-p", "-t", target, "-S", "-200"],
            check=True, capture_output=True, text=True, timeout=2.0,
        ).stdout
        if not re.search(r"(?m)^\s*pxh>\s*$", before):
            raise RuntimeError(
                f"tmux session {session!r} is not at a PX4 shell prompt."
            )
        subprocess.run(
            ["tmux", "send-keys", "-t", target, "-l", f" {command}"],
            check=True, capture_output=True, text=True, timeout=2.0,
        )
        subprocess.run(
            ["tmux", "send-keys", "-t", target, "Enter"],
            check=True, capture_output=True, text=True, timeout=2.0,
        )
        deadline = time.monotonic() + 30.0
        output = ""
        while time.monotonic() < deadline:
            output = subprocess.run(
                ["tmux", "capture-pane", "-p", "-t", target, "-S", "-200"],
                check=True, capture_output=True, text=True, timeout=2.0,
            ).stdout
            if re.search(r"(?m)^\s*pxh>\s*$", output):
                return "\n".join(output.splitlines()[-20:])
            time.sleep(0.1)
        raise RuntimeError(
            "PX4 shell did not return to its prompt within 30 seconds. "
            "The command may still be running; check the attached PX4 terminal."
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError(f"Could not communicate with PX4 tmux session: {exc}") from exc


def stick_deflection(value) -> float:
    """Map an RC channel value to a stick deflection magnitude.

    ``RC_CHANNELS`` carries PWM values centred near 1500 microseconds while
    ``RC_CHANNELS_RAW`` carries 0..16383 centred near 8000; both are normalised
    here to a plain deflection magnitude.
    """
    value = float(value)
    if value > 4000.0:
        # RC_CHANNELS_RAW carries 0..16383 centred near 8000.
        return abs(value - 8000.0)
    # RC_CHANNELS carries PWM values centred near 1500 (microseconds).
    return abs(value - 1500.0)


def axis_deflection(rc_values, axis: str) -> float:
    if not rc_values:
        return 0.0
    return stick_deflection(rc_values.get(axis) or 0)


def manual_controller_responsive(config: Config, axis_state: dict, attitude, now: float) -> bool:
    """Return True when manual stick input had an effect on the vehicle attitude.

    The app tracks the roll, pitch and yaw axes in ``axis_state``. An axis
    counts as responsive when stick input was applied and the vehicle attitude
    moved by more than ``attitude_threshold`` afterwards. The controller is
    considered unresponsive when no manual input produced an attitude response.
    """
    if attitude is None:
        # Without attitude telemetry nothing can be said to have responded.
        return False
    saw_input = False
    any_axis_responded = False
    for axis in MANUAL_AXES:
        state = axis_state[axis]
        recent_input = state["input_active"] or (now - state["input_time"]) <= config.response_window
        if not recent_input:
            continue
        saw_input = True
        if state["responded"]:
            any_axis_responded = True
    if not saw_input:
        # Without a deliberate input during this check, no response can be observed.
        return False
    return any_axis_responded


def run(config: Config) -> int:
    if not shutil.which("gz"):
        raise RuntimeError("Gazebo CLI 'gz' was not found. Source your Gazebo environment first.")
    actor_origin = load_spherical_origin(config.world_sdf) if config.world_sdf else None
    telemetry = MavsdkTelemetry(config.mavlink, config.heartbeat_timeout)
    telemetry.start()
    pose_monitor = ModelPoseMonitor(config.world, config.model)
    pose_monitor.start()
    try:
        home_pose, _ = pose_monitor.wait_for_stable_pose(30.0)
    except (RuntimeError, OSError):
        pose_monitor.close()
        telemetry.close()
        raise
    print(
        f"Captured stable startup home pose for {home_pose.model!r} after PX4 connected: "
        f"x={home_pose.position[0]:g}, y={home_pose.position[1]:g}, z={home_pose.position[2]:g}."
    )
    print("Ready. Commands: move X Y Z [YAW_DEGREES], status, cancel, simulate rc-loss|clear, help, quit")
    print(
        f"Auto-recovery: away from startup position, {config.stopped_duration:g}s stationary, "
        f"then contact and an unresponsive manual-control check start a "
        f"{config.countdown}s countdown to return home."
    )
    try:
        actor_monitor = (
            ActorPoseMonitor(config.actor_topic, config.actor_name)
            if config.actor_name
            else None
        )
    except RuntimeError:
        telemetry.close()
        pose_monitor.close()
        raise
    contact_monitor = ContactMonitor(
        config.contact_topics,
        config.world,
        config.contact_model_prefix,
    )
    contact_monitor.set_model(pose_monitor.active_model())
    if actor_monitor is not None:
        print(f"Listening for ROS 2 actor poses on {config.actor_topic}.")
    armed = False
    landed_state = None
    speed = None
    last_velocity_at = None
    recovery_deadline = None
    attitude = None
    rc_values = None
    failed_input_checks = 0
    recovery_started = False
    last_countdown_value = None
    overlay_clear_deadline = None
    stationary_since = None
    stationary_anchor_position = None
    manual_check_deadline = None
    manual_check_topic = None
    axis_state = {
        axis: {
            "deflection": 0.0,
            "input_active": False,
            "input_time": 0.0,
            "attitude_ref": None,
            "responded": False,
        }
        for axis in MANUAL_AXES
    }
    previous_actor_pose = None
    previous_actor_pose_at = None
    next_actor_report_at = 0.0
    next_actor_report_warning_at = 0.0
    actor_pose_warning_at = time.monotonic() + 5.0
    actor_pose_warning_shown = False
    actor_report_started = False
    stdin_open = True
    simulated_interference = False
    px4_connected = True

    def publish_overlay(text: str) -> None:
        visible_text = "RC SIGNAL INTERFERENCE" if simulated_interference else text
        set_overlay_status(config.overlay_url, visible_text)

    try:
        while True:
            telemetry.raise_if_failed()
            current_telemetry = telemetry.snapshot()
            armed = current_telemetry["armed"]
            speed = current_telemetry["speed"]
            last_velocity_at = current_telemetry["last_velocity_at"]
            attitude = current_telemetry["attitude"]
            rc_values = current_telemetry["rc_values"]
            connected = current_telemetry["connected"]
            new_landed_state = current_telemetry["landed_state"]
            now = time.monotonic()
            if connected != px4_connected:
                px4_connected = connected
                if connected:
                    print("PX4 reconnected through MAVSDK.")
                    publish_overlay("")
                else:
                    print("PX4 MAVLink connection lost; waiting for PX4 to reconnect.")
                    if manual_check_deadline is not None or recovery_deadline is not None:
                        print("Cancelling automatic recovery while PX4 is disconnected.")
                    manual_check_deadline = None
                    manual_check_topic = None
                    recovery_deadline = None
                    recovery_started = False
                    failed_input_checks = 0
                    last_countdown_value = None
                    stationary_since = None
                    stationary_anchor_position = None
                    previous_actor_pose = None
                    previous_actor_pose_at = None
                    publish_overlay("WAITING FOR PX4 CONNECTION")
            if new_landed_state is not None and new_landed_state != landed_state:
                landed_state = new_landed_state

            if manual_check_deadline is not None and rc_values is not None:
                for axis in MANUAL_AXES:
                    deflection = axis_deflection(rc_values, axis)
                    state = axis_state[axis]
                    if deflection > config.input_threshold:
                        if not state["input_active"]:
                            state["input_active"] = True
                            state["deflection"] = deflection
                            state["input_time"] = now
                            state["attitude_ref"] = dict(attitude) if attitude is not None else None
                    elif state["input_active"]:
                        state["input_active"] = False

            if attitude is not None:
                for axis in MANUAL_AXES:
                    state = axis_state[axis]
                    if (manual_check_deadline is None or not state["input_active"]
                            or state["attitude_ref"] is None):
                        continue
                    change = abs(attitude[axis] - state["attitude_ref"][axis])
                    if axis == "yaw":
                        change = abs((change + math.pi) % (2 * math.pi) - math.pi)
                    if change > config.attitude_threshold:
                        state["responded"] = True

            now = time.monotonic()
            if (px4_connected and actor_monitor is not None and actor_origin is not None
                    and now >= next_actor_report_at):
                actor_pose, actor_pose_at = actor_monitor.latest_pose()
                if actor_pose is not None and actor_pose_at is not None and now - actor_pose_at <= ACTOR_POSE_TIMEOUT:
                    velocity = (0.0, 0.0, 0.0)
                    if previous_actor_pose is not None and previous_actor_pose_at is not None:
                        elapsed = actor_pose_at - previous_actor_pose_at
                        if elapsed > 0.0:
                            velocity = tuple(
                                (current - previous) / elapsed
                                for current, previous in zip(actor_pose, previous_actor_pose)
                            )
                    try:
                        telemetry.send_actor(actor_origin, config.actor_name, actor_pose, velocity)
                        previous_actor_pose = actor_pose
                        previous_actor_pose_at = actor_pose_at
                        if not actor_report_started:
                            print(f"Sending Gazebo actor {config.actor_name!r} to PX4 as ADSB_VEHICLE.")
                            actor_report_started = True
                    except Exception as exc:
                        if now >= next_actor_report_warning_at:
                            print(f"Could not send Gazebo actor report to PX4: {exc}")
                            next_actor_report_warning_at = now + 5.0
                    next_actor_report_at = now + ACTOR_REPORT_INTERVAL
                else:
                    if not actor_pose_warning_shown and now >= actor_pose_warning_at:
                        print(f"No fresh pose found for Gazebo actor {config.actor_name!r}; "
                              f"not receiving ROS 2 poses on {config.actor_topic}; "
                              f"not sending ADSB_VEHICLE yet.")
                        actor_pose_warning_shown = True
                    next_actor_report_at = now + 0.5

            velocity_fresh = last_velocity_at is not None and now - last_velocity_at <= 1.5
            model_pose, model_pose_at = pose_monitor.latest_pose()
            contact_monitor.set_model(pose_monitor.active_model())
            pose_fresh = model_pose is not None and model_pose_at is not None \
                and now - model_pose_at <= 1.5
            contact_active_topic = contact_monitor.active_topic(now)
            if not pose_fresh or model_pose is None:
                stationary_since = None
                stationary_anchor_position = None
            else:
                distance_from_home = math.dist(model_pose.position, home_pose.position)
                if distance_from_home <= config.home_radius:
                    stationary_since = None
                    stationary_anchor_position = None
                    manual_check_deadline = None
                    manual_check_topic = None
                    failed_input_checks = 0
                    if recovery_deadline is not None:
                        print("Drone is already at its startup position; cancelling recovery move.")
                        publish_overlay("RECOVERY CANCELLED - AT HOME")
                        overlay_clear_deadline = now + 5
                    recovery_deadline = None
                    recovery_started = False
                elif not px4_connected:
                    stationary_since = None
                    stationary_anchor_position = None
                elif (manual_check_deadline is None and not recovery_started
                      and recovery_deadline is None):
                    is_slow = velocity_fresh and speed is not None and speed <= config.moving_speed
                    if is_slow and contact_active_topic is not None:
                        if stationary_anchor_position is None or (
                            math.dist(model_pose.position, stationary_anchor_position)
                            > config.stationary_distance
                        ):
                            stationary_anchor_position = model_pose.position
                            stationary_since = now
                        elif stationary_since is not None \
                                and now - stationary_since >= config.stopped_duration:
                            manual_check_deadline = now + config.response_window
                            manual_check_topic = contact_active_topic
                            stationary_since = None
                            stationary_anchor_position = None
                            for state in axis_state.values():
                                state.update({
                                    "input_active": False,
                                    "input_time": 0.0,
                                    "attitude_ref": None,
                                    "responded": False,
                                })
                            print(
                                f"Contact on {contact_active_topic} and low speed persisted for "
                                f"{config.stopped_duration:g}s away from home. Checking manual control "
                                f"for {config.response_window:g}s."
                            )
                            publish_overlay("looks like drone is stuck, try moving sticks.")
                    else:
                        stationary_since = None
                        stationary_anchor_position = None
                else:
                    stationary_since = None
                    stationary_anchor_position = None

            if manual_check_deadline is not None and now >= manual_check_deadline:
                manual_check_deadline = None
                stationary_since = None
                stationary_anchor_position = None
                responsive = manual_controller_responsive(config, axis_state, attitude, now)
                if responsive:
                    failed_input_checks = 0
                    print("Manual control check passed: stick input changed the vehicle attitude.")
                    publish_overlay("MANUAL CONTROL RESPONSIVE - NO RECOVERY")
                    overlay_clear_deadline = now + 3
                else:
                    failed_input_checks += 1
                    if failed_input_checks >= config.failed_inputs:
                        recovery_started = True
                        recovery_deadline = now + config.countdown
                        last_countdown_value = None
                        overlay_clear_deadline = None
                        print(
                            f"Manual control on contact {manual_check_topic!r} produced no meaningful "
                            f"attitude response ({failed_input_checks} failed check(s)). Returning to "
                            f"startup pose in {config.countdown}s. Type 'cancel' to stop recovery."
                        )
                        publish_overlay(f"CONTROLLER UNRESPONSIVE - RECOVERY IN {config.countdown}s")
                    else:
                        print(
                            f"Manual control check failed ({failed_input_checks}/{config.failed_inputs}); "
                            "no attitude response detected. Monitoring again."
                        )
                        publish_overlay("MANUAL CONTROL UNRESPONSIVE - RETRYING")
                        overlay_clear_deadline = now + 3

            if recovery_deadline is not None:
                remaining = max(0, math.ceil(recovery_deadline - now))
                if remaining != last_countdown_value:
                    print(f"Recovery move in {remaining}…")
                    publish_overlay(f"CONTROLLER UNRESPONSIVE - RECOVERY IN {remaining}s")
                    last_countdown_value = remaining
                if remaining == 0:
                    publish_overlay("RECOVERY: RETURNING TO STARTUP POSE")
                    try:
                        model = pose_monitor.active_model()
                        if model is None:
                            raise RuntimeError("No matching Gazebo drone model is currently available.")
                        move_model(
                            config,
                            model,
                            *home_pose.position,
                            0.0,
                            orientation=home_pose.orientation,
                        )
                        publish_overlay("RECOVERY MOVE SENT")
                    except RuntimeError as exc:
                        print(f"Automatic recovery move failed: {exc}")
                        publish_overlay("RECOVERY MOVE FAILED")
                        recovery_started = False
                    overlay_clear_deadline = now + 5
                    recovery_deadline = None

            if overlay_clear_deadline is not None and now >= overlay_clear_deadline:
                publish_overlay("")
                overlay_clear_deadline = None

            if not stdin_open or not select.select([sys.stdin], [], [], 0.1)[0]:
                continue
            line = sys.stdin.readline()
            if not line:
                stdin_open = False
                print("\nCommand input closed; continuing telemetry monitoring.")
                continue
            parts = line.strip().split()
            if not parts:
                continue
            action = parts[0].lower()
            if action in ("quit", "exit", "q"):
                break
            if action in ("help", "?"):
                print("move X Y Z [YAW_DEGREES]  Move the active Gazebo model.\n"
                      "status                   Show latest speed and flight state.\n"
                      "cancel                   Cancel an active automatic recovery countdown.\n"
                      "px4 COMMAND             Run one command in the configured PX4 SITL shell.\n"
                      "simulate rc-loss        Show a software-only RC interference overlay.\n"
                      "simulate clear          Clear the simulated interference overlay.\n"
                      "quit                     Exit the app.")
            elif action == "status":
                model_pose, model_pose_at = pose_monitor.latest_pose()
                home_distance = (
                    math.dist(model_pose.position, home_pose.position)
                    if model_pose is not None and model_pose_at is not None
                    else None
                )
                print(
                    f"model={pose_monitor.active_model()}, "
                    f"armed={armed}, landed_state={landed_state}, "
                    f"home_distance={None if home_distance is None else round(home_distance, 2)} m, "
                    f"contact={contact_active_topic is not None}, "
                    f"manual_check_pending={manual_check_deadline is not None}, "
                    f"speed={None if speed is None else round(speed, 2)} m/s, "
                    f"failed_input_checks={failed_input_checks}"
                )
            elif action == "cancel":
                if recovery_deadline is not None:
                    recovery_deadline = None
                    recovery_started = False
                    failed_input_checks = 0
                    stationary_since = None
                    stationary_anchor_position = None
                    publish_overlay("RECOVERY CANCELLED")
                    overlay_clear_deadline = time.monotonic() + 5
                    print("Automatic recovery cancelled for this run.")
                else:
                    print("No automatic recovery countdown is active.")
            elif action == "simulate":
                if len(parts) != 2:
                    print("Usage: simulate rc-loss | simulate clear")
                elif parts[1].lower() == "rc-loss":
                    simulated_interference = True
                    publish_overlay("")
                    print("Software-only RC interference banner enabled. MAVLink and QGroundControl controls are unchanged.")
                elif parts[1].lower() == "clear":
                    simulated_interference = False
                    publish_overlay("")
                    print("Simulated interference banner cleared.")
                else:
                    print(f"Unknown simulation {parts[1]!r}. Use 'simulate rc-loss' or 'simulate clear'.")
            elif action == "px4":
                if not config.px4_tmux_session:
                    print("PX4 shell access is disabled; start the monitor with --px4-tmux-session.")
                    continue
                command = line.strip()[len(parts[0]):].strip()
                try:
                    print(send_px4_shell_command(config.px4_tmux_session, command))
                except (ValueError, RuntimeError) as exc:
                    print(f"PX4 shell command failed: {exc}")
            elif action == "move":
                try:
                    x, y, z, yaw = parse_move(parts)
                    model = pose_monitor.active_model()
                    if model is None:
                        raise RuntimeError("No matching Gazebo drone model is currently available.")
                    move_model(config, model, x, y, z, yaw)
                except (ValueError, RuntimeError) as exc:
                    print(f"Move failed: {exc}")
            else:
                print(f"Unknown command {action!r}. Type 'help'.")
    finally:
        simulated_interference = False
        publish_overlay("")
        telemetry.close()
        contact_monitor.close()
        pose_monitor.close()
        if actor_monitor is not None:
            actor_monitor.close()
        print("MAVSDK connection closed.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive MAVSDK-connected Gazebo model mover with crash recovery.")
    parser.add_argument("--mavlink", default="udpin://0.0.0.0:14550",
                        help="MAVSDK connection URL (default: udpin://0.0.0.0:14550)")
    parser.add_argument("--world", default="default", help="Gazebo world name (default: default)")
    parser.add_argument("--model", required=True, help="Gazebo model name to move")
    parser.add_argument("--actor", help="Gazebo actor/entity name to publish to PX4 as ADSB_VEHICLE")
    parser.add_argument("--world-sdf", help="World SDF containing ENU spherical coordinates (required with --actor)")
    parser.add_argument("--actor-topic", default="/walker/pose",
                        help="ROS 2 geometry_msgs/msg/Pose topic for actor position (default: /walker/pose)")
    parser.add_argument("--px4-tmux-session",
                        help="Local tmux session containing the PX4 SITL shell")
    parser.add_argument(
        "--heartbeat-timeout", type=float, default=None,
        help="Seconds to wait for PX4 heartbeat (default: wait indefinitely)",
    )
    parser.add_argument("--service-timeout", type=int, default=2000, help="Gazebo service timeout in milliseconds")
    parser.add_argument("--moving-speed", type=float, default=1.0,
                        help="Maximum speed in m/s considered stationary (default: 1.0)")
    parser.add_argument("--stopped-duration", type=float, default=10.0,
                        help="Seconds away from home that the drone must remain stationary (default: 10)")
    parser.add_argument("--home-radius", type=float, default=0.5,
                        help="Distance in metres from the startup pose considered home (default: 0.5)")
    parser.add_argument("--stationary-distance", type=float, default=0.25,
                        help="Maximum position drift in metres during the stationary check (default: 0.25)")
    parser.add_argument("--response-window", type=float, default=3.0,
                        help="Seconds to observe input and attitude response after contact (default: 3)")
    parser.add_argument("--input-threshold", type=float, default=50.0,
                        help="Stick deflection in PWM microseconds above centre that counts as input (default: 50)")
    parser.add_argument("--attitude-threshold", type=float, default=0.02,
                        help="Attitude change in radians that counts as a response (default: 0.02 ~= 1.1 deg)")
    parser.add_argument("--failed-inputs", type=int, default=1,
                        help="Consecutive failed manual-input checks before recovery starts (default: 1)")
    parser.add_argument("--countdown", type=int, default=10,
                        help="Seconds before returning the model to its startup pose (default: 10)")
    parser.add_argument("--overlay-url", default="http://127.0.0.1:8762/status",
                        help="Camera overlay status endpoint; empty string disables it")
    parser.add_argument(
        "--contact-topic", action="append", dest="contact_topics", default=None,
        help="Gazebo Contacts topic to monitor; repeat to monitor multiple topics. "
             "By default, numbered model names follow the active model's body and rotor sensors.",
    )
    args = parser.parse_args()
    if bool(args.actor) != bool(args.world_sdf):
        parser.error("--actor and --world-sdf must be provided together")
    model_match = re.fullmatch(r"(.+)_\d+", args.model)
    contact_model_prefix = (
        model_match.group(1)
        if args.contact_topics is None and model_match
        else None
    )
    contact_topics = args.contact_topics or contact_topics_for_model(args.world, args.model)
    if ((args.heartbeat_timeout is not None and args.heartbeat_timeout <= 0)
            or args.service_timeout <= 0 or args.countdown <= 0
            or args.response_window <= 0 or args.input_threshold <= 0 or args.attitude_threshold <= 0
            or args.failed_inputs <= 0 or args.moving_speed <= 0 or args.stopped_duration <= 0
            or args.home_radius <= 0 or args.stationary_distance <= 0):
        parser.error("timeouts, thresholds and recovery counts must be positive")
    try:
        return run(Config(
            mavlink=args.mavlink,
            world=args.world,
            model=args.model,
            heartbeat_timeout=args.heartbeat_timeout,
            service_timeout=args.service_timeout,
            moving_speed=args.moving_speed,
            response_window=args.response_window,
            input_threshold=args.input_threshold,
            attitude_threshold=args.attitude_threshold,
            failed_inputs=args.failed_inputs,
            countdown=args.countdown,
            overlay_url=args.overlay_url,
            stopped_duration=args.stopped_duration,
            home_radius=args.home_radius,
            stationary_distance=args.stationary_distance,
            contact_topics=contact_topics,
            contact_model_prefix=contact_model_prefix,
            actor_name=args.actor,
            world_sdf=args.world_sdf,
            actor_topic=args.actor_topic,
            px4_tmux_session=args.px4_tmux_session,
        ))
    except (RuntimeError, OSError) as exc:
        print(f"Startup failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
