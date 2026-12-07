import io
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

# Import module from apps/drone
import importlib.util
import sys

MODULE_PATH = Path(__file__).resolve().parents[1] / "flight_state_snapshot.py"
SPEC = importlib.util.spec_from_file_location("flight_state_snapshot", MODULE_PATH)
mod = importlib.util.module_from_spec(SPEC)
assert SPEC and SPEC.loader
sys.modules[SPEC.name] = mod
SPEC.loader.exec_module(mod)


SAMPLE_FOOTPRINT = {
    "type": "Feature",
    "geometry": {
        "type": "Polygon",
        "coordinates": [[
            [25.456057774239127, 65.01212710600299],
            [25.463704553180236, 65.01730084337251],
            [25.472392237170027, 65.01501011958294],
            [25.464745458228975, 65.00983593828661],
            [25.456057774239127, 65.01212710600299],
        ]],
    },
}


class FlightStateSnapshotTests(unittest.TestCase):
    def test_point_in_polygon_inside_and_outside(self):
        rings = mod._extract_polygon_rings(SAMPLE_FOOTPRINT)
        self.assertEqual(len(rings), 1)
        boundary = {"rings": rings}
        # Center-ish point (inside)
        self.assertTrue(mod.point_in_boundary(25.464, 65.0135, boundary))
        # Clearly outside
        self.assertFalse(mod.point_in_boundary(25.40, 65.00, boundary))

    def test_load_boundary_from_footprint_file(self):
        with tempfile.TemporaryDirectory() as td:
            world = Path(td) / "Test.world"
            world.write_text("<sdf></sdf>", encoding="utf-8")
            (Path(td) / "world_footprint.geojson").write_text(json.dumps(SAMPLE_FOOTPRINT), encoding="utf-8")
            boundary = mod.load_boundary(str(world), "")
            self.assertIsNotNone(boundary)
            self.assertEqual(boundary["type"], "polygon")
            self.assertTrue(str(boundary["source"]).endswith("world_footprint.geojson"))

    def test_load_boundary_invalid_json_returns_none(self):
        with tempfile.TemporaryDirectory() as td:
            world = Path(td) / "Test.world"
            world.write_text("<sdf></sdf>", encoding="utf-8")
            (Path(td) / "world_footprint.geojson").write_text("{not json", encoding="utf-8")
            boundary = mod.load_boundary(str(world), "")
            self.assertIsNone(boundary)

    def test_parse_listener_output(self):
        text = """
TOPIC: vehicle_global_position instance 0 #1
timestamp: 388191026
timestamp_sample: 388191026 (0 us before timestamp)
lat: 65.0132639
lon: 25.4606944
alt: 16.82121
alt_ellipsoid: 36.0
terrain_alt: 7.9
lat_lon_valid: true
alt_valid: true
"""
        parsed = mod.parse_listener_output(text, "vehicle_global_position")
        self.assertTrue(parsed["ok"])
        self.assertAlmostEqual(parsed["data"]["lat"], 65.0132639)
        self.assertAlmostEqual(parsed["data"]["lon"], 25.4606944)
        self.assertEqual(parsed["data"]["lat_lon_valid"], True)

    def test_parse_listener_array_fields(self):
        text = """
TOPIC: vehicle_attitude instance 0 #1
q[0]: 0.86774
q[1]: -0.00340
q[2]: 0.00099
q[3]: 0.49700
"""
        parsed = mod.parse_listener_output(text, "vehicle_attitude")
        self.assertTrue(parsed["ok"])
        self.assertEqual(len(parsed["data"]["q"]), 4)
        self.assertAlmostEqual(parsed["data"]["q"][0], 0.86774)

    def test_parse_listener_bracketed_arrays_with_comment(self):
        text = """
TOPIC: vehicle_attitude
 vehicle_attitude
    timestamp: 615552000 (0.002000 seconds ago)
    timestamp_sample: 615552000 (0 us before timestamp)
    q: [-0.85563, 0.01815, 0.02420, 0.51671] (Roll: -0.3 deg, Pitch: -3.4 deg, Yaw: -62.2 deg)
    delta_q_reset: [0.99321, 0.00000, -0.00000, -0.11630]
    quat_reset_counter: 1

pxh> listener vehicle_angular_velocity 1
"""
        parsed = mod.parse_listener_output(text, "vehicle_attitude")
        self.assertTrue(parsed["ok"])
        q = parsed["data"]["q"]
        self.assertIsInstance(q, list)
        self.assertAlmostEqual(q[0], -0.85563)
        self.assertAlmostEqual(q[3], 0.51671)
        self.assertEqual(parsed["data"]["quat_reset_counter"], 1)

    def test_atomic_write_json(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "snap" / "state.json"
            mod.atomic_write_json(path, {"a": 1})
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["a"], 1)
            # overwrite
            mod.atomic_write_json(path, {"a": 2})
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["a"], 2)
            # no temp files left behind
            leftovers = list(path.parent.glob("*.tmp"))
            self.assertEqual(leftovers, [])

    def test_collect_snapshot_does_not_fabricate_missing_gps(self):
        collector = mock.Mock()
        collector.capture_listener.return_value = {"topic": "x", "ok": False, "error": "timeout"}
        collector.capture_param.return_value = {"name": "SYS_AUTOSTART", "ok": False, "error": "timeout"}
        with mock.patch.dict(os.environ, {"MAV_SYS_ID": "7"}, clear=False):
            snap = mod.collect_snapshot(
                drone_id="drone_1",
                origin_world_id="oulu_market_square",
                active_world_id=None,
                boundary_source="test",
                gazebo_pose={"x": 1.0, "y": 2.0, "z": 3.0},
                gps_from_gazebo=None,
                inside_before_exit=True,
                collector=collector,
                command_timeout=0.1,
            )
        self.assertIsNone(snap["position"]["latitude"])
        self.assertIsNone(snap["position"]["longitude"])
        self.assertIn("position.latitude/longitude", snap["telemetry_capture"]["missing_essential_fields"])
        self.assertFalse(snap["telemetry_capture"]["complete"])

    def test_collect_snapshot_uses_px4_global_position(self):
        def fake_listener(topic, count=1, timeout=None):
            data = {
                "vehicle_global_position": {"lat": 65.0132639, "lon": 25.4606944, "alt": 16.8, "alt_ellipsoid": 36.0, "terrain_alt": 7.9, "lat_lon_valid": True, "alt_valid": True},
                "vehicle_local_position": {"x": 1.0, "y": 2.0, "z": -3.0, "vx": 0.1, "vy": 0.2, "vz": 0.3, "heading": 1.04, "ref_lat": 65.0, "ref_lon": 25.0, "ref_alt": 7.0, "xy_valid": True, "z_valid": True, "v_xy_valid": True, "v_z_valid": True},
                "vehicle_attitude": {"q": [0.86774, -0.00340, 0.00099, 0.49700]},
                "vehicle_angular_velocity": {"xyz": [0.01, -0.02, 0.03]},
                "vehicle_status": {"arming_state": 2, "nav_state": 4, "nav_state_user_intention": 4, "failsafe": False},
                "vehicle_control_mode": {"flag_armed": True, "flag_multicopter_position_control_enabled": True, "flag_control_auto_enabled": False, "flag_control_offboard_enabled": False, "flag_control_position_enabled": True, "flag_control_velocity_enabled": True, "flag_control_attitude_enabled": True},
                "vehicle_land_detected": {"landed": False, "ground_contact": False, "maybe_landed": False, "at_rest": False},
                "vehicle_odometry": {"position": [1.0,2.0,-3.0], "q":[1,0,0,0], "velocity":[0.1,0.2,0.3], "angular_velocity":[0,0,0], "pose_frame":1, "velocity_frame":1, "quality":1},
            }.get(topic)
            if data is None:
                return {"topic": topic, "ok": False, "error": "missing"}
            return {"topic": topic, "ok": True, "data": data}
        collector = mock.Mock()
        collector.capture_listener.side_effect = fake_listener
        collector.capture_param.return_value = {"name": "SYS_AUTOSTART", "ok": True, "value": 4001}
        with mock.patch.dict(os.environ, {"MAV_SYS_ID": "1"}, clear=False):
            snap = mod.collect_snapshot(
                drone_id="drone_1",
                origin_world_id="oulu_market_square",
                active_world_id=None,
                boundary_source="test",
                gazebo_pose={"x": 296.2, "y": 154.7, "z": -8.8},
                gps_from_gazebo={"latitude": 65.0, "longitude": 25.0},
                inside_before_exit=True,
                collector=collector,
                command_timeout=0.1,
            )
        self.assertAlmostEqual(snap["position"]["latitude"], 65.0132639)
        self.assertEqual(snap["position"]["source"], "vehicle_global_position")
        self.assertTrue(snap["flight_state"]["was_armed"])
        self.assertEqual(snap["flight_state"]["was_airborne"], True)
        self.assertEqual(snap["flight_state"]["flight_mode"], "Hold")
        self.assertEqual(snap["px4"]["autostart"], 4001)
        self.assertTrue(snap["telemetry_capture"]["complete"])

    def test_gazebo_to_gps_uses_georef(self):
        georef = mod.compute_georef({"origin_lat": 65.0, "origin_lon": 25.0, "elevation": 0.0, "heading_deg": 0.0})
        gps = mod.gazebo_to_gps(georef, 0.0, 0.0)
        self.assertIsNotNone(gps)
        self.assertAlmostEqual(gps["latitude"], 65.0, places=6)
        self.assertAlmostEqual(gps["longitude"], 25.0, places=6)


if __name__ == "__main__":
    unittest.main()

class FlightStateSnapshotLoopTests(unittest.TestCase):
    def test_transition_triggers_snapshot_once_and_reentry_resets(self):
        # Sequence: inside, inside, outside, outside, inside, outside
        poses = [
            {"x": 0.0, "y": 0.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},
            {"x": 1.0, "y": 0.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},
            {"x": 99999.0, "y": 99999.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},  # outside
            {"x": 99999.0, "y": 99999.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},  # still outside
            {"x": 0.0, "y": 0.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},  # re-enter
            {"x": 100000.0, "y": 100000.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},  # outside again
        ]
        pose_iter = iter(poses)
        sleep_calls = {"n": 0}

        def fake_pose(model, timeout=5.0):
            try:
                return next(pose_iter)
            except StopIteration:
                raise KeyboardInterrupt()

        def fake_sleep(_seconds):
            sleep_calls["n"] += 1
            if sleep_calls["n"] > 100:
                raise KeyboardInterrupt()

        boundary = {"type": "polygon", "rings": [[[24.9,64.9],[25.1,64.9],[25.1,65.1],[24.9,65.1],[24.9,64.9]]], "source": "test"}
        georef = mod.compute_georef({"origin_lat": 65.0, "origin_lon": 25.0, "elevation": 0.0, "heading_deg": 0.0, "source": "test"})
        saved = []

        def fake_collect_snapshot(**kwargs):
            return {
                "drone_id": kwargs["drone_id"],
                "origin_world_id": kwargs["origin_world_id"],
                "active_world_id": kwargs["active_world_id"],
                "simulation_state": "outside",
                "position": {"latitude": 65.1, "longitude": 25.1},
                "orientation": {"quaternion": {"w":1,"x":0,"y":0,"z":0}},
                "telemetry_capture": {"missing_essential_fields": [], "complete": True},
            }

        def fake_atomic_write(path, payload):
            saved.append((str(path), payload))

        with mock.patch.object(mod, "read_gazebo_pose", side_effect=fake_pose), \
             mock.patch.object(mod, "load_boundary", return_value=boundary), \
             mock.patch.object(mod, "load_georef", return_value={"origin_lat":65.0,"origin_lon":25.0,"elevation":0.0,"heading_deg":0.0,"source":"test"}), \
             mock.patch.object(mod, "collect_snapshot", side_effect=fake_collect_snapshot), \
             mock.patch.object(mod, "atomic_write_json", side_effect=fake_atomic_write), \
             mock.patch.object(mod.time, "sleep", side_effect=fake_sleep), \
             mock.patch.dict(os.environ, {"DRONE_NAME": "drone_1", "GZ_WORLD": "oulu_market_square", "GZ_WORLD_SDF": "/tmp/fake.world"}, clear=False):
            argv = ["flight_state_snapshot.py", "--drone-id", "drone_1", "--gazebo-model", "x500_mono_cam_0", "--world-sdf", "/tmp/fake.world", "--world-id", "oulu_market_square", "--snapshot-path", "/tmp/drone_state_snapshot.json", "--pty-log", "/tmp/px4_pty_drone_1.log", "--poll-interval", "0.01", "--snapshot-retry-seconds", "0"]
            with mock.patch.object(sys, "argv", argv):
                try:
                    mod.main()
                except KeyboardInterrupt:
                    pass

        # Two exit transitions => two snapshots
        self.assertEqual(len(saved), 2)
        self.assertEqual(saved[0][1]["active_world_id"], None)
        self.assertEqual(saved[0][1]["origin_world_id"], "oulu_market_square")

    def test_no_snapshot_when_always_inside(self):
        poses = [
            {"x": 0.0, "y": 0.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},
            {"x": 1.0, "y": 1.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},
            {"x": 2.0, "y": 1.0, "z": 10.0, "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0, "heading_deg": 0.0},
        ]
        pose_iter = iter(poses)
        def fake_pose(model, timeout=5.0):
            try:
                return next(pose_iter)
            except StopIteration:
                raise KeyboardInterrupt()
        saved = []
        with mock.patch.object(mod, "read_gazebo_pose", side_effect=fake_pose), \
             mock.patch.object(mod, "load_boundary", return_value={"type":"polygon","rings":[[[24.9,64.9],[25.1,64.9],[25.1,65.1],[24.9,65.1],[24.9,64.9]]], "source":"test"}), \
             mock.patch.object(mod, "load_georef", return_value={"origin_lat":65.0,"origin_lon":25.0,"elevation":0.0,"heading_deg":0.0,"source":"test"}), \
             mock.patch.object(mod, "collect_snapshot", side_effect=AssertionError("should not collect")), \
             mock.patch.object(mod, "atomic_write_json", side_effect=lambda p, d: saved.append(d)), \
             mock.patch.object(mod.time, "sleep", side_effect=lambda s: None), \
             mock.patch.dict(os.environ, {"DRONE_NAME": "drone_1"}, clear=False):
            with mock.patch.object(sys, "argv", ["flight_state_snapshot.py", "--drone-id","drone_1","--gazebo-model","x","--world-sdf","/tmp/fake.world","--world-id","w","--snapshot-path","/tmp/s.json","--pty-log","/tmp/p.log","--poll-interval","0.01"]):
                try:
                    mod.main()
                except KeyboardInterrupt:
                    pass
        self.assertEqual(saved, [])
