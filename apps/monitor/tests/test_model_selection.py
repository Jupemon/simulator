import re
import unittest

from gm_app import contact_topics_for_model, parse_numbered_model_pose


class ModelSelectionTests(unittest.TestCase):
    def test_selects_highest_numbered_matching_model(self):
        message = {
            "pose": [
                {
                    "name": f"x500_mono_cam_{instance}",
                    "position": {"x": instance, "y": 2, "z": 3},
                    "orientation": {"w": 1, "x": 0, "y": 0, "z": 0},
                }
                for instance in (0, 1, 12)
            ] + [
                {
                    "name": "x500_mono_cam_99_extra",
                    "position": {"x": 99, "y": 2, "z": 3},
                    "orientation": {"w": 1, "x": 0, "y": 0, "z": 0},
                }
            ],
        }

        pose = parse_numbered_model_pose(message, re.compile(r"^x500_mono_cam_(\d+)$"))

        self.assertIsNotNone(pose)
        self.assertEqual(pose.model, "x500_mono_cam_12")
        self.assertEqual(pose.position, (12.0, 2.0, 3.0))

    def test_no_matching_model_returns_none(self):
        pose = parse_numbered_model_pose(
            {"pose": []},
            re.compile(r"^x500_mono_cam_(\d+)$"),
        )

        self.assertIsNone(pose)

    def test_contact_topics_use_active_model_suffix(self):
        topics = contact_topics_for_model("default", "x500_mono_cam_27")

        self.assertEqual(len(topics), 5)
        self.assertTrue(all("/model/x500_mono_cam_27/" in topic for topic in topics))


if __name__ == "__main__":
    unittest.main()
