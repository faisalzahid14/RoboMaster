import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from core import goal, load_config, validate
from measurements import signature, tag_world_from_camera
from prepare_run import prepare
from ros_topics import select_topics
from start_driver import build_command


class SetupTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(ROOT/"config.json")

    def test_user_dimensions_and_front_gap(self):
        self.assertEqual(self.cfg["tag_family"], "25h9")
        self.assertEqual(self.cfg["tag_id"], 1)
        self.assertEqual(self.cfg["robot_length_m"], .32)
        self.assertEqual(self.cfg["robot_width_m"], .245)
        centre = goal(self.cfg)
        np.testing.assert_allclose(centre, [1.36, -.66, 0])
        self.assertAlmostEqual(centre[0]+.16, 1.52)
        self.assertAlmostEqual(1.67-(centre[0]+.16), .15)

    def test_25h9_id_bounds(self):
        self.cfg["tag_id"] = 35
        with self.assertRaises(ValueError):
            validate(self.cfg)

    def test_camera_world_sign_and_offset(self):
        c = self.cfg
        forward = c["tag_xy_m"][0]-c["camera_offset_xy_m"][0]
        right = -c["tag_xy_m"][1]+c["camera_offset_xy_m"][1]
        np.testing.assert_allclose(tag_world_from_camera([right, 0, forward], c, [0, 0, 0]), c["tag_xy_m"])

    def test_unique_topics_and_ambiguity(self):
        graph = [("/ep/odom", ["nav_msgs/msg/Odometry"]),
                 ("/ep/camera/image_raw", ["sensor_msgs/msg/Image"]),
                 ("/ep/camera/camera_info", ["sensor_msgs/msg/CameraInfo"]),
                 ("/ep/range_0", ["sensor_msgs/msg/Range"]),
                 ("/ep/cmd_vel", ["geometry_msgs/msg/Twist"])]
        selected, missing = select_topics(self.cfg, graph)
        self.assertEqual(missing, {})
        self.assertEqual(selected["image"], "/ep/camera/image_raw")
        self.assertEqual(selected["cmd_vel"], "/ep/cmd_vel")
        graph.append(("/other/odom", ["nav_msgs/msg/Odometry"]))
        _, missing = select_topics(self.cfg, graph)
        self.assertIn("odom", missing)

    def test_driver_launch_uses_supported_args_and_watchdog(self):
        with tempfile.TemporaryDirectory() as td:
            (Path(td)/"launch").mkdir()
            (Path(td)/"launch/main.launch").touch()
            args = {"model", "conn_type", "chassis", "camera", "tof_0", "video_resolution", "chassis_timeout"}
            command = build_command(td, args, "ap")
            self.assertIn("chassis_timeout:=0.5", command)
            self.assertIn("tof_0:=true", command)
            self.assertIn("video_resolution:=720", command)
            self.assertNotIn("arm:=false", command)
            with self.assertRaises(ValueError):
                build_command(td, args-{"chassis_timeout"}, "ap")

    def test_setup_rejects_stale_geometry_checks(self):
        with tempfile.TemporaryDirectory() as td:
            path, checks = Path(td)/"config.json", Path(td)/"checks"
            checks.mkdir()
            cfg = copy.deepcopy(self.cfg)
            cfg["tag_edge_m"] = .065  # test fixture only
            path.write_text(json.dumps(cfg))
            for name in ("start", "goal"):
                (checks/f"{name}_check.json").write_text(json.dumps(dict(ok=True, config_signature=signature(cfg))))
            result = prepare(path, checks)
            self.assertTrue(result["setup_measured"])
            cfg["tag_xy_m"][0] += .1
            path.write_text(json.dumps(cfg))
            with self.assertRaises(ValueError):
                prepare(path, checks)


if __name__ == "__main__":
    unittest.main()
