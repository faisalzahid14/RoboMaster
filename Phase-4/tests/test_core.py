import copy
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core import (BearingEKF, CubicPath, GoalHold, body_increment, goal, load_config,
                  local_pose, motion, safety_state, tracking_command, validate, wrap)
from replay import verify
from simulate import simulate

CFG = Path(__file__).resolve().parents[1]/"config.json"


class CoreTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(CFG)

    def test_right_path_and_endpoint_geometry(self):
        path = CubicPath(self.cfg)
        np.testing.assert_allclose(path.sample(0), np.zeros(5), atol=1e-14)
        end = path.sample(self.cfg["duration_s"])
        np.testing.assert_allclose(end[:3], [1.36, -.66, 0], atol=1e-14)
        np.testing.assert_allclose(end[3:], [0, 0], atol=1e-14)
        samples = np.array([path.sample(t) for t in np.linspace(0, self.cfg["duration_s"], 100)])
        self.assertTrue(np.all(samples[:, 1] <= 1e-14))
        self.assertTrue(np.all(samples[:, 2] <= 1e-14))
        self.assertAlmostEqual(self.cfg["tag_xy_m"][0]-end[0]-self.cfg["centre_to_front_m"], .15)

    def test_left_right_mirror(self):
        left = copy.deepcopy(self.cfg)
        left["tag_xy_m"][1] *= -1
        for t in np.linspace(0, 32, 100):
            a, b = CubicPath(self.cfg).sample(t), CubicPath(left).sample(t)
            np.testing.assert_allclose(a, b*np.array([1, -1, -1, 1, -1]), atol=1e-14)

    def test_nonzero_final_heading(self):
        self.cfg["goal_heading_deg"] = -20
        np.testing.assert_allclose(CubicPath(self.cfg).sample(32)[:3], goal(self.cfg), atol=1e-12)

    def test_motion_jacobians_against_finite_differences(self):
        x, u, dt, eps = np.array([.2, -.4, -.3]), np.array([.08, -.02, -.04]), .08, 1e-6
        _, F, G = motion(x, u, dt)
        for j in range(3):
            d = np.eye(3)[j]*eps
            np.testing.assert_allclose((motion(x+d, u, dt)[0]-motion(x-d, u, dt)[0])/(2*eps), F[:, j], atol=1e-9)
            np.testing.assert_allclose((motion(x, u+d, dt)[0]-motion(x, u-d, dt)[0])/(2*eps), G[:, j], atol=1e-9)

    def test_bearing_jacobian_with_camera_offsets(self):
        self.cfg["camera_offset_xy_m"] = [-.0335, .02]
        ekf = BearingEKF(self.cfg)
        ekf.x = np.array([1.2, -.3, -.2])
        _, H = ekf.bearing_model()
        for j in range(3):
            d = np.eye(3)[j]*1e-6
            dh = wrap(ekf.bearing_model(ekf.x+d)[0]-ekf.bearing_model(ekf.x-d)[0])/(2e-6)
            self.assertAlmostEqual(dh, H[j], places=8)

    def test_right_tag_bearing_positive(self):
        h, _ = BearingEKF(self.cfg).bearing_model()
        self.assertGreater(h, 0)

    def test_covariance_psd_and_measurement_reduces_bearing_variance(self):
        ekf = BearingEKF(self.cfg)
        for _ in range(100):
            ekf.predict([.08, 0, -.005], .05)
            h, H = ekf.bearing_model()
            before = H @ ekf.P @ H
            result = ekf.correct(h+.001)
            self.assertEqual(result["accepted"], 1)
            self.assertLessEqual(float(H @ ekf.P @ H), before+1e-12)
            self.assertGreater(np.linalg.eigvalsh(ekf.P).min(), 0)
            np.testing.assert_allclose(ekf.P, ekf.P.T, atol=1e-15)

    def test_outlier_does_not_change_filter(self):
        ekf = BearingEKF(self.cfg)
        x, P = ekf.x.copy(), ekf.P.copy()
        h, _ = ekf.bearing_model()
        self.assertEqual(ekf.correct(wrap(h+.8))["accepted"], 0)
        np.testing.assert_array_equal(ekf.x, x)
        np.testing.assert_array_equal(ekf.P, P)

    def test_wrapped_innovation(self):
        ekf = BearingEKF(self.cfg)
        ekf.x[2] = wrap(math.pi-ekf.bearing_model()[0]-.001)
        h, _ = ekf.bearing_model()
        self.assertLess(abs(ekf.correct(wrap(h+.002))["innovation"]), .003)

    def test_odometry_body_conversion(self):
        a = [2, 3, math.pi/2]
        b = [2, 3.01, math.pi/2+.002]
        np.testing.assert_allclose(body_increment(a, b, .1), [.1, 0, .02], atol=1e-13)
        np.testing.assert_allclose(local_pose(b, a), [.01, 0, .002], atol=1e-13)
        for dt in (0, -.1, 1):
            with self.assertRaises(ValueError):
                body_increment(a, b, dt)

    def test_limits_and_near_box_slowing(self):
        path = CubicPath(self.cfg)
        for t in np.linspace(0, 40, 50):
            for tof in (.3, 2.):
                u = tracking_command(np.array([0, 0, 0.]), t, tof, self.cfg, path)
                self.assertGreaterEqual(u[0], 0)
                self.assertLessEqual(u[0], self.cfg["max_vx_mps"]+1e-12)
                self.assertLessEqual(abs(u[1]), self.cfg["max_vy_mps"]+1e-12)
                self.assertLessEqual(abs(u[2]), self.cfg["max_wz_radps"]+1e-12)
                if tof == .3:
                    self.assertLessEqual(np.linalg.norm(u[:2]), self.cfg["near_box_speed_mps"]+1e-12)

    def test_safety_and_goal_hold(self):
        self.assertEqual(safety_state(self.cfg, .09, 0, 0, 0, 0), "ABORT_TOF")
        self.assertEqual(safety_state(self.cfg, 1., .6, 0, 0, 0), "PAUSE_ODOM")
        self.assertEqual(safety_state(self.cfg, 1., 0, .6, 0, 0), "PAUSE_TAG")
        self.assertEqual(safety_state(self.cfg, None, 0, 0, 0, 0), "PAUSE_TOF")
        hold = GoalHold()
        self.assertFalse(hold.check(goal(self.cfg), 1, 0, self.cfg))
        self.assertFalse(hold.check(goal(self.cfg), 30, 1, self.cfg))
        self.assertTrue(hold.check(goal(self.cfg), 30, 1.5, self.cfg))
        self.assertFalse(hold.check(np.zeros(3), 30, 2, self.cfg))

    def test_invalid_config_and_motion(self):
        bad = copy.deepcopy(self.cfg)
        bad["tag_xy_m"][0] = float("nan")
        with self.assertRaises(ValueError):
            validate(bad)
        for dt in (0, -.01, .6, float("nan")):
            with self.assertRaises(ValueError):
                motion([0, 0, 0], [0, 0, 0], dt)

    def test_simulation_and_exact_replay(self):
        with tempfile.TemporaryDirectory() as directory:
            folder, _, status = simulate(self.cfg, directory, "test", 672)
            self.assertEqual(status, "GOAL_REACHED")
            count, delta = verify(folder)
            self.assertGreater(count, 500)
            self.assertLess(delta, 1e-12)
            with (folder/"trace.csv").open() as f:
                row = list(csv.DictReader(f))[-1]
            self.assertEqual(row["mode"], "simulation")
            self.assertEqual(float(row["cmd_vx"]), 0)
            self.assertEqual(float(row["cmd_vy"]), 0)
            self.assertEqual(float(row["cmd_wz"]), 0)
            meta = json.loads((folder/"metadata.json").read_text())
            self.assertEqual(meta["mode"], "simulation")


if __name__ == "__main__":
    unittest.main()
