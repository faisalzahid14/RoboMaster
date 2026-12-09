"""Run when OpenCV with aruco is installed: synthetic projected tag geometry."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import cv2
    from vision import TagDetector, image_array
except ImportError:
    cv2 = None
from core import load_config


def synthetic_marker(dictionary, tag_id):
    # OpenCV renamed this generator when introducing the ArucoDetector API.
    generate = (cv2.aruco.generateImageMarker if hasattr(cv2.aruco, "generateImageMarker")
                else cv2.aruco.drawMarker)
    return generate(dictionary, tag_id, 160)


@unittest.skipIf(cv2 is None, "OpenCV unavailable in this analysis environment")
class VisionTests(unittest.TestCase):
    def test_padded_rgb_and_mono_image(self):
        msg = SimpleNamespace(width=2, height=1, step=8, encoding="rgb8",
                              data=bytes([255, 0, 0, 0, 255, 0, 99, 99]))
        np.testing.assert_array_equal(image_array(msg), [[[0, 0, 255], [0, 255, 0]]])
        msg = SimpleNamespace(width=2, height=1, step=4, encoding="mono8", data=bytes([10, 20, 99, 99]))
        np.testing.assert_array_equal(image_array(msg), [[10, 20]])

    def test_projected_distorted_tag_right_bearing(self):
        from unittest.mock import Mock
        cfg = load_config(Path(__file__).resolve().parents[1]/"config.json")
        cfg["tag_edge_m"] = .065  # synthetic test fixture, not the user's measured tag
        detector = TagDetector(cfg)
        K = np.array([[900, 0, 640], [0, 900, 360], [0, 0, 1.]], float)
        D = np.array([-.2, .05, .001, -.001, 0])
        tvec = np.array([.20, -.01, 1.3])
        pts, _ = cv2.projectPoints(detector.object_points, np.array([2.9, .2, .1]), tvec, K, D)
        corners = pts.reshape(1, 4, 2).astype(np.float32)
        detector.detector = Mock()
        detector.detector.detectMarkers.return_value = ([corners], np.array([[cfg["tag_id"]]]), [])
        result = detector.detect(np.zeros((720, 1280, 3), np.uint8), K, D)
        self.assertIsNotNone(result)
        self.assertGreater(result[0], 0)
        self.assertAlmostEqual(result[0], np.arctan2(tvec[0], tvec[2]), places=5)

    def test_actual_marker_detection(self):
        cfg = load_config(Path(__file__).resolve().parents[1]/"config.json")
        detector = TagDetector(cfg)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)
        marker = synthetic_marker(dictionary, cfg["tag_id"])
        image = np.full((720, 1280), 255, np.uint8)
        image[280:440, 760:920] = marker
        K = np.array([[900, 0, 640], [0, 900, 360], [0, 0, 1.]], float)
        result = detector.detect(image, K, np.zeros(5))
        self.assertIsNotNone(result)
        self.assertGreater(result[0], 0)

    def test_bearing_without_known_tag_size(self):
        cfg = load_config(Path(__file__).resolve().parents[1]/"config.json")
        cfg["tag_edge_m"] = None
        detector = TagDetector(cfg)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)
        marker = synthetic_marker(dictionary, cfg["tag_id"])
        image = np.full((720, 1280), 255, np.uint8)
        image[280:440, 760:920] = marker
        K = np.array([[900, 0, 640], [0, 900, 360], [0, 0, 1.]], float)
        result = detector.detect(image, K, np.zeros(5))
        self.assertIsNotNone(result)
        self.assertGreater(result[0], 0)
        self.assertIsNone(result[1])


if __name__ == "__main__":
    unittest.main()
