"""AprilTag bearing, with pinhole lens distortion correction.

Metric PnP diagnostics require a measured tag size; bearing does not.
"""
import math
import cv2
import numpy as np


class TagDetector:
    def __init__(self, cfg):
        self.cfg = cfg
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("OpenCV needs the aruco module (see README)")
        dictionaries = {"25h9": cv2.aruco.DICT_APRILTAG_25h9,
                        "36h11": cv2.aruco.DICT_APRILTAG_36h11}
        dictionary = cv2.aruco.getPredefinedDictionary(dictionaries[cfg.get("tag_family", "36h11")])
        # Older bindings expose DetectorParameters but require the factory to
        # initialize its native object. Direct construction can segfault when
        # assigning cornerRefinementMethod (observed with Ubuntu OpenCV 4.6).
        params = (cv2.aruco.DetectorParameters_create()
                  if hasattr(cv2.aruco, "DetectorParameters_create")
                  else cv2.aruco.DetectorParameters())
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = (cv2.aruco.ArucoDetector(dictionary, params)
                         if hasattr(cv2.aruco, "ArucoDetector") else None)
        self.dictionary, self.params = dictionary, params
        self.last_info = None
        self.last_seen_ids = []
        self.object_points = None
        if cfg.get("tag_edge_m") is not None:
            h = cfg["tag_edge_m"]/2
            self.object_points = np.array([[-h, h, 0], [h, h, 0],
                                           [h, -h, 0], [-h, -h, 0]], float)

    def detect(self, image, K, D):
        self.last_info = None
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)
        self.last_seen_ids = [] if ids is None else [int(v) for v in ids.ravel()]
        if ids is None:
            return None
        K = np.asarray(K, float).reshape(3, 3)
        D = np.asarray(D, float)
        if not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0, 0], K[1, 1]) <= 0:
            raise ValueError("Missing or invalid camera calibration")
        for pts, marker_id in zip(corners, ids.ravel()):
            if marker_id != self.cfg["tag_id"]:
                continue
            pts = np.asarray(pts, float).reshape(4, 2)
            # Centre of a perspective-projected square is the intersection of its
            # diagonals. Average corners is biased under perspective.
            ideal = cv2.undistortPoints(pts.reshape(-1, 1, 2), K, D).reshape(4, 2)
            p, q, r, s = ideal
            matrix = np.column_stack([r-p, -(s-q)])
            if abs(np.linalg.det(matrix)) < 1e-12:
                return None
            a, _ = np.linalg.solve(matrix, q-p)
            centre = p+a*(r-p)
            bearing = math.atan2(float(centre[0]), 1.0)
            depth = None
            translation = None
            if self.object_points is not None:
                ok, _, tvec = cv2.solvePnP(self.object_points, pts, K, D,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok and np.isfinite(tvec).all() and tvec[2, 0] > 0:
                    translation = tvec.ravel()
                    depth = float(translation[2])
            self.last_info = dict(corners=pts, translation=translation,
                                  side_pixels=float(np.linalg.norm(pts-np.roll(pts, -1, axis=0), axis=1).mean()))
            # Depth diagnostic ONLY; no range measurement enters the EKF.
            return bearing, depth
        return None


def image_array(msg):
    """Honor ROS Image.step (row padding), rgb8/bgr8/mono8 encoding."""
    channels = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(msg.encoding)
    if channels is None:
        raise ValueError("Supported image encodings: bgr8, rgb8, mono8")
    if msg.step < msg.width*channels:
        raise ValueError("Invalid image stride")
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    out = rows[:, :msg.width*channels].reshape(msg.height, msg.width, channels)
    if channels == 1:
        return out[:, :, 0]
    return cv2.cvtColor(out, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else out
