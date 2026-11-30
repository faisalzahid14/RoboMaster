"""Geometry and calibration-record helpers shared by setup tools."""
import hashlib
import json
import math
import numpy as np


def signature(cfg):
    keys = ("tag_xy_m", "tag_family", "tag_id", "tag_edge_m", "robot_length_m",
            "robot_width_m", "goal_heading_deg", "front_gap_m", "centre_to_front_m",
            "camera_offset_xy_m", "camera_yaw_deg", "tof_abort_m", "topics")
    data = {k: cfg.get(k) for k in keys}
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def tag_world_from_camera(translation, cfg, robot_pose):
    """Approximate horizontal tag coordinates for a level camera, diagnostic only.

    Optical x points right and z forward. Camera/body yaw is left-positive.
    Pitch/roll are assumed negligible; no metric reading is fused into the EKF.
    """
    right, _, forward = np.asarray(translation, float)
    yaw = math.radians(cfg["camera_yaw_deg"])
    a, b = cfg["camera_offset_xy_m"]
    body_x = a+forward*math.cos(yaw)+right*math.sin(yaw)
    body_y = b+forward*math.sin(yaw)-right*math.cos(yaw)
    x, y, theta = robot_pose
    return np.array([x+body_x*math.cos(theta)-body_y*math.sin(theta),
                     y+body_x*math.sin(theta)+body_y*math.cos(theta)])
