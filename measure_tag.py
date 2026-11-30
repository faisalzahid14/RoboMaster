#!/usr/bin/env python3
"""Stationary AprilTag-1/25h9 measurements. Creates NO velocity publisher."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range

from core import BearingEKF, goal, load_config, local_pose, wrap
from measurements import signature, tag_world_from_camera
from ros_topics import resolve_topics
from run_ros2 import pose, stamp
from vision import TagDetector, image_array


class Measure(Node):
    def __init__(self, args, cfg):
        super().__init__("stationary_apriltag_measurement")
        self.cfg, self.args = cfg, args
        if not args.no_auto_topics:
            resolve_topics(self, cfg, args.config)
        self.detector = TagDetector(cfg)
        self.info = None
        self.reference_pose = goal(cfg) if args.at_goal else np.zeros(3)
        self.expected, _ = BearingEKF(cfg).bearing_model(self.reference_pose)
        self.created = time.monotonic()
        self.next_print = self.created
        self.last_image_stamp = self.last_odom_stamp = self.last_range_stamp = -math.inf
        self.last_odom_time = self.last_range_time = -math.inf
        self.last_tag_time = -math.inf
        self.origin = None
        self.max_displacement = self.max_rotation = 0.
        self.frames = 0
        self.samples, self.ranges = [], []
        self.rows = []
        self.latest_problem = "Waiting for images, calibration, odometry, and range"
        self.done = False
        self.report = None
        t = cfg["topics"]
        self.create_subscription(CameraInfo, t["camera_info"], self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, t["image"], self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, t["odom"], self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Range, t["range"], self.on_range, qos_profile_sensor_data)
        self.create_timer(.2, self.tick)
        print("Stationary check at", "MARKED GOAL" if args.at_goal else "MARKED START", flush=True)
        print("Dictionary:", cfg["tag_family"], "ID:", cfg["tag_id"], "expected bearing:", round(math.degrees(self.expected), 2), "deg RIGHT-positive", flush=True)
        if cfg.get("tag_edge_m") is None:
            print("Tag size not entered: bearing available, metric distance unavailable. Run configure.py for range diagnostics.", flush=True)

    def fresh(self, ts, age):
        lag = self.get_clock().now().nanoseconds*1e-9-ts
        return ts > 0 and -.05 <= lag <= age

    def on_info(self, msg):
        if msg.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
            self.latest_problem = "Unsupported CameraInfo distortion model"
        elif np.isfinite(msg.k).all() and min(msg.k[0], msg.k[4]) > 0:
            self.info = msg
        else:
            self.latest_problem = "CameraInfo is uncalibrated; load matching 720p calibration"

    def on_odom(self, msg):
        ts = stamp(msg)
        if ts <= self.last_odom_stamp or not self.fresh(ts, self.cfg["max_sensor_age_s"]):
            return
        try:
            current = pose(msg)
        except ValueError as exc:
            self.latest_problem = str(exc)
            return
        if self.origin is None:
            self.origin = current
        delta = local_pose(current, self.origin)
        self.max_displacement = max(self.max_displacement, float(np.linalg.norm(delta[:2])))
        self.max_rotation = max(self.max_rotation, abs(delta[2]))
        self.last_odom_stamp, self.last_odom_time = ts, time.monotonic()

    def on_range(self, msg):
        ts, value = stamp(msg), float(msg.range)
        if ts <= self.last_range_stamp or not self.fresh(ts, self.cfg["max_sensor_age_s"]):
            return
        if math.isfinite(value) and msg.min_range <= value <= msg.max_range:
            self.ranges.append(value)
            self.last_range_stamp, self.last_range_time = ts, time.monotonic()

    def on_image(self, msg):
        self.frames += 1
        ts = stamp(msg)
        if ts <= self.last_image_stamp or not self.fresh(ts, self.cfg["max_image_delay_s"]):
            self.latest_problem = "Image timestamp old/zero/duplicate"
            return
        self.last_image_stamp = ts
        info = self.info
        if info is None or (msg.width, msg.height) != (info.width, info.height):
            self.latest_problem = "Waiting for matching-resolution calibrated CameraInfo"
            return
        try:
            image = image_array(msg)
            result = self.detector.detect(image, info.k, info.d)
        except (ValueError, cv2.error) as exc:
            self.latest_problem = str(exc)
            return
        if result is None:
            self.latest_problem = f"Target not detected in {self.cfg['tag_family']}; seen IDs={self.detector.last_seen_ids}"
            return
        bearing, depth = result
        self.last_tag_time = time.monotonic()
        self.samples.append(bearing)
        detail = self.detector.last_info
        xy = None
        if detail["translation"] is not None:
            xy = tag_world_from_camera(detail["translation"], self.cfg, self.reference_pose)
        self.rows.append(dict(stamp_s=ts, bearing_rad=bearing, camera_depth_m=depth,
                              tag_world_x_m=float(xy[0]) if xy is not None else None,
                              tag_world_y_m=float(xy[1]) if xy is not None else None,
                              mean_tag_edge_pixels=detail["side_pixels"]))
        self.latest_problem = "Target detected"
        if self.args.show:
            display = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
            cv2.polylines(display, [detail["corners"].astype(np.int32)], True, (0, 255, 0), 2)
            text = f"{self.cfg['tag_family']} ID {self.cfg['tag_id']} | bearing {math.degrees(bearing):+.2f} deg"
            cv2.putText(display, text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 0), 2)
            cv2.imshow("Stationary tag measurement - Q to stop", display)
            if cv2.waitKey(1) & 255 in (ord("q"), 27):
                self.done = True

    def tick(self):
        now = time.monotonic()
        if now >= self.next_print:
            measured = math.degrees(float(np.median(self.samples))) if self.samples else float("nan")
            metric = ""
            xy = [r for r in self.rows if r["tag_world_x_m"] is not None]
            if xy:
                x = float(np.median([r["tag_world_x_m"] for r in xy]))
                y = float(np.median([r["tag_world_y_m"] for r in xy]))
                metric = f" | camera tag estimate: forward={100*x:.1f}cm right={-100*y:.1f}cm (diagnostic)"
            tof = float(np.median(self.ranges)) if self.ranges else float("nan")
            print(f"frames={self.frames} detections={len(self.samples)} | bearing={measured:+.2f}deg expected={math.degrees(self.expected):+.2f}deg | ToF={100*tof:.1f}cm | {self.latest_problem}{metric}", flush=True)
            self.next_print = now+1
        if now-self.created >= self.args.seconds:
            self.done = True

    def save(self):
        import csv
        now = time.monotonic()
        problems = []
        residual = float(np.median([wrap(b-self.expected) for b in self.samples])) if self.samples else None
        if len(self.samples) < 5:
            problems.append("Need >=5 calibrated detections of the target")
        if now-self.last_tag_time > self.cfg["max_tag_age_s"]:
            problems.append("Target tag is no longer fresh/visible")
        if self.origin is None or now-self.last_odom_time > self.cfg["max_sensor_age_s"]:
            problems.append("Need fresh valid odometry")
        if not self.ranges or now-self.last_range_time > self.cfg["max_sensor_age_s"]:
            problems.append("Need fresh finite ToF readings")
        if self.max_displacement > .02 or self.max_rotation > .035:
            problems.append("Robot moved during stationary check")
        if residual is None or abs(residual) > .10:
            problems.append("Observed bearing differs from marked geometry/camera yaw by >0.10 rad")
        tof = float(np.median(self.ranges)) if self.ranges else None
        if self.args.at_goal and tof is not None and tof <= self.cfg["tof_abort_m"]+.02:
            problems.append("Goal ToF must exceed abort threshold by >2 cm; review sensor mounting/threshold")
        if not self.args.at_goal and tof is not None and tof < self.cfg["start_clearance_m"]:
            problems.append("Starting ToF clearance is below configured minimum")
        kind = "goal" if self.args.at_goal else "start"
        folder = Path(self.args.checks)
        folder.mkdir(parents=True, exist_ok=True)
        report = dict(kind=kind, ok=not problems, problems=problems, config_signature=signature(self.cfg),
                      timestamp_utc=datetime.now(timezone.utc).isoformat(),
                      detections=len(self.samples), frames=self.frames, tof_median_m=tof,
                      expected_bearing_rad=self.expected, median_bearing_residual_rad=residual,
                      max_odom_displacement_m=self.max_displacement, max_odom_rotation_rad=self.max_rotation,
                      camera_calibration=dict(width=self.info.width, height=self.info.height,
                                              K=list(self.info.k), D=list(self.info.d)) if self.info is not None else None,
                      note="Stationary diagnostics; camera metric position is not ground truth and is not fused into EKF")
        (folder/f"{kind}_check.json").write_text(json.dumps(report, indent=2)+"\n")
        with (folder/f"{kind}_tag_samples.csv").open("w", newline="") as f:
            fields = ["stamp_s", "bearing_rad", "camera_depth_m", "tag_world_x_m", "tag_world_y_m", "mean_tag_edge_pixels"]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(self.rows)
        print("\nSTATIONARY CHECK:", "PASS" if report["ok"] else "NEEDS ATTENTION")
        for problem in problems:
            print(" -", problem)
        print("Saved:", folder/f"{kind}_check.json")
        self.report = report
        return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default="config.json")
    p.add_argument("--seconds", type=float, default=15.)
    p.add_argument("--checks", default="setup")
    p.add_argument("--at-goal", action="store_true", help="Manually place robot centre at (1.36,-0.66), heading zero")
    p.add_argument("--show", action="store_true", help="Open annotated camera window; requires GUI-enabled OpenCV")
    p.add_argument("--no-auto-topics", action="store_true")
    args, ros_args = p.parse_known_args()
    if not math.isfinite(args.seconds) or not 2 <= args.seconds <= 120:
        p.error("seconds must be 2..120")
    cfg = load_config(args.config)
    rclpy.init(args=ros_args)
    node = None
    try:
        node = Measure(args, cfg)
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.save()
            node.destroy_node()
        if args.show:
            cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
