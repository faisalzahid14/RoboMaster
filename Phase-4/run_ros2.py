#!/usr/bin/env python3
"""ROS 2 driver adapter. Preview is default and creates NO velocity publisher."""
import argparse
import math
import time
import traceback

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range

from core import (BearingEKF, CubicPath, GoalHold, body_increment, goal, goal_errors,
                  load_config, local_pose, safety_state, tracking_command, wrap)
from recording import Recorder
from vision import TagDetector, image_array


def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
    if not math.isfinite(norm) or abs(norm-1) > .05:
        raise ValueError("Odometry quaternion is not normalized")
    result = np.array([p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y),
                                           1-2*(q.y*q.y+q.z*q.z))])
    if not np.isfinite(result).all():
        raise ValueError("Nonfinite odometry pose")
    return result


class Experiment(Node):
    def __init__(self, args, cfg):
        super().__init__("right_cubic_bearing_ekf")
        self.args, self.cfg = args, cfg
        self.ekf, self.path, self.hold = BearingEKF(cfg), CubicPath(cfg), GoalHold()
        self.detector = TagDetector(cfg)
        mode = "physical" if args.enable_motion else "preview"
        self.rec = Recorder(args.output, args.run, cfg, mode)
        self.pub = self.create_publisher(Twist, cfg["topics"]["cmd_vel"], 1) if args.enable_motion else None
        self.info = None
        self.raw = self.origin = self.previous_pose = None
        self.last_odom_stamp = None
        self.odom_time = self.tof_time = self.tag_time = -math.inf
        self.tag_stamp = None
        self.last_frame_stamp = -math.inf
        self.tof = None
        self.latest_detection = None
        self.last_update = -math.inf
        self.updates = self.frames = self.detections = self.rejections = 0
        self.created = self.last_tick = time.monotonic()
        self.started_at = None
        self.active = 0.
        self.pause_since = None
        self.state = "WAIT_SENSORS"
        self.done = False
        self.cmd = np.zeros(3)
        self.next_print = 0.
        self.last_warning = -math.inf
        self.last_range_stamp = -math.inf
        topics = cfg["topics"]
        self.create_subscription(CameraInfo, topics["camera_info"], self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, topics["image"], self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, topics["odom"], self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Range, topics["range"], self.on_range, qos_profile_sensor_data)
        self.create_timer(.1, self.tick)
        expected, _ = self.ekf.bearing_model()
        self.get_logger().info(f"Mode={mode}; goal={goal(cfg)}; start bearing={math.degrees(expected):.1f} deg RIGHT-positive")
        self.get_logger().info(f"Saving to {self.rec.folder}")

    def ros_seconds(self):
        return self.get_clock().now().nanoseconds*1e-9

    def fresh_stamp(self, value, max_age):
        age = self.ros_seconds()-value
        return value > 0 and -.05 <= age <= max_age

    def warn(self, text):
        now = time.monotonic()
        if now-self.last_warning >= 2:
            self.get_logger().warning(text)
            self.last_warning = now

    def on_info(self, msg):
        if msg.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
            self.warn("Camera distortion model is unsupported; need pinhole plumb_bob/rational_polynomial")
            return
        if not np.isfinite(msg.k).all() or msg.k[0] <= 0 or msg.k[4] <= 0:
            self.warn("CameraInfo is uncalibrated")
            return
        self.info = msg

    def on_range(self, msg):
        if self.done:
            return
        value, ts = float(msg.range), stamp(msg)
        if not self.fresh_stamp(ts, self.cfg["max_sensor_age_s"]) or ts <= self.last_range_stamp:
            return
        if math.isfinite(value) and msg.min_range <= value <= msg.max_range:
            self.tof, self.tof_time = value, time.monotonic()
            self.last_range_stamp = ts
            if self.args.enable_motion and value <= self.cfg["tof_abort_m"]:
                self.finish("ABORT_TOF")

    def on_odom(self, msg):
        if self.done:
            return
        ts = stamp(msg)
        if not self.fresh_stamp(ts, self.cfg["max_sensor_age_s"]):
            self.warn("Old/zero odometry timestamp; check driver stamps and clock")
            return
        if self.last_odom_stamp is not None and ts <= self.last_odom_stamp:
            return  # Duplicates never refresh odometry freshness.
        try:
            current = pose(msg)
            if self.origin is not None:
                dt = ts-self.last_odom_stamp
                u = body_increment(self.previous_pose, current, dt)
                self.ekf.predict(u, dt)
                self.rec.event(self.ekf, t=time.monotonic()-self.created,
                               event="predict", stamp=ts, dt=dt, vx=u[0], vy=u[1], wz=u[2])
            self.raw = self.previous_pose = current
            self.last_odom_stamp = ts
            self.odom_time = time.monotonic()
        except ValueError as exc:
            self.warn(str(exc))
            self.finish("ABORT_ODOMETRY")

    def on_image(self, msg):
        if self.done:
            return
        self.frames += 1
        ts = stamp(msg)
        if ts <= self.last_frame_stamp or not self.fresh_stamp(ts, self.cfg["max_image_delay_s"]):
            self.warn("Ignoring duplicate/old image; check image timestamps and transport delay")
            return
        self.last_frame_stamp = ts
        info = self.info
        if info is None or (msg.width, msg.height) != (info.width, info.height):
            self.warn("Need CameraInfo with calibration matching image width/height")
            return
        try:
            detection = self.detector.detect(image_array(msg), info.k, info.d)
        except (ValueError, RuntimeError) as exc:
            self.warn(str(exc))
            return
        if detection is None:
            return
        self.detections += 1
        now = time.monotonic()
        bearing, depth = detection
        self.latest_detection = (now, bearing, ts, depth)
        if self.origin is None:
            self.tag_time, self.tag_stamp = now, ts
            return
        if now-self.last_update < self.cfg["bearing_period_s"]:
            return
        if abs(ts-self.last_odom_stamp) > self.cfg["max_measurement_skew_s"]:
            self.warn("Camera/odometry timestamps differ too much for bearing correction")
            return
        result = self.ekf.correct(bearing)
        self.last_update = now
        self.rec.event(self.ekf, t=now-self.created, event="bearing", stamp=ts, camera_depth_m=depth, **result)
        if result["accepted"]:
            self.tag_time, self.tag_stamp = now, ts
            self.updates += 1
        else:
            self.rejections += 1

    def command(self, u=None):
        self.cmd = np.zeros(3) if u is None else np.asarray(u, float)
        if not np.isfinite(self.cmd).all():
            self.cmd = np.zeros(3)
            raise ValueError("Invalid command")
        if self.pub is not None and rclpy.ok():
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = map(float, self.cmd)
            self.pub.publish(msg)

    def finish(self, reason):
        if not self.done:
            self.state, self.done = reason, True
            self.command()
            self.get_logger().info(reason)

    def initialize_origin(self, now):
        self.origin = self.raw.copy()
        self.previous_pose = self.raw.copy()
        self.started_at = now
        self.tag_time, self.tag_stamp = now, self.latest_detection[2]

    def tick(self):
        if self.done:
            return
        now = time.monotonic()
        elapsed = now-self.created
        dt = now-self.last_tick
        self.last_tick = now
        # Count real tracking time, including any timer delay. A blocked timer
        # longer than 0.5 s aborts instead of silently dropping commanded time.
        if self.state == "TRACKING":
            self.active += dt
            if dt > .5:
                self.finish("ABORT_CONTROL_DELAY")
        oa, ta, ra = now-self.odom_time, now-self.tag_time, now-self.tof_time
        if not self.done and elapsed > self.cfg["max_wall_s"]:
            self.finish("ABORT_WALL_TIMEOUT")
        if not self.done and self.origin is None:
            self.command()
            self.state = "WAIT_SENSORS"
            ready = (self.raw is not None and oa <= self.cfg["max_sensor_age_s"] and
                     ta <= self.cfg["max_tag_age_s"] and ra <= self.cfg["max_sensor_age_s"])
            if ready:
                h, _ = self.ekf.bearing_model()
                if abs(wrap(self.latest_detection[1]-h)) > .20:
                    self.state = "WAIT_START_BEARING"
                    self.warn("Tag bearing disagrees with measured start geometry/camera yaw")
                elif self.tof < self.cfg["start_clearance_m"]:
                    self.state = "WAIT_START_CLEARANCE"
                else:
                    self.initialize_origin(now)
                    self.state = "STARTED" if self.args.enable_motion else "MONITOR"
            if elapsed > 20 and self.origin is None and self.args.enable_motion:
                self.finish("ABORT_START_TIMEOUT")
        elif not self.done and not self.args.enable_motion:
            self.state = "MONITOR"
            self.command()
        elif not self.done:
            decision = safety_state(self.cfg, self.tof, oa, ta, ra, self.active)
            if decision.startswith("PAUSE"):
                self.command()
                self.hold.since = None
                if self.pause_since is None:
                    self.pause_since = now
                if now-self.pause_since >= self.cfg["max_pause_s"]:
                    self.finish("ABORT_"+decision[6:]+"_LOST")
                else:
                    self.state = decision
            elif decision.startswith("ABORT"):
                self.finish(decision)
            else:
                self.pause_since = None
                if self.hold.check(self.ekf.x, self.active, now, self.cfg):
                    self.finish("GOAL_REACHED")
                else:
                    self.state = "TRACKING"
                    self.command(tracking_command(self.ekf.x, self.active, self.tof, self.cfg, self.path))
        if not self.args.enable_motion and elapsed >= self.args.preview_seconds and not self.done:
            self.finish("PREVIEW_COMPLETE")
        odom = local_pose(self.raw, self.origin) if self.origin is not None else np.full(3, np.nan)
        self.rec.trace(self.ekf, odom, self.path.sample(self.active), self.cmd,
                       t=elapsed, active_s=self.active, state=self.state,
                       odom_stamp=self.last_odom_stamp, tag_stamp=self.tag_stamp,
                       tof=self.tof, odom_age=oa, tag_age=ta, tof_age=ra, updates=self.updates)
        if now >= self.next_print:
            ep, eh = goal_errors(self.ekf.x, self.cfg)
            measured = math.degrees(self.latest_detection[1]) if self.latest_detection else float("nan")
            expected, _ = self.ekf.bearing_model()
            self.get_logger().info(
                f"{self.state} active={self.active:.1f}s pose={np.round(self.ekf.x,3)} "
                f"goal_error={ep:.3f}m/{math.degrees(eh):.1f}deg "
                f"bearing measured/expected={measured:.1f}/{math.degrees(expected):.1f}deg "
                f"frames/tags/updates={self.frames}/{self.detections}/{self.updates} "
                f"ages odom/tag/tof={oa:.2f}/{ta:.2f}/{ra:.2f}s")
            self.next_print = now+1.


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default="config.json")
    p.add_argument("--output", default="runs")
    p.add_argument("--run", default="preview")
    p.add_argument("--enable-motion", action="store_true")
    p.add_argument("--preview-seconds", type=float, default=20.)
    args, ros_args = p.parse_known_args()
    cfg = load_config(args.config)
    if args.enable_motion and not cfg["setup_measured"]:
        p.error("Enter YOUR measured setup in config.json and set setup_measured=true before motion")
    if args.enable_motion and args.run == "preview":
        p.error("Use a counted run label, e.g. --run run01")
    if not math.isfinite(args.preview_seconds) or args.preview_seconds <= 0:
        p.error("preview-seconds must be positive and finite")
    rclpy.init(args=ros_args)
    node = None
    try:
        node = Experiment(args, cfg)
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        if node is not None:
            node.finish("MANUAL_STOP")
    except Exception:
        if node is not None:
            node.finish("ABORT_EXCEPTION")
        traceback.print_exc()
        raise
    finally:
        if node is not None:
            # Publish multiple zero messages; driver command watchdog is still required.
            for _ in range(10):
                node.command()
                time.sleep(.05)
            node.rec.close(node.state if node.done else "INTERRUPTED")
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
