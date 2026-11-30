"""ROS-independent motion, cubic reference, bearing EKF, and controller.

World: x forward at start, y left, heading positive anticlockwise.
Camera bearing is RIGHT positive. Q is per-sample body-velocity covariance.
Adapted from the supplied Waleed Afzaal Phase 4 project; see README.
"""
import json
import math
from pathlib import Path

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_config(path):
    cfg = json.loads(Path(path).read_text())
    validate(cfg)
    return cfg


def goal(cfg):
    theta = math.radians(cfg["goal_heading_deg"])
    distance = cfg["front_gap_m"] + cfg["centre_to_front_m"]
    return np.array([cfg["tag_xy_m"][0] - distance * math.cos(theta),
                     cfg["tag_xy_m"][1] - distance * math.sin(theta), theta])


def validate(cfg):
    # Validate recursively so NaN/Infinity in JSON never reach motor commands.
    def finite(value):
        if isinstance(value, dict):
            return all(finite(v) for v in value.values())
        if isinstance(value, list):
            return all(finite(v) for v in value)
        return not isinstance(value, (float, int)) or math.isfinite(value)
    if not finite(cfg):
        raise ValueError("Configuration must contain only finite numbers")
    for key in ("tag_xy_m", "camera_offset_xy_m"):
        if len(cfg[key]) != 2:
            raise ValueError(key + " must have two entries")
    for key in ("velocity_noise_std", "initial_std"):
        if len(cfg[key]) != 3 or min(cfg[key]) <= 0:
            raise ValueError(key + " must contain three positive values")
    positive = ("front_gap_m", "centre_to_front_m", "duration_s",
                "bearing_noise_std_rad", "innovation_gate_rad", "nis_gate",
                "bearing_period_s", "max_vx_mps", "max_vy_mps", "max_wz_radps",
                "position_tolerance_m", "heading_tolerance_rad", "goal_hold_s",
                "max_active_s", "max_wall_s", "tof_abort_m", "tof_slow_m",
                "near_box_speed_mps", "start_clearance_m", "max_sensor_age_s",
                "max_tag_age_s", "max_image_delay_s", "max_measurement_skew_s",
                "max_pause_s")
    if any(cfg[k] <= 0 for k in positive):
        raise ValueError("Durations, noise, tolerances and limits must be positive")
    if not cfg["tof_abort_m"] < cfg["tof_slow_m"] < cfg["start_clearance_m"]:
        raise ValueError("Require tof_abort < tof_slow < start_clearance")
    if not cfg["duration_s"] < cfg["max_active_s"] < cfg["max_wall_s"]:
        raise ValueError("Require duration < max_active < max_wall")
    families = {"25h9": 35, "36h11": 587}
    if cfg.get("tag_family", "36h11") not in families:
        raise ValueError("Supported AprilTag families: 25h9 and 36h11")
    if not isinstance(cfg["tag_id"], int) or not 0 <= cfg["tag_id"] < families[cfg.get("tag_family", "36h11")]:
        raise ValueError("Tag ID is outside the configured AprilTag dictionary")
    if cfg.get("tag_edge_m") is not None and cfg["tag_edge_m"] <= 0:
        raise ValueError("Tag edge must be positive, or null until measured")
    for key in ("robot_length_m", "robot_width_m"):
        if key in cfg and cfg[key] <= 0:
            raise ValueError(key+" must be positive")
    if abs(cfg["goal_heading_deg"]) >= 70 or goal(cfg)[0] < 0.30:
        raise ValueError("This x-monotone cubic needs goal x >= 0.30 and |heading| < 70 deg")
    if not isinstance(cfg["setup_measured"], bool):
        raise ValueError("setup_measured must be true or false")


def motion(state, control, dt):
    state, control = np.asarray(state, float), np.asarray(control, float)
    if state.shape != (3,) or control.shape != (3,):
        raise ValueError("Expected [x,y,heading] and [vx,vy,wz]")
    if not np.isfinite(state).all() or not np.isfinite(control).all() or not 0 < dt <= .5:
        raise ValueError("Invalid motion input or dt (require 0 < dt <= 0.5)")
    x, y, theta = state
    vx, vy, wz = control
    c, s = math.cos(theta), math.sin(theta)
    out = np.array([x + (c*vx - s*vy)*dt,
                    y + (s*vx + c*vy)*dt, wrap(theta + wz*dt)])
    F = np.eye(3)
    F[0, 2] = (-s*vx - c*vy)*dt
    F[1, 2] = (c*vx - s*vy)*dt
    G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) * dt
    return out, F, G


def body_increment(previous, current, dt):
    if not 0 < dt <= .5:
        raise ValueError("Odometry interval must be 0 < dt <= 0.5")
    dx, dy = np.asarray(current[:2]) - np.asarray(previous[:2])
    c, s = math.cos(previous[2]), math.sin(previous[2])
    out = np.array([(c*dx+s*dy)/dt, (-s*dx+c*dy)/dt,
                    wrap(current[2]-previous[2])/dt])
    if not np.isfinite(out).all() or np.any(np.abs(out) > [.5, .5, 1.5]):
        raise ValueError("Invalid odometry increment or implausible jump")
    return out


def local_pose(pose, origin):
    dx, dy = np.asarray(pose[:2]) - np.asarray(origin[:2])
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return np.array([c*dx+s*dy, -s*dx+c*dy, wrap(pose[2]-origin[2])])


class CubicPath:
    """Cubic spatial y(x), with cubic timing x(t). Not a cubic in time for y.

    y(0)=y'(0)=0, y(X)=Y, y'(X)=tan(goal heading).
    Default theta_goal=0 gives y=Y*(3*u**2-2*u**3), as in the source ZIP.
    """
    def __init__(self, cfg):
        self.cfg = cfg
        self.end = goal(cfg)
        X, Y, heading = self.end
        m = math.tan(heading)
        self.a2 = (3*Y - m*X)/X**2
        self.a3 = (m*X - 2*Y)/X**3

    def sample(self, t):
        if not math.isfinite(t):
            raise ValueError("Reference time must be finite")
        T = self.cfg["duration_s"]
        tau = float(np.clip(t/T, 0, 1))
        u = 3*tau**2-2*tau**3
        x = self.end[0]*u
        xd = self.end[0]*6*tau*(1-tau)/T
        y = self.a2*x*x+self.a3*x*x*x
        slope = 2*self.a2*x+3*self.a3*x*x
        curvature_term = 2*self.a2+6*self.a3*x
        return np.array([x, y, math.atan(slope),
                         xd*math.sqrt(1+slope*slope),
                         xd*curvature_term/(1+slope*slope)])


class BearingEKF:
    def __init__(self, cfg):
        self.cfg = cfg
        self.x = np.zeros(3)
        self.P = np.diag(np.square(cfg["initial_std"]))
        self.Q = np.diag(np.square(cfg["velocity_noise_std"]))
        self.R = cfg["bearing_noise_std_rad"]**2

    def predict(self, control, dt):
        self.x, F, G = motion(self.x, control, dt)
        self.P = F @ self.P @ F.T + G @ self.Q @ G.T
        self.P = (self.P + self.P.T)/2

    def bearing_model(self, state=None):
        x, y, theta = self.x if state is None else state
        a, b = self.cfg["camera_offset_xy_m"]
        c, s = math.cos(theta), math.sin(theta)
        xc, yc = x+a*c-b*s, y+a*s+b*c
        dx, dy = np.asarray(self.cfg["tag_xy_m"]) - [xc, yc]
        r2 = dx*dx+dy*dy
        if r2 < .01:
            raise ValueError("Tag too close for bearing model")
        xcp, ycp = -a*s-b*c, a*c-b*s
        h = wrap(theta+math.radians(self.cfg["camera_yaw_deg"])-math.atan2(dy, dx))
        H = np.array([-dy/r2, dx/r2, 1+(dx*ycp-dy*xcp)/r2])
        return h, H

    def correct(self, z):
        if not math.isfinite(z):
            raise ValueError("Bearing must be finite")
        h, H = self.bearing_model()
        innovation = wrap(z-h)
        S = float(H @ self.P @ H + self.R)
        if not math.isfinite(S) or S <= 0:
            raise ValueError("Invalid innovation covariance")
        nis = innovation**2/S
        K = self.P @ H/S
        accepted = abs(innovation) <= self.cfg["innovation_gate_rad"] and nis <= self.cfg["nis_gate"]
        if accepted:
            self.x += K*innovation
            self.x[2] = wrap(self.x[2])
            A = np.eye(3)-np.outer(K, H)
            self.P = A @ self.P @ A.T + np.outer(K, K)*self.R
            self.P = (self.P + self.P.T)/2
        # K is the proposed gain even for a rejected observation.
        return dict(bearing=z, expected=h, innovation=innovation, S=S,
                    nis=nis, accepted=int(accepted), Kx=K[0], Ky=K[1], Ktheta=K[2])


def goal_errors(state, cfg):
    e = goal(cfg) - state
    return math.hypot(e[0], e[1]), abs(wrap(e[2]))


def safety_state(cfg, tof, odom_age, tag_age, tof_age, active):
    if tof is not None and math.isfinite(tof) and tof <= cfg["tof_abort_m"]:
        return "ABORT_TOF"
    if tof is None or not math.isfinite(tof) or tof_age > cfg["max_sensor_age_s"]:
        return "PAUSE_TOF"
    if odom_age > cfg["max_sensor_age_s"]:
        return "PAUSE_ODOM"
    if tag_age > cfg["max_tag_age_s"]:
        return "PAUSE_TAG"
    if active >= cfg["max_active_s"]:
        return "ABORT_ACTIVE_TIMEOUT"
    return "TRACKING"


def tracking_command(state, t, tof, cfg, path):
    if not np.isfinite(state).all():
        raise ValueError("Nonfinite estimated state")
    ref = path.sample(t)
    dx, dy = ref[:2]-state[:2]
    theta = state[2]
    c, s = math.cos(theta), math.sin(theta)
    along, side = c*dx+s*dy, -s*dx+c*dy
    eh = wrap(ref[2]-theta)
    # Project tangent feedforward into the actual robot frame.
    vx = float(np.clip(ref[3]*math.cos(eh)+.55*along, 0, cfg["max_vx_mps"]))
    vy = float(np.clip(ref[3]*math.sin(eh)+.45*side, -cfg["max_vy_mps"], cfg["max_vy_mps"]))
    wz = float(np.clip(ref[4]+1.2*eh, -cfg["max_wz_radps"], cfg["max_wz_radps"]))
    if along > cfg["position_tolerance_m"] and 0 < vx < .02:
        vx = min(.02, cfg["max_vx_mps"])
    speed = math.hypot(vx, vy)
    if tof < cfg["tof_slow_m"] and speed > cfg["near_box_speed_mps"]:
        scale = cfg["near_box_speed_mps"]/speed
        vx, vy = vx*scale, vy*scale
    return np.array([vx, vy, wz])


class GoalHold:
    def __init__(self):
        self.since = None

    def check(self, state, active, now, cfg):
        ep, eh = goal_errors(state, cfg)
        inside = (active >= .7*cfg["duration_s"] and
                  ep <= cfg["position_tolerance_m"] and eh <= cfg["heading_tolerance_rad"])
        if not inside:
            self.since = None
        elif self.since is None:
            self.since = now
        return inside and now-self.since >= cfg["goal_hold_s"]
