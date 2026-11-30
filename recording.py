"""Consistent physical/simulated logs with full symmetric pose covariance."""
import csv
import json
import re
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


P_NAMES = ["Pxx", "Pxy", "Pxtheta", "Pyy", "Pytheta", "Pthetatheta"]
P_INDICES = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)]
TRACE_FIELDS = ["t", "active_s", "state", "mode", "odom_stamp", "tag_stamp",
                "odom_x", "odom_y", "odom_theta", "ekf_x", "ekf_y", "ekf_theta",
                *P_NAMES, "sigma_x", "sigma_y", "sigma_theta",
                "ref_x", "ref_y", "ref_theta", "cmd_vx", "cmd_vy", "cmd_wz",
                "tof", "odom_age", "tag_age", "tof_age", "updates",
                "truth_x", "truth_y", "truth_theta"]
EVENT_FIELDS = ["t", "event", "stamp", "dt", "vx", "vy", "wz", "bearing", "camera_depth_m",
                "expected", "innovation", "S", "nis", "accepted", "Kx", "Ky",
                "Ktheta", "reason", "ekf_x", "ekf_y", "ekf_theta", *P_NAMES]


def covariance_fields(P):
    return {k: float(P[i, j]) for k, (i, j) in zip(P_NAMES, P_INDICES)}


def covariance_from_row(row):
    P = np.zeros((3, 3))
    for key, (i, j) in zip(P_NAMES, P_INDICES):
        P[i, j] = P[j, i] = float(row[key])
    return P


class Recorder:
    def __init__(self, root, run, cfg, mode):
        if not re.fullmatch(r"[a-zA-Z0-9_-]{1,40}", run):
            raise ValueError("Use 1..40 letters/numbers/_/- for run name")
        if mode not in ("physical", "preview", "simulation"):
            raise ValueError("Unknown recording mode")
        self.mode = mode
        self.folder = Path(root)/f"{run}_{datetime.now(timezone.utc):%Y%m%dT%H%M%S_%fZ}"
        self.folder.mkdir(parents=True, exist_ok=False)
        self.files = []
        for name, fields in (("trace", TRACE_FIELDS), ("events", EVENT_FIELDS)):
            f = (self.folder/f"{name}.csv").open("w", newline="")
            self.files.append(f)
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            setattr(self, name+"_writer", w)
        self.meta = dict(run=run, mode=mode, created_utc=datetime.now(timezone.utc).isoformat(),
                         status="OPEN", config=cfg)
        self.save_meta()

    def save_meta(self):
        (self.folder/"metadata.json").write_text(json.dumps(self.meta, indent=2)+"\n")

    def event(self, ekf, **fields):
        fields.update(ekf_x=ekf.x[0], ekf_y=ekf.x[1], ekf_theta=ekf.x[2])
        fields.update(covariance_fields(ekf.P))
        self.events_writer.writerow(fields)

    def trace(self, ekf, odom, ref, cmd, **fields):
        fields["mode"] = self.mode
        for prefix, vec, axes in (("odom", odom, ("x", "y", "theta")),
                                   ("ekf", ekf.x, ("x", "y", "theta")),
                                   ("ref", ref[:3], ("x", "y", "theta")),
                                   ("cmd", cmd, ("vx", "vy", "wz"))):
            fields.update({f"{prefix}_{key}": float(v) for key, v in zip(axes, vec)})
        fields.update(covariance_fields(ekf.P))
        fields.update({f"sigma_{k}": float(v) for k, v in
                       zip(("x", "y", "theta"), np.sqrt(np.maximum(0, np.diag(ekf.P))))})
        self.trace_writer.writerow(fields)
        for f in self.files:
            f.flush()

    def close(self, status):
        self.meta["status"] = status
        self.save_meta()
        for f in self.files:
            f.close()
