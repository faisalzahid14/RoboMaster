#!/usr/bin/env python3
"""Verify EKF replay in callback order from logged prediction/bearing events.

Replays derived odometry inputs and extracted bearings, not original images.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from core import BearingEKF
from recording import covariance_from_row


def verify(folder):
    folder = Path(folder)
    meta = json.loads((folder/"metadata.json").read_text())
    ekf = BearingEKF(meta["config"])
    max_difference, count = 0., 0
    with (folder/"events.csv").open() as f:
        for row in csv.DictReader(f):
            if row["event"] == "predict":
                ekf.predict([float(row[k]) for k in ("vx", "vy", "wz")], float(row["dt"]))
            elif row["event"] == "bearing":
                result = ekf.correct(float(row["bearing"]))
                if result["accepted"] != int(row["accepted"]):
                    raise ValueError("Replayed gating differs")
            else:
                raise ValueError("Unknown event: "+row["event"])
            recorded_state = np.array([float(row[k]) for k in ("ekf_x", "ekf_y", "ekf_theta")])
            difference = max(np.max(np.abs(ekf.x-recorded_state)),
                             np.max(np.abs(ekf.P-covariance_from_row(row))))
            max_difference = max(max_difference, float(difference))
            count += 1
    if count == 0:
        raise ValueError("No events to replay")
    if max_difference > 1e-9:
        raise ValueError(f"Replay differs by {max_difference:g}")
    return count, max_difference


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder")
    args = p.parse_args()
    print("Replay verified (events, maximum difference):", verify(args.folder))
