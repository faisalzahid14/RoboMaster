#!/usr/bin/env python3
"""Summarize a stationary preview, without treating scatter as moving Q/R."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from core import BearingEKF, wrap


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder")
    args = p.parse_args()
    folder = Path(args.folder)
    meta = json.loads((folder/"metadata.json").read_text())
    if meta["mode"] != "preview":
        p.error("Use a stationary preview recording")
    with (folder/"events.csv").open() as f:
        events = list(csv.DictReader(f))
    bearing = [float(r["bearing"]) for r in events if r["event"] == "bearing"]
    if len(bearing) < 5:
        p.error("Need at least five bearing events; check live preview detections")
    expected, _ = BearingEKF(meta["config"]).bearing_model()
    residuals = np.array([wrap(z-expected) for z in bearing])
    median = float(np.median(residuals))
    print("Bearing events:", len(bearing))
    print("Median start-bearing residual (deg):", math.degrees(median))
    print("Stationary bearing sample SD (rad):", float(np.std(residuals, ddof=1)))
    print("If start placement and tag coordinates are independently correct, an")
    print("effective camera_yaw adjustment is (deg):", math.degrees(median))
    print("Add this to the current camera_yaw_deg only after checking geometry.")
    print("Stationary scatter does not determine moving Q/R or calibration accuracy.")
