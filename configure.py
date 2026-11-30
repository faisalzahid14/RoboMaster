#!/usr/bin/env python3
"""Enter measured tag size and camera mounting; confirm fixed user geometry."""
import argparse
import json
import math
from pathlib import Path

from core import goal, validate


def positive(text):
    x = float(text)
    if not math.isfinite(x) or x <= 0:
        raise ValueError("Enter a positive finite number")
    return x


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default="config.json")
    p.add_argument("--tag-edge-cm", type=positive)
    p.add_argument("--camera-x-cm", type=float,
                   help="Lens position relative to robot centre: negative behind")
    p.add_argument("--camera-y-cm", type=float,
                   help="Lens position left of centre: negative right")
    p.add_argument("--camera-yaw-deg", type=float)
    args = p.parse_args()
    path = Path(args.config)
    cfg = json.loads(path.read_text())
    edge = args.tag_edge_cm
    if edge is None:
        while True:
            try:
                edge = positive(input("Measure the OUTER BLACK SQUARE edge (exclude white paper), in cm: "))
                break
            except ValueError as exc:
                print(exc)
    cfg["tag_edge_m"] = edge/100
    for arg, index in ((args.camera_x_cm, 0), (args.camera_y_cm, 1)):
        if arg is not None:
            cfg["camera_offset_xy_m"][index] = arg/100
    if args.camera_yaw_deg is not None:
        cfg["camera_yaw_deg"] = args.camera_yaw_deg
    # Robot dimensions and tag coordinates came from the user. Camera/ToF still
    # need live checks; this command alone never authorizes unverified motion.
    cfg["setup_measured"] = False
    validate(cfg)
    path.write_text(json.dumps(cfg, indent=2)+"\n")
    print("Saved:", path)
    print("AprilTag:", cfg.get("tag_family"), "ID", cfg["tag_id"], "edge", cfg["tag_edge_m"], "m")
    print("Tag world [x,y] m:", cfg["tag_xy_m"])
    print("Robot-centre goal [x,y,heading] m,rad:", goal(cfg))
    print("Camera offset [x,y] m:", cfg["camera_offset_xy_m"], "(verify on YOUR robot)")
    print("Next: python3 measure_tag.py ; then check range at the marked goal.")


if __name__ == "__main__":
    main()
