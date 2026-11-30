#!/usr/bin/env python3
"""Validate stationary start/goal measurements before enabling physical runs."""
import argparse
import json
from pathlib import Path

from core import goal, load_config
from measurements import signature


def prepare(config, checks):
    cfg = load_config(config)
    if cfg.get("tag_edge_m") is None:
        raise ValueError("Run configure.py and enter measured black tag edge")
    for name in ("start", "goal"):
        check = json.loads((Path(checks)/f"{name}_check.json").read_text())
        if check.get("config_signature") != signature(cfg):
            raise ValueError(f"{name} check used a different setup; repeat stationary checks")
        if check.get("ok") is not True:
            raise ValueError(f"{name} check failed: {check.get('problems')}")
    cfg["setup_measured"] = True
    Path(config).write_text(json.dumps(cfg, indent=2)+"\n")
    print("Stationary start and goal checks passed. Goal [x,y,heading]:", goal(cfg))
    print("Return robot to the marked START before running the controller.")
    print("Next: python3 run_ros2.py --run run01 --enable-motion")
    return cfg


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default="config.json")
    p.add_argument("--checks", default="setup")
    args = p.parse_args()
    try:
        prepare(args.config, args.checks)
    except (ValueError, FileNotFoundError) as exc:
        p.error(str(exc))
