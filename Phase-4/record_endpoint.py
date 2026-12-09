#!/usr/bin/env python3
"""Attach an independent physical endpoint to one existing trial folder."""
import argparse
import csv
import json
import math
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", nargs="?", help="Printed run directory, e.g. runs/run01_...")
    p.add_argument("--latest", action="store_true", help="Use newest physical attempt in --root")
    p.add_argument("--root", default="runs")
    p.add_argument("--x", type=float, help="Measured world x in metres; prompts in cm if omitted")
    p.add_argument("--y", type=float, help="Measured world y in metres; prompts in cm if omitted")
    p.add_argument("--heading-deg", type=float, help="Independent heading; omit if not measured")
    p.add_argument("--front-gap-cm", type=float, help="Independent measured front-to-box gap")
    p.add_argument("--note", default="Tape measurement after robot settled")
    args = p.parse_args()
    if bool(args.folder) == bool(args.latest):
        p.error("Give a run folder OR --latest")
    if args.latest:
        candidates = []
        for meta_path in Path(args.root).glob("*/metadata.json"):
            item = json.loads(meta_path.read_text())
            if item.get("mode") == "physical":
                candidates.append((item.get("created_utc", ""), meta_path.parent))
        if not candidates:
            p.error("No physical attempts in root")
        args.folder = str(max(candidates)[1])
    folder = Path(args.folder)
    meta = json.loads((folder/"metadata.json").read_text())
    if meta["mode"] != "physical" or meta["status"] != "GOAL_REACHED":
        p.error("This endpoint tool counts only physical GOAL_REACHED trials; keep failed trials separately")
    print("Recording independent endpoint for:", folder)
    if args.x is None:
        args.x = float(input("Measured robot-CENTRE world x, in cm forward from START: "))/100
    if args.y is None:
        args.y = float(input("Measured robot-CENTRE world y, in cm LEFT from START (RIGHT is negative): "))/100
    if args.front_gap_cm is None:
        text = input("Measured front-to-tag gap in cm (Enter to omit): ").strip()
        args.front_gap_cm = float(text) if text else None
    if not all(math.isfinite(v) for v in [args.x, args.y, args.heading_deg, args.front_gap_cm] if v is not None):
        p.error("Measurements must be finite")
    if args.front_gap_cm is not None and args.front_gap_cm <= 0:
        p.error("Measured front gap must be positive")
    with (folder/"trace.csv").open() as f:
        trace = list(csv.DictReader(f))
    if not trace or trace[-1]["state"] != "GOAL_REACHED" or int(trace[-1]["updates"]) < 1:
        p.error("Trace must end at GOAL_REACHED with a bearing update")
    ledger = folder.parent/"ground_truth.csv"
    fields = ["folder", "mode", "x_m", "y_m", "heading_rad", "front_gap_cm", "note"]
    existing = []
    if ledger.exists():
        with ledger.open() as f:
            reader = csv.DictReader(f)
            if reader.fieldnames != fields:
                p.error("Unexpected ledger schema")
            existing = list(reader)
    if any(row["folder"] == folder.name for row in existing):
        p.error("An endpoint is already recorded for this folder; file unchanged")
    with ledger.open("a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        if not existing:
            writer.writeheader()
        writer.writerow(dict(folder=folder.name, mode="physical", x_m=args.x, y_m=args.y,
                             heading_rad=math.radians(args.heading_deg) if args.heading_deg is not None else "",
                             front_gap_cm=args.front_gap_cm if args.front_gap_cm is not None else "", note=args.note))
    print("Saved independent endpoint:", ledger)


if __name__ == "__main__":
    main()
