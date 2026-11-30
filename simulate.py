#!/usr/bin/env python3
"""Synthetic integration demonstration, with no robot/ROS connection."""
import argparse
import csv
from pathlib import Path

import numpy as np

from core import (BearingEKF, CubicPath, GoalHold, goal, load_config, motion,
                  safety_state, tracking_command, wrap)
from recording import Recorder


def simulate(cfg, root, run, seed):
    rng = np.random.default_rng(seed)
    ekf, path, hold = BearingEKF(cfg), CubicPath(cfg), GoalHold()
    rec = Recorder(root, run, cfg, "simulation")
    truth, odom, cmd = np.zeros(3), np.zeros(3), np.zeros(3)
    dt, active, updates, last_tag = .05, 0., 0, 0.
    period_steps = max(1, round(cfg["bearing_period_s"]/dt))
    bias = rng.normal([.001, -.001, .0025], [.001, .001, .0005])
    status = "ABORT_SIM_TIMEOUT"
    for step in range(int(cfg["max_active_s"]/dt)+1):
        t = step*dt
        if step:
            actual_u = cmd.copy()
            actual_u[:2] *= [1., .98]
            truth, _, _ = motion(truth, actual_u, dt)
            measured_u = actual_u*np.array([1.01, .96, 1.0])+bias+rng.normal(0, [.003, .003, .003])
            odom, _, _ = motion(odom, measured_u, dt)
            ekf.predict(measured_u, dt)
            rec.event(ekf, t=t, event="predict", stamp=t, dt=dt,
                      vx=measured_u[0], vy=measured_u[1], wz=measured_u[2])
            active += dt
        if step % period_steps == 0:
            true_bearing, _ = ekf.bearing_model(truth)
            if abs(true_bearing) < .60 and rng.random() > .03:
                z = wrap(true_bearing+rng.normal(0, .008))
                result = ekf.correct(z)
                rec.event(ekf, t=t, event="bearing", stamp=t, **result)
                if result["accepted"]:
                    last_tag, updates = t, updates+1
        # Illustration only: distance to a box plane whose normal matches goal
        # heading. It is NOT a physics model of a real ToF beam or its blind spots.
        direction = np.array([np.cos(goal(cfg)[2]), np.sin(goal(cfg)[2])])
        tof = max(.01, float((np.asarray(cfg["tag_xy_m"])-truth[:2]) @ direction)-.12)
        state = safety_state(cfg, tof, 0., t-last_tag, 0., active)
        if state.startswith("ABORT"):
            status, cmd = state, np.zeros(3)
        elif hold.check(ekf.x, active, t, cfg):
            status, state, cmd = "GOAL_REACHED", "GOAL_REACHED", np.zeros(3)
        elif state.startswith("PAUSE"):
            cmd = np.zeros(3)
        else:
            cmd = tracking_command(ekf.x, active, tof, cfg, path)
        rec.trace(ekf, odom, path.sample(active), cmd, t=t, active_s=active,
                  state=state, odom_stamp=t, tag_stamp=last_tag, tof=tof,
                  odom_age=0., tag_age=t-last_tag, tof_age=0., updates=updates,
                  truth_x=truth[0], truth_y=truth[1], truth_theta=truth[2])
        if state.startswith("ABORT") or state == "GOAL_REACHED":
            break
    rec.meta["simulation"] = dict(seed=seed, velocity_bias=bias.tolist(),
                                   note="Synthetic data only; not measured robot performance")
    rec.close(status)
    return rec.folder, truth, status


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", default="config.json")
    p.add_argument("--output", default="demo_runs")
    p.add_argument("--runs", type=int, default=3)
    p.add_argument("--seed", type=int, default=672)
    args = p.parse_args()
    if not 1 <= args.runs <= 100:
        p.error("runs must be 1..100")
    cfg = load_config(args.config)
    root = Path(args.output)
    root.mkdir(parents=True, exist_ok=True)
    ledger = root/"ground_truth.csv"
    if ledger.exists():
        p.error("Output already has a ledger; choose a new --output directory")
    with ledger.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["folder", "mode", "x_m", "y_m", "heading_rad", "front_gap_cm", "note"])
        writer.writeheader()
        for i in range(args.runs):
            folder, truth, status = simulate(cfg, root, f"sim{i+1:02}", args.seed+i)
            writer.writerow(dict(folder=folder.name, mode="simulation", x_m=truth[0], y_m=truth[1],
                                 heading_rad=truth[2], front_gap_cm="", note="Synthetic truth, not tape measurement"))
            print(folder.name, status)


if __name__ == "__main__":
    main()
