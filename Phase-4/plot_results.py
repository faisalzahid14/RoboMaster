#!/usr/bin/env python3
"""Plot runs, EKF diagnostics, and independent endpoint comparisons."""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from core import CubicPath, goal, load_config, wrap
from recording import covariance_from_row


def read(path):
    with Path(path).open() as f:
        return list(csv.DictReader(f))


def values(rows, key):
    return np.array([float(r[key]) if r.get(key) else np.nan for r in rows])


def save(fig, out, name, label):
    fig.suptitle(label, fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, .96))
    fig.savefig(out/(name+".png"), dpi=160)
    plt.close(fig)


def plot_plan(cfg, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    path = CubicPath(cfg)
    t = np.linspace(0, cfg["duration_s"], 501)
    ref = np.array([path.sample(v) for v in t])
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.5))
    axes[0].plot(ref[:, 0], ref[:, 1], label="Cubic spatial path")
    axes[0].scatter(*cfg["tag_xy_m"], marker="s", c="red", label="Tag")
    axes[0].scatter(*goal(cfg)[:2], marker="x", c="black", label="Goal")
    if "robot_length_m" in cfg and "robot_width_m" in cfg:
        from matplotlib.patches import Polygon
        L, W = cfg["robot_length_m"], cfg["robot_width_m"]
        corners = np.array([[-L/2, -W/2], [L/2, -W/2], [L/2, W/2], [-L/2, W/2]])
        for position, color, name in ((np.zeros(3), "gray", "Start footprint"),
                                       (goal(cfg), "tab:green", "Parked footprint")):
            theta = position[2]
            R = np.array([[math.cos(theta), -math.sin(theta)],
                          [math.sin(theta), math.cos(theta)]])
            footprint = corners @ R.T+position[:2]
            axes[0].add_patch(Polygon(footprint, fill=False, edgecolor=color, label=name))
        theta = goal(cfg)[2]
        tangent = np.array([-math.sin(theta), math.cos(theta)])
        face = np.array(cfg["tag_xy_m"])+np.array([-.25, .25])[:, None]*tangent
        axes[0].plot(face[:, 0], face[:, 1], color="red", linewidth=2, label="Assumed tag/box surface")
        front = goal(cfg)[:2]+cfg["centre_to_front_m"]*np.array([math.cos(theta), math.sin(theta)])
        axes[0].plot([front[0], cfg["tag_xy_m"][0]], [front[1], cfg["tag_xy_m"][1]], "g:")
        axes[0].annotate(f"Front gap {100*cfg['front_gap_m']:.0f} cm", front,
                         xytext=(front[0]-.35, front[1]-.25), fontsize=8,
                         arrowprops=dict(arrowstyle="->", color="green"))
    axes[0].quiver(ref[::100, 0], ref[::100, 1], np.cos(ref[::100, 2]),
                   np.sin(ref[::100, 2]), scale=15, width=.006)
    axes[0].set(xlabel="x forward (m)", ylabel="y left (m); right < 0", title="Plan: top view", aspect="equal")
    axes[0].legend(fontsize=8)
    axes[1].plot(t, ref[:, 3], label="Tangent speed (m/s)")
    axes[1].plot(t, ref[:, 4], label="Turn rate (rad/s)")
    axes[1].set(xlabel="Reference time (s)", title="Planned feedforward")
    axes[1].legend(fontsize=8)
    axes[2].plot(t, np.rad2deg(ref[:, 2]))
    axes[2].set(xlabel="Reference time (s)", ylabel="Heading (degrees)", title="Ends parallel to the initial heading" if abs(goal(cfg)[2]) < 1e-9 else "Planned heading")
    for ax in axes:
        ax.grid(alpha=.25)
    save(fig, output, "planned_cubic", "PLANNED REFERENCE ONLY — measured setup required before physical motion")


def analyze(root, output):
    root, output = Path(root), Path(output)
    output.mkdir(parents=True, exist_ok=True)
    folders = sorted(root.glob("*/metadata.json"))
    datasets, excluded = [], []
    for meta_path in folders:
        meta = json.loads(meta_path.read_text())
        folder = meta_path.parent
        rows = read(folder/"trace.csv")
        if meta["mode"] == "preview" or meta["status"] != "GOAL_REACHED":
            excluded.append(dict(folder=folder.name, mode=meta["mode"], status=meta["status"]))
            continue
        rows = [r for r in rows if r["state"] in ("STARTED", "TRACKING", "GOAL_REACHED") or r["state"].startswith("PAUSE_")]
        if not rows or rows[-1]["state"] != "GOAL_REACHED":
            raise ValueError(f"{folder.name}: metadata/trace end state disagree")
        events = [r for r in read(folder/"events.csv") if r["event"] == "bearing"]
        if not any(int(r["accepted"]) for r in events):
            raise ValueError(f"{folder.name}: no accepted bearing updates")
        for row in rows:
            P = covariance_from_row(row)
            if not np.isfinite(P).all() or np.linalg.eigvalsh(P).min() < -1e-10:
                raise ValueError("Invalid logged covariance")
            if abs(float(row["sigma_x"])**2-P[0, 0]) > 1e-9 or abs(float(row["sigma_y"])**2-P[1, 1]) > 1e-9:
                raise ValueError("Sigma and covariance disagree")
        datasets.append((folder.name, meta, rows, events))
    if not datasets:
        raise ValueError("No GOAL_REACHED trials with bearing corrections; preview/failed trials are excluded")
    modes = {meta["mode"] for _, meta, _, _ in datasets}
    if len(modes) != 1:
        raise ValueError("Keep physical trials and simulations in separate folders")
    cfg = datasets[0][1]["config"]
    if any(meta["config"] != cfg for _, meta, _, _ in datasets):
        raise ValueError("Trials have different configurations; analyze them separately")
    mode = next(iter(modes))
    label = ("SIMULATION — SYNTHETIC DATA ONLY" if mode == "simulation" else "PHYSICAL TRIALS — estimated paths; tape endpoints only")
    plot_plan(cfg, output)
    reference = CubicPath(cfg)
    ref = np.array([reference.sample(t) for t in np.linspace(0, cfg["duration_s"], 400)])
    ledger = read(root/"ground_truth.csv") if (root/"ground_truth.csv").exists() else []
    if len({r["folder"] for r in ledger}) != len(ledger):
        raise ValueError("Duplicate ground-truth folder")
    gt = {r["folder"]: r for r in ledger}
    if any(r["mode"] != mode for r in ledger):
        raise ValueError("Ground truth provenance differs from trial mode")
    colors = plt.get_cmap("tab10")

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    for ax, method in zip(axes, ("odom", "ekf")):
        for i, (name, meta, rows, _) in enumerate(datasets):
            ax.plot(values(rows, method+"_x"), values(rows, method+"_y"), color=colors(i%10), label=meta["run"])
            if name in gt:
                ax.scatter(float(gt[name]["x_m"]), float(gt[name]["y_m"]), marker="*", color=colors(i%10))
        ax.plot(ref[:, 0], ref[:, 1], "k--", label="Planned reference")
        ax.scatter(*cfg["tag_xy_m"], c="red", marker="s", label="Tag")
        ax.scatter(*goal(cfg)[:2], c="black", marker="x", label="Goal")
        ax.set(xlabel="x forward (m)", ylabel="y left (m); right < 0", title=method.upper()+" position estimate", aspect="equal")
        ax.grid(alpha=.25)
        ax.legend(fontsize=7)
    save(fig, output, "01_trajectories", label)

    for kind in ("poses", "sigma", "gain"):
        fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        for i, (_, meta, rows, events) in enumerate(datasets):
            color = colors(i%10)
            for j, ax in enumerate(axes):
                if kind == "poses":
                    axis = ("x", "y", "theta")[j]
                    scale = 180/math.pi if j == 2 else 1
                    ax.plot(values(rows, "active_s"), values(rows, "ekf_"+axis)*scale, color=color, label=meta["run"]+" EKF")
                    ax.plot(values(rows, "active_s"), values(rows, "odom_"+axis)*scale, color=color, linestyle=":", alpha=.65)
                    if i == 0:
                        ax.plot(values(rows, "active_s"), values(rows, "ref_"+axis)*scale, "k--", label="Reference")
                    ax.set_ylabel(axis+(" (deg)" if j == 2 else " (m)"))
                elif kind == "sigma":
                    axis = ("x", "y", "theta")[j]
                    scale = 180/math.pi if j == 2 else 100
                    ax.plot(values(rows, "active_s"), values(rows, "sigma_"+axis)*scale, color=color, label=meta["run"])
                    ax.set_ylabel("sigma "+axis+(" (deg)" if j == 2 else " (cm)"))
                else:
                    accepted = [e for e in events if int(e["accepted"])]
                    key = ("Kx", "Ky", "Ktheta")[j]
                    ax.plot(values(accepted, "t"), values(accepted, key), color=color, label=meta["run"])
                    ax.set_ylabel(key+(" (m/rad)" if j < 2 else " (rad/rad)"))
                ax.grid(alpha=.25)
        axes[0].legend(fontsize=7, ncol=4)
        axes[-1].set_xlabel("Wall elapsed time (s)" if kind == "gain" else "Active reference time (s)")
        if kind == "poses":
            axes[0].set_title("Solid: EKF; dotted: odometry; dashed: reference")
        save(fig, output, {"poses": "02_pose_vs_time", "sigma": "03_uncertainty", "gain": "05_kalman_gains"}[kind], label)

    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for i, (_, meta, _, events) in enumerate(datasets):
        for accepted in (0, 1):
            es = [e for e in events if int(e["accepted"]) == accepted]
            axes[0].scatter(values(es, "t"), np.rad2deg(values(es, "innovation")), color=colors(i%10),
                            s=9 if accepted else 35, marker="." if accepted else "x", label=meta["run"] if accepted else None)
            axes[1].scatter(values(es, "t"), values(es, "nis"), color=colors(i%10), s=9 if accepted else 35, marker="." if accepted else "x")
    axes[1].axhline(cfg["nis_gate"], color="red", linestyle="--", label="Rejection threshold")
    axes[0].set(ylabel="Bearing innovation (degrees)", title="Dots accepted; crosses rejected; gating truncates accepted NIS")
    axes[1].set(ylabel="NIS = innovation² / S", xlabel="Wall elapsed time (s)")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(fontsize=7, ncol=4)
    save(fig, output, "04_innovation_nis", label)

    fig, ax = plt.subplots(figsize=(10, 5))
    for i, (_, meta, rows, _) in enumerate(datasets):
        for method, style in (("odom", ":"), ("ekf", "-")):
            dev = np.hypot(values(rows, method+"_x")-values(rows, "ref_x"), values(rows, method+"_y")-values(rows, "ref_y"))
            ax.plot(values(rows, "active_s"), dev*100, style, color=colors(i%10), label=meta["run"]+" "+method)
    ax.set(xlabel="Active reference time (s)", ylabel="Estimate-to-reference distance (cm)", title="Reference deviation — not measured localization error")
    ax.grid(alpha=.25)
    ax.legend(fontsize=7, ncol=3)
    save(fig, output, "06_reference_deviation", label)

    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    for i, (_, meta, rows, _) in enumerate(datasets):
        for ax, key in zip(axes, ("odom_age", "tag_age", "tof_age")):
            ax.plot(values(rows, "t"), values(rows, key), color=colors(i%10), label=meta["run"])
            ax.set_ylabel(key+" (s)")
            ax.grid(alpha=.25)
    axes[0].legend(fontsize=7, ncol=4)
    axes[-1].set_xlabel("Wall elapsed time (s)")
    save(fig, output, "07_sensor_ages", label)

    metrics = []
    for name, meta, rows, events in datasets:
        if name not in gt:
            continue
        last, truth = rows[-1], gt[name]
        measured = np.array([float(truth["x_m"]), float(truth["y_m"])])
        if not np.isfinite(measured).all():
            raise ValueError("Endpoint measurement must be finite")
        item = dict(folder=name, run=meta["run"], mode=mode, duration_s=float(last["active_s"]),
                    truth_x=measured[0], truth_y=measured[1], updates=int(last["updates"]))
        P = covariance_from_row(last)
        for method in ("odom", "ekf"):
            e = np.array([float(last[method+"_x"]), float(last[method+"_y"])])-measured
            item.update({method+"_ex_m": e[0], method+"_ey_m": e[1], method+"_distance_m": float(np.linalg.norm(e))})
        ex, ey = item["ekf_ex_m"], item["ekf_ey_m"]
        item.update(sigma_x_m=math.sqrt(P[0, 0]), sigma_y_m=math.sqrt(P[1, 1]),
                    x_inside_1sigma=int(abs(ex) <= math.sqrt(P[0, 0])),
                    y_inside_1sigma=int(abs(ey) <= math.sqrt(P[1, 1])),
                    goal_truth_distance_m=float(np.linalg.norm(measured-goal(cfg)[:2])))
        if truth.get("heading_rad"):
            th = float(truth["heading_rad"])
            item["ekf_heading_error_rad"] = wrap(float(last["ekf_theta"])-th)
        if truth.get("front_gap_cm"):
            item["measured_front_gap_cm"] = float(truth["front_gap_cm"])
        metrics.append(item)
    summary = dict(mode=mode, successful_runs=len(datasets), endpoint_measured_runs=len(metrics), excluded=excluded,
                   note="Synthetic data" if mode == "simulation" else "Tape endpoints only; full-path ground truth unavailable",
                   uncertainty_note="Coordinate-wise coverage is approximate; small sample and measurement uncertainty do not establish calibration")
    if metrics:
        for method in ("odom", "ekf"):
            d = np.array([r[method+"_distance_m"] for r in metrics])
            summary[method] = dict(mean_endpoint_error_cm=float(d.mean()*100),
                                   endpoint_rmse_cm=float(np.sqrt(np.mean(d*d))*100),
                                   max_endpoint_error_cm=float(d.max()*100))
        summary["ekf_closer_count"] = sum(r["ekf_distance_m"] < r["odom_distance_m"] for r in metrics)
        summary["coordinate_1sigma_counts"] = {axis: sum(r[axis+"_inside_1sigma"] for r in metrics) for axis in ("x", "y")}
        fields = list(dict.fromkeys(k for r in metrics for k in r))
        with (output/"endpoint_metrics.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(metrics)
        idx = np.arange(len(metrics))
        fig, axes = plt.subplots(1, 3, figsize=(14, 4.5))
        for offset, method, color in ((-.2, "odom", "tab:blue"), (.2, "ekf", "tab:orange")):
            axes[0].bar(idx+offset, [r[method+"_distance_m"]*100 for r in metrics], width=.38, label=method, color=color)
        axes[0].set(title="Endpoint Euclidean error", ylabel="Distance from independent endpoint (cm)")
        for ax, axis in zip(axes[1:], ("x", "y")):
            ax.bar(idx, [abs(r["ekf_e"+axis+"_m"])*100 for r in metrics], label="Absolute EKF error", color="tab:orange")
            ax.plot(idx, [r["sigma_"+axis+"_m"]*100 for r in metrics], "ko-", label="Reported 1 sigma")
            ax.set(title=axis+" endpoint uncertainty check", ylabel="cm")
        for ax in axes:
            ax.set_xticks(idx, [r["run"] for r in metrics], rotation=45, fontsize=7)
            ax.legend(fontsize=8)
            ax.grid(axis="y", alpha=.25)
        save(fig, output, "08_endpoint_errors_uncertainty", label)
    else:
        # Do not leave endpoint claims from an earlier analysis in this output.
        for filename in ("endpoint_metrics.csv", "08_endpoint_errors_uncertainty.png"):
            (output/filename).unlink(missing_ok=True)
    (output/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    from write_report import generate
    generate(output, cfg, summary, metrics)
    print(json.dumps(summary, indent=2))
    print("Saved graphs:", output.resolve())
    return summary


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", nargs="?", default="runs")
    p.add_argument("--out", default="results")
    p.add_argument("--plan-only", action="store_true")
    p.add_argument("--config", default="config.json")
    args = p.parse_args()
    if args.plan_only:
        plot_plan(load_config(args.config), args.out)
        print("Saved planned_cubic.png to", args.out)
    else:
        analyze(args.root, args.out)
