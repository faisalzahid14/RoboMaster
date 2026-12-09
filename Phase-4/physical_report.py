#!/usr/bin/env python3
"""Rebuild the physical endpoint analysis, required trajectory plots, PDF and DOCX.

Inputs: immutable physical traces/metadata and results/endpoint_measurements.csv.
Aborted endpoints remain explicitly labelled; no measurements are synthesized.
Run from any directory: python3 physical_report.py [--output-dir DIRECTORY].
"""
import argparse
import csv
import json
import math
import os
import re
from collections import Counter
from pathlib import Path
from xml.sax.saxutils import escape

os.environ.setdefault("MPLCONFIGDIR", "/tmp/robomaster-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from core import CubicPath
from recording import covariance_from_row
from replay import verify

ROOT = Path(__file__).resolve().parent
REPO_URL = "https://github.com/faisalzahid14/RoboMaster_Phase4"
VIDEO_URL = REPO_URL + "/blob/main/media/experimental_setup_and_motion.mp4"


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows, fields=None):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields or list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def statistics(rows):
    result = {"n": len(rows)}
    for method in ("odom", "ekf"):
        errors = np.array([r[method + "_error_cm"] for r in rows])
        result[method] = {
            "mean_error_cm": float(errors.mean()),
            "rmse_cm": float(np.sqrt(np.mean(errors ** 2))),
            "max_cm": float(errors.max()),
            **{"bias_" + axis + "_cm": float(np.mean([r[method + "_e" + axis + "_cm"] for r in rows])) for axis in ("x", "y")},
        }
    result["ekf_closer"] = sum(r["ekf_error_cm"] < r["odom_error_cm"] for r in rows)
    for axis in ("x", "y"):
        result["one_sigma_" + axis] = sum(abs(r["ekf_e" + axis + "_cm"]) <= r["sigma_" + axis + "_cm"] for r in rows)
        result["sigma_" + axis + "_mean_cm"] = float(np.mean([r["sigma_" + axis + "_cm"] for r in rows]))
    result["mean_error_reduction_pct"] = 100 * (1 - result["ekf"]["mean_error_cm"] / result["odom"]["mean_error_cm"])
    return result


def analyze(output):
    data = output / "results"
    data.mkdir(parents=True, exist_ok=True)
    archive = ROOT / "results/physical_runs"
    measurements = read_csv(ROOT / "results/endpoint_measurements.csv")
    if len({m["run"] for m in measurements}) != len(measurements):
        raise ValueError("Duplicate endpoint label")
    folders = [m["folder"] for m in measurements if m["folder"]]
    if len(set(folders)) != len(folders):
        raise ValueError("An attempt cannot be paired twice")
    metadata = {p.parent.name: json.loads(p.read_text()) for p in sorted(archive.glob("*/metadata.json"))}
    cfg = next(iter(metadata.values()))["config"]
    if any(m["mode"] != "physical" or m["config"] != cfg for m in metadata.values()):
        raise ValueError("Expected physical attempts with identical recorded settings")
    metrics, traces, ledger = [], {}, []
    for m in measurements:
        x, y, gap = (float(m[k]) for k in ("x_m", "y_m", "front_gap_cm"))
        if not all(math.isfinite(v) for v in (x, y, gap)) or gap <= 0:
            raise ValueError("Invalid endpoint measurement")
        if abs(x - (cfg["tag_xy_m"][0] - cfg["centre_to_front_m"] - gap / 100)) > 1e-9:
            raise ValueError("Tape x disagrees with the documented gap conversion")
        r = dict(run=m["run"], front_gap_cm=gap, tape_x_m=x, tape_y_m=y,
                 goal_gap_error_cm=gap - 100 * cfg["front_gap_m"], run_folder=m["folder"],
                 status="NO_LOG")
        if m["folder"]:
            name = m["folder"]
            if name not in metadata or metadata[name]["run"] != m["run"]:
                raise ValueError("Endpoint label does not match archived attempt")
            meta = metadata[name]
            rows = read_csv(archive / name / "trace.csv")
            last = rows[-1]
            if meta["status"] not in ("GOAL_REACHED", "ABORT_TAG_LOST") or last["state"] != meta["status"]:
                raise ValueError("Unsupported or mismatched measured terminal status")
            for row in rows:
                P = covariance_from_row(row)
                if not np.isfinite(P).all() or np.linalg.eigvalsh(P).min() < -1e-10:
                    raise ValueError("Invalid logged covariance")
                for axis, index in (("x", 0), ("y", 1)):
                    if not math.isclose(float(row["sigma_" + axis]) ** 2, P[index, index], abs_tol=1e-10):
                        raise ValueError("Logged sigma disagrees with covariance")
            events = read_csv(archive / name / "events.csv")
            r.update(status=meta["status"], trace_end_state=last["state"],
                     duration_s=float(last["active_s"]), accepted_updates=int(last["updates"]),
                     bearing_rejected=sum(e["event"] == "bearing" and e["accepted"] == "0" for e in events),
                     tof_final_m=float(last["tof"]))
            for method in ("odom", "ekf"):
                for axis, truth in (("x", x), ("y", y)):
                    value = float(last[method + "_" + axis])
                    r[method + "_" + axis + "_m"] = value
                    r[method + "_e" + axis + "_cm"] = 100 * (value - truth)
                r[method + "_error_cm"] = math.hypot(r[method + "_ex_cm"], r[method + "_ey_cm"])
            r.update(sigma_x_cm=100 * math.sqrt(float(last["Pxx"])),
                     sigma_y_cm=100 * math.sqrt(float(last["Pyy"])),
                     final_cmd_norm=float(np.linalg.norm([float(last[k]) for k in ("cmd_vx", "cmd_vy", "cmd_wz")])))
            traces[name] = rows
            ledger.append(dict(folder=name, mode="physical", x_m=x, y_m=y, heading_rad=m["heading_rad"],
                               front_gap_cm=gap, note=m["note"] + " Terminal status: " + meta["status"]))
        metrics.append(r)
    paired = [r for r in metrics if r["run_folder"]]
    completed = [r for r in paired if r["status"] == "GOAL_REACHED"]
    replay_errors = [verify(archive / name)[1] for name in metadata
                     if len(read_csv(archive / name / "events.csv")) > 0]
    summary = statistics(completed)
    summary.update(n_tape=len(metrics), n_paired=len(completed), paired_runs=[r["run"] for r in completed],
                   n_abort_with_tape=len(paired) - len(completed), all_measured_endpoints=statistics(paired),
                   mean_gap_cm=float(np.mean([r["front_gap_cm"] for r in metrics])),
                   sd_gap_cm=float(np.std([r["front_gap_cm"] for r in metrics], ddof=1)),
                   median_gap_cm=float(np.median([r["front_gap_cm"] for r in metrics])),
                   gap_range_cm=[min(r["front_gap_cm"] for r in metrics), max(r["front_gap_cm"] for r in metrics)],
                   mean_center_x_m=float(np.mean([r["tape_x_m"] for r in metrics])),
                   duration_mean_s=float(np.mean([r["duration_s"] for r in completed])),
                   updates_mean=float(np.mean([r["accepted_updates"] for r in completed])),
                   attempt_status_counts=dict(Counter(m["status"] for m in metadata.values())),
                   replayed_attempts=len(replay_errors), replay_max_difference=max(replay_errors),
                   scope="Completed-only statistics retained; all nine measured endpoints also reported, including two aborts.")
    fields = list(dict.fromkeys(k for r in metrics for k in r))
    write_csv(data / "physical_run_metrics.csv", metrics, fields)
    (data / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (data / "recorded_config.json").write_text(json.dumps(cfg, indent=2) + "\n")
    # This ledger explicitly includes two aborted endpoints; plot_results.py still
    # selects GOAL_REACHED trials for its completed-only pipeline.
    ledger_dir = data / "physical_runs"
    ledger_dir.mkdir(exist_ok=True)
    write_csv(ledger_dir / "ground_truth.csv", ledger)
    return cfg, metrics, paired, completed, traces, summary


def figures(output, cfg, paired, traces):
    directory = output / "figures"
    directory.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    colors = plt.get_cmap("tab10")
    ref = np.array([CubicPath(cfg).sample(t) for t in np.linspace(0, cfg["duration_s"], 400)])
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharex=True, sharey=True)
    for ax, method, title in zip(axes, ("odom", "ekf"), ("Odometry estimate", "Bearing EKF estimate")):
        for i, r in enumerate(paired):
            rows = [t for t in traces[r["run_folder"]] if t["state"] != "WAIT_START"]
            style = "--" if r["status"].startswith("ABORT") else "-"
            label = r["run"] + (" (aborted)" if style == "--" else "")
            ax.plot([float(t[method + "_x"]) for t in rows], [float(t[method + "_y"]) for t in rows],
                    style, color=colors(i), linewidth=1.2, label=label)
            ax.scatter(r["tape_x_m"], r["tape_y_m"], marker="x", color=colors(i), s=24)
        ax.plot(ref[:, 0], ref[:, 1], ":", color="black", linewidth=2, label="Planned curve")
        ax.scatter(*cfg["tag_xy_m"], marker="s", color="black", s=35, label="Known tag")
        ax.set(xlabel="x forward (m)", ylabel="y left (m)", title=title, aspect="equal")
        ax.grid(alpha=.2)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=4, fontsize=8, frameon=False)
    fig.suptitle("Estimated trajectories for nine measured endpoints")
    fig.tight_layout(rect=(0, .19, 1, .95))
    fig.savefig(directory / "required_01_trajectories.png", dpi=190)
    plt.close(fig)


def report_blocks(cfg, metrics, paired, completed, summary):
    all_stats = summary["all_measured_endpoints"]
    blocks = []
    def title(t): blocks.append(("title", t))
    def heading(t): blocks.append(("heading", t))
    def text(t): blocks.append(("text", t))
    def table(headers, rows): blocks.append(("table", [headers] + rows))
    def page(): blocks.append(("page", None))
    title("RoboMaster Bearing EKF Localization")
    text("Advanced Robotics (SCE 672), Phase 4 | Faisal Zahid | 30 November 2026")
    heading("1. Scope and experimental setup")
    text("Odometry predicts the robot's position and heading; the camera bearing to a known AprilTag corrects the estimate. Nine trials have matched physical logs and independent tape endpoints: seven normal goal completions and two tag-loss aborts. A tenth tape reading (run11) has no matching log. All nine available comparisons are reported, with the seven-completion subset retained separately.")
    text("The assignment specifies a straight line past a tag beside the path. This experiment uses a right-turning cubic path toward the tag. The experimenter confirmed the curved path as the accepted variation for this submission. The actual geometry and motion are documented here; these data do not represent a straight-line experiment.")
    table(["Quantity", "Recorded value"], [
        ["Platform", "RoboMaster EP Core; Ubuntu / ROS 2 interface"],
        ["Initial robot centre and heading", "(0, 0) m; 0 rad; +x forward, +y left"],
        ["Tag", "AprilTag 25h9, ID 1; 0.070 m black-square edge"],
        ["Known tag position", "(1.670, -0.660) m"],
        ["Robot length / width", "0.320 m / 0.245 m"],
        ["Camera offset / yaw", "(-0.0335, 0) m / 0 rad; mounting assumptions"],
        ["Target centre / heading", "(1.360, -0.660) m / 0 rad"],
        ["Target front gap / nominal duration", "0.150 m / 32 s"],
    ])
    text("The start mark defines the world frame. The same nominal configuration was recorded in all 18 attempts. With u = 3(t/T)^2 - 2(t/T)^3 clipped to [0,1], the reference is x = 1.36u and y = -0.66(3u^2 - 2u^3). Heading follows the path tangent. Bounded feedback uses the EKF state; odometry is evaluated as a parallel estimate of that same motion.")
    heading("Independent endpoint measurements")
    text("After settling, the front gap g was measured with a tape. Robot-centre x = 1.670 - 0.160 - g/100 m, with g in cm. The experimenter reported tape-checked alignment with the tag centreline, giving y = -0.660 m. No numerical lateral resolution or independent yaw was supplied. The conversion assumes an approximately forward-facing stop and coincident tag/box planes. These are endpoint measurements, not continuous ground truth.")
    page()
    heading("2. EKF implementation and noise settings")
    text("State s = [x, y, heading]. Consecutive odometry poses are differenced and rotated into body velocities v_x, v_y and angular velocity w. For interval dt: x_new = x + (v_x cos heading - v_y sin heading)dt; y_new = y + (v_x sin heading + v_y cos heading)dt; heading_new = wrap(heading + w dt). The odometry-only baseline is the raw odometry pose transformed into the marked start frame.")
    text("Prediction covariance (assignment 13B.3): P_minus = F P_plus F^T + G Q G^T, with F and G the motion Jacobians. The camera position includes its mounting offset. For d_x = tag_x - camera_x and d_y = tag_y - camera_y, the right-positive bearing model is h(s) = wrap(heading + camera_yaw - atan2(d_y, d_x)). Its analytic Jacobian is H = dh/ds; bearings and innovations are angle-wrapped.")
    text("Innovation: nu = wrap(z - h(s_minus)); S = H P_minus H^T + R. Kalman gain (13A.4): K = P_minus H^T / S. State correction: s_plus = s_minus + K nu. Covariance correction (13A.5) uses the Joseph form: P_plus = (I-KH) P_minus (I-KH)^T + K R K^T. With the computed gain, this is algebraically equivalent to the standard covariance correction and is more resistant to round-off. No arbitrary covariance shrink factor is used.")
    table(["Setting", "Value and interpretation"], [
        ["Q", "diag(0.0009, 0.0016, 0.0025); per-sample body-velocity error covariance"],
        ["Velocity noise standard deviations", "0.03 m/s forward; 0.04 m/s lateral; 0.05 rad/s yaw"],
        ["R", "0.0004 rad^2; bearing standard deviation 0.02 rad (about 1.15 degrees)"],
        ["Initial P", "diag(0.0004, 0.0004, 0.001225); initial std 0.02 m, 0.02 m, 0.035 rad"],
    ])
    text("Selection rationale and limits: Q and R were adopted unchanged from the supplied source implementation as engineering assumptions, rather than fitted to the counted tape endpoints. Q represents uncertainty in odometry-derived body velocities; the settings allow more lateral than forward velocity uncertainty. R treats camera bearing as imperfect, avoiding an exact angular constraint. These interpretations explain their role, but no calibration dataset establishes the particular numerical choices. The settings were held fixed across trials. Since G includes dt, injected pose covariance scales with dt squared and depends on sampling rate.")
    text("Observations are rejected for |nu| > 0.25 rad or nu^2/S > 9 and are accepted at most once per 0.20 s. Metric camera depth is diagnostic only. The controller limits forward/lateral/yaw rates to 0.12 m/s, 0.05 m/s and 0.25 rad/s. Normal stopping requires estimated position within 2.5 cm and heading within 0.10 rad for 0.40 s after at least 70% of planned time. Sensor staleness and tag loss can abort a trial.")
    page()
    heading("3. Per-trial endpoint results")
    text("Positions are in metres. C = GOAL_REACHED; A = ABORT_TAG_LOST. Both aborted endpoints remain visible and are never described as completed goals. All nine reported tape y values are -0.660 m. Repeated labels are matched to exact timestamped folders in the endpoint ledger.")
    table(["Trial", "End", "Tape x", "Odom x", "Odom y", "EKF x", "EKF y"], [
        [r["run"], "C" if r["status"] == "GOAL_REACHED" else "A"] +
        [f"{r[k]:.4f}" for k in ("tape_x_m", "odom_x_m", "odom_y_m", "ekf_x_m", "ekf_y_m")] for r in paired])
    text("For either estimator, e_x = 100(x_estimate - x_tape), e_y = 100(y_estimate - y_tape), and d = sqrt(e_x^2 + e_y^2), in cm. Final EKF one-sigma uncertainties are sigma_x = 100 sqrt(P_xx) and sigma_y = 100 sqrt(P_yy). The table includes both coordinate errors and uncertainties for direct comparison.")
    table(["Trial", "Odom d", "EKF d", "EKF e_x", "EKF e_y", "sigma_x", "sigma_y"], [
        [r["run"] + ("*" if r["status"].startswith("ABORT") else "")] +
        [f"{r[k]:.2f}" for k in ("odom_error_cm", "ekf_error_cm", "ekf_ex_cm", "ekf_ey_cm", "sigma_x_cm", "sigma_y_cm")] for r in paired])
    text("* Tag-loss abort. All entries in this second table are cm. The logged estimates are at the stop-command time; tape measurements were taken after settling. Odometry signed coordinate errors and full-precision values are in results/physical_run_metrics.csv.")
    text("Unmatched run11: front gap 19 cm, derived endpoint (1.320, -0.660) m. There is no archived estimate or covariance for this measurement, so it is excluded from all estimator accuracy and uncertainty calculations. No values were inferred for it.")
    page()
    heading("4. Estimated trajectories")
    blocks.append(("image", "required_01_trajectories.png"))
    text("Figure 1. Odometry-only and bearing-EKF estimated trajectories for all nine matched endpoints. Dashed coloured curves identify the two tag-loss aborts; the black dotted curve is the reference. Coloured crosses mark tape endpoints. Curves are estimates, not independently measured physical paths.")
    table(["Metric", "All 9 measured endpoints", "7 normal completions"], [
        ["Mean odometry error (cm)", f"{all_stats['odom']['mean_error_cm']:.2f}", f"{summary['odom']['mean_error_cm']:.2f}"],
        ["Mean EKF error (cm)", f"{all_stats['ekf']['mean_error_cm']:.2f}", f"{summary['ekf']['mean_error_cm']:.2f}"],
        ["Odometry endpoint RMSE (cm)", f"{all_stats['odom']['rmse_cm']:.2f}", f"{summary['odom']['rmse_cm']:.2f}"],
        ["EKF endpoint RMSE (cm)", f"{all_stats['ekf']['rmse_cm']:.2f}", f"{summary['ekf']['rmse_cm']:.2f}"],
        ["Trials with smaller EKF error", f"{all_stats['ekf_closer']} / 9", f"{summary['ekf_closer']} / 7"],
    ])
    text(f"Across nine measured endpoints the mean EKF error is {all_stats['mean_error_reduction_pct']:.1f}% lower than odometry. On the seven normal completions, the corresponding reduction is {summary['mean_error_reduction_pct']:.1f}%. These are separate cohorts: the nine-endpoint result includes aborted motion and does not demonstrate nine successful goal arrivals. The EKF improves some trials and worsens others.")
    text("The fixed tag bearing mainly constrains direction relative to the camera. A single angular observation does not independently determine range and all three pose components. Motion, initial pose and cross-covariances allow bearing information to affect position and heading. In the completed subset, mean signed y error improves from -2.81 cm to -0.43 cm, while EKF signed x bias is +2.28 cm. This explains why better lateral agreement need not improve every endpoint distance.")
    page()
    heading("5. Uncertainty consistency and discussion")
    text("The per-trial table in Section 3 places signed EKF coordinate errors beside final sigma_x and sigma_y. Compare |e_x| with sigma_x and |e_y| with sigma_y. These comparisons use the corresponding diagonal of P rather than equating Euclidean error with a one-dimensional standard deviation. The assignment explicitly requests estimated trajectory plots; uncertainty is reported numerically and discussed here, without additional diagnostic graphs.")
    text(f"For all nine matched endpoints, {all_stats['one_sigma_x']} of 9 absolute x errors and {all_stats['one_sigma_y']} of 9 absolute y errors are within their respective one-sigma values. The seven-completion subset has 7 of 7 in both coordinates; its mean sigma_x is {summary['sigma_x_mean_cm']:.2f} cm and mean sigma_y is {summary['sigma_y_mean_cm']:.2f} cm. This sample suggests conservative coordinate bounds for the observed endpoints, but cannot establish calibration. Shared geometry and measurement assumptions, correlated trials, unknown tape uncertainty and x-y covariance limit that conclusion.")
    text("Kalman gain converts a bearing innovation into corrections of x, y and heading. Its value depends on P, H and R: higher predicted uncertainty can increase correction weight in directions correlated with the bearing, while larger R reduces reliance on the camera. Motion covariance propagation accounts for uncertainty accumulated between observations; the Joseph correction updates both variances and cross-covariances. Accepted innovations are gated, so their small size alone does not establish localization accuracy.")
    text("Possible errors include wheel slip, odometry velocity uncertainty, initial placement, camera intrinsics and mounting offset, tag position, timestamp delays, settling motion, and manual tape alignment. Numeric endpoint yaw and lateral tape resolution were not supplied. Several final ToF readings exceed 3 m while tape gaps are 15-20 cm, so ToF does not independently validate front clearance. The ten tape gaps average 18.50 cm against a 15 cm target, a 3.50 cm mean shortfall in longitudinal travel. The assignment assesses localization; target-gap error is a separate controller/setup observation.")
    page()
    heading("6. Reproducibility and submission status")
    text("The archive contains 18 timestamped attempts: 11 normal completions, four tag-loss aborts, two odometry aborts and one start timeout. Nine attempts have matched tape endpoints. The remaining completed attempts lack uniquely associated independent measurements and are excluded from accuracy claims. Nine measured endpoints meet the numerical 8-10 comparison range only when the two explicitly labelled aborts are included; there are seven completed paired trials. If eight completed trials are required, at least one further completed measured trial is still needed.")
    text(f"All {summary['replayed_attempts']} nonempty event logs replayed successfully with this implementation; maximum state/covariance difference was {summary['replay_max_difference']:.3g}. Replay checks consistency of extracted odometry inputs, bearing events and saved filter states. Raw camera images are absent, so replay cannot independently verify original tag detection.")
    text("Source and recorded data: " + REPO_URL)
    text("Install requirements-report.txt and run python3 physical_report.py from the repository. This rebuilds the required trajectory plots, physical_run_metrics.csv, summary.json, complete matched endpoint ledger, recorded_config.json, and this PDF/DOCX. Input endpoint_measurements.csv transcribes the existing report and metrics; it does not add newly measured data. The recorded configuration comes from trial metadata. config.json remains a safe setup template and must not be treated as a verified live calibration.")
    text("Code: core.py implements motion, analytic Jacobians, EKF and control; vision.py extracts tag bearing; run_ros2.py handles ROS sensors and stopping; recording.py writes full covariance logs; replay.py verifies events; physical_report.py generates this analysis and report. The existing general plot_results.py pipeline still selects normal completions and now has a complete ledger for the seven measured completed runs.")
    text("Verification on 30 November 2026: all 32 tests passed using NumPy, Matplotlib and Ubuntu OpenCV 4.6.0. Coverage includes motion/bearing Jacobians, covariance, event replay, real synthetic AprilTag detection, image parsing, setup validation, mocked ROS stopping, and physical cohort provenance. Older OpenCV bindings now use the supported detector-parameter factory. Physical operation is evidenced by archived logs; mocked ROS tests do not validate live hardware.")
    heading("Submission items")
    table(["Item", "Status"], [
        ["Method, setup, Q/R, endpoint tables and discussion", "Included in this report"],
        ["Required trajectory plots", "Odometry and EKF panels included; uncertainties tabulated"],
        ["GitHub code and reproducible analysis", REPO_URL],
        ["Curved-path variation", "Accepted variation confirmed by experimenter"],
        ["Demonstration video", "Updated video supplied at 16.31.37, included unchanged: " + VIDEO_URL],
        ["Optional omitted-propagation comparison", "Not undertaken; optional"],
    ])
    text("References: Advanced Robotics SCE 672, Project Phase 4 assignment (supplied PDF); supplied Waleed Afzaal Phase 4 source/example, adapted with attribution; this repository's configuration, physical event logs and tape endpoint records. No other student's endpoint results or simulated trajectories are used as physical evidence.")
    return blocks


def render(output, blocks):
    from docx import Document
    from docx.oxml import OxmlElement
    from docx.oxml.ns import qn
    from docx.opc.constants import RELATIONSHIP_TYPE as RT
    from docx.shared import Inches, Pt
    from reportlab.lib import colors
    from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
    from reportlab.lib.pagesizes import A4
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, Image, PageBreak

    dest = output / "report"
    dest.mkdir(parents=True, exist_ok=True)
    base = dest / "RoboMaster_Phase4_Physical_Report"
    font_dir = Path("/usr/share/fonts/truetype/dejavu")
    for name, filename in (("Report", "DejaVuSans.ttf"), ("ReportBold", "DejaVuSans-Bold.ttf")):
        pdfmetrics.registerFont(TTFont(name, str(font_dir / filename)))
    pdfmetrics.registerFontFamily("Report", normal="Report", bold="ReportBold", italic="Report", boldItalic="ReportBold")
    styles = getSampleStyleSheet()
    styles.add(ParagraphStyle(name="BodyReport", fontName="Report", fontSize=9, leading=13, spaceAfter=8))
    styles.add(ParagraphStyle(name="HeadingReport", fontName="ReportBold", fontSize=13, leading=17, spaceBefore=8, spaceAfter=10, textColor=colors.HexColor("#173f5f")))
    styles.add(ParagraphStyle(name="TitleReport", fontName="ReportBold", fontSize=21, leading=26, spaceAfter=14, textColor=colors.HexColor("#173f5f")))
    styles.add(ParagraphStyle(name="CellReport", fontName="Report", fontSize=7.3, leading=10))
    doc = Document()
    section = doc.sections[0]
    section.page_width, section.page_height = Inches(8.27), Inches(11.69)
    section.top_margin = section.bottom_margin = Inches(.6)
    section.left_margin = section.right_margin = Inches(.65)
    normal = doc.styles["Normal"]
    normal.font.name, normal.font.size = "DejaVu Sans", Pt(9)
    normal.paragraph_format.space_after = Pt(7)
    section.footer.paragraphs[0].text = "Faisal Zahid | SCE 672 | RoboMaster Phase 4"
    story = []
    width = A4[0] - 2 * 46.8
    def pdf_text(content):
        return re.sub(r"https://[^\s<>]+", lambda m: '<link href="' + m[0] + '" color="#173f5f">' + m[0] + '</link>', escape(str(content)))

    def word_text(paragraph, content):
        for token in re.split(r"(https://\S+)", str(content)):
            if not token.startswith("https://"):
                paragraph.add_run(token)
                continue
            link = OxmlElement("w:hyperlink")
            link.set(qn("r:id"), paragraph.part.relate_to(token, RT.HYPERLINK, is_external=True))
            run = OxmlElement("w:r")
            props = OxmlElement("w:rPr")
            style = OxmlElement("w:rStyle")
            style.set(qn("w:val"), "Hyperlink")
            props.append(style)
            run.append(props)
            value = OxmlElement("w:t")
            value.text = token
            run.append(value)
            link.append(run)
            paragraph._p.append(link)
    for kind, content in blocks:
        if kind == "page":
            story.append(PageBreak()); doc.add_page_break()
        elif kind == "image":
            path = output / "figures" / content
            from PIL import Image as PILImage
            with PILImage.open(path) as im:
                height = width * im.height / im.width
            story.append(Image(str(path), width=width, height=height))
            doc.add_picture(str(path), width=Inches(6.95))
        elif kind == "table":
            rendered = [[Paragraph(pdf_text(cell), styles["CellReport"]) for cell in row] for row in content]
            cols = len(content[0])
            widths = [width / cols] * cols
            if cols == 2: widths = [width * .35, width * .65]
            table = Table(rendered, colWidths=widths, repeatRows=1, hAlign="LEFT")
            table.setStyle(TableStyle([
                ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e3edf4")),
                ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#f5f7f9")]),
                ("VALIGN", (0, 0), (-1, -1), "TOP"),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
                ("TOPPADDING", (0, 0), (-1, -1), 6),
                ("LINEBELOW", (0, 0), (-1, 0), .5, colors.HexColor("#b0c3d0")),
            ]))
            story.extend([table, Spacer(1, 10)])
            word_table = doc.add_table(rows=0, cols=cols)
            word_table.style = "Light Shading Accent 1"
            for row in content:
                cells = word_table.add_row().cells
                for cell, value in zip(cells, row):
                    word_text(cell.paragraphs[0], value)
                    for p in cell.paragraphs:
                        for run in p.runs: run.font.size = Pt(8)
            doc.add_paragraph()
        else:
            style = {"title": "TitleReport", "heading": "HeadingReport", "text": "BodyReport"}[kind]
            story.append(Paragraph(pdf_text(content), styles[style]))
            if kind == "title": doc.add_heading(content, 0)
            elif kind == "heading": doc.add_heading(content, 1)
            else: word_text(doc.add_paragraph(), content)
    def footer(canvas, document):
        canvas.saveState()
        canvas.setFont("Report", 8)
        canvas.setFillColor(colors.HexColor("#52616b"))
        canvas.drawString(46.8, 25, "Faisal Zahid | SCE 672 | RoboMaster Phase 4")
        canvas.drawRightString(A4[0] - 46.8, 25, str(document.page))
        canvas.restoreState()
    SimpleDocTemplate(str(base.with_suffix(".pdf")), pagesize=A4,
                      leftMargin=46.8, rightMargin=46.8, topMargin=38, bottomMargin=42,
                      title="RoboMaster Bearing EKF Localization", author="Faisal Zahid").build(story, onFirstPage=footer, onLaterPages=footer)
    doc.save(base.with_suffix(".docx"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    cfg, metrics, paired, completed, traces, summary = analyze(output)
    figures(output, cfg, paired, traces)
    render(output, report_blocks(cfg, metrics, paired, completed, summary))
    print(json.dumps({"measured_endpoints": len(paired), "normal_completions": len(completed),
                      "completed_mean_errors_cm": [summary[m]["mean_error_cm"] for m in ("odom", "ekf")],
                      "all_measured_mean_errors_cm": [summary["all_measured_endpoints"][m]["mean_error_cm"] for m in ("odom", "ekf")],
                      "output": str(output)}, indent=2))


if __name__ == "__main__":
    main()
