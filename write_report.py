"""Generate a results write-up from calculated trial metrics, never invented data."""
from pathlib import Path
from core import goal


def generate(output, cfg, summary, metrics):
    mode = summary["mode"]
    end = goal(cfg)
    lines = ["# RoboMaster bearing EKF experiment results", "",
             "**SIMULATION: SYNTHETIC DATA ONLY. Not physical experimental results.**" if mode == "simulation" else "**Physical trial results. Independent tape measurements are endpoint-only approximations.**", "",
             "## Setup", "",
             "| Quantity | Value |", "|---|---|",
             f"| Start centre and heading | (0, 0) m, 0 rad |",
             f"| Tag family and ID | {cfg.get('tag_family', '36h11')}, ID {cfg['tag_id']} |",
             f"| Fixed tag coordinates | ({cfg['tag_xy_m'][0]:.3f}, {cfg['tag_xy_m'][1]:.3f}) m |",
             f"| Robot-centre goal | ({end[0]:.3f}, {end[1]:.3f}) m |",
             f"| Final heading | {cfg['goal_heading_deg']:.1f} degrees |",
             f"| Planned front gap | {cfg['front_gap_m']*100:.1f} cm |",
             f"| Centre to front | {cfg['centre_to_front_m']*100:.1f} cm |",
             f"| Cubic reference duration | {cfg['duration_s']:.1f} s |",
             f"| Successful trials | {summary['successful_runs']} |",
             f"| Trials with independent endpoint data | {summary['endpoint_measured_runs']} |", "",
             "The fixed world frame has x forward at the start and y left. A tag to the right therefore has negative y. "
             "The robot follows a cubic spatial curve with cubic forward timing. It ends facing the tag, with its front boundary parallel to the assumed tag surface. "
             "The odometry-only and EKF curves are two position estimates from the same EKF-controlled physical run.", "",
             "## Estimation and control", "",
             "The state is [x, y, heading]. Consecutive odometry poses are transformed into body-frame increments for Euler prediction. "
             "Camera bearing to the known tag supplies the scalar correction. Camera-derived metric depth is diagnostic only and never enters the EKF update. "
             "The camera's offset and yaw are included in the bearing model.", "",
             "Prediction covariance is Pminus = F P F^T + G Q G^T. The wrapped innovation is nu = wrap(z - h(xminus)); "
             "S = H Pminus H^T + R; K = Pminus H^T / S. The state is corrected by K nu and the heading is wrapped. "
             "The covariance correction uses the Joseph form (I-KH) Pminus (I-KH)^T + K R K^T.", "",
             f"Q uses squared per-sample body-velocity standard deviations {cfg['velocity_noise_std']}; "
             f"R = {cfg['bearing_noise_std_rad']**2:.6g} rad^2. Initial pose standard deviations are {cfg['initial_std']}. "
             "These are fixed engineering assumptions, not statistically identified moving-sensor noise estimates. G includes the time step, so the injected pose covariance depends on the sampling interval.", "",
             f"Normal completion requires position error <= {100*cfg['position_tolerance_m']:.1f} cm and heading error <= {cfg['heading_tolerance_rad']:.3f} rad "
             f"for {cfg['goal_hold_s']:.2f} s, after at least 70% of the reference duration. "
             "ToF slows the approach and provides a separate emergency stop; it is not the successful goal criterion. "
             "Stale sensors, odometry jumps, and timeouts cause pauses or aborts.", "",
             "## Endpoint results", ""]
    if metrics:
        lines += ["Errors below are estimate minus independently measured endpoint; all error/uncertainty entries are centimetres.", "",
                  "| Run | Actual x m | Actual y m | Odom ex | Odom ey | Odom distance | EKF ex | EKF ey | EKF distance | sigma x | sigma y |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for r in metrics:
            cells = [r['run'], f"{r['truth_x']:.4f}", f"{r['truth_y']:.4f}"]
            cells += [f"{100*r[k]:.2f}" for k in ("odom_ex_m", "odom_ey_m", "odom_distance_m", "ekf_ex_m", "ekf_ey_m", "ekf_distance_m", "sigma_x_m", "sigma_y_m")]
            lines.append("| "+" | ".join(cells)+" |")
        lines += ["", "| Metric | Odometry | Bearing EKF |", "|---|---:|---:|"]
        for key, label in (("mean_endpoint_error_cm", "Mean endpoint distance (cm)"),
                           ("endpoint_rmse_cm", "Endpoint RMSE (cm)"),
                           ("max_endpoint_error_cm", "Largest endpoint distance (cm)")):
            lines.append(f"| {label} | {summary['odom'][key]:.2f} | {summary['ekf'][key]:.2f} |")
        lines += ["", f"The EKF was nominally closer to the recorded endpoint in {summary['ekf_closer_count']} of {len(metrics)} paired runs. "
                  f"Absolute endpoint coordinate errors were within their one-sigma values for x in {summary['coordinate_1sigma_counts']['x']} of {len(metrics)} runs "
                  f"and for y in {summary['coordinate_1sigma_counts']['y']} of {len(metrics)} runs.", ""]
    else:
        lines += ["No independent endpoint ledger was supplied. Endpoint accuracy and uncertainty coverage have not been calculated.", ""]
    lines += ["## Figures", ""]
    names = [("planned_cubic.png", "Planned curve and robot footprints"),
             ("01_trajectories.png", "Estimated trajectories"), ("02_pose_vs_time.png", "Estimated pose vs time"),
             ("03_uncertainty.png", "Reported one-sigma uncertainties"), ("04_innovation_nis.png", "Bearing innovations and NIS"),
             ("05_kalman_gains.png", "Kalman gains"), ("06_reference_deviation.png", "Distance of estimates from reference"),
             ("07_sensor_ages.png", "Sensor ages")]
    if metrics:
        names.append(("08_endpoint_errors_uncertainty.png", "Endpoint errors and reported uncertainty"))
    for name, caption in names:
        lines += [f"### {caption}", "", f"![{caption}]({name})", ""]
    lines += ["## Interpretation and limits", "",
              "Tape provides approximate final positions, not continuous physical ground truth. Deviation from the planned curve is not full-path localization error. "
              "The one-sigma check is coordinate-wise and ignores x/y correlation and unknown tape uncertainty; it does not establish statistically calibrated covariance. "
              "Accepted NIS values are truncated by observation gating and cannot alone establish filter consistency. "
              "Measured endpoint position is taken after settling, whereas the final logged state is recorded as the stop command is issued. "
              "Heading errors are available only if independent numeric heading measurements were entered. "
              "Camera calibration, mounting offsets, wheel slip, start alignment, transport delays, and manual measurements can contribute error; their separate effects were not identified.", "",
              "Excluded attempts (metadata terminal status):", ""]
    lines += [f"- {r['folder']}: {r['status']} ({r['mode']})" for r in summary.get("excluded", [])] or ["None."]
    lines += ["", "Method adapted from the supplied Waleed Afzaal RoboMaster Phase 4 project. This file contains only values calculated from this package's new trial logs.", ""]
    path = Path(output)/"EKF_Phase4_Results.md"
    path.write_text("\n".join(lines))
    return path
