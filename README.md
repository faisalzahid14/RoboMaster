# RoboMaster EKF: AprilTag 1 (25h9), tag ahead and right

Prepared for Faisal Zahid's repeat of the supplied Phase 4 experiment.
Read `QUICKSTART.md` for the terminal-by-terminal sequence.

## Your fixed geometry

The robot starts at its geometric centre `(0,0)`, facing +x. Left is +y,
right is -y, and anticlockwise heading is positive.

| Quantity | Value | Status |
|---|---:|---|
| Robot length | 0.320 m | User supplied |
| Robot width | 0.245 m | User supplied |
| Centre to front | 0.160 m | Half the length; assumes geometric centre and no protruding part |
| Tag x | 1.670 m | User supplied, from starting robot centre |
| Tag y | -0.660 m | User supplied, 66 cm to the right |
| Tag | ID 1, family 25h9 | User supplied |
| Required front-to-tag gap | 0.150 m | User supplied |
| Final heading | 0 degrees | Assumes tag surface is perpendicular to +x |
| Final robot-centre x | **1.360 m** | 1.670 - 0.150 - 0.160 |
| Final robot-centre y | **-0.660 m** | Centred on the tag |
| Final front boundary x | 1.520 m | 1.360 + 0.160 |
| Final rear boundary x | 1.200 m | 1.360 - 0.160 |
| Printed tag edge | Not yet supplied | Enter its measured outer black-square edge |
| Camera x offset | -0.0335 m | Provisional value from source; verify your camera |
| Camera y offset/yaw | 0 m / 0 degrees | Assumptions; check in stationary measurements |

The robot ends facing the tag. Its **front boundary** is parallel to the tag
surface; its longitudinal axis is perpendicular to that surface. Its final
heading is parallel to the initial heading. If the tag surface is angled,
the final heading and derived goal must be changed. The tag face is assumed
coplanar with the obstacle surface used for the gap measurement. A tag on a
stand with a different obstacle offset needs that offset included.

Width is used to draw the robot footprint; it is not subtracted from x.
For a 32 cm full robot length and a geometric centre, half-length is the right
front offset. If an arm/gripper protrudes beyond the measured 32 cm, measure
the actual frontmost boundary and update `centre_to_front_m`.

## What is implemented

The method follows the supplied Waleed Afzaal Phase 4 project:

1. State `[x,y,heading]` and full 3x3 covariance.
2. Body-frame motion reconstructed from successive driver odometry poses.
3. Euler prediction with state/input Jacobians and covariance propagation.
4. Camera **bearing** to the fixed known tag for correction.
5. Wrapped innovation, Kalman gain, and Joseph covariance update.
6. A cubic spatial path, smooth cubic timing, and bounded feedback control.
7. Goal-position/heading completion, with separate ToF slowing/emergency stop.
8. Independent tape endpoints for eight to ten repeated trials.
9. Estimated paths, filter uncertainty, innovation, gains, endpoint tables,
   replayable event logs, and an automatically generated results write-up.

The detector uses OpenCV's `DICT_APRILTAG_25h9`, **not 36h11**. It supports
`ArucoDetector` and the older `detectMarkers` Python interface. A marker ID alone
does not identify its family; both must match the printed tag.

`measure_tag.py` creates **no velocity publisher**. It checks the observed
bearing, optionally estimates metric tag position from the entered tag size,
reports ToF and stationary odometry, and records calibration checks. The metric
camera position is diagnostic; it is not independent ground truth and is not
fed into the EKF. Known tag coordinates stay fixed at the tape-measured values.

The printed square size must be measured with a ruler. Measure the **outer
black border square**, excluding the white margin/paper. Camera-only absolute
range cannot be recovered from an unknown physical marker size. Bearing is
available even when size is not yet known. Metric camera diagnostics assume a
nearly level, rigidly mounted camera; material pitch/roll requires full 3D
camera-to-body calibration.

## Software and driver

Use your existing working ROS 2 installation, RoboMaster driver, and compatible
Python environment. Do not install another ROS distribution just because the
original experiment used a different one. `ros_env.sh` detects a single
installation under `/opt/ros` (or reuses `ROS_DISTRO`) and sources
`~/ros2_ws/install/setup.bash` if present. To use a different workspace, set
`RM_ROS_WORKSPACE` to that workspace before sourcing the script. If several
ROS distributions are installed, source the intended distribution first.

Dependencies: `rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, NumPy,
Matplotlib, and OpenCV with `aruco`. After sourcing the working ROS environment:

```bash
python3 -c "import rclpy,numpy,matplotlib,cv2; print(cv2.__version__,hasattr(cv2,'aruco'))"
```

`requirements.txt` supplies analysis dependencies. `requirements-vision.txt`
is only for environments without OpenCV/aruco. Avoid conflicting OpenCV wheels
or overwriting ROS system packages. Use a compatible environment, not a Python
virtual environment built for another Python version.

The optional `start_driver.py` helper is for the **jeguzzi-style
robomaster_ros driver used by the source**. It inspects the installed package,
launch file, and launch arguments before starting it. It requests chassis,
camera, ToF #0, 720p video, and a 0.5 s chassis command watchdog. It does not
publish velocity commands. It disables arm/gripper modules when these options
are available; it does not move them. Connection choices are `ap` for robot
Wi-Fi, `rndis` for USB, and `sta` for router mode. If your driver differs, use
your existing working launch command. This package does not include or install
a replacement driver.

The source used these interfaces:

| Config key | Original topic | ROS type |
|---|---|---|
| odom | `/odom` | nav_msgs/msg/Odometry |
| image | `/camera/image_color` | sensor_msgs/msg/Image |
| camera_info | `/camera/camera_info` | sensor_msgs/msg/CameraInfo |
| range | `/range_0` | sensor_msgs/msg/Range |
| cmd_vel | `/cmd_vel` | geometry_msgs/msg/Twist |

The measurement tool resolves unique live sensor topics by type if names differ
(e.g. `/camera/image_raw`), and writes the mapping to `config.json`. Ambiguous
sensor topics require an explicit selection; none is guessed. The standard
command topic can also be resolved if there is one namespaced `/cmd_vel`.
Verify the saved command topic and body command conventions: x forward, y left,
z anticlockwise. Stop other teleop/velocity publishers before a physical run.

Images must be raw bgr8/rgb8/mono8, with calibrated CameraInfo matching their
resolution and field of view. Pinhole plumb_bob/rational_polynomial distortion
is supported. Equidistant/fisheye calibration is not handled by this adapter.
A 720p calibration YAML already present in your driver is used by default.
If needed pass your actual matching file via `start_driver.py --calibration`.
A generic camera matrix must not be used to claim accurate metric range.

## Path and control

Duration T is proposed as 32 s for the initial pilot. Let tau=clip(t/T,0,1),
u=3*tau^2-2*tau^3, X=1.36, and Y=-0.66:

```
x_r = X*u
y_r = Y*(3*u^2-2*u^3)
theta_r = atan((Y/X)*6*u*(1-u))
```

The spatial relationship y(x) is cubic. The composed y(t) has higher order;
this is the same construction as in the ZIP. Speed and heading begin/end at
zero. The robot turns right and straightens to park, without separate x-then-y
motion. The program also supports a nonzero final heading within the
x-monotone path's supported range.

Control follows the EKF estimate and combines feedforward with body-frame
position/heading feedback. Commands are limited to 0.12 m/s forward,
0.05 m/s sideways, and 0.25 rad/s. Translation slows to 0.04 m/s near the box.
Normal completion requires estimated position within 2.5 cm, heading within
0.10 rad, a 0.40 s hold, and at least 70% of planned time. These are tolerances,
so a requested 15 cm gap is a target, not a guarantee of exact physical spacing.
The independent tape results measure the actual spacing/position.

The original 0.19 m ToF emergency threshold is unsuitable to copy blindly for
a 15 cm gap. The new provisional threshold is **0.10 m**. ToF's origin differs
from the robot front, so `measure_tag.py --at-goal` records the sensor's actual
reading when you manually place the robot at the intended goal. It must be
more than 2 cm above the abort threshold. Check that threshold against the
real front boundary and stopping distance; do not merely lower it to hide a
wrong sensor orientation or an obstruction. Missing/nonfinite ToF causes a
pause, not an assumption of clear space.

`prepare_run.py` validates matching stationary start and goal checks before
setting `setup_measured=true`. Changes to geometry/tag/camera/range threshold
or topic mapping invalidate those records. Physically return to the marked
start before enabling motion. Checks do not establish that the complete path
is clear; verify the route as part of the experiment setup.

Stale sensors pause motion, prolonged loss aborts, and odometry jumps/control
stalls/timeouts abort. Preview does not create a command publisher. Ctrl+C
commands zero. Physical stop delivery depends on your working network,
driver, and watchdog. Keep your normal manual stop arrangement.

## EKF mathematics and timing

For body velocities vx,vy,wz and interval dt:

```
x_minus = x + (vx*cos(theta)-vy*sin(theta))*dt
y_minus = y + (vx*sin(theta)+vy*cos(theta))*dt
theta_minus = wrap(theta+wz*dt)
P_minus = F*P*F.T + G*Q*G.T
```

With camera offset (a,b), rotate its position into the world frame:

```
xc = x + a*cos(theta)-b*sin(theta)
yc = y + a*sin(theta)+b*cos(theta)
dx = tag_x-xc ; dy = tag_y-yc
h = wrap(theta+camera_yaw-atan2(dy,dx))
H = [-dy/r^2, dx/r^2, 1+(dx*yc_prime-dy*xc_prime)/r^2]
```

Here r^2=dx^2+dy^2, xc_prime=-a*sin(theta)-b*cos(theta), and
yc_prime=a*cos(theta)-b*sin(theta). Bearing is **right-positive**, while body
yaw is left-positive. The tag at the start should therefore give a positive
bearing, about +21.2 degrees with the provisional camera offset.

```
nu = wrap(z-h)
S = H*P_minus*H.T + R
K = P_minus*H.T/S
x_plus = x_minus+K*nu
P_plus = (I-KH)*P_minus*(I-KH).T + K*R*K.T
```

Jacobian and covariance code is in `core.py`. Q retains the source convention:
diag(0.03^2,0.04^2,0.05^2), a per-sample body-velocity-error covariance.
G includes dt, so injected pose noise scales as dt^2 and depends on sample
rate. R=0.02^2 rad^2 and initial standard deviations are [0.02,0.02,0.035].
These are engineering assumptions, not identified moving-sensor statistics.
Do not tune against the counted tape endpoints and call that independent
validation. Keep them fixed during counted trials.

Corners are undistorted before finding their diagonal intersection and
calculating the bearing. solvePnP depth is logged only when measured marker
size is available. A single bearing does not independently determine all
three pose coordinates; the known initial pose, odometry, and motion geometry
are essential. No full bearing-only observability claim is made here.

Subscriptions use ROS sensor-data QoS. Stamps must be nonzero, increasing,
and on the same clock as ROS time. Old/duplicate messages do not refresh
sensor age. Images older than 0.30 s or over 0.20 s from the latest odometry
stamp are excluded from correction. The filter operates in bounded-delay,
callback-arrival order; it does not rewind delayed states or provide an
optimal synchronized smoother. Keep the camera rigid and do not change
zoom/resolution/calibration between trials.

## Logs, endpoint evaluation, and graphs

Each attempt creates a timestamped folder under `runs/`:

- metadata.json: mode, status, full config snapshot, label, UTC time.
- trace.csv: odometry/EKF/reference pose, commands, full symmetric covariance,
  sigmas, sensor timestamps/ages, and accepted-update count.
- events.csv: prediction velocities/dt and bearing observations with innovation,
  S, NIS, candidate gain, gate decision, and post-event state/covariance.

`replay.py` verifies state, covariance, and gating from the logged events. This
replays extracted observations, not raw camera detection. Use a ROS bag as
well if you need original images. No image/video ground truth is fabricated.

For each successful run, measure the final **robot-centre** world x/y with tape.
Right is negative. With a front-parallel robot and a tag surface at x=1.67:

```
x_actual = 1.67-centre_to_tag_distance_m
y_actual = -0.66+left_of_tag_offset_m
```

The interactive endpoint tool asks in centimetres and stores metres. Measure
every run independently; do not enter the planned goal as if it were measured.
It can also record a measured front gap. Heading error is calculated only if
you supply an independently measured numeric heading through the CLI option.
Visual alignment alone is not a numeric heading measurement.

Use the same start mark, tag, reference, calibration, gains, and Q/R for eight
to ten counted runs. Moving pilots should use `--output pilot_runs`; preview
and failed attempts are excluded from successful endpoint averages. Keep
failed attempts for transparency. Different configurations/modes cannot be
pooled. The endpoint helper uses the most recent physical attempt, and refuses
to substitute an earlier successful attempt when the newest one failed.

`plot_results.py runs --out results` creates:

| File | Meaning |
|---|---|
| planned_cubic.png | Curve, 32x24.5 cm footprints, gap, speed, heading |
| 01_trajectories.png | Estimated odometry/EKF paths and independent endpoints if supplied |
| 02_pose_vs_time.png | x, y, heading against the reference |
| 03_uncertainty.png | Reported sigma x, sigma y, sigma heading |
| 04_innovation_nis.png | Bearing innovations/NIS and rejected observations |
| 05_kalman_gains.png | Three gain components at accepted corrections |
| 06_reference_deviation.png | Distance of each position estimate from reference |
| 07_sensor_ages.png | Odometry, tag, and ToF ages |
| 08_endpoint_errors_uncertainty.png | Endpoint errors and one-sigma comparisons, with tape data |
| endpoint_metrics.csv | Per-run signed errors, Euclidean errors, uncertainties |
| summary.json | Counts, means, endpoint RMSE, exclusions, coverage counts |
| EKF_Phase4_Results.md | Generated results write-up with tables and figures |

For each method, ex=x_est-x_actual, ey=y_est-y_actual, d=sqrt(ex^2+ey^2).
Mean endpoint error is mean(d), and endpoint RMSE=sqrt(mean(d^2)). Covariance
provides sigma x=sqrt(Pxx), sigma y=sqrt(Pyy). Tape gives endpoint-only,
approximate ground truth; reference deviation is not full-path localization
error. Small-sample coordinate-wise one-sigma coverage ignores correlation and
unknown tape uncertainty and does not prove statistical calibration. Accepted
NIS values are truncated by gating and do not alone establish consistency.
The final log is taken as stop is commanded; tape is taken after settling.

Without an endpoint ledger, plotting still works but does not invent accuracy
or endpoint coverage. Old endpoint-only artifacts are removed if the ledger
is absent. The generated report labels simulated results explicitly.

## Verification and limitations

Run `python3 -m unittest discover -s tests -v`. OpenCV tests are skipped if
OpenCV is unavailable. Tests cover finite-difference Jacobians, right/left
mirroring, covariance, gating, actual synthetic 25h9 ID 1 detection, image
stride, command bounds, exact replay, mocked ROS stop behaviour, your geometry,
driver argument construction, topic ambiguity, and setup-record validity.

`examples/` contains synthetic demonstrations, not measured robot performance.
A new demonstration can be generated without ROS/OpenCV using:

```bash
python3 simulate.py --runs 3 --output demo_runs
python3 plot_results.py demo_runs --out demo_results
```

The simulator is illustrative, not a validated RoboMaster digital twin.
This package has not been tested with your live robot/driver/camera/network.
Validate sensor signs, camera calibration, actual stopping gap, and the route
in stationary checks and an uncounted pilot before the repeated experiment.

## Provenance and references

- User-supplied RoboMster-Phase-4-main(1).zip, Waleed Afzaal, November 2026:
  bearing EKF method, odometry increments, controller structure, covariance
  convention, and evaluation approach. Old student's physical results are not
  included as your results.
- [OpenCV AprilTag dictionary definitions](https://docs.opencv.org/4.13.0/de/d67/group__objdetect__aruco.html).
- [OpenCV calibration/undistortPoints](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).
- [RoboMaster ROS launch arguments](https://jeguzzi.github.io/robomaster_ros/robomaster_ros.html).
- [RoboMaster ROS connection modes](https://jeguzzi.github.io/robomaster_ros/getting_started.html).

## Physical experiment report (November 2026)

The six-page [physical run report](report/RoboMaster_Phase4_Physical_Report.pdf) and editable [DOCX](report/RoboMaster_Phase4_Physical_Report.docx) contain the method, setup, Q/R selection rationale, endpoint estimates and errors, per-trial sigma x/y, and discussion. The report contains only the explicitly required trajectory plots, combined in one figure with odometry and EKF panels. Coordinate errors and one-sigma uncertainties are tabulated and discussed. Other diagnostic figures in `figures/` are supplementary and are not included in the report.

Ten front-gap measurements average 18.5 cm against a 15 cm target. Nine have matching logs: seven GOAL_REACHED trials and two ABORT_TAG_LOST trials (run03 and run09). All nine endpoint comparisons are now tabulated with terminal status. Their mean errors are 3.66 cm for odometry and 2.04 cm for EKF. The separately retained seven-completion subset has means 3.41 cm and 2.38 cm. Run11 has no matching log and contributes no estimator accuracy or uncertainty result. Nine measured endpoints do not mean nine successful goal completions; if eight completed paired trials are required, another measured completion is needed.

The assignment's straight-path setup was varied to the curved path, confirmed as accepted by the experimenter for this submission. No straight-line trial results are claimed.

The raw logs supplied for this analysis, including attempts excluded from paired statistics, are in [`results/physical_runs/`](results/physical_runs/).

### Rebuild the physical submission

Use a separate analysis environment so report dependencies do not alter the ROS installation:

```bash
python3 -m venv --system-site-packages /tmp/robomaster-report-env
/tmp/robomaster-report-env/bin/python -m pip install -r requirements-report.txt
/tmp/robomaster-report-env/bin/python physical_report.py
```

The PDF renderer uses DejaVu Sans from `/usr/share/fonts/truetype/dejavu/`, normally supplied by Ubuntu's `fonts-dejavu-core` package. `--output-dir /tmp/phase4-report-preview` builds a separate preview without replacing the submission artifacts.

The script reads [`endpoint_measurements.csv`](results/endpoint_measurements.csv) and the original trace/metadata archive, verifies all nonempty EKF event logs, and rebuilds:

- The PDF/DOCX report and `figures/required_01_trajectories.png`.
- `results/physical_run_metrics.csv` and `results/summary.json`, with separate completed-only and all-measured cohorts.
- The nine-entry `results/physical_runs/ground_truth.csv`, preserving the aborted-trial status in each note. The general `plot_results.py` pipeline still selects GOAL_REACHED trials only.
- `results/recorded_config.json`, extracted from the identical physical metadata snapshots. This is the configuration used for analysis; `config.json` is a setup template, not a verified live configuration.

Endpoint input values were transcribed from the existing physical report and results, not newly measured. Heading and measurement resolution remain unknown. The optional comparison omitting covariance propagation was not undertaken.

### Demonstration video

**Upload pending:** the experimenter confirmed that a demonstration video exists and will upload it to GitHub. Upload it as `media/experimental_setup_and_motion.mp4`, or attach a larger video to a GitHub Release and add its URL here. The video should show the setup, known tag placement, marked starting pose, and robot motion. The video submission is not complete until the upload/link is available.
