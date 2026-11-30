# RoboMaster bearing EKF experiment results

**SIMULATION: SYNTHETIC DATA ONLY. Not physical experimental results.**

## Setup

| Quantity | Value |
|---|---|
| Start centre and heading | (0, 0) m, 0 rad |
| Tag family and ID | 25h9, ID 1 |
| Fixed tag coordinates | (1.670, -0.660) m |
| Robot-centre goal | (1.360, -0.660) m |
| Final heading | 0.0 degrees |
| Planned front gap | 15.0 cm |
| Centre to front | 16.0 cm |
| Cubic reference duration | 32.0 s |
| Successful trials | 3 |
| Trials with independent endpoint data | 3 |

The fixed world frame has x forward at the start and y left. A tag to the right therefore has negative y. The robot follows a cubic spatial curve with cubic forward timing. It ends facing the tag, with its front boundary parallel to the assumed tag surface. The odometry-only and EKF curves are two position estimates from the same EKF-controlled physical run.

## Estimation and control

The state is [x, y, heading]. Consecutive odometry poses are transformed into body-frame increments for Euler prediction. Camera bearing to the known tag supplies the scalar correction. Camera-derived metric depth is diagnostic only and never enters the EKF update. The camera's offset and yaw are included in the bearing model.

Prediction covariance is Pminus = F P F^T + G Q G^T. The wrapped innovation is nu = wrap(z - h(xminus)); S = H Pminus H^T + R; K = Pminus H^T / S. The state is corrected by K nu and the heading is wrapped. The covariance correction uses the Joseph form (I-KH) Pminus (I-KH)^T + K R K^T.

Q uses squared per-sample body-velocity standard deviations [0.03, 0.04, 0.05]; R = 0.0004 rad^2. Initial pose standard deviations are [0.02, 0.02, 0.035]. These are fixed engineering assumptions, not statistically identified moving-sensor noise estimates. G includes the time step, so the injected pose covariance depends on the sampling interval.

Normal completion requires position error <= 2.5 cm and heading error <= 0.100 rad for 0.40 s, after at least 70% of the reference duration. ToF slows the approach and provides a separate emergency stop; it is not the successful goal criterion. Stale sensors, odometry jumps, and timeouts cause pauses or aborts.

## Endpoint results

Errors below are estimate minus independently measured endpoint; all error/uncertainty entries are centimetres.

| Run | Actual x m | Actual y m | Odom ex | Odom ey | Odom distance | EKF ex | EKF ey | EKF distance | sigma x | sigma y |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sim01 | 1.2871 | -0.6380 | 7.40 | -1.12 | 7.48 | 5.68 | -2.04 | 6.04 | 4.17 | 1.45 |
| sim02 | 1.3386 | -0.6403 | 2.67 | 2.81 | 3.87 | 0.47 | -1.84 | 1.90 | 4.18 | 1.44 |
| sim03 | 1.2774 | -0.6429 | 9.00 | 3.98 | 9.84 | 6.69 | -1.49 | 6.86 | 4.15 | 1.42 |

| Metric | Odometry | Bearing EKF |
|---|---:|---:|
| Mean endpoint distance (cm) | 7.06 | 4.93 |
| Endpoint RMSE (cm) | 7.48 | 5.39 |
| Largest endpoint distance (cm) | 9.84 | 6.86 |

The EKF was nominally closer to the recorded endpoint in 3 of 3 paired runs. Absolute endpoint coordinate errors were within their one-sigma values for x in 1 of 3 runs and for y in 0 of 3 runs.

## Figures

### Planned curve and robot footprints

![Planned curve and robot footprints](planned_cubic.png)

### Estimated trajectories

![Estimated trajectories](01_trajectories.png)

### Estimated pose vs time

![Estimated pose vs time](02_pose_vs_time.png)

### Reported one-sigma uncertainties

![Reported one-sigma uncertainties](03_uncertainty.png)

### Bearing innovations and NIS

![Bearing innovations and NIS](04_innovation_nis.png)

### Kalman gains

![Kalman gains](05_kalman_gains.png)

### Distance of estimates from reference

![Distance of estimates from reference](06_reference_deviation.png)

### Sensor ages

![Sensor ages](07_sensor_ages.png)

### Endpoint errors and reported uncertainty

![Endpoint errors and reported uncertainty](08_endpoint_errors_uncertainty.png)

## Interpretation and limits

Tape provides approximate final positions, not continuous physical ground truth. Deviation from the planned curve is not full-path localization error. The one-sigma check is coordinate-wise and ignores x/y correlation and unknown tape uncertainty; it does not establish statistically calibrated covariance. Accepted NIS values are truncated by observation gating and cannot alone establish filter consistency. Measured endpoint position is taken after settling, whereas the final logged state is recorded as the stop command is issued. Heading errors are available only if independent numeric heading measurements were entered. Camera calibration, mounting offsets, wheel slip, start alignment, transport delays, and manual measurements can contribute error; their separate effects were not identified.

Excluded attempts (metadata terminal status):

None.

Method adapted from the supplied Waleed Afzaal RoboMaster Phase 4 project. This file contains only values calculated from this package's new trial logs.
