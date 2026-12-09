# Validation

Software revalidated 30 November 2026 without a connected physical robot or running ROS 2 driver. Archived physical logs were audited separately.

- All 32 tests passed with Python 3.12, NumPy, Matplotlib and Ubuntu OpenCV 4.6.0. Legacy OpenCV detector parameters use the factory constructor; test markers support both old and new APIs.
- Finite-difference motion/bearing Jacobians, covariance symmetry/positive
  definiteness, outlier rejection, command bounds, and event replay were checked.
- Actual synthetic AprilTag 25h9 ID 1 images were detected. Bearing can be
  obtained without marker size; metric depth is omitted until size is known.
- RGB padding/mono image parsing and projected distorted-tag bearing were checked.
- User geometry gives centre (1.36,-0.66), front x=1.52, and front gap 0.15 m.
- Mocked ROS tests cover preview without a publisher, tag-loss stopping, range
  abort, timestamp freshness, and delayed-control abort.
- Topic resolution rejects ambiguous choices. Driver command construction
  requires supported launch arguments and includes the chassis watchdog.
- Setup record signatures reject changed geometry.
- Three seeded synthetic trials and the plotting/report pipeline are included
  as illustrative examples, clearly labelled simulation.
- Three physical-report tests protect completed/aborted cohort separation, the original run02 measurement mapping, historical mean errors, and the unlogged run11 exclusion.
- All 17 nonempty archived event sequences replayed exactly in this environment. All 18 attempts have identical recorded configurations.
- Recomputed historical endpoint estimates, errors and uncertainties matched the previous metrics to numerical precision. There are nine matched measured endpoints, including two tag-loss aborts, and seven completed paired trials. The completed-only analysis pipeline independently reproduced the seven-run means.
- Rebuilt and inspected the six-page physical PDF. The editable DOCX contains one figure (the required odometry/EKF trajectory panels) and six tables. The report omits supplementary diagnostic graphs.

Physical motion and outcomes are documented by the archived trial logs and reported tape measurements. This audit does not independently verify driver launch, ROS transport, camera mounting, range-sensor placement, command signs, or stopping distance on live hardware. The curved-path variation was confirmed as accepted by the experimenter. The supplied demonstration video is included unchanged at `media/experimental_setup_and_motion.mp4` and linked in the README and report. Its SHA-256 matches the supplied file. The simulator does not predict actual RoboMaster performance.
