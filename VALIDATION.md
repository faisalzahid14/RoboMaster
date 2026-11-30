# Validation

Validated 30 November 2026 without a physical robot or running ROS 2 driver.

- 29 tests passed with NumPy and OpenCV contrib headless 4.10.0.84.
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

The real driver launch, ROS transport, measurement GUI, camera mounting,
range-sensor placement, command signs, stopping distance, and robot behaviour
have not been verified on your hardware. Run the stationary checks and an
uncounted pilot before counted trials. The simulator does not predict actual
RoboMaster performance.
