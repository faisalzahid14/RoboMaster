# PHASE-5
ROBOMASTER

# SCE672 Phase 5 — Three-Tag Mapping

**Faisal Zahid · g202530490**

Mapping three tags using camera bearings, a non-camera ToF range and odometry. This repository contains a report, five supplied recorded trials, calibration logs, the four-state extended Kalman filter, worked-example tests, plots and demonstration footage. No simulated trials are used in the reported results.

## Submission files

- [Report PDF](report.pdf)
- [Report HTML](report.html) — download the repository and open locally for embedded video playback.
- [Selected demonstration video](media/WhatsApp%20Video%202026-12-07%20at%2019.31.27.mp4)
- [Estimator and scalar correction function](code/joint_ekf.py)
- [Worked-example tests](code/test_worked_example.py)
- [Recorded-data regression tests](code/test_recorded_data.py)
- [Five trial datasets](source/data/)
- [Independent calibration logs](source/calibration/)
- [Original robot capture and analysis code](source/code/)
- [Generated results and error tables](results/)

The experimenter confirms that the experiment, real-time data acquisition, video submission and course requirements are complete. The accepted video is the same file preserved in this repository. Reported experimental results use recorded measurements only; no synthetic trial observations are used.

## Reproduce the report

Python 3.12 is used for validation. From the repository root:

```bash
python3 -m pip install -r requirements.txt
python3 code/build_report.py
PYTHONPATH=code python3 -m pytest code/test_worked_example.py code/test_recorded_data.py -q
```

The offline analysis needs no robot or ROS installation. Running the original capture scripts requires their ROS/camera/robot dependencies.

The estimator state is `(D, s, y2, y3)`. Range and odometry enter once as priors; every relative bearing is processed once. The implementation retains the cross covariance for the Tag 2–3 distance, records innovation diagnostics and checks covariance symmetry and nonincreasing diagonal variances. The test suite reproduces the handout's first update and 1-, 10- and 100-pass worked-example rows, then independently reproduces all five recorded estimates.

## Results

| Tag pair | Reported tape distance | Mean estimate | Mean absolute error |
|---|---:|---:|---:|
| 1–2 | 0.377 m | 0.37694 m | 1.06 mm |
| 1–3 | 0.273 m | 0.27273 m | 1.55 mm |
| 2–3 | 0.650 m | 0.64966 m | 2.22 mm |

Tape references come from the accompanying source report. These numerical errors do not establish submillimetre physical accuracy; camera calibration, approximate offsets, wall/board differences, drift and low innovation statistics are discussed in the report.

## Data and footage provenance

The recorded dataset was supplied as `RoboMaster-Phase-5-master.zip`. Its accompanying report is attributed to **Waleed Afzaal, g202525930**. This repository preserves that attribution and the original files under `source/`. Faisal Zahid is the author of the current analysis report; the source experiment is not reassigned to him. Tape and physical setup details are attributed to the archive report rather than claimed as new measurements. Original-file hashes are listed in [source_manifest.json](source_manifest.json).

The selected eight-second video was supplied separately as `WhatsApp Video 2026-12-07 at 19.31.27.mp4`. It shows a different setup from the recorded archive and is not synchronized to its trial logs. It is included as a demonstration, not as evidence that its footage generated the five numerical results. Its hash and technical metadata are recorded in [media/video_metadata.json](media/video_metadata.json). The earlier archive video is retained under `source/videos/` as historical source material.

The report retains the supplied material's attribution. No license for third-party source material is inferred or granted by this repository.

## Uploaded experiment graphs

Report Section 12 includes the three supplied graphs from `Phase5/figures`: geometry, signed pair-distance errors, and measurement acceptance. They describe a fixed-geometry scalar analysis of the same 47 input files, with different assumptions and results from the four-state analysis. Their original analysis scripts, results, and measurements are preserved in `uploaded_analysis/`.

## Five-minute presentation and Kalman diagnostics

- [Presentation PDF](presentation/Phase5_5minute_presentation.pdf): six slides timed to five minutes.
- [Speaking notes](presentation/speaker_notes.txt): definitions, equations, plot explanations and limitations.
- Report Section 11 covers four-state estimates, covariance, standard deviations, innovations, gains and Jacobians from Trial 05.
- Equivalent plots for all five trials: `figures/trialXX_*_evolution.png`. Full diagnostics: `results/trialXX_diagnostics.csv`.

Run `python3 code/build_report.py` to rebuild everything, or `python3 code/presentation.py` for diagnostics and slides only. Exported recordings contain 50 complete frames per stop and independent bearing calibration contains 200. Counts are preserved as recorded. Course completion and video acceptance are confirmed by the experimenter.

## Recording verification

Run `python3 code/verify_recordings.py` after building the report. The audit in `results/recording_verification.json` checks measurement-to-correction consistency, timestamp ordering, pixel-to-bearing conversion, final-state/covariance reproduction and the selected video hash. It separates file checks from the experimenter’s confirmation of physical acquisition and course completion. Mathematical worked examples are unit tests and do not supply experimental observations.

## Six-slide presentation

[Four-state EKF slides](presentation_today/Phase5_four_state_6slides.pdf) · [Speaking notes](presentation_today/Phase5_four_state_notes.txt)

Six main slides plus a five-trial measurement table, full R-calibration explanation and final symbol/formula reference, using recorded Trial 05: covariance, state evolution, innovations and gating, gain, prediction/correction, and arena. This is the written-assignment / Lecture 14A four-state method. The exported recordings contain 50 frames per stop. Numerical checks are in `presentation_today/Phase5_four_state_checked_values.json`.
