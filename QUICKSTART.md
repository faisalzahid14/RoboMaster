# Terminal-by-terminal procedure

Your robot-centre target is **(1.36,-0.66) m**, heading **0 degrees**.
This assumes the tag/box surface is perpendicular to the initial forward axis
and no robot part extends beyond the stated 32 cm length. The required front
gap is 15 cm; the centre is 31 cm behind the tag plane.

## Terminal 1: driver (leave running)

Connect the PC to the robot by your usual method. For robot Wi-Fi/AP:

```bash
cd ~/robomaster_right_ekf
source ./ros_env.sh
python3 start_driver.py --conn ap
```

Use `--conn rndis` for USB, or `--conn sta` for router mode. The helper inspects
the installed jeguzzi-style driver; if yours differs, use your existing working
launch command. No robot velocity is published by this helper. If your workspace
is not ~/ros2_ws, source it yourself or set RM_ROS_WORKSPACE before ros_env.sh.

## Terminal 2: configure the tag and measure at the start

```bash
cd ~/robomaster_right_ekf
source ./ros_env.sh
python3 configure.py
python3 measure_tag.py --show
```

The first script asks for the tag's outer black-square edge in **cm**. Measure
it with a ruler, excluding the white paper/margin. Do not enter the 167 cm tag
position as its physical square size. ID 1/family 25h9 are already configured.

The camera x offset -3.35 cm is provisional from the source. Measure your lens
relative to the robot centre if possible; you can supply it explicitly:

```bash
python3 configure.py --camera-x-cm YOUR_MEASURED_OFFSET
```

Use negative x for a camera behind the centre, positive y for left of centre.
This repeats the tag-size prompt; `--tag-edge-cm` also accepts the known value.

Keep the robot at (0,0), facing +x. The tool resolves unique sensor topics and
shows tag detection, camera-estimated position, bearing and ToF. Expected
bearing is about +21.2 degrees (right-positive) with the provisional camera
offset. The configured tag position remains (1.67,-0.66), independent of the
camera diagnostic. A passing check is saved under setup/. Omit --show on a
headless machine; measurement still works in the terminal.

## Terminal 2: check the intended parking point without powered motion

End the measurement tool if still running. Manually place the robot centre
at x=136 cm, y=-66 cm, facing forward. Its front should be at x=152 cm, leaving
15 cm to the tag/box plane at x=167 cm. Check this with tape. Then:

```bash
python3 measure_tag.py --at-goal --show
```

This checks tag visibility and the actual ToF reading at the goal without
publishing commands. The new provisional ToF abort limit is 10 cm, not the
source's 19 cm. The sensor's range origin can differ from the front boundary;
verify that threshold for your actual mounting/stopping motion. A goal check
requires the measured ToF to exceed it by more than 2 cm.

Return the robot manually to the marked START with the same heading, then:

```bash
python3 measure_tag.py
python3 prepare_run.py
python3 plot_results.py --plan-only --out plan
```

Check plan/planned_cubic.png. prepare_run.py validates the saved start and goal
checks for this exact geometry and enables the measured setup. It does not
move the robot. If a check fails, use its printed reason to correct the setup.

## Terminal 3: EKF-controlled pilot, then counted runs

Leave Terminal 1 running. Stop measurement/teleop tools before moving.

```bash
cd ~/robomaster_right_ekf
source ./ros_env.sh
python3 run_ros2.py --output pilot_runs --run pilot01 --enable-motion
```

After a satisfactory pilot, return to the start and begin counted runs:

```bash
python3 run_ros2.py --run run01 --enable-motion
```

Wait for GOAL_REACHED. Independently measure the final ROBOT-CENTRE x/y and
front gap, then record them:

```bash
python3 record_endpoint.py --latest
```

It prompts for actual x/y in centimetres, with right NEGATIVE. Enter tape
readings, not planned values. Reset to the start and repeat run02 through run08
(or run10), recording each endpoint independently. Keep config unchanged across
counted trials. Ctrl+C stops a run; failed/manual stops are retained and excluded
from successful-trial averages.

## Terminal 4: graphs, tables, and generated results write-up

```bash
cd ~/robomaster_right_ekf
source ./ros_env.sh
python3 plot_results.py runs --out results
```

Open results/EKF_Phase4_Results.md and the PNGs. They include planned/estimated
paths, x/y/heading, sigma curves, innovations/NIS, gains, sensor ages, endpoint
errors, and one-sigma checks. Endpoint accuracy requires your independent tape
readings. The source project's old results are not reused.

examples/ contains clearly labelled synthetic demonstrations. It is not a
physical robot result. For equations, assumptions, noise settings, file formats,
and limitations, see README.md. For the checks performed here, see VALIDATION.md.
