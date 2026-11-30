#!/usr/bin/env python3
"""Start the installed jeguzzi-style robomaster_ros driver, no motion command.

Use your existing launch command instead if you use a different driver.
"""
import argparse
from pathlib import Path
import re
import shlex
import shutil
import subprocess


def build_command(share, available, conn, calibration=None):
    launch = next((v for v in ("main.launch", "main.launch.py", "ep.launch", "ep.launch.py")
                   if (Path(share)/"launch"/v).exists()), None)
    if launch is None:
        raise ValueError("No supported launch file found. Use your existing working driver command.")
    wanted = dict(model="ep", conn_type=conn, chassis="true", camera="true", tof_0="true",
                  video_resolution="720", chassis_timeout="0.5", arm="false", gripper="false")
    for required in ("conn_type", "chassis", "camera", "tof_0", "video_resolution", "chassis_timeout"):
        if required not in available:
            raise ValueError(f"Installed launch lacks {required}; use your existing working driver command.")
    if calibration:
        if "camera_calibration_file" not in available:
            raise ValueError("Installed launch has no camera_calibration_file argument")
        if not Path(calibration).is_file():
            raise ValueError("Calibration file does not exist")
        wanted["camera_calibration_file"] = str(Path(calibration).resolve())
    return ["ros2", "launch", "robomaster_ros", launch]+[f"{k}:={v}" for k, v in wanted.items() if k in available]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--conn", choices=["ap", "rndis", "sta"], default="ap")
    p.add_argument("--calibration", help="Your matching 720p camera YAML, if not driver default")
    p.add_argument("--print-only", action="store_true")
    args = p.parse_args()
    if not shutil.which("ros2"):
        p.error("Run: source ./ros_env.sh ; ROS 2 is not available in this terminal")
    prefix = subprocess.run(["ros2", "pkg", "prefix", "--share", "robomaster_ros"], capture_output=True, text=True)
    if prefix.returncode:
        p.error("robomaster_ros package not found. Source your working workspace overlay first.")
    share = Path(prefix.stdout.strip())
    launch = next((v for v in ("main.launch", "main.launch.py", "ep.launch", "ep.launch.py") if (share/"launch"/v).exists()), None)
    if not launch:
        p.error("Unsupported installed launch layout; use your existing working driver launch")
    help_result = subprocess.run(["ros2", "launch", "robomaster_ros", launch, "--show-args"], capture_output=True, text=True)
    if help_result.returncode:
        p.error("Could not inspect driver launch arguments; use your existing working command")
    available = set(re.findall(r"^\s*['\"]?([A-Za-z0-9_]+)['\"]?:\s*$", help_result.stdout, re.M))
    try:
        command = build_command(share, available, args.conn, args.calibration)
    except ValueError as exc:
        p.error(str(exc))
    print("Driver command:", shlex.join(command), flush=True)
    print("Driver stays in this terminal. No experiment motion is started.", flush=True)
    if not args.print_only:
        raise SystemExit(subprocess.call(command))


if __name__ == "__main__":
    main()
