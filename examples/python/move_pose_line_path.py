"""MoveJ to a starting posture, then replay left-arm TCP poses with MovePose and MoveL."""

import argparse
import json
from math import hypot, isfinite, pi
from pathlib import Path
import sys

import dual_arm_v2_2_sdk as sdk

from example_common import check, config_path, wait_for_joints


START_JOINTS = [pi/2, 0.0, 0.0, pi / 4, 0.0, 0.0, 0.0]
FIRST_WAYPOINT_JOINTS = [0.55694, -0.65659, -0.11798, 1.79437, -0.20630, 1.44688, 0.12601]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("waypoints", type=Path, help="JSON from record_waypoint_poses.py --output")
    parser.add_argument("config", nargs="?", type=Path, help="SDK configuration directory")
    args = parser.parse_args()
    if args.config is not None and not (args.config / "config.yaml").is_file():
        parser.error(f"config.yaml not found in {args.config}")
    config = str(args.config.resolve()) if args.config is not None else config_path([""])

    try:
        records = json.loads(args.waypoints.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if not isinstance(records, list) or not records:
        parser.error("Expected a nonempty list of TCP waypoints")
    for index, record in enumerate(records, start=1):
        pose = record.get("pose") if isinstance(record, dict) else None
        if (not isinstance(pose, list) or len(pose) != 7
                or not all(isinstance(value, (float, int)) and isfinite(value) for value in pose)
                or hypot(*pose[3:]) <= 1e-6):
            parser.error(f"Waypoint {index} must contain a valid [x, y, z, qw, qx, qy, qz] pose")

    group = sdk.Group.LEFT_ARM
    api = sdk.ControlApi(config)
    if wait_for_joints(api, group) is None:
        print("No left-arm joint feedback within 3 s. Check rt_control.", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "Enable left arm"):
        return 1
    if not check(api.move_joint(group, START_JOINTS, follow=False, trajectory_mode=1,
                                radio=100, speed_ratio=50), "MoveJ to start (J4=45°)"):
        return 1

    for index, record in enumerate(records, start=1):
        name = record.get("name", "")
        if index == 2:
            # result = api.move_joint(group, FIRST_WAYPOINT_JOINTS, follow=False,
            #                         trajectory_mode=1, radio=100, speed_ratio=50)
            # motion = "MoveJ"
            result = api.move_line(group, record["pose"], speed_ratio=30, acc_time=3.0)
            motion = "MoveL"
        else:
            result = api.move_pose(group, record["pose"], speed_ratio=50)
            motion = "MovePose"
        label = f"{motion} {index}/{len(records)} {name}"
        if not check(result, label):
            return 1
        print(f"{label} reached", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
