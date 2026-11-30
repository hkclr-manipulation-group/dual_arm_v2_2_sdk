"""Run the left-arm MoveJ waypoints and print the measured TCP poses."""

import argparse
import json
from math import isfinite, pi
from pathlib import Path
import sys
import time

import dual_arm_v2_2_sdk as sdk

from example_common import check, config_path, wait_for_joints


WAYPOINTS = (
    ["PUT FRUIT", [0.55694, -0.65659, -0.11798, 1.79437, -0.20630, 1.44688, 0.12601]],
    # ("Local 拍摄位", [0.697810, -0.795287, 1.032950, 1.478360, 0.265192, 1.228070, 0.901480]),
    ("预抓取", [-0.662065, -0.806410, 0.904507, 0.810773, 1.370690, pi / 2, 0.279369]),
    ("抓取", [-0.801347, -0.899486, 1.053790, 0.798753, 1.429230, 1.432290, 0.280792]),
    # ("放果位", [1.981130, -0.675968, 0.0698503, 1.522130, 0.291278, 1.295680, 0]),
    ("Local 拍摄位", [1.505040, -0.561505, 0.0110074, 1.750210, -0.0427598, 1.157560, 0.462956]),
    ("Local 拍摄位", [1.437790, -0.182933, 0.636826, 1.057700, -0.308258, 1.457330, 0.937227]),
    ("预抓取", [2.073010, -0.239888, -0.513027, 1.654910, 0.166348, 0.149981, 0.204663]),
    ("抓取", [2.054410, 0.104262, -0.650918, 1.359460, 1.011330, 0.243523, -0.445847]),
    # ("放果位", [1.981130, -0.675968, 0.0698503, 1.522130, 0.291278, 1.295680, 0]),
    ("返回拍摄位", [1.437810, -0.182904, 0.636830, 1.057700, -0.308246, 1.457320, 0.937225]),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", type=Path, help="SDK configuration directory")
    parser.add_argument("-o", "--output", type=Path, help="Save the measured waypoints as JSON")
    args = parser.parse_args()
    if args.config is not None and not (args.config / "config.yaml").is_file():
        parser.error(f"config.yaml not found in {args.config}")
    config = str(args.config.resolve()) if args.config is not None else config_path([""])

    group = sdk.Group.LEFT_ARM
    api = sdk.ControlApi(config)
    if wait_for_joints(api, group) is None:
        print("No left-arm joint feedback within 3 s. Check rt_control.", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "Enable left arm"):
        return 1

    records = []
    print("TCP pose format: [x, y, z, qw, qx, qy, qz] (position in meters)", flush=True)
    for index, (name, joints) in enumerate(WAYPOINTS, start=1):
        label = f"{index}/{len(WAYPOINTS)} {name}"
        if not check(api.move_joint(group, joints, follow=False, trajectory_mode=1,
                                    radio=100, speed_ratio=50), f"MoveJ {label}"):
            return 1
        time.sleep(0.5)
        code, pose = api.get_tool_pose(group)
        if not check(code, f"get_tool_pose {label}"):
            return 1
        if len(pose) != 7 or not all(isfinite(value) for value in pose):
            print(f"{label}: invalid TCP pose {pose}", file=sys.stderr)
            return 1
        records.append({"name": name, "pose": list(pose)})
        print(f"{label} [{', '.join(f'{value:.9f}' for value in pose)}]", flush=True)

    if args.output is not None:
        try:
            args.output.write_text(json.dumps(records, ensure_ascii=False, indent=2) + "\n",
                                   encoding="utf-8")
        except OSError as exc:
            print(f"Could not save TCP poses: {exc}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
