"""重复执行左臂 MovePose 和 MoveL。"""

import argparse
from pathlib import Path
import sys

from replay_left_movl_incident import load_sdk, speed_percent


# Absolute TCP poses in arm_base_link_l, ordered as x, y, z, qw, qx, qy, qz.
# The first pose is the FK of the verified left-arm replay start.
MOVE_POSE_TARGET = [
    -0.216987258, -0.408846895, 0.367175695, 0.277264695, 0.710320021, 0.524906048, -0.378210784,
]
MOVE_LINE_TARGET = [
    -0.240163258, -0.485326895, 0.307041695, 0.278466735, 0.710685769, 0.524159470, -0.377675609,
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", help="包含 config.yaml 的 dual_v2_2 目录")
    parser.add_argument("--repeat", type=int, default=100, help="循环次数，默认 100")
    parser.add_argument("--pose-speed", type=speed_percent, default=20, help="MovePose 速度比例，默认 20%%")
    parser.add_argument("--speed", type=speed_percent, default=100, help="MoveL 速度比例，默认 100%%")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat 必须大于 0")

    sdk = load_sdk()
    from example_common import check, config_path, wait_for_joints

    directory = Path(args.config).expanduser().resolve() if args.config else Path(config_path([]))
    if not (directory / "config.yaml").is_file():
        parser.error(f"找不到 {directory / 'config.yaml'}")

    group = sdk.Group.LEFT_ARM
    api = sdk.ControlApi(str(directory))
    if wait_for_joints(api, group) is None:
        print("3 秒内没有收到左臂关节反馈，请检查 rt_control。", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "使能左臂"):
        return 1

    for cycle in range(1, args.repeat + 1):
        label = f"[{cycle}/{args.repeat}]"
        print(f"{label} 左臂 MovePose，速度 {args.pose_speed}%", flush=True)
        if not check(api.move_pose(group, MOVE_POSE_TARGET, speed_ratio=args.pose_speed),
                     f"{label} MovePose"):
            return 1
        print(f"{label} 左臂 MoveL，速度 {args.speed}%", flush=True)
        if not check(api.move_line(group, MOVE_LINE_TARGET, speed_ratio=args.speed),
                     f"{label} MoveL"):
            return 1

    print(f"左臂完成 {args.repeat} 轮。")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except RuntimeError as error:
        print(error, file=sys.stderr)
        sys.exit(1)
