"""左臂依次在 YZ、XZ、XY 平面画 10 cm 方形，换面时在公共角点原地转姿态。"""

import argparse
import math
from pathlib import Path
import sys

from replay_left_movl_incident import START_DEG, load_sdk, read_fresh_joints, run_motion, speed_percent, wait_at_start


# Coordinates in arm_base_link_l. All squares share the same corner.
CORNER_M = (-0.365867351, -0.404473917, 0.526114459)
SIDE_M = 0.10

# Each entry contains a plane, its fixed TCP quaternion (qw, qx, qy, qz),
# and the four corners to visit, expressed as offsets in units of SIDE_M.
SQUARES = (
    ("YZ", (0.5057076917, 0.5437346951, 0.5587280909, -0.3693714016),
     ((0, 0, -1), (0, 1, -1), (0, 1, 0), (0, 0, 0))),
    ("XZ", (0.6203416558, 0.3599577902, 0.6415291953, -0.2721156206),
     ((1, 0, 0), (1, 0, -1), (0, 0, -1), (0, 0, 0))),
    ("XY", (0.5666412813, 0.2839460551, 0.6325412976, -0.4451783946),
     ((1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 0))),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", help="包含 config.yaml 的 dual_v2_2 目录")
    parser.add_argument("--repeat", type=int, default=2, help="三平面画方的循环次数，默认 2")
    parser.add_argument("--speed", type=speed_percent, default=15, help="画方 MoveL 的 TCP 速度比例，默认 15%%")
    parser.add_argument("--rotate-speed", type=speed_percent, default=20, help="定点转姿态速度比例，默认 20%%")
    parser.add_argument("--pose-speed", type=speed_percent, default=20, help="MovePose 回起点速度比例，默认 20%%")
    parser.add_argument("--joint-speed", type=speed_percent, default=15,
                        help="MoveJ 进场和退出的速度比例，默认 15%%")
    parser.add_argument("--move-to-start", action="store_true",
                        help="首轮先 MoveJ 到已验证的关节构型，再 MovePose 到公共起点")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat 必须大于 0")

    sdk = load_sdk()
    from example_common import config_path

    directory = Path(args.config).expanduser().resolve() if args.config else Path(config_path([]))
    if not (directory / "config.yaml").is_file():
        parser.error(f"找不到 {directory / 'config.yaml'}")

    group = sdk.Group.LEFT_ARM
    success = sdk.RetCode.SUCCESS
    api = sdk.ControlApi(str(directory))
    read_fresh_joints(api, group, success)
    for arm, enabled, label in ((sdk.Group.RIGHT_ARM, False, "禁用右臂"),
                               (sdk.Group.HEAD, False, "禁用头部"),
                               (group, True, "使能左臂")):
        code = api.set_group(arm, enabled)
        if code != success:
            raise RuntimeError(f"{label}失败（SDK {int(code)}，{code}）")

    # The checked left-arm replay configuration is used for entry and exit.
    exit_joints = [math.radians(joint) for joint in START_DEG]
    first_pose = [*CORNER_M, *SQUARES[0][1]]
    print(f"左臂 YZ → XZ → XY，边长 {SIDE_M * 100:.0f} cm，画方速度 {args.speed}%", flush=True)
    if args.move_to_start:
        run_motion("MoveJ 到验证构型", success, api.move_joint,
                   group, exit_joints, False, 0, 0, args.joint_speed)
        wait_at_start(api, group, success)

    for lap in range(1, args.repeat + 1):
        tag = f"[第 {lap}/{args.repeat} 轮]"
        run_motion(f"{tag} MovePose 回公共起点", success, api.move_pose,
                   group, first_pose, args.pose_speed, 0.0)
        for index, (plane, quaternion, corners) in enumerate(SQUARES):
            if index:
                run_motion(f"{tag} 定点旋转到 {plane}", success, api.move_line,
                           group, [*CORNER_M, *quaternion], args.rotate_speed, 0.0)
            for side, offset in enumerate(corners, 1):
                point = [origin + SIDE_M * step for origin, step in zip(CORNER_M, offset)]
                run_motion(f"{tag} {plane} 第 {side}/4 边", success, api.move_line,
                           group, [*point, *quaternion], args.speed, 0.0)
        run_motion(f"{tag} MoveJ 退出", success, api.move_joint,
                   group, exit_joints, False, 0, 0, args.joint_speed)
        if lap < args.repeat:
            wait_at_start(api, group, success)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
