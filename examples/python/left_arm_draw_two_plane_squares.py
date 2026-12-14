"""左臂画 XZ、XY 两个 40 cm 方形，画完后回到关节起点。"""

import argparse
import math
from pathlib import Path
import sys

from replay_left_movl_incident import START_DEG, load_sdk, read_fresh_joints, run_motion, speed_percent, wait_at_start


SIDE_M = 0.30
# Poses are in arm_base_link_l, with quaternions in w, x, y, z order.
# Tool +Z points along base -Y for XZ and along base -Z for XY.
XZ_CORNER = (0.15, -0.35, 0.70)
XY_CORNER = (-0.141960003145, -0.213183858458, 0.25)
XZ_QUAT = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)
XY_QUAT = (0.0, 1.0, 0.0, 0.0)
# Rotate the XY square's sides in the plane without tilting its end face.
XY_COS = math.cos(math.radians(5.0))
XY_SIN = math.sin(math.radians(5.0))
SQUARES = (
    ("XZ", XZ_CORNER, XZ_QUAT, ((-1, 0, 0), (-1, 0, -1), (0, 0, -1), (0, 0, 0))),
    ("XY", XY_CORNER, XY_QUAT, (
        (-XY_COS, -XY_SIN, 0),
        (-XY_COS - XY_SIN, XY_COS - XY_SIN, 0),
        (-XY_SIN, XY_COS, 0),
        (0, 0, 0),
    )),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", help="包含 config.yaml 的 dual_v2_2 目录")
    parser.add_argument("--repeat", type=int, default=1, help="画方轮数，默认 1")
    parser.add_argument("--speed", type=speed_percent, default=10, help="画方 MoveL 的 TCP 速度比例，默认 10%%")
    parser.add_argument("--pose-speed", type=speed_percent, default=10, help="MovePose 速度比例，默认 10%%")
    parser.add_argument("--joint-speed", type=speed_percent, default=10, help="MoveJ 往返起点速度比例，默认 10%%")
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

    print(f"左臂 XZ 画方 → 下方 XY 画方（工具 +Z 朝下）→ 回起点，方形边长 {SIDE_M * 100:.0f} cm", flush=True)
    start = [math.radians(joint) for joint in START_DEG]
    run_motion("MoveJ 到关节起点", success, api.move_joint,
               group, start, False, 0, 0, args.joint_speed)
    wait_at_start(api, group, success)

    for lap in range(1, args.repeat + 1):
        tag = f"[第 {lap}/{args.repeat} 轮]"
        for plane, origin, quaternion, corners in SQUARES:
            run_motion(f"{tag} MovePose 到 {plane} 方形起点", success, api.move_pose,
                       group, [*origin, *quaternion], args.pose_speed, 0.0)
            for side, offset in enumerate(corners, 1):
                point = [value + SIDE_M * step for value, step in zip(origin, offset)]
                run_motion(f"{tag} {plane} 第 {side}/4 边", success, api.move_line,
                           group, [*point, *quaternion], args.speed, 0.0)

        run_motion(f"{tag} MoveJ 回关节起点", success, api.move_joint,
                   group, start, False, 0, 0, args.joint_speed)
        wait_at_start(api, group, success)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
