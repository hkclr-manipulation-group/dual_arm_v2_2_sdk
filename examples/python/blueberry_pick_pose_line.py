"""左臂蓝莓采摘走位。MoveJ 回 home 后开始计时，依次预抓取、抓取、撤回、放置。

用法：python3 examples/python/blueberry_pick_pose_line.py [配置目录]
"""

import argparse
import math
import sys
import time
from pathlib import Path

import dual_arm_v2_2_sdk as sdk

from example_common import check, wait_for_joints

DEFAULT_CONFIG = Path(__file__).resolve().parents[3] / "cuarm_configuration" / "dual_v2_2"

# 左臂 home 关节角，单位为 rad。
LEFT_HOME = [
    1.48487432, -0.81414289, -0.12278186, 1.89554115,
    0.09029360, 1.04812550, 0.0,
]

# TCP 位姿格式为 [x, y, z, qw, qx, qy, qz]，位置单位为 m。
PREGRASP_POSE = [
    0.157004818, 0.396936744, 0.492697567,
    0.229815796, -0.159405366, 0.750755012, 0.598449290,
]
GRASP_POSE = [
    0.171934903, 0.494352847, 0.475750655,
    0.229815796, -0.159405366, 0.750755012, 0.598449290,
]
RELEASE_JOINTS = [
    0.8407251007, -0.3537782394, -0.0938987138, 2.1226694363,
    -0.0490437520, 1.2184143508, 0.2481858196,
]

HOME_SPEED = 50
PREGRASP_SPEED = 50
GRASP_SPEED = 50
RETRACT_SPEED = 50
RELEASE_SPEED = 100
PREGRASP_POSITION_TOLERANCE_M = 0.010  # 10 mm
PREGRASP_ORIENTATION_TOLERANCE_RAD = math.radians(1.0)
GRASP_NEAR_DISTANCE_M = 0.005
GRASP_NEAR_ANGLE_RAD = math.radians(1.0)
RELEASE_TOLERANCE_RAD = math.radians(0.5)


def run_move(label, move, *args, **kwargs):
    started = time.monotonic()
    result = move(*args, **kwargs)
    print(f"{label} 耗时 {time.monotonic() - started:.3f} s")
    return check(result, label)


def on_grasp_near(_joints):
    print("TCP 已进入抓取位接近范围")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", nargs="?", type=Path, default=DEFAULT_CONFIG,
                        help="包含 config.yaml 的目录")
    args = parser.parse_args()
    config = args.config.expanduser().resolve()
    if not (config / "config.yaml").is_file():
        parser.error(f"找不到 {config / 'config.yaml'}")
    if not hasattr(sdk.ControlApi, "move_pose_until_near"):
        parser.error(f"当前 SDK {sdk.__file__} 缺少 move_pose_until_near，请使用新编译的 Python 扩展。")

    group = sdk.Group.LEFT_ARM
    api = sdk.ControlApi(str(config))
    if wait_for_joints(api, group, 5.0) is None:
        print("等待左臂关节反馈超时，请检查 rt_control。", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "使能左臂"):
        return 1

    print("左臂回 home")
    if not check(api.move_joint(group, LEFT_HOME, speed_ratio=HOME_SPEED), "回 home"):
        return 1

    started = time.monotonic()
    if not run_move(
            "到预抓取位", api.move_pose_until_near, group, PREGRASP_POSE,
            speed_ratio=PREGRASP_SPEED,
            position_tolerance_m=PREGRASP_POSITION_TOLERANCE_M,
            orientation_tolerance_rad=PREGRASP_ORIENTATION_TOLERANCE_RAD):
        return 1
    code, pregrasp_joints = api.get_fresh_joint(group)
    if not check(code, "读取预抓取关节角"):
        return 1
    if len(pregrasp_joints) != 7 or not all(map(math.isfinite, pregrasp_joints)):
        print("预抓取位的左臂关节反馈无效。", file=sys.stderr)
        return 1

    proximity = sdk.TcpProximity()
    proximity.pose = GRASP_POSE
    proximity.distance_m = GRASP_NEAR_DISTANCE_M
    proximity.angle_rad = GRASP_NEAR_ANGLE_RAD
    proximity.on_near = on_grasp_near
    if not run_move("直线到抓取位", api.move_line_with_proximity,
                    group, proximity, GRASP_SPEED):
        return 1

    if not run_move("撤回预抓取位", api.move_joint, group, pregrasp_joints,
                    speed_ratio=RETRACT_SPEED):
        return 1
    if not run_move("到放置位", api.move_joint_with_tolerance, group, RELEASE_JOINTS,
                    trajectory_mode=1, radio=100, speed_ratio=RELEASE_SPEED,
                    tolerance_rad=RELEASE_TOLERANCE_RAD, proximity=None):
        return 1

    print(f"从 home 到放置位总耗时 {time.monotonic() - started:.3f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
