"""左臂从拍照点出发，完成抓取走位并返回拍照点。"""

import argparse
import math
import sys
import time
from pathlib import Path

# 直接运行示例时优先使用本仓库编译的扩展，避免加载旧版 wheel。
if __name__ == "__main__":
    local_extension = Path(__file__).resolve().parents[2] / "build" / "python"
    if local_extension.is_dir():
        sys.path.insert(0, str(local_extension))

import dual_arm_v2_2_sdk as sdk

from blueberry_pick import Timings
from blueberry_pick_pose_line import DEFAULT_CONFIG, on_grasp_near, run_move
from example_common import check, wait_for_joints

# 关节角单位为 rad。TCP 位姿格式为 [x, y, z, qw, qx, qy, qz]，位置单位为 m。
CAPTURE = [1.24197, -0.793572, -0.068047, 1.89555, 0.316048, 1.08079, -0.185253]
PREGRASP_POSE = [
    0.0609762147, 0.434650689, 0.448918611,
    0.147073358, 0.122286558, 0.854692638, 0.482613683,
]
PREGRASP_JOINT = [-0.0731858, -0.497902, 1.08508, 1.58568, 0.531710, 0.744029, 1.30092]
GRASP_POSE = [
    0.098017849, 0.514050007, 0.400714159,
    0.147073358, 0.122286558, 0.854692638, 0.482613683,
]
# 抓取位参考实测关节角
# [-0.558226, -0.457606, 1.58081, 1.46809, 0.548278, 0.614047, 1.30024]
RETREAT_JOINT = [-0.073128, -0.497921, 1.08409, 1.58573, 0.531763, 0.743933, 2.87104]
RELEASE_JOINT = [0.840725, -0.353778, -0.0938987, 2.12267, -0.0490438, 1.21841, 0.248186]
RETURN_CAPTURE = [1.24200, -0.793573, -0.0680583, 1.89552, 0.316035, 1.08077, -0.185253]

CAPTURE_SPEED = 100
PREGRASP_SPEED = 100
GRASP_SPEED = 60
GRASP_ACC_TIME = 0
ROTATE_SPEED = 100
RETREAT_SPEED = 100
RELEASE_SPEED = 100
RETURN_SPEED = 100
JOINT_TOLERANCE_RAD = math.radians(0.6)
PREGRASP_POSITION_TOLERANCE_M = 0.0010 
PREGRASP_ORIENTATION_TOLERANCE_RAD = math.radians(0.1)
GRASP_POSITION_TOLERANCE_M = 0.001  # 1 mm
GRASP_ORIENTATION_TOLERANCE_RAD = math.radians(0.1)
GRASP_NEAR_DISTANCE_M = 0.005
GRASP_NEAR_ANGLE_RAD = math.radians(1.0)


def timed_move(timings, name, move, *args, **kwargs):
    started = time.monotonic()
    result = move(*args, **kwargs)
    timings.add(name, time.monotonic() - started)
    return check(result, name)


def joint_move_with_tolerance(api, group, timings, name, joints, speed):
    return timed_move(timings, name, api.move_joint_with_tolerance, group, joints,
                      trajectory_mode=1, radio=100, speed_ratio=speed,
                      tolerance_rad=JOINT_TOLERANCE_RAD)


def move_to_grasp(api, group, timings, proximity=None):
    return timed_move(timings, "movel_to_grasp", api.move_line_with_tolerance, group, GRASP_POSE,
                      position_tolerance_m=GRASP_POSITION_TOLERANCE_M,
                      orientation_tolerance_rad=GRASP_ORIENTATION_TOLERANCE_RAD,
                      speed_ratio=GRASP_SPEED, acc_time=GRASP_ACC_TIME, proximity=proximity)


def run_combined(api, group, timings):
    if not joint_move_with_tolerance(api, group, timings, "to_pregrasp", PREGRASP_JOINT, PREGRASP_SPEED):
        return False

    proximity = sdk.TcpProximity()
    proximity.pose = GRASP_POSE
    proximity.distance_m = GRASP_NEAR_DISTANCE_M
    proximity.angle_rad = GRASP_NEAR_ANGLE_RAD
    proximity.on_near = on_grasp_near
    if not move_to_grasp(api, group, timings, proximity):
        return False

    if not timed_move(timings, "retreat_and_rotate_j7", api.move_joint, group, RETREAT_JOINT,
                      speed_ratio=RETREAT_SPEED):
        return False
    return joint_move_with_tolerance(api, group, timings, "to_release", RELEASE_JOINT, RELEASE_SPEED)


def rotate_j7(api, group, timings):
    code, joints = api.get_fresh_joint(group)
    if not check(code, "读取抓取点关节角"):
        return False
    if len(joints) != 7 or not all(map(math.isfinite, joints)):
        print("抓取点的左臂关节反馈无效。", file=sys.stderr)
        return False
    target = list(joints)
    target[6] += math.pi / 2
    return timed_move(timings, "rotate_j7", api.move_joint, group, target, speed_ratio=ROTATE_SPEED)


def run_separate(api, group, timings):
    if not timed_move(
            timings, "to_pregrasp", api.move_pose_until_near, group, PREGRASP_POSE,
            speed_ratio=PREGRASP_SPEED, position_tolerance_m=PREGRASP_POSITION_TOLERANCE_M,
            orientation_tolerance_rad=PREGRASP_ORIENTATION_TOLERANCE_RAD):
        return False
    if not move_to_grasp(api, group, timings):
        return False
    if not rotate_j7(api, group, timings):
        return False
    if not timed_move(timings, "back_to_pregrasp", api.move_joint, group, PREGRASP_JOINT,
                      speed_ratio=RETREAT_SPEED):
        return False
    return timed_move(timings, "to_release", api.move_joint, group, RELEASE_JOINT,
                      speed_ratio=RELEASE_SPEED)


def report_capture_state(api, group, label):
    code, states = api.get_group_state(group)
    if check(code, "读取左臂状态"):
        print(f"[{label}] 左臂状态 {[state.name for state in states]}", flush=True)
    code, joints = api.get_joint(group)
    if check(code, "读取左臂关节角") and len(joints) == len(CAPTURE):
        errors = [math.degrees(target - actual) for target, actual in zip(CAPTURE, joints)]
        print(f"[{label}] 最近反馈 rad {[round(q, 5) for q in joints]}，"
              f"拍照点目标减反馈 ° {[round(e, 3) for e in errors]}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", type=Path, default=DEFAULT_CONFIG,
                        help="包含 config.yaml 的目录")
    parser.add_argument("--mode", choices=("combined", "separate"), default="combined",
                        help="combined 合并旋转和回退（默认），separate 单独旋转 J7")
    args = parser.parse_args()
    config = args.config.expanduser().resolve()
    if not (config / "config.yaml").is_file():
        parser.error(f"找不到 {config / 'config.yaml'}")

    if not hasattr(sdk.ControlApi, "move_line_with_tolerance"):
        parser.error(f"当前 SDK {sdk.__file__} 缺少 move_line_with_tolerance，请重新编译 Python 扩展。")
    if args.mode == "separate" and not hasattr(sdk.ControlApi, "move_pose_until_near"):
        parser.error(f"当前 SDK {sdk.__file__} 缺少 move_pose_until_near，请重新编译 Python 扩展。")
    try:
        api = sdk.ControlApi(str(config), actuator_mode="Velocity",
                             movej_actuator_mode="Velocity", movel_actuator_mode="Position")
    except TypeError:
        parser.error(f"当前 SDK {sdk.__file__} 不支持独立指定电机模式，请使用本仓库新编译的 "
                     "Python 扩展（cmake --build build --target dual_arm_v2_2_sdk）。")
    print(f"SDK={sdk.__file__} 配置目录={config}")
    print("指令模式：使能握手位置环，MoveJ、MovePose速度环、MoveL位置环")
    group = sdk.Group.LEFT_ARM
    if wait_for_joints(api, group, 5.0) is None:
        print("等待左臂关节反馈超时，请检查 rt_control。", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "使能左臂"):
        return 1
    report_capture_state(api, group, "拍照点 MoveJ 前")
    if not run_move("到起始拍照点", api.move_joint, group, CAPTURE, speed_ratio=CAPTURE_SPEED):
        report_capture_state(api, group, "拍照点 MoveJ 失败")
        return 1

    timings = Timings()
    started = time.monotonic()
    run_pick = run_combined if args.mode == "combined" else run_separate
    if not run_pick(api, group, timings):
        return 1
    if not timed_move(timings, "return_to_capture", api.move_joint, group, RETURN_CAPTURE,
                      speed_ratio=RETURN_SPEED):
        return 1
    wall = time.monotonic() - started
    timings.print_summary()
    print(f"  {'wall_clock':<22} {wall:8.3f} s")
    print("蓝莓采摘流程完成")
    return 0


if __name__ == "__main__":
    sys.exit(main())
