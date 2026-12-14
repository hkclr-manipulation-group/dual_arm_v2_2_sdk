"""执行左臂验证轨迹，MovePose 返回 TCP 起点后再执行一次 MoveL。"""

import argparse
import math
from pathlib import Path
import sys
import sysconfig
from time import monotonic


# Left-arm joint seed validated with the URDF and the offline planner.
START_DEG = (-49.0, -8.7, -63.7, 98.8, 1.0, 30.3, -10.3)
DELTA_POSITION_M = (-0.023176, -0.076480, -0.060134)
DELTA_TOOL_XYZ_DEG = (-0.086007, -0.036724, 0.151841)
START_TOLERANCE_DEG = 0.1


def load_sdk():
    local_build = Path(__file__).resolve().parents[2] / "build" / "python"
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    if suffix and (local_build / f"dual_arm_v2_2_sdk{suffix}").is_file():
        sys.path.insert(0, str(local_build))
    try:
        import dual_arm_v2_2_sdk as sdk
    except ModuleNotFoundError as error:
        if error.name != "dual_arm_v2_2_sdk":
            raise
        raise RuntimeError(
            "当前 Python 找不到 XH SDK。请安装与当前 Python 版本和 CPU 架构匹配的 wheel，"
            "或从 xh 源码编译 Python 模块到 xh/build/python"
        ) from error
    return sdk


def speed_percent(value):
    speed = int(value)
    if not 1 <= speed <= 100:
        raise argparse.ArgumentTypeError("速度百分比必须为 1 到 100")
    return speed


def joint_error_deg(joints):
    return max(abs(math.degrees(joint) - reference)
               for joint, reference in zip(joints, START_DEG))


def read_fresh_joints(api, group, success):
    deadline = monotonic() + 5.0
    while monotonic() < deadline:
        code, joints = api.get_fresh_joint(group)
        if code == success and len(joints) == len(START_DEG):
            return joints
    raise RuntimeError("5 秒内未收到左臂关节反馈")


def wait_at_start(api, group, success):
    # MoveJ 的 SDK 返回阈值较宽，另用新反馈确认已到达验证起点。
    deadline = monotonic() + 5.0
    consecutive = 0
    maximum_error = math.inf
    while monotonic() < deadline:
        code, joints = api.get_fresh_joint(group)
        if code == success and len(joints) == len(START_DEG):
            maximum_error = joint_error_deg(joints)
            if maximum_error <= START_TOLERANCE_DEG:
                consecutive += 1
                if consecutive == 3:
                    return
                continue
        consecutive = 0
    raise RuntimeError(
        f"左臂未稳定到达起点（最后一帧最大误差 {maximum_error:.3f}°），已取消 MoveL"
    )


def run_motion(label, success, motion, *args):
    started = monotonic()
    code = motion(*args)
    print(f"{label} 返回 SDK {int(code)}（{code}），耗时 {monotonic() - started:.2f} s",
          flush=True)
    if code != success:
        raise RuntimeError(f"{label} 失败，验证流程结束")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", help="包含 config.yaml 的 dual_v2_2 目录")
    parser.add_argument("--speed", type=speed_percent, default=5, metavar="PERCENT",
                        help="两次 MoveL 的 TCP 速度比例，默认 5%%")
    parser.add_argument("--move-to-start", action="store_true",
                        help="先执行低跟随 MoveJ 到验证起点")
    parser.add_argument("--start-speed", type=speed_percent, default=5, metavar="PERCENT",
                        help="MoveJ 到起点的速度比例，默认 5%%")
    parser.add_argument("--pose-speed", type=speed_percent, metavar="PERCENT",
                        help="MovePose 回 TCP 起点的关节速度比例，默认取 --speed 的数值")
    args = parser.parse_args()

    sdk = load_sdk()
    from dual_two_control_api import offset_pose
    from example_common import config_path

    directory = Path(args.config).expanduser().resolve() if args.config else Path(config_path([]))
    if not (directory / "config.yaml").is_file():
        parser.error(f"找不到 {directory / 'config.yaml'}")

    group = sdk.Group.LEFT_ARM
    success = sdk.RetCode.SUCCESS
    api = sdk.ControlApi(str(directory))
    joints = read_fresh_joints(api, group, success)
    print("验证起点（°）", list(START_DEG), flush=True)
    print("当前左臂（°）", [round(math.degrees(joint), 3) for joint in joints], flush=True)
    maximum_error = joint_error_deg(joints)
    needs_move_to_start = maximum_error > START_TOLERANCE_DEG
    if needs_move_to_start and not args.move_to_start:
        raise RuntimeError(
            f"距起点最大关节误差 {maximum_error:.3f}°，允许 {START_TOLERANCE_DEG}°。"
            "请先将左臂移到验证起点，或在确认 MoveJ 路径可通行后加 --move-to-start"
        )

    code = api.set_group(group, True)
    if code != success:
        raise RuntimeError(f"左臂使能失败（SDK {int(code)}，{code}）")
    if args.move_to_start:
        print(f"[1/4] MoveJ 到验证起点，速度 {args.start_speed}%", flush=True)
        run_motion("MoveJ 到起点", success, api.move_joint, group,
                   [math.radians(joint) for joint in START_DEG], False, 0, 0, args.start_speed)
    else:
        print("[1/4] 已在验证起点，直接核对关节反馈", flush=True)
    wait_at_start(api, group, success)

    code, start_pose = api.get_tool_pose(group)
    if (code != success or len(start_pose) != 7 or not all(map(math.isfinite, start_pose))
            or math.hypot(*start_pose[3:]) <= 1e-8):
        raise RuntimeError(f"左臂 TCP 反馈无效（SDK {int(code)}，{code}）")
    # XYZ 用基坐标系位移，姿态增量在工具坐标系右乘。
    target = offset_pose(start_pose, DELTA_POSITION_M, list(map(math.radians, DELTA_TOOL_XYZ_DEG)))
    print("本轮 TCP 起点（m，qw/qx/qy/qz）", start_pose, flush=True)
    print(f"[2/4] 第一次 MoveL，TCP 速度 {args.speed}%，绝对目标", target, flush=True)
    run_motion("第一次 MoveL", success, api.move_line, group, target, args.speed, 0.0)

    pose_speed = args.pose_speed if args.pose_speed is not None else args.speed
    print(f"[3/4] MovePose 回本轮 TCP 起点，关节速度 {pose_speed}%", flush=True)
    run_motion("MovePose 回起点", success, api.move_pose, group, start_pose, pose_speed, 0.0)
    # MovePose returns to the TCP pose and can select another joint configuration.
    returned_joints = read_fresh_joints(api, group, success)
    print("MovePose 回点后的关节角（°）", [round(math.degrees(q), 3) for q in returned_joints],
          f"距验证起点关节角最大差 {joint_error_deg(returned_joints):.3f}°", flush=True)

    print(f"[4/4] 第二次 MoveL，TCP 速度 {args.speed}%，复用第一次的绝对目标", flush=True)
    run_motion("第二次 MoveL", success, api.move_line, group, target, args.speed, 0.0)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
