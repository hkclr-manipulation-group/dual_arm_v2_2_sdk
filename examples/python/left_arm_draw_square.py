"""左臂先用 MoveJ 到起点，再在基坐标系 XY 平面重复画 40 cm 方形。"""

import argparse
import math
from pathlib import Path
import sys
from time import monotonic

from replay_left_movl_incident import load_sdk, read_fresh_joints, run_motion, speed_percent


# Left-arm URDF fixture. The tool's +Z axis points toward base -X.
START_DEG = (-72.095498, 49.339047, -86.491016, 65.257900, -20.627645, 42.307053, -45.394460)
START_TCP = (-0.338314451, -0.476591721, 0.430407511)
TOOL_QUATERNION = (0.5874156716, -0.3936277794, -0.5874156716, 0.3936277794)
SIDE_M = 0.30


def wait_for_square_start(api, group, success):
    deadline = monotonic() + 5.0
    consecutive = 0
    while monotonic() < deadline:
        code, joints = api.get_fresh_joint(group)
        if code == success and len(joints) == len(START_DEG):
            error = max(abs(math.degrees(q) - goal) for q, goal in zip(joints, START_DEG))
            if error <= 0.1:
                consecutive += 1
                if consecutive == 3:
                    return
                continue
        consecutive = 0
    raise RuntimeError("左臂未稳定到达画方起点，已取消 MoveL")


def check_start_pose(api, group, success):
    code, pose = api.get_tool_pose(group)
    if code != success or len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError("左臂 TCP 反馈无效，已取消 MoveL")
    norm = math.hypot(*pose[3:])
    if norm <= 1e-8:
        raise RuntimeError("左臂 TCP 姿态反馈无效，已取消 MoveL")
    dot = abs(sum(a * b for a, b in zip(pose[3:], TOOL_QUATERNION)))
    angle_error = math.degrees(2 * math.acos(min(1.0, dot / (norm * math.hypot(*TOOL_QUATERNION)))))
    position_error = math.dist(pose[:3], START_TCP)
    if position_error > 0.002 or angle_error > 0.5:
        raise RuntimeError(
            f"TCP 起点与验证点位相差 {position_error * 1000:.2f} mm、{angle_error:.3f}°，已取消 MoveL"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", help="包含 config.yaml 的 dual_v2_2 目录")
    parser.add_argument("--repeat", type=int, default=2, help="画方圈数，默认 2")
    parser.add_argument("--start-speed", type=speed_percent, default=10, help="MoveJ 到起点速度比例，默认 10%%")
    parser.add_argument("--speed", type=speed_percent, default=10, help="MoveL 画方速度比例，默认 10%%")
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
    for arm, label in ((sdk.Group.RIGHT_ARM, "右臂"), (sdk.Group.HEAD, "头部")):
        code = api.set_group(arm, False)
        if code != success:
            raise RuntimeError(f"禁用{label}失败（SDK {int(code)}，{code}）")
    code = api.set_group(group, True)
    if code != success:
        raise RuntimeError(f"使能左臂失败（SDK {int(code)}，{code}）")

    run_motion("MoveJ 到画方起点", success, api.move_joint, group,
               [math.radians(joint) for joint in START_DEG], False, 0, 0, args.start_speed)
    wait_for_square_start(api, group, success)
    check_start_pose(api, group, success)

    x, y, z = START_TCP
    corners = ((x, y, z), (x, y + SIDE_M, z), (x + SIDE_M, y + SIDE_M, z), (x + SIDE_M, y, z))
    # corners = ((x, y, z), (x, y , z-SIDE_M), (x , y + SIDE_M, z-SIDE_M), (x, y+SIDE_M, z))
    print(f"左臂 XY 平面画方，边长 {SIDE_M * 100:.0f} cm，工具 +Z 朝基座 -X，MoveL 速度 {args.speed}%",
          flush=True)
    for lap in range(1, args.repeat + 1):
        # Reverse alternate laps to unwind changes in the redundant joint configuration.
        order = (1, 2, 3, 0) if lap % 2 else (3, 2, 1, 0)
        for side, corner in enumerate(order, 1):
            target = [*corners[corner], *TOOL_QUATERNION]
            run_motion(f"[第 {lap}/{args.repeat} 圈，第 {side}/4 边] MoveL",
                       success, api.move_line, group, target, args.speed, 0.0)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
