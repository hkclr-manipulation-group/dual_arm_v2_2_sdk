"""Move the right arm to a TCP pose, then run MoveL 0.10 m along -Y."""

import sys

import dual_arm_v2_2_sdk as sdk

from example_common import check, config_path, wait_for_joints


# START_POSE = [0, 0, 0, 0, 0, 0, 0]
START_POSE = [0.139414, -0.362901, 0.604085, 0.410127, 0.710981, 0.494689, -0.285630]
Y_OFFSET_M = -0.10
MOVE_POSE_SPEED_RATIO = 50
MOVEL_SPEED_RATIO = 30
MOVEL_ACC_TIME_S = 3.0


def main():
    group = sdk.Group.RIGHT_ARM
    api = sdk.ControlApi(config_path())
    if wait_for_joints(api, group) is None:
        print("No right-arm joint feedback within 3 s. Check rt_control.", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "enable right arm"):
        return 1
    if not check(
        api.move_pose(group, START_POSE, speed_ratio=MOVE_POSE_SPEED_RATIO),
        "MovePose to start",
    ):
        return 1

    code, start_pose = api.get_tool_pose(group)
    if not check(code, "get_tool_pose"):
        return 1
    if len(start_pose) != 7:
        print(f"Expected a 7-element TCP pose, got {len(start_pose)}.", file=sys.stderr)
        return 1

    # MoveL accepts an absolute pose in the same frame as get_tool_pose().
    target_pose = list(start_pose)
    target_pose[1] += Y_OFFSET_M
    if not check(api.move_line(group, target_pose, MOVEL_SPEED_RATIO, MOVEL_ACC_TIME_S),
                 "MoveL -Y"):
        return 1

    print(f"MoveL complete. TCP Y: {start_pose[1]:.4f} m → {target_pose[1]:.4f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
