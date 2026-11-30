"""Move the right arm to a start pose, then target a TCP pose 0.10 m along -Y."""

import sys

import dual_arm_v2_2_sdk as sdk

from example_common import check, config_path, wait_for_joints


START_JOINTS = [-2.65299, -0.336049, 1.00880, 1.00022, 0.240696, 1.21132, 0.496545]
Y_OFFSET_M = -0.10
MOVEJ_SPEED_RATIO = 50
MOVE_POSE_SPEED_RATIO = 30
MOVE_POSE_ACC_TIME_S = 0.0


def main():
    group = sdk.Group.RIGHT_ARM
    api = sdk.ControlApi(config_path())
    if wait_for_joints(api, group) is None:
        print("No right-arm joint feedback within 3 s. Check rt_control.", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "enable right arm"):
        return 1
    if not check(
        api.move_joint(group, START_JOINTS, follow=False, trajectory_mode=1,
                       radio=100, speed_ratio=MOVEJ_SPEED_RATIO),
        "MoveJ to start",
    ):
        return 1

    code, start_pose = api.get_tool_pose(group)
    if not check(code, "get_tool_pose"):
        return 1
    if len(start_pose) != 7:
        print(f"Expected 7 TCP pose values, got {len(start_pose)}.", file=sys.stderr)
        return 1

    # Use an absolute TCP target. The controller interpolates in joint space.
    target_pose = list(start_pose)
    target_pose[1] += Y_OFFSET_M
    if not check(
        api.move_pose(group, target_pose, speed_ratio=MOVE_POSE_SPEED_RATIO,
                      acc_time=MOVE_POSE_ACC_TIME_S),
        "move_pose -Y",
    ):
        return 1

    print(f"MovePose complete. TCP Y: {start_pose[1]:.4f} m → {target_pose[1]:.4f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
