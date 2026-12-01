"""Run MovePose followed by MoveL on the right arm for 100 cycles."""

import sys

import dual_arm_v2_2_sdk as sdk

from example_common import check, config_path, wait_for_joints


REPEAT_COUNT = 100
SPEED_RATIO = 20

# Absolute TCP poses in arm_base_link_r, ordered as x, y, z, qw, qx, qy, qz.
MOVE_POSE_TARGET = [
    0.135670, -0.441526, 0.565322, 0.406198, 0.712539, 0.498226, -0.281180,
]
MOVE_LINE_TARGET = [
    0.136075, -0.527431, 0.514134, 0.406198, 0.712539, 0.498226, -0.281180,
]


def main():
    group = sdk.Group.RIGHT_ARM
    api = sdk.ControlApi(config_path())
    if wait_for_joints(api, group) is None:
        print("3 秒内没有收到右臂关节反馈，请检查 rt_control。", file=sys.stderr)
        return 1
    if not check(api.set_group(group, True), "使能右臂"):
        return 1

    for cycle in range(1, REPEAT_COUNT + 1):
        label = f"[{cycle}/{REPEAT_COUNT}]"
        print(f"{label} 右臂 MovePose", flush=True)
        if not check(
            api.move_pose(group, MOVE_POSE_TARGET, speed_ratio=20),
            f"{label} MovePose",
        ):
            return 1
        print(f"{label} 右臂 MoveL", flush=True)
        if not check(
            api.move_line(group, MOVE_LINE_TARGET, speed_ratio=100),
            f"{label} MoveL",
        ):
            return 1

    print(f"右臂完成 {REPEAT_COUNT} 轮。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
