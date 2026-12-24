#!/usr/bin/env python3
"""把空间系 POE 旋量写成 URDF 关节原点，并保持网格、碰撞和质心在空间中的位置。

零位运动学：

    T(q) = exp([ξ1] q1) ... exp([ξn] qn) M

每个 ξ = (wx, wy, wz, vx, vy, vz)，ω 为单位向量且 ω·v = 0。
连杆坐标系的 z 轴取标定轴 ω，原点取原 URDF 零位原点在该轴上的投影，
x 轴取原连杆 x 在垂直于 ω 的平面上的投影。关节 i 的 origin 为 G[i-1]^{-1} G[i]。

只处理这份标定里的 twists 和 M。T_base_tracker_mm、T_end_marker_m 不写入机械臂。
请对名义 URDF 运行一次；不要拿本脚本的输出再跑一遍。
"""

import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def parse_np_array(text, name):
    match = re.search(rf"{name}\s*=\s*np\.array\(\[(.*?)\]\s*\)", text, re.S)
    if match is None:
        raise ValueError(f"POE 文件里没有 {name}")
    rows = []
    for row in re.findall(r"\[([^\]]+)\]", match.group(1)):
        rows.append([float(value) for value in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", row)])
    return np.array(rows, dtype=float)


def load_poe(path):
    text = Path(path).read_text()
    twists = parse_np_array(text, "twists")
    home = parse_np_array(text, "M")
    if twists.ndim != 2 or twists.shape[1] != 6:
        raise ValueError("twists 必须是 N×6")
    if home.shape != (4, 4):
        raise ValueError("M 必须是 4×4")
    return twists, home


def rx(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def ry(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rz(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotation_from_rpy(roll, pitch, yaw):
    return rz(yaw) @ ry(pitch) @ rx(roll)


def rpy_from_rotation(rotation):
    pitch = np.arctan2(-rotation[2, 0], np.hypot(rotation[2, 1], rotation[2, 2]))
    roll = np.arctan2(rotation[2, 1], rotation[2, 2])
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    return np.array([roll, pitch, yaw])


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def invert(matrix):
    rotation = matrix[:3, :3].T
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = -rotation @ matrix[:3, 3]
    return out


def origin_matrix(element):
    origin = element.find("origin")
    if origin is None:
        return np.eye(4)
    xyz = np.array([float(value) for value in origin.get("xyz", "0 0 0").split()])
    rpy = np.array([float(value) for value in origin.get("rpy", "0 0 0").split()])
    return transform(rotation_from_rpy(*rpy), xyz)


def load_revolute_chain(path):
    root = ET.parse(path).getroot()
    joints = []
    for joint in root.findall("joint"):
        if joint.get("type") != "revolute":
            continue
        joints.append(
            {
                "name": joint.get("name"),
                "parent": joint.find("parent").get("link"),
                "child": joint.find("child").get("link"),
                "origin": origin_matrix(joint),
            }
        )
    ordered = []
    parent = joints[0]["parent"]
    remaining = joints[:]
    while remaining:
        matches = [joint for joint in remaining if joint["parent"] == parent]
        if len(matches) != 1:
            raise ValueError(f"连杆 {parent} 上不是单一转动关节")
        joint = matches[0]
        ordered.append(joint)
        remaining.remove(joint)
        parent = joint["child"]
    poses = []
    current = np.eye(4)
    for joint in ordered:
        current = current @ joint["origin"]
        poses.append(current.copy())
    return ordered, poses


def calibrated_frames(twists, nominal_poses):
    if len(twists) != len(nominal_poses):
        raise ValueError(f"旋量有 {len(twists)} 个，URDF 转动关节有 {len(nominal_poses)} 个")
    frames = []
    for twist, nominal in zip(twists, nominal_poses):
        omega = twist[:3].astype(float)
        linear = twist[3:].astype(float)
        scale = np.linalg.norm(omega)
        if scale < 1e-8:
            raise ValueError("旋量角速度长度接近 0，不是转动关节")
        omega = omega / scale
        linear = linear / scale
        pitch = float(np.dot(omega, linear))
        if abs(pitch) > 1e-6:
            raise ValueError(f"旋量含螺距 {pitch} m/rad，URDF 转动关节表达不了")
        point = np.cross(omega, linear)
        nominal_origin = nominal[:3, 3]
        origin = point + np.dot(nominal_origin - point, omega) * omega
        axis_z = omega
        axis_x = nominal[:3, 0] - np.dot(nominal[:3, 0], axis_z) * axis_z
        if np.linalg.norm(axis_x) < 1e-8:
            raise ValueError("原连杆 x 轴与标定轴平行，无法确定绕 z 的零位")
        axis_x = axis_x / np.linalg.norm(axis_x)
        axis_y = np.cross(axis_z, axis_x)
        frames.append(transform(np.column_stack([axis_x, axis_y, axis_z]), origin))
    return frames


def relative_origins(frames):
    origins = []
    previous = np.eye(4)
    for frame in frames:
        origins.append(invert(previous) @ frame)
        previous = frame
    return origins


def exp_twist(twist, angle):
    omega = twist[:3]
    linear = twist[3:]
    skew = np.array(
        [
            [0.0, -omega[2], omega[1]],
            [omega[2], 0.0, -omega[0]],
            [-omega[1], omega[0], 0.0],
        ]
    )
    skew2 = skew @ skew
    rotation = np.eye(3) + np.sin(angle) * skew + (1.0 - np.cos(angle)) * skew2
    translation = (
        np.eye(3) * angle + (1.0 - np.cos(angle)) * skew + (angle - np.sin(angle)) * skew2
    ) @ linear
    return transform(rotation, translation)


def poe_fk(twists, home, joints):
    pose = np.eye(4)
    for twist, angle in zip(twists, joints):
        pose = pose @ exp_twist(twist, angle)
    return pose @ home


def chain_fk(origins, joints, end_fixed):
    pose = np.eye(4)
    for origin, angle in zip(origins, joints):
        pose = pose @ origin @ transform(rz(angle), np.zeros(3))
    return pose @ end_fixed


def max_pose_error(twists, home, origins, end_fixed):
    rng = np.random.default_rng(0)
    samples = rng.uniform(-np.pi, np.pi, size=(30, len(twists)))
    samples[0] = 0.0
    position = 0.0
    angle = 0.0
    for sample in samples:
        left = chain_fk(origins, sample, end_fixed)
        right = poe_fk(twists, home, sample)
        position = max(position, np.linalg.norm(left[:3, 3] - right[:3, 3]))
        cosine = np.clip((np.trace(left[:3, :3].T @ right[:3, :3]) - 1.0) / 2.0, -1.0, 1.0)
        angle = max(angle, float(np.arccos(cosine)))
    return position, angle


def format_vector(values):
    return " ".join(f"{value:.10f}" for value in values)


def replace_origins(segment, matrices):
    pattern = re.compile(r'(<origin\s+xyz=")[^"]*("\s+rpy=")[^"]*(")')
    found = list(pattern.finditer(segment))
    if len(found) < len(matrices):
        raise ValueError(f"原点数量 {len(found)} 少于要写入的 {len(matrices)}")
    pieces = []
    cursor = 0
    for match, matrix in zip(found, matrices):
        pieces.append(segment[cursor:match.start()])
        xyz = format_vector(matrix[:3, 3])
        rpy = format_vector(rpy_from_rotation(matrix[:3, :3]))
        pieces.append(f"{match.group(1)}{xyz}{match.group(2)}{rpy}{match.group(3)}")
        cursor = match.end()
    pieces.append(segment[cursor:])
    return "".join(pieces)


def replace_named_block(text, tag, name, matrices):
    pattern = re.compile(rf"(<{tag}\b[^>]*name=\"{name}\"[^>]*>)(.*?)(</{tag}>)", re.S)
    match = pattern.search(text)
    if match is None:
        raise ValueError(f"找不到 {tag} {name}")
    updated = replace_origins(match.group(2), matrices)
    return text[: match.start()] + match.group(1) + updated + match.group(3) + text[match.end() :]


def link_origin_matrices(path, link_name):
    root = ET.parse(path).getroot()
    link = root.find(f"link[@name='{link_name}']")
    if link is None:
        raise ValueError(f"找不到连杆 {link_name}")
    matrices = []
    for child_name in ("inertial", "visual", "collision"):
        child = link.find(child_name)
        if child is None:
            continue
        matrices.append(origin_matrix(child))
    return matrices


def insert_end_joint(text, end_fixed):
    if 'name="ee_calibrated"' in text:
        raise ValueError("URDF 里已有 ee_calibrated，请从名义模型重新生成")
    xyz = format_vector(end_fixed[:3, 3])
    rpy = format_vector(rpy_from_rotation(end_fixed[:3, :3]))
    block = f"""  <link name="ee_calibrated"/>
  <joint name="ee_joint" type="fixed">
    <origin xyz="{xyz}" rpy="{rpy}"/>
    <parent link="L7"/>
    <child link="ee_calibrated"/>
  </joint>
"""
    if "</robot>" not in text:
        raise ValueError("URDF 没有 </robot>")
    return text.replace("</robot>", block + "</robot>", 1)


def main():
    parser = argparse.ArgumentParser(description="用 POE 标定结果更新 URDF 关节原点")
    parser.add_argument("poe", nargs="?", default="calibration_7twist_20261008_170445_POE.txt")
    parser.add_argument("urdf", nargs="?", default="urdf/arm-970.urdf")
    parser.add_argument("-o", "--output", help="输出 URDF，默认写到输入文件名加 _poe")
    parser.add_argument("--no-end-frame", action="store_true", help="不把 M 写成 L7 后的固定关节")
    args = parser.parse_args()

    poe_path = Path(args.poe)
    urdf_path = Path(args.urdf)
    output_path = Path(args.output) if args.output else urdf_path.with_name(urdf_path.stem + "_poe.urdf")
    if output_path.resolve() == urdf_path.resolve():
        raise ValueError("输出不能覆盖输入。请换一个 -o，确认后再自行替换。")

    twists, home = load_poe(poe_path)
    joints, nominal_poses = load_revolute_chain(urdf_path)
    frames = calibrated_frames(twists, nominal_poses)
    origins = relative_origins(frames)
    end_fixed = invert(frames[-1]) @ home

    text = urdf_path.read_text()
    for joint, origin, frame, nominal in zip(joints, origins, frames, nominal_poses):
        text = replace_named_block(text, "joint", joint["name"], [origin])
        kept = [invert(frame) @ nominal @ old for old in link_origin_matrices(urdf_path, joint["child"])]
        text = replace_named_block(text, "link", joint["child"], kept)
    if not args.no_end_frame:
        text = insert_end_joint(text, end_fixed)

    position_error, angle_error = max_pose_error(
        twists, home, origins, end_fixed if not args.no_end_frame else np.eye(4)
    )
    if not args.no_end_frame and position_error > 1e-8:
        raise RuntimeError(f"正运动学与 POE 不一致，位置差 {position_error} m，未写文件")

    output_path.write_text(text)
    print(f"POE: {poe_path}")
    print(f"输入: {urdf_path}")
    print(f"输出: {output_path}")
    print()
    print(f"{'关节':<6} {'xyz (m)':<48} {'rpy (rad)'}")
    for joint, origin in zip(joints, origins):
        print(f"{joint['name']:<6} {format_vector(origin[:3, 3]):<48} {format_vector(rpy_from_rotation(origin[:3, :3]))}")
    if args.no_end_frame:
        print()
        print("未写入末端固定关节。L7 到 M 的位姿是")
        print(f"xyz {format_vector(end_fixed[:3, 3])}")
        print(f"rpy {format_vector(rpy_from_rotation(end_fixed[:3, :3]))}")
    else:
        print()
        print("已添加 fixed 关节 ee_joint：L7 → ee_calibrated，零位下与 M 重合。")
    compared = "ee_calibrated" if not args.no_end_frame else "L7（未乘 M）"
    print(f"与 POE 比较 {compared}：30 组关节角最大位置差 {position_error * 1000:.6f} mm，最大姿态差 {np.degrees(angle_error):.6e} deg")


if __name__ == "__main__":
    main()
