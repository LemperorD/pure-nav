#!/usr/bin/env python3
"""将展开后的 guganav SDF 场景转成 MuJoCo MJCF（运动学导航阶段）。

只保留导航闭环必需的最小几何：
  - 场地静态网格（原模型 link pose 平移进世界系）；
  - 底盘一个自由关节刚体 + 其 box 碰撞盒；
  - front_mid360 的雷达挂载 site。

轮胎/云台/装甲等铰链与外观几何在运动学阶段省略，做动力学仿真时再补。
输入 SDF 由 scripts/simulation/prepareGuganavSimulation.py 展开（assets/simulation/robots/
与 assets/simulation/models/ 下的 .sdf 已是展开结果）。

用法示例：
  python3 scripts/simulation/sdf2mjcf.py \
      --robot assets/simulation/robots/lidar_chassis_robot.sdf \
      --field assets/simulation/models/rmul_2026/model.sdf \
      --spawn "-4.8 3.5 0.55 0 0 0" \
      --output assets/simulation/mujoco/rmul_2026.xml
"""

import argparse
import math
import os
import xml.etree.ElementTree as ET

SDF_NS = {"sdf": "http://sdformat.org/schemas/root/1.0"}


def strip_ns(tag):
    """去掉 sdf 命名空间前缀，兼容带/不带命名空间的输入。"""
    return tag.split("}", 1)[-1]


def children(node, name):
    return [c for c in node if strip_ns(c.tag) == name]


def first(node, name):
    found = children(node, name)
    return found[0] if found else None


def parse_pose(text):
    """解析 SDF pose `x y z roll pitch yaw`，返回 (xyz, rpy)，单位与输入一致。"""
    if not text:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    parts = [float(p) for p in text.split()]
    if len(parts) != 6:
        raise ValueError(f"invalid SDF pose: {text!r}")
    return parts[:3], parts[3:]


def euler_to_quat(rpy):
    """外旋 XYZ (roll, pitch, yaw) → (w, x, y, z)。"""
    r, p, y = [v / 2.0 for v in rpy]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [w, x, y, z]


def geom_attrs(pose_text, size):
    """由 SDF 碰撞 pose 和 box size（全长）生成 MJCF geom 属性。"""
    xyz, rpy = parse_pose(pose_text)
    half = [s / 2.0 for s in size]
    attrs = {
        "type": "box",
        "size": " ".join(f"{v:g}" for v in half),
        "pos": " ".join(f"{v:g}" for v in xyz),
        "contype": "0",
        "conaffinity": "0",
    }
    if any(abs(v) > 1e-12 for v in rpy):
        w, x, y, z = euler_to_quat(rpy)
        attrs["quat"] = f"{w:g} {x:g} {y:g} {z:g}"
    return attrs


def parse_field(model_path):
    """从场地 model.sdf 读取网格文件路径、link pose 和缩放。"""
    root = ET.parse(model_path).getroot()
    link = first(root, "link")
    xyz, _ = parse_pose(first(link, "pose").text
                        if first(link, "pose") is not None else None)
    collision = first(link, "collision")
    mesh = first(first(collision, "geometry"), "mesh")
    uri = first(mesh, "uri").text
    scale = first(mesh, "scale")
    scale = ([float(s) for s in scale.text.split()] if scale is not None
             else [1.0, 1.0, 1.0])
    # model://<name>/<path> → 相对 models 目录的路径。
    mesh_file = uri[len("model://"):] if uri.startswith("model://") else uri
    return mesh_file, xyz, scale


def parse_chassis(robot_path):
    """从展开后的整车 SDF 读取 chassis link 的 box 碰撞盒。"""
    root = ET.parse(robot_path).getroot()
    model = root if strip_ns(root.tag) == "model" else first(root, "model")
    link = None
    for candidate in children(model, "link"):
        if candidate.get("name") == "chassis":
            link = candidate
            break
    if link is None:
        raise SystemExit("chassis link not found in robot SDF")
    geoms = []
    for collision in children(link, "collision"):
        geometry = first(collision, "geometry")
        box = first(geometry, "box")
        if box is None:
            continue  # 运动学阶段跳过 mesh/cylinder 等非 box 碰撞
        size = [float(s) for s in first(box, "size").text.split()]
        pose = first(collision, "pose")
        geoms.append(geom_attrs(pose.text if pose is not None else None, size))
    return geoms


def emit_xml(mesh_file, field_pose, chassis_geoms, spawn, lidar, output):
    lines = ['<mujoco model="rmul_2026_navigation">',
             '  <compiler angle="radian"/>',
             '  <!-- 运动学阶段重力置零；接入动力学时恢复 -9.81 -->',
             '  <option timestep="0.001" gravity="0 0 0"/>',
             '  <asset>',
             f'    <mesh name="field" file="../models/{mesh_file}"/>',
             '  </asset>',
             '  <worldbody>',
             f'    <body name="field" pos="{" ".join(f"{v:g}" for v in field_pose)}">',
             '      <geom name="field" type="mesh" mesh="field"/>',
             '    </body>',
             f'    <body name="chassis" pos="{" ".join(f"{v:g}" for v in spawn[:3])}">',
             '      <inertial pos="0 0 0.055" mass="15"',
             '                diaginertia="0.093125 0.183125 0.234"/>',
             '      <freejoint name="chassis_free"/>']
    for i, attrs in enumerate(chassis_geoms):
        attr_str = " ".join(f'{k}="{v}"' for k, v in attrs.items())
        name = f"chassis_collision_{i}"
        lines.append(f'      <geom name="{name}" {attr_str}/>')
    lines.append(f'      <site name="lidar" pos="{" ".join(f"{v:g}" for v in lidar)}"/>')
    lines.append('    </body>')
    lines.append('  </worldbody>')
    lines.append('</mujoco>')
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--field", required=True)
    parser.add_argument("--spawn", default="-4.8 3.5 0.55 0 0 0",
                        help="底盘出生 pose `x y z roll pitch yaw`")
    parser.add_argument("--lidar", default="0 0 0.35",
                        help="雷达挂载平移（底盘系）")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    mesh_file, field_pose, scale = parse_field(args.field)
    if any(abs(v - 1.0) > 1e-9 for v in scale):
        raise SystemExit(f"unsupported field scale {scale}; bake it into the mesh")
    chassis_geoms = parse_chassis(args.robot)
    spawn = [float(v) for v in args.spawn.split()]
    lidar = [float(v) for v in args.lidar.split()]

    os.makedirs(os.path.dirname(args.output), exist_ok=True)
    with open(args.output, "w") as fh:
        fh.write(emit_xml(mesh_file, field_pose, chassis_geoms, spawn, lidar,
                          args.output))
    print(f"wrote {args.output} ({len(chassis_geoms)} chassis collision geoms)")


if __name__ == "__main__":
    main()
