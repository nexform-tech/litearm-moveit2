#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""generate_robot_asset.py — 由单臂 LiteArm 描述 + LiteGrip 生成比赛用单臂模型。

输出（默认写到包内 ``robots/litearm_litegrip/``）：

    litearm_litegrip.urdf   单臂 + LiteGrip 的 URDF（网格为相对路径）
    litearm_litegrip.xml    供标准场地 ``asset_type: mjcf`` 使用的 MJCF
    meshes/*.obj            由 STL 顶点聚类抽稀得到的 OBJ（规避 20 万面上限）

为什么需要生成
==============
* 标准场地一次只挂载一条“单臂”模型，并给它加 left_/right_ 前缀；
* LiteArm 的原始 STL 有多个超过 MuJoCo 20 万三角面上限的 link；
* LiteGrip 两指的整指凸包在闭合位互相穿插，需要把碰撞换成指尖 box；
* URDF 无法表达“相邻 link 不互碰”，生成 MJCF 时补 <contact><exclude>。

源码树工具（不随包安装）
========================
重新生成资产需要工作区已安装：

* ``litearm_dual_arm`` —— 提供 ``generate_dual_arm_model`` 与 LiteGrip 挂载配置；
* ``litearm_description`` —— 单臂 URDF；
* ``litegrip_description`` —— LiteGrip 的 xacro/网格；
* ``requirements-mujoco.txt`` 里的 pip 依赖（mujoco 等）。

已提交的 ``robots/litearm_litegrip/`` 资产可直接使用，普通运行不需要这些包。

用法::

    source /opt/ros/humble/setup.bash
    source ~/litearm_ws/install/setup.bash
    /usr/bin/python3 scripts/generate_robot_asset.py
"""

from __future__ import annotations

import argparse
import copy
import importlib
import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = PACKAGE_ROOT / "robots" / "litearm_litegrip"
MESH_GRID_M = 0.003
# MuJoCo 默认 discardvisual=true 会丢掉 contype/conaffinity 都为 0 的 geom。
# 给“只用于显示”的整指网格分配一个没人用的碰撞位，既保留渲染又不参与接触。
VISUAL_ONLY_CONBIT = 1 << 30
# 每指一块指尖夹持垫，替代原来的两个小方块：
#   * 外侧面与手指网格内表面齐平（x = 0.0129），不再悬在指尖外；
#   * 内侧面保持原来的夹持间隙（x = 0.0235）；
#   * z 向只覆盖指尖附近（0.051–0.067 m），不再伸出指尖 3 cm。
# 配合 task.py 的 TIP_PAD_DROP=0.0266，可见手指正好夹在工件上。
PAD_POS = {
    "litegrip_gripper_slider_link1": ((0.0215, -0.0011, 0.0590), (0.0215, -0.0011, 0.0950)),
    "litegrip_gripper_slider_link2": ((-0.0215, 0.0011, 0.0590), (-0.0215, 0.0011, 0.0950)),
}
PAD_HALF = ((0.0020, 0.0140, 0.0120), (0.0020, 0.0140, 0.0080))
# 碰撞 pad 只参与接触，不在查看器/相机里显示（group 4 默认不渲染）。
# 可见部分由沿手指方向拉长到夹持点的手指网格承担，外观就是手指面本身。
PAD_GROUP = 4
# 手指网格可视长度：原网格指尖约在局部 z=0.0663，拉伸后到 0.103，
# 正好覆盖俯视抓取的夹持点（TCP 下方 62.6 mm），避免灰色方块悬在指尖外。
FINGER_VISUAL_TIP_Z = 0.103


def _read_binary_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    count = struct.unpack("<I", data[80:84])[0]
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    arr = np.frombuffer(data, dtype=dt, count=count, offset=84)
    return arr["v"].astype(np.float64)


def _decimate(tris: np.ndarray, grid: float) -> tuple[np.ndarray, np.ndarray]:
    verts = tris.reshape(-1, 3)
    keys = np.floor(verts / grid).astype(np.int64)
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((len(uniq), 3))
    counts = np.zeros(len(uniq))
    np.add.at(sums, inv, verts)
    np.add.at(counts, inv, 1)
    points = sums / counts[:, None]
    faces = inv.reshape(-1, 3)
    good = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    faces = faces[good]
    _, index = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return points, faces[index]


def _write_obj(points: np.ndarray, faces: np.ndarray, path: Path) -> None:
    with path.open("w", encoding="ascii") as stream:
        stream.write("# vertex-clustered from LiteArm STL\n")
        for p in points:
            stream.write("v %.6f %.6f %.6f\n" % tuple(p))
        for f in faces:
            stream.write("f %d %d %d\n" % tuple(f + 1))


def _stretch_finger(points: np.ndarray) -> np.ndarray:
    """把手指网格沿手指方向（局部 +z）拉长到 FINGER_VISUAL_TIP_Z。

    只改可视网格：手指根部的 z 保持不变，指尖伸到俯视抓取的夹持点，
    这样渲染出来就是手指面本身延伸到工件处，不再需要一块可见的方块 pad。
    """
    z_min = float(points[:, 2].min())
    z_max = float(points[:, 2].max())
    if z_max - z_min < 1e-6:
        return points
    scale = (FINGER_VISUAL_TIP_Z - z_min) / (z_max - z_min)
    stretched = points.copy()
    stretched[:, 2] = z_min + (stretched[:, 2] - z_min) * scale
    return stretched


def _resolve_meshes(urdf_root: ET.Element, mesh_dir: Path) -> None:
    from ament_index_python.packages import get_package_share_directory

    cache: dict[str, str] = {}
    for mesh in urdf_root.iter("mesh"):
        uri = mesh.get("filename")
        if not uri or uri.startswith("meshes/"):
            continue
        if uri.startswith("package://litearm_description/"):
            rel = uri.split("meshes/", 1)[1]
            src = Path(get_package_share_directory("litearm_description")) / "meshes" / rel
            name = f"arm_{Path(rel).stem}.obj"
        elif uri.startswith("package://litegrip_description/"):
            rel = uri.split("meshes/", 1)[1]
            src = Path(get_package_share_directory("litegrip_description")) / "meshes" / rel
            name = f"grip_{Path(rel).stem}.obj"
        else:
            raise ValueError(f"unsupported mesh uri: {uri}")
        if name not in cache:
            dst = mesh_dir / name
            # 两根手指的可视网格每次都重新拉伸（改夹持点/长度时无需手动删网格）。
            stretch = name.startswith("grip_gripper_slider_link")
            if not dst.exists() or stretch:
                points, faces = _decimate(_read_binary_stl(src), MESH_GRID_M)
                if stretch:
                    points = _stretch_finger(points)
                _write_obj(points, faces, dst)
                print(f"  {src.name} -> {name} ({len(faces)} faces)"
                      + (" [stretched]" if stretch else ""))
            cache[name] = f"meshes/{name}"
        mesh.set("filename", cache[name])


def _build_single_arm_urdf() -> ET.Element:
    # litearm_dual_arm 的模型生成器安装在 lib/litearm_dual_arm/，不在默认 sys.path。
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    dual_lib = str(Path(get_package_prefix("litearm_dual_arm")) / "lib" / "litearm_dual_arm")
    if dual_lib not in sys.path:
        sys.path.insert(0, dual_lib)
    # The generator is installed under <prefix>/lib/litearm_dual_arm, which is
    # added to sys.path above at runtime; importlib keeps that dynamic lookup
    # explicit and avoids a false "missing import" from static analyzers.
    dual = importlib.import_module("generate_dual_arm_model")

    source = ET.parse(Path(get_package_share_directory("litearm_description")) / "urdf/litearm_description.urdf").getroot()
    mounts_path = Path(get_package_share_directory("litearm_dual_arm")) / "config/dual_arm_mounts_litegrip.yaml"
    mounts = dual.load_mounts(str(mounts_path))
    tool = mounts["tool"]

    robot = ET.Element("robot", {"name": "litearm_litegrip"})
    for material in source.findall("material"):
        robot.append(copy.deepcopy(material))
    for child in source:
        if child.tag in ("link", "joint"):
            robot.append(copy.deepcopy(child))
    fragment = dual._load_litegrip_fragment(tool)
    materials = {m.get("name") for m in robot.findall("material") if m.get("name")}
    dual._add_litegrip(robot, "", tool, fragment, materials)

    for link in robot.findall("link"):
        if link.get("name") == "litegrip_gripper_opening_link" and link.find("inertial") is None:
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            ET.SubElement(inertial, "mass", {"value": "0.0001"})
            ET.SubElement(inertial, "inertia", {"ixx": "1e-7", "ixy": "0", "ixz": "0",
                                                "iyy": "1e-7", "iyz": "0", "izz": "1e-7"})
    # 保留 LiteGrip 原始的整指 visual/collision 网格：MuJoCo 的 URDF 导入器
    # 默认会丢弃只有 visual、没有 collision 的 geom；保留 collision 网格，
    # 再在 MJCF 里把它改成 visual-only，就能既显示整指又不参与接触。
    ET.indent(robot)
    return robot


def _write_mjcf(urdf_path: Path, mjcf_path: Path) -> None:
    import mujoco

    spec = mujoco.MjSpec.from_file(str(urdf_path))
    root = ET.parse(urdf_path).getroot()
    seen: set[tuple[str, str]] = set()
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        a, b = parent.get("link"), child.get("link")
        if not a or not b or a == b:
            continue
        key = tuple(sorted((a, b)))
        if key in seen or spec.body(a) is None or spec.body(b) is None:
            continue
        spec.add_exclude(bodyname1=a, bodyname2=b)
        seen.add(key)
    for name, positions in PAD_POS.items():
        body = spec.body(name)
        for geom in body.geoms:
            geom.contype = VISUAL_ONLY_CONBIT
            geom.conaffinity = VISUAL_ONLY_CONBIT
        for index, (pos, half) in enumerate(zip(positions, PAD_HALF)):
            pad = body.add_geom()
            pad.name = f"{name}_pad{index}"
            pad.type = mujoco.mjtGeom.mjGEOM_BOX
            pad.pos = list(pos)
            pad.size = list(half)
            pad.contype = 1
            pad.conaffinity = 1
            pad.condim = 6
            pad.friction = [1.2, 0.02, 0.001]
            # 只作碰撞面，不在查看器/相机里显示。
            pad.group = PAD_GROUP
    mjcf_path.write_text(spec.to_xml(), encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=str(DEFAULT_OUT))
    parser.add_argument("--force", action="store_true", help="覆盖已存在的模型/网格")
    args = parser.parse_args(argv)
    out = Path(args.out)
    mesh_dir = out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    urdf_path = out / "litearm_litegrip.urdf"
    mjcf_path = out / "litearm_litegrip.xml"
    if urdf_path.exists() and not args.force:
        print(f"{urdf_path} exists; use --force to regenerate")
    else:
        robot = _build_single_arm_urdf()
        _resolve_meshes(robot, mesh_dir)
        ET.indent(robot)
        urdf_path.write_text('<?xml version="1.0"?>\n' + ET.tostring(robot, encoding="unicode") + "\n",
                             encoding="utf-8")
        print(f"wrote {urdf_path}")
    if mjcf_path.exists() and not args.force:
        print(f"{mjcf_path} exists; use --force to regenerate")
    else:
        _write_mjcf(urdf_path, mjcf_path)
        print(f"wrote {mjcf_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
