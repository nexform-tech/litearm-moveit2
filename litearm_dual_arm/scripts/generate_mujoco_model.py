#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""generate_mujoco_model.py — 由双臂 URDF 生成 MuJoCo MJCF/编译模型。

流程：

    单臂 URDF + SRDF + mounts(litegrip)
        └─ generate_dual_arm_model.build_dual_urdf()
             └─ 清洗 XML / package:// 网格转 OBJ
                  └─ mujoco.MjSpec.from_string()
                       └─ 补 dummy 惯性、位置执行器、场景物体、TCP/object site
                            └─ compile()

MuJoCo 的 URDF 导入器会把夹爪两指的 <mimic> 自动转成 mjEQ_JOINT；
不要重复添加 equality。零质量的 ``*_gripper_opening_link`` 需要补惯性，
否则编译会报 "mass and inertia of moving bodies must be larger than mjMINVAL"。

LiteGrip 两指的完整 STL 碰撞网格在闭合位会互相穿插（凸包比视觉网格胖），
接触力把 mimic 约束顶死，20 N 夹持力张不开、开合与 RViz 不一致。默认只给
指尖平直夹持面加一个 box 碰撞体，整指网格退化为纯视觉；需要旧行为时把
``MujocoOptions.finger_collision`` 设为 ``"mesh"``。

本模块只负责模型；物理步进和 ROS 接口在 dual_arm_mujoco.py。
"""

from __future__ import annotations

import argparse
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Mapping, Sequence

import yaml

import generate_dual_arm_model as dual_model
import mujoco_mesh_cache

try:
    import mujoco
except ImportError:  # pragma: no cover - exercised by the skip logic in tests
    mujoco = None

ARMS = ("left", "right")
ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 8))

# 指尖碰撞体，坐标系为右指 ``litegrip_gripper_slider_link1``（+X 指向另一指）。
# 由 gripper_slider_link1.STL 实测：真正平直的夹持面在 x=+0.0235，
# z∈[0.040, 0.078] 段 y∈[-0.0148, 0.0126]，所以 pad 面贴在 x=0.0235、向内留
# 2 mm 厚度。左指是同网格绕 Z 转 180°，x/y 分量取反。
LITEGRIP_PAD_POS = (0.0215, -0.0011, 0.0590)
LITEGRIP_PAD_HALF_SIZE = (0.0020, 0.0140, 0.0190)
FINGER_COLLISION_MODES = ("fingertip_pad", "mesh")
# MuJoCo 默认 discardvisual 会丢弃 contype/conaffinity 都为 0 的网格。
# 给整指视觉网格分配一个没人用的碰撞位，既能保留渲染，又不会与任何几何碰撞。
VISUAL_ONLY_CONBIT = 1 << 30


class MujocoModelError(RuntimeError):
    """模型或场景配置不满足 MuJoCo 生成约定。"""


@dataclass
class MujocoOptions:
    timestep: float = 0.002
    arm_kp: float = 1500.0
    arm_kv: float = 80.0
    arm_damping: float = 1.0
    arm_armature: float = 0.01
    gripper_kp: float = 2000.0
    gripper_kv: float = 40.0
    gripper_damping: float = 0.5
    gripper_armature: float = 0.001
    arm_forcerange_scale: float = 1.0
    mesh_cache_dir: pathlib.Path | None = None
    object_name: str = "handover_object"
    add_ground: bool = True
    finger_collision: str = "fingertip_pad"


@dataclass
class MujocoModel:
    spec: object
    model: object
    joint_names: list[str]
    actuator_names: list[str]
    tcp_sites: dict[str, str]
    object_body: str | None
    object_site: str | None
    object_initial_pose: tuple[float, float, float] | None = None
    scene_sites: dict[str, tuple[float, float, float]] = field(default_factory=dict)
    scene_objects: list[str] = field(default_factory=list)


def _finite_vector(value, length: int, field_name: str) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise MujocoModelError(f"{field_name} must be a list of {length} numbers")
    result = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in result):
        raise MujocoModelError(f"{field_name} contains a non-finite number")
    return result


def _default_path(package: str, relative: str) -> str:
    from ament_index_python.packages import get_package_share_directory

    return str(pathlib.Path(get_package_share_directory(package)) / relative)


def default_source_urdf() -> str:
    return _default_path("litearm_description", "urdf/litearm_description.urdf")


def default_source_srdf() -> str:
    return _default_path("litearm_moveit_config", "config/litearm.srdf")


def default_mounts() -> str:
    return _default_path("litearm_dual_arm", "config/dual_arm_mounts_litegrip.yaml")


def default_scene_config() -> str:
    return _default_path("litearm_dual_arm", "config/dual_handover_scenes.yaml")


def load_scene_spec(path: str, scene_name: str) -> tuple[dict, list[dict], str]:
    with open(path, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    if not isinstance(config, dict):
        raise MujocoModelError(f"scene config must be a mapping: {path}")
    objects = config.get("objects") or {}
    scenes = config.get("scenes") or {}
    if scene_name not in scenes:
        raise MujocoModelError(
            f"unknown scene {scene_name!r}; available: {sorted(scenes)}"
        )
    selected = []
    for name in scenes[scene_name]:
        if name not in objects:
            raise MujocoModelError(
                f"scene {scene_name!r} references unknown object {name!r}"
            )
        spec = dict(objects[name])
        spec["name"] = name
        selected.append(spec)
    frame = str((config.get("frames") or {}).get("dual", "world"))
    return config, selected, frame


def _clean_urdf(xml_text: str) -> str:
    xml_text = re.sub(r"<!--.*?-->", "", xml_text, flags=re.S)
    xml_text = re.sub(r"<\?xml.*?\?>", "", xml_text, flags=re.S)
    xml_text = re.sub(r"<ros2_control\b.*?</ros2_control>", "", xml_text, flags=re.S)
    return xml_text


def _joint_efforts(urdf_root: ET.Element) -> dict[str, float]:
    efforts = {}
    for joint in urdf_root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if name and limit is not None and limit.get("effort"):
            try:
                value = float(limit.get("effort"))
            except ValueError:
                continue
            if math.isfinite(value) and value > 0.0:
                efforts[name] = value
    return efforts


def _joint_ranges(spec, names: Sequence[str]) -> dict[str, tuple[float, float]]:
    ranges = {}
    for name in names:
        joint = spec.joint(name)
        if joint is None:
            raise MujocoModelError(f"joint missing from MuJoCo spec: {name}")
        ranges[name] = (float(joint.range[0]), float(joint.range[1]))
    return ranges


def _add_adjacent_excludes(spec, urdf_root: ET.Element) -> None:
    """禁用 URDF 相邻 link 的碰撞；跨臂/非相邻对保持启用。"""
    seen = set()
    for joint in urdf_root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        link1 = parent.get("link")
        link2 = child.get("link")
        if not link1 or not link2 or link1 == link2:
            continue
        key = tuple(sorted((link1, link2)))
        if key in seen:
            continue
        if spec.body(link1) is None or spec.body(link2) is None:
            continue
        spec.add_exclude(bodyname1=link1, bodyname2=link2)
        seen.add(key)


def _replace_finger_collision(spec, mounts: Mapping, options: MujocoOptions) -> None:
    """把两指的整指凸包碰撞换成指尖 box；整指网格只留作视觉。

    两指完整 STL 的凸包在闭合位互相穿插，接触力会顶死 mimic 约束，
    导致 MuJoCo 里夹爪张不开。只保留指尖平直夹持面的 box 后，开合严格
    跟随 URDF mimic，夹持仍靠指尖与工件接触。
    """
    mode = options.finger_collision
    if mode == "mesh":
        return
    if mode != "fingertip_pad":
        raise MujocoModelError(
            "finger_collision must be one of " + ", ".join(FINGER_COLLISION_MODES)
        )
    link_prefix = mounts["tool"]["link_prefix"]
    for side in ARMS:
        fingers = []
        for index, mirror in ((1, 1.0), (2, -1.0)):
            body_name = f"{side}_{link_prefix}gripper_slider_link{index}"
            body = spec.body(body_name)
            if body is None:
                raise MujocoModelError(f"gripper finger link missing: {body_name}")
            # 整指网格：保留渲染，但换到独立的碰撞位，避免任何接触。
            for geom in body.geoms:
                if geom.contype or geom.conaffinity:
                    geom.contype = VISUAL_ONLY_CONBIT
                    geom.conaffinity = VISUAL_ONLY_CONBIT
            pad = body.add_geom()
            pad.name = f"{side}_{link_prefix}gripper_pad{index}"
            pad.type = mujoco.mjtGeom.mjGEOM_BOX
            pad.pos = [
                mirror * LITEGRIP_PAD_POS[0],
                mirror * LITEGRIP_PAD_POS[1],
                LITEGRIP_PAD_POS[2],
            ]
            pad.size = list(LITEGRIP_PAD_HALF_SIZE)
            pad.contype = 1
            pad.conaffinity = 1
            pad.condim = 6
            pad.friction = [1.2, 0.02, 0.001]
            pad.group = 3  # mjGEOM_GROUP_COLLISION，默认不渲染
            fingers.append(body_name)
        # 两指之间无需碰撞：夹持靠指尖与工件接触，避免互顶。
        spec.add_exclude(bodyname1=fingers[0], bodyname2=fingers[1])


def _add_actuator(
    spec,
    name: str,
    target: str,
    ctrl_range: tuple[float, float],
    force_limit: float,
    kp: float,
    kv: float,
):
    actuator = spec.add_actuator(name=name)
    actuator.trntype = mujoco.mjtTrn.mjTRN_JOINT
    actuator.target = target
    actuator.set_to_position(kp=kp, kv=kv)
    actuator.ctrllimited = True
    actuator.ctrlrange = [float(ctrl_range[0]), float(ctrl_range[1])]
    actuator.forcelimited = True
    actuator.forcerange = [-abs(float(force_limit)), abs(float(force_limit))]
    return actuator


def _scene_geom_kwargs(spec_obj: Mapping) -> dict:
    kind = str(spec_obj.get("type", "box")).strip().lower()
    pose = _finite_vector(spec_obj.get("pose"), 3, f"{spec_obj['name']}.pose")
    if kind == "box":
        dimensions = _finite_vector(
            spec_obj.get("dimensions"), 3, f"{spec_obj['name']}.dimensions"
        )
        if any(value <= 0.0 for value in dimensions):
            raise MujocoModelError(
                f"{spec_obj['name']}.dimensions must be positive"
            )
        return {
            "type": mujoco.mjtGeom.mjGEOM_BOX,
            "size": [value / 2.0 for value in dimensions],
            "pos": pose,
        }
    if kind == "cylinder":
        dimensions = _finite_vector(
            spec_obj.get("dimensions"), 2, f"{spec_obj['name']}.dimensions"
        )
        if any(value <= 0.0 for value in dimensions):
            raise MujocoModelError(
                f"{spec_obj['name']}.dimensions must be positive"
            )
        return {
            "type": mujoco.mjtGeom.mjGEOM_CYLINDER,
            "size": [dimensions[0], dimensions[1] / 2.0],
            "pos": pose,
        }
    raise MujocoModelError(
        f"{spec_obj['name']} has unsupported type {kind!r}"
    )


def _add_scene(spec, scene_objects: Sequence[Mapping], options: MujocoOptions) -> list[str]:
    added = []
    for item in scene_objects:
        name = str(item["name"])
        kwargs = _scene_geom_kwargs(item)
        geom_type = kwargs.pop("type")
        friction = item.get("friction")
        mass = float(item.get("mass", 0.0) or 0.0)
        movable = bool(item.get("movable", False))
        if not math.isfinite(mass) or mass < 0.0:
            raise MujocoModelError(f"{name}.mass must be non-negative")

        if movable:
            body = spec.worldbody.add_body(name=name, pos=kwargs.pop("pos"))
            body.add_freejoint(name=f"{name}_free")
            geom_kwargs = dict(kwargs, type=geom_type, mass=mass, condim=6)
            if friction is not None:
                geom_kwargs["friction"] = _finite_vector(
                    friction, 3, f"{name}.friction"
                )
            body.add_geom(name=f"{name}_geom", **geom_kwargs)
            body.add_site(name=f"{name}_site", size=[0.005, 0.005, 0.005])
        else:
            geom_kwargs = dict(kwargs, type=geom_type, condim=3)
            if friction is not None:
                geom_kwargs["friction"] = _finite_vector(
                    friction, 3, f"{name}.friction"
                )
            spec.worldbody.add_geom(name=f"{name}_geom", **geom_kwargs)
        added.append(name)

    if options.add_ground:
        spec.worldbody.add_geom(
            name="ground",
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            size=[2.0, 2.0, 0.05],
            pos=[0.0, 0.0, -0.20],
            condim=3,
        )
    return added


def build_urdf(
    source_urdf: str,
    source_srdf: str,
    mounts_path: str,
) -> tuple[str, dict, dict]:
    mounts = dual_model.load_mounts(mounts_path)
    if mounts["tool"]["type"] != "litegrip":
        raise MujocoModelError(
            "MuJoCo handover model requires tool.type: litegrip in the mounts file"
        )
    source_urdf_root = ET.parse(source_urdf).getroot()
    urdf = dual_model.build_dual_urdf(source_urdf_root, mounts)
    return urdf, mounts, _joint_efforts(source_urdf_root)


def build_model(
    source_urdf: str,
    source_srdf: str,
    mounts_path: str,
    scene_config: str | None = None,
    scene_name: str = "handover_static",
    options: MujocoOptions | None = None,
) -> MujocoModel:
    options = options or MujocoOptions()
    if mujoco is None:
        raise MujocoModelError(
            "the mujoco Python package is required; install it with "
            "`pip install mujoco` for the ROS system Python 3.10"
        )
    urdf, mounts, efforts = build_urdf(source_urdf, source_srdf, mounts_path)
    urdf = _clean_urdf(urdf)
    urdf = mujoco_mesh_cache.rewrite_urdf_meshes(urdf, options.mesh_cache_dir)

    try:
        spec = mujoco.MjSpec.from_string(urdf)
    except Exception as error:
        raise MujocoModelError(f"MuJoCo rejected the dual-arm URDF: {error}") from error
    _add_adjacent_excludes(spec, ET.fromstring(urdf))
    _replace_finger_collision(spec, mounts, options)

    # 零质量 dummy link：开合关节的载体没有几何/惯性。
    for body in spec.bodies:
        if body.name.endswith("litegrip_gripper_opening_link"):
            body.mass = 1e-4
            body.inertia = [1e-7, 1e-7, 1e-7]

    joint_names: list[str] = []
    actuator_names = []
    tool = mounts["tool"]
    for side in ARMS:
        side_joints = [f"{side}_{name}" for name in ARM_JOINTS]
        joint_names.extend(side_joints)
        ranges = _joint_ranges(spec, side_joints)
        for joint_name in side_joints:
            joint = spec.joint(joint_name)
            joint.damping = [options.arm_damping] * 3
            joint.armature = options.arm_armature
            effort = efforts.get(joint_name.split("_", 1)[1], 100.0)
            actuator_name = f"{side}_act_{joint_name.split('_', 1)[1]}"
            _add_actuator(
                spec,
                actuator_name,
                joint_name,
                ranges[joint_name],
                effort * options.arm_forcerange_scale,
                options.arm_kp,
                options.arm_kv,
            )
            actuator_names.append(actuator_name)

        opening_joint = f"{side}_gripper_opening_joint"
        opening = spec.joint(opening_joint)
        if opening is None:
            raise MujocoModelError(f"gripper joint missing: {opening_joint}")
        opening.damping = [options.gripper_damping] * 3
        opening.armature = options.gripper_armature
        _add_actuator(
            spec,
            f"{side}_act_gripper",
            opening_joint,
            (0.0, float(tool["opening_max"])),
            float(tool["effort_n"]),
            options.gripper_kp,
            options.gripper_kv,
        )
        actuator_names.append(f"{side}_act_gripper")
        joint_names.append(opening_joint)

        tcp_body = spec.body(f"{side}_{tool['link_prefix']}base_link")
        if tcp_body is None and tool["link_prefix"] == "litegrip_":
            tcp_body = spec.body(f"{side}_litegrip_base_link")
        if tcp_body is None:
            raise MujocoModelError(f"gripper base link missing for {side}")
        tcp_body.add_site(
            name=f"{side}_tcp",
            pos=list(tool["tcp_xyz"]),
            size=[0.004, 0.004, 0.004],
        )

    scene_objects = []
    object_name = None
    object_site = None
    object_initial_pose = None
    scene_sites: dict[str, tuple[float, float, float]] = {}
    if scene_config:
        scene, scene_objects_spec, _ = load_scene_spec(scene_config, scene_name)
        scene_objects = _add_scene(spec, scene_objects_spec, options)
        for item in scene_objects_spec:
            if bool(item.get("movable", False)):
                object_name = str(item["name"])
                object_site = f"{object_name}_site"
                object_initial_pose = _finite_vector(
                    item.get("pose"), 3, f"{object_name}.pose"
                )
        for name, entry in (scene.get("sites") or {}).items():
            if not isinstance(entry, dict):
                raise MujocoModelError(f"site {name!r} must be a mapping")
            pose = _finite_vector(entry.get("pose"), 3, f"sites.{name}.pose")
            spec.worldbody.add_site(name=str(name), pos=pose, size=[0.01, 0.01, 0.01])
            scene_sites[str(name)] = pose

    if object_name:
        for side in ARMS:
            spec.add_equality(
                name=f"weld_{side}",
                type=mujoco.mjtEq.mjEQ_WELD,
                name1=object_name,
                name2=f"{side}_{tool['link_prefix']}base_link",
                objtype=mujoco.mjtObj.mjOBJ_BODY,
                active=0,
                data=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            )

    spec.compiler.fusestatic = False
    spec.option.timestep = float(options.timestep)
    spec.option.gravity = [0.0, 0.0, -9.81]
    try:
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    except Exception:  # pragma: no cover - older MuJoCo fallback
        pass
    spec.option.impratio = 10.0
    spec.option.iterations = 50
    spec.option.o_friction = [1.2, 0.02, 0.001, 0.0001, 0.0001]

    if object_site:
        spec.add_sensor(
            name="object_position",
            type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=object_site,
        )
        spec.add_sensor(
            name="object_quaternion",
            type=mujoco.mjtSensor.mjSENS_FRAMEQUAT,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=object_site,
        )

    try:
        model = spec.compile()
    except Exception as error:
        raise MujocoModelError(f"MuJoCo model compile failed: {error}") from error

    # 指尖接触参数：高摩擦 + 6 维接触，抓取更稳定。
    for geom_index in range(model.ngeom):
        body_name = mujoco.mj_id2name(
            model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[geom_index])
        ) or ""
        if "gripper_slider_link" in body_name:
            model.geom_condim[geom_index] = 6
            model.geom_friction[geom_index] = [1.2, 0.02, 0.001]

    return MujocoModel(
        spec=spec,
        model=model,
        joint_names=joint_names,
        actuator_names=actuator_names,
        tcp_sites={side: f"{side}_tcp" for side in ARMS},
        object_body=object_name,
        object_site=object_site,
        object_initial_pose=object_initial_pose,
        scene_sites=scene_sites,
        scene_objects=scene_objects,
    )


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("mjcf", "check"), default="check")
    parser.add_argument("--source-urdf", default="")
    parser.add_argument("--source-srdf", default="")
    parser.add_argument("--mounts", default="")
    parser.add_argument("--scene-config", default="")
    parser.add_argument("--scene", default="handover_static")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        result = build_model(
            args.source_urdf or default_source_urdf(),
            args.source_srdf or default_source_srdf(),
            args.mounts or default_mounts(),
            (args.scene_config or default_scene_config()) if args.scene else None,
            args.scene,
        )
    except Exception as error:
        print(f"generate_mujoco_model: {error}", file=sys.stderr)
        return 1
    if args.mode == "mjcf":
        print(result.spec.to_xml())
    else:
        print(
            f"nq={result.model.nq} nv={result.model.nv} nu={result.model.nu} "
            f"neq={result.model.neq} ngeom={result.model.ngeom} "
            f"nmesh={result.model.nmesh} object={result.object_body}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
