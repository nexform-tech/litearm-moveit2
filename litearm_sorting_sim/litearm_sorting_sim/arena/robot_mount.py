from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from .layout import REPO_ROOT


@dataclass
class WristCameraSpec:
    name: str
    parent_link: str
    offset_xyz: tuple[float, float, float]
    offset_rpy_deg: tuple[float, float, float]
    width: int = 640
    height: int = 480
    focal_length_mm: float = 14.0
    horizontal_aperture_mm: float = 20.955
    enable_depth: bool = True


@dataclass
class RobotMountConfig:
    name: str
    asset_path: Path
    asset_type: str
    declared_flange_reach_m: float
    left_base_xy: tuple[float, float]
    right_base_xy: tuple[float, float]
    left_base_yaw_deg: float
    right_base_yaw_deg: float
    mount_height_m: float
    mount_size_xy: tuple[float, float]
    arm_joint_names: list[str]
    gripper_joint_names: list[str]
    default_left_arm_pos: list[float]
    default_right_arm_pos: list[float]
    default_gripper_pos: list[float]
    flange_link: str | None = None
    arm_stiffness: float = 4000.0
    arm_damping: float = 200.0
    gripper_stiffness: float = 400.0
    gripper_damping: float = 20.0
    cameras: dict[str, WristCameraSpec] = field(default_factory=dict)


def _load_yaml(path: Path) -> dict[str, Any]:
    try:
        import yaml
    except ImportError as exc:
        raise ImportError("Please install PyYAML (`pip install pyyaml`) to load robot_config.yaml") from exc
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def load_robot_config(path: str | Path) -> RobotMountConfig:
    cfg_path = Path(path)
    raw = _load_yaml(cfg_path)
    rc = raw["robot"]
    mc = rc["mount"]
    jc = rc["joints"]
    ac = rc.get("actuators", {})

    asset_p = Path(rc["asset_path"])
    if not asset_p.is_absolute():
        asset_p = (REPO_ROOT / asset_p).resolve()

    cams: dict[str, WristCameraSpec] = {}
    for cname, cc in raw.get("cameras", {}).items():
        cams[cname] = WristCameraSpec(
            name=cname,
            parent_link=str(cc["parent_link"]),
            offset_xyz=tuple(float(v) for v in cc["offset_xyz"]),
            offset_rpy_deg=tuple(float(v) for v in cc["offset_rpy_deg"]),
            width=int(cc.get("width", 640)),
            height=int(cc.get("height", 480)),
            focal_length_mm=float(cc.get("focal_length_mm", 14.0)),
            horizontal_aperture_mm=float(cc.get("horizontal_aperture_mm", 20.955)),
            enable_depth=bool(cc.get("enable_depth", True)),
        )

    flange_link = rc.get("flange_link")
    return RobotMountConfig(
        name=str(rc.get("name", "custom_dual_arm")),
        asset_path=asset_p,
        asset_type=str(rc.get("asset_type", "urdf")).lower(),
        declared_flange_reach_m=float(rc.get("declared_flange_reach_m", 0.0)),
        left_base_xy=(float(mc["left_base_xy"][0]), float(mc["left_base_xy"][1])),
        right_base_xy=(float(mc["right_base_xy"][0]), float(mc["right_base_xy"][1])),
        left_base_yaw_deg=float(mc.get("left_base_yaw_deg", 90.0)),
        right_base_yaw_deg=float(mc.get("right_base_yaw_deg", 90.0)),
        mount_height_m=float(mc.get("mount_height_m", 0.0)),
        mount_size_xy=(float(mc.get("mount_size_xy", [0.12, 0.12])[0]), float(mc.get("mount_size_xy", [0.12, 0.12])[1])),
        arm_joint_names=list(jc["arm_joint_names"]),
        gripper_joint_names=list(jc.get("gripper_joint_names", [])),
        default_left_arm_pos=[float(v) for v in jc["default_left_arm_pos"]],
        default_right_arm_pos=[float(v) for v in jc["default_right_arm_pos"]],
        default_gripper_pos=[float(v) for v in jc.get("default_gripper_pos", [])],
        flange_link=str(flange_link) if flange_link else None,
        arm_stiffness=float(ac.get("arm_stiffness", 4000.0)),
        arm_damping=float(ac.get("arm_damping", 200.0)),
        gripper_stiffness=float(ac.get("gripper_stiffness", 400.0)),
        gripper_damping=float(ac.get("gripper_damping", 20.0)),
        cameras=cams,
    )


def _rpy_matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    rx, ry, rz = rpy
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    n = float(np.linalg.norm(axis))
    if n < 1e-12:
        return np.eye(3)
    ux, uy, uz = axis / n
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array([
        [c + ux * ux * C, ux * uy * C - uz * s, ux * uz * C + uy * s],
        [uy * ux * C + uz * s, c + uy * uy * C, uy * uz * C - ux * s],
        [uz * ux * C - uy * s, uz * uy * C + ux * s, c + uz * uz * C],
    ])


def _quat_wxyz_matrix(q: tuple[float, float, float, float]) -> np.ndarray:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _parse_floats(text: str | None, default: list[float]) -> list[float]:
    if not text:
        return list(default)
    return [float(tok) for tok in text.strip().split()]


def _estimate_chain_max_reach(chain: list[dict[str, Any]], max_reach_limit: float) -> float:
    """Compute max Euclidean reach from base origin to end of kinematic chain via analytical bound + FK sampling."""
    # Analytical upper bound: sum of segment translations + prismatic stroke
    upper_bound = 0.0
    for seg in chain:
        upper_bound += float(np.linalg.norm(seg["xyz"]))
        if seg["type"] == "prismatic":
            lo, hi = seg["limit"]
            upper_bound += max(abs(lo), abs(hi))
    if upper_bound <= max_reach_limit + 1e-6:
        return upper_bound

    # Sample joint space (zeros + limit extremes + deterministic random poses) to measure actual max reach
    movable_idxs = [i for i, s in enumerate(chain) if s["type"] in ("revolute", "continuous", "prismatic")]
    rng = np.random.default_rng(12345)
    samples = [np.zeros(len(movable_idxs), dtype=float)]
    # Extremes & midpoint corners
    lows = np.array([chain[i]["limit"][0] for i in movable_idxs], dtype=float)
    highs = np.array([chain[i]["limit"][1] for i in movable_idxs], dtype=float)
    samples.append(lows)
    samples.append(highs)
    samples.append(0.5 * (lows + highs))
    for _ in range(512):
        samples.append(rng.uniform(lows, highs))

    best = 0.0
    for q in samples:
        T = np.eye(4)
        q_ptr = 0
        for seg in chain:
            M = np.eye(4)
            M[:3, :3] = seg["R0"]
            M[:3, 3] = seg["xyz"]
            T = T @ M
            if seg["type"] in ("revolute", "continuous"):
                J = np.eye(4)
                J[:3, :3] = _axis_angle_matrix(seg["axis"], float(q[q_ptr]))
                T = T @ J
                q_ptr += 1
            elif seg["type"] == "prismatic":
                J = np.eye(4)
                J[:3, 3] = seg["axis"] * float(q[q_ptr])
                T = T @ J
                q_ptr += 1
        d = float(np.linalg.norm(T[:3, 3]))
        if d > best:
            best = d
    return best


def _inspect_urdf_model(urdf_path: Path, cfg: RobotMountConfig, max_reach: float) -> list[str]:
    errors: list[str] = []
    try:
        root = ET.parse(urdf_path).getroot()
    except Exception as exc:
        return [f"Failed to parse URDF XML ({urdf_path}): {exc}"]

    links = {el.attrib["name"] for el in root.findall("link") if "name" in el.attrib}
    joints: dict[str, dict[str, Any]] = {}
    child_to_joint: dict[str, dict[str, Any]] = {}
    for jel in root.findall("joint"):
        jname = jel.attrib.get("name", "")
        jtype = jel.attrib.get("type", "fixed").lower()
        parent_el = jel.find("parent")
        child_el = jel.find("child")
        parent = parent_el.attrib.get("link", "") if parent_el is not None else ""
        child = child_el.attrib.get("link", "") if child_el is not None else ""
        orig_el = jel.find("origin")
        xyz = np.array(_parse_floats(orig_el.attrib.get("xyz") if orig_el is not None else None, [0.0, 0.0, 0.0]))
        rpy = tuple(_parse_floats(orig_el.attrib.get("rpy") if orig_el is not None else None, [0.0, 0.0, 0.0]))
        axis_el = jel.find("axis")
        axis = np.array(_parse_floats(axis_el.attrib.get("xyz") if axis_el is not None else None, [1.0, 0.0, 0.0]))
        lim_el = jel.find("limit")
        if jtype == "continuous":
            limit = (-math.pi, math.pi)
        elif lim_el is not None:
            limit = (float(lim_el.attrib.get("lower", -math.pi)), float(lim_el.attrib.get("upper", math.pi)))
        else:
            limit = (-math.pi, math.pi)
        jinfo = {
            "name": jname,
            "type": jtype,
            "parent": parent,
            "child": child,
            "xyz": xyz,
            "R0": _rpy_matrix(rpy),
            "axis": axis,
            "limit": limit,
        }
        joints[jname] = jinfo
        if child:
            child_to_joint[child] = jinfo

    movable_types = {"revolute", "continuous", "prismatic"}
    for jn in cfg.arm_joint_names:
        if jn not in joints:
            errors.append(f"URDF check failed: arm joint {jn!r} not found in {urdf_path.name}")
        elif joints[jn]["type"] not in movable_types:
            errors.append(f"URDF check failed: arm joint {jn!r} has non-movable type {joints[jn]['type']!r}")

    for jn in cfg.gripper_joint_names:
        if jn not in joints:
            errors.append(f"URDF check failed: gripper joint {jn!r} not found in {urdf_path.name}")
        elif joints[jn]["type"] not in movable_types:
            errors.append(f"URDF check failed: gripper joint {jn!r} has non-movable type {joints[jn]['type']!r}")

    for cname, cspec in cfg.cameras.items():
        if cspec.parent_link not in links:
            errors.append(f"URDF check failed: camera {cname!r} parent_link {cspec.parent_link!r} not found in URDF links")

    # Determine flange link: explicit flange_link > child of last arm joint > wrist_left.parent_link
    flange = cfg.flange_link
    if not flange and cfg.arm_joint_names and cfg.arm_joint_names[-1] in joints:
        flange = joints[cfg.arm_joint_names[-1]]["child"]
    if not flange and "wrist_left" in cfg.cameras:
        flange = cfg.cameras["wrist_left"].parent_link

    if flange and flange in child_to_joint and not errors:
        chain_rev = []
        cur = flange
        visited = set()
        while cur in child_to_joint and cur not in visited:
            visited.add(cur)
            jinfo = child_to_joint[cur]
            chain_rev.append(jinfo)
            cur = jinfo["parent"]
        chain = list(reversed(chain_rev))
        measured_reach = _estimate_chain_max_reach(chain, max_reach)
        if measured_reach > max_reach + 0.005:
            errors.append(
                f"Rule violation: measured URDF max flange reach to {flange!r} is {measured_reach:.3f} m (> {max_reach:.2f} m)"
            )
    return errors


def _inspect_mjcf_model(mjcf_path: Path, cfg: RobotMountConfig, max_reach: float) -> list[str]:
    errors: list[str] = []
    try:
        root = ET.parse(mjcf_path).getroot()
    except Exception as exc:
        return [f"Failed to parse MJCF XML ({mjcf_path}): {exc}"]

    bodies: set[str] = set()
    joints: dict[str, dict[str, Any]] = {}
    body_parent: dict[str, str | None] = {}
    body_xform: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    body_joints: dict[str, list[dict[str, Any]]] = {}

    def walk_body(el: ET.Element, parent_name: str | None) -> None:
        bname = el.attrib.get("name", "")
        if bname:
            bodies.add(bname)
            body_parent[bname] = parent_name
            pos = np.array(_parse_floats(el.attrib.get("pos"), [0.0, 0.0, 0.0]))
            if "quat" in el.attrib:
                q = tuple(_parse_floats(el.attrib.get("quat"), [1.0, 0.0, 0.0, 0.0]))
                R0 = _quat_wxyz_matrix(q)
            elif "euler" in el.attrib:
                e = tuple(_parse_floats(el.attrib.get("euler"), [0.0, 0.0, 0.0]))
                R0 = _rpy_matrix(e)
            else:
                R0 = np.eye(3)
            body_xform[bname] = (pos, R0)
            body_joints[bname] = []

        for jel in el.findall("joint"):
            jname = jel.attrib.get("name", "")
            jtype = jel.attrib.get("type", "hinge").lower()
            axis = np.array(_parse_floats(jel.attrib.get("axis"), [0.0, 0.0, 1.0]))
            rng_vals = _parse_floats(jel.attrib.get("range"), [-math.pi, math.pi])
            limit = (rng_vals[0], rng_vals[1]) if len(rng_vals) >= 2 else (-math.pi, math.pi)
            jinfo = {
                "name": jname,
                "type": "revolute" if jtype == "hinge" else ("prismatic" if jtype == "slide" else jtype),
                "body": bname,
                "axis": axis,
                "limit": limit,
            }
            if jname:
                joints[jname] = jinfo
            if bname:
                body_joints[bname].append(jinfo)

        for child in el.findall("body"):
            walk_body(child, bname or parent_name)

    wb = root.find("worldbody")
    if wb is not None:
        for child in wb.findall("body"):
            walk_body(child, None)

    movable_types = {"revolute", "prismatic"}
    for jn in cfg.arm_joint_names:
        if jn not in joints:
            errors.append(f"MJCF check failed: arm joint {jn!r} not found in {mjcf_path.name}")
        elif joints[jn]["type"] not in movable_types:
            errors.append(f"MJCF check failed: arm joint {jn!r} has non-movable type {joints[jn]['type']!r}")

    for jn in cfg.gripper_joint_names:
        if jn not in joints:
            errors.append(f"MJCF check failed: gripper joint {jn!r} not found in {mjcf_path.name}")
        elif joints[jn]["type"] not in movable_types:
            errors.append(f"MJCF check failed: gripper joint {jn!r} has non-movable type {joints[jn]['type']!r}")

    for cname, cspec in cfg.cameras.items():
        if cspec.parent_link not in bodies:
            errors.append(f"MJCF check failed: camera {cname!r} parent_link {cspec.parent_link!r} not found in MJCF bodies")

    flange = cfg.flange_link
    if not flange and cfg.arm_joint_names and cfg.arm_joint_names[-1] in joints:
        flange = joints[cfg.arm_joint_names[-1]]["body"]
    if not flange and "wrist_left" in cfg.cameras:
        flange = cfg.cameras["wrist_left"].parent_link

    if flange and flange in body_parent and not errors:
        bchain = []
        cur: str | None = flange
        visited = set()
        while cur is not None and cur not in visited:
            visited.add(cur)
            bchain.append(cur)
            cur = body_parent.get(cur)
        bchain.reverse()
        chain = []
        for idx_b, bname in enumerate(bchain):
            pos, R0 = body_xform[bname]
            # Base body offset is ignored for robot-frame origin-to-flange reach
            if idx_b == 0:
                pos = np.zeros(3)
            bjs = body_joints.get(bname, [])
            if not bjs:
                chain.append({"type": "fixed", "xyz": pos, "R0": R0, "axis": np.array([0.0, 0.0, 1.0]), "limit": (0.0, 0.0)})
            else:
                for j_i, ji in enumerate(bjs):
                    chain.append({
                        "type": ji["type"],
                        "xyz": pos if j_i == 0 else np.zeros(3),
                        "R0": R0 if j_i == 0 else np.eye(3),
                        "axis": ji["axis"],
                        "limit": ji["limit"],
                    })
        measured_reach = _estimate_chain_max_reach(chain, max_reach)
        if measured_reach > max_reach + 0.005:
            errors.append(
                f"Rule violation: measured MJCF max flange reach to {flange!r} is {measured_reach:.3f} m (> {max_reach:.2f} m)"
            )
    return errors


def validate_robot_config(cfg: RobotMountConfig, layout: dict[str, Any]) -> list[str]:
    """Validate team robot configuration and static model (URDF/MJCF) against competition hard limits."""
    errors: list[str] = []
    rules = layout["robot_mount_zones"]

    if cfg.asset_type not in ("urdf", "usd", "mjcf"):
        errors.append(f"asset_type must be 'urdf', 'usd', or 'mjcf', got {cfg.asset_type!r}")
    if not cfg.asset_path.exists():
        errors.append(f"Robot asset file not found: {cfg.asset_path}")

    req_dof = int(rules["dof_per_arm"])
    if len(cfg.arm_joint_names) != req_dof:
        errors.append(f"Rule violation: each arm must have exactly {req_dof} DoF, got {len(cfg.arm_joint_names)}")
    if len(set(cfg.arm_joint_names)) != len(cfg.arm_joint_names):
        errors.append(f"Rule violation: arm_joint_names must contain {req_dof} unique joint names, got duplicates in {cfg.arm_joint_names}")
    if len(set(cfg.gripper_joint_names)) != len(cfg.gripper_joint_names):
        errors.append(f"Rule violation: gripper_joint_names contains duplicates: {cfg.gripper_joint_names}")
    overlap = set(cfg.arm_joint_names) & set(cfg.gripper_joint_names)
    if overlap:
        errors.append(f"Rule violation: arm_joint_names and gripper_joint_names overlap: {sorted(overlap)}")

    if len(cfg.default_left_arm_pos) != req_dof:
        errors.append(f"default_left_arm_pos length ({len(cfg.default_left_arm_pos)}) must equal {req_dof}")
    if len(cfg.default_right_arm_pos) != req_dof:
        errors.append(f"default_right_arm_pos length ({len(cfg.default_right_arm_pos)}) must equal {req_dof}")
    if len(cfg.default_gripper_pos) != len(cfg.gripper_joint_names):
        errors.append(
            f"default_gripper_pos length ({len(cfg.default_gripper_pos)}) must match gripper_joint_names ({len(cfg.gripper_joint_names)})"
        )

    max_reach = float(rules["max_reach_flange_m"])
    if cfg.declared_flange_reach_m <= 0.0 or cfg.declared_flange_reach_m > max_reach:
        errors.append(f"Rule violation: declared_flange_reach_m ({cfg.declared_flange_reach_m:.3f} m) must be in (0, {max_reach:.2f}] m")

    spacing = math.hypot(
        cfg.right_base_xy[0] - cfg.left_base_xy[0],
        cfg.right_base_xy[1] - cfg.left_base_xy[1],
    )
    lo_s, hi_s = [float(v) for v in rules["base_spacing_range_m"]]
    if not (lo_s <= spacing <= hi_s):
        errors.append(f"Rule violation: base spacing {spacing:.3f} m outside [{lo_s:.2f}, {hi_s:.2f}] m")

    box_w, box_h = [float(v) for v in rules["base_box_size_xy"]]
    for side, xy, rec in (
        ("left", cfg.left_base_xy, rules["recommended_base_xy"][0]),
        ("right", cfg.right_base_xy, rules["recommended_base_xy"][1]),
    ):
        if abs(xy[0] - rec[0]) + cfg.mount_size_xy[0] / 2.0 > box_w / 2.0 + 1e-6 or abs(xy[1] - rec[1]) + cfg.mount_size_xy[1] / 2.0 > box_h / 2.0 + 1e-6:
            errors.append(f"Rule violation: {side} robot mount exceeds the 150x150 mm base bounding box at {rec}")

    if set(cfg.cameras.keys()) != {"wrist_left", "wrist_right"}:
        errors.append(f"Rule violation: cameras must contain exactly 'wrist_left' and 'wrist_right' (2 wrist cameras total), got {sorted(cfg.cameras.keys())}")

    # Static XML introspection for URDF & MJCF models
    if cfg.asset_path.exists():
        if cfg.asset_type == "urdf":
            errors.extend(_inspect_urdf_model(cfg.asset_path, cfg, max_reach))
        elif cfg.asset_type == "mjcf":
            errors.extend(_inspect_mjcf_model(cfg.asset_path, cfg, max_reach))

    return errors


def validate_instantiated_robot(
    joint_names: list[str],
    body_names: list[str],
    cfg: RobotMountConfig,
    layout: dict[str, Any],
    side: str,
    measured_reach_m: float | None = None,
) -> list[str]:
    """Post-instantiation check verifying the loaded simulator model actually has 7 movable arm DoFs, valid links, and compliant reach."""
    errors: list[str] = []
    rules = layout["robot_mount_zones"]
    req_dof = int(rules["dof_per_arm"])
    max_reach = float(rules["max_reach_flange_m"])

    jset = set(joint_names)
    bset = set(body_names)

    missing_arm = [jn for jn in cfg.arm_joint_names if jn not in jset]
    if missing_arm:
        errors.append(f"[{side}] Instantiated model missing arm movable joints: {missing_arm} (available: {joint_names})")
    if len(set(cfg.arm_joint_names) & jset) != req_dof:
        errors.append(f"[{side}] Instantiated model does not provide {req_dof} distinct movable arm joints")

    missing_grip = [jn for jn in cfg.gripper_joint_names if jn not in jset]
    if missing_grip:
        errors.append(f"[{side}] Instantiated model missing gripper joints: {missing_grip}")

    cam_key = f"wrist_{side}"
    if cam_key in cfg.cameras:
        plink = cfg.cameras[cam_key].parent_link
        if plink not in bset:
            errors.append(f"[{side}] Camera {cam_key!r} parent_link {plink!r} not found in instantiated bodies: {body_names}")

    if measured_reach_m is not None and measured_reach_m > max_reach + 0.005:
        errors.append(
            f"[{side}] Rule violation: instantiated max flange reach {measured_reach_m:.3f} m exceeds {max_reach:.2f} m"
        )
    return errors
