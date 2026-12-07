"""最小回归：机器人配置合规、场景可实例化、双腕相机与基础几何。"""
from __future__ import annotations

import math
import os
from pathlib import Path

import numpy as np
import pytest

os.environ.setdefault("MUJOCO_GL", "egl")


def _package_root() -> Path:
    return Path(__file__).resolve().parents[1]


def test_top_down_rotation_is_orthonormal():
    from litearm_sorting_sim.arm import top_down_rotation

    for angle in (0.0, 0.7, math.pi / 2.0):
        R = top_down_rotation([math.cos(angle), math.sin(angle)])
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-9)
        np.testing.assert_allclose(np.linalg.det(R), 1.0, atol=1e-9)
        np.testing.assert_allclose(R[:, 2], [0.0, 0.0, -1.0], atol=1e-9)


def test_merge_parts_deduplicates_close_centres():
    from litearm_sorting_sim.perception import merge_parts

    parts = [
        {"color": "red", "shape": "square", "x": 0.0, "y": 0.0, "top_z": 0.77,
         "height": 0.02, "yaw": 0.0, "confidence": 0.9},
        {"color": "red", "shape": "square", "x": 0.005, "y": 0.004, "top_z": 0.77,
         "height": 0.02, "yaw": 0.0, "confidence": 0.5},
        {"color": "blue", "shape": "square", "x": 0.10, "y": 0.0, "top_z": 0.77,
         "height": 0.02, "yaw": 0.0, "confidence": 0.8},
    ]
    merged = merge_parts(parts)
    assert len(merged) == 2


def test_finger_visual_meshes_present():
    """两指必须有整指 mesh visual；只留指尖 pad 会让夹爪看起来像一块平板。"""
    import xml.etree.ElementTree as ET

    root = ET.parse(_package_root() / "robots/litearm_litegrip/litearm_litegrip.xml").getroot()
    for body_name in ("litegrip_gripper_slider_link1", "litegrip_gripper_slider_link2"):
        body = next((b for b in root.iter("body") if b.get("name") == body_name), None)
        assert body is not None
        geoms = list(body.findall("geom"))
        assert any(g.get("type") == "mesh" and g.get("contype") not in (None, "0") for g in geoms), body_name
        assert any("_pad" in g.get("name", "") for g in geoms), body_name


def test_gripper_closure_tracks_part_width():
    """闭合量必须由工件宽度反算，不能比工件窄（否则闭爪会把工件顶飞）。"""
    pytest.importorskip("mujoco")
    from litearm_sorting_sim.arena.mujoco_env import MujocoSortingArenaEnv
    from litearm_sorting_sim.arm import ArmController

    robot = _package_root() / "configs" / "litearm_litegrip.yaml"
    env = MujocoSortingArenaEnv(robot_config_path=str(robot), mode="color", stage="prelim")
    try:
        arm = ArmController(env)
        for width in (0.032, 0.040):
            opening = arm.grip_opening_for_width(width)
            gap = arm._pad_gap_closed["left"] + opening
            assert gap >= width, (width, gap)
            assert gap <= width + 0.0015, (width, gap)
    finally:
        env.close()


def test_mount_config_and_cameras():
    pytest.importorskip("mujoco")
    from litearm_sorting_sim.arena.layout import load_arena_config
    from litearm_sorting_sim.arena.mujoco_env import MujocoSortingArenaEnv
    from litearm_sorting_sim.arena.robot_mount import load_robot_config, validate_robot_config

    robot = _package_root() / "configs" / "litearm_litegrip.yaml"
    if not robot.is_file():
        robot = Path(os.environ.get("LITEARM_SORTING_ROBOT", robot))
    layout, _ = load_arena_config()
    cfg = load_robot_config(str(robot))
    assert validate_robot_config(cfg, layout) == []
    env = MujocoSortingArenaEnv(robot_config_path=str(robot), mode="color", stage="prelim")
    try:
        obs = env.get_observations()
        assert set(obs["cameras"]) == {"wrist_left", "wrist_right"}
        assert obs["cameras"]["wrist_left"]["rgb"].shape == (480, 640, 3)
        assert "depth" in obs["cameras"]["wrist_left"]
        assert len(obs["robots"]["left"]["joint_pos"]) == 8
    finally:
        env.close()


def test_detection_on_default_view():
    pytest.importorskip("mujoco")
    from litearm_sorting_sim.arena.mujoco_env import MujocoSortingArenaEnv
    from litearm_sorting_sim.arm import ArmController
    from litearm_sorting_sim.perception import detect_bins, detect_parts

    robot = _package_root() / "configs" / "litearm_litegrip.yaml"
    env = MujocoSortingArenaEnv(robot_config_path=str(robot), mode="color", stage="prelim")
    try:
        arm = ArmController(env)
        obs = env.get_observations()
        left = obs["cameras"]["wrist_left"]
        pos, R = arm.camera_pose("left")
        parts = detect_parts(left["rgb"], left["depth"], left["intrinsic"], pos, R,
                             arm.table_z, env.layout["small_region"])
        assert len(parts) >= 12
        right = obs["cameras"]["wrist_right"]
        pos, R = arm.camera_pose("right")
        bins = detect_bins(right["rgb"], right["depth"], right["intrinsic"], pos, R,
                           arm.table_z, env.layout, "color")
        assert set(bins.values()) <= {"red", "yellow", "blue"}
    finally:
        env.close()
