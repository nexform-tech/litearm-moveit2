"""交接任务配置与几何辅助函数测试。"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

import dual_handover_demo as demo


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "dual_handover.yaml"


def test_config_is_well_formed():
    config = demo.load_config(str(CONFIG))
    assert config["object"] == "handover_bar"
    assert config["object_id"] == "litearm_dual_handover_bar"
    assert config["rotation_deg"] == pytest.approx(180.0)
    assert 0.0 <= config["gripper"]["close_m"] < config["gripper"]["open_m"]
    assert config["gripper"]["effort_n"] > 0.0
    for name in (
        "left_pre_pick",
        "left_pick",
        "left_handover",
        "right_pre_handover",
        "right_handover",
        "right_regrasp_180",
        "right_pre_place",
        "right_place",
    ):
        position, orientation = config["poses"][name]
        assert len(position) == 3
        assert math.isclose(sum(v * v for v in orientation), 1.0, abs_tol=1e-9)
    for name in ("left_retreat_joints", "right_retreat_joints"):
        assert len(config["poses"][name]) == 7


def test_handover_touch_links_cover_both_grippers():
    assert "left_gripper_tcp_link" in demo.TOUCH_LINKS["left"]
    assert "left_litegrip_gripper_slider_link1" in demo.TOUCH_LINKS["left"]
    assert "right_gripper_tcp_link" in demo.TOUCH_LINKS["right"]
    assert "right_litegrip_gripper_slider_link2" in demo.TOUCH_LINKS["right"]
    assert len(demo.ALL_JOINTS) == 16


def test_quaternion_relative_pose_round_trip():
    parent = ((0.2, -0.1, 0.5), (0.0, 0.0, 0.70710678, 0.70710678))
    child = ((0.2, 0.0, 0.5), (0.0, 0.0, 0.0, 1.0))
    relative = demo._relative_pose(parent, child)
    # parent^-1 * child, then child = parent * relative
    recovered_position = demo._rotate(parent[1], relative[0])
    recovered_position = tuple(
        a + b for a, b in zip(parent[0], recovered_position)
    )
    assert recovered_position == pytest.approx(child[0], abs=1e-6)
    assert demo._position_error((child[0], relative[1]), (child[0], relative[1])) == 0.0


def test_error_helpers():
    a = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    b = ((0.01, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0))
    assert demo._position_error(a, b) == pytest.approx(0.01)
    assert demo._orientation_error(a, b) == pytest.approx(math.pi)
    assert demo._yaw(a[1]) == pytest.approx(0.0)
    assert demo._yaw(b[1]) == pytest.approx(math.pi)
    assert demo._yaw_error(a, b) == pytest.approx(math.pi)
