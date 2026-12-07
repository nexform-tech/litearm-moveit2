"""双臂运行时最小距离守护的几何测试。"""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "dual_arm_separation_guard.py"

# 两条单关节链 + 盒形碰撞体：基座相距 0.6 m，连杆长 0.2 m、截面 0.04 m。
# 全部用图元，测试不依赖 STL 或 ament 索引。
TINY_URDF = """
<robot name="tiny">
  <link name="world"/>
  <joint name="left_world_joint" type="fixed">
    <parent link="world"/><child link="left_base_link"/>
    <origin xyz="0 0.30 0"/>
  </joint>
  <link name="left_base_link">
    <collision><geometry><box size="0.04 0.04 0.04"/></geometry></collision>
  </link>
  <joint name="left_joint1" type="revolute">
    <parent link="left_base_link"/><child link="left_joint1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1" upper="3.1" effort="1" velocity="1"/>
  </joint>
  <link name="left_joint1">
    <collision><origin xyz="0.20 0 0"/>
      <geometry><box size="0.04 0.04 0.04"/></geometry></collision>
  </link>

  <joint name="right_world_joint" type="fixed">
    <parent link="world"/><child link="right_base_link"/>
    <origin xyz="0 -0.30 0"/>
  </joint>
  <link name="right_base_link">
    <collision><geometry><box size="0.04 0.04 0.04"/></geometry></collision>
  </link>
  <joint name="right_joint1" type="revolute">
    <parent link="right_base_link"/><child link="right_joint1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1" upper="3.1" effort="1" velocity="1"/>
  </joint>
  <link name="right_joint1">
    <collision><origin xyz="0.20 0 0"/>
      <geometry><box size="0.04 0.04 0.04"/></geometry></collision>
  </link>
</robot>
"""


def _module():
    spec = importlib.util.spec_from_file_location(
        "dual_arm_separation_guard", SCRIPT
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_zero_pose_reports_closest_cross_arm_pair():
    model = _module()._UrdfLite(TINY_URDF, 800)
    distance, left_link, right_link = model.min_cross_arm_distance(
        {"left_joint1": 0.0, "right_joint1": 0.0}
    )
    assert (left_link, right_link) == ("left_base_link", "right_base_link")
    # 基座中心相距 0.6 m，各 0.04 m 截面 → 表面间距约 0.56 m。
    assert distance == pytest.approx(0.56, abs=0.01)


def test_turning_arms_toward_each_other_lowers_distance():
    model = _module()._UrdfLite(TINY_URDF, 800)
    distance, left_link, right_link = model.min_cross_arm_distance(
        {"left_joint1": -math.pi / 2, "right_joint1": math.pi / 2}
    )
    assert (left_link, right_link) == ("left_joint1", "right_joint1")
    # 两个末端中心相距 0.2 m，各 0.04 m 截面 → 表面间距约 0.16 m。
    assert distance == pytest.approx(0.16, abs=0.01)


def test_cutoff_skips_far_pairs():
    model = _module()._UrdfLite(TINY_URDF, 400)
    zero = {"left_joint1": 0.0, "right_joint1": 0.0}
    # 真实最近距离约 0.56 m；cutoff 0.10 时不应有任何候选对。
    assert model.min_cross_arm_distance(zero, cutoff=0.10) is None
    distance, left_link, right_link = model.min_cross_arm_distance(
        zero, cutoff=0.60
    )
    assert distance == pytest.approx(0.56, abs=0.01)
    assert (left_link, right_link) == ("left_base_link", "right_base_link")


def test_guard_rejects_urdf_without_both_sides():
    module = _module()
    left_only = TINY_URDF.replace("right_", "third_")
    with pytest.raises(ValueError, match="right_"):
        module._UrdfLite(left_only, 200)


def test_guard_arguments_validate_thresholds():
    module = _module()
    args = module.parse_args(["--min-distance", "0.05", "--period", "0.05"])
    assert args.min_distance == pytest.approx(0.05)
    assert args.stop_on_violation is True
    with pytest.raises(SystemExit):
        module.parse_args(["--min-distance", "0.01", "--sampling-margin", "0.01"])
    with pytest.raises(SystemExit):
        module.parse_args(["--period", "0"])
