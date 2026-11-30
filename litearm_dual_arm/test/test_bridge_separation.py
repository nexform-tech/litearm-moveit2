"""Bridge 轨迹最小距离预检的几何/配对测试。"""

from __future__ import annotations

import math

import pytest
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from dual_arm_bridge import (
    _same_execution,
    min_reference_separation,
    min_static_separation,
)
from dual_arm_separation_guard import _UrdfLite

# 两条单关节链 + 盒形碰撞体：基座相距 0.6 m，连杆 0.2 m，截面 0.04 m。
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
  </joint>
  <link name="right_joint1">
    <collision><origin xyz="0.20 0 0"/>
      <geometry><box size="0.04 0.04 0.04"/></geometry></collision>
  </link>
</robot>
"""


def _trajectory(side: str, start: float, end: float, points: int = 3):
    trajectory = JointTrajectory()
    trajectory.joint_names = [f"{side}_joint{index}" for index in range(1, 8)]
    for step in range(points):
        ratio = step / (points - 1)
        when = ratio
        point = JointTrajectoryPoint()
        point.positions = [0.0] * 7
        point.positions[0] = start + (end - start) * ratio
        point.time_from_start = Duration(
            sec=int(when), nanosec=int(round((when - int(when)) * 1e9))
        )
        trajectory.points.append(point)
    return trajectory


def _model():
    return _UrdfLite(TINY_URDF, 400)


def test_reference_separation_finds_closest_aligned_state():
    result = min_reference_separation(
        _model(),
        _trajectory("left", 0.0, -math.pi / 2),
        _trajectory("right", 0.0, math.pi / 2),
        max_samples=20,
        cutoff=0.6,
    )
    assert result is not None
    distance, left_link, right_link, when = result
    assert distance == pytest.approx(0.16, abs=0.01)
    assert (left_link, right_link) == ("left_joint1", "right_joint1")
    assert when == pytest.approx(1.0)


def test_reference_separation_respects_cutoff():
    model = _model()
    left = _trajectory("left", 0.0, 0.0)
    right = _trajectory("right", 0.0, 0.0)
    assert (
        min_reference_separation(model, left, right, max_samples=20, cutoff=0.10)
        is None
    )


def test_static_separation_holds_peer_at_measured_pose():
    peer = {f"joint{index}": 0.0 for index in range(1, 8)}
    peer["joint1"] = math.pi / 2
    result = min_static_separation(
        _model(),
        _trajectory("left", 0.0, -math.pi / 2),
        "right",
        peer,
        max_samples=20,
        cutoff=0.6,
    )
    assert result is not None
    distance, left_link, right_link, when = result
    assert distance == pytest.approx(0.16, abs=0.01)
    assert (left_link, right_link) == ("left_joint1", "right_joint1")
    assert when == pytest.approx(1.0)


def test_same_execution_requires_matching_timing():
    left = _trajectory("left", 0.0, -math.pi / 2)
    right = _trajectory("right", 0.0, math.pi / 2)
    assert _same_execution(left, right)
    right.points[-1].time_from_start = Duration(sec=2)
    assert not _same_execution(left, right)
