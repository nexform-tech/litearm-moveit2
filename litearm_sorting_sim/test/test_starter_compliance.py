#!/usr/bin/env python3
"""Offline & MuJoCo regression tests verifying competition compliance checks and referee scoring."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile
import textwrap

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
_PACKAGE_PY = REPO_ROOT / "litearm_sorting_sim"
if str(_PACKAGE_PY) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_PY))

from arena.layout import generate_episode_spec, load_arena_config
from arena.referee import ArenaReferee
from arena.robot_mount import RobotMountConfig, WristCameraSpec, validate_robot_config


def _perfect_states(layout, spec):
    top_z = float(layout["table"]["top_z"])
    bin_centers = layout["bins"]["centers"]
    cat_to_bin = {cat: idx for idx, cat in spec["bin_categories"].items()}
    slot_centers = layout["slots"]["centers"]
    states = {}
    slot_idx = 0
    for item in spec["objects"]:
        if item["kind"] == "small":
            cat = item["color"] if spec["mode"] == "color" else item["shape"]
            bxy = bin_centers[cat_to_bin[cat]]
            hz = float(item["size"][2]) / 2.0
            states[item["id"]] = ([bxy[0], bxy[1], top_z + 0.003 + hz], [1.0, 0.0, 0.0, 0.0])
        else:
            sxy = slot_centers[slot_idx]
            slot_idx += 1
            states[item["id"]] = ([sxy[0], sxy[1], top_z + 0.010], [1.0, 0.0, 0.0, 0.0])
    bin_pos = [[xy[0], xy[1], top_z + 0.035] for xy in bin_centers]
    return states, bin_pos


def test_time_limit_cutoff():
    layout, catalog = load_arena_config()
    spec = generate_episode_spec(layout, catalog, seed=42, mode="color", stage="final")
    states, bin_pos = _perfect_states(layout, spec)

    # 1. At 299 s and 300 s -> 100 pts, timed_out=False
    r1 = ArenaReferee(layout, spec)
    assert r1.evaluate(states, bin_pos, 299.0)["total_score"] == 100
    assert r1.evaluate(states, bin_pos, 300.0)["total_score"] == 100
    assert r1.evaluate(states, bin_pos, 300.0)["timed_out"] is False

    # 2. Direct offline call at 301 s with no pre-deadline snapshot -> post-deadline not scored
    r2 = ArenaReferee(layout, spec)
    rep_over = r2.evaluate(states, bin_pos, 301.0)
    assert rep_over["timed_out"] is True
    assert rep_over["total_score"] == 0

    # 3. Live snapshot frozen at 300 s preserves pre-deadline score and ignores post-300 s placements & contacts
    r3 = ArenaReferee(layout, spec)
    partial = dict(states)
    # Remove one small block before deadline (put it on table outside bin)
    first_small = next(o["id"] for o in spec["objects"] if o["kind"] == "small")
    partial[first_small] = ([-0.20, 0.17, 0.765], [1.0, 0.0, 0.0, 0.0])
    r3.record_state(partial, bin_pos, 300.0)
    # Post-deadline placement & post-deadline collision must NOT change frozen score
    r3.update_contacts(50.0, 0.1, 0.1, elapsed_time_s=301.0)
    rep_frozen = r3.evaluate(states, bin_pos, 305.0)
    assert rep_frozen["timed_out"] is True
    assert rep_frozen["scored_time_s"] == 300.0
    assert rep_frozen["small_correct"] == 17
    assert rep_frozen["inter_robot_collisions"] == 0
    assert rep_frozen["total_score"] == 17 * 3 + 3 * 12
    print("[PASS] test_time_limit_cutoff")


def test_floating_block_rejected():
    layout, catalog = load_arena_config()
    spec = generate_episode_spec(layout, catalog, seed=42, mode="color", stage="final")
    states, bin_pos = _perfect_states(layout, spec)
    first_small = next(o["id"] for o in spec["objects"] if o["kind"] == "small")
    pos, quat = states[first_small]
    # Hover block above 820 mm bin rim at z = 0.85 m
    states[first_small] = ([pos[0], pos[1], 0.85], quat)
    rep = ArenaReferee(layout, spec).evaluate(states, bin_pos, 120.0)
    assert rep["small_correct"] == 17, f"Expected 17, got {rep['small_correct']}"
    assert rep["completion_bonus"] == 0

    # Moving fast inside bin also rejected when object_velocities provided
    states[first_small] = ([pos[0], pos[1], 0.78], quat)
    vels = {oid: [0.0, 0.0, 0.0] for oid in states}
    vels[first_small] = [0.0, 0.0, -0.30]
    rep_moving = ArenaReferee(layout, spec).evaluate(states, bin_pos, 120.0, object_velocities=vels)
    assert rep_moving["small_correct"] == 17
    print("[PASS] test_floating_block_rejected")


def test_static_robot_validation():
    layout, _ = load_arena_config()
    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        # Case A: 0-joint URDF + duplicate arm_joint_names -> must FAIL
        zero_urdf = td_p / "zero.urdf"
        zero_urdf.write_text('<robot name="empty"><link name="base_link"/></robot>', encoding="utf-8")
        cfg_bad = RobotMountConfig(
            name="bad",
            asset_path=zero_urdf,
            asset_type="urdf",
            declared_flange_reach_m=0.72,
            left_base_xy=(-0.30, 0.0),
            right_base_xy=(0.30, 0.0),
            left_base_yaw_deg=90.0,
            right_base_yaw_deg=90.0,
            mount_height_m=0.0,
            mount_size_xy=(0.12, 0.12),
            arm_joint_names=["joint1"] * 7,
            gripper_joint_names=[],
            default_left_arm_pos=[0.0] * 7,
            default_right_arm_pos=[0.0] * 7,
            default_gripper_pos=[],
            cameras={
                "wrist_left": WristCameraSpec("wrist_left", "link7", (0, 0, 0), (0, 0, 0)),
                "wrist_right": WristCameraSpec("wrist_right", "link7", (0, 0, 0), (0, 0, 0)),
            },
        )
        errs_bad = validate_robot_config(cfg_bad, layout)
        assert any("unique" in e for e in errs_bad), errs_bad
        assert any("not found" in e for e in errs_bad), errs_bad

        # Case B: Over-reach (> 0.80 m) 7-DoF URDF with declared reach 0.72 m -> must FAIL measured reach!
        long_urdf = td_p / "long_arm.urdf"
        links_xml = ['<link name="base_link"/>'] + [f'<link name="link{i}"/>' for i in range(1, 8)]
        joints_xml = []
        for i in range(1, 8):
            parent = "base_link" if i == 1 else f"link{i-1}"
            joints_xml.append(
                f'<joint name="joint{i}" type="revolute">'
                f'<parent link="{parent}"/><child link="link{i}"/>'
                f'<origin xyz="0 0 0.15" rpy="0 0 0"/><axis xyz="0 1 0"/>'
                f'<limit lower="-1.5" upper="1.5" effort="50" velocity="3.0"/>'
                f'</joint>'
            )
        long_urdf.write_text(f'<robot name="long">{"".join(links_xml)}{"".join(joints_xml)}</robot>', encoding="utf-8")
        cfg_long = RobotMountConfig(
            name="long",
            asset_path=long_urdf,
            asset_type="urdf",
            declared_flange_reach_m=0.72,
            left_base_xy=(-0.30, 0.0),
            right_base_xy=(0.30, 0.0),
            left_base_yaw_deg=90.0,
            right_base_yaw_deg=90.0,
            mount_height_m=0.0,
            mount_size_xy=(0.12, 0.12),
            arm_joint_names=[f"joint{i}" for i in range(1, 8)],
            gripper_joint_names=[],
            default_left_arm_pos=[0.0] * 7,
            default_right_arm_pos=[0.0] * 7,
            default_gripper_pos=[],
            cameras={
                "wrist_left": WristCameraSpec("wrist_left", "link7", (0, 0, 0), (0, 0, 0)),
                "wrist_right": WristCameraSpec("wrist_right", "link7", (0, 0, 0), (0, 0, 0)),
            },
        )
        errs_long = validate_robot_config(cfg_long, layout)
        assert any("measured URDF max flange reach" in e for e in errs_long), errs_long
    print("[PASS] test_static_robot_validation")


def test_mujoco_backend_full():
    try:
        import mujoco  # noqa: F401
    except ImportError:
        print("[SKIP] test_mujoco_backend_full (mujoco not installed)")
        return

    from arena.mujoco_env import MujocoSortingArenaEnv

    # Create a compliant 7-DoF synthetic MJCF test arm (reach ~0.63 m <= 0.80 m) inside temp dir
    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        mjcf_path = td_p / "test_7dof_arm.xml"
        mjcf_path.write_text(
            textwrap.dedent(
                """\
                <mujoco model="test_7dof">
                  <default><joint armature="0.02" damping="1.0"/></default>
                  <worldbody>
                    <body name="base_link" pos="0 0 0">
                      <geom name="g0" type="cylinder" pos="0 0 0.025" size="0.04 0.02" mass="1.0" rgba="0.3 0.3 0.35 1"/>
                      <body name="link1" pos="0 0 0.09">
                        <joint name="joint1" type="hinge" axis="0 0 1" range="-2.8 2.8"/>
                        <geom name="g1" type="capsule" fromto="0 0 0 0 0 0.09" size="0.025" mass="0.5"/>
                        <body name="link2" pos="0 0 0.09">
                          <joint name="joint2" type="hinge" axis="0 1 0" range="-1.8 1.8"/>
                          <geom name="g2" type="capsule" fromto="0 0 0 0 0 0.09" size="0.025" mass="0.5"/>
                          <body name="link3" pos="0 0 0.09">
                            <joint name="joint3" type="hinge" axis="0 0 1" range="-2.8 2.8"/>
                            <geom name="g3" type="capsule" fromto="0 0 0 0 0 0.09" size="0.022" mass="0.4"/>
                            <body name="link4" pos="0 0 0.09">
                              <joint name="joint4" type="hinge" axis="0 1 0" range="-2.2 2.2"/>
                              <geom name="g4" type="capsule" fromto="0 0 0 0 0 0.09" size="0.022" mass="0.4"/>
                              <body name="link5" pos="0 0 0.09">
                                <joint name="joint5" type="hinge" axis="0 0 1" range="-2.8 2.8"/>
                                <geom name="g5" type="capsule" fromto="0 0 0 0 0 0.09" size="0.02" mass="0.3"/>
                                <body name="link6" pos="0 0 0.09">
                                  <joint name="joint6" type="hinge" axis="0 1 0" range="-2.0 2.0"/>
                                  <geom name="g6" type="capsule" fromto="0 0 0 0 0 0.09" size="0.02" mass="0.3"/>
                                  <body name="link7" pos="0 0 0.09">
                                    <joint name="joint7" type="hinge" axis="0 0 1" range="-2.8 2.8"/>
                                    <geom name="g7" type="box" size="0.02 0.02 0.02" mass="0.2"/>
                                  </body>
                                </body>
                              </body>
                            </body>
                          </body>
                        </body>
                      </body>
                    </body>
                  </worldbody>
                </mujoco>
                """
            ),
            encoding="utf-8",
        )
        cfg_path = td_p / "test_robot.yaml"
        cfg_path.write_text(
            textwrap.dedent(
                f"""\
                robot:
                  name: "test_7dof_mj"
                  asset_path: "{mjcf_path}"
                  asset_type: "mjcf"
                  declared_flange_reach_m: 0.65
                  mount:
                    left_base_xy: [-0.30, 0.0]
                    right_base_xy: [0.30, 0.0]
                    left_base_yaw_deg: 90.0
                    right_base_yaw_deg: 90.0
                    mount_height_m: 0.015
                    mount_size_xy: [0.12, 0.12]
                  joints:
                    arm_joint_names: ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]
                    gripper_joint_names: []
                    default_left_arm_pos: [0.0, 0.3, 0.0, 0.5, 0.0, 0.4, 0.0]
                    default_right_arm_pos: [0.0, 0.3, 0.0, 0.5, 0.0, 0.4, 0.0]
                    default_gripper_pos: []
                  actuators:
                    arm_stiffness: 200.0
                    arm_damping: 20.0
                cameras:
                  wrist_left:
                    parent_link: "link7"
                    offset_xyz: [0.0, 0.0, 0.04]
                    offset_rpy_deg: [180.0, 0.0, 0.0]
                    width: 160
                    height: 120
                    focal_length_mm: 14.0
                    enable_depth: true
                  wrist_right:
                    parent_link: "link7"
                    offset_xyz: [0.0, 0.0, 0.04]
                    offset_rpy_deg: [180.0, 0.0, 0.0]
                    width: 160
                    height: 120
                    focal_length_mm: 14.0
                    enable_depth: true
                """
            ),
            encoding="utf-8",
        )

        env = MujocoSortingArenaEnv(robot_config_path=cfg_path, seed=42, mode="shape", stage="final")
        try:
            obs = env.get_observations()
            assert obs["cameras"]["wrist_left"]["rgb"].shape == (120, 160, 3)
            assert obs["cameras"]["wrist_left"]["depth"].shape == (120, 160)
            assert len(obs["robots"]["left"]["joint_pos"]) == 7

            # Verify competition speed limit enforcement on J1 (<= 180 deg/s = pi rad/s)
            q_start = obs["robots"]["left"]["joint_pos"].copy()
            huge_jump = q_start.copy()
            huge_jump[0] += 2.0  # attempt +2 rad jump in 4 substeps (0.0333 s -> would be 60 rad/s!)
            obs2 = env.step(left_joint_target=huge_jump, substeps=4, render=False)
            # Check rate-limited command delta <= pi * (4 * dt) + eps
            cmd_delta = abs(float(env._last_cmd_targets["left"][0]) - float(q_start[0]))
            assert cmd_delta <= math.pi * (4 * env.dt) + 1e-4, f"Rate limit failed: {cmd_delta}"
            # Check actual joint velocity never exceeds limit
            j1_vel = abs(float(env.data.qvel[env._robot_sides["left"]["dof_adrs"][0]]))
            assert j1_vel <= math.pi + 1e-4, f"Velocity limit failed: {j1_vel}"

            # No false inter-robot collision when arms are 600 mm apart
            rep = env.evaluate()
            assert rep["inter_robot_collisions"] == 0
            assert rep["timed_out"] is False
        finally:
            env.close()
    print("[PASS] test_mujoco_backend_full")


if __name__ == "__main__":
    test_time_limit_cutoff()
    test_floating_block_rejected()
    test_static_robot_validation()
    test_mujoco_backend_full()
    print("ALL COMPLIANCE TESTS PASSED!")
