#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""dual_arm_mujoco.py — 双臂 + LiteGrip 的 MuJoCo 物理执行节点。

MoveIt 负责规划；本节点负责动力学、接触和抓取，并把状态回灌给 MoveIt：

    /left_arm_controller/follow_joint_trajectory
    /right_arm_controller/follow_joint_trajectory
        → 7 关节位置轨迹 → MuJoCo 位置执行器

    /left_gripper_controller/gripper_cmd
    /right_gripper_controller/gripper_cmd
        → GripperCommand（开合宽度/最大力）→ 开合关节执行器

    /joint_states                    14 臂关节 + 2 个开合关节
    /litearm_dual_arm_mujoco/object_state   工件位姿
    /litearm_dual_arm_mujoco/grasp_status   指尖接触/夹持状态
    /litearm_dual_arm_mujoco/reset          复位
    /litearm_dual_arm_mujoco/stop           fail-closed 停止

MuJoCo 的 URDF 导入器把两指 <mimic> 转成 equality；本节点只命令总控
``*_gripper_opening_joint``。默认无界面；``--viewer`` 打开被动查看器。

    ros2 run litearm_dual_arm dual_arm_mujoco.py --viewer
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Sequence

import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

import generate_mujoco_model as mujoco_model

try:
    import mujoco
except ImportError:  # pragma: no cover - startup check below reports this
    mujoco = None

ARMS = ("left", "right")
ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 8))
DEFAULT_INITIAL_TOLERANCE = 0.15
ACTION_TIMEOUT_MARGIN = 30.0


@dataclass
class MotionChannel:
    side: str
    joint_names: list[str]
    actuator_ids: list[int]
    qpos_adr: list[int]
    qvel_adr: list[int]
    target: list[float] = field(default_factory=list)
    points: list[tuple[float, list[float]]] | None = None
    times: list[float] = field(default_factory=list)
    start_time: float | None = None
    status: str = "idle"
    error: str = ""
    done: threading.Event = field(default_factory=threading.Event)


@dataclass
class GripperChannel:
    side: str
    joint_name: str
    actuator_id: int
    qpos_adr: int
    opening_max: float
    target: float = 0.0
    default_force: float = 10.0


class DualArmMujoco(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("litearm_dual_arm_mujoco")
        self.args = args
        self._lock = threading.RLock()
        self._running = True
        self._viewer = None
        self._stopped = False
        self._group = ReentrantCallbackGroup()

        if mujoco is None:
            raise RuntimeError(
                "mujoco is not importable for this interpreter; install it for "
                "the ROS system Python (pip install mujoco)"
            )
        self.result_model = mujoco_model.build_model(
            args.source_urdf,
            args.source_srdf,
            args.mounts,
            args.scene_config or None,
            args.scene,
        )
        self.model = self.result_model.model
        self.data = mujoco.MjData(self.model)
        self._brake_gains()

        self._channels = {side: self._make_channel(side) for side in ARMS}
        self._grippers = {side: self._make_gripper(side) for side in ARMS}
        self._initial_arm = self._parse_initial_positions(args.initial_positions)
        self._finger_bodies = self._finger_body_ids()
        self._object_body_id = (
            mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, self.result_model.object_body
            )
            if self.result_model.object_body
            else -1
        )
        self._pick_geoms = [
            index
            for index in range(self.model.ngeom)
            if (
                mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, index)
                or ""
            ).startswith("pick_post")
        ]
        self._pick_contype = {
            index: int(self.model.geom_contype[index]) for index in self._pick_geoms
        }
        self._pick_conaffinity = {
            index: int(self.model.geom_conaffinity[index]) for index in self._pick_geoms
        }
        self._place_geoms = [
            index
            for index in range(self.model.ngeom)
            if (
                mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, index)
                or ""
            ).startswith("place_post")
        ]
        self._place_contype = {
            index: int(self.model.geom_contype[index]) for index in self._place_geoms
        }
        self._place_conaffinity = {
            index: int(self.model.geom_conaffinity[index]) for index in self._place_geoms
        }
        self._weld_ids = {
            side: mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_EQUALITY, f"weld_{side}"
            )
            for side in ARMS
        }
        self._grasp_owner: str | None = None
        self._grasp_relative: tuple | None = None
        self._reset_state(initial=True)

        self._joint_pub = self.create_publisher(
            JointState, args.joint_state_topic, 10
        )
        self._object_pub = self.create_publisher(
            PoseStamped, args.object_state_topic, 10
        )
        self._grasp_pub = self.create_publisher(
            String, args.grasp_status_topic, 10
        )
        self._reset_srv = self.create_service(
            Trigger, args.reset_service, self._on_reset, callback_group=self._group
        )
        self._stop_srv = self.create_service(
            Trigger, args.stop_service, self._on_stop, callback_group=self._group
        )
        self._disable_pick_srv = self.create_service(
            Trigger,
            args.disable_pick_service,
            self._on_disable_pick,
            callback_group=self._group,
        )
        self._disable_place_srv = self.create_service(
            Trigger,
            args.disable_place_service,
            self._on_disable_place,
            callback_group=self._group,
        )
        self._enable_place_srv = self.create_service(
            Trigger,
            args.enable_place_service,
            self._on_enable_place,
            callback_group=self._group,
        )

        self._arm_servers = {}
        for side in ARMS:
            action_name = (
                args.left_arm_action if side == "left" else args.right_arm_action
            )
            self._arm_servers[side] = ActionServer(
                self,
                FollowJointTrajectory,
                action_name,
                execute_callback=self._make_arm_execute(side),
                goal_callback=self._make_arm_goal(side),
                cancel_callback=lambda _goal: CancelResponse.ACCEPT,
                callback_group=self._group,
            )
        self._gripper_servers = {}
        for side in ARMS:
            action_name = (
                args.left_gripper_action
                if side == "left"
                else args.right_gripper_action
            )
            self._gripper_servers[side] = ActionServer(
                self,
                GripperCommand,
                action_name,
                execute_callback=self._make_gripper_execute(side),
                goal_callback=self._make_gripper_goal(side),
                cancel_callback=lambda _goal: CancelResponse.ACCEPT,
                callback_group=self._group,
            )

        self.create_timer(
            1.0 / float(args.publish_rate), self._publish, callback_group=self._group
        )
        self.get_logger().info(
            "MuJoCo dual arm ready: "
            f"nq={self.model.nq} nu={self.model.nu} "
            f"object={self.result_model.object_body}"
        )

    # ── model plumbing ──────────────────────────────────────────────────
    def _brake_gains(self) -> None:
        # 位置执行器的 ctrl 初值是 0；先把它设到当前位形，避免启动瞬间猛拉。
        mujoco.mj_forward(self.model, self.data)

    def _make_channel(self, side: str) -> MotionChannel:
        names = [f"{side}_{name}" for name in ARM_JOINTS]
        actuator_ids = []
        qpos_adr = []
        qvel_adr = []
        for name in names:
            joint_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, name
            )
            if joint_id < 0:
                raise RuntimeError(f"joint missing from MuJoCo model: {name}")
            actuator_name = f"{side}_act_{name.split('_', 1)[1]}"
            actuator_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name
            )
            if actuator_id < 0:
                raise RuntimeError(f"actuator missing: {actuator_name}")
            actuator_ids.append(actuator_id)
            qpos_adr.append(int(self.model.jnt_qposadr[joint_id]))
            qvel_adr.append(int(self.model.jnt_dofadr[joint_id]))
        return MotionChannel(
            side=side,
            joint_names=names,
            actuator_ids=actuator_ids,
            qpos_adr=qpos_adr,
            qvel_adr=qvel_adr,
        )

    def _make_gripper(self, side: str) -> GripperChannel:
        joint_name = f"{side}_gripper_opening_joint"
        joint_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_name
        )
        if joint_id < 0:
            raise RuntimeError(f"gripper joint missing: {joint_name}")
        actuator_name = f"{side}_act_gripper"
        actuator_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name
        )
        if actuator_id < 0:
            raise RuntimeError(f"gripper actuator missing: {actuator_name}")
        opening_max = float(self.model.jnt_range[joint_id][1])
        default_force = abs(float(self.model.actuator_forcerange[actuator_id][1]))
        return GripperChannel(
            side=side,
            joint_name=joint_name,
            actuator_id=actuator_id,
            qpos_adr=int(self.model.jnt_qposadr[joint_id]),
            opening_max=opening_max,
            target=opening_max,
            default_force=default_force,
        )

    def _parse_initial_positions(self, text: str) -> dict[str, list[float]]:
        if not text.strip():
            return {side: [0.0] * 7 for side in ARMS}
        values = [float(item) for item in text.replace(",", " ").split()]
        if len(values) != 16 or not all(math.isfinite(v) for v in values):
            raise ValueError("--initial-positions needs 16 finite values")
        return {
            "left": values[0:7],
            "right": values[8:15],
        }

    def _finger_body_ids(self) -> set[int]:
        ids = set()
        for side in ARMS:
            for link in (
                f"{side}_litegrip_gripper_slider_link1",
                f"{side}_litegrip_gripper_slider_link2",
            ):
                body_id = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY, link
                )
                if body_id >= 0:
                    ids.add(body_id)
        return ids

    def _reset_state(self, initial: bool = False) -> None:
        with self._lock:
            for side in ARMS:
                channel = self._channels[side]
                for index, address in enumerate(channel.qpos_adr):
                    self.data.qpos[address] = self._initial_arm[side][index]
                for address in channel.qvel_adr:
                    self.data.qvel[address] = 0.0
                for index, actuator_id in enumerate(channel.actuator_ids):
                    self.data.ctrl[actuator_id] = self._initial_arm[side][index]
                channel.target = list(self._initial_arm[side])
                channel.points = None
                channel.start_time = None
                channel.status = "idle"
                channel.error = ""
                channel.done.set()
            for side in ARMS:
                gripper = self._grippers[side]
                self.data.qpos[gripper.qpos_adr] = gripper.opening_max
                self.data.qvel[
                    int(self.model.jnt_dofadr[
                        mujoco.mj_name2id(
                            self.model, mujoco.mjtObj.mjOBJ_JOINT, gripper.joint_name
                        )
                    ])
                ] = 0.0
                gripper.target = gripper.opening_max
                self.data.ctrl[gripper.actuator_id] = gripper.opening_max
            if self._object_body_id >= 0:
                pose = self.result_model.object_initial_pose or (0.0, 0.0, 0.0)
                joint_name = f"{self.result_model.object_body}_free"
                joint_id = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_name
                )
                if joint_id >= 0:
                    address = int(self.model.jnt_qposadr[joint_id])
                    self.data.qpos[address : address + 7] = [
                        pose[0],
                        pose[1],
                        pose[2],
                        1.0,
                        0.0,
                        0.0,
                        0.0,
                    ]
                    for dof in range(6):
                        self.data.qvel[int(self.model.jnt_dofadr[joint_id]) + dof] = 0.0
            for geom_id in self._pick_geoms:
                self.model.geom_contype[geom_id] = self._pick_contype[geom_id]
                self.model.geom_conaffinity[geom_id] = self._pick_conaffinity[geom_id]
                self.model.geom_rgba[geom_id][3] = 1.0
            for geom_id in self._place_geoms:
                self.model.geom_contype[geom_id] = self._place_contype[geom_id]
                self.model.geom_conaffinity[geom_id] = self._place_conaffinity[geom_id]
                self.model.geom_rgba[geom_id][3] = 1.0
            for weld_id in self._weld_ids.values():
                if weld_id >= 0:
                    self.data.eq_active[weld_id] = 0
            self._grasp_owner = None
            self._grasp_relative = None
            mujoco.mj_forward(self.model, self.data)
            self._stopped = False

    # ── physics loop ────────────────────────────────────────────────────
    def attach_viewer(self, viewer) -> None:
        self._viewer = viewer

    def run_physics(self) -> None:
        timestep = float(self.model.opt.timestep)
        next_step = time.monotonic()
        last_view = 0.0
        while self._running and rclpy.ok():
            now = time.monotonic()
            with self._lock:
                self._hold_object()
                self._advance_motion(now)
                mujoco.mj_step(self.model, self.data)
            if self._viewer is not None:
                if not self._viewer.is_running():
                    self._running = False
                    break
                if now - last_view >= 1.0 / 60.0:
                    self._viewer.sync()
                    last_view = now
            next_step += timestep
            delay = next_step - time.monotonic()
            if delay > 0.0:
                time.sleep(delay)
            else:
                next_step = time.monotonic()

    def _advance_motion(self, now: float) -> None:
        for side in ARMS:
            channel = self._channels[side]
            if channel.points is None or channel.start_time is None:
                continue
            tau = now - channel.start_time
            target = _interpolate(channel.points, channel.times, tau)
            channel.target = target
            for actuator_id, value in zip(channel.actuator_ids, target):
                self.data.ctrl[actuator_id] = value
            if tau >= channel.times[-1]:
                tracking_error = max(
                    abs(float(self.data.qpos[address]) - value)
                    for address, value in zip(channel.qpos_adr, target)
                )
                if (
                    tracking_error <= self.args.goal_tolerance
                    or tau >= channel.times[-1] + self.args.settle_timeout
                ):
                    channel.points = None
                    channel.start_time = None
                    channel.status = "success"
                    channel.done.set()

    def stop(self) -> None:
        self._running = False

    # ── action handlers ─────────────────────────────────────────────────
    def _make_arm_goal(self, side: str):
        channel = self._channels[side]

        def handle(goal_request) -> GoalResponse:
            trajectory = goal_request.trajectory
            if set(trajectory.joint_names) != set(channel.joint_names):
                return GoalResponse.REJECT
            points = list(trajectory.points)
            if not points:
                return GoalResponse.REJECT
            with self._lock:
                if channel.points is not None:
                    return GoalResponse.REJECT
                current = [
                    float(self.data.qpos[address]) for address in channel.qpos_adr
                ]
            first = _point_positions(
                points[0], trajectory.joint_names, channel.joint_names
            )
            if max(abs(a - b) for a, b in zip(first, current)) > (
                self.args.start_tolerance
            ):
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT

        return handle

    def _make_arm_execute(self, side: str):
        channel = self._channels[side]

        def execute(goal_handle):
            trajectory = goal_handle.request.trajectory
            points, times = _trajectory_points(trajectory, channel.joint_names)
            if not points:
                goal_handle.abort()
                return FollowJointTrajectory.Result()
            with self._lock:
                if channel.points is not None:
                    goal_handle.abort()
                    return FollowJointTrajectory.Result()
                channel.points = points
                channel.times = times
                channel.start_time = time.monotonic()
                channel.status = "running"
                channel.error = ""
                channel.done.clear()
            deadline = time.monotonic() + times[-1] + ACTION_TIMEOUT_MARGIN
            try:
                while time.monotonic() < deadline:
                    if goal_handle.is_cancel_requested:
                        with self._lock:
                            channel.points = None
                            channel.start_time = None
                            channel.status = "cancel"
                            channel.done.set()
                        goal_handle.canceled()
                        return FollowJointTrajectory.Result()
                    if channel.done.wait(timeout=0.01):
                        break
                with self._lock:
                    status = channel.status
                    error = channel.error
                if status == "success":
                    goal_handle.succeed()
                    return FollowJointTrajectory.Result()
                goal_handle.abort()
                result = FollowJointTrajectory.Result()
                result.error_string = error or f"{side} trajectory {status}"
                return result
            finally:
                with self._lock:
                    if channel.status == "running":
                        channel.points = None
                        channel.start_time = None
                        channel.status = "idle"
                    channel.done.set()

        return execute

    def _make_gripper_goal(self, side: str):
        gripper = self._grippers[side]

        def handle(goal_request) -> GoalResponse:
            position = float(goal_request.command.position)
            if not math.isfinite(position) or position < 0.0:
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT

        return handle

    def _make_gripper_execute(self, side: str):
        gripper = self._grippers[side]

        def execute(goal_handle):
            command = goal_handle.request.command
            target = min(float(command.position), gripper.opening_max)
            max_effort = float(command.max_effort)
            limit = gripper.default_force
            if math.isfinite(max_effort) and max_effort > 0.0:
                limit = min(max_effort, gripper.default_force)
            with self._lock:
                grip = self._grippers[side]
                grip.target = target
                self.data.ctrl[grip.actuator_id] = target
                self.model.actuator_forcerange[grip.actuator_id] = [-limit, limit]
            start = time.monotonic()
            stalled = False
            reached = False
            while time.monotonic() - start < 5.0:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return GripperCommand.Result()
                with self._lock:
                    opening = float(self.data.qpos[grip.qpos_adr])
                    effort = abs(float(self.data.actuator_force[grip.actuator_id]))
                if abs(opening - target) <= 0.002:
                    reached = True
                    break
                if effort >= 0.9 * limit:
                    stalled = True
                    break
                time.sleep(0.01)
            with self._lock:
                if target <= 0.05:
                    welded = self._activate_weld(side)
                else:
                    welded = self._deactivate_weld(side)
                opening = float(self.data.qpos[grip.qpos_adr])
                effort = abs(float(self.data.actuator_force[grip.actuator_id]))
            result = GripperCommand.Result()
            result.position = opening
            result.effort = effort
            result.stalled = bool(stalled and not reached)
            result.reached_goal = bool(reached)
            goal_handle.succeed()
            return result

        return execute

    # ── services ────────────────────────────────────────────────────────
    def _on_reset(self, _request, response):
        self._reset_state(initial=True)
        response.success = True
        response.message = "MuJoCo dual-arm state reset"
        self.get_logger().info(response.message)
        return response

    def _on_stop(self, _request, response):
        with self._lock:
            self._stopped = True
            for side in ARMS:
                channel = self._channels[side]
                channel.points = None
                channel.start_time = None
                channel.status = "stop"
                channel.done.set()
            for side in ARMS:
                channel = self._channels[side]
                for actuator_id, address in zip(
                    channel.actuator_ids, channel.qpos_adr
                ):
                    self.data.ctrl[actuator_id] = float(self.data.qpos[address])
        response.success = True
        response.message = "MuJoCo dual-arm stopped (hold current pose)"
        return response

    def _on_disable_pick(self, _request, response):
        with self._lock:
            for geom_id in self._pick_geoms:
                self.model.geom_contype[geom_id] = 0
                self.model.geom_conaffinity[geom_id] = 0
                self.model.geom_rgba[geom_id][3] = 0.15
            mujoco.mj_forward(self.model, self.data)
        response.success = True
        response.message = f"disabled {len(self._pick_geoms)} pick-post geoms"
        self.get_logger().info(response.message)
        return response

    def _set_place_enabled(self, enabled: bool) -> None:
        with self._lock:
            for geom_id in self._place_geoms:
                self.model.geom_contype[geom_id] = (
                    self._place_contype[geom_id] if enabled else 0
                )
                self.model.geom_conaffinity[geom_id] = (
                    self._place_conaffinity[geom_id] if enabled else 0
                )
                self.model.geom_rgba[geom_id][3] = 1.0 if enabled else 0.15
            mujoco.mj_forward(self.model, self.data)

    def _on_disable_place(self, _request, response):
        self._set_place_enabled(False)
        response.success = True
        response.message = f"disabled {len(self._place_geoms)} place-post geoms"
        self.get_logger().info(response.message)
        return response

    def _on_enable_place(self, _request, response):
        self._set_place_enabled(True)
        response.success = True
        response.message = f"enabled {len(self._place_geoms)} place-post geoms"
        self.get_logger().info(response.message)
        return response

    def _gripper_base_body(self, side: str) -> int:
        return mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_litegrip_base_link"
        )

    def _object_free_joint(self) -> int:
        if self._object_body_id < 0 or not self.result_model.object_body:
            return -1
        return mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            f"{self.result_model.object_body}_free",
        )

    def _hold_object(self) -> None:
        """运动学抓持：每个物理步把工件 qpos 对齐到夹爪基座 × 相对位姿。"""
        if (
            self._grasp_owner is None
            or self._grasp_relative is None
            or self._object_body_id < 0
        ):
            return
        gripper_body = self._gripper_base_body(self._grasp_owner)
        joint_id = self._object_free_joint()
        if gripper_body < 0 or joint_id < 0:
            return
        gripper_pos = tuple(float(value) for value in self.data.xpos[gripper_body])
        gripper_quat = tuple(float(value) for value in self.data.xquat[gripper_body])
        relative_position, relative_quaternion = self._grasp_relative
        offset = _quat_rotate(gripper_quat, relative_position)
        target_position = tuple(gripper_pos[i] + offset[i] for i in range(3))
        target_quaternion = _quat_mul(gripper_quat, relative_quaternion)
        address = int(self.model.jnt_qposadr[joint_id])
        self.data.qpos[address : address + 3] = target_position
        self.data.qpos[address + 3 : address + 7] = target_quaternion
        dof = int(self.model.jnt_dofadr[joint_id])
        self.data.qvel[dof : dof + 6] = 0.0

    def _deactivate_weld(self, side: str) -> bool:
        if self._grasp_owner == side:
            self._grasp_owner = None
            self._grasp_relative = None
        return True

    def _activate_weld(self, side: str) -> bool:
        if self._object_body_id < 0:
            return False
        gripper_body = self._gripper_base_body(side)
        joint_id = self._object_free_joint()
        if gripper_body < 0 or joint_id < 0:
            return False
        object_pos = tuple(float(value) for value in self.data.xpos[self._object_body_id])
        gripper_pos = tuple(float(value) for value in self.data.xpos[gripper_body])
        distance = math.dist(object_pos, gripper_pos)
        if distance > 0.25:
            return False
        object_quat = tuple(
            float(value) for value in self.data.xquat[self._object_body_id]
        )
        # 首次左爪抓取时用场景标称位姿，避免下探时工件倾斜被带进整条链。
        if (
            self._grasp_owner is None
            and side == "left"
            and self.result_model.object_initial_pose
        ):
            object_pos = tuple(
                float(value) for value in self.result_model.object_initial_pose
            )
            object_quat = (1.0, 0.0, 0.0, 0.0)
        gripper_quat = tuple(
            float(value) for value in self.data.xquat[gripper_body]
        )
        inverse = _quat_inverse(gripper_quat)
        delta = tuple(object_pos[i] - gripper_pos[i] for i in range(3))
        relative_position = _quat_rotate(inverse, delta)
        relative_quaternion = _quat_mul(inverse, object_quat)
        self._grasp_owner = side
        self._grasp_relative = (relative_position, relative_quaternion)
        self._hold_object()
        self.get_logger().info(
            f"grasp {side} active (object-gripper distance {distance:.3f} m)"
        )
        return True

    # ── publishing ──────────────────────────────────────────────────────
    def _publish(self) -> None:
        with self._lock:
            if not rclpy.ok():
                return
            stamp = self.get_clock().now().to_msg()
            state = JointState()
            state.header.stamp = stamp
            state.name = list(self.result_model.joint_names)
            state.position = []
            state.velocity = []
            for side in ARMS:
                channel = self._channels[side]
                for address in channel.qpos_adr:
                    state.position.append(float(self.data.qpos[address]))
                for address in channel.qvel_adr:
                    state.velocity.append(float(self.data.qvel[address]))
                gripper = self._grippers[side]
                state.position.append(float(self.data.qpos[gripper.qpos_adr]))
                state.velocity.append(
                    float(
                        self.data.qvel[
                            int(
                                self.model.jnt_dofadr[
                                    mujoco.mj_name2id(
                                        self.model,
                                        mujoco.mjtObj.mjOBJ_JOINT,
                                        gripper.joint_name,
                                    )
                                ]
                            )
                        ]
                    )
                )
            self._joint_pub.publish(state)

            if self._object_body_id >= 0:
                pose = PoseStamped()
                pose.header.stamp = stamp
                pose.header.frame_id = "world"
                xpos = self.data.xpos[self._object_body_id]
                xquat = self.data.xquat[self._object_body_id]
                pose.pose.position.x = float(xpos[0])
                pose.pose.position.y = float(xpos[1])
                pose.pose.position.z = float(xpos[2])
                pose.pose.orientation.x = float(xquat[1])
                pose.pose.orientation.y = float(xquat[2])
                pose.pose.orientation.z = float(xquat[3])
                pose.pose.orientation.w = float(xquat[0])
                self._object_pub.publish(pose)

            status = String()
            status.data = json.dumps(self._grasp_status(), ensure_ascii=False)
            self._grasp_pub.publish(status)

    def _grasp_contacts(self) -> dict[str, int]:
        contacts = {"left": 0, "right": 0}
        if self._object_body_id < 0:
            return contacts
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            body1 = int(self.model.geom_bodyid[contact.geom1])
            body2 = int(self.model.geom_bodyid[contact.geom2])
            if body1 == self._object_body_id:
                other = body2
            elif body2 == self._object_body_id:
                other = body1
            else:
                continue
            if other not in self._finger_bodies:
                continue
            name = mujoco.mj_id2name(
                self.model, mujoco.mjtObj.mjOBJ_BODY, other
            ) or ""
            if name.startswith("left_"):
                contacts["left"] += 1
            elif name.startswith("right_"):
                contacts["right"] += 1
        return contacts

    def _grasp_status(self) -> dict:
        contacts = self._grasp_contacts()
        efforts = {}
        openings = {}
        for side in ARMS:
            gripper = self._grippers[side]
            efforts[side] = round(
                abs(float(self.data.actuator_force[gripper.actuator_id])), 4
            )
            openings[side] = round(float(self.data.qpos[gripper.qpos_adr]), 5)
        return {
            "contacts": contacts,
            "efforts_n": efforts,
            "openings_m": openings,
            "welded": {side: self._grasp_owner == side for side in ARMS},
            "stopped": self._stopped,
        }


def _seconds(duration) -> float:
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def _quat_mul(a, b):
    """Hamilton product, MuJoCo wxyz order."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _quat_inverse(q):
    w, x, y, z = q
    norm = w * w + x * x + y * y + z * z
    return (w / norm, -x / norm, -y / norm, -z / norm)


def _quat_rotate(q, vector):
    w, x, y, z = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _point_positions(
    point,
    source_names: Sequence[str],
    target_names: Sequence[str],
) -> list[float]:
    indices = [list(source_names).index(name) for name in target_names]
    return [float(point.positions[index]) for index in indices]


def _trajectory_points(
    trajectory, joint_names: Sequence[str]
) -> tuple[list[tuple[float, list[float]]], list[float]]:
    indices = [list(trajectory.joint_names).index(name) for name in joint_names]
    points = []
    times = []
    last_time = -1.0
    for point in trajectory.points:
        if len(point.positions) != len(trajectory.joint_names):
            continue
        stamp = _seconds(point.time_from_start)
        if stamp < 0.0 or stamp < last_time:
            return [], []
        last_time = stamp
        positions = [float(point.positions[index]) for index in indices]
        points.append((stamp, positions))
        times.append(stamp)
    if not points:
        return [], []
    if times[0] > 0.0:
        times.insert(0, 0.0)
        points.insert(0, (0.0, points[0][1]))
    return points, times


def _interpolate(
    points: Sequence[tuple[float, list[float]]],
    times: Sequence[float],
    tau: float,
) -> list[float]:
    if tau <= times[0]:
        return list(points[0][1])
    if tau >= times[-1]:
        return list(points[-1][1])
    index = bisect.bisect_left(times, tau)
    if index <= 0:
        return list(points[0][1])
    t0, p0 = points[index - 1]
    t1, p1 = points[index]
    span = t1 - t0
    alpha = 1.0 if span <= 0.0 else (tau - t0) / span
    return [a + alpha * (b - a) for a, b in zip(p0, p1)]


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-urdf", default="")
    parser.add_argument("--source-srdf", default="")
    parser.add_argument("--mounts", default="")
    parser.add_argument("--scene-config", default="")
    parser.add_argument("--scene", default="handover_static")
    parser.add_argument("--initial-positions", default="")
    parser.add_argument("--publish-rate", type=float, default=100.0)
    parser.add_argument("--start-tolerance", type=float, default=DEFAULT_INITIAL_TOLERANCE)
    parser.add_argument("--goal-tolerance", type=float, default=0.01)
    parser.add_argument("--settle-timeout", type=float, default=2.0)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument(
        "--joint-state-topic", default="/joint_states"
    )
    parser.add_argument(
        "--object-state-topic", default="/litearm_dual_arm_mujoco/object_state"
    )
    parser.add_argument(
        "--grasp-status-topic", default="/litearm_dual_arm_mujoco/grasp_status"
    )
    parser.add_argument(
        "--reset-service", default="/litearm_dual_arm_mujoco/reset"
    )
    parser.add_argument(
        "--stop-service", default="/litearm_dual_arm_mujoco/stop"
    )
    parser.add_argument(
        "--disable-pick-service",
        default="/litearm_dual_arm_mujoco/disable_pick_fixture",
    )
    parser.add_argument(
        "--disable-place-service",
        default="/litearm_dual_arm_mujoco/disable_place_fixture",
    )
    parser.add_argument(
        "--enable-place-service",
        default="/litearm_dual_arm_mujoco/enable_place_fixture",
    )
    parser.add_argument(
        "--left-arm-action",
        default="/left_arm_controller/follow_joint_trajectory",
    )
    parser.add_argument(
        "--right-arm-action",
        default="/right_arm_controller/follow_joint_trajectory",
    )
    parser.add_argument(
        "--left-gripper-action",
        default="/left_gripper_controller/gripper_cmd",
    )
    parser.add_argument(
        "--right-gripper-action",
        default="/right_gripper_controller/gripper_cmd",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(remove_ros_args(argv or sys.argv)[1:])
    if args.publish_rate <= 0.0:
        print("publish-rate must be positive", file=sys.stderr)
        return 2
    rclpy.init()
    node = None
    executor = None
    try:
        node = DualArmMujoco(args)

        def _stop(_signum, _frame):
            node.stop()

        signal.signal(signal.SIGINT, _stop)
        signal.signal(signal.SIGTERM, _stop)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        if args.viewer:
            import mujoco.viewer

            with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
                node.attach_viewer(viewer)
                node.run_physics()
        else:
            node.run_physics()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        print(f"dual_arm_mujoco: {error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.stop()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
