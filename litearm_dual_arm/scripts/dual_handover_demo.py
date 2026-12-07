#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""dual_handover_demo.py — 双臂夹爪交接 + 180° 重定向任务。

流程（variant=regrasp）：

    左臂从 +Y 侧抓长条工件 → 抬到交接位
      → 右臂从下方抓工件重心（左臂仍夹持）
      → Planning Scene 附着权从左转到右
      → 左臂张开并撤退
      → 右臂绕世界 Z 转 180°
      → 右臂放到 x=0.40 的放置立柱 → 张开 → 工件回到 world

MoveIt 负责 IK/避碰/轨迹复检；MuJoCo 节点负责物理执行和夹爪。
Planning Scene 里同步维护 ``AttachedCollisionObject``：world → attached left
→ attached right → world。

    ros2 run litearm_dual_arm dual_handover_demo.py --plan-only
    ros2 run litearm_dual_arm dual_handover_demo.py
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Mapping, Sequence

import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningScene,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetMotionPlan,
    GetPlanningScene,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dual_arm_scene import OBJECT_PREFIX, build_scene_message, load_scene
from dual_arm_task_client import _duration_seconds, _wait_future, write_json

ARMS = ("left", "right")
ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 8))
ALL_JOINTS = tuple(
    [f"left_{name}" for name in ARM_JOINTS]
    + ["left_gripper_opening_joint"]
    + [f"right_{name}" for name in ARM_JOINTS]
    + ["right_gripper_opening_joint"]
)
GROUP_JOINTS = {
    "left_arm": tuple(f"left_{name}" for name in ARM_JOINTS),
    "right_arm": tuple(f"right_{name}" for name in ARM_JOINTS),
}
PLANNERS = ("RRTConnectkConfigDefault", "RRTstar", "PRM")
TOUCH_LINKS = {
    "left": [
        "left_gripper_tcp_link",
        "left_litegrip_base_link",
        "left_litegrip_gripper_slider_link1",
        "left_litegrip_gripper_slider_link2",
        "left_ee_link",
        "left_joint7",
    ],
    "right": [
        "right_gripper_tcp_link",
        "right_litegrip_base_link",
        "right_litegrip_gripper_slider_link1",
        "right_litegrip_gripper_slider_link2",
        "right_ee_link",
        "right_joint7",
    ],
}


# ── quaternion / pose helpers ────────────────────────────────────────────
def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _quat_inverse(q):
    x, y, z, w = q
    norm = x * x + y * y + z * z + w * w
    if norm <= 0.0:
        raise ValueError("zero quaternion")
    return (-x / norm, -y / norm, -z / norm, w / norm)


def _rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _pose_tuple(pose_msg) -> tuple:
    p = pose_msg.position
    q = pose_msg.orientation
    return ((float(p.x), float(p.y), float(p.z)), (float(q.x), float(q.y), float(q.z), float(q.w)))


def _pose_msg(pose_tuple) -> Pose:
    position, orientation = pose_tuple
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = orientation
    return pose


def _relative_pose(parent: tuple, child: tuple) -> tuple:
    parent_p, parent_q = parent
    child_p, child_q = child
    inverse = _quat_inverse(parent_q)
    delta = (
        child_p[0] - parent_p[0],
        child_p[1] - parent_p[1],
        child_p[2] - parent_p[2],
    )
    rotated = _rotate(inverse, delta)
    return rotated, _quat_mul(inverse, child_q)


def _position_error(a: tuple, b: tuple) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a[0], b[0])))


def _orientation_error(a: tuple, b: tuple) -> float:
    dot = abs(sum(x * y for x, y in zip(a[1], b[1])))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def _yaw(q: tuple) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _yaw_error(a: tuple, b: tuple) -> float:
    difference = (_yaw(a[1]) - _yaw(b[1]) + math.pi) % (2.0 * math.pi) - math.pi
    return abs(difference)


def _load_yaml(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def _parse_pose(entry: Mapping, field: str) -> tuple:
    xyz = entry.get("xyz")
    xyzw = entry.get("xyzw")
    if not isinstance(xyz, list) or len(xyz) != 3:
        raise ValueError(f"{field}.xyz must be 3 numbers")
    if not isinstance(xyzw, list) or len(xyzw) != 4:
        raise ValueError(f"{field}.xyzw must be 4 numbers")
    xyz = tuple(float(value) for value in xyz)
    xyzw = tuple(float(value) for value in xyzw)
    if not all(math.isfinite(value) for value in xyz + xyzw):
        raise ValueError(f"{field} contains a non-finite value")
    norm = math.sqrt(sum(value * value for value in xyzw))
    if norm <= 0.0:
        raise ValueError(f"{field}.xyzw must be non-zero")
    xyzw = tuple(value / norm for value in xyzw)
    return xyz, xyzw


def load_config(path: str) -> dict:
    config = _load_yaml(path)
    if not isinstance(config, dict):
        raise ValueError("handover config must be a mapping")
    if str(config.get("frame", "world")) != "world":
        raise ValueError("handover currently supports frame: world only")
    object_name = str(config.get("object", "")).strip()
    if not object_name:
        raise ValueError("handover config needs object")
    gripper = config.get("gripper") or {}
    open_m = float(gripper.get("open_m", 0.06))
    close_m = float(gripper.get("close_m", 0.028))
    if not (0.0 <= close_m < open_m):
        raise ValueError("gripper.close_m must be in [0, open_m)")
    poses = config.get("poses") or {}
    parsed_poses = {}
    for key in (
        "left_pre_pick",
        "left_pick",
        "left_handover",
        "right_pre_handover",
        "right_handover",
        "right_regrasp_180",
        "right_pre_place",
        "right_place",
    ):
        if key not in poses:
            raise ValueError(f"poses.{key} is required")
        parsed_poses[key] = _parse_pose(poses[key], f"poses.{key}")
    for key in ("left_retreat_joints", "right_retreat_joints"):
        values = poses.get(key)
        if not isinstance(values, list) or len(values) != 7:
            raise ValueError(f"poses.{key} must have 7 values")
        parsed_poses[key] = [float(value) for value in values]
    motion = config.get("motion") or {}
    validation = config.get("validation") or {}
    return {
        "frame": "world",
        "scene": str(config.get("scene", "handover_static")),
        "object": object_name,
        "object_id": OBJECT_PREFIX + object_name,
        "variant": str(config.get("variant", "regrasp")),
        "rotation_deg": float(config.get("rotation_deg", 180.0)),
        "gripper": {
            "open_m": open_m,
            "close_m": close_m,
            "effort_n": float(gripper.get("effort_n", 10.0)),
            "close_time_s": float(gripper.get("close_time_s", 2.0)),
        },
        "poses": parsed_poses,
        "motion": {
            "planning_time_s": float(motion.get("planning_time_s", 10.0)),
            "velocity_scaling": float(motion.get("velocity_scaling", 0.10)),
            "acceleration_scaling": float(motion.get("acceleration_scaling", 0.10)),
            "cartesian_step_m": float(motion.get("cartesian_step_m", 0.0025)),
            "samples": int(motion.get("samples", 25)),
            "goal_tolerance_rad": float(motion.get("goal_tolerance_rad", 0.02)),
            "execute_timeout_s": float(motion.get("execute_timeout_s", 30.0)),
        },
        "validation": {
            "position_tolerance_m": float(validation.get("position_tolerance_m", 0.01)),
            "orientation_tolerance_rad": float(
                validation.get("orientation_tolerance_rad", 0.12)
            ),
            "yaw_tolerance_deg": float(validation.get("yaw_tolerance_deg", 12.0)),
            "drop_height_m": float(validation.get("drop_height_m", 0.08)),
            "min_gripper_contacts": int(validation.get("min_gripper_contacts", 1)),
        },
    }


class HandoverClient(Node):
    def __init__(self, name: str = "litearm_dual_handover") -> None:
        super().__init__(name)
        self.config: dict = {}
        self._positions: dict[str, float] = {}
        self._object_pose: tuple | None = None
        self._object_stamp = 0.0
        self._grasp_status: dict = {}
        self.min_object_z = float("inf")
        self.create_subscription(JointState, "/joint_states", self._on_state, 20)
        self.create_subscription(
            PoseStamped,
            "/litearm_dual_arm_mujoco/object_state",
            self._on_object,
            10,
        )
        self.create_subscription(
            String,
            "/litearm_dual_arm_mujoco/grasp_status",
            self._on_grasp,
            10,
        )
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.validity_client = self.create_client(GetStateValidity, "/check_state_validity")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )
        self.scene_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )
        self.reset_client = self.create_client(
            Trigger, "/litearm_dual_arm_mujoco/reset"
        )
        self.stop_client = self.create_client(
            Trigger, "/litearm_dual_arm_mujoco/stop"
        )
        self.disable_pick_client = self.create_client(
            Trigger, "/litearm_dual_arm_mujoco/disable_pick_fixture"
        )
        self.disable_place_client = self.create_client(
            Trigger, "/litearm_dual_arm_mujoco/disable_place_fixture"
        )
        self.enable_place_client = self.create_client(
            Trigger, "/litearm_dual_arm_mujoco/enable_place_fixture"
        )
        self.arm_actions = {
            "left": ActionClient(
                self, FollowJointTrajectory, "/left_arm_controller/follow_joint_trajectory"
            ),
            "right": ActionClient(
                self, FollowJointTrajectory, "/right_arm_controller/follow_joint_trajectory"
            ),
        }
        self.gripper_actions = {
            "left": ActionClient(
                self, GripperCommand, "/left_gripper_controller/gripper_cmd"
            ),
            "right": ActionClient(
                self, GripperCommand, "/right_gripper_controller/gripper_cmd"
            ),
        }

    # ── subscriptions ───────────────────────────────────────────────────
    def _on_state(self, message: JointState) -> None:
        values = {
            name: float(position)
            for name, position in zip(message.name, message.position)
            if name in ALL_JOINTS
        }
        if set(values) == set(ALL_JOINTS) and all(
            math.isfinite(value) for value in values.values()
        ):
            self._positions = values

    def _on_object(self, message: PoseStamped) -> None:
        pose = _pose_tuple(message.pose)
        self._object_pose = pose
        self._object_stamp = time.monotonic()
        self.min_object_z = min(self.min_object_z, pose[0][2])

    def _on_grasp(self, message) -> None:
        try:
            self._grasp_status = json.loads(message.data)
        except json.JSONDecodeError:
            pass

    # ── readiness / state ───────────────────────────────────────────────
    def wait_until_ready(self, timeout: float = 60.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            services = [
                self.plan_client,
                self.validity_client,
                self.ik_client,
                self.fk_client,
                self.cartesian_client,
                self.scene_client,
                self.get_scene_client,
                self.disable_pick_client,
                self.disable_place_client,
                self.enable_place_client,
            ]
            if not all(client.service_is_ready() for client in services):
                continue
            if not all(action.server_is_ready() for action in self.arm_actions.values()):
                continue
            if not all(
                action.server_is_ready() for action in self.gripper_actions.values()
            ):
                continue
            if set(self._positions) != set(ALL_JOINTS):
                continue
            if self._object_pose is None:
                continue
            return
        raise TimeoutError(
            "handover stack not ready: "
            f"services={[c.service_is_ready() for c in (self.plan_client, self.validity_client, self.ik_client, self.fk_client, self.cartesian_client, self.scene_client, self.get_scene_client)]}, "
            f"actions={[a.server_is_ready() for a in self.arm_actions.values()]}/"
            f"{[a.server_is_ready() for a in self.gripper_actions.values()]}, "
            f"joints={len(self._positions)}"
        )

    def positions(self) -> dict[str, float]:
        if set(self._positions) != set(ALL_JOINTS):
            raise RuntimeError("joint state is incomplete")
        return dict(self._positions)

    def _full_state(self, overrides: Mapping[str, float] | None = None) -> RobotState:
        current = self.positions()
        overrides = overrides or {}
        state = RobotState()
        state.is_diff = False
        state.joint_state.name = list(ALL_JOINTS)
        state.joint_state.position = [
            float(overrides.get(joint, current[joint])) for joint in ALL_JOINTS
        ]
        return state

    def object_pose(self, max_age: float = 1.0) -> tuple:
        deadline = time.monotonic() + max_age
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self._object_pose is not None and (
                time.monotonic() - self._object_stamp <= max_age
            ):
                return self._object_pose
        raise TimeoutError("object pose is stale")

    def grasp_status(self) -> dict:
        rclpy.spin_once(self, timeout_sec=0.02)
        return dict(self._grasp_status)

    # ── scene / attach ──────────────────────────────────────────────────
    def reset(self) -> bool:
        if not self.reset_client.service_is_ready():
            return False
        response = _wait_future(
            self,
            self.reset_client.call_async(Trigger.Request()),
            5.0,
            "mujoco reset",
        )
        return bool(response.success)

    def apply_scene(self, scene_config: str, scene_name: str) -> int:
        objects, colors = load_scene(scene_config, scene_name, "world")
        message = build_scene_message(objects, colors)
        response = _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=message)),
            10.0,
            "apply scene",
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected the handover scene")
        return len(objects)

    def disable_pick_fixture(self) -> None:
        if not self.disable_pick_client.service_is_ready():
            raise RuntimeError("disable_pick_fixture service is not available")
        response = _wait_future(
            self,
            self.disable_pick_client.call_async(Trigger.Request()),
            5.0,
            "disable pick fixture",
        )
        if not response.success:
            raise RuntimeError(response.message or "failed to disable pick fixture")

    def remove_world_objects(self, object_ids: Sequence[str]) -> None:
        scene = PlanningScene()
        scene.is_diff = True
        for object_id in object_ids:
            obj = CollisionObject()
            obj.id = object_id
            obj.operation = CollisionObject.REMOVE
            scene.world.collision_objects.append(obj)
        response = _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            "remove pick fixture",
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected pick-fixture removal")

    def _set_place_fixture(self, client, label: str) -> None:
        if not client.service_is_ready():
            raise RuntimeError(f"{label} service is not available")
        response = _wait_future(
            self, client.call_async(Trigger.Request()), 5.0, label
        )
        if not response.success:
            raise RuntimeError(response.message or label)

    def disable_place_fixture(self) -> None:
        self._set_place_fixture(
            self.disable_place_client, "disable place fixture"
        )

    def enable_place_fixture(self) -> None:
        self._set_place_fixture(self.enable_place_client, "enable place fixture")

    def add_world_objects(self, objects) -> None:
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = list(objects)
        response = _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            "add world objects",
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected world object insertion")

    def _box_primitive(self, dimensions: Sequence[float]) -> SolidPrimitive:
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in dimensions]
        return primitive

    def attach_object(
        self,
        link_name: str,
        object_id: str,
        dimensions: Sequence[float],
        pose_world: tuple,
        touch_links: Sequence[str],
    ) -> None:
        tcp_pose = self.compute_fk(
            link_name, self.positions()
        )[link_name]
        relative = _relative_pose(tcp_pose, pose_world)
        attached = AttachedCollisionObject()
        attached.link_name = link_name
        attached.object.id = object_id
        attached.object.header.frame_id = link_name
        attached.object.operation = CollisionObject.ADD
        attached.object.primitives = [self._box_primitive(dimensions)]
        attached.object.primitive_poses = [_pose_msg(relative)]
        attached.touch_links = list(touch_links)
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        response = _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            f"attach {object_id}",
        )
        if not response.success:
            raise RuntimeError(f"MoveIt rejected attach {object_id}")

    def detach_object(self, link_name: str, object_id: str) -> None:
        attached = AttachedCollisionObject()
        attached.link_name = link_name
        attached.object.id = object_id
        attached.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        response = _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            f"detach {object_id}",
        )
        if not response.success:
            raise RuntimeError(f"MoveIt rejected detach {object_id}")

    def transfer_object(
        self,
        left_link: str,
        right_link: str,
        object_id: str,
        dimensions: Sequence[float],
        pose_world: tuple,
        right_touch: Sequence[str],
    ) -> dict:
        right_tcp = self.compute_fk(right_link, self.positions())[right_link]
        try:
            relative = _relative_pose(right_tcp, pose_world)
            remove = AttachedCollisionObject()
            remove.link_name = left_link
            remove.object.id = object_id
            remove.object.operation = CollisionObject.REMOVE
            add = AttachedCollisionObject()
            add.link_name = right_link
            add.object.id = object_id
            add.object.header.frame_id = right_link
            add.object.operation = CollisionObject.ADD
            add.object.primitives = [self._box_primitive(dimensions)]
            add.object.primitive_poses = [_pose_msg(relative)]
            add.touch_links = list(right_touch)
            scene = PlanningScene()
            scene.is_diff = True
            scene.robot_state.is_diff = True
            scene.robot_state.attached_collision_objects = [remove, add]
            response = _wait_future(
                self,
                self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
                10.0,
                "transfer object",
            )
            if response.success:
                return {"mode": "single_diff", "success": True}
        except Exception:
            pass
        # 退化：先退回 world，再挂到右臂，最后移除 world 对象。
        self.detach_object(left_link, object_id)
        world_object = CollisionObject()
        world_object.id = object_id
        world_object.header.frame_id = "world"
        world_object.operation = CollisionObject.ADD
        world_object.primitives = [self._box_primitive(dimensions)]
        world_object.primitive_poses = [_pose_msg(pose_world)]
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [world_object]
        _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            "transfer world fallback",
        )
        self.attach_object(right_link, object_id, dimensions, pose_world, right_touch)
        world_remove = CollisionObject()
        world_remove.id = object_id
        world_remove.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [world_remove]
        _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            "transfer world cleanup",
        )
        return {"mode": "world_bridge", "success": True}

    def release_object(
        self,
        link_name: str,
        object_id: str,
        dimensions: Sequence[float],
        pose_world: tuple,
    ) -> None:
        remove = AttachedCollisionObject()
        remove.link_name = link_name
        remove.object.id = object_id
        remove.object.operation = CollisionObject.REMOVE
        world_object = CollisionObject()
        world_object.id = object_id
        world_object.header.frame_id = "world"
        world_object.operation = CollisionObject.ADD
        world_object.primitives = [self._box_primitive(dimensions)]
        world_object.primitive_poses = [_pose_msg(pose_world)]
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [remove]
        scene.world.collision_objects = [world_object]
        response = _wait_future(
            self,
            self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),
            10.0,
            "release object",
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected release object")

    def scene_objects(self) -> dict:
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )
        response = _wait_future(
            self,
            self.get_scene_client.call_async(request),
            5.0,
            "get planning scene",
        )
        attached = {
            obj.object.id: obj.link_name
            for obj in response.scene.robot_state.attached_collision_objects
        }
        world = {obj.id for obj in response.scene.world.collision_objects}
        return {"attached": attached, "world": world}

    # ── IK / FK / planning ──────────────────────────────────────────────
    def compute_fk(self, link_name: str, positions: Mapping[str, float]) -> dict:
        state = self._full_state(positions)
        request = GetPositionFK.Request()
        request.header.frame_id = "world"
        request.fk_link_names = [link_name]
        request.robot_state = state
        response = _wait_future(
            self, self.fk_client.call_async(request), 5.0, f"FK {link_name}"
        )
        if response.error_code.val != 1 or not response.pose_stamped:
            raise RuntimeError(f"FK failed for {link_name}: {response.error_code.val}")
        return {link_name: _pose_tuple(response.pose_stamped[0].pose)}

    def _state_valid(self, overrides: Mapping[str, float]) -> tuple[bool, list[str]]:
        request = GetStateValidity.Request()
        request.group_name = "both_arms"
        request.robot_state = self._full_state(overrides)
        response = _wait_future(
            self,
            self.validity_client.call_async(request),
            5.0,
            "check IK state",
        )
        contacts = sorted(
            {
                f"{contact.contact_body_1}<>{contact.contact_body_2}"
                for contact in response.contacts
            }
        )
        return bool(response.valid), contacts

    def _ik_seeds(self) -> list[dict[str, float]]:
        current = self.positions()
        seeds = [dict(current)]
        seeds.append({joint: 0.0 for joint in ALL_JOINTS})
        ready = dict(current)
        for side in ARMS:
            ready[f"{side}_joint4"] = -1.5708
        seeds.append(ready)
        left_carry = [
            -2.219804, -0.856911, -1.169210, -1.766180, 0.189417, 1.286225, 0.952704
        ]
        right_carry = [
            -1.949808, 0.652561, 1.334325, -1.200931, -2.363724, -0.770738, -1.353617
        ]
        for values in (left_carry, right_carry):
            seed = dict(current)
            seed.update(
                {f"left_{name}": float(v) for name, v in zip(ARM_JOINTS, values)}
            )
            seed.update(
                {f"right_{name}": float(v) for name, v in zip(ARM_JOINTS, values)}
            )
            seeds.append(seed)
        return seeds

    def compute_ik(self, group: str, pose: tuple) -> dict:
        errors = []
        for index, seed in enumerate(self._ik_seeds()):
            request = GetPositionIK.Request()
            request.ik_request.group_name = group
            request.ik_request.robot_state = self._full_state(seed)
            request.ik_request.avoid_collisions = False
            request.ik_request.timeout.sec = 1
            target = PoseStamped()
            target.header.frame_id = "world"
            target.pose = _pose_msg(pose)
            request.ik_request.pose_stamped = target
            response = _wait_future(
                self, self.ik_client.call_async(request), 5.0, f"{group} IK"
            )
            if response.error_code.val != 1:
                errors.append({"seed": index, "error_code": int(response.error_code.val)})
                continue
            values = dict(
                zip(
                    response.solution.joint_state.name,
                    response.solution.joint_state.position,
                )
            )
            solution = {
                joint: float(values[joint]) for joint in GROUP_JOINTS[group]
            }
            valid, contacts = self._state_valid(solution)
            if valid:
                self.get_logger().info(f"{group} IK seed {index} is collision-free")
                return solution
            errors.append({"seed": index, "contacts": contacts})
        raise RuntimeError(f"{group} IK found no collision-free solution: {errors}")

    def plan_joint(self, group: str, target: Mapping[str, float]):
        errors = []
        for planner_id in PLANNERS:
            request = MotionPlanRequest()
            request.group_name = group
            request.planner_id = planner_id
            request.num_planning_attempts = 5
            request.allowed_planning_time = self.config["motion"]["planning_time_s"]
            request.max_velocity_scaling_factor = self.config["motion"]["velocity_scaling"]
            request.max_acceleration_scaling_factor = self.config["motion"][
                "acceleration_scaling"
            ]
            request.start_state = self._full_state()
            constraints = Constraints()
            for joint in GROUP_JOINTS[group]:
                constraints.joint_constraints.append(
                    JointConstraint(
                        joint_name=joint,
                        position=float(target[joint]),
                        tolerance_above=self.config["motion"]["goal_tolerance_rad"],
                        tolerance_below=self.config["motion"]["goal_tolerance_rad"],
                        weight=1.0,
                    )
                )
            request.goal_constraints = [constraints]
            response = _wait_future(
                self,
                self.plan_client.call_async(
                    GetMotionPlan.Request(motion_plan_request=request)
                ),
                self.config["motion"]["planning_time_s"] + 20.0,
                f"plan {group} with {planner_id}",
            )
            result = response.motion_plan_response
            trajectory = result.trajectory.joint_trajectory
            if result.error_code.val == 1 and trajectory.points:
                return trajectory, {
                    "success": True,
                    "planner_id": planner_id,
                    "trajectory_points": len(trajectory.points),
                    "planning_time_s": round(float(result.planning_time), 6),
                    "errors": errors,
                }
            errors.append({"planner_id": planner_id, "error_code": int(result.error_code.val)})
        return None, {"success": False, "errors": errors}

    def cartesian_path(self, group: str, link_name: str, pose: tuple):
        request = GetCartesianPath.Request()
        request.header.frame_id = "world"
        request.start_state = self._full_state()
        request.group_name = group
        request.link_name = link_name
        request.max_step = self.config["motion"]["cartesian_step_m"]
        request.jump_threshold = 5.0
        request.revolute_jump_threshold = 0.50
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = self.config["motion"]["velocity_scaling"]
        request.max_acceleration_scaling_factor = self.config["motion"][
            "acceleration_scaling"
        ]
        request.waypoints = [_pose_msg(pose)]
        response = _wait_future(
            self,
            self.cartesian_client.call_async(request),
            30.0,
            f"{group} Cartesian path",
        )
        if response.error_code.val != 1 or response.fraction < 0.999:
            raise RuntimeError(
                f"{group} Cartesian path failed: code={response.error_code.val} "
                f"fraction={response.fraction:.3f}"
            )
        return response.solution.joint_trajectory, {
            "fraction": round(float(response.fraction), 6),
            "points": len(response.solution.joint_trajectory.points),
        }

    def validate_trajectory(self, trajectory, samples: int = 25) -> dict:
        points = trajectory.points
        names = list(trajectory.joint_names)
        count = max(2, int(samples))
        indices = sorted(
            {
                int(round(index * (len(points) - 1) / (count - 1)))
                for index in range(count)
            }
        )
        invalid = []
        contacts = set()
        for index in indices:
            overrides = dict(zip(names, points[index].positions))
            request = GetStateValidity.Request()
            request.group_name = "both_arms"
            request.robot_state = self._full_state(overrides)
            response = _wait_future(
                self,
                self.validity_client.call_async(request),
                5.0,
                "check state",
            )
            if not response.valid:
                invalid.append(index)
            for contact in response.contacts:
                contacts.add(f"{contact.contact_body_1}<>{contact.contact_body_2}")
        return {
            "checked": len(indices),
            "valid": len(indices) - len(invalid),
            "invalid_indices": invalid,
            "contacts": sorted(contacts),
        }

    # ── execution ───────────────────────────────────────────────────────
    def execute_arm(self, side: str, trajectory, timeout: float = 30.0) -> dict:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        future = self.arm_actions[side].send_goal_async(goal)
        _wait_future(self, future, 10.0, f"{side} goal")
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f"{side} goal rejected")
        result_future = handle.get_result_async()
        duration = _duration_seconds(trajectory.points[-1].time_from_start)
        _wait_future(
            self,
            result_future,
            duration + timeout,
            f"{side} execution",
        )
        wrapped = result_future.result()
        code = int(wrapped.result.error_code) if wrapped is not None else None
        status = int(wrapped.status) if wrapped is not None else None
        time.sleep(0.2)
        rclpy.spin_once(self, timeout_sec=0.05)
        final = self.positions()
        names = list(trajectory.joint_names)
        last = trajectory.points[-1]
        error = max(
            abs(final[joint] - float(last.positions[names.index(joint)]))
            for joint in names
        )
        return {
            "error_code": code,
            "status": status,
            "final_error_rad": round(error, 6),
            "success": status == 4 and code == 0,
        }

    def gripper(self, side: str, position: float, effort: float) -> dict:
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(effort)
        future = self.gripper_actions[side].send_goal_async(goal)
        _wait_future(self, future, 10.0, f"{side} gripper goal")
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f"{side} gripper goal rejected")
        result_future = handle.get_result_async()
        _wait_future(self, result_future, 10.0, f"{side} gripper")
        wrapped = result_future.result()
        result = wrapped.result if wrapped is not None else None
        return {
            "position": round(float(result.position), 6) if result else None,
            "effort": round(float(result.effort), 6) if result else None,
            "stalled": bool(result.stalled) if result else None,
            "reached_goal": bool(result.reached_goal) if result else None,
        }


class HandoverDemo:
    def __init__(self, args, client: HandoverClient, config: dict) -> None:
        self.args = args
        self.client = client
        self.config = config
        self.client.config = config
        self.stages: list[dict] = []

    def _stage(
        self,
        name: str,
        group: str,
        mode: str,
        pose_key: str | None = None,
        joint_target: Sequence[float] | None = None,
    ) -> dict:
        result = {"name": name, "group": group, "mode": mode, "success": False}
        self.client.get_logger().info(f"stage {name}: start ({mode})")
        if mode in ("joint", "cartesian"):
            if pose_key is not None:
                pose = self.config["poses"][pose_key]
                if mode == "joint":
                    target = self.client.compute_ik(group, pose)
                else:
                    link = "left_gripper_tcp_link" if group == "left_arm" else "right_gripper_tcp_link"
                    trajectory, cartesian = self.client.cartesian_path(group, link, pose)
                    result["planning"] = cartesian
                    target = None
            else:
                names = GROUP_JOINTS[group]
                target = {joint: float(value) for joint, value in zip(names, joint_target)}
            if mode == "joint":
                trajectory, planning = self.client.plan_joint(group, target)
                result["planning"] = planning
                if trajectory is None:
                    self.client.get_logger().error(f"stage {name}: planning failed")
                    return result
            validation = self.client.validate_trajectory(
                trajectory, samples=self.config["motion"]["samples"]
            )
            result["validation"] = validation
            if validation["invalid_indices"] or validation["contacts"]:
                self.client.get_logger().error(
                    f"stage {name}: validation failed "
                    f"invalid={validation['invalid_indices']} "
                    f"contacts={validation['contacts']}"
                )
                return result
            if not self.args.plan_only:
                result["execution"] = self.client.execute_arm(
                    "left" if group == "left_arm" else "right",
                    trajectory,
                    timeout=self.config["motion"]["execute_timeout_s"],
                )
                if not result["execution"]["success"]:
                    self.client.get_logger().error(
                        f"stage {name}: execution failed {result['execution']}"
                    )
                    return result
            result["success"] = True
            try:
                object_pose = self.client.object_pose()
                result["object_pose_after"] = {
                    "position": list(object_pose[0]),
                    "xyzw": list(object_pose[1]),
                }
                link = (
                    "left_gripper_tcp_link"
                    if group == "left_arm"
                    else "right_gripper_tcp_link"
                )
                tcp_pose = self.client.compute_fk(link, self.client.positions())[link]
                result["tcp_pose_after"] = {
                    "position": list(tcp_pose[0]),
                    "xyzw": list(tcp_pose[1]),
                }
            except Exception as error:
                result["pose_error"] = str(error)
            self.client.get_logger().info(f"stage {name}: success")
            return result
        raise ValueError(f"unknown stage mode: {mode}")

    def _gripper_stage(self, stage: str, side: str, position_key: str) -> dict:
        result = {"name": stage, "side": side, "mode": "gripper", "success": False}
        self.client.get_logger().info(f"gripper {stage}: start")
        if self.args.plan_only:
            result["success"] = True
            return result
        value = self.config["gripper"][position_key]
        result["command"] = self.client.gripper(
            side, value, self.config["gripper"]["effort_n"]
        )
        deadline = time.monotonic() + 2.0
        minimum = self.config["validation"]["min_gripper_contacts"]
        while time.monotonic() < deadline:
            rclpy.spin_once(self.client, timeout_sec=0.05)
            contacts = self.client.grasp_status().get("contacts", {})
            if contacts.get(side, 0) >= minimum:
                break
        status = self.client.grasp_status()
        result["contacts"] = status.get("contacts", {})
        result["welded"] = status.get("welded", {}).get(side, False)
        try:
            object_pose = self.client.object_pose()
            result["object_pose_after"] = {
                "position": list(object_pose[0]),
                "xyzw": list(object_pose[1]),
            }
        except Exception as error:
            result["pose_error"] = str(error)
        if position_key == "close_m":
            result["success"] = (
                result["contacts"].get(side, 0) >= minimum or result["welded"]
            )
        else:
            command = result.get("command") or {}
            minimum_open = self.config["gripper"]["close_m"] + 0.008
            result["success"] = bool(command.get("reached_goal")) or (
                command.get("position") is not None
                and command["position"] >= minimum_open
                and command["position"] >= value - 0.020
            )
        return result

    def run(self) -> dict:
        self.client.get_logger().info("waiting for MoveIt / MuJoCo stack")
        self.client.wait_until_ready(timeout=self.args.timeout)
        self.client.get_logger().info("stack ready; resetting and applying scene")
        self.client.reset()
        scene_count = self.client.apply_scene(self.args.scene_config, self.config["scene"])
        time.sleep(0.5)
        rclpy.spin_once(self.client, timeout_sec=0.1)
        initial_pose = self.client.object_pose()
        self.client.min_object_z = float("inf")
        object_spec = self._object_spec()
        dimensions = object_spec["dimensions"]
        object_id = self.config["object_id"]
        poses = self.config["poses"]
        result = {
            "task": "handover",
            "variant": self.config["variant"],
            "scene": self.config["scene"],
            "scene_objects": scene_count,
            "object": self.config["object"],
            "stages": self.stages,
            "success": False,
        }
        result["initial_object_pose"] = {
            "position": list(initial_pose[0]),
            "xyzw": list(initial_pose[1]),
        }

        # 0. 两爪张开到接近开口（reset 默认是全开，缩小到 open_m 更接近抓取）
        for side in ARMS:
            stage = self._gripper_stage(f"{side}_open_initial", side, "open_m")
            self.stages.append(stage)

        # 1. 左臂预抓取、下探、闭合
        for name, mode, key in (
            ("left_pre_pick", "joint", "left_pre_pick"),
            ("left_pick", "cartesian", "left_pick"),
        ):
            stage = self._stage(name, "left_arm", mode, key)
            self.stages.append(stage)
            if not stage["success"]:
                result["error"] = f"stage {name} failed"
                return result
        stage = self._gripper_stage("left_close", "left", "close_m")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "left gripper did not contact the object"
            return result
        # 掉件指标只统计“被夹住搬运”阶段；取料前的工装瞬态不计入。
        self.client.min_object_z = float("inf")
        self.client.get_logger().info("attaching object to left gripper")
        self.client.attach_object(
            "left_gripper_tcp_link",
            object_id,
            dimensions,
            self.client.object_pose(),
            TOUCH_LINKS["left"],
        )
        self._verify_attached("left_gripper_tcp_link", object_id)
        self.stages.append({"name": "attach_left", "mode": "attach", "success": True})

        # 2. 左臂抬到交接位
        stage = self._stage("left_handover", "left_arm", "cartesian", "left_handover")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "left handover lift failed"
            return result
        # 工件已离开取料立柱；把立柱从 MuJoCo 碰撞和 Planning Scene 里撤掉，
        # 否则右臂从下方接近时会被立柱挡住。
        self.client.get_logger().info("retracting pick fixture")
        self.client.disable_pick_fixture()
        self.client.remove_world_objects(
            [OBJECT_PREFIX + "pick_post_l", OBJECT_PREFIX + "pick_post_r"]
        )
        self.stages.append(
            {"name": "retract_pick_fixture", "mode": "scene", "success": True}
        )
        # 让右臂接近时不被 attached object 的碰撞检查挡住
        self.client.attach_object(
            "left_gripper_tcp_link",
            object_id,
            dimensions,
            self.client.object_pose(),
            TOUCH_LINKS["left"] + TOUCH_LINKS["right"],
        )
        self.stages.append({"name": "expand_left_touch", "mode": "attach", "success": True})

        # 3. 右臂从下方接近并闭合
        stage = self._stage("right_pre_handover", "right_arm", "joint", "right_pre_handover")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "right pre-handover failed"
            return result
        stage = self._stage("right_handover", "right_arm", "joint", "right_handover")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "right handover approach failed"
            return result
        stage = self._gripper_stage("right_close", "right", "close_m")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "right gripper did not contact the object"
            return result

        # 4. 附着权转移 + 左臂释放/撤退
        self.client.get_logger().info("transferring object left -> right")
        transfer = self.client.transfer_object(
            "left_gripper_tcp_link",
            "right_gripper_tcp_link",
            object_id,
            dimensions,
            self.client.object_pose(),
            TOUCH_LINKS["right"],
        )
        self._verify_attached("right_gripper_tcp_link", object_id)
        self.stages.append({"name": "transfer_left_to_right", "mode": "transfer", "success": True, "detail": transfer})
        stage = self._gripper_stage("left_open", "left", "open_m")
        self.stages.append(stage)
        stage = self._stage(
            "left_retreat",
            "left_arm",
            "joint",
            joint_target=poses["left_retreat_joints"],
        )
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "left retreat failed"
            return result

        # 5. 右臂 180° 重定向
        if abs(self.config["rotation_deg"]) >= 179.0:
            stage = self._stage(
                "right_regrasp_180", "right_arm", "joint", "right_regrasp_180"
            )
            self.stages.append(stage)
            if not stage["success"]:
                result["error"] = "right regrasp rotation failed"
                return result
            rotated_pose = self.client.object_pose()
            result["rotated_object_pose"] = {
                "position": list(rotated_pose[0]),
                "xyzw": list(rotated_pose[1]),
            }
            result["yaw_change_deg"] = round(
                math.degrees(_yaw_error(initial_pose, rotated_pose)), 3
            )

        # 6. 放置：先把放置立柱撤回，避免右臂小臂撞到工装；放到位后再伸出。
        self.client.get_logger().info("retracting place fixture")
        self.client.disable_place_fixture()
        self.client.remove_world_objects(
            [OBJECT_PREFIX + "place_post_l", OBJECT_PREFIX + "place_post_r"]
        )
        self.stages.append(
            {"name": "retract_place_fixture", "mode": "scene", "success": True}
        )
        stage = self._stage("right_pre_place", "right_arm", "joint", "right_pre_place")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "right pre-place failed"
            return result
        stage = self._stage("right_place", "right_arm", "joint", "right_place")
        self.stages.append(stage)
        if not stage["success"]:
            result["error"] = "right place failed"
            return result
        self.client.get_logger().info("extending place fixture")
        self.client.enable_place_fixture()
        self.client.add_world_objects(self._place_objects())
        self.stages.append(
            {"name": "extend_place_fixture", "mode": "scene", "success": True}
        )
        stage = self._gripper_stage("right_open", "right", "open_m")
        self.stages.append(stage)
        final_pose = self.client.object_pose()
        self.client.get_logger().info("releasing object to world")
        self.client.release_object(
            "right_gripper_tcp_link", object_id, dimensions, final_pose
        )
        self._verify_released(object_id)
        self.stages.append({"name": "release_right", "mode": "release", "success": True})

        # 7. 指标
        target = self._target_pose()
        final_pose = self.client.object_pose()
        position_error = _position_error(final_pose, target)
        orientation_error = _orientation_error(final_pose, target)
        yaw_change = _yaw_error(initial_pose, final_pose)
        result["final_object_pose"] = {
            "position": list(final_pose[0]),
            "xyzw": list(final_pose[1]),
        }
        result["target_pose"] = {"position": list(target[0]), "xyzw": list(target[1])}
        result["position_error_m"] = round(position_error, 6)
        result["orientation_error_rad"] = round(orientation_error, 6)
        result["yaw_change_deg"] = round(math.degrees(yaw_change), 3)
        stage_z = [
            float(stage["object_pose_after"]["position"][2])
            for stage in self.stages
            if stage.get("object_pose_after")
        ]
        min_stage_z = min(stage_z) if stage_z else None
        result["min_object_z_m"] = (
            round(min_stage_z, 6) if min_stage_z is not None else None
        )
        result["continuous_min_object_z_m"] = (
            round(self.client.min_object_z, 6)
            if math.isfinite(self.client.min_object_z)
            else None
        )
        dropped = (
            min_stage_z is not None
            and min_stage_z
            < initial_pose[0][2] - self.config["validation"]["drop_height_m"]
        )
        result["dropped"] = bool(dropped)
        result["success"] = bool(
            not dropped
            and position_error <= self.config["validation"]["position_tolerance_m"]
            and orientation_error <= self.config["validation"]["orientation_tolerance_rad"]
            and all(stage.get("success") for stage in self.stages)
        )
        return result

    def _verify_attached(self, link_name: str, object_id: str) -> None:
        scene = self.client.scene_objects()
        attached = scene["attached"]
        if attached.get(object_id) != link_name:
            raise RuntimeError(
                f"planning scene: {object_id} attached to {attached.get(object_id)!r}, "
                f"expected {link_name!r}"
            )
        if object_id in scene["world"]:
            raise RuntimeError(
                f"planning scene: {object_id} is still present in the world"
            )

    def _verify_released(self, object_id: str) -> None:
        scene = self.client.scene_objects()
        if object_id in scene["attached"]:
            raise RuntimeError(
                f"planning scene: {object_id} still attached to "
                f"{scene['attached'][object_id]!r}"
            )
        if object_id not in scene["world"]:
            raise RuntimeError(
                f"planning scene: {object_id} missing from the world after release"
            )

    def _place_objects(self):
        objects, _ = load_scene(
            self.args.scene_config, self.config["scene"], "world"
        )
        ids = {
            OBJECT_PREFIX + "place_post_l",
            OBJECT_PREFIX + "place_post_r",
        }
        return [obj for obj in objects if obj.id in ids]

    def _object_spec(self) -> dict:
        scene = _load_yaml(self.args.scene_config)
        objects = scene.get("objects") or {}
        name = self.config["object"]
        if name not in objects:
            raise ValueError(f"scene config has no object {name!r}")
        spec = objects[name]
        dimensions = [float(value) for value in spec["dimensions"]]
        return {"dimensions": dimensions}

    def _target_pose(self) -> tuple:
        scene = _load_yaml(self.args.scene_config)
        sites = scene.get("sites") or {}
        target = sites.get("place_target")
        xyz = (
            tuple(float(value) for value in target["pose"])
            if target
            else (0.40, 0.0, 0.42)
        )
        yaw = math.radians(self.config["rotation_deg"])
        orientation = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        return xyz, orientation


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="")
    parser.add_argument("--scene-config", default="")
    parser.add_argument("--output", default="/tmp/litearm_dual_handover_metrics.json")
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--timeout", type=float, default=90.0)
    return parser.parse_args(argv)


def default_path(filename: str) -> str:
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(
        get_package_share_directory("litearm_dual_arm"), "config", filename
    )


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(remove_ros_args(argv or sys.argv)[1:])
    if not args.config:
        args.config = default_path("dual_handover.yaml")
    if not args.scene_config:
        args.scene_config = default_path("dual_handover_scenes.yaml")
    rclpy.init()
    client = None
    try:
        config = load_config(args.config)
        client = HandoverClient()
        demo = HandoverDemo(args, client, config)
        result = demo.run()
    except Exception as error:
        result = {"task": "handover", "success": False, "error": str(error)}
        print(f"dual_handover_demo: {error}", file=sys.stderr)
    finally:
        if client is not None:
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    write_json(args.output, result)
    print(yaml.safe_dump(result, allow_unicode=True, sort_keys=False))
    return 0 if result.get("success") else 1


if __name__ == "__main__":
    raise SystemExit(main())
