#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""dual_arm_separation_guard.py — 用实测关节角守护左右臂最小距离。

为什么需要
==========
MoveIt 的互碰检查针对的是**规划参考轨迹**。真机执行时 JTC 允许
0.25~0.35 rad 的跟踪误差（见 litearm_controllers.yaml），两套独立 JTC 还
存在毫秒级启动/跟踪差异。近距动作里，规划留下的几十毫米余量可能被实测
偏差吃掉，于是出现「MoveIt 判定无碰、实机却接触」。

本节点直接读左右臂的**实测** `/left/joint_states`、`/right/joint_states`，
用运行中的双臂 URDF 做 FK，对两臂碰撞网格点云计算最小距离；连续
``--confirm-samples`` 次低于 ``--min-distance`` 就调用 bridge 的
fail-closed stop（``/litearm_dual_arm/stop``），由 bridge 取消两条上游轨迹。

边界
====
* 只比较 ``left_*`` 与 ``right_*`` 的碰撞几何，不替代 MoveIt 的自碰检查；
* 距离来自网格顶点采样：真实表面距离可能更小，用 ``--sampling-margin``
  把采样误差从判定距离里扣掉（更保守）；
* bridge stop 是软停：取消目标后 JTC 保持/减速，**不能替代物理急停**；
* 绕过 bridge 直接发给 JTC 的动作不在本节点的停止范围内。

数据流
======
    /robot_description (transient local) ─→ 解析双臂 URDF（含安装与工具）
    /left/joint_states  ─┐
                         ├─→ FK → 两臂点云最小距离 → 阈值判定
    /right/joint_states ─┘                         │
                                      /litearm_dual_arm/stop（可关闭）

参数
====
    --min-distance        触发阈值（m，默认 0.03；取希望保留的最小实测间距）
    --sampling-margin     从距离中扣除的采样误差（m，默认 0.01）
    --period              检查周期（s，默认 0.05 = 20 Hz）
    --confirm-samples     连续多少次越限才触发（默认 2）
    --max-state-age       单侧状态最大年龄（s，默认 0.5）
    --stop-on-violation   触发时是否调用 bridge stop（默认 true）
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

SIDES = ("left", "right")
BASE_JOINTS = tuple(f"joint{index}" for index in range(1, 8))


# ── 几何/URDF 基础：与 litearm_moveit_config/tools/compute_collision_matrix.py
#    保持同一套约定（URDF 固定轴 RPY、二进制 STL、图元表面采样）。───────────
def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle_to_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12 or abs(angle) < 1e-15:
        return np.eye(3)
    k = axis / norm
    kx, ky, kz = k
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return np.array([
        [c + kx * kx * v, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, c + ky * ky * v, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, c + kz * kz * v],
    ])


def read_binary_stl(path: str, max_points: int) -> np.ndarray:
    """读二进制 STL，返回去重后（可选）抽稀的顶点 (N,3) float64。"""
    with open(path, "rb") as handle:
        handle.read(80)
        raw_count = handle.read(4)
        if len(raw_count) < 4:
            raise ValueError(f"{path}: 文件过短，不是合法 STL")
        triangles = int(np.frombuffer(raw_count, dtype="<u4")[0])
        payload = handle.read(triangles * 50)
    if len(payload) < triangles * 50:
        raise ValueError(f"{path}: 二进制 STL 数据不完整")
    record = np.frombuffer(payload, dtype=np.uint8).reshape(triangles, 50)
    floats = record[:, :48].copy().view("<f4").reshape(triangles, 12)
    vertices = np.unique(floats[:, 3:12].reshape(-1, 3).astype(np.float64), axis=0)
    if max_points > 0 and len(vertices) > max_points:
        # 随机抽稀比按三角面顺序等间隔取样在空间上更均匀（固定种子可复现）。
        rng = np.random.default_rng(0)
        chosen = rng.choice(len(vertices), size=max_points, replace=False)
        vertices = vertices[np.sort(chosen)]
    return vertices


def _box_points(size, max_points: int) -> np.ndarray:
    sx, sy, sz = (float(value) for value in size)
    target = max(1, max_points)
    step = max(1e-4, math.sqrt(2.0 * (sx * sy + sy * sz + sz * sx) / target))

    def values(length: float) -> np.ndarray:
        count = max(2, int(round(length / step)) + 1)
        return np.linspace(-0.5 * length, 0.5 * length, count)

    xs, ys, zs = values(sx), values(sy), values(sz)
    half = (sx, sy, sz)
    points = []
    for fixed, axis_a, axis_b in ((0, ys, zs), (1, xs, zs), (2, xs, ys)):
        grid_a, grid_b = np.meshgrid(axis_a, axis_b, indexing="ij")
        others = [index for index in range(3) if index != fixed]
        for face in (-0.5, 0.5):
            block = np.empty(grid_a.shape + (3,), dtype=np.float64)
            block[..., fixed] = face * half[fixed]
            block[..., others[0]] = grid_a
            block[..., others[1]] = grid_b
            points.append(block.reshape(-1, 3))
    points = np.concatenate(points)
    if len(points) > max_points > 0:
        points = points[:: int(math.ceil(len(points) / max_points))]
    return points


def _cylinder_points(radius, length, max_points: int) -> np.ndarray:
    radius, length = float(radius), float(length)
    target = max(16, max_points)
    n_theta = max(12, int(math.sqrt(target / 2.0)))
    n_z = max(2, target // max(2 * n_theta, 1))
    theta = np.linspace(0.0, 2.0 * math.pi, n_theta, endpoint=False)
    zs = np.linspace(-0.5 * length, 0.5 * length, n_z)
    theta_grid, z_grid = np.meshgrid(theta, zs, indexing="ij")
    side = np.stack([
        radius * np.cos(theta_grid),
        radius * np.sin(theta_grid),
        z_grid,
    ], axis=-1).reshape(-1, 3)
    n_r = max(2, int(math.sqrt(target / 4.0)))
    radii = np.linspace(0.0, radius, n_r)
    theta_cap, r_cap = np.meshgrid(theta, radii, indexing="ij")
    cap = np.stack([
        r_cap * np.cos(theta_cap),
        r_cap * np.sin(theta_cap),
        np.zeros_like(r_cap),
    ], axis=-1).reshape(-1, 3)
    caps = [
        np.column_stack([
            cap[:, 0], cap[:, 1], np.full(len(cap), sign * 0.5 * length)
        ])
        for sign in (-1.0, 1.0)
    ]
    points = np.concatenate([side] + caps)
    if len(points) > max_points > 0:
        points = points[:: int(math.ceil(len(points) / max_points))]
    return points


class _UrdfLite:
    """只解析本节点需要的 URDF 子集：串链、fixed/revolute/prismatic 关节、
    mesh/box/cylinder/sphere 碰撞体。"""

    def __init__(self, urdf_xml: str, max_points: int) -> None:
        root = ET.fromstring(urdf_xml)
        self.max_points = max_points
        self.links: Dict[str, np.ndarray] = {}
        self.link_side: Dict[str, str] = {}
        self.link_centroid: Dict[str, np.ndarray] = {}
        self.link_radius: Dict[str, float] = {}
        self.child_joint: Dict[str, Tuple[str, str, np.ndarray, np.ndarray, str]] = {}
        self._mesh_share_cache: Dict[str, str] = {}

        for joint in root.findall("joint"):
            joint_type = joint.get("type")
            if joint_type not in ("fixed", "revolute", "continuous", "prismatic"):
                continue
            parent = joint.find("parent")
            child = joint.find("child")
            if parent is None or child is None:
                continue
            axis_element = joint.find("axis")
            axis = np.array(
                [float(value) for value in
                 (axis_element.get("xyz") if axis_element is not None else "1 0 0").split()],
                dtype=np.float64,
            )
            self.child_joint[child.get("link")] = (
                joint.get("name"),
                parent.get("link"),
                self._origin(joint.find("origin")),
                axis,
                joint_type,
            )

        children = set(self.child_joint)
        roots = [
            link.get("name") for link in root.findall("link")
            if link.get("name") not in children
        ]
        if not roots:
            raise ValueError("URDF 没有根 link")
        self.root_link = roots[0]

        for link in root.findall("link"):
            name = link.get("name")
            if name.startswith("left_"):
                side = "left"
            elif name.startswith("right_"):
                side = "right"
            else:
                continue
            collision = link.find("collision")
            if collision is None:
                continue
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            points = self._geometry_points(geometry)
            if points is None or len(points) == 0:
                continue
            origin = self._origin(collision.find("origin"))
            points = points @ origin[:3, :3].T + origin[:3, 3]
            centroid = points.mean(axis=0)
            self.links[name] = points
            self.link_side[name] = side
            self.link_centroid[name] = centroid
            self.link_radius[name] = float(
                np.linalg.norm(points - centroid, axis=1).max()
            )

        if not any(side == "left" for side in self.link_side.values()):
            raise ValueError("URDF 没有 left_* 碰撞几何")
        if not any(side == "right" for side in self.link_side.values()):
            raise ValueError("URDF 没有 right_* 碰撞几何")

        self.order = self._chain_order()

    def _geometry_points(self, geometry: ET.Element) -> Optional[np.ndarray]:
        mesh = geometry.find("mesh")
        if mesh is not None:
            return read_binary_stl(self._mesh_path(mesh.get("filename")), self.max_points)
        box = geometry.find("box")
        if box is not None:
            return _box_points(box.get("size").split(), self.max_points)
        cylinder = geometry.find("cylinder")
        if cylinder is not None:
            return _cylinder_points(
                cylinder.get("radius"), cylinder.get("length"), self.max_points
            )
        sphere = geometry.find("sphere")
        if sphere is not None:
            radius = float(sphere.get("radius"))
            count = max(16, self.max_points)
            index = np.arange(count) + 0.5
            phi = np.arccos(1.0 - 2.0 * index / count)
            theta = math.pi * (1.0 + 5.0 ** 0.5) * index
            return np.stack([
                radius * np.sin(phi) * np.cos(theta),
                radius * np.sin(phi) * np.sin(theta),
                radius * np.cos(phi),
            ], axis=-1)
        return None

    def _mesh_path(self, filename: str) -> str:
        if filename.startswith("package://"):
            package, _, relative = filename[len("package://"):].partition("/")
            if package not in self._mesh_share_cache:
                from ament_index_python.packages import get_package_share_directory
                self._mesh_share_cache[package] = get_package_share_directory(package)
            return os.path.join(self._mesh_share_cache[package], relative)
        if filename.startswith("file://"):
            return filename[len("file://"):]
        return filename

    @staticmethod
    def _origin(origin_element: Optional[ET.Element]) -> np.ndarray:
        matrix = np.eye(4)
        if origin_element is None:
            return matrix
        matrix[:3, 3] = [
            float(value) for value in origin_element.get("xyz", "0 0 0").split()
        ]
        matrix[:3, :3] = rpy_to_matrix(
            *[float(value) for value in origin_element.get("rpy", "0 0 0").split()]
        )
        return matrix

    def _chain_order(self) -> List[str]:
        order, stack = [], [self.root_link]
        while stack:
            link = stack.pop(0)
            order.append(link)
            for child, (_name, parent, *_rest) in self.child_joint.items():
                if parent == link:
                    stack.append(child)
        return order

    def link_poses(self, positions: Dict[str, float]) -> Dict[str, np.ndarray]:
        poses = {self.root_link: np.eye(4)}
        for link in self.order[1:]:
            joint_name, parent, origin, axis, joint_type = self.child_joint[link]
            pose = poses[parent] @ origin
            if joint_type in ("revolute", "continuous"):
                rotation = np.eye(4)
                rotation[:3, :3] = axis_angle_to_matrix(
                    axis, float(positions.get(joint_name, 0.0))
                )
                pose = pose @ rotation
            elif joint_type == "prismatic":
                norm = float(np.linalg.norm(axis))
                if norm > 1e-12:
                    translation = np.eye(4)
                    translation[:3, 3] = (
                        axis / norm * float(positions.get(joint_name, 0.0))
                    )
                    pose = pose @ translation
            poses[link] = pose
        return poses

    def min_cross_arm_distance(
        self, positions: Dict[str, float], cutoff: Optional[float] = None
    ) -> Optional[Tuple[float, str, str]]:
        """返回 (最小距离, left link, right link)，单位为 m。

        给定 ``cutoff`` 时先用每个 link 的包围球做剔除，只对可能小于 cutoff
        的 link 对计算点云距离；没有候选对时返回 None（表示安全）。包围球
        距离是真实距离的下界，不会漏掉低于 cutoff 的接触。
        """
        poses = self.link_poses(positions)
        left_links = [name for name, side in self.link_side.items() if side == "left"]
        right_links = [name for name, side in self.link_side.items() if side == "right"]
        centers: Dict[str, np.ndarray] = {}
        radii: Dict[str, float] = {}
        for link in left_links + right_links:
            transform = poses[link]
            centers[link] = (
                transform[:3, :3] @ self.link_centroid[link] + transform[:3, 3]
            )
            radii[link] = self.link_radius[link]

        candidate_left = set()
        candidate_right = set()
        for left in left_links:
            for right in right_links:
                lower_bound = (
                    float(np.linalg.norm(centers[left] - centers[right]))
                    - radii[left]
                    - radii[right]
                )
                if cutoff is None or lower_bound <= cutoff:
                    candidate_left.add(left)
                    candidate_right.add(right)
        if not candidate_left or not candidate_right:
            return None

        def cloud(links):
            blocks, labels, names = [], [], []
            for link in links:
                transform = poses[link]
                world = (
                    self.links[link] @ transform[:3, :3].T + transform[:3, 3]
                )
                blocks.append(world)
                labels.append(np.full(len(world), len(names), dtype=np.int32))
                names.append(link)
            return np.concatenate(blocks), np.concatenate(labels), names

        left_cloud, left_labels, left_names = cloud(sorted(candidate_left))
        right_cloud, right_labels, right_names = cloud(sorted(candidate_right))
        tree = cKDTree(right_cloud)
        distances, indices = tree.query(left_cloud, k=1, workers=1)
        closest = int(np.argmin(distances))
        return (
            float(distances[closest]),
            left_names[int(left_labels[closest])],
            right_names[int(right_labels[int(indices[closest])])],
        )


class SeparationGuard(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("litearm_dual_arm_separation_guard")
        self.args = args
        self._model: Optional[_UrdfLite] = None
        self._positions: Dict[str, Dict[str, float]] = {side: {} for side in SIDES}
        self._stamps: Dict[str, float] = {side: 0.0 for side in SIDES}
        self._below = 0
        self._violated = False
        self._stop_requested = False
        self._last_stop_attempt = 0.0
        self._stop_future = None

        description_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            String,
            args.robot_description_topic,
            self._on_description,
            description_qos,
        )
        for side, topic in (
            ("left", args.left_state_topic),
            ("right", args.right_state_topic),
        ):
            self.create_subscription(
                JointState,
                topic,
                lambda message, side=side: self._on_state(side, message),
                20,
            )

        self._status_publisher = self.create_publisher(String, args.status_topic, 10)
        self._stop_client = self.create_client(Trigger, args.stop_service)
        self.create_timer(args.period, self._check)
        self.get_logger().info(
            "separation guard active: "
            f"min_distance={args.min_distance:.3f} m, "
            f"margin={args.sampling_margin:.3f} m, "
            f"period={args.period:.3f} s, "
            f"confirm={args.confirm_samples}, "
            f"stop={args.stop_on_violation} ({args.stop_service})"
        )

    def _on_description(self, message: String) -> None:
        if self._model is not None:
            return
        try:
            model = _UrdfLite(message.data, self.args.max_points)
        except Exception as error:  # noqa: BLE001 - 启动期配置错误要显式报出来
            self.get_logger().error(f"failed to build separation model: {error}")
            return
        self._model = model
        left_links = sum(1 for side in model.link_side.values() if side == "left")
        right_links = sum(1 for side in model.link_side.values() if side == "right")
        self.get_logger().info(
            f"separation model loaded: {left_links} left / {right_links} right "
            f"collision links, <= {self.args.max_points} points per link"
        )

    def _on_state(self, side: str, message: JointState) -> None:
        values: Dict[str, float] = {}
        for name, position in zip(message.name, message.position):
            if name in BASE_JOINTS and math.isfinite(position):
                values[name] = float(position)
        if set(values) != set(BASE_JOINTS):
            return
        self._positions[side] = values
        self._stamps[side] = time.monotonic()

    def _fresh(self, side: str) -> bool:
        return time.monotonic() - self._stamps[side] <= self.args.max_state_age

    def _publish_status(
        self,
        distance: Optional[float],
        left_link: Optional[str],
        right_link: Optional[str],
        stale: Sequence[str],
    ) -> None:
        effective = (
            None if distance is None else distance - self.args.sampling_margin
        )
        payload = {
            "ok": not stale and (
                effective is None or effective >= self.args.min_distance
            ),
            "tripped": self._violated,
            "stop_on_violation": bool(self.args.stop_on_violation),
            "min_distance_m": self.args.min_distance,
            "sampling_margin_m": self.args.sampling_margin,
            "distance_m": None if distance is None else round(distance, 4),
            "effective_m": None if effective is None else round(effective, 4),
            "left_link": left_link,
            "right_link": right_link,
            "stale_sides": list(stale),
        }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        self._status_publisher.publish(message)

    def _check(self) -> None:
        stale = [side for side in SIDES if not self._fresh(side)]
        if stale or self._model is None:
            # 状态不新鲜时无法判断；清掉 debounce，恢复后重新累计。
            self._below = 0
            if self._model is not None:
                self._publish_status(None, None, None, stale)
            self.get_logger().warning(
                "waiting for "
                + ("robot_description" if self._model is None else
                   "fresh joint states from " + ", ".join(stale)),
                throttle_duration_sec=5.0,
            )
            return

        positions = {
            f"{side}_{joint}": value
            for side in SIDES
            for joint, value in self._positions[side].items()
        }
        # 包围球剔除的 cutoff 必须不小于触发条件（min_distance + 采样误差），
        # 再留 2 cm 余量覆盖包围球下界与真实网格距离的差。
        cutoff = self.args.min_distance + self.args.sampling_margin + 0.02
        try:
            result = self._model.min_cross_arm_distance(positions, cutoff=cutoff)
        except Exception as error:  # noqa: BLE001 - 单次计算失败不应杀死守护
            self.get_logger().error(
                f"minimum distance computation failed: {error}",
                throttle_duration_sec=5.0,
            )
            return
        if result is None:
            # 没有任何 link 对可能进入阈值：安全（距离报告为空）。
            self._below = 0
            self._publish_status(None, None, None, [])
            return

        distance, left_link, right_link = result
        effective = distance - self.args.sampling_margin
        below = effective < self.args.min_distance
        self._publish_status(distance, left_link, right_link, [])

        if not below:
            self._below = 0
            return

        self._below += 1
        if not self._violated and self._below >= self.args.confirm_samples:
            self._violated = True
            self.get_logger().error(
                "separation violation: "
                f"{left_link} <-> {right_link} "
                f"measured {distance:.3f} m "
                f"(effective {effective:.3f} m < "
                f"{self.args.min_distance:.3f} m); "
                + (
                    "requesting fail-closed stop"
                    if self.args.stop_on_violation
                    else "stop disabled, logging only"
                )
            )
            self._maybe_request_stop()
            return
        if self._violated:
            self.get_logger().error(
                f"separation still below threshold: "
                f"{left_link} <-> {right_link} "
                f"measured {distance:.3f} m",
                throttle_duration_sec=2.0,
            )
            self._maybe_request_stop()

    def _maybe_request_stop(self) -> None:
        if not self.args.stop_on_violation or not self._violated:
            return
        now = time.monotonic()
        if self._stop_future is not None and not self._stop_future.done():
            return
        if self._stop_requested:
            # 已成功调用过一次；bridge 的 stop 是锁存的，不需要反复调用。
            return
        if now - self._last_stop_attempt < 2.0:
            return
        self._last_stop_attempt = now
        if not self._stop_client.service_is_ready():
            self.get_logger().error(
                f"stop service {self.args.stop_service} is not available; "
                "bridge was not stopped",
                throttle_duration_sec=5.0,
            )
            return
        self._stop_future = self._stop_client.call_async(Trigger.Request())
        self._stop_future.add_done_callback(self._on_stop_done)

    def _on_stop_done(self, future) -> None:
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f"stop request failed: {error}")
            return
        if response is None:
            self.get_logger().error("stop request returned no response")
            return
        self._stop_requested = True
        self.get_logger().error(
            f"bridge stop accepted: {response.message}"
        )


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--left-state-topic", default="/left/joint_states")
    parser.add_argument("--right-state-topic", default="/right/joint_states")
    parser.add_argument(
        "--robot-description-topic", default="/robot_description"
    )
    parser.add_argument(
        "--min-distance", type=float, default=0.03,
        help="触发阈值（m）；按 left_* / right_* 碰撞点云最小距离判定。"
             "MoveIt 的 self-collision 检查不带 padding，两臂间距靠本阈值兜底",
    )
    parser.add_argument(
        "--sampling-margin", type=float, default=0.01,
        help="从实测距离中扣除的网格采样误差（m），使判定更保守",
    )
    parser.add_argument(
        "--period", type=float, default=0.05, help="检查周期（s）"
    )
    parser.add_argument(
        "--confirm-samples", type=int, default=2,
        help="连续多少次越限才触发",
    )
    parser.add_argument(
        "--max-state-age", type=float, default=0.5,
        help="单侧 joint_states 最大年龄（s）",
    )
    parser.add_argument(
        "--max-points", type=int, default=800,
        help="每个 link 保留的碰撞网格采样点数",
    )
    parser.add_argument(
        "--stop-service", default="/litearm_dual_arm/stop",
        help="bridge 的 fail-closed stop 服务",
    )
    parser.add_argument(
        "--status-topic", default="/litearm_dual_arm/separation",
        help="守护状态 JSON 话题",
    )
    parser.add_argument(
        "--stop-on-violation",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="越限时是否调用 bridge stop（--no-stop-on-violation 只记录）",
    )
    args = parser.parse_args(argv)
    if args.min_distance <= 0.0 or not math.isfinite(args.min_distance):
        parser.error("--min-distance must be positive and finite")
    if not 0.0 <= args.sampling_margin < args.min_distance:
        parser.error("--sampling-margin must be in [0, min-distance)")
    if args.period <= 0.0 or not math.isfinite(args.period):
        parser.error("--period must be positive and finite")
    if args.confirm_samples < 1:
        parser.error("--confirm-samples must be >= 1")
    if args.max_state_age <= 0.0 or not math.isfinite(args.max_state_age):
        parser.error("--max-state-age must be positive and finite")
    if args.max_points < 16:
        parser.error("--max-points must be >= 16")
    return args


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    node = None
    try:
        node = SeparationGuard(args)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
