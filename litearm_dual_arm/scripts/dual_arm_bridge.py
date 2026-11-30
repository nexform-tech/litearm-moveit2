#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""dual_arm_bridge.py — 双臂 MoveIt 与两套单臂控制栈之间的执行桥。

数据流
======
    状态（每个控制周期合并）：

        /left/joint_states   (joint1..7)  ─┐
                                          ├─→ /joint_states (left_joint1..7, right_joint1..7)
        /right/joint_states  (joint1..7)  ─┘

    轨迹（MoveIt → bridge → 上游 JTC）：

        /left_arm_controller/follow_joint_trajectory
            → /left/joint_trajectory_controller/follow_joint_trajectory
        /right_arm_controller/follow_joint_trajectory
            → /right/joint_trajectory_controller/follow_joint_trajectory

安全职责
========
* 状态必须新鲜，左右时间差不能超过 ``--max-state-skew``；
* 轨迹起点必须接近当前状态，时间戳从 0 开始且单调；
* 单关节速度不能超过 ``--max-joint-velocity``；
* ``--min-separation`` > 0 时，下发前把左右两段 7 关节轨迹按时间对齐，
  用双臂 URDF 碰撞网格做最小距离预检；低于阈值整条拒绝，不会先动再停；
* 任一侧失败、取消或超时，取消另一侧并进入 fail-closed（``/litearm_dual_arm/stop``）；
* ``--state-only`` 只合并状态，不创建 action server，用于只规划入口。

这个节点不负责几何碰撞检查；轨迹在 MoveIt 规划阶段和验收探针的采样复检里
完成。 bridge 负责的是名称映射、时序和失败传播。
"""

from __future__ import annotations

import argparse
import bisect
import math
import os
import sys
import threading
import time
from typing import Sequence

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger


BASE_JOINTS = tuple(f"joint{index}" for index in range(1, 8))
ARMS = {
    "left": tuple(f"left_joint{index}" for index in range(1, 8)),
    "right": tuple(f"right_joint{index}" for index in range(1, 8)),
}
ALL_JOINTS = ARMS["left"] + ARMS["right"]


def _seconds(duration) -> float:
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def _trajectory_samples(trajectory):
    """把一条 JointTrajectory 变成 (关节名, 时间, 位置行) 便于线性插值。"""
    names = list(trajectory.joint_names)
    times = []
    rows = []
    for point in trajectory.points:
        times.append(_seconds(point.time_from_start))
        rows.append([float(value) for value in point.positions])
    return names, times, rows


def _sample_at(names, times, rows, when):
    """在时刻 when 对轨迹线性插值；超出两端时保持首/末位置。"""
    if when <= times[0]:
        row = rows[0]
    elif when >= times[-1]:
        row = rows[-1]
    else:
        index = bisect.bisect_right(times, when) - 1
        span = times[index + 1] - times[index]
        alpha = 0.0 if span <= 0.0 else (when - times[index]) / span
        if alpha <= 0.0:
            row = rows[index]
        else:
            row = [
                first + (second - first) * alpha
                for first, second in zip(rows[index], rows[index + 1])
            ]
    return {name: value for name, value in zip(names, row)}


def _downsample_times(times, max_samples):
    if len(times) <= max_samples:
        return list(times)
    stride = int(math.ceil(len(times) / max_samples))
    sampled = list(times[::stride])
    if sampled[-1] != times[-1]:
        sampled.append(times[-1])
    return sampled


def _same_execution(first, second):
    """判断左右两段轨迹是否来自同一条 14 关节轨迹（MoveIt 会拆成两段下发）。"""
    if len(first.points) != len(second.points):
        return False
    first_last = _seconds(first.points[-1].time_from_start)
    second_last = _seconds(second.points[-1].time_from_start)
    if abs(first_last - second_last) > 1e-6:
        return False
    first_stamp = (first.header.stamp.sec, first.header.stamp.nanosec)
    second_stamp = (second.header.stamp.sec, second.header.stamp.nanosec)
    if first_stamp != (0, 0) and second_stamp != (0, 0):
        return first_stamp == second_stamp
    return True


def _load_separation_model(urdf_xml, max_points):
    """复用守护节点的 URDF/点云距离模型（两者一起安装到 lib/litearm_dual_arm）。"""
    try:
        from dual_arm_separation_guard import _UrdfLite
    except ImportError:  # 直接按路径运行时 sys.path[0] 可能不是脚本目录
        import importlib.util

        path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "dual_arm_separation_guard.py",
        )
        spec = importlib.util.spec_from_file_location(
            "dual_arm_separation_guard", path
        )
        if spec is None or spec.loader is None:
            raise
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        _UrdfLite = module._UrdfLite
    return _UrdfLite(urdf_xml, max_points)


def min_reference_separation(model, left, right, max_samples, cutoff):
    """按时间对齐左右参考轨迹，返回最小 mesh 距离 (d, left_link, right_link, t)。"""
    left_names, left_times, left_rows = _trajectory_samples(left)
    right_names, right_times, right_rows = _trajectory_samples(right)
    times = sorted(set(left_times) | set(right_times))
    best = None
    for when in _downsample_times(times, max_samples):
        positions = _sample_at(left_names, left_times, left_rows, when)
        positions.update(
            _sample_at(right_names, right_times, right_rows, when)
        )
        result = model.min_cross_arm_distance(positions, cutoff=cutoff)
        if result is None:
            continue
        distance, left_link, right_link = result
        if best is None or distance < best[0]:
            best = (distance, left_link, right_link, when)
    return best


def min_static_separation(
    model, trajectory, peer_side, peer_positions, max_samples, cutoff
):
    """对侧轨迹不可用时，把对侧保持在实测位形，检查本侧轨迹。"""
    names, times, rows = _trajectory_samples(trajectory)
    peer = {
        f"{peer_side}_{name}": float(value)
        for name, value in peer_positions.items()
    }
    best = None
    for when in _downsample_times(times, max_samples):
        positions = _sample_at(names, times, rows, when)
        positions.update(peer)
        result = model.min_cross_arm_distance(positions, cutoff=cutoff)
        if result is None:
            continue
        distance, left_link, right_link = result
        if best is None or distance < best[0]:
            best = (distance, left_link, right_link, when)
    return best


class DualArmBridge(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("litearm_dual_arm_bridge")
        self.args = args
        self._lock = threading.RLock()
        self._stop_generation = 0
        self._stopped = False
        self._active: dict[str, object] = {}
        self._arm_positions = {"left": {}, "right": {}}
        self._arm_velocities = {"left": {}, "right": {}}
        self._state_stamps: dict[str, float] = {}
        self._separation_model = None
        self._pending_trajectories: dict[str, tuple] = {}
        self._pair_condition = threading.Condition()
        self._precheck_reject_stamp = 0.0

        self._combined = {joint: 0.0 for joint in ALL_JOINTS}
        self._combined_velocities = {joint: 0.0 for joint in ALL_JOINTS}

        self._state_publisher = self.create_publisher(
            JointState, args.state_topic, 20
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

        self._upstream_clients = {}
        self._servers = {}
        self._stop_service = None
        group = ReentrantCallbackGroup()
        if not args.state_only:
            self._upstream_clients = {
                side: ActionClient(
                    self,
                    FollowJointTrajectory,
                    (
                        args.left_upstream_action
                        if side == "left"
                        else args.right_upstream_action
                    ),
                    callback_group=group,
                )
                for side in ARMS
            }
            for side in ARMS:
                action_name = (
                    args.left_action if side == "left" else args.right_action
                )
                self._servers[side] = ActionServer(
                    self,
                    FollowJointTrajectory,
                    action_name,
                    execute_callback=(
                        lambda goal_handle, side=side: self._execute(side, goal_handle)
                    ),
                    goal_callback=(
                        lambda goal, side=side: self._accept_goal(side, goal)
                    ),
                    cancel_callback=self._cancel,
                    callback_group=group,
                )
            self._stop_service = self.create_service(
                Trigger,
                args.stop_service,
                self._stop,
                callback_group=group,
            )

        self._timer = self.create_timer(0.02, self._publish_combined)
        if args.state_only:
            self.get_logger().info(
                "state-only bridge active: merged joint states are published, "
                "but no trajectory action servers exist"
            )
        else:
            self.get_logger().info(
                "dual-arm execution bridge active: this process translates and "
                "forwards trajectories to two upstream controllers"
            )
            self.get_logger().info(
                f"upstream actions: {args.left_upstream_action}, "
                f"{args.right_upstream_action}"
            )
        self.get_logger().info(
            f"state input: {args.left_state_topic} + {args.right_state_topic}; "
            f"combined output: {args.state_topic}"
        )
        if args.min_separation > 0.0 and not args.state_only:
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
            self.get_logger().info(
                "trajectory separation precheck active: "
                f"min {args.min_separation:.3f} m, "
                f"margin {args.separation_margin:.3f} m, "
                f"<= {args.separation_max_samples} samples"
            )

    def _on_description(self, message: String) -> None:
        if self._separation_model is not None:
            return
        try:
            model = _load_separation_model(
                message.data, self.args.separation_max_points
            )
        except Exception as error:  # noqa: BLE001 - 配置错误要显式报出来
            self.get_logger().error(
                f"failed to build separation model: {error}"
            )
            return
        self._separation_model = model
        self.get_logger().info(
            "trajectory separation model loaded: "
            f"{len(model.links)} collision links"
        )

    def _on_state(self, side: str, message: JointState) -> None:
        values = {}
        velocities = {}
        for index, name in enumerate(message.name):
            if name not in BASE_JOINTS or index >= len(message.position):
                continue
            position = float(message.position[index])
            velocity = (
                float(message.velocity[index])
                if index < len(message.velocity)
                else float("nan")
            )
            if math.isfinite(position) and math.isfinite(velocity):
                values[name] = position
                velocities[name] = velocity
        if set(values) != set(BASE_JOINTS):
            return
        with self._lock:
            self._arm_positions[side] = values
            self._arm_velocities[side] = velocities
            self._state_stamps[side] = time.monotonic()
            for local_name in BASE_JOINTS:
                self._combined[f"{side}_{local_name}"] = values[local_name]
                self._combined_velocities[f"{side}_{local_name}"] = velocities[
                    local_name
                ]

    def _state_fresh(self, side: str) -> bool:
        stamp = self._state_stamps.get(side, 0.0)
        return time.monotonic() - stamp <= self.args.max_state_age

    def _publish_combined(self) -> None:
        if not all(self._state_fresh(side) for side in ARMS):
            return
        with self._lock:
            names = [joint for side in ("left", "right") for joint in ARMS[side]]
            positions = [self._combined[name] for name in names]
            velocities = [self._combined_velocities[name] for name in names]
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = names
        message.position = positions
        message.velocity = velocities
        message.effort = [0.0 for _ in names]
        self._state_publisher.publish(message)

    def _accept_goal(self, side: str, goal):
        if self._stopped:
            self.get_logger().error(
                f"{side}: reject goal because the bridge is in fail-closed stop; "
                "restart the bridge after checking the cause"
            )
            return GoalResponse.REJECT
        if (
            self._precheck_reject_stamp
            and time.monotonic() - self._precheck_reject_stamp <= 1.0
        ):
            self.get_logger().error(
                f"{side}: reject goal because the paired trajectory failed the "
                "separation precheck"
            )
            return GoalResponse.REJECT
        if self.args.min_separation > 0.0 and self._separation_model is None:
            self.get_logger().error(
                f"{side}: reject goal because the separation model is not ready "
                "(waiting for robot_description)"
            )
            return GoalResponse.REJECT
        if not all(self._state_fresh(peer) for peer in ARMS):
            self.get_logger().error(
                f"{side}: reject goal because one or both joint states are stale"
            )
            return GoalResponse.REJECT
        stamps = [self._state_stamps[peer] for peer in ARMS]
        skew = max(stamps) - min(stamps)
        if skew > self.args.max_state_skew:
            self.get_logger().error(
                f"{side}: reject goal because left/right state skew "
                f"{skew:.3f}s exceeds {self.args.max_state_skew:.3f}s"
            )
            return GoalResponse.REJECT
        if not self._upstream_clients[side].server_is_ready():
            self.get_logger().error(
                f"{side}: reject goal because upstream controller is absent"
            )
            return GoalResponse.REJECT

        trajectory = goal.trajectory
        if len(trajectory.points) < 2:
            self.get_logger().error(f"{side}: reject trajectory with <2 points")
            return GoalResponse.REJECT
        expected = set(ARMS[side])
        if not expected.issubset(set(trajectory.joint_names)):
            self.get_logger().error(
                f"{side}: trajectory misses required joints"
            )
            return GoalResponse.REJECT
        indices = [trajectory.joint_names.index(joint) for joint in ARMS[side]]
        for point in trajectory.points:
            if len(point.positions) != len(trajectory.joint_names):
                self.get_logger().error(f"{side}: trajectory point width mismatch")
                return GoalResponse.REJECT

        with self._lock:
            current = self._arm_positions[side]
        start = [float(trajectory.points[0].positions[index]) for index in indices]
        gap = max(
            abs(value - current[joint.removeprefix(f"{side}_")])
            for value, joint in zip(start, ARMS[side])
        )
        if gap > self.args.start_tolerance:
            self.get_logger().error(
                f"{side}: reject start gap {gap:.4f} rad "
                f"(limit {self.args.start_tolerance:.4f})"
            )
            return GoalResponse.REJECT

        if abs(_seconds(trajectory.points[0].time_from_start)) > 1e-6:
            self.get_logger().error(f"{side}: trajectory must start at t=0")
            return GoalResponse.REJECT
        previous_time = 0.0
        previous = start
        for point in trajectory.points[1:]:
            stamp = _seconds(point.time_from_start)
            if stamp <= previous_time:
                self.get_logger().error(f"{side}: non-increasing trajectory time")
                return GoalResponse.REJECT
            values = [float(point.positions[index]) for index in indices]
            if not all(math.isfinite(value) for value in values):
                self.get_logger().error(f"{side}: non-finite trajectory value")
                return GoalResponse.REJECT
            velocity = max(
                abs(a - b) / (stamp - previous_time)
                for a, b in zip(values, previous)
            )
            if velocity > self.args.max_joint_velocity:
                self.get_logger().error(
                    f"{side}: reject trajectory with {velocity:.3f} rad/s "
                    f"above {self.args.max_joint_velocity:.3f}"
                )
                return GoalResponse.REJECT
            previous = values
            previous_time = stamp

        # 预检放在 execute_callback（goal 接受之后、下发上游之前）：MoveIt 的
        # simple controller manager 是「左臂 goal 被接受后再发右臂」，在
        # goal_callback 里等对侧会超时；execute 阶段两侧才真正并发。
        return GoalResponse.ACCEPT

    def _wait_for_peer_trajectory(self, side, trajectory):
        """短暂等待对侧同一次执行的轨迹；没有就返回 None。"""
        peer = "right" if side == "left" else "left"
        now = time.monotonic()
        with self._pair_condition:
            self._pending_trajectories[side] = (trajectory, now)
            self._pair_condition.notify_all()
            deadline = now + self.args.separation_peer_wait
            while True:
                entry = self._pending_trajectories.get(peer)
                if (
                    entry is not None
                    and time.monotonic() - entry[1]
                    <= self.args.separation_peer_wait
                    and _same_execution(trajectory, entry[0])
                ):
                    return entry[0]
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._pair_condition.wait(remaining)

    def _separation_precheck(self, side, trajectory):
        if self.args.min_separation <= 0.0:
            return None
        if (
            self._precheck_reject_stamp
            and time.monotonic() - self._precheck_reject_stamp <= 1.0
        ):
            return "paired trajectory failed the separation precheck"
        model = self._separation_model
        if model is None:
            return "separation model not ready (waiting for robot_description)"
        peer = "right" if side == "left" else "left"
        peer_trajectory = self._wait_for_peer_trajectory(side, trajectory)
        cutoff = (
            self.args.min_separation + self.args.separation_margin + 0.02
        )
        if peer_trajectory is not None:
            if side == "left":
                result = min_reference_separation(
                    model,
                    trajectory,
                    peer_trajectory,
                    self.args.separation_max_samples,
                    cutoff,
                )
            else:
                result = min_reference_separation(
                    model,
                    peer_trajectory,
                    trajectory,
                    self.args.separation_max_samples,
                    cutoff,
                )
            source = "reference trajectories"
        else:
            with self._lock:
                peer_positions = dict(self._arm_positions[peer])
            result = min_static_separation(
                model,
                trajectory,
                peer,
                peer_positions,
                self.args.separation_max_samples,
                cutoff,
            )
            source = f"{peer} measured pose"
        if result is None:
            return None
        distance, left_link, right_link, when = result
        effective = distance - self.args.separation_margin
        if effective >= self.args.min_separation:
            self.get_logger().debug(
                f"{side}: separation precheck ok: {distance:.3f} m at "
                f"t={when:.2f}s ({left_link} <-> {right_link})"
            )
            return None
        return (
            f"separation precheck ({source}): {left_link} <-> {right_link} "
            f"{distance:.3f} m at t={when:.2f}s, effective "
            f"{effective:.3f} m < {self.args.min_separation:.3f} m"
        )

    @staticmethod
    def _cancel(_goal_handle):
        return CancelResponse.ACCEPT

    @staticmethod
    def _upstream_goal(side: str, trajectory):
        goal = FollowJointTrajectory.Goal()
        target = goal.trajectory
        target.header = trajectory.header
        target.joint_names = list(BASE_JOINTS)
        indices = [trajectory.joint_names.index(joint) for joint in ARMS[side]]
        for source in trajectory.points:
            point = type(source)()
            point.time_from_start = source.time_from_start
            point.positions = [float(source.positions[index]) for index in indices]
            if len(source.velocities) == len(trajectory.joint_names):
                point.velocities = [
                    float(source.velocities[index]) for index in indices
                ]
            else:
                point.velocities = [0.0 for _ in indices]
            if len(source.accelerations) == len(trajectory.joint_names):
                point.accelerations = [
                    float(source.accelerations[index]) for index in indices
                ]
            else:
                point.accelerations = [0.0 for _ in indices]
            target.points.append(point)
        return goal

    @staticmethod
    def _wait_future(future, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.done()

    def _execute(self, side: str, goal_handle):
        with self._lock:
            generation = self._stop_generation
            self._active[side] = goal_handle
        result = FollowJointTrajectory.Result()

        error = None
        try:
            error = self._separation_precheck(
                side, goal_handle.request.trajectory
            )
        except Exception as exc:  # noqa: BLE001 - 预检失败按拒绝处理
            error = f"separation precheck failed: {exc}"
        if error is not None:
            self._precheck_reject_stamp = time.monotonic()
            self.get_logger().error(f"{side}: abort trajectory: {error}")
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = error
            goal_handle.abort()
            with self._lock:
                if self._active.get(side) is goal_handle:
                    self._active.pop(side, None)
            return result

        upstream_handle = None
        try:
            goal = self._upstream_goal(side, goal_handle.request.trajectory)
            send_future = self._upstream_clients[side].send_goal_async(goal)
            if not self._wait_future(send_future, 10.0):
                raise TimeoutError("controller goal acceptance timed out")
            upstream_handle = send_future.result()
            if upstream_handle is None or not upstream_handle.accepted:
                raise RuntimeError("upstream controller rejected the goal")
            duration = _seconds(goal.trajectory.points[-1].time_from_start)
            result_future = upstream_handle.get_result_async()
            deadline = time.monotonic() + duration + self.args.result_timeout
            while not result_future.done():
                if (
                    generation != self._stop_generation
                    or goal_handle.is_cancel_requested
                    or time.monotonic() >= deadline
                ):
                    upstream_handle.cancel_goal_async()
                    self._trigger_stop(f"{side}: peer/stop/cancel requested")
                    goal_handle.canceled()
                    result.error_code = (
                        FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                    )
                    result.error_string = "bridge stop or cancellation"
                    return result
                time.sleep(0.01)
            wrapped = result_future.result()
            if wrapped is None:
                raise RuntimeError("controller returned no result")
            upstream_result = wrapped.result
            result.error_code = upstream_result.error_code
            result.error_string = upstream_result.error_string
            if upstream_result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                self._trigger_stop(f"{side}: controller execution failed")
                goal_handle.abort()
                return result
            goal_handle.succeed()
            return result
        except Exception as error:
            self.get_logger().error(f"{side}: bridge execution failed: {error}")
            self._trigger_stop(str(error))
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = str(error)
            goal_handle.abort()
            return result
        finally:
            with self._lock:
                if self._active.get(side) is goal_handle:
                    self._active.pop(side, None)

    def _trigger_stop(self, reason: str) -> None:
        with self._lock:
            self._stop_generation += 1
            self._stopped = True
        self.get_logger().error(f"fail-closed stop requested: {reason}")

    def _stop(self, _request, response):
        self._trigger_stop("operator or planner requested stop")
        response.success = True
        response.message = (
            "all bridge trajectory goals cancelled; physical stop depends on the "
            "controller/hardware fault policy and the independent emergency stop"
        )
        return response


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-topic", default="/joint_states")
    parser.add_argument("--left-state-topic", default="/left/joint_states")
    parser.add_argument("--right-state-topic", default="/right/joint_states")
    parser.add_argument(
        "--left-action", default="/left_arm_controller/follow_joint_trajectory"
    )
    parser.add_argument(
        "--right-action", default="/right_arm_controller/follow_joint_trajectory"
    )
    parser.add_argument(
        "--left-upstream-action",
        default="/left/joint_trajectory_controller/follow_joint_trajectory",
    )
    parser.add_argument(
        "--right-upstream-action",
        default="/right/joint_trajectory_controller/follow_joint_trajectory",
    )
    parser.add_argument("--stop-service", default="/litearm_dual_arm/stop")
    parser.add_argument("--start-tolerance", type=float, default=0.08)
    parser.add_argument("--max-joint-velocity", type=float, default=0.35)
    parser.add_argument("--max-state-age", type=float, default=0.5)
    parser.add_argument("--max-state-skew", type=float, default=0.1)
    parser.add_argument("--result-timeout", type=float, default=15.0)
    parser.add_argument(
        "--min-separation",
        type=float,
        default=0.0,
        help="下发前两臂参考轨迹的最小距离阈值（m）；0 = 关闭预检",
    )
    parser.add_argument(
        "--separation-margin", type=float, default=0.01,
        help="从预检距离中扣除的网格采样误差（m）",
    )
    parser.add_argument(
        "--separation-peer-wait", type=float, default=0.2,
        help="等待对侧同一次执行轨迹的时间（s）",
    )
    parser.add_argument(
        "--separation-max-samples", type=int, default=80,
        help="预检最多采样的轨迹点数",
    )
    parser.add_argument(
        "--separation-max-points", type=int, default=400,
        help="预检模型每个 link 的碰撞网格采样点数",
    )
    parser.add_argument(
        "--robot-description-topic", default="/robot_description",
        help="预检模型来源（robot_state_publisher 的 transient local 话题）",
    )
    parser.add_argument(
        "--state-only",
        action="store_true",
        help="publish merged joint states without creating action servers",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.min_separation) or args.min_separation < 0.0:
        parser.error("--min-separation must be non-negative and finite")
    if not math.isfinite(args.separation_margin) or args.separation_margin < 0.0:
        parser.error("--separation-margin must be non-negative and finite")
    if args.min_separation > 0.0 and args.separation_margin >= args.min_separation:
        parser.error("--separation-margin must be smaller than --min-separation")
    if (
        not math.isfinite(args.separation_peer_wait)
        or args.separation_peer_wait <= 0.0
    ):
        parser.error("--separation-peer-wait must be positive and finite")
    if args.separation_max_samples < 1:
        parser.error("--separation-max-samples must be >= 1")
    if args.separation_max_points < 16:
        parser.error("--separation-max-points must be >= 16")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    node = None
    executor = None
    try:
        node = DualArmBridge(args)
        executor = MultiThreadedExecutor(num_threads=6)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
