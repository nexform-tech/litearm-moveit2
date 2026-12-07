#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dual_arm_real.launch.py — 双臂真机入口（两套 litearm_ros2_control side 栈）。

启动内容：

    robot_state_publisher   双臂 URDF（同一个 world，左右两套链）
    move_group              left_arm / right_arm / both_arms
    dual_arm_bridge.py      状态合并 + 14→7+7 轨迹转发
    dual_arm_preflight.py   只读预检（可选）
    rviz2                   双臂 MotionPlanning
    可选：两套 litearm_ros2_control side 实例（start_control:=true）

默认 execute:=false：bridge 只合并状态，MoveIt 不允许执行。要动真机必须
显式给 execute:=true，并同时满足 authorization / estop_verified /
workspace_verified / calibration.measured。

    # 外部先启动左右控制栈，再启动本 launch
    ros2 launch litearm_dual_arm dual_arm_real.launch.py

    # 由本 launch 一并启动两套 side 控制栈（两个 USB 口必须显式指定）
    ros2 launch litearm_dual_arm dual_arm_real.launch.py \
      start_control:=true \
      left_port:=/dev/serial/by-id/<left-arm> \
      right_port:=/dev/serial/by-id/<right-arm>

    # 门控执行
    ros2 launch litearm_dual_arm dual_arm_real.launch.py \
      start_control:=true \
      left_port:=/dev/serial/by-id/<left-arm> \
      right_port:=/dev/serial/by-id/<right-arm> \
      execute:=true \
      authorization:=I_UNDERSTAND_DUAL_ARM_MOTION \
      estop_verified:=true \
      workspace_verified:=true

本 launch 不替代物理急停；bridge 的 /litearm_dual_arm/stop 只是软件停止请求。
"""

from __future__ import annotations

import math
import os
import shlex
import sys

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_DOMAIN_ID = "42"
MOTION_TOKEN = "I_UNDERSTAND_DUAL_ARM_MOTION"
CARRY_METRICS_DEFAULT = "/tmp/litearm_dual_carry_real_metrics.json"
VALID_TASKS = ("none", "carry")
CARRY_START_MODES = ("ik", "config")


def _carry_arguments(
    *,
    config: str,
    scene_config: str,
    scene: str,
    output: str,
    timeout: str,
    plan_only: bool,
    ik_start: bool,
) -> list[str]:
    """组装 dual_carry_demo.py 的参数；纯函数，便于单测。"""
    arguments = [
        "--config",
        config,
        "--scene-config",
        scene_config,
        "--scene",
        scene,
        "--output",
        output,
        "--timeout",
        timeout,
    ]
    if plan_only:
        arguments.append("--plan-only")
    if ik_start:
        arguments.append("--ik-start")
    return arguments


def _parse_bool(value, fallback=False):
    if value is None:
        return fallback
    text = str(value).strip().lower()
    if text in ("1", "true", "yes", "on"):
        return True
    if text in ("0", "false", "no", "off", ""):
        return False
    return fallback


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def _prefixed_joint_limits(path):
    limits = _load_yaml(path)["joint_limits"]
    result = {}
    for side in ("left_", "right_"):
        for joint_name, values in limits.items():
            result[f"{side}{joint_name}"] = values
    return {"joint_limits": result}


def _isolation_env(domain_id, localhost_only):
    return {
        "ROS_DOMAIN_ID": str(domain_id).strip() or DEFAULT_DOMAIN_ID,
        "ROS_LOCALHOST_ONLY": "1" if _parse_bool(localhost_only, True) else "0",
    }


def _isolation_hint(domain_id, localhost_only):
    domain = str(domain_id).strip() or DEFAULT_DOMAIN_ID
    localhost = "1" if _parse_bool(localhost_only, True) else "0"
    return f"export ROS_DOMAIN_ID={domain}; export ROS_LOCALHOST_ONLY={localhost}"


def _validate_execute_gate(
    execute: bool,
    authorization: str,
    estop_verified: bool,
    workspace_verified: bool,
    calibration_measured: bool,
) -> None:
    """execute:=true 的安全门；纯函数，便于单测。"""
    if not execute:
        return
    if authorization != MOTION_TOKEN:
        raise RuntimeError(
            "execute:=true requires authorization:=" + MOTION_TOKEN
        )
    if not estop_verified:
        raise RuntimeError("execute:=true requires estop_verified:=true")
    if not workspace_verified:
        raise RuntimeError("execute:=true requires workspace_verified:=true")
    if not calibration_measured:
        raise RuntimeError(
            "execute:=true requires calibration.measured:=true in the mounts file"
        )


def _declare_arguments():
    return [
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="启动 RViz2 MotionPlanning 面板"),
        DeclareLaunchArgument(
            "mounts_file", default_value="",
            description="左右基座挂载 YAML；空 = 包内 config/dual_arm_mounts.yaml"),
        DeclareLaunchArgument(
            "scene", default_value="none",
            description="可选静态场景名；真机默认 none，dual_static 只是台架参考"),
        DeclareLaunchArgument(
            "task", default_value="none", choices=list(VALID_TASKS),
            description="启动后运行的内置任务；carry = 双臂同步搬运（默认 none）"),
        DeclareLaunchArgument(
            "task_plan_only", default_value="false",
            description="true = 即使 execute:=true，任务也只规划不执行"),
        DeclareLaunchArgument(
            "task_config", default_value="",
            description="任务配置；空 = 包内 config/dual_carry.yaml"),
        DeclareLaunchArgument(
            "task_scene", default_value="none",
            description="任务规划场景名；默认 none，dual_carry_static 只是台架参考"),
        DeclareLaunchArgument(
            "carry_start_mode", default_value="ik", choices=list(CARRY_START_MODES),
            description="carry 起始位形：ik = 现场求解；config = 用 YAML 固定解"),
        DeclareLaunchArgument(
            "task_output", default_value="",
            description="任务指标 JSON；空 = " + CARRY_METRICS_DEFAULT),
        DeclareLaunchArgument(
            "task_timeout", default_value="60.0",
            description="任务等待 MoveIt/bridge 的超时（s）"),
        # robot_padding_m：机器人相对 world 场景物体（桌面、障碍物）的碰撞膨胀。
        # ⚠ MoveIt 的 self-collision 检查走的是 unpadded collision env，而两臂
        # 互碰属于 self-collision，所以本参数【不会】让两臂保持距离；它只影响
        # 机械臂 vs 场景物体。两臂间距请用 separation_guard_min_distance。
        # 参数最终写成 robot_description_planning.default_robot_padding
        # （旧写法 planning.default_robot_padding 不会被读取）。
        DeclareLaunchArgument(
            "robot_padding_m", default_value="0.05",
            description="MoveIt 机器人相对场景物体的碰撞膨胀（m）"),
        DeclareLaunchArgument(
            "allowed_start_tolerance", default_value="0.05",
            description="MoveIt 允许的轨迹起点关节差（rad）"),
        DeclareLaunchArgument(
            "execute", default_value="false",
            description="true = 允许 bridge 执行轨迹；默认只规划"),
        DeclareLaunchArgument(
            "authorization", default_value="",
            description="execute:=true 时必须等于 " + MOTION_TOKEN),
        DeclareLaunchArgument(
            "estop_verified", default_value="false",
            description="确认独立物理急停在岗"),
        DeclareLaunchArgument(
            "workspace_verified", default_value="false",
            description="确认工作空间、工具和安装已复核"),
        DeclareLaunchArgument(
            "start_control", default_value="false",
            description="true = 本 launch 一并启动两套 side 控制栈；"
                        "false = 期望左右栈已在外部运行"),
        DeclareLaunchArgument(
            "left_port", default_value="",
            description="start_control:=true 时左臂 USB 路径"),
        DeclareLaunchArgument(
            "right_port", default_value="",
            description="start_control:=true 时右臂 USB 路径"),
        DeclareLaunchArgument(
            "clear_faults", default_value="true",
            description="转发给两套 side 控制栈：配置时清除锁存故障"),
        DeclareLaunchArgument(
            "control_stagger", default_value="3.0",
            description="start_control:=true 时右臂控制栈相对左臂延迟启动的秒数"
                        "（0 = 同时启动；错峰可避开两套栈同时发现/调用服务）"),
        DeclareLaunchArgument(
            "bridge_start_tolerance", default_value="0.08",
            description="bridge 允许的轨迹起点关节差（rad）"),
        # bridge_max_joint_velocity：bridge 接受/下发的单关节最大速度（rad/s）。
        # 修改效果：0.35 → 0.10~0.15 会显著减小跟踪误差和两套 JTC 的启动/
        # 跟踪偏差，近距动作更安全，但轨迹更慢；只在下发前做上限检查，不改变
        # 规划器本身（规划/执行速度仍受 MoveIt 与固件限幅约束）。
        DeclareLaunchArgument(
            "bridge_max_joint_velocity", default_value="0.35",
            description="bridge 允许的最大单关节速度（rad/s）"),
        DeclareLaunchArgument(
            "bridge_max_state_age", default_value="0.5",
            description="bridge 允许的关节状态最大年龄（s）"),
        DeclareLaunchArgument(
            "bridge_max_state_skew", default_value="0.1",
            description="bridge 允许的左右状态时间差（s）"),
        DeclareLaunchArgument(
            "separation_guard", default_value="true",
            description="启动实测状态的两臂最小距离守护"),
        # separation_guard_min_distance：实测状态下的运行期停车线。
        # 两臂互碰在 MoveIt 里属于 self-collision，走 unpadded 环境，
        # robot_padding_m 管不到；因此实测守护是运行期唯一的两臂间距兜底。
        # 设成希望保留的最小实测间距（例如 0.05~0.10 m）。阈值越低越贴近，
        # 留给跟踪误差的余量越小。触发后 bridge stop 是锁存的，需重启 bridge。
        DeclareLaunchArgument(
            "separation_guard_min_distance", default_value="0.03",
            description="守护触发的最小距离（m）"),
        DeclareLaunchArgument(
            "separation_guard_sampling_margin", default_value="0.01",
            description="从实测距离中扣除的网格采样误差（m），更保守"),
        DeclareLaunchArgument(
            "separation_guard_period", default_value="0.05",
            description="守护检查周期（s）"),
        DeclareLaunchArgument(
            "separation_guard_confirm", default_value="2",
            description="连续多少次越限才触发"),
        DeclareLaunchArgument(
            "separation_guard_max_state_age", default_value="0.5",
            description="守护允许的单侧状态年龄（s）"),
        DeclareLaunchArgument(
            "separation_guard_stop", default_value="true",
            description="越限时调用 bridge 的 /litearm_dual_arm/stop"),
        DeclareLaunchArgument(
            "separation_precheck", default_value="true",
            description="bridge 下发前把左右参考轨迹按时间对齐做最小距离预检；"
                        "低于 separation_precheck_min_distance 整条拒绝"),
        DeclareLaunchArgument(
            "separation_precheck_samples", default_value="80",
            description="预检最多采样的轨迹点数"),
        DeclareLaunchArgument(
            "separation_precheck_min_distance", default_value="0.03",
            description="bridge 轨迹预检的最小距离阈值（m），"
                        "独立于运行期守护的 separation_guard_min_distance"),
        DeclareLaunchArgument(
            "separation_precheck_sampling_margin", default_value="0.01",
            description="预检从距离中扣除的网格采样误差（m）"),
        DeclareLaunchArgument(
            "preflight", default_value="true",
            description="启动只读预检节点"),
        DeclareLaunchArgument(
            "preflight_timeout", default_value="30.0",
            description="预检等待控制器/状态/action/TF 的超时（s）"),
        DeclareLaunchArgument(
            "preflight_output", default_value="/tmp/litearm_dual_arm_preflight.json",
            description="预检 JSON 输出路径"),
        DeclareLaunchArgument(
            "preflight_delay", default_value="5.0",
            description="控制栈启动后等待多少秒再跑预检；start_control:=true 时"
                        "从右臂栈启动（含 control_stagger）后计时，避开 spawner "
                        "的 list_controllers 启动高峰"),
        DeclareLaunchArgument(
            "preflight_retries", default_value="1",
            description="预检非零退出后的重试次数"),
        DeclareLaunchArgument(
            "preflight_retry_delay", default_value="3.0",
            description="每次预检重试前的等待秒数"),
        DeclareLaunchArgument(
            "rviz_config", default_value="",
            description="RViz 配置；空 = 包内 rviz/dual_arm.rviz"),
        DeclareLaunchArgument(
            "log_level", default_value="info",
            description="move_group 日志级别"),
        DeclareLaunchArgument(
            "ros_domain_id", default_value=DEFAULT_DOMAIN_ID,
            description="本栈 ROS domain（刻意不是 0）"),
        DeclareLaunchArgument(
            "ros_localhost_only", default_value="true",
            description="true = 仅本机发现"),
    ]


def _positive_float(resolve, name: str) -> float:
    try:
        value = float(resolve(name))
    except ValueError as error:
        raise RuntimeError(f"{name} must be a number") from error
    if not math.isfinite(value) or value <= 0.0:
        raise RuntimeError(f"{name} must be positive and finite")
    return value


def _non_negative_float(resolve, name: str) -> float:
    try:
        value = float(resolve(name))
    except ValueError as error:
        raise RuntimeError(f"{name} must be a number") from error
    if not math.isfinite(value) or value < 0.0:
        raise RuntimeError(f"{name} must be non-negative and finite")
    return value


def _non_negative_int(resolve, name: str) -> int:
    try:
        value = int(resolve(name).strip())
    except ValueError as error:
        raise RuntimeError(f"{name} must be an integer") from error
    if value < 0:
        raise RuntimeError(f"{name} must be non-negative")
    return value


def _positive_int(resolve, name: str) -> int:
    value = _non_negative_int(resolve, name)
    if value < 1:
        raise RuntimeError(f"{name} must be positive")
    return value


def _launch_setup(context, *_args, **_kwargs):
    resolve = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731

    use_rviz = _parse_bool(resolve("use_rviz"), True)
    scene = resolve("scene").strip()
    mounts_file = resolve("mounts_file").strip()
    execute = _parse_bool(resolve("execute"), False)
    start_control = _parse_bool(resolve("start_control"), False)
    left_port = resolve("left_port").strip()
    right_port = resolve("right_port").strip()
    clear_faults = "true" if _parse_bool(resolve("clear_faults"), True) else "false"
    control_stagger = _non_negative_float(resolve, "control_stagger")
    preflight = _parse_bool(resolve("preflight"), True)
    task = resolve("task").strip().lower() or "none"
    task_plan_only = _parse_bool(resolve("task_plan_only"), False)
    task_config = resolve("task_config").strip()
    task_scene = resolve("task_scene").strip() or "none"
    carry_start_mode = resolve("carry_start_mode").strip().lower() or "ik"
    task_output = resolve("task_output").strip()
    task_timeout = _positive_float(resolve, "task_timeout")
    if task not in VALID_TASKS:
        raise RuntimeError("task must be one of " + ", ".join(VALID_TASKS))
    if carry_start_mode not in CARRY_START_MODES:
        raise RuntimeError(
            "carry_start_mode must be one of " + ", ".join(CARRY_START_MODES)
        )

    try:
        robot_padding = float(resolve("robot_padding_m"))
    except ValueError as error:
        raise RuntimeError("robot_padding_m must be a number") from error
    if not math.isfinite(robot_padding) or robot_padding < 0.0:
        raise RuntimeError("robot_padding_m must be non-negative and finite")
    allowed_start_tolerance = _positive_float(resolve, "allowed_start_tolerance")
    bridge_start_tolerance = _positive_float(resolve, "bridge_start_tolerance")
    bridge_max_joint_velocity = _positive_float(resolve, "bridge_max_joint_velocity")
    bridge_max_state_age = _positive_float(resolve, "bridge_max_state_age")
    bridge_max_state_skew = _positive_float(resolve, "bridge_max_state_skew")
    separation_guard = _parse_bool(resolve("separation_guard"), True)
    separation_guard_min_distance = _positive_float(
        resolve, "separation_guard_min_distance"
    )
    separation_guard_sampling_margin = _non_negative_float(
        resolve, "separation_guard_sampling_margin"
    )
    if separation_guard_sampling_margin >= separation_guard_min_distance:
        raise RuntimeError(
            "separation_guard_sampling_margin must be smaller than "
            "separation_guard_min_distance"
        )
    separation_guard_period = _positive_float(resolve, "separation_guard_period")
    separation_guard_confirm = _positive_int(resolve, "separation_guard_confirm")
    separation_guard_max_state_age = _positive_float(
        resolve, "separation_guard_max_state_age"
    )
    separation_guard_stop = _parse_bool(resolve("separation_guard_stop"), True)
    separation_precheck = _parse_bool(resolve("separation_precheck"), True)
    separation_precheck_samples = _positive_int(
        resolve, "separation_precheck_samples"
    )
    separation_precheck_min_distance = _positive_float(
        resolve, "separation_precheck_min_distance"
    )
    separation_precheck_sampling_margin = _non_negative_float(
        resolve, "separation_precheck_sampling_margin"
    )
    if separation_precheck_sampling_margin >= separation_precheck_min_distance:
        raise RuntimeError(
            "separation_precheck_sampling_margin must be smaller than "
            "separation_precheck_min_distance"
        )
    preflight_timeout = _positive_float(resolve, "preflight_timeout")
    preflight_delay = _non_negative_float(resolve, "preflight_delay")
    preflight_retries = _non_negative_int(resolve, "preflight_retries")
    preflight_retry_delay = _non_negative_float(resolve, "preflight_retry_delay")
    # start_control 时右臂栈本身被推迟了 control_stagger 秒，预检从最后一个
    # 控制栈启动后开始计时，避免在 spawner 还在调 list_controllers 时插进去。
    preflight_delay_effective = preflight_delay + (
        control_stagger if start_control else 0.0
    )

    dual_share = get_package_share_directory("litearm_dual_arm")
    moveit_share = get_package_share_directory("litearm_moveit_config")
    description_share = get_package_share_directory("litearm_description")
    control_share = get_package_share_directory("litearm_ros2_control")
    prefix = get_package_prefix("litearm_dual_arm")
    executable_dir = os.path.join(prefix, "lib", "litearm_dual_arm")

    generator = os.path.join(executable_dir, "generate_dual_arm_model.py")
    source_urdf = os.path.join(description_share, "urdf", "litearm_description.urdf")
    source_srdf = os.path.join(moveit_share, "config", "litearm.srdf")
    mounts = mounts_file or os.path.join(dual_share, "config", "dual_arm_mounts.yaml")
    if not os.path.isfile(mounts):
        raise RuntimeError(
            f"mounts_file not found: {mounts!r}; pass the full path to a mounts "
            "YAML, e.g. "
            f"{os.path.join(dual_share, 'config', 'dual_arm_mounts_bench.yaml')}"
        )
    scene_config = os.path.join(dual_share, "config", "dual_scenes.yaml")
    mounts_config = _load_yaml(mounts)
    calibration_measured = bool(
        (mounts_config.get("calibration") or {}).get("measured", False)
    )

    _validate_execute_gate(
        execute,
        resolve("authorization").strip(),
        _parse_bool(resolve("estop_verified"), False),
        _parse_bool(resolve("workspace_verified"), False),
        calibration_measured,
    )
    if start_control and (not left_port or not right_port):
        raise RuntimeError(
            "start_control:=true requires left_port and right_port; use "
            "/dev/serial/by-id/ paths so the two boards cannot be swapped"
        )

    def description_command(mode):
        return Command(
            [
                sys.executable,
                " ",
                shlex.quote(generator),
                " --mode ",
                mode,
                " --source-urdf ",
                shlex.quote(source_urdf),
                " --source-srdf ",
                shlex.quote(source_srdf),
                " --mounts ",
                shlex.quote(mounts),
            ]
        )

    robot_description = ParameterValue(description_command("urdf"), value_type=str)
    robot_description_semantic = ParameterValue(
        description_command("srdf"), value_type=str
    )
    robot_description_kinematics = _load_yaml(
        os.path.join(dual_share, "config", "dual_kinematics.yaml")
    )
    robot_description_planning = _prefixed_joint_limits(
        os.path.join(moveit_share, "config", "joint_limits.yaml")
    )
    # move_group 的 PlanningSceneMonitor::configureDefaultPadding 读取的是
    # "<robot_description>_planning.default_robot_padding"，即
    # robot_description_planning.default_robot_padding。放在 "planning" 下
    # 不会生效（曾是本 launch 的一个静默 bug，碰撞 padding 实际为 0）。
    robot_description_planning["default_robot_padding"] = robot_padding
    ompl = _load_yaml(os.path.join(dual_share, "config", "dual_ompl.yaml"))

    domain_id = resolve("ros_domain_id").strip() or DEFAULT_DOMAIN_ID
    localhost_only = resolve("ros_localhost_only")
    env = _isolation_env(domain_id, localhost_only)

    parameters = {
        "robot_description": robot_description,
        "robot_description_semantic": robot_description_semantic,
        "robot_description_kinematics": robot_description_kinematics,
        "robot_description_planning": robot_description_planning,
        "planning": {"default_robot_padding": robot_padding},  # 兼容旧配置；MoveIt 实际读取上面的 key
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "planning_scene_monitor": {
            "publish_planning_scene": True,
            "publish_geometry_updates": True,
            "publish_state_updates": True,
            "publish_transforms_updates": True,
        },
        "trajectory_execution": {
            "execution_duration_monitoring": True,
            "allowed_execution_duration_scaling": 2.0,
            "allowed_goal_duration_margin": 1.0,
            "allowed_start_tolerance": allowed_start_tolerance,
        },
        "moveit_manage_controllers": False,
        "allow_trajectory_execution": execute,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    parameters.update(
        _load_yaml(os.path.join(dual_share, "config", "dual_controllers.yaml"))
    )

    actions = []

    if start_control:
        control_launch = os.path.join(
            control_share, "launch", "litearm_control.launch.py"
        )
        for index, (side, port) in enumerate(
            (("left", left_port), ("right", right_port))
        ):
            include = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(control_launch),
                launch_arguments={
                    "side": side,
                    "port": port,
                    "start_robot_state_publisher": "false",
                    "clear_faults": clear_faults,
                    "ros_domain_id": domain_id,
                    "ros_localhost_only": localhost_only,
                }.items(),
            )
            if index and control_stagger > 0.0:
                actions.append(
                    TimerAction(period=control_stagger, actions=[include])
                )
            else:
                actions.append(include)

    bridge_separation_arguments = []
    if separation_precheck and execute:
        bridge_separation_arguments = [
            "--min-separation", str(separation_precheck_min_distance),
            "--separation-margin", str(separation_precheck_sampling_margin),
            "--separation-max-samples", str(separation_precheck_samples),
            "--separation-max-points", "400",
            "--robot-description-topic", "/robot_description",
        ]

    actions.extend(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                additional_env=env,
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                additional_env=env,
                parameters=[parameters],
                arguments=["--ros-args", "--log-level", resolve("log_level")],
            ),
            Node(
                executable=os.path.join(executable_dir, "dual_arm_bridge.py"),
                name="litearm_dual_arm_bridge",
                output="screen",
                additional_env=env,
                arguments=[
                    "--start-tolerance",
                    str(bridge_start_tolerance),
                    "--max-joint-velocity",
                    str(bridge_max_joint_velocity),
                    "--max-state-age",
                    str(bridge_max_state_age),
                    "--max-state-skew",
                    str(bridge_max_state_skew),
                ]
                + bridge_separation_arguments
                + ([] if execute else ["--state-only"]),
            ),
        ]
    )

    # 实测状态的最小距离守护：MoveIt 检查的是规划参考轨迹，JTC 的跟踪误差
    # 和两套独立控制器的毫秒级不同步可能在近距动作里吃掉规划余量。只有
    # execute:=true 时才真正触发 bridge 的 fail-closed stop；只规划模式
    # （bridge 是 state-only，没有 stop 服务）退化为只记录日志。
    if separation_guard:
        guard_stop = separation_guard_stop and execute
        guard_arguments = [
            "--left-state-topic", "/left/joint_states",
            "--right-state-topic", "/right/joint_states",
            "--robot-description-topic", "/robot_description",
            "--min-distance", str(separation_guard_min_distance),
            "--sampling-margin", str(separation_guard_sampling_margin),
            "--period", str(separation_guard_period),
            "--confirm-samples", str(separation_guard_confirm),
            "--max-state-age", str(separation_guard_max_state_age),
            "--stop-service", "/litearm_dual_arm/stop",
            "--status-topic", "/litearm_dual_arm/separation",
            "--stop-on-violation" if guard_stop else "--no-stop-on-violation",
        ]
        actions.append(
            Node(
                executable=os.path.join(
                    executable_dir, "dual_arm_separation_guard.py"
                ),
                name="litearm_dual_arm_separation_guard",
                output="screen",
                additional_env=env,
                arguments=guard_arguments,
            )
        )

    task_plan_only_effective = (not execute) or task_plan_only
    if task == "carry":
        carry_config = task_config or os.path.join(
            dual_share, "config", "dual_carry.yaml"
        )
        actions.append(
            Node(
                executable=os.path.join(executable_dir, "dual_carry_demo.py"),
                name="litearm_dual_carry_demo",
                output="screen",
                additional_env=env,
                arguments=_carry_arguments(
                    config=carry_config,
                    scene_config=scene_config,
                    scene=task_scene,
                    output=task_output or CARRY_METRICS_DEFAULT,
                    timeout=str(task_timeout),
                    plan_only=task_plan_only_effective,
                    ik_start=(carry_start_mode == "ik"),
                ),
            )
        )

    if preflight:
        preflight_output = (
            resolve("preflight_output").strip()
            or "/tmp/litearm_dual_arm_preflight.json"
        )
        preflight_arguments = [
            "--left-namespace",
            "/left",
            "--right-namespace",
            "/right",
            "--timeout",
            str(preflight_timeout),
            "--max-state-age",
            str(bridge_max_state_age),
            "--output",
            preflight_output,
        ]
        if execute:
            preflight_arguments.append("--require-actions")

        retries_left = {"count": preflight_retries}

        def _preflight_entities(delay):
            """构造一次预检运行；失败时按 preflight_retries 重新排程。"""
            node = Node(
                executable=os.path.join(executable_dir, "dual_arm_preflight.py"),
                name="litearm_dual_arm_preflight",
                output="screen",
                additional_env=env,
                arguments=preflight_arguments,
            )
            entities = (
                [TimerAction(period=delay, actions=[node])]
                if delay > 0.0
                else [node]
            )

            def _on_exit(event, _context):
                if event.returncode == 0:
                    return None
                if retries_left["count"] <= 0:
                    return [
                        LogInfo(
                            msg=(
                                "  ✗ preflight failed; no retries left "
                                f"(details: {preflight_output})"
                            )
                        )
                    ]
                retries_left["count"] -= 1
                return [
                    LogInfo(
                        msg=(
                            "  ↻ preflight exited with "
                            f"{event.returncode}; retrying in "
                            f"{preflight_retry_delay:.1f}s"
                        )
                    )
                ] + _preflight_entities(preflight_retry_delay)

            entities.append(
                RegisterEventHandler(
                    OnProcessExit(target_action=node, on_exit=_on_exit)
                )
            )
            return entities

        actions.extend(_preflight_entities(preflight_delay_effective))

    if task == "none" and scene and scene.lower() not in ("none", "off", "false"):
        actions.append(
            Node(
                executable=os.path.join(executable_dir, "dual_arm_scene.py"),
                name="litearm_dual_arm_scene",
                output="screen",
                additional_env=env,
                arguments=[
                    "--config",
                    scene_config,
                    "--scene",
                    scene,
                    "--timeout",
                    "90.0",
                ],
            )
        )
    elif task != "none" and scene and scene.lower() not in ("none", "off", "false"):
        actions.append(
            LogInfo(
                msg=(
                    f"  ⚠ task:={task} 已启用，忽略通用 scene:={scene}；"
                    f"任务场景由 task_scene:={task_scene} 控制"
                )
            )
        )

    if use_rviz:
        rviz_config = resolve("rviz_config").strip() or os.path.join(
            dual_share, "rviz", "dual_arm.rviz"
        )
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                output="log",
                additional_env=env,
                parameters=[
                    {"robot_description": robot_description},
                    {"robot_description_semantic": robot_description_semantic},
                    {"robot_description_kinematics": robot_description_kinematics},
                    {"robot_description_planning": robot_description_planning},
                    {"planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl"},
                    {"ompl": ompl},
                ],
            )
        )

    control_note = (
        f"started here (side:=left/right, stagger {control_stagger:.1f}s)"
        if start_control
        else "expected externally on /left and /right"
    )
    preflight_note = (
        f"on (delay {preflight_delay_effective:.1f}s, "
        f"retries {preflight_retries})"
        if preflight
        else "off"
    )
    separation_note = (
        f"on (min {separation_guard_min_distance:.3f}m, "
        f"{1.0 / separation_guard_period:.0f}Hz, "
        f"stop={'yes' if separation_guard_stop and execute else 'no'})"
        if separation_guard
        else "off"
    )
    precheck_note = (
        f"on (min {separation_precheck_min_distance:.3f}m, "
        f"margin {separation_precheck_sampling_margin:.3f}m, "
        f"{separation_precheck_samples} samples)"
        if separation_precheck and execute
        else "off"
    )
    task_note = (
        f"carry (plan_only={task_plan_only_effective}, scene={task_scene}, "
        f"start={carry_start_mode})"
        if task == "carry"
        else task
    )
    actions.insert(
        0,
        LogInfo(
            msg=(
                "──────── litearm dual arm (real) ────────\n"
                "  groups: left_arm, right_arm, both_arms\n"
                f"  mounts: {mounts}\n"
                f"  calibration.measured: {calibration_measured}\n"
                f"  control stacks: {control_note}\n"
                f"  task: {task_note}\n"
                f"  execute: {'ENABLED' if execute else 'disabled (plan only)'}\n"
                f"  bridge: {'execution' if execute else 'state-only'}\n"
                f"  separation guard: {separation_note}\n"
                f"  separation precheck: {precheck_note}\n"
                f"  preflight: {preflight_note}\n"
                "  ⚠ Physical emergency stop remains the independent safety "
                "measure.\n"
                "  ⚠ This launch fixes the ROS domain. In your own terminal run:\n"
                f"        {_isolation_hint(domain_id, localhost_only)}\n"
                "──────────────────────────────────────────"
            )
        ),
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        _declare_arguments() + [OpaqueFunction(function=_launch_setup)]
    )
