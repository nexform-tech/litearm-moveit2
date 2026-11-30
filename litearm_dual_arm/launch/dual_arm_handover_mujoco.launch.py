#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dual_arm_handover_mujoco.launch.py — 夹爪交接 + 重定向的 MuJoCo 入口。

启动内容：

    robot_state_publisher   双臂 + LiteGrip（同一个 world）
    move_group              left_arm / right_arm / both_arms + 夹爪组
    dual_arm_mujoco.py      MuJoCo 物理、两路臂 action、两路夹爪 action、状态
    dual_handover_demo.py   交接 + 180° 重定向任务（task:=regrasp）
    rviz2                   可选

与 dual_arm_sim.launch.py 的区别：执行走 MuJoCo 物理，不是确定性 sim；
Planning Scene 里会维护 AttachedCollisionObject。

    ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py
    ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py use_rviz:=false
    ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py task:=none
    ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py execute:=false
    ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py viewer:=true
"""

from __future__ import annotations

import math
import os
import shlex
import sys

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_DOMAIN_ID = "42"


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


def _declare_arguments():
    return [
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="启动 RViz2 MotionPlanning 面板"),
        DeclareLaunchArgument("mounts_file", default_value="",
                              description="左右挂载 + LiteGrip 工具；空 = 包内 "
                                          "config/dual_arm_mounts_litegrip.yaml"),
        DeclareLaunchArgument("scene_config", default_value="",
                              description="交接工位 YAML；空 = 包内 "
                                          "config/dual_handover_scenes.yaml"),
        DeclareLaunchArgument("scene", default_value="handover_static",
                              description="要应用的场景名"),
        DeclareLaunchArgument("task", default_value="regrasp",
                              choices=["regrasp", "none"],
                              description="启动后运行交接+180°重定向任务"),
        DeclareLaunchArgument("execute", default_value="true",
                              description="true = 任务执行 MuJoCo；false = 只规划"),
        DeclareLaunchArgument("task_plan_only", default_value="false",
                              description="true = 任务只规划（覆盖 execute）"),
        DeclareLaunchArgument("task_output", default_value="/tmp/litearm_dual_handover_metrics.json",
                              description="任务指标 JSON 路径"),
        DeclareLaunchArgument("task_timeout", default_value="90.0",
                              description="任务等待 MoveIt/MuJoCo 的超时（s）"),
        DeclareLaunchArgument("viewer", default_value="false",
                              description="打开 MuJoCo 被动查看器"),
        DeclareLaunchArgument("publish_rate", default_value="100.0",
                              description="MuJoCo /joint_states 发布频率（Hz）"),
        DeclareLaunchArgument("initial_positions", default_value="",
                              description="16 个初始关节角，逗号分隔；空 = 臂零位、夹爪全开"),
        DeclareLaunchArgument("robot_padding_m", default_value="0.01",
                              description="MoveIt 机器人碰撞体统一膨胀（m）"),
        DeclareLaunchArgument("allowed_start_tolerance", default_value="0.05",
                              description="MoveIt 允许的轨迹起点关节差（rad）"),
        DeclareLaunchArgument("log_level", default_value="info",
                              description="move_group 日志级别"),
        DeclareLaunchArgument("rviz_config", default_value="",
                              description="RViz 配置；空 = 包内 rviz/dual_arm.rviz"),
        DeclareLaunchArgument("ros_domain_id", default_value=DEFAULT_DOMAIN_ID,
                              description="本栈 ROS domain（刻意不是 0）"),
        DeclareLaunchArgument("ros_localhost_only", default_value="true",
                              description="true = 仅本机发现"),
    ]


def _launch_setup(context, *_args, **_kwargs):
    resolve = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731

    use_rviz = _parse_bool(resolve("use_rviz"), True)
    execute = _parse_bool(resolve("execute"), True)
    task = resolve("task").strip().lower() or "none"
    task_plan_only = _parse_bool(resolve("task_plan_only"), False)
    viewer = _parse_bool(resolve("viewer"), False)
    scene = resolve("scene").strip() or "handover_static"

    robot_padding = float(resolve("robot_padding_m"))
    if not math.isfinite(robot_padding) or robot_padding < 0.0:
        raise RuntimeError("robot_padding_m must be non-negative and finite")
    allowed_start_tolerance = float(resolve("allowed_start_tolerance"))
    if not math.isfinite(allowed_start_tolerance) or allowed_start_tolerance <= 0.0:
        raise RuntimeError("allowed_start_tolerance must be positive and finite")
    publish_rate = float(resolve("publish_rate"))
    if not math.isfinite(publish_rate) or publish_rate <= 0.0:
        raise RuntimeError("publish_rate must be positive and finite")
    task_timeout = float(resolve("task_timeout"))
    if not math.isfinite(task_timeout) or task_timeout <= 0.0:
        raise RuntimeError("task_timeout must be positive and finite")

    dual_share = get_package_share_directory("litearm_dual_arm")
    moveit_share = get_package_share_directory("litearm_moveit_config")
    description_share = get_package_share_directory("litearm_description")
    prefix = get_package_prefix("litearm_dual_arm")
    executable_dir = os.path.join(prefix, "lib", "litearm_dual_arm")

    generator = os.path.join(executable_dir, "generate_dual_arm_model.py")
    source_urdf = os.path.join(description_share, "urdf", "litearm_description.urdf")
    source_srdf = os.path.join(moveit_share, "config", "litearm.srdf")
    mounts = resolve("mounts_file").strip() or os.path.join(
        dual_share, "config", "dual_arm_mounts_litegrip.yaml"
    )
    scene_config = resolve("scene_config").strip() or os.path.join(
        dual_share, "config", "dual_handover_scenes.yaml"
    )
    task_config = os.path.join(dual_share, "config", "dual_handover.yaml")
    task_output = resolve("task_output").strip()
    initial_positions = resolve("initial_positions").strip()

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
    ompl = _load_yaml(os.path.join(dual_share, "config", "dual_ompl.yaml"))

    domain_id = resolve("ros_domain_id").strip() or DEFAULT_DOMAIN_ID
    localhost_only = resolve("ros_localhost_only")
    env = _isolation_env(domain_id, localhost_only)

    parameters = {
        "robot_description": robot_description,
        "robot_description_semantic": robot_description_semantic,
        "robot_description_kinematics": robot_description_kinematics,
        "robot_description_planning": robot_description_planning,
        "planning": {"default_robot_padding": robot_padding},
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

    actions = [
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
            executable=os.path.join(executable_dir, "dual_arm_mujoco.py"),
            name="litearm_dual_arm_mujoco",
            output="screen",
            additional_env=env,
            arguments=[
                "--source-urdf", source_urdf,
                "--source-srdf", source_srdf,
                "--mounts", mounts,
                "--scene-config", scene_config,
                "--scene", scene,
                "--publish-rate", str(publish_rate),
            ]
            + (["--initial-positions", initial_positions] if initial_positions else [])
            + (["--viewer"] if viewer else []),
        ),
    ]

    if task != "none":
        task_arguments = [
            "--config", task_config,
            "--scene-config", scene_config,
            "--output", task_output,
            "--timeout", str(task_timeout),
        ]
        if (not execute) or task_plan_only:
            task_arguments.append("--plan-only")
        actions.append(
            Node(
                executable=os.path.join(executable_dir, "dual_handover_demo.py"),
                name="litearm_dual_handover_demo",
                output="screen",
                additional_env=env,
                arguments=task_arguments,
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

    actions.insert(
        0,
        LogInfo(
            msg=(
                "──────── litearm dual arm handover (MuJoCo) ────────\n"
                "  groups: left_arm, right_arm, both_arms, left/right_gripper\n"
                f"  mounts: {mounts}\n"
                f"  scene: {scene} ({scene_config})\n"
                f"  task: {task} execute={execute}\n"
                f"  MuJoCo viewer: {viewer}\n"
                "  ⚠ 物理仿真不是真机；真机执行仍需标定/授权/急停。\n"
                "  ⚠ 本 launch 固定 ROS domain，在自己的终端里执行：\n"
                f"        {_isolation_hint(domain_id, localhost_only)}\n"
                "──────────────────────────────────────────────────"
            )
        ),
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        _declare_arguments() + [OpaqueFunction(function=_launch_setup)]
    )
