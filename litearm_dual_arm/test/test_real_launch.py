"""真机双臂 launch 的安全门与参数测试。"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest
from launch.actions import DeclareLaunchArgument


ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / "launch" / "dual_arm_real.launch.py"


def _launch_module():
    spec = importlib.util.spec_from_file_location("dual_arm_real_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_execute_gate_requires_all_safety_confirmations():
    module = _launch_module()
    with pytest.raises(RuntimeError, match="authorization"):
        module._validate_execute_gate(True, "", True, True, True)
    with pytest.raises(RuntimeError, match="estop"):
        module._validate_execute_gate(True, module.MOTION_TOKEN, False, True, True)
    with pytest.raises(RuntimeError, match="workspace"):
        module._validate_execute_gate(True, module.MOTION_TOKEN, True, False, True)
    with pytest.raises(RuntimeError, match="measured"):
        module._validate_execute_gate(True, module.MOTION_TOKEN, True, True, False)
    module._validate_execute_gate(
        True, module.MOTION_TOKEN, True, True, True
    )


def test_plan_only_needs_no_execute_gate():
    module = _launch_module()
    module._validate_execute_gate(False, "", False, False, False)


def test_real_launch_declares_safety_and_control_arguments():
    description = _launch_module().generate_launch_description()
    names = {
        entity.name
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert {
        "execute",
        "authorization",
        "estop_verified",
        "workspace_verified",
        "start_control",
        "left_port",
        "right_port",
        "control_stagger",
        "separation_guard",
        "separation_guard_min_distance",
        "separation_guard_sampling_margin",
        "separation_guard_period",
        "separation_guard_confirm",
        "separation_guard_max_state_age",
        "separation_guard_stop",
        "separation_precheck",
        "separation_precheck_samples",
        "separation_precheck_min_distance",
        "separation_precheck_sampling_margin",
        "preflight",
        "preflight_delay",
        "preflight_retries",
        "preflight_retry_delay",
        "bridge_start_tolerance",
        "bridge_max_joint_velocity",
        "mounts_file",
        "scene",
        "task",
        "task_plan_only",
        "task_config",
        "task_scene",
        "carry_start_mode",
        "task_output",
        "task_timeout",
        "ros_domain_id",
        "ros_localhost_only",
    } <= names


def test_carry_arguments_cover_real_machine_overrides():
    module = _launch_module()
    arguments = module._carry_arguments(
        config="/tmp/carry.yaml",
        scene_config="/tmp/scenes.yaml",
        scene="none",
        output="/tmp/metrics.json",
        timeout="45.0",
        plan_only=True,
        ik_start=True,
    )
    assert arguments[:10] == [
        "--config", "/tmp/carry.yaml",
        "--scene-config", "/tmp/scenes.yaml",
        "--scene", "none",
        "--output", "/tmp/metrics.json",
        "--timeout", "45.0",
    ]
    assert "--plan-only" in arguments
    assert "--ik-start" in arguments

    execute_arguments = module._carry_arguments(
        config="c", scene_config="s", scene="none",
        output="o", timeout="1.0", plan_only=False, ik_start=False,
    )
    assert "--plan-only" not in execute_arguments
    assert "--ik-start" not in execute_arguments


def test_real_launch_is_plan_only_by_default_and_uses_state_only_bridge():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '"execute", default_value="false"' in text
    assert '"allow_trajectory_execution": execute' in text
    assert '[] if execute else ["--state-only"]' in text
    assert "dual_arm_preflight.py" in text
    assert "dual_arm_bridge.py" in text


def test_real_launch_starts_no_simulator():
    text = LAUNCH.read_text(encoding="utf-8")
    assert "dual_arm_sim.py" not in text


def test_real_launch_can_run_carry_task():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '"task", default_value="none"' in text
    assert '"task_plan_only", default_value="false"' in text
    assert '"carry_start_mode", default_value="ik"' in text
    assert "dual_carry_demo.py" in text
    # 任务自己注入场景，避免和通用场景节点叠加。
    assert 'if task == "none" and scene' in text
    # 只规划入口不能建 action server；真机默认 execute:=false。
    assert "task_plan_only_effective = (not execute) or task_plan_only" in text


def test_non_negative_argument_helpers():
    module = _launch_module()
    values = {"zero": "0", "delay": "2.5", "retries": "2"}

    def resolve(name):
        return values[name]

    assert module._non_negative_float(resolve, "zero") == 0.0
    assert module._non_negative_float(resolve, "delay") == 2.5
    assert module._non_negative_int(resolve, "retries") == 2
    with pytest.raises(RuntimeError, match="non-negative"):
        module._non_negative_float(lambda name: "-0.1", "delay")
    with pytest.raises(RuntimeError, match="integer"):
        module._non_negative_int(lambda name: "1.5", "retries")
    with pytest.raises(RuntimeError, match="non-negative"):
        module._non_negative_int(lambda name: "-1", "retries")


def test_real_launch_wires_separation_guard():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '"separation_guard", default_value="true"' in text
    assert "dual_arm_separation_guard.py" in text
    assert '"/litearm_dual_arm/stop"' in text
    assert '"/litearm_dual_arm/separation"' in text
    assert '"--stop-on-violation" if guard_stop else "--no-stop-on-violation"' in text
    # 只规划模式（bridge 是 state-only，没有 stop 服务）不触发 stop。
    assert "guard_stop = separation_guard_stop and execute" in text


def test_real_launch_wires_bridge_separation_precheck():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '"separation_precheck", default_value="true"' in text
    assert '"separation_precheck_samples", default_value="80"' in text
    assert '"separation_precheck_min_distance", default_value="0.03"' in text
    assert '"separation_precheck_sampling_margin", default_value="0.01"' in text
    # 预检和运行期守护使用各自独立的阈值。
    assert '"--min-separation", str(separation_precheck_min_distance)' in text
    assert '"--separation-margin", str(separation_precheck_sampling_margin)' in text
    assert '"--min-distance", str(separation_guard_min_distance)' in text
    assert '"--sampling-margin", str(separation_guard_sampling_margin)' in text
    assert "if separation_precheck and execute:" in text


def test_real_launch_staggers_control_stacks_and_delays_preflight():
    text = LAUNCH.read_text(encoding="utf-8")
    # 两侧控制栈错峰：第二套 side 栈（右臂）被 TimerAction 推迟。
    assert '"control_stagger", default_value="3.0"' in text
    assert "TimerAction(period=control_stagger" in text
    # 预检延迟到 spawner 高峰之后，失败按次数重试。
    assert '"preflight_delay", default_value=' in text
    assert '"preflight_retries", default_value=' in text
    assert '"preflight_retry_delay", default_value=' in text
    assert "OnProcessExit(target_action=node, on_exit=_on_exit)" in text
    assert "retries_left[\"count\"] -= 1" in text
