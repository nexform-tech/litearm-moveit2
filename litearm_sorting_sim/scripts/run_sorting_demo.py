#!/usr/bin/python3
"""源码树便捷入口；安装后推荐 `ros2 run litearm_sorting_sim run_sorting_demo`。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# 不要在这里强制 MUJOCO_GL=egl：cli.py 会按 DISPLAY/--viewer 决定用 GLFW 还是 EGL。
from litearm_sorting_sim.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
