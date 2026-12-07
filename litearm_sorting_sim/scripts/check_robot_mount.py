#!/usr/bin/python3
"""源码树便捷入口；安装后推荐 `ros2 run litearm_sorting_sim check_sorting_mount`。"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

from litearm_sorting_sim.check_mount import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
