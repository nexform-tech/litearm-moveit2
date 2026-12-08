#!/usr/bin/python3
"""源码树便捷入口；安装后推荐 `ros2 run litearm_sorting_sim check_sorting_mount`。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# check_mount.py 本身只做离屏渲染，并在导入 MuJoCo 前自行设置 MUJOCO_GL=egl。
from litearm_sorting_sim.check_mount import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
