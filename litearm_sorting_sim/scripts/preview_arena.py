#!/usr/bin/python3
"""源码树便捷入口；安装后推荐 `ros2 run litearm_sorting_sim preview_sorting_arena`。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# 不要在这里强制 MUJOCO_GL=egl：preview.py 会按 DISPLAY/--headless 选择后端。
from litearm_sorting_sim.preview import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
