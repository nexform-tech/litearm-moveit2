#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""preview_sorting_arena — 打开标准 MuJoCo 场地预览（默认实时窗口）。"""

from __future__ import annotations

import argparse
import os
import time
from pathlib import Path


def _setup_viewer_camera(viewer) -> None:
    try:
        viewer.cam.lookat[:] = [0.0, 0.225, 0.78]
        viewer.cam.distance = 1.9
        viewer.cam.azimuth = 0.0
        viewer.cam.elevation = -35.0
    except Exception:
        pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["auto", "mujoco", "isaac"], default="mujoco",
                        help="本包只实现 MuJoCo；isaac 会拒绝")
    parser.add_argument("--mode", choices=["color", "shape"], default="color")
    parser.add_argument("--stage", choices=["prelim", "final"], default="prelim")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--save-dir", default=None, help="额外保存旁观视角 PNG")
    parser.add_argument("--headless", action="store_true", help="不打开窗口，只导出 PNG")
    args = parser.parse_args(argv)
    if args.backend == "isaac":
        parser.error("本包只实现 MuJoCo 后端；请使用 --backend mujoco")
    if not args.headless and not os.environ.get("DISPLAY"):
        parser.error("没有 DISPLAY，无法打开 MuJoCo 查看器；请加 --headless --save-dir")
    if args.headless and not os.environ.get("DISPLAY"):
        os.environ.setdefault("MUJOCO_GL", "egl")

    try:
        from .arena.mujoco_env import MujocoSortingArenaEnv
    except ImportError:
        from arena.mujoco_env import MujocoSortingArenaEnv

    env = MujocoSortingArenaEnv(robot_config_path=None, seed=args.seed, mode=args.mode, stage=args.stage)
    try:
        print(f"[arena] mode={args.mode} stage={args.stage} seed={args.seed}")
        if args.save_dir:
            from PIL import Image

            out = Path(args.save_dir)
            out.mkdir(parents=True, exist_ok=True)
            for name, img in env.render_spectator_views().items():
                path = out / f"arena_{args.mode}_{args.stage}_{name}.png"
                Image.fromarray(img).save(path)
                print(f"[arena] saved {path}")
        if args.headless:
            return 0
        import mujoco.viewer

        print("[arena] 关闭 MuJoCo 窗口退出。可拖动鼠标旋转/缩放。")
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            _setup_viewer_camera(viewer)
            while viewer.is_running():
                env.step(substeps=1, render=False)
                viewer.sync()
                time.sleep(env.dt)
        return 0
    finally:
        env.close()


if __name__ == "__main__":
    raise SystemExit(main())
