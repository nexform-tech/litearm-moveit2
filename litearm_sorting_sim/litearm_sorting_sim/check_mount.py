#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""check_sorting_mount — 校验机器人配置/模型合规性并导出双腕首帧。"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", default=None)
    parser.add_argument("--backend", choices=["auto", "mujoco", "isaac"], default="mujoco",
                        help="本包只实现 MuJoCo；isaac 会拒绝")
    parser.add_argument("--mode", choices=["color", "shape"], default="color")
    parser.add_argument("--stage", choices=["prelim", "final"], default="prelim")
    parser.add_argument("--save-dir", default="outputs/mount_check")
    args = parser.parse_args(argv)
    if args.backend == "isaac":
        parser.error("本包只实现 MuJoCo 后端；请使用 --backend mujoco")
    os.environ.setdefault("MUJOCO_GL", "egl")

    try:
        from .arena.layout import REPO_ROOT, load_arena_config
        from .arena.robot_mount import load_robot_config, validate_robot_config
    except ImportError:
        from arena.layout import REPO_ROOT, load_arena_config
        from arena.robot_mount import load_robot_config, validate_robot_config

    robot = args.robot or str(Path(REPO_ROOT) / "configs" / "litearm_litegrip.yaml")
    layout, _ = load_arena_config()
    cfg = load_robot_config(robot)
    errors = validate_robot_config(cfg, layout)
    if errors:
        print("[FAIL]")
        for e in errors:
            print("  -", e)
        return 1
    print(f"[INFO] 静态检查通过: {cfg.name}")
    from PIL import Image

    try:
        from .arena.mujoco_env import MujocoSortingArenaEnv
    except ImportError:
        from arena.mujoco_env import MujocoSortingArenaEnv

    env = MujocoSortingArenaEnv(robot_config_path=robot, mode=args.mode, stage=args.stage)
    try:
        obs = env.get_observations()
        out = Path(args.save_dir)
        out.mkdir(parents=True, exist_ok=True)
        for name, data in obs["cameras"].items():
            Image.fromarray(data["rgb"]).save(out / f"{name}_rgb.png")
            print(f"[OK] {out / (name + '_rgb.png')} depth={'depth' in data}")
        for name, img in env.render_spectator_views().items():
            Image.fromarray(img).save(out / f"spectator_{name}.png")
        print(f"[PASS] 实例化与双腕相机检查通过: {out}")
    finally:
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
