#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""run_sorting_demo — 启动标准 MuJoCo 场地并执行视觉分拣线任务。"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path


def _default_robot_config() -> str:
    try:
        from .arena.layout import REPO_ROOT
    except ImportError:
        from arena.layout import REPO_ROOT

    return str(Path(REPO_ROOT) / "configs" / "litearm_litegrip.yaml")


def _setup_viewer_camera(viewer) -> None:
    """把 MuJoCo 被动查看器放到台面全景（用户仍可拖动）。"""
    try:
        viewer.cam.lookat[:] = [0.0, 0.225, 0.78]
        viewer.cam.distance = 1.9
        viewer.cam.azimuth = 0.0
        viewer.cam.elevation = -35.0
    except Exception:
        pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", default=None, help="robot_config.yaml；默认包内 litearm_litegrip.yaml")
    parser.add_argument("--backend", choices=["auto", "mujoco", "isaac"], default="mujoco",
                        help="本包只实现 MuJoCo；isaac 会拒绝")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--mode", choices=["color", "shape"], default="color")
    parser.add_argument("--stage", choices=["prelim", "final"], default="prelim")
    parser.add_argument("--max-parts", type=int, default=None, help="只做前 N 个小件（调试）")
    parser.add_argument("--no-bars", action="store_true", help="不做大件交接")
    parser.add_argument("--video", default=None, help="输出 mp4 路径（旁观视角，离屏渲染）")
    parser.add_argument("--viewer", action="store_true", help="打开 MuJoCo 实时查看器（需要 DISPLAY）")
    parser.add_argument("--show-cameras", action="store_true",
                        help="实时显示双腕相机 RGB 窗口（q/ESC 中止，需要 DISPLAY）")
    parser.add_argument("--headless", action="store_true", help="强制无窗口（与 --viewer 互斥）")
    parser.add_argument("--quiet", action="store_true")
    args, _ = parser.parse_known_args(argv)
    if args.backend == "isaac":
        parser.error("本包只实现 MuJoCo 后端；请使用 --backend mujoco")
    if args.viewer and args.headless:
        parser.error("--viewer 与 --headless 只能选一个")
    if args.show_cameras and args.headless:
        parser.error("--show-cameras 与 --headless 只能选一个")

    want_viewer = bool(args.viewer and not args.headless)
    if want_viewer and not os.environ.get("DISPLAY"):
        parser.error("没有 DISPLAY，无法打开 MuJoCo 查看器；请用 --video 导出离屏视频")
    if args.show_cameras and not os.environ.get("DISPLAY"):
        parser.error("没有 DISPLAY，无法打开腕相机窗口")
    # 离屏渲染在无显示器环境用 EGL；有显示器且要看实时窗口时不要强制 EGL，
    # 否则 GLFW 窗口拿不到 GL 上下文。
    if not want_viewer and not os.environ.get("DISPLAY"):
        os.environ.setdefault("MUJOCO_GL", "egl")

    try:
        from .arena.mujoco_env import MujocoSortingArenaEnv
        from .task import SortingTask
    except ImportError:
        from arena.mujoco_env import MujocoSortingArenaEnv
        from task import SortingTask

    robot = args.robot or _default_robot_config()
    env = MujocoSortingArenaEnv(
        robot_config_path=robot, seed=args.seed, mode=args.mode, stage=args.stage
    )
    viewer = None
    task = None
    report = None
    try:
        if want_viewer:
            import mujoco.viewer

            viewer = mujoco.viewer.launch_passive(env.model, env.data)
            _setup_viewer_camera(viewer)
            print("[viewer] MuJoCo 窗口已打开；关闭窗口即停止本次仿真。", flush=True)
        task = SortingTask(
            env,
            mode=args.mode,
            stage=args.stage,
            verbose=not args.quiet,
            max_parts=args.max_parts,
            do_bars=not args.no_bars,
            viewer=viewer,
            show_cameras=args.show_cameras,
        )
        try:
            report = task.run(video_path=args.video)
        except KeyboardInterrupt:
            print("[viewer/cameras] 窗口已关闭，按当前状态结算。", flush=True)
            report = env.evaluate(handover_verified_bars=task.bar_ids)
    finally:
        # 先关视频写入器和离屏 Renderer，再关查看器：查看器与 Renderer 共用
        # MuJoCo 的 GL 上下文，反过来会在解释器退出时出现 GL 上下文的段错误。
        if task is not None:
            try:
                task.close_video()
            except Exception:
                pass
        env.close()
        if viewer is not None:
            try:
                viewer.close()
            except Exception:
                pass
        if task is not None:
            try:
                task.close_cameras()
            except Exception:
                pass
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    if want_viewer:
        # MuJoCo 的 GLFW 查看器与离屏 Renderer 共用 GL 上下文，解释器正常退出时
        # 会在 C 扩展 finalizer 里触发段错误（仿真和成绩已经完成）。这里直接结束
        # 进程，避免用户看到 [ros2run]: Segmentation fault。
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
