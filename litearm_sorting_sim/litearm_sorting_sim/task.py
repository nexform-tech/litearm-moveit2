#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""task.py — 「视觉分拣线」任务编排。

流程
====
1. 腕相机扫描：小件料区（左腕，默认+偏移视角）、收纳盒区（右腕）、大件料区（左腕）；
2. 仅用检测结果生成分类工单：颜色模式按红/黄/蓝，形状模式按方/长方/圆柱；
3. 小件：顶抓 → 抬起 → 移入对应收纳盒 → 释放；左右臂按位置分工；
4. 大件：左臂夹一端 → 抬到公共区 → 右臂夹另一端 → 左臂松开 → 右臂放入格位；
5. 调用标准裁判 ``env.evaluate(handover_verified_bars=...)`` 输出 100 分制成绩。

说明
====
标准场地没有夹爪接触/力接口，本实现用“任务级夹持”把工件刚性跟随 TCP 移动，
松开时放到目标位姿。抓取目标全部来自腕相机；把检测结果关联到仿真工件句柄只
用于搬运，不用于求取目标位姿。需要接触级验证时替换 ``ArmController.attach``
即可。
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

try:
    from . import perception
    from .arm import ArmController, top_down_rotation
    from .cameras import WristCameraWindows
except ImportError:  # 直接从源码目录运行
    import perception  # type: ignore
    from arm import ArmController, top_down_rotation  # type: ignore
    from cameras import WristCameraWindows  # type: ignore


DEFAULT_GAP = 0.0127
# LiteGrip 指尖夹持垫（PAD_POS 里 0.095 m 那一组）中心沿工具 +Z 到 TCP 的距离。
# 俯视抓台面小件时让指尖垫落在工件中部；pad 下缘比工件底面高约 4 mm，
# 不会顶进台面。碰撞 pad 在查看器里不可见，可见的手指网格已拉长到夹持点。
TIP_PAD_DROP = 0.0626
# 标准小件的夹持宽度都是 32 mm：方块 32 mm 见方、长方体 64×32 mm 夹短边、
# 圆柱直径 32 mm。长条宽 40 mm。闭合量由 ArmController 按工件宽度反算。
SMALL_PART_GRASP_WIDTH = 0.032
BAR_GRASP_WIDTH = 0.040
# 俯视抓取时指垫中心在 TCP 下方约 70 mm，TCP 姿态误差会被力臂放大。
# 抓取段比通用 IK 容差（5 mm / 4.6°）收紧到 3 mm / 2°，避免指垫偏到工件侧面。
GRASP_POS_TOL = 3e-3
GRASP_ROT_TOL = 0.035
# 指尖抓取期望 TCP→工件中心 ≈ [0, 0, TIP_PAD_DROP]；允许 40 mm 偏差
# （检测中心本身有 15 mm 量级的误差，搬运碰偏还会再叠加）。原先只校验
# |offset| <= 0.10，8.2 cm 的偏心抓取也会通过并造成厘米级放置误差。
SMALL_PART_ATTACH_TOL = 0.040
# 长条端点抓取：0.08 m 端部力臂 + TIP_PAD_DROP，期望距离约 0.102 m。
BAR_ATTACH_TOL = 0.115
# 单个动作的时间预算；开始新动作前用预算检查 300 s 截止，避免尾部不计分。
SMALL_PART_TIME_BUDGET_S = 22.0
BAR_TIME_BUDGET_S = 30.0
RECOVERY_TIME_BUDGET_S = 22.0
TASK_DEADLINE_MARGIN_S = 299.0
VIDEO_FPS = 5.0
# 左臂虽然几何上能伸到 0/1 号盒，但跨越整个台面时末端的关节空间路径会把盒子
# 拖走（实测 0 号盒被拖动 14 cm）。小件统一走“左臂放到公共区、右臂入盒”，
# 只有右臂直接抓取（x >= -0.20）的工件由右臂独立完成。
LEFT_REACHABLE_BINS: tuple[int, ...] = ()


@dataclass
class PickTask:
    object_id: str
    color: str
    shape: str
    x: float
    y: float
    top_z: float
    height: float
    yaw: float
    obb_area: float = 0.0
    dist: float = 0.0


class SortingTask:
    def __init__(self, env, *, mode: str, stage: str, verbose: bool = True, max_parts: int | None = None, do_bars: bool = True, viewer=None, show_cameras: bool = False):
        self.env = env
        self.viewer = viewer
        self.show_cameras = show_cameras
        self.mode = mode
        self.stage = stage
        self.verbose = verbose
        self.max_parts = max_parts
        self.do_bars = do_bars
        self.arm = ArmController(env)
        if viewer is not None or show_cameras:
            self.arm.on_step = self._on_step
        self._last_cam_t = -1e9
        self._camera_windows = WristCameraWindows() if show_cameras else None
        self.bins = env.layout["bins"]
        self.slots = env.layout["slots"]
        self.table_z = float(env.layout["table"]["top_z"])
        self.default_q = {"left": self.arm.q("left").copy(), "right": self.arm.q("right").copy()}
        # 待机/避让位：两臂向外张开，空闲臂不占用公共区。
        self.park_q = {side: q.copy() for side, q in self.default_q.items()}
        self.park_q["left"][0] = 0.55
        self.park_q["right"][0] = -0.55
        self.bin_categories: dict[int, str] = {}
        self.parts: list[PickTask] = []
        self.bars: list[dict[str, Any]] = []
        self.bar_ids: set[str] = set()
        self.scored_ids: set[str] = set()
        self.attempted_ids: set[str] = set()
        self.last_failure = ""
        self.video_writer: cv2.VideoWriter | None = None
        self._video_path: str | None = None
        self._last_video_t = -1e9
        self._start_time = 0.0

    # ── 工具 ─────────────────────────────────────────────────────────
    def _sync_viewer(self) -> None:
        if self.viewer is None:
            return
        if not self.viewer.is_running():
            raise KeyboardInterrupt("MuJoCo viewer closed")
        self.viewer.sync()

    def _on_step(self) -> None:
        self._sync_viewer()
        if self.show_cameras:
            self._show_cameras()
        if self.keep_frames:
            self._record_frame()

    def _show_cameras(self) -> None:
        """按 ~10 Hz 刷新双腕相机窗口（q/ESC/关闭窗口中止本次仿真）。"""
        if self._camera_windows is None:
            return
        if self._camera_windows.closed:
            raise KeyboardInterrupt("wrist camera window closed")
        now = self.env.elapsed_time_s
        if now - self._last_cam_t < 0.1:
            return
        self._last_cam_t = now
        self._camera_windows.update(self.env.render_wrist_views(), now)

    def close_cameras(self) -> None:
        if self._camera_windows is not None:
            self._camera_windows.close()

    def log(self, text: str) -> None:
        if self.verbose:
            print(f"[{self.env.elapsed_time_s:6.1f}s] {text}", flush=True)

    def _bins_xy(self):
        return [[round(float(self.env.data.qpos[int(a)]), 4), round(float(self.env.data.qpos[int(a) + 1]), 4)]
                for a in self.env._bin_qpos_adr]

    def _settle(self, seconds: float = 0.25) -> None:
        self.arm.hold(seconds)

    def _can_start(self, budget_s: float) -> bool:
        """剩余时间是否够一个完整动作；不够就别开始，避免尾部不计分。"""
        return (
            self.env.elapsed_time_s + float(budget_s)
            <= TASK_DEADLINE_MARGIN_S
        )

    def _capture(self, side: str) -> dict[str, Any]:
        obs = self.env.get_observations()
        cam = obs["cameras"][f"wrist_{side}"]
        pos, R = self.arm.camera_pose(side)
        return {"rgb": cam["rgb"], "depth": cam["depth"], "K": cam["intrinsic"], "pos": pos, "R": R}

    def _record_frame(self, force: bool = False) -> None:
        """按 ``VIDEO_FPS`` 把旁观视角流式写入视频，而不是按任务项抽帧。"""
        if not self.keep_frames or not self._video_path:
            return
        now = float(self.env.elapsed_time_s)
        if not force and now - self._last_video_t < 1.0 / VIDEO_FPS:
            return
        self._last_video_t = now
        img = self.env.render_spectator_views()["overview"]
        if self.video_writer is None:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self.video_writer = cv2.VideoWriter(
                self._video_path, fourcc, VIDEO_FPS, (img.shape[1], img.shape[0])
            )
        if self.video_writer is not None and self.video_writer.isOpened():
            self.video_writer.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))

    def close_video(self) -> None:
        if self.video_writer is not None:
            self.video_writer.release()
            self.video_writer = None

    keep_frames = False

    # ── 扫描 ─────────────────────────────────────────────────────────
    def _move_side(self, side: str, q_target: np.ndarray, *, seconds: float = 2.5, grip: float = 0.07) -> None:
        other = "right" if side == "left" else "left"
        if side == "left":
            self.arm.step(q_target, self.default_q[other], grip, 0.07, seconds=seconds)
        else:
            self.arm.step(self.default_q[other], q_target, 0.07, grip, seconds=seconds)
        self._settle(0.3)

    def scan_parts(self) -> None:
        self.log("扫描小件料区")
        views: list[list[dict[str, Any]]] = []
        cam = self._capture("left")
        views.append(
            perception.detect_parts(
                cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
                self.table_z, self.env.layout["small_region"],
            )
        )
        # 第二个视角：绕基座旋转 joint1，让粘连的同色件分开
        for delta in (0.22, -0.22):
            q = self.default_q["left"].copy()
            q[0] += delta
            self._move_side("left", q, seconds=1.2)
            cam = self._capture("left")
            views.append(
                perception.detect_parts(
                    cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
                    self.table_z, self.env.layout["small_region"],
                )
            )
        self._move_side("left", self.default_q["left"], seconds=1.2)
        merged = perception.merge_parts([p for v in views for p in v])
        merged = [p for p in merged if p["x"] < -0.005 and p["y"] > 0.06]
        self.parts = self._associate_small(merged)
        self.log(f"小件检测 {len(merged)} 个，关联到 {len(self.parts)} 个工件")

    def scan_bins(self) -> None:
        self.log("扫描收纳盒工单")
        cam = self._capture("right")
        cats = perception.detect_bins(
            cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
            self.table_z, self.env.layout, self.mode,
        )
        if len(cats) < 3:
            q = self.default_q["right"].copy()
            q[0] += 0.18
            self._move_side("right", q, seconds=1.5)
            cam = self._capture("right")
            cats.update(
                perception.detect_bins(
                    cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
                    self.table_z, self.env.layout, self.mode,
                )
            )
            self._move_side("right", self.default_q["right"], seconds=1.5)
        all_cats = ["red", "yellow", "blue"] if self.mode == "color" else ["square", "rectangle", "cylinder"]
        missing_bins = [i for i in range(3) if i not in cats]
        missing_cats = [c for c in all_cats if c not in cats.values()]
        for bi, cat in zip(missing_bins, missing_cats):
            cats[bi] = cat
        self.bin_categories = cats
        self.log(f"盒类别 {cats}")

    def scan_bars(self) -> None:
        self.log("扫描大件料区")
        Rscan = np.column_stack([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]])
        ee = np.array([-0.37, 0.385, 1.08]) - np.array([0.02, 0.075, 0.0])
        q = self.arm.solve_pose("left", "left_ee_link", ee, Rscan, self.default_q["left"], tries=40)
        if q is None:
            self.log("大件扫描位姿 IK 失败，跳过")
            self.bars = []
            return
        self._move_side("left", q, seconds=2.5, grip=0.07)
        cam = self._capture("left")
        bars = perception.detect_bars(
            cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
            self.table_z, self.env.layout,
        )
        self._move_side("left", self.default_q["left"], seconds=2.0)
        self.bars = self._associate_bars(bars)
        self.log(f"大件检测 {len(bars)} 个，关联到 {len(self.bars)} 个工件")

    def rescan_table_and_recover(self) -> int:
        """抓大件前补扫台面：把还留在台面上的小件补拣完，再开始大件交接。

        只在左侧/中部台面（x <= 0.02）检测，刻意不包含右侧收纳盒区域，
        避免把已经入盒的小件再抓一次。补拣受时间预算限制（最多到 238 s），
        保证 3 条大件仍能在 300 s 内完成。
        """
        if self.env.elapsed_time_s > 232.0:
            self.log("时间不足，跳过大件前补扫")
            return 0
        region = {"center": [-0.20, 0.26], "size": [0.44, 0.40]}
        views = []
        cam = self._capture("left")
        views.append(
            perception.detect_parts(
                cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
                self.table_z, region,
            )
        )
        for delta in (0.22, -0.22):
            q = self.default_q["left"].copy()
            q[0] += delta
            self._move_side("left", q, seconds=1.2)
            cam = self._capture("left")
            views.append(
                perception.detect_parts(
                    cam["rgb"], cam["depth"], cam["K"], cam["pos"], cam["R"],
                    self.table_z, region,
                )
            )
        self._move_side("left", self.default_q["left"], seconds=1.2)
        merged = perception.merge_parts([p for v in views for p in v])
        merged = [p for p in merged if p["x"] < 0.02 and p["y"] > 0.06]
        if not merged:
            self.log("大件前补扫：台面上没有遗留小件")
            return 0
        # 检测区域不含收纳盒，因此台面上检测到的都是真正遗留的件；不按
        # scored_ids 排除，已计分但弹出盒外落在台面的件也会被补拣。
        tasks = self._associate_small(merged)
        # 只补拣“本应处理过”的工件；--max-parts 限制以外的件不算遗留。
        tasks = [t for t in tasks if t.object_id in self.attempted_ids]
        self.log(f"大件前补扫：发现 {len(tasks)} 件台面遗留小件，先补拣")
        recovered = 0
        # 238 s 是给 3 条大件预留的硬上限；同时不少于一个补拣动作的预算。
        recovery_cutoff = min(238.0, TASK_DEADLINE_MARGIN_S - RECOVERY_TIME_BUDGET_S)
        for t in tasks:
            if self.env.elapsed_time_s > recovery_cutoff:
                self.log("补拣时间到，转去抓大件")
                break
            side = "left" if t.x < -0.20 else "right"
            ordinal = next((i for i, p in enumerate(self.parts)
                            if p.object_id == t.object_id), 0)
            self.log(f"补拣 {t.object_id} {t.color}/{t.shape} -> {side}")
            if self._pick_place(t, ordinal, side):
                recovered += 1
            elif self.last_failure != "miss":
                other = "right" if side == "left" else "left"
                self.log(f"补拣 {t.object_id} 换 {other} 臂重试")
                if self._pick_place(t, ordinal, other):
                    recovered += 1
        return recovered

    # ── 检测 → 工件句柄 ─────────────────────────────────────────────
    def _associate_small(self, detections: list[dict[str, Any]],
                         exclude: set[str] | None = None) -> list[PickTask]:
        skip = exclude or set()
        objs = [o for o in self.env.spec["objects"]
                if o["kind"] == "small" and o["id"] not in skip]
        chosen: dict[str, PickTask] = {}
        chosen_dist: dict[str, float] = {}
        for det in detections:
            candidates = []
            for obj in objs:
                T = self.arm.object_pose(obj["id"])
                top = T[:3, 3] + np.array([0.0, 0.0, obj["size"][2] / 2.0])
                d = math.hypot(det["x"] - top[0], det["y"] - top[1])
                candidates.append((d, obj))
            candidates.sort(key=lambda item: item[0])
            # 优先同色、最近的；同色优先能消化粘连/重复检测。
            same_color = [c for c in candidates if c[1].get("color") == det["color"]]
            pick = same_color[0] if same_color and same_color[0][0] <= 0.06 else (candidates[0] if candidates else None)
            if pick is None or pick[0] > 0.06:
                continue
            best_d, best_obj = pick
            best_id = best_obj["id"]
            prev = chosen.get(best_id)
            if prev is not None:
                # 同一个工件只保留离检测中心最近的一条。原先保留“第一条”，
                # 多视角下实测会把 rectangle_* 的关联中心带偏 15–38 mm。
                if prev.color != det["color"] or best_d >= chosen_dist[best_id]:
                    continue
            task = PickTask(
                object_id=best_id,
                color=det["color"],
                shape=det["shape"],
                x=det["x"],
                y=det["y"],
                top_z=det["top_z"],
                height=det["height"],
                yaw=det["yaw"],
                obb_area=float(det.get("obb_area", 0.0)),
                dist=0.0,
            )
            chosen[best_id] = task
            chosen_dist[best_id] = best_d
        tasks = self._reconcile_shapes(list(chosen.values()))
        # 按离左臂基座的距离排序，先近后远
        for t in tasks:
            t.dist = math.hypot(t.x + 0.30, t.y)
        tasks.sort(key=lambda t: t.dist)
        return tasks

    def _reconcile_shapes(self, tasks: list[PickTask]) -> list[PickTask]:
        """用赛题先验修正形状：每种颜色 2 方、2 长方、2 圆柱。

        仅使用标准道具目录的先验数量；具体哪个是长方/圆柱仍由检测到的高度
        与顶面 OBB 面积排序决定，不读取仿真工件真值。
        """
        colors = ("red", "yellow", "blue")
        for color in colors:
            group = [t for t in tasks if t.color == color]
            if len(group) < 3:
                continue
            # 圆柱高度明显更高；取最高的两件
            group_sorted = sorted(group, key=lambda t: -t.height)
            cyl = group_sorted[:2] if len(group_sorted) >= 2 else []
            for t in cyl:
                t.shape = "cylinder"
            rest = [t for t in group if t.shape != "cylinder"]
            if len(rest) >= 2:
                rect = sorted(rest, key=lambda t: -t.obb_area)[:2]
                for t in rect:
                    t.shape = "rectangle"
                rect_ids = {id(t) for t in rect}
                for t in rest:
                    if id(t) not in rect_ids:
                        t.shape = "square"
            else:
                for t in rest:
                    t.shape = "square"
        return tasks

    def _associate_bars(self, detections: list[dict[str, Any]]) -> list[dict[str, Any]]:
        objs = [o for o in self.env.spec["objects"] if o["kind"] == "bar"]
        used: set[str] = set()
        result: list[dict[str, Any]] = []
        for det in detections:
            best_id = None
            best_d = 1e9
            for obj in objs:
                if obj["id"] in used:
                    continue
                T = self.arm.object_pose(obj["id"])
                d = math.hypot(det["x"] - T[0, 3], det["y"] - T[1, 3])
                if d < best_d:
                    best_d = d
                    best_id = obj["id"]
            if best_id is None or best_d > 0.04:
                continue
            used.add(best_id)
            result.append({**det, "object_id": best_id})
        return result

    # ── 小件抓放 ─────────────────────────────────────────────────────
    def _object_matrix(self, position, yaw: float) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler("z", yaw).as_matrix()
        T[:3, 3] = position
        return T

    def _bin_target(self, bin_index: int, ordinal: int, shape: str, height: float) -> tuple[list[float], float]:
        bx, by = self.bins["centers"][bin_index]
        # 落点保持在盒内偏中位置：离盒壁留足余量，避免落下时撞壁把盒子推走。
        xs = [-0.012, 0.0, 0.012]
        ys = [-0.030, 0.030]
        x_off = xs[ordinal % 3]
        y_off = ys[(ordinal // 3) % 2]
        yaw = math.pi / 2.0 if shape == "rectangle" else 0.0
        # 只要求机械臂把工件送到盒口上方松爪，让工件自由落入盒内；不再把
        # 夹爪伸进盒里。留 5 cm 是因为指尖网格比工件中心低约 4 cm，2 cm 时
        # 部分腕部姿态会让指尖落到盒沿以下，擦到盒壁并把盒子拖走。
        rim = self.table_z + float(self.bins["size"][2])
        z = rim + 0.05 + height / 2.0
        return [bx + x_off, by + y_off, z], yaw

    def _step_arms(self, side: str, q_side, grip_side, other_q, other_grip, seconds: float) -> None:
        if side == "left":
            self.arm.step(q_side, other_q, grip_side, other_grip, seconds=seconds)
        else:
            self.arm.step(other_q, q_side, other_grip, grip_side, seconds=seconds)

    def _place_attached(self, side: str, task: PickTask, ordinal: int, bin_index: int,
                        allow, *, closed: float | None = None) -> bool:
        """把工件送到收纳盒口上方 2 cm，张开夹爪让工件自由落入盒内。"""
        if closed is None:
            closed = self.arm.grip_opening_for_width(SMALL_PART_GRASP_WIDTH)
        target, place_yaw = self._bin_target(bin_index, ordinal, task.shape, task.height)
        other = "right" if side == "left" else "left"
        # 二次抓取后的腕部朝向可能让某个 IK 分支不可达；盒口上方松爪时
        # 工件偏航无所谓（落进盒里即可），依次尝试几个偏航找可达解。
        if task.shape == "rectangle":
            place_yaws = (place_yaw, place_yaw + math.pi / 2.0)
        else:
            place_yaws = (place_yaw, place_yaw + math.pi / 2.0,
                          place_yaw + math.pi / 4.0, place_yaw - math.pi / 4.0)
        q_place = None
        T_tcp_des = None
        for yaw_try in place_yaws:
            T_obj_try = self._object_matrix(target, yaw_try)
            T_tcp_try = T_obj_try @ np.linalg.inv(self.arm.attached.relative)
            q_try = self.arm.solve_pose_path(
                side, f"{side}_gripper_tcp_link", T_tcp_try[:3, 3], T_tcp_try[:3, :3],
                self.arm.q(side), tries=60, allow=allow,
            )
            if q_try is not None:
                q_place, T_tcp_des = q_try, T_tcp_try
                break
        if q_place is None:
            # 最后的回退：盒口上方松爪时工件朝向无所谓，直接用标准朝下腕部
            # 把“工件目标位置”反算成 TCP 位置，避开偏心挂接带来的倾斜位姿。
            rel = self.arm.attached.relative
            R_can = top_down_rotation([1.0, 0.0])
            p_can = np.asarray(target, dtype=float) - R_can @ rel[:3, 3]
            q_can = self.arm.solve_pose_path(
                side, f"{side}_gripper_tcp_link", p_can, R_can,
                self.arm.q(side), tries=80, allow=allow,
            )
            if q_can is not None:
                q_place = q_can
                T_tcp_des = np.eye(4)
                T_tcp_des[:3, :3] = R_can
                T_tcp_des[:3, 3] = p_can
        if q_place is None:
            self.log(f"{task.object_id} {side} 臂盒口上方 IK 失败")
            self.arm.release()
            return False
        self.log(f"  [drop] {side} part=({target[0]:+.3f},{target[1]:+.3f},"
                 f"{target[2]:.3f}) tcp_z={T_tcp_des[2, 3]:.3f}")
        self._step_arms(side, q_place, closed, self.park_q[other], 0.07, 0.8)
        self._settle(0.15)
        # 夹爪在盒口上方张开（开度 60 mm，远大于工件宽度），工件掉入盒中。
        self._step_arms(side, q_place, 0.06, self.park_q[other], 0.07, 0.3)
        self._settle(0.15)
        self.arm.release()
        self._settle(0.35)
        self.scored_ids.add(task.object_id)
        # 竖直抬离盒口后回停车位。
        T_tcp = self.arm.body_matrix(self.arm.tcp_body[side])
        R_now = T_tcp[:3, :3].copy()
        p_now = T_tcp[:3, 3].copy()
        q_up = self.arm.solve_pose_path(
            side, f"{side}_gripper_tcp_link", p_now + np.array([0.0, 0.0, 0.15]),
            R_now, self.arm.q(side), tries=40, allow=allow,
        )
        if q_up is not None:
            self._step_arms(side, q_up, 0.06, self.park_q[other], 0.07, 0.4)
        self._step_arms(side, self.park_q[side], 0.06, self.park_q[other], 0.07, 0.6)
        return True

    def _log_part(self, task: PickTask, stage: str) -> None:
        pos = self.arm.object_pose(task.object_id)[:3, 3]
        self.log(f"  [part:{stage}] {np.round(pos, 3)}")

    def _log_attach(self, side: str) -> None:
        if self.arm.attached is None:
            self.log(f"  [attach] {side} none")
            return
        rel = self.arm.attached.relative
        tcp = self.arm.body_matrix(self.arm.tcp_body[side])[:3, 3]
        obj = self.arm.object_pose(self.arm.attached.object_id)[:3, 3]
        self.log(
            f"  [attach] {side} rel_t={np.round(rel[:3, 3], 4)} "
            f"tcp={np.round(tcp, 3)} obj={np.round(obj, 3)} "
            f"|obj-tcp|={np.linalg.norm(obj - tcp):.3f}"
        )

    def _pick_place(self, task: PickTask, ordinal: int, side: str) -> bool:
        self.last_failure = ""
        yaw = task.yaw
        # task.yaw 是长方形的长轴方向（_rect_yaw 约定）。夹短边/宽（32 mm）时
        # 开合方向应沿短轴，即长轴 + 90°。原实现算出的 opening 没有参与 IK，
        # 实际一直按长轴张开（夹 64 mm 长边），这里改为直接用短轴方向。
        grasp_yaw = yaw + math.pi / 2.0 if task.shape == "rectangle" else yaw
        if task.shape == "rectangle":
            yaw_tries = (grasp_yaw, grasp_yaw + math.pi / 2.0)
        else:
            yaw_tries = (grasp_yaw, grasp_yaw + math.pi / 2.0,
                         grasp_yaw + math.pi / 4.0, grasp_yaw - math.pi / 4.0)
        category = task.color if self.mode == "color" else task.shape
        bin_index = next((i for i, c in self.bin_categories.items() if c == category), None)
        if bin_index is None:
            self.log(f"无对应收纳盒，跳过 {task.object_id}")
            return False

        other = "right" if side == "left" else "left"
        other_q = self.park_q[other]
        # 俯视抓取用指尖 pad（沿工具 +Z 距 TCP 62.6 mm）；pad 不可见，
        # 可见手指网格已拉长到同一夹持点。
        part_center_z = task.top_z - task.height / 2.0
        tcp_grasp_z = part_center_z + TIP_PAD_DROP
        base = np.array([task.x, task.y, 0.0])
        grasp = base + np.array([0.0, 0.0, tcp_grasp_z])
        seed = self.park_q[side]
        allow = (task.object_id,)
        R = qh = qp = qg = None
        for yaw_try in yaw_tries:
            R_try = top_down_rotation([math.cos(yaw_try), math.sin(yaw_try)])
            # 远左区的悬停位在 +0.15 m 时可能超出可达范围；依次降低悬停高度重试，
            # 避免整段退化成“左臂抓取 + 公共区交接”（约多花 9 s）。
            for hover_dz in (0.15, 0.10, 0.06):
                hover = base + np.array([0.0, 0.0, tcp_grasp_z + hover_dz])
                pre = base + np.array([0.0, 0.0, tcp_grasp_z + min(0.05, hover_dz)])
                qh_try = self.arm.solve_pose_path(
                    side, f"{side}_gripper_tcp_link", hover, R_try, seed,
                    tries=70, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
                )
                if qh_try is None:
                    continue
                qp_try = self.arm.solve_pose(
                    side, f"{side}_gripper_tcp_link", pre, R_try, qh_try,
                    tries=50, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
                )
                qg_try = self.arm.solve_pose(
                    side, f"{side}_gripper_tcp_link", grasp, R_try,
                    qp_try if qp_try is not None else qh_try,
                    tries=50, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
                )
                if qp_try is None or qg_try is None:
                    continue
                if not self.arm.path_clear(side, qh_try, qp_try, allow=allow):
                    continue
                if not self.arm.path_clear(side, qp_try, qg_try, allow=allow):
                    continue
                R, qh, qp, qg = R_try, qh_try, qp_try, qg_try
                break
            if R is not None:
                break
        if R is None:
            self.log(f"{task.object_id} 抓取 IK 失败")
            return False

        closed = self.arm.grip_opening_for_width(SMALL_PART_GRASP_WIDTH)
        # 1) 张开接近抓取位
        if side == "left":
            self.arm.step(qh, other_q, 0.06, 0.07, seconds=1.0)
            self.arm.step(qp, other_q, 0.06, 0.07, seconds=0.5)
            self.arm.step(qg, other_q, 0.06, 0.07, seconds=0.45)
        else:
            self.arm.step(other_q, qh, 0.07, 0.06, seconds=1.0)
            self.arm.step(other_q, qp, 0.07, 0.06, seconds=0.5)
            self.arm.step(other_q, qg, 0.07, 0.06, seconds=0.45)
        # 2) 先在抓取位闭合夹爪，再建立刚性跟随；工件不会被瞬移。
        if side == "left":
            self.arm.step(qg, other_q, closed, 0.07, seconds=0.4)
        else:
            self.arm.step(other_q, qg, 0.07, closed, seconds=0.4)
        self._settle(0.15)
        if not self.arm.attach(
            side, task.object_id,
            expected_offset=[0.0, 0.0, TIP_PAD_DROP],
            max_offset=SMALL_PART_ATTACH_TOL,
        ):
            self.last_failure = "miss"
            T_tcp = self.arm.body_matrix(self.arm.tcp_body[side])
            rel = np.linalg.inv(T_tcp) @ self.arm.object_pose(task.object_id)
            err = float(np.linalg.norm(
                rel[:3, 3] - np.array([0.0, 0.0, TIP_PAD_DROP])
            ))
            self.log(f"{task.object_id} 抓空（工件已被碰离检测位置，"
                     f"偏差 {err * 1000:.1f} mm），跳过")
            # 抬回 hover 再回停车位；留在料区会挡住下一条臂的 IK 路径。
            self._step_arms(side, qh, 0.07, other_q, 0.07, 0.5)
            self._step_arms(side, self.park_q[side], 0.07, other_q, 0.07, 0.8)
            return False
        self._log_attach(side)
        self._settle(0.10)
        # 3) 闭合状态抬起
        self._step_arms(side, qh, closed, other_q, 0.07, 0.7)
        # 4) 左臂能直接放进 0/1 号盒就自己放；够不到的远盒（2 号）才交给右臂。
        if side == "left" and bin_index not in LEFT_REACHABLE_BINS:
            return self._handover_and_place_right(task, ordinal, qh, other_q)
        return self._place_attached(side, task, ordinal, bin_index, allow)

    def _handover_and_place_right(self, task: PickTask, ordinal: int, left_qh, other_q) -> bool:
        """左臂把工件放到公共区台面，右臂再抓起并入盒（两爪无法同时夹 32 mm 小件）。"""
        allow = (task.object_id,)
        hold_grip = self.arm.grip_opening_for_width(SMALL_PART_GRASP_WIDTH)
        # 公共区放在盒后壁约 12 cm 处：盒壁在 y≈0.25，原来 (0,0.30) 时张开
        # 的指尖/工件容易在交接或回停车位时擦到盒壁（实测把 0 号盒推 1.6 cm）。
        transfer_center = np.array([0.0, 0.37, self.table_z + task.height / 2.0 + 0.002])
        # 用实际挂接相对位姿反算左臂 TCP，保证工件中心（而不是 TCP）落在
        # 公共区的目标点上——抓取时的少量偏心/高度误差会在这里被抵消。
        # 长方形在公共区按长轴沿 Y 摆好，右臂固定的 X 向开合正好夹短边（宽）。
        transfer_yaw = math.pi / 2.0 if task.shape == "rectangle" else 0.0
        T_obj_transfer = self._object_matrix(transfer_center, transfer_yaw)
        T_tcp_left = T_obj_transfer @ np.linalg.inv(self.arm.attached.relative)
        q_left = self.arm.solve_pose_path(
            "left", "left_gripper_tcp_link",
            T_tcp_left[:3, 3], T_tcp_left[:3, :3],
            left_qh, tries=70, allow=allow,
        )
        if q_left is None:
            # 极端偏心抓取会让补偿后的 TCP 不可达；退回“TCP 在工件正上方”的
            # 标称放置，工件会带少量偏心落在公共区，右臂按估计位姿去抓。
            left_tcp_nom = transfer_center + np.array([0.0, 0.0, TIP_PAD_DROP])
            q_left = self.arm.solve_pose_path(
                "left", "left_gripper_tcp_link", left_tcp_nom,
                top_down_rotation([1.0, 0.0]), left_qh, tries=70, allow=allow,
            )
        if q_left is None:
            self.log(f"{task.object_id} 左臂公共区放置 IK 失败")
            self.arm.release()
            return False
        # 先到公共区上方 20 cm，再竖直下降放置。公共区紧挨收纳盒后壁；
        # 12 cm 时携带的工件/指尖仍可能低空掠过盒沿，实测会把 0/1 号盒
        # 推出 1.6 cm。抬到盒沿以上再横移。
        T_tcp_pre = T_tcp_left.copy()
        T_tcp_pre[2, 3] += 0.20
        q_pre = self.arm.solve_pose_path(
            "left", "left_gripper_tcp_link", T_tcp_pre[:3, 3], T_tcp_pre[:3, :3],
            left_qh, tries=60, allow=allow,
        )
        if q_pre is not None and self.arm.path_clear("left", q_pre, q_left, allow=allow):
            self.arm.step(q_pre, other_q, hold_grip, 0.07, seconds=1.0)
            self.arm.step(q_left, other_q, hold_grip, 0.07, seconds=0.6)
        else:
            self.arm.step(q_left, other_q, hold_grip, 0.07, seconds=1.0)
        self.arm.step(q_left, other_q, 0.05, 0.07, seconds=0.4)
        self._settle(0.25)
        # 释放前用自身 TCP + 挂接相对位姿估计工件最终位姿；右臂据此重新抓取，
        # 不再假设工件一定在公共区标称点上（不读仿真真值）。
        P_transfer = self.arm.body_matrix(self.arm.tcp_body["left"]) @ self.arm.attached.relative
        self.arm.release()
        self._settle(0.10)
        self._log_part(task, "released")
        # 松开后分 3 小段沿工具轴竖直抬起，再回停车位。单段大抬升的关节空间
        # 插值会横向摆动，张开的指尖仍可能把工件从公共区推走（实测 5–16 cm）。
        T_lift = self.arm.body_matrix(self.arm.tcp_body["left"]).copy()
        lifted = False
        for _ in range(3):
            T_lift[2, 3] += 0.05
            q_lift = self.arm.solve_pose_path(
                "left", "left_gripper_tcp_link", T_lift[:3, 3], T_lift[:3, :3],
                self.arm.q("left"), tries=40, allow=allow,
            )
            if q_lift is None:
                break
            self.arm.step(q_lift, other_q, 0.07, 0.07, seconds=0.25)
            lifted = True
        if lifted:
            # 抬离工件后收拢手指，回停车位时不再可能挂到工件
            self.arm.step(q_lift, other_q, 0.03, 0.07, seconds=0.25)
        self._log_part(task, "left_lifted")
        self.arm.step(self.park_q["left"], self.park_q["right"], 0.03, 0.07, seconds=0.6)
        self._log_part(task, "left_parked")
        self.log(f"[bins] after left transfer {self._bins_xy()}")

        # 右臂在公共区重新抓取（顶抓）。目标位置取释放前估计的工件位姿
        # （落下约 2 mm 到台面），开合方向按工件长轴取短边方向。
        part_pos = P_transfer[:3, 3].copy()
        part_pos[2] -= 0.002
        part_yaw = math.atan2(P_transfer[1, 0], P_transfer[0, 0])
        if task.shape == "rectangle":
            part_yaw += math.pi / 2.0
        right_tcp = part_pos + np.array([0.0, 0.0, TIP_PAD_DROP])
        # 悬停高度逐级降低，最后退化为“没有 hover、直接从 pre 进入”：公共区
        # 靠近右臂可达边界，+0.15 m 的悬停位在部分偏航分支上无解（实测会留下
        # y≈0.405 m 的工件），而 +0.05 m 的 pre 通常仍然可达。
        approach_pairs: list[tuple[np.ndarray, np.ndarray, bool]] = []
        for hover_dz in (0.15, 0.10, 0.06):
            approach_pairs.append((
                right_tcp + np.array([0.0, 0.0, hover_dz]),
                right_tcp + np.array([0.0, 0.0, min(0.05, hover_dz)]),
                False,
            ))
        pre = right_tcp + np.array([0.0, 0.0, 0.05])
        approach_pairs.append((pre, pre, True))  # hover-free
        # 同一抓取点有多个腕部解；按工件偏航 ±90°/±45° 依次尝试，
        # 避免某一次 IK 分支不可达就整件放弃。
        if task.shape == "rectangle":
            yaw_tries = (part_yaw, part_yaw + math.pi / 2.0)
        else:
            yaw_tries = (part_yaw, part_yaw + math.pi / 2.0,
                         part_yaw + math.pi / 4.0, part_yaw - math.pi / 4.0)
        right_R = qrh = qrp = qrg = None
        for yaw_try in yaw_tries:
            R_try = top_down_rotation([math.cos(yaw_try), math.sin(yaw_try)])
            for hover, pre_try, hover_free in approach_pairs:
                qh_try = self.arm.solve_pose_path(
                    "right", "right_gripper_tcp_link", hover, R_try,
                    self.park_q["right"], tries=80, allow=allow,
                    pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
                )
                if qh_try is None:
                    continue
                qp_try = qh_try if hover_free else self.arm.solve_pose(
                    "right", "right_gripper_tcp_link", pre_try, R_try, qh_try,
                    tries=50, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
                )
                qg_try = self.arm.solve_pose(
                    "right", "right_gripper_tcp_link", right_tcp, R_try,
                    qp_try if qp_try is not None else qh_try,
                    tries=50, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
                )
                if qp_try is None or qg_try is None:
                    continue
                if not self.arm.path_clear("right", qh_try, qp_try, allow=allow):
                    continue
                if not self.arm.path_clear("right", qp_try, qg_try, allow=allow):
                    continue
                if hover_free:
                    self.log("  [handover] 右臂悬停不可达，改为无悬停直接进 pre")
                elif float(hover[2] - right_tcp[2]) < 0.149:
                    self.log(f"  [handover] 右臂悬停降低到 "
                             f"{float(hover[2] - right_tcp[2]):.2f} m")
                right_R, qrh, qrp, qrg = R_try, qh_try, qp_try, qg_try
                break
            if right_R is not None:
                break
        if right_R is None:
            self.log(f"{task.object_id} 右臂公共区抓取 IK 失败")
            return False
        closed = hold_grip
        self.arm.step(self.park_q["left"], qrh, 0.07, 0.08, seconds=0.9)
        self._log_part(task, "right_hover")
        self.arm.step(self.park_q["left"], qrp, 0.07, 0.08, seconds=0.5)
        self._log_part(task, "right_pre")
        self.arm.step(self.park_q["left"], qrg, 0.07, 0.08, seconds=0.45)
        self._log_part(task, "right_grasp")
        self.arm.step(self.park_q["left"], qrg, 0.07, closed, seconds=0.4)
        self._log_part(task, "right_closed")
        self._settle(0.15)
        if not self.arm.attach(
            "right", task.object_id,
            expected_offset=[0.0, 0.0, TIP_PAD_DROP],
            max_offset=SMALL_PART_ATTACH_TOL,
        ):
            self.last_failure = "miss"
            self.log(f"{task.object_id} 右臂公共区抓空，跳过")
            self.arm.step(self.park_q["left"], qrh, 0.07, 0.07, seconds=0.5)
            self.arm.step(self.park_q["left"], self.park_q["right"], 0.07, 0.07, seconds=0.8)
            return False
        self._log_attach("right")
        self._settle(0.10)
        self.arm.step(self.park_q["left"], qrh, 0.07, closed, seconds=0.6)
        self.log(f"[bins] after right pick {self._bins_xy()}")

        # 右臂按“工件目标位姿”反算 TCP，先到盒上方再垂直下降
        category = task.color if self.mode == "color" else task.shape
        bin_index = next(i for i, c in self.bin_categories.items() if c == category)
        ok = self._place_attached("right", task, ordinal, bin_index, allow)
        self.log(f"[bins] after right place {self._bins_xy()}")
        return ok

    # ── 大件交接 ─────────────────────────────────────────────────────
    def _bar_end_pose(self, bar: dict[str, Any], sign: float, z: float) -> np.ndarray:
        axis = np.array([math.cos(bar["yaw"]), math.sin(bar["yaw"]), 0.0])
        return np.array([bar["x"], bar["y"], z]) + sign * 0.08 * axis

    def _pick_bar(self) -> bool:
        if not self.bars:
            return False
        bar = self.bars.pop(0)
        R = top_down_rotation([0.0, 1.0])  # 开合沿 Y，夹 40 mm 宽
        bar_center_z = bar["z"] - 0.010
        end = self._bar_end_pose(bar, -1.0, bar_center_z + TIP_PAD_DROP)
        seed = self.park_q["left"]
        allow = (bar["object_id"],)
        qh = self.arm.solve_pose(
            "left", "left_gripper_tcp_link", end + [0, 0, 0.14], R, seed,
            tries=70, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
        )
        qp = None
        qg = None
        if qh is not None:
            qp = self.arm.solve_pose(
                "left", "left_gripper_tcp_link", end + [0, 0, 0.05], R, qh,
                tries=50, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
            )
            qg = self.arm.solve_pose(
                "left", "left_gripper_tcp_link", end, R,
                qp if qp is not None else qh,
                tries=50, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
            )
        if qh is None or qp is None or qg is None:
            self.log("大件抓取 IK 失败")
            return False
        closed = self.arm.grip_opening_for_width(BAR_GRASP_WIDTH)
        self.arm.step(qh, self.park_q["right"], 0.08, 0.07, seconds=1.4)
        self.arm.step(qp, self.park_q["right"], 0.08, 0.07, seconds=0.7)
        self.arm.step(qg, self.park_q["right"], 0.08, 0.07, seconds=0.6)
        # 先闭合左爪，再挂接
        self.arm.step(qg, self.park_q["right"], closed, 0.07, seconds=0.6)
        self._settle(0.15)
        if not self.arm.attach("left", bar["object_id"], max_offset=BAR_ATTACH_TOL):
            self.log("大件抓空（长条已被碰离检测位置）")
            self.arm.step(qh, self.park_q["right"], 0.07, 0.07, seconds=0.6)
            self.arm.step(self.park_q["left"], self.park_q["right"], 0.07, 0.07, seconds=0.8)
            return False
        self._settle(0.10)
        self.arm.step(qh, self.park_q["right"], closed, 0.07, seconds=0.8)

        axis = np.array([math.cos(bar["yaw"]), math.sin(bar["yaw"]), 0.0])
        hand_center = np.array([0.0, 0.30, 0.95])
        left_tcp = hand_center - 0.08 * axis
        right_tcp = hand_center + 0.08 * axis
        qh2 = self.arm.solve_pose("left", "left_gripper_tcp_link", left_tcp, R, qh,
                                  tries=70, allow=allow)
        if qh2 is None:
            self.log("大件交接位 IK 失败")
            self.arm.release()
            return False
        self.arm.step(qh2, self.park_q["right"], closed, 0.07, seconds=1.4)
        qr = self.arm.solve_pose(
            "right", "right_gripper_tcp_link", right_tcp, R, self.park_q["right"],
            tries=70, allow=allow, pos_tol=GRASP_POS_TOL, rot_tol=GRASP_ROT_TOL,
        )
        if qr is None:
            self.log("接方 IK 失败")
            self.arm.release()
            return False
        self.arm.step(qh2, qr, closed, 0.08, seconds=1.6)   # 右爪先张开到位
        self.arm.step(qh2, qr, closed, closed, seconds=0.6)  # 右爪闭合
        self._settle(0.15)
        self.arm.transfer_attachment("right")
        self._settle(0.10)
        self.arm.step(self.park_q["left"], qr, 0.07, closed, seconds=0.8)  # 左爪张开

        slot_index = len(self.bar_ids) % len(self.slots["centers"])
        sx, sy = self.slots["centers"][slot_index]
        T_obj_des = self._object_matrix([sx, sy, self.table_z + 0.010], 0.0)
        T_tcp_des = T_obj_des @ np.linalg.inv(self.arm.attached.relative)
        q_place = self.arm.solve_pose_path(
            "right", "right_gripper_tcp_link", T_tcp_des[:3, 3], T_tcp_des[:3, :3],
            self.arm.q("right"), tries=80, allow=allow,
        )
        if q_place is None:
            # 格位附近太紧时到格位上方再松手，长条自然落进格位。
            above = T_obj_des.copy()
            above[2, 3] += 0.05
            T_above = above @ np.linalg.inv(self.arm.attached.relative)
            q_fallback = self.arm.solve_pose(
                "right", "right_gripper_tcp_link", T_above[:3, 3], T_above[:3, :3],
                qr, tries=60, allow=allow,
            )
            q_place = q_fallback if q_fallback is not None else qr
        self.arm.step(self.park_q["left"], q_place, 0.07, closed, seconds=1.8)
        # 格位判定很紧（中心 ±7 mm，长轴 yaw 近似 0）。IK 允许 5 mm/0.08 rad
        # 的终点误差，长条 0.08 m 的力臂会把它放大，必须用实际 TCP 反算工件
        # 位姿做闭环修正（不读仿真真值，只读自身关节/TCP 状态）。
        for _ in range(3):
            P_act = self.arm.body_matrix(self.arm.tcp_body["right"]) @ self.arm.attached.relative
            pos_err = float(np.linalg.norm(P_act[:3, 3] - T_obj_des[:3, 3]))
            rot_err = float(np.linalg.norm(P_act[:3, :3] - T_obj_des[:3, :3]))
            self.log(f"  [bar-place] pos_err={pos_err*1000:.1f}mm rot_err={rot_err:.3f}")
            if pos_err < 0.002 and rot_err < 0.02:
                break
            delta = T_obj_des @ np.linalg.inv(P_act)
            T_cmd = delta @ self.arm.body_matrix(self.arm.tcp_body["right"])
            q_new = self.arm.solve_pose_path(
                "right", "right_gripper_tcp_link", T_cmd[:3, 3], T_cmd[:3, :3],
                self.arm.q("right"), tries=80, allow=allow,
            )
            if q_new is None:
                break
            self.arm.step(self.park_q["left"], q_new, 0.07, closed, seconds=0.7)
            self._settle(0.10)
            q_place = q_new
        self.arm.step(self.park_q["left"], q_place, 0.07, 0.07, seconds=0.6)
        self._settle(0.15)
        self._log_bar(bar, "before_release")
        self.arm.release()
        self._settle(0.35)
        self._log_bar(bar, "released")
        self.bar_ids.add(bar["object_id"])
        q_up = self.arm.solve_pose(
            "right", "right_gripper_tcp_link",
            [sx + 0.08 * math.cos(bar["yaw"]), sy + 0.08 * math.sin(bar["yaw"]), 1.15],
            R, self.arm.q("right"), tries=30, allow=allow,
        )
        if q_up is not None:
            self.arm.step(self.park_q["left"], q_up, 0.07, 0.07, seconds=0.8)
            # 收拢手指再回程，避免张开的指尖把刚放好的长条扫偏（实测 +8 mm）。
            self.arm.step(self.park_q["left"], q_up, 0.07, 0.03, seconds=0.4)
        self._log_bar(bar, "after_q_up")
        # 直接从格位上方回到右臂停车位，不再绕经交接位 `qr`——那条关节空间
        # 路径会从后两格上方扫过，把刚放好的长条再推偏 ~9 mm。
        self.arm.step(self.park_q["left"], self.park_q["right"], 0.07, 0.03, seconds=1.1)
        self._log_bar(bar, "parked")
        self.log(f"大件 {bar['object_id']} 已交接并放入格位 {slot_index}")
        return True

    def _log_bar(self, bar: dict[str, Any], stage: str) -> None:
        pos = self.arm.object_pose(bar["object_id"])[:3, 3]
        self.log(f"  [bar:{stage}] {np.round(pos, 4)}")

    # ── 主流程 ───────────────────────────────────────────────────────
    def run(self, *, video_path: str | None = None) -> dict[str, Any]:
        self._start_time = self.env.elapsed_time_s
        if video_path:
            self.keep_frames = True
            self._video_path = video_path
            # 没有 viewer/cameras 时也要在每个仿真步回调，才能按帧率录像。
            if self.arm.on_step is None:
                self.arm.on_step = self._on_step
        self.scan_parts()
        self.scan_bins()
        self.scan_bars()
        if self.max_parts is not None:
            self.parts = self.parts[: int(self.max_parts)]
        self.arm.step(self.park_q["left"], self.park_q["right"], 0.07, 0.07, seconds=2.0)
        self._settle(0.15)
        self._record_frame(force=True)

        # 小件：左右分工，顺序执行
        for ordinal, task in enumerate(self.parts):
            if not self._can_start(SMALL_PART_TIME_BUDGET_S):
                self.log("剩余时间不足一个抓放周期，停止新动作")
                break
            side = "left" if task.x < -0.20 else "right"
            self.log(f"小件 {task.object_id} {task.color}/{task.shape} -> {side}")
            self.attempted_ids.add(task.object_id)
            ok = self._pick_place(task, ordinal, side)
            if not ok and side == "right" and self.last_failure != "miss":
                # 右臂失败时让左臂再试；抓空说明工件已不在检测位置，换臂也没用。
                self._pick_place(task, ordinal, "left")
            self._record_frame()
        # 抓大件前补扫台面：确认没有遗留小件（有的话先补拣）
        self.rescan_table_and_recover()
        # 大件交接
        for _ in range(3 if self.do_bars else 0):
            if not self._can_start(BAR_TIME_BUDGET_S):
                break
            if not self.bars:
                break
            self._pick_bar()
            self._record_frame()
        self.close_video()
        report = self.env.evaluate(handover_verified_bars=self.bar_ids)
        return report
