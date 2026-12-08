#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""perception.py — 仅用双腕 RGB-D 的标准场地感知。

* 小件：颜色分割 → 深度反投影到世界 → 顶面点云 → 最小外接矩形 / 高度，
  得到颜色、形状、中心与偏航；
* 收纳盒：蓝色盒体 + 盒底白色贴图；贴图内的彩色/灰色图形给出工单类别；
* 长条件：木色顶面 OBB，给出中心、长轴与端部位置。

所有函数都只接收像素、内参和相机世界位姿，不读取仿真中的工件/收纳盒真值。
"""

from __future__ import annotations

import math
from typing import Any, Iterable

import cv2
import numpy as np

COLOR_RANGES = {
    "red": [((0, 90, 50), (10, 255, 255)), ((170, 90, 50), (180, 255, 255))],
    "yellow": [((18, 90, 90), (38, 255, 255))],
    "blue": [((95, 90, 40), (135, 255, 255))],
}


def optical_to_world_rotation(R_cam: np.ndarray) -> np.ndarray:
    """MuJoCo 相机（-Z 朝前、+Y 朝上）→ ROS 光学（+Z 朝前、+Y 朝下）。"""
    return R_cam @ np.diag([1.0, -1.0, -1.0])


def backproject(
    depth: np.ndarray,
    intrinsic: np.ndarray,
    cam_pos: np.ndarray,
    R_cam: np.ndarray,
) -> np.ndarray:
    h, w = depth.shape[:2]
    fx, fy = float(intrinsic[0, 0]), float(intrinsic[1, 1])
    cx, cy = float(intrinsic[0, 2]), float(intrinsic[1, 2])
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    d = depth.astype(np.float32)
    x = (u - cx) / fx * d
    y = (v - cy) / fy * d
    z = d
    pts = np.stack([x, y, z], axis=-1)
    R = optical_to_world_rotation(R_cam)
    return pts @ R.T + cam_pos.reshape(1, 1, 3)


def _region_mask(xy: np.ndarray, region: dict[str, Any], margin: float = 0.0) -> np.ndarray:
    c = np.asarray(region["center"], dtype=float)
    s = np.asarray(region["size"], dtype=float) / 2.0 + margin
    return (np.abs(xy[:, 0] - c[0]) <= s[0]) & (np.abs(xy[:, 1] - c[1]) <= s[1])


def _rect_yaw(rect) -> float:
    (_, _), (w, h), angle = rect
    a = math.radians(angle)
    if w < h:
        a += math.pi / 2.0
    return (a + math.pi) % math.pi - math.pi


def detect_parts(
    rgb: np.ndarray,
    depth: np.ndarray,
    intrinsic: np.ndarray,
    cam_pos: np.ndarray,
    R_cam: np.ndarray,
    table_z: float,
    region: dict[str, Any],
) -> list[dict[str, Any]]:
    """从一张腕部 RGB-D 图中提取小件。"""
    W = backproject(depth, intrinsic, cam_pos, R_cam)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    parts: list[dict[str, Any]] = []
    kernel = np.ones((3, 3), np.uint8)
    for color, ranges in COLOR_RANGES.items():
        mask = np.zeros(rgb.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.erode(mask, kernel, iterations=1)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        for idx in range(1, n):
            area = int(stats[idx, cv2.CC_STAT_AREA])
            if area < 220:
                continue
            comp = labels == idx
            pts = W[comp]
            if not len(pts):
                continue
            keep = (
                (pts[:, 2] > table_z + 0.002)
                & (pts[:, 2] < table_z + 0.11)
                & _region_mask(pts[:, :2], region, 0.015)
            )
            pts = pts[keep]
            if len(pts) < 25:
                continue
            z_hi = float(np.percentile(pts[:, 2], 97))
            top = pts[pts[:, 2] > z_hi - 0.005]
            if len(top) < 15:
                top = pts
            xy = top[:, :2].astype(np.float32)
            # 单个标准件的最大边约 64 mm（2×4 长方形）。先看整体 OBB：
            # 如果它仍落在一个工件内，就不能按像素面积拆簇——否则一块
            # 64×32 的长方形会被 k-means 切成两个 32×32 方块。
            (_, _), (all_w, all_h), _ = cv2.minAreaRect(xy)
            fits_single = (
                max(all_w, all_h) <= 0.075
                and min(all_w, all_h) <= 0.045
            )
            # 相邻同色件在图像里可能连成一块：整体超出单件尺寸时拆成 2~3 簇。
            k = 1 if fits_single else int(np.clip(round(area / 1400.0), 2, 3))
            clusters: list[np.ndarray] = []
            if k == 1 or len(xy) < 40:
                clusters = [xy]
            else:
                criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.002)
                _, lab, centers = cv2.kmeans(
                    xy, k, None, criteria, 4, cv2.KMEANS_PP_CENTERS
                )
                for ci in range(k):
                    sub = xy[lab.ravel() == ci]
                    if len(sub) >= 15:
                        clusters.append(sub)
            for cluster in clusters:
                rect = cv2.minAreaRect(cluster)
                (cx, cy), (w, h), _ = rect
                if w < 1e-4 or h < 1e-4:
                    continue
                height = z_hi - table_z
                aspect = max(w, h) / max(min(w, h), 1e-6)
                if height > 0.033:
                    shape = "cylinder"
                elif aspect > 1.5:
                    shape = "rectangle"
                else:
                    shape = "square"
                parts.append(
                    {
                        "color": color,
                        "shape": shape,
                        "x": float(cx),
                        "y": float(cy),
                        "top_z": float(z_hi),
                        "height": float(height),
                        "yaw": 0.0 if shape in ("square", "cylinder") else _rect_yaw(rect),
                        "obb_area": float(w * h),
                        "n_points": int(len(cluster)),
                        "area_px": area,
                        "confidence": min(1.0, len(cluster) / 150.0),
                        "source": "wrist",
                    }
                )
    return parts


def merge_parts(parts: Iterable[dict[str, Any]], tol: float = 0.014) -> list[dict[str, Any]]:
    """合并多视角检测；同一工件的中心取平均，保留置信度最高的形状/颜色。"""
    clusters: list[list[dict[str, Any]]] = []
    for p in sorted(parts, key=lambda item: -item.get("confidence", 0.0)):
        for cluster in clusters:
            q = cluster[0]
            if math.hypot(p["x"] - q["x"], p["y"] - q["y"]) <= tol:
                cluster.append(p)
                break
        else:
            clusters.append([p])
    merged: list[dict[str, Any]] = []
    for cluster in clusters:
        best = max(cluster, key=lambda item: item.get("confidence", 0.0))
        x = float(np.mean([item["x"] for item in cluster]))
        y = float(np.mean([item["y"] for item in cluster]))
        merged.append({**best, "x": x, "y": y})
    return merged


def detect_bins(
    rgb: np.ndarray,
    depth: np.ndarray,
    intrinsic: np.ndarray,
    cam_pos: np.ndarray,
    R_cam: np.ndarray,
    table_z: float,
    layout: dict[str, Any],
    mode: str,
) -> dict[int, str]:
    """识别盒底贴图，返回 ``{bin_index: category}``。"""
    W = backproject(depth, intrinsic, cam_pos, R_cam)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    white = cv2.inRange(hsv, np.array([0, 0, 170]), np.array([180, 42, 255]))
    kernel = np.ones((3, 3), np.uint8)
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
    n, labels, stats, cents = cv2.connectedComponentsWithStats(white, 8)
    centers = np.asarray(layout["bins"]["centers"], dtype=float)
    sizes = np.asarray(layout["bins"]["size"], dtype=float)
    result: dict[int, str] = {}
    for idx in range(1, n):
        area = int(stats[idx, cv2.CC_STAT_AREA])
        if area < 800 or area > 12000:
            continue
        comp = labels == idx
        pts = W[comp]
        if len(pts) < 30:
            continue
        z = float(np.median(pts[:, 2]))
        if not (table_z - 0.005 <= z <= table_z + 0.035):
            continue
        uc, vc = cents[idx]
        cx, cy = float(np.median(pts[:, 0])), float(np.median(pts[:, 1]))
        # 贴图必须在某个收纳盒口内
        best_bin = None
        best_dist = 1e9
        for bi, (bx, by) in enumerate(centers):
            dist = math.hypot(cx - bx, cy - by)
            if dist < best_dist and dist <= 0.07:
                best_dist = dist
                best_bin = bi
        if best_bin is None:
            continue
        # 贴图内部：白色贴图外框的填充区域内、非白色的彩色块或灰色图形
        x0, y0 = int(stats[idx, cv2.CC_STAT_LEFT]), int(stats[idx, cv2.CC_STAT_TOP])
        w = int(stats[idx, cv2.CC_STAT_WIDTH])
        h = int(stats[idx, cv2.CC_STAT_HEIGHT])
        sub_hsv = hsv[y0 : y0 + h, x0 : x0 + w]
        sub_white = white[y0 : y0 + h, x0 : x0 + w] > 0
        sub_lab = labels[y0 : y0 + h, x0 : x0 + w]
        comp_local = (sub_lab == idx).astype(np.uint8) * 255
        cnts_out, _ = cv2.findContours(comp_local, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts_out:
            continue
        outer = max(cnts_out, key=cv2.contourArea)
        hull = cv2.convexHull(outer)
        filled = np.zeros_like(comp_local)
        cv2.drawContours(filled, [hull], -1, 255, thickness=cv2.FILLED)
        inner = (filled > 0) & (~sub_white) & ((sub_hsv[:, :, 1] > 50) | (sub_hsv[:, :, 2] < 170))
        inner_u8 = (inner.astype(np.uint8) * 255)
        inner_u8 = cv2.morphologyEx(inner_u8, cv2.MORPH_OPEN, kernel)
        cnts, _ = cv2.findContours(inner_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            continue
        cnt = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(cnt) < 50:
            continue
        if mode == "color":
            mean_hsv = cv2.mean(sub_hsv, mask=inner_u8)[0]
            hue = mean_hsv
            if hue < 12 or hue >= 168:
                category = "red"
            elif 18 <= hue <= 40:
                category = "yellow"
            else:
                category = "blue"
        else:
            (rw, rh) = cv2.minAreaRect(cnt)[1]
            aspect = max(rw, rh) / max(min(rw, rh), 1e-6)
            area_c = cv2.contourArea(cnt)
            per = max(cv2.arcLength(cnt, True), 1e-6)
            circularity = 4.0 * math.pi * area_c / (per * per)
            white_area = max(float(stats[idx, cv2.CC_STAT_AREA]), 1.0)
            fill = area_c / white_area
            # 圆形先看圆度；长方形贴图的图形占白色贴图面积明显更大（70×40 对
            # 50×50），方形占比约 0.5。
            if circularity > 0.755:
                category = "cylinder"
            elif aspect > 1.5 or fill > 0.62:
                category = "rectangle"
            else:
                category = "square"
        result[best_bin] = category
    return result


WOOD_RANGES = [((5, 15, 80), (40, 230, 255))]


def detect_bars(
    rgb: np.ndarray,
    depth: np.ndarray,
    intrinsic: np.ndarray,
    cam_pos: np.ndarray,
    R_cam: np.ndarray,
    table_z: float,
    layout: dict[str, Any],
) -> list[dict[str, Any]]:
    """识别大件长条件；返回中心/偏航/端部。"""
    W = backproject(depth, intrinsic, cam_pos, R_cam)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = np.zeros(rgb.shape[:2], np.uint8)
    for lo, hi in WOOD_RANGES:
        mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    region = layout["bar_region"]
    bars: list[dict[str, Any]] = []
    for idx in range(1, n):
        if int(stats[idx, cv2.CC_STAT_AREA]) < 400:
            continue
        comp = labels == idx
        pts = W[comp]
        keep = (
            (pts[:, 2] > table_z + 0.004)
            & (pts[:, 2] < table_z + 0.035)
            & _region_mask(pts[:, :2], region, 0.02)
        )
        pts = pts[keep]
        if len(pts) < 60:
            continue
        z_hi = float(np.percentile(pts[:, 2], 97))
        top = pts[pts[:, 2] > z_hi - 0.004]
        xy = top[:, :2].astype(np.float32)
        # 三根长条件可能连成一块：按 y 方向拆成 1~3 组
        y_span = float(xy[:, 1].max() - xy[:, 1].min())
        k = 3 if y_span > 0.12 else 1
        groups: list[np.ndarray] = []
        if k == 1:
            groups = [xy]
        else:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.002)
            _, lab, _ = cv2.kmeans(xy, k, None, criteria, 4, cv2.KMEANS_PP_CENTERS)
            for ci in range(k):
                sub = xy[lab.ravel() == ci]
                if len(sub) >= 30:
                    groups.append(sub)
        for group in groups:
            rect = cv2.minAreaRect(group)
            (cx, cy), (w, h), _ = rect
            if min(w, h) < 0.02:
                continue
            long_axis = 0.0 if w >= h else math.pi / 2.0
            yaw = _rect_yaw(rect)
            bars.append(
                {
                    "x": float(cx),
                    "y": float(cy),
                    "z": float(z_hi),
                    "yaw": yaw,
                    "length": float(max(w, h)),
                    "width": float(min(w, h)),
                    "source": "wrist",
                }
            )
    bars.sort(key=lambda item: item["y"])
    return bars
