from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np

def _resolve_repo_root() -> Path:
    """Locate the package data root (configs/assets/robots).

    Installed layout: ``share/litearm_sorting_sim``. Source layout: the ROS
    package root, two levels above this file (``.../litearm_sorting_sim/
    litearm_sorting_sim/arena/layout.py``).
    """
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory("litearm_sorting_sim"))
        if (share / "configs" / "arena_layout.json").is_file():
            return share
    except Exception:
        pass
    return Path(__file__).resolve().parents[2]


REPO_ROOT = _resolve_repo_root()


def load_arena_config(
    layout_path: str | Path | None = None,
    catalog_path: str | Path | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    lp = Path(layout_path) if layout_path else REPO_ROOT / "configs/arena_layout.json"
    cp = Path(catalog_path) if catalog_path else REPO_ROOT / "configs/parts_catalog.json"
    return json.loads(lp.read_text(encoding="utf-8")), json.loads(cp.read_text(encoding="utf-8"))


def _rect_poly(center: np.ndarray, size: np.ndarray, yaw: float) -> np.ndarray:
    half = np.asarray(size, dtype=float)[:2] / 2.0
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], dtype=float) * half
    c, s = math.cos(yaw), math.sin(yaw)
    return corners @ np.array([[c, s], [-s, c]]) + np.asarray(center, dtype=float)[:2]


def _polys_overlap(a: np.ndarray, b: np.ndarray) -> bool:
    for poly in (a, b):
        for edge in (poly[1] - poly[0], poly[2] - poly[1]):
            axis = np.array([-edge[1], edge[0]])
            pa, pb = a @ axis, b @ axis
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def inside_region(poly: np.ndarray, region: dict[str, Any], margin: float = 0.0) -> bool:
    center = np.asarray(region["center"], dtype=float)
    half = np.asarray(region["size"], dtype=float) / 2.0 - margin
    return bool(np.all(poly >= center - half - 1e-10) and np.all(poly <= center + half + 1e-10))


def _pack_items(
    rng: np.random.Generator,
    items: list[dict[str, Any]],
    region: dict[str, Any],
    yaw_deg: list[float],
    cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    order = sorted(range(len(items)), key=lambda i: float(np.prod(items[i]["size"][:2])), reverse=True)
    center = np.asarray(region["center"], dtype=float)
    size = np.asarray(region["size"], dtype=float)
    margin = float(cfg["boundary_margin"])
    usable = size - 2.0 * margin
    if len(items) == 18:
        nx, ny = 6, 3
    elif len(items) == 3:
        nx, ny = 1, 3
    else:
        nx, ny = max(1, int(round(math.sqrt(len(items))))), max(1, len(items))
    cell_w, cell_h = usable[0] / nx, usable[1] / ny

    for _ in range(int(cfg["max_restarts"])):
        cells = [(ix, iy) for ix in range(nx) for iy in range(ny)]
        rng.shuffle(cells)
        placed: dict[int, dict[str, Any]] = {}
        occupied: list[np.ndarray] = []
        for idx_ord, i in enumerate(order):
            item = items[i]
            ix, iy = cells[idx_ord % len(cells)]
            cc = np.array([
                (center[0] - usable[0] / 2.0) + (ix + 0.5) * cell_w,
                (center[1] - usable[1] / 2.0) + (iy + 0.5) * cell_h,
            ])
            for attempt in range(int(cfg["max_attempts_per_object"])):
                if attempt < int(cfg["max_attempts_per_object"]) // 2:
                    xy = cc + np.array([rng.uniform(-cell_w * 0.28, cell_w * 0.28), rng.uniform(-cell_h * 0.28, cell_h * 0.28)])
                else:
                    xy = rng.uniform(center - size / 2.0, center + size / 2.0)
                yaw = math.radians(float(rng.uniform(*yaw_deg)))
                poly = _rect_poly(xy, item["size"][:2], yaw)
                inflated = _rect_poly(xy, np.asarray(item["size"][:2]) + float(cfg["gap"]), yaw)
                if inside_region(poly, region, margin) and not any(_polys_overlap(inflated, p) for p in occupied):
                    placed[i] = dict(item, xy=xy.tolist(), yaw=yaw)
                    occupied.append(inflated)
                    break
            else:
                break
        if len(placed) == len(items):
            return [placed[i] for i in range(len(items))]
    raise RuntimeError(f"Failed to sample non-overlapping layout for {len(items)} items")


def generate_episode_spec(
    layout: dict[str, Any],
    catalog: dict[str, Any],
    seed: int = 42,
    mode: str = "color",
    stage: str = "prelim",
) -> dict[str, Any]:
    """Generate a deterministic, rule-compliant arena reset specification.

    Args:
        layout: Standard arena layout dictionary (`configs/arena_layout.json`).
        catalog: Standard small-part catalog (`configs/parts_catalog.json`).
        seed: Random seed controlling part placement, bin sticker permutation, and obstacle location.
        mode: Classification rule — "color" (red/yellow/blue) or "shape" (square/rectangle/cylinder).
        stage: Competition stage — "prelim" (no obstacle) or "final" (1 random foam pillar in obstacle_region).
    """
    if mode not in ("color", "shape"):
        raise ValueError(f"mode must be 'color' or 'shape', got {mode!r}")
    if stage not in ("prelim", "final"):
        raise ValueError(f"stage must be 'prelim' or 'final', got {stage!r}")

    streams = np.random.SeedSequence([int(seed), 0 if mode == "color" else 1, 0 if stage == "prelim" else 1]).spawn(4)
    rng_small = np.random.default_rng(streams[0])
    rng_bars = np.random.default_rng(streams[1])
    rng_order = np.random.default_rng(streams[2])
    rng_obs = np.random.default_rng(streams[3])

    copies = int(layout["sampling"]["copies_per_shape_color"])
    small: list[dict[str, Any]] = []
    for shape, spec in catalog["shapes"].items():
        for color in catalog["colors"]:
            for k in range(copies):
                small.append({
                    "id": f"{shape}_{color}_{k}",
                    "kind": "small",
                    "shape": shape,
                    "color": color,
                    "size": list(spec["size_m"]),
                    "mass": float(spec["mass_kg"]),
                })

    bars = [
        {
            "id": f"bar_{i}",
            "kind": "bar",
            "shape": "bar",
            "color": "wood",
            "size": list(layout["bars"]["size"]),
            "mass": float(layout["bars"]["mass"]),
        }
        for i in range(int(layout["bars"]["count"]))
    ]

    small = _pack_items(rng_small, small, layout["small_region"], layout["sampling"]["small_yaw_deg"], layout["sampling"])
    bars = _pack_items(rng_bars, bars, layout["bar_region"], layout["sampling"]["bar_yaw_deg"], layout["sampling"])

    top_z = float(layout["table"]["top_z"])
    clearance = float(layout["sampling"]["spawn_clearance"])
    for item in small + bars:
        item["position"] = [item["xy"][0], item["xy"][1], top_z + item["size"][2] / 2.0 + clearance]
        item["quaternion_wxyz"] = [math.cos(item["yaw"] / 2.0), 0.0, 0.0, math.sin(item["yaw"] / 2.0)]

    categories = ["red", "yellow", "blue"] if mode == "color" else ["square", "rectangle", "cylinder"]
    perm = list(rng_order.permutation(categories))
    bin_categories = {i: str(perm[i]) for i in range(3)}

    obstacle = None
    if stage == "final":
        obs_cfg = layout["obstacle_region"]
        cx, cy = obs_cfg["center"]
        sx, sy = obs_cfg["size"]
        r = float(obs_cfg["pillar_radius"])
        h = float(obs_cfg["pillar_height"])
        ox = float(rng_obs.uniform(cx - sx / 2.0 + r + 0.01, cx + sx / 2.0 - r - 0.01))
        oy = float(rng_obs.uniform(cy - sy / 2.0 + r + 0.01, cy + sy / 2.0 - r - 0.01))
        obstacle = {
            "id": "final_obstacle_pillar",
            "position": [ox, oy, top_z + h / 2.0 + 0.001],
            "radius": r,
            "height": h,
            "mass": float(obs_cfg["pillar_mass"]),
            "color": list(obs_cfg["pillar_color"]),
        }

    return {
        "seed": int(seed),
        "mode": mode,
        "stage": stage,
        "bin_categories": bin_categories,
        "objects": small + bars,
        "obstacle": obstacle,
    }
