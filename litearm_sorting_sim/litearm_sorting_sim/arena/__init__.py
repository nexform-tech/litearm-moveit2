from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any

from .layout import REPO_ROOT, load_arena_config, generate_episode_spec
from .robot_mount import (
    RobotMountConfig,
    load_robot_config,
    validate_instantiated_robot,
    validate_robot_config,
)
from .referee import ArenaReferee


def resolve_backend(backend: str = "auto") -> str:
    b = str(backend).lower()
    if b in ("isaac", "mujoco"):
        return b
    if b != "auto":
        raise ValueError(f"Unsupported backend {backend!r}; expected 'auto', 'isaac', or 'mujoco'")
    if importlib.util.find_spec("isaaclab") is not None:
        return "isaac"
    if importlib.util.find_spec("mujoco") is not None:
        return "mujoco"
    raise ImportError("Neither Isaac Lab (`isaaclab`) nor MuJoCo (`mujoco`) is installed in the current Python environment.")


def make_env(
    backend: str = "auto",
    robot_config_path: str | Path | None = None,
    seed: int = 42,
    mode: str = "color",
    stage: str = "prelim",
    **kwargs: Any,
):
    """Instantiate either the Isaac Sim (`SortingArenaEnv`) or MuJoCo (`MujocoSortingArenaEnv`) arena."""
    chosen = resolve_backend(backend)
    if chosen == "mujoco":
        from .mujoco_env import MujocoSortingArenaEnv

        return MujocoSortingArenaEnv(
            robot_config_path=robot_config_path,
            seed=seed,
            mode=mode,
            stage=stage,
        )
    from .env import SortingArenaEnv

    return SortingArenaEnv(
        robot_config_path=robot_config_path,
        seed=seed,
        mode=mode,
        stage=stage,
        **kwargs,
    )


__all__ = [
    "REPO_ROOT",
    "load_arena_config",
    "generate_episode_spec",
    "RobotMountConfig",
    "load_robot_config",
    "validate_robot_config",
    "validate_instantiated_robot",
    "ArenaReferee",
    "resolve_backend",
    "make_env",
]
