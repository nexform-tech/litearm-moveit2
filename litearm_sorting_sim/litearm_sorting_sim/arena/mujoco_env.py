from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape

import numpy as np
from scipy.spatial.transform import Rotation

if "MUJOCO_GL" not in os.environ and os.name == "posix" and not os.environ.get("DISPLAY"):
    os.environ["MUJOCO_GL"] = "egl"

import mujoco

from .layout import REPO_ROOT, generate_episode_spec, load_arena_config
from .referee import ArenaReferee
from .robot_mount import (
    RobotMountConfig,
    load_robot_config,
    validate_instantiated_robot,
    validate_robot_config,
)


def _lookat_xyaxes(eye: list[float], target: list[float]) -> str:
    eye_v = np.asarray(eye, dtype=float)
    tgt_v = np.asarray(target, dtype=float)
    fwd = tgt_v - eye_v
    fwd = fwd / max(1e-12, float(np.linalg.norm(fwd)))
    up_ref = np.array([0.0, 1.0, 0.0]) if abs(float(fwd[2])) > 0.98 else np.array([0.0, 0.0, 1.0])
    right = np.cross(fwd, up_ref)
    right = right / max(1e-12, float(np.linalg.norm(right)))
    up = np.cross(right, fwd)
    up = up / max(1e-12, float(np.linalg.norm(up)))
    vals = [*right.tolist(), *up.tolist()]
    return " ".join(f"{v:.6f}" for v in vals)


def _fovy_deg_and_intrinsic(width: int, height: int, focal_length_mm: float, horizontal_aperture_mm: float) -> tuple[float, np.ndarray]:
    fx = float(focal_length_mm) / float(horizontal_aperture_mm) * float(width)
    fy = fx
    fovy_deg = 2.0 * math.degrees(math.atan(float(height) / (2.0 * fy)))
    K = np.array(
        [[fx, 0.0, width / 2.0], [0.0, fy, height / 2.0], [0.0, 0.0, 1.0]],
        dtype=np.float32,
    )
    return fovy_deg, K


def _ros_offset_to_mj_quat_wxyz(offset_rpy_deg: tuple[float, float, float]) -> list[float]:
    """Convert ROS optical frame (+Z forward, +Y down, +X right) Euler XYZ to MuJoCo camera quat (wxyz, -Z forward, +Y up)."""
    R_ros = Rotation.from_euler("xyz", offset_rpy_deg, degrees=True).as_matrix()
    R_mj = R_ros @ np.diag([1.0, -1.0, -1.0])
    q_xyzw = Rotation.from_matrix(R_mj).as_quat()
    return [float(q_xyzw[3]), float(q_xyzw[0]), float(q_xyzw[1]), float(q_xyzw[2])]


class MujocoSortingArenaEnv:
    """Lightweight MuJoCo backend for Dual-Arm Visual Sorting Line (1:1 API parity with Isaac Sim backend).

    Requires ONLY `mujoco`, `numpy`, `scipy`, `pyyaml`, `pillow` — runs on regular CPUs/laptops without Isaac Sim.
    Supports both MJCF (.xml) and URDF (.urdf) custom dual-arm robot models via `robot_config.yaml`.
    """

    def __init__(
        self,
        robot_config_path: str | Path | None = None,
        seed: int = 42,
        mode: str = "color",
        stage: str = "prelim",
    ):
        self.layout, self.catalog = load_arena_config()
        self.dt = float(self.layout["physics"]["dt"])
        self._mj_dt = 0.002
        self._inner_steps = max(1, int(round(self.dt / self._mj_dt)))
        self._mj_dt = self.dt / self._inner_steps
        self.time_limit_s = float(self.layout.get("rules", {}).get("time_limit_s", 300.0))
        self._max_arm_vel_rad_s = [
            math.radians(float(v)) for v in self.layout["robot_mount_zones"]["max_joint_vel_deg_s"]
        ]
        self.robot_cfg: RobotMountConfig | None = None

        if robot_config_path is not None:
            self.robot_cfg = load_robot_config(robot_config_path)
            if self.robot_cfg.asset_type == "usd":
                raise ValueError("USD (.usd) models require Isaac Sim (`--backend isaac`). For MuJoCo, use URDF (.urdf) or MJCF (.xml).")
            errs = validate_robot_config(self.robot_cfg, self.layout)
            if errs:
                raise ValueError("Invalid robot_config.yaml:\n  - " + "\n  - ".join(errs))

        self.spec = generate_episode_spec(self.layout, self.catalog, seed=seed, mode=mode, stage=stage)
        self.referee = ArenaReferee(self.layout, self.spec)

        self._build_model()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        self._renderers: dict[tuple[int, int], mujoco.Renderer] = {}
        self._cam_intrinsics: dict[str, np.ndarray] = {}
        self._cam_sizes: dict[str, tuple[int, int]] = {}
        self._cam_depth_enabled: dict[str, bool] = {}

        if self.robot_cfg is not None:
            self._setup_mounted_robots(self.robot_cfg)

        self._initial_bin_xy = [list(c) for c in self.layout["bins"]["centers"]]
        self._initial_obs_xy = self.spec["obstacle"]["position"][:2] if self.spec["obstacle"] else None
        self.elapsed_time_s = 0.0
        self._episode_active = False
        self.reset(seed=seed, mode=mode, stage=stage)

    # ------------------------------------------------------------------
    # XML Construction & Robot Attachment (MjSpec)
    # ------------------------------------------------------------------
    def _box_xml(self, name: str, pos: list[float], size_full: list[float], rgba: list[float], collision: bool = False) -> str:
        hx, hy, hz = [float(v) / 2.0 for v in size_full]
        p = " ".join(f"{float(v):.6f}" for v in pos)
        c = " ".join(f"{float(v):.4f}" for v in rgba)
        col = 'contype="1" conaffinity="1"' if collision else 'contype="0" conaffinity="0"'
        return f'<geom name="{escape(name)}" type="box" pos="{p}" size="{hx:.6f} {hy:.6f} {hz:.6f}" rgba="{c}" {col}/>'

    def _frame_xml(self, prefix: str, center: list[float], size: list[float], rgb: list[float], dashed: bool = False, width: float = 0.003) -> list[str]:
        z = float(self.layout["table"]["top_z"]) + 0.0003
        rgba = [*rgb, 1.0]
        out: list[str] = []
        for axis in range(2):
            other = 1 - axis
            for sign in (-1, 1):
                length = float(size[axis])
                n = max(1, int(length / 0.032)) if dashed else 1
                for j in range(n):
                    pos = [float(center[0]), float(center[1]), z]
                    pos[other] += sign * (float(size[other]) / 2.0 + width / 2.0)
                    pos[axis] += -length / 2.0 + (j + 0.5) * length / n
                    dims = [width, width, 0.0003]
                    dims[axis] = length / n * (0.60 if dashed else 1.0)
                    out.append(self._box_xml(f"{prefix}_{axis}_{sign+1}_{j}", pos, dims, rgba, collision=False))
        return out

    def _build_arena_xml(self) -> str:
        top = float(self.layout["table"]["top_z"])
        tsx, tsy, tsz = [float(v) for v in self.layout["table"]["size"]]
        tcx, tcy = [float(v) for v in self.layout["table"]["center_xy"]]
        rear_y = tcy - tsy / 2.0
        rear_depth = max(0.02, -rear_y)
        fric = float(self.layout["physics"]["friction"])

        assets: list[str] = [
            '<texture type="skybox" builtin="flat" rgb1="0.46 0.50 0.54" rgb2="0.46 0.50 0.54" width="32" height="32"/>'
        ]
        # Small block STL meshes
        for shape, sspec in self.catalog["shapes"].items():
            mpath = (REPO_ROOT / sspec["mesh"]).resolve()
            assets.append(f'<mesh name="mesh_{shape}" file="{escape(str(mpath))}" scale="1 1 1"/>')

        # All bin stickers + slot marker textures & materials
        sticker_files = {
            "color_red": "color_red.png",
            "color_yellow": "color_yellow.png",
            "color_blue": "color_blue.png",
            "shape_square": "shape_square.png",
            "shape_rectangle": "shape_rectangle.png",
            "shape_cylinder": "shape_circle.png",
            "slot_marker": "slot_marker.png",
        }
        for key, fname in sticker_files.items():
            fpath = (REPO_ROOT / "assets/stickers" / fname).resolve()
            assets.append(f'<texture name="tex_{key}" type="2d" file="{escape(str(fpath))}"/>')
            assets.append(f'<material name="mat_{key}" texture="tex_{key}" texuniform="false" texrepeat="1 1" reflectance="0.0" shininess="0.0" specular="0.0"/>')

        world: list[str] = [
            '<light name="light_top" pos="0 0.225 3.0" dir="0 0 -1" diffuse="0.58 0.58 0.58" ambient="0.32 0.32 0.32" specular="0.05 0.05 0.05" castshadow="false"/>',
            '<light name="light_front" pos="0 -1.4 2.2" dir="0 0.6 -0.8" diffuse="0.25 0.25 0.25" specular="0.02 0.02 0.02" castshadow="false"/>',
            self._box_xml("ground", [0.0, 0.0, -0.01], [20.0, 20.0, 0.02], [0.14, 0.17, 0.20, 1.0], collision=True),
            self._box_xml("table", [tcx, tcy, top - tsz / 2.0], [tsx, tsy, tsz], [*self.layout["table"]["color"], 1.0], collision=True),
            self._box_xml("table_rear_zone", [tcx, rear_y + rear_depth / 2.0, top + 0.0001], [tsx - 0.008, rear_depth - 0.004, 0.0002], [*self.layout["table"]["rear_zone_color"], 1.0], collision=False),
        ]
        world.extend(self._frame_xml("table_border", [tcx, tcy], [tsx - 0.008, tsy - 0.008], [0.12, 0.14, 0.16], dashed=False, width=0.005))
        for i, xy in enumerate(self.layout["robot_mount_zones"]["recommended_base_xy"]):
            world.extend(self._frame_xml(f"base_box_{i}", xy, self.layout["robot_mount_zones"]["base_box_size_xy"], [0.36, 0.40, 0.45], dashed=True, width=0.0025))

        n_mid = 28
        seg_len = (tsx - 0.02) / n_mid
        for j in range(n_mid):
            mx = tcx - (tsx - 0.02) / 2.0 + (j + 0.5) * seg_len
            world.append(self._box_xml(f"baseline_{j}", [mx, 0.0, top + 0.0002], [seg_len * 0.55, 0.003, 0.00025], [0.45, 0.49, 0.54, 1.0], collision=False))

        lx, ly = tsx / 2.0 - 0.06, tsy / 2.0 - 0.06
        for i, (x, y) in enumerate([(tcx - lx, tcy - ly), (tcx + lx, tcy - ly), (tcx - lx, tcy + ly), (tcx + lx, tcy + ly)]):
            world.append(self._box_xml(f"leg_{i}", [x, y, (top - tsz) / 2.0], [0.045, 0.045, top - tsz], [0.22, 0.25, 0.28, 1.0], collision=True))

        styles = [
            ("small_region", [0.16, 0.38, 0.86], False),
            ("bin_region", [0.82, 0.22, 0.20], True),
            ("bar_region", [0.18, 0.55, 0.34], False),
            ("slot_region", [0.80, 0.54, 0.16], False),
            ("obstacle_region", [0.86, 0.58, 0.18], True),
        ]
        for rname, col, dashed in styles:
            world.extend(self._frame_xml(rname, self.layout[rname]["center"], self.layout[rname]["size"], col, dashed=dashed))

        # Slot frames & markers
        ms = float(self.layout["slots"]["marker_size"]) / 2.0
        for i, xy in enumerate(self.layout["slots"]["centers"]):
            world.extend(self._frame_xml(f"slot_{i}", xy, self.layout["slots"]["size"], [0.80, 0.54, 0.16]))
            mx = xy[0] + float(self.layout["slots"]["size"][0]) / 2.0 - 0.018
            world.append(
                f'<geom name="slot_marker_{i}" type="box" pos="{mx:.6f} {xy[1]:.6f} {top + 0.0004:.6f}" '
                f'size="{ms:.6f} {ms:.6f} 0.0003" material="mat_slot_marker" rgba="1 1 1 1" contype="0" conaffinity="0"/>'
            )

        # Spectator cameras
        for cname, ccfg in self.layout["spectator_cameras"].items():
            fovy, _ = _fovy_deg_and_intrinsic(int(ccfg["width"]), int(ccfg["height"]), float(ccfg["focal_length"]), 30.0)
            pos_str = " ".join(f"{float(v):.6f}" for v in ccfg["eye"])
            xyaxes = _lookat_xyaxes(ccfg["eye"], ccfg["target"])
            world.append(f'<camera name="spectator_{cname}" pos="{pos_str}" xyaxes="{xyaxes}" fovy="{fovy:.4f}"/>')

        # 18 small blocks + 3 wood bars
        for item in self.spec["objects"]:
            oid = item["id"]
            p = " ".join(f"{float(v):.6f}" for v in item["position"])
            q = " ".join(f"{float(v):.6f}" for v in item["quaternion_wxyz"])
            mass = float(item["mass"])
            if item["kind"] == "small":
                rgba = " ".join(f"{float(v):.4f}" for v in [*self.catalog["colors"][item["color"]], 1.0])
                geom = f'<geom name="{oid}_geom" type="mesh" mesh="mesh_{item["shape"]}" rgba="{rgba}" mass="{mass:.4f}" friction="{fric:.2f} 0.005 0.0001"/>'
            else:
                hx, hy, hz = [float(v) / 2.0 for v in item["size"]]
                rgba = " ".join(f"{float(v):.4f}" for v in [*self.layout["bars"]["color"], 1.0])
                geom = f'<geom name="{oid}_geom" type="box" size="{hx:.6f} {hy:.6f} {hz:.6f}" rgba="{rgba}" mass="{mass:.4f}" friction="{fric:.2f} 0.005 0.0001"/>'
            world.append(f'<body name="{oid}" pos="{p}" quat="{q}"><freejoint name="{oid}_jnt"/>{geom}</body>')

        # 3 open blue bins + bottom sticker geoms
        bins = self.layout["bins"]
        sx, sy, sz = [float(v) for v in bins["size"]]
        w = float(bins["wall"])
        stx, sty = [float(v) / 2.0 for v in bins["sticker_size_xy"]]
        b_rgba = " ".join(f"{float(v):.4f}" for v in [*bins["color"], 1.0])
        bmass_per_wall = float(bins["mass"]) / 5.0
        for i, xy in enumerate(bins["centers"]):
            cat = self.spec["bin_categories"][i]
            mkey = f"{self.spec['mode']}_{cat}"
            walls = [
                ([sx, sy, w], [0, 0, -sz / 2.0 + w / 2.0]),
                ([w, sy, sz], [-sx / 2.0 + w / 2.0, 0, 0]),
                ([w, sy, sz], [sx / 2.0 - w / 2.0, 0, 0]),
                ([sx - 2 * w, w, sz], [0, -sy / 2.0 + w / 2.0, 0]),
                ([sx - 2 * w, w, sz], [0, sy / 2.0 - w / 2.0, 0]),
            ]
            w_xml = []
            for j, (ws, wp) in enumerate(walls):
                w_xml.append(
                    f'<geom name="bin_{i}_wall_{j}" type="box" pos="{wp[0]:.6f} {wp[1]:.6f} {wp[2]:.6f}" '
                    f'size="{ws[0]/2:.6f} {ws[1]/2:.6f} {ws[2]/2:.6f}" rgba="{b_rgba}" mass="{bmass_per_wall:.4f}" friction="{fric:.2f} 0.005 0.0001"/>'
                )
            w_xml.append(
                f'<geom name="bin_{i}_sticker" type="box" pos="0 0 {-sz/2.0 + w + 0.0004:.6f}" '
                f'size="{stx:.6f} {sty:.6f} 0.0003" material="mat_{mkey}" rgba="1 1 1 1" contype="0" conaffinity="0"/>'
            )
            world.append(
                f'<body name="bin_{i}" pos="{xy[0]:.6f} {xy[1]:.6f} {top + sz/2.0 + 0.001:.6f}">'
                f'<freejoint name="bin_{i}_jnt"/>{"".join(w_xml)}</body>'
            )

        # Final-stage obstacle pillar
        obs_cfg = self.layout["obstacle_region"]
        init_pos = self.spec["obstacle"]["position"] if self.spec["obstacle"] else [0.0, 0.0, -5.0]
        orad = float(obs_cfg["pillar_radius"])
        oh = float(obs_cfg["pillar_height"]) / 2.0
        ocol = " ".join(f"{float(v):.4f}" for v in [*obs_cfg["pillar_color"], 1.0])
        world.append(
            f'<body name="obstacle" pos="{init_pos[0]:.6f} {init_pos[1]:.6f} {init_pos[2]:.6f}">'
            f'<freejoint name="obstacle_jnt"/>'
            f'<geom name="obstacle_geom" type="cylinder" size="{orad:.6f} {oh:.6f}" rgba="{ocol}" mass="{float(obs_cfg["pillar_mass"]):.4f}" friction="{fric:.2f} 0.005 0.0001"/>'
            f'</body>'
        )

        # Robot mount pedestals (if configured)
        if self.robot_cfg is not None:
            for side, xy in (("left", self.robot_cfg.left_base_xy), ("right", self.robot_cfg.right_base_xy)):
                if self.robot_cfg.mount_height_m > 0.0:
                    world.append(
                        self._box_xml(
                            f"mount_{side}",
                            [xy[0], xy[1], top + self.robot_cfg.mount_height_m / 2.0],
                            [*self.robot_cfg.mount_size_xy, self.robot_cfg.mount_height_m],
                            [0.20, 0.24, 0.28, 1.0],
                            collision=True,
                        )
                    )

        return (
            f'<mujoco model="visual_sorting_arena">'
            f'<compiler angle="radian" autolimits="true"/>'
            f'<option timestep="{self._mj_dt:.6f}" gravity="0 0 -9.81" impratio="10" cone="elliptic" noslip_iterations="3"/>'
            f'<visual>'
            f'<global offwidth="1280" offheight="720"/>'
            f'<rgba haze="0.45 0.49 0.53 1"/>'
            f'</visual>'
            f'<asset>{"".join(assets)}</asset>'
            f'<worldbody>{"".join(world)}</worldbody>'
            f'</mujoco>'
        )

    def _build_model(self) -> None:
        arena_xml = self._build_arena_xml()
        arena_spec = mujoco.MjSpec.from_string(arena_xml)

        if self.robot_cfg is not None:
            cfg = self.robot_cfg
            top = float(self.layout["table"]["top_z"])
            bases = [
                ("left", cfg.left_base_xy, cfg.left_base_yaw_deg),
                ("right", cfg.right_base_xy, cfg.right_base_yaw_deg),
            ]
            for side, xy, yaw_deg in bases:
                robot_spec = mujoco.MjSpec.from_file(str(cfg.asset_path))
                # Attach wrist camera directly onto parent_link body inside child robot_spec
                cam_key = f"wrist_{side}"
                cspec = cfg.cameras[cam_key]
                fovy, _ = _fovy_deg_and_intrinsic(
                    cspec.width, cspec.height, cspec.focal_length_mm, cspec.horizontal_aperture_mm
                )
                parent_body = robot_spec.body(cspec.parent_link)
                if parent_body is None:
                    raise ValueError(f"[{side}] Camera {cam_key!r} parent_link {cspec.parent_link!r} not found in {cfg.asset_path.name}")
                cam = parent_body.add_camera()
                cam.name = cam_key
                cam.pos = list(cspec.offset_xyz)
                cam.quat = _ros_offset_to_mj_quat_wxyz(cspec.offset_rpy_deg)
                cam.fovy = fovy

                # Ensure position actuators exist for all configured arm + gripper joints
                existing_act_joints = {
                    a.target for a in robot_spec.actuators if a.trntype == mujoco.mjtTrn.mjTRN_JOINT
                }
                for jn in cfg.arm_joint_names:
                    if jn not in existing_act_joints:
                        act = robot_spec.add_actuator()
                        act.name = f"act_{jn}"
                        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
                        act.target = jn
                        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
                        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
                        act.gainprm[0] = cfg.arm_stiffness
                        act.biasprm[1] = -cfg.arm_stiffness
                        act.biasprm[2] = -cfg.arm_damping
                for jn in cfg.gripper_joint_names:
                    if jn not in existing_act_joints:
                        act = robot_spec.add_actuator()
                        act.name = f"act_{jn}"
                        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
                        act.target = jn
                        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
                        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
                        act.gainprm[0] = cfg.gripper_stiffness
                        act.biasprm[1] = -cfg.gripper_stiffness
                        act.biasprm[2] = -cfg.gripper_damping

                yaw = math.radians(yaw_deg)
                frame = arena_spec.worldbody.add_frame()
                frame.pos = [xy[0], xy[1], top + cfg.mount_height_m]
                frame.quat = [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]
                arena_spec.attach(robot_spec, prefix=f"{side}_", frame=frame)

        self.model = arena_spec.compile()
        self._sticker_mat_ids = {}
        for key in ("color_red", "color_yellow", "color_blue", "shape_square", "shape_rectangle", "shape_cylinder"):
            self._sticker_mat_ids[key] = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_MATERIAL, f"mat_{key}")
        self._bin_sticker_geom_ids = [
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, f"bin_{i}_sticker") for i in range(3)
        ]

        # Precompute freejoint qpos/dof addresses for objects, bins, obstacle
        self._obj_qpos_adr: dict[str, int] = {}
        self._obj_dof_adr: dict[str, int] = {}
        self._obj_body_id: dict[str, int] = {}
        for item in self.spec["objects"]:
            oid = item["id"]
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{oid}_jnt")
            self._obj_qpos_adr[oid] = int(self.model.jnt_qposadr[jid])
            self._obj_dof_adr[oid] = int(self.model.jnt_dofadr[jid])
            self._obj_body_id[oid] = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, oid))

        self._bin_qpos_adr: list[int] = []
        self._bin_dof_adr: list[int] = []
        self._bin_body_id: list[int] = []
        for i in range(3):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"bin_{i}_jnt")
            self._bin_qpos_adr.append(int(self.model.jnt_qposadr[jid]))
            self._bin_dof_adr.append(int(self.model.jnt_dofadr[jid]))
            self._bin_body_id.append(int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"bin_{i}")))

        ojid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "obstacle_jnt")
        self._obs_qpos_adr = int(self.model.jnt_qposadr[ojid])
        self._obs_dof_adr = int(self.model.jnt_dofadr[ojid])
        self._obs_body_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "obstacle"))

    def _setup_mounted_robots(self, cfg: RobotMountConfig) -> None:
        self._robot_sides: dict[str, dict[str, Any]] = {}
        self._robot_geom_ids: dict[str, set[int]] = {"left": set(), "right": set()}
        self._last_cmd_targets: dict[str, np.ndarray] = {}
        all_errors: list[str] = []

        # Collect geom IDs by side prefix for exact left-arm <-> right-arm contact filtering
        for gid in range(self.model.ngeom):
            bid = int(self.model.geom_bodyid[gid])
            bname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
            if bname.startswith("left_"):
                self._robot_geom_ids["left"].add(gid)
            elif bname.startswith("right_"):
                self._robot_geom_ids["right"].add(gid)

        # Build joint->actuator map
        jnt_to_act: dict[int, int] = {}
        for aid in range(self.model.nu):
            if self.model.actuator_trntype[aid] == mujoco.mjtTrn.mjTRN_JOINT:
                jnt_to_act[int(self.model.actuator_trnid[aid, 0])] = aid

        for side in ("left", "right"):
            prefix = f"{side}_"
            side_jnames: list[str] = []
            for jid in range(self.model.njnt):
                jn = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
                # numpy 2 + mujoco enums: ``np.int32(3) in (mjtJoint...)`` is
                # False even though ``==`` is True, so compare plain ints.
                if jn.startswith(prefix) and int(self.model.jnt_type[jid]) in (
                    int(mujoco.mjtJoint.mjJNT_HINGE),
                    int(mujoco.mjtJoint.mjJNT_SLIDE),
                ):
                    side_jnames.append(jn[len(prefix):])
            side_bnames: list[str] = []
            for bid in range(self.model.nbody):
                bn = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
                if bn.startswith(prefix):
                    side_bnames.append(bn[len(prefix):])

            all_errors.extend(validate_instantiated_robot(side_jnames, side_bnames, cfg, self.layout, side=side))
            if all_errors:
                continue

            ordered_names = list(cfg.arm_joint_names) + list(cfg.gripper_joint_names)
            jids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{prefix}{jn}") for jn in ordered_names]
            qpos_adrs = [int(self.model.jnt_qposadr[j]) for j in jids]
            dof_adrs = [int(self.model.jnt_dofadr[j]) for j in jids]
            act_ids = [jnt_to_act[j] for j in jids]
            default_q = np.array(
                (cfg.default_left_arm_pos if side == "left" else cfg.default_right_arm_pos) + cfg.default_gripper_pos,
                dtype=np.float64,
            )

            # Measure instantiated flange reach via MuJoCo forward kinematics
            flange = cfg.flange_link or cfg.cameras[f"wrist_{side}"].parent_link
            flange_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"{prefix}{flange}")
            top = float(self.layout["table"]["top_z"])
            base_xy = cfg.left_base_xy if side == "left" else cfg.right_base_xy
            base_pos = np.array([base_xy[0], base_xy[1], top + cfg.mount_height_m], dtype=float)
            measured_reach = self._measure_mj_flange_reach(jids[:7], qpos_adrs[:7], flange_bid, base_pos)
            all_errors.extend(
                validate_instantiated_robot(side_jnames, side_bnames, cfg, self.layout, side=side, measured_reach_m=measured_reach)
            )

            self._robot_sides[side] = {
                "joint_names": ordered_names,
                "arm_count": len(cfg.arm_joint_names),
                "jids": jids,
                "qpos_adrs": qpos_adrs,
                "dof_adrs": dof_adrs,
                "act_ids": act_ids,
                "default_q": default_q,
            }
            self._last_cmd_targets[side] = default_q.copy()

            cam_key = f"wrist_{side}"
            cspec = cfg.cameras[cam_key]
            _, K = _fovy_deg_and_intrinsic(cspec.width, cspec.height, cspec.focal_length_mm, cspec.horizontal_aperture_mm)
            self._cam_intrinsics[cam_key] = K
            self._cam_sizes[cam_key] = (cspec.width, cspec.height)
            self._cam_depth_enabled[cam_key] = cspec.enable_depth

        if all_errors:
            raise ValueError("Instantiated MuJoCo robot failed competition compliance checks:\n  - " + "\n  - ".join(all_errors))

    def _measure_mj_flange_reach(self, arm_jids: list[int], arm_qpos_adrs: list[int], flange_bid: int, base_pos: np.ndarray) -> float:
        q_saved = self.data.qpos.copy()
        lows, highs = [], []
        for jid in arm_jids:
            if self.model.jnt_limited[jid]:
                lows.append(float(self.model.jnt_range[jid, 0]))
                highs.append(float(self.model.jnt_range[jid, 1]))
            else:
                lows.append(-math.pi)
                highs.append(math.pi)
        lows_a, highs_a = np.array(lows), np.array(highs)
        rng = np.random.default_rng(12345)
        samples = [np.zeros(len(arm_jids)), lows_a, highs_a, 0.5 * (lows_a + highs_a)]
        samples.extend(rng.uniform(lows_a, highs_a) for _ in range(128))
        best = 0.0
        for qs in samples:
            for adr, val in zip(arm_qpos_adrs, qs):
                self.data.qpos[adr] = float(val)
            mujoco.mj_kinematics(self.model, self.data)
            best = max(best, float(np.linalg.norm(self.data.xpos[flange_bid] - base_pos)))
        self.data.qpos[:] = q_saved
        mujoco.mj_forward(self.model, self.data)
        return best

    def _get_renderer(self, width: int, height: int) -> mujoco.Renderer:
        key = (int(width), int(height))
        if key not in self._renderers:
            self._renderers[key] = mujoco.Renderer(self.model, height=key[1], width=key[0])
        return self._renderers[key]

    def close(self) -> None:
        for r in self._renderers.values():
            try:
                r.close()
            except Exception:
                pass
        self._renderers.clear()

    # ------------------------------------------------------------------
    # Public Team Development API (1:1 parity with Isaac Sim SortingArenaEnv)
    # ------------------------------------------------------------------
    def reset(self, seed: int = 42, mode: str = "color", stage: str = "prelim") -> dict[str, Any]:
        """Reset arena parts, bins, obstacle, and robots to initial settled state."""
        self.spec = generate_episode_spec(self.layout, self.catalog, seed=seed, mode=mode, stage=stage)
        self.referee = ArenaReferee(self.layout, self.spec)
        self.elapsed_time_s = 0.0
        self._episode_active = False

        mujoco.mj_resetData(self.model, self.data)

        if self.robot_cfg is not None:
            for side, rinfo in self._robot_sides.items():
                q0 = rinfo["default_q"]
                for k, adr in enumerate(rinfo["qpos_adrs"]):
                    self.data.qpos[adr] = float(q0[k])
                    self.data.qvel[rinfo["dof_adrs"][k]] = 0.0
                    self.data.ctrl[rinfo["act_ids"][k]] = float(q0[k])
                self._last_cmd_targets[side] = q0.copy()

        for item in self.spec["objects"]:
            oid = item["id"]
            adr = self._obj_qpos_adr[oid]
            dadr = self._obj_dof_adr[oid]
            self.data.qpos[adr : adr + 3] = item["position"]
            self.data.qpos[adr + 3 : adr + 7] = item["quaternion_wxyz"]
            self.data.qvel[dadr : dadr + 6] = 0.0

        top = float(self.layout["table"]["top_z"])
        bsz = float(self.layout["bins"]["size"][2])
        for i, xy in enumerate(self.layout["bins"]["centers"]):
            adr = self._bin_qpos_adr[i]
            dadr = self._bin_dof_adr[i]
            self.data.qpos[adr : adr + 3] = [xy[0], xy[1], top + bsz / 2.0 + 0.001]
            self.data.qpos[adr + 3 : adr + 7] = [1.0, 0.0, 0.0, 0.0]
            self.data.qvel[dadr : dadr + 6] = 0.0
            cat = self.spec["bin_categories"][i]
            self.model.geom_matid[self._bin_sticker_geom_ids[i]] = self._sticker_mat_ids[f"{self.spec['mode']}_{cat}"]

        if self.spec["obstacle"] is not None:
            op = self.spec["obstacle"]["position"]
            self.data.qpos[self._obs_qpos_adr : self._obs_qpos_adr + 3] = op
            self._initial_obs_xy = [op[0], op[1]]
        else:
            self.data.qpos[self._obs_qpos_adr : self._obs_qpos_adr + 3] = [0.0, 0.0, -5.0]
            self._initial_obs_xy = None
        self.data.qpos[self._obs_qpos_adr + 3 : self._obs_qpos_adr + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[self._obs_dof_adr : self._obs_dof_adr + 6] = 0.0

        mujoco.mj_forward(self.model, self.data)
        settle_steps = int(round(float(self.layout["physics"]["settle_seconds"]) / self.dt))
        self._step_physics(settle_steps, requested_targets=None, track_referee=False)
        self.elapsed_time_s = 0.0
        self._episode_active = True
        self._snapshot_referee_state()
        return self.get_observations()

    def get_observations(self) -> dict[str, Any]:
        """Return ONLY rule-compliant observations: 2 wrist cameras + robot joint encoders."""
        obs: dict[str, Any] = {
            "sim_time_s": float(self.elapsed_time_s),
            "cameras": {},
            "robots": {},
        }
        if self.robot_cfg is not None:
            for side in ("left", "right"):
                rinfo = self._robot_sides[side]
                obs["robots"][side] = {
                    "joint_names": list(rinfo["joint_names"]),
                    "joint_pos": np.array([self.data.qpos[a] for a in rinfo["qpos_adrs"]], dtype=np.float32),
                    "joint_vel": np.array([self.data.qvel[a] for a in rinfo["dof_adrs"]], dtype=np.float32),
                }
                cam_key = f"wrist_{side}"
                mj_cam_name = f"{side}_{cam_key}"
                w, h = self._cam_sizes[cam_key]
                renderer = self._get_renderer(w, h)
                renderer.disable_depth_rendering()
                renderer.update_scene(self.data, camera=mj_cam_name)
                rgb = renderer.render().copy()
                cam_obs: dict[str, Any] = {
                    "rgb": rgb,
                    "intrinsic": self._cam_intrinsics[cam_key].copy(),
                }
                if self._cam_depth_enabled[cam_key]:
                    renderer.enable_depth_rendering()
                    renderer.update_scene(self.data, camera=mj_cam_name)
                    cam_obs["depth"] = renderer.render().astype(np.float32).copy()
                    renderer.disable_depth_rendering()
                obs["cameras"][cam_key] = cam_obs
        return obs

    def render_wrist_views(self) -> dict[str, np.ndarray]:
        """只渲染两路腕相机 RGB（给 --show-cameras 实时窗口用，不含深度）。"""
        views: dict[str, np.ndarray] = {}
        if self.robot_cfg is None:
            return views
        for side in ("left", "right"):
            cam_key = f"wrist_{side}"
            w, h = self._cam_sizes[cam_key]
            renderer = self._get_renderer(w, h)
            renderer.disable_depth_rendering()
            renderer.update_scene(self.data, camera=f"{side}_{cam_key}")
            views[side] = renderer.render().copy()
        return views

    def step(
        self,
        left_joint_target: dict[str, float] | np.ndarray | None = None,
        right_joint_target: dict[str, float] | np.ndarray | None = None,
        substeps: int = 1,
        render: bool = True,
    ) -> dict[str, Any]:
        """Apply joint targets (rate-limited to J1-J3<=180 deg/s, J4-J7<=225 deg/s) and advance physics."""
        req: dict[str, np.ndarray | None] = {"left": None, "right": None}
        if self.robot_cfg is not None:
            for side, cmd in (("left", left_joint_target), ("right", right_joint_target)):
                if cmd is None:
                    continue
                rinfo = self._robot_sides[side]
                tgt = self._last_cmd_targets[side].copy()
                if isinstance(cmd, dict):
                    for jname, jval in cmd.items():
                        if jname in rinfo["joint_names"]:
                            tgt[rinfo["joint_names"].index(jname)] = float(jval)
                else:
                    arr = np.asarray(cmd, dtype=np.float64).reshape(-1)
                    tgt[: len(arr)] = arr[: len(tgt)]
                req[side] = tgt

        self._step_physics(max(1, int(substeps)), requested_targets=req, track_referee=True)
        return self.get_observations() if render else {"sim_time_s": float(self.elapsed_time_s)}

    def render_spectator_views(self) -> dict[str, np.ndarray]:
        """Render third-person spectator RGB frames (visualization/recording ONLY, never for control)."""
        imgs: dict[str, np.ndarray] = {}
        for name, cfg in self.layout["spectator_cameras"].items():
            renderer = self._get_renderer(int(cfg["width"]), int(cfg["height"]))
            renderer.disable_depth_rendering()
            renderer.update_scene(self.data, camera=f"spectator_{name}")
            imgs[name] = renderer.render().copy()
        return imgs

    def evaluate(self, handover_verified_bars: set[str] | None = None) -> dict[str, Any]:
        """Compute official competition score (uses frozen 300 s state if episode timed out)."""
        obj_states, obj_vels, bin_pos = self._read_scene_truth()
        return self.referee.evaluate(
            obj_states,
            bin_pos,
            self.elapsed_time_s,
            handover_verified_bars=handover_verified_bars,
            object_velocities=obj_vels,
        )

    # ------------------------------------------------------------------
    # Internal Stepping, Speed Limiting & Referee Monitoring
    # ------------------------------------------------------------------
    def _read_scene_truth(self) -> tuple[dict[str, tuple[list[float], list[float]]], dict[str, list[float]], list[list[float]]]:
        obj_states: dict[str, tuple[list[float], list[float]]] = {}
        obj_vels: dict[str, list[float]] = {}
        for item in self.spec["objects"]:
            oid = item["id"]
            adr = self._obj_qpos_adr[oid]
            dadr = self._obj_dof_adr[oid]
            pos = self.data.qpos[adr : adr + 3].tolist()
            quat = self.data.qpos[adr + 3 : adr + 7].tolist()
            vel = self.data.qvel[dadr : dadr + 3].tolist()
            obj_states[oid] = (pos, quat)
            obj_vels[oid] = vel
        bin_pos = [self.data.qpos[adr : adr + 3].tolist() for adr in self._bin_qpos_adr]
        return obj_states, obj_vels, bin_pos

    def _snapshot_referee_state(self) -> None:
        if not self._episode_active:
            return
        obj_states, obj_vels, bin_pos = self._read_scene_truth()
        self.referee.record_state(
            obj_states,
            bin_pos,
            self.elapsed_time_s,
            object_velocities=obj_vels,
        )

    def _apply_rate_limited_targets(self, requested_targets: dict[str, np.ndarray | None]) -> None:
        if self.robot_cfg is None:
            return
        for side, req in requested_targets.items():
            if req is None:
                continue
            rinfo = self._robot_sides[side]
            prev = self._last_cmd_targets[side]
            nxt = req.copy()
            for k in range(rinfo["arm_count"]):
                max_step = self._max_arm_vel_rad_s[k] * self.dt
                nxt[k] = prev[k] + float(np.clip(req[k] - prev[k], -max_step, max_step))
            self._last_cmd_targets[side] = nxt
            for k, aid in enumerate(rinfo["act_ids"]):
                self.data.ctrl[aid] = float(nxt[k])

    def _clamp_arm_joint_velocities(self) -> None:
        if self.robot_cfg is None:
            return
        for rinfo in self._robot_sides.values():
            for k in range(rinfo["arm_count"]):
                dadr = rinfo["dof_adrs"][k]
                vmax = self._max_arm_vel_rad_s[k]
                if abs(self.data.qvel[dadr]) > vmax:
                    self.data.qvel[dadr] = math.copysign(vmax, self.data.qvel[dadr])

    def _step_physics(
        self,
        steps: int,
        requested_targets: dict[str, np.ndarray | None] | None = None,
        track_referee: bool = False,
    ) -> None:
        for _ in range(steps):
            if requested_targets is not None:
                self._apply_rate_limited_targets(requested_targets)
            max_inter_f = 0.0
            for _ in range(self._inner_steps):
                mujoco.mj_step(self.model, self.data)
                self._clamp_arm_joint_velocities()
                if track_referee and self._episode_active and self.robot_cfg is not None:
                    max_inter_f = max(max_inter_f, self._compute_inter_robot_contact_force())
            self.elapsed_time_s += self.dt
            if track_referee and self._episode_active:
                self._update_referee_monitors(max_inter_f)
                if not self.referee._deadline_frozen and self.elapsed_time_s >= self.time_limit_s - 1e-9:
                    self._snapshot_referee_state()
        if track_referee and self._episode_active and not self.referee._deadline_frozen:
            self._snapshot_referee_state()

    def _compute_inter_robot_contact_force(self) -> float:
        left_g = self._robot_geom_ids["left"]
        right_g = self._robot_geom_ids["right"]
        if not left_g or not right_g:
            return 0.0
        max_f = 0.0
        force6 = np.zeros(6, dtype=np.float64)
        for ci in range(int(self.data.ncon)):
            con = self.data.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            if (g1 in left_g and g2 in right_g) or (g2 in left_g and g1 in right_g):
                mujoco.mj_contactForce(self.model, self.data, ci, force6)
                f = float(np.linalg.norm(force6[:3]))
                if f > max_f:
                    max_f = f
        return max_f

    def _update_referee_monitors(self, inter_f: float) -> None:
        bin_shift = max(
            math.hypot(
                float(self.data.qpos[self._bin_qpos_adr[i]]) - self._initial_bin_xy[i][0],
                float(self.data.qpos[self._bin_qpos_adr[i] + 1]) - self._initial_bin_xy[i][1],
            )
            for i in range(3)
        )
        obs_shift = 0.0
        if self._initial_obs_xy is not None:
            obs_shift = math.hypot(
                float(self.data.qpos[self._obs_qpos_adr]) - self._initial_obs_xy[0],
                float(self.data.qpos[self._obs_qpos_adr + 1]) - self._initial_obs_xy[1],
            )
        self.referee.update_contacts(inter_f, bin_shift, obs_shift, elapsed_time_s=self.elapsed_time_s)
