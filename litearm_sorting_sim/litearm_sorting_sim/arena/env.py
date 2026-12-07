from __future__ import annotations

from dataclasses import fields, is_dataclass
import math
from pathlib import Path
from typing import Any

import numpy as np
import torch
import trimesh
from scipy.spatial.transform import Rotation
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, PhysxSchema

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors import Camera, CameraCfg
from isaacsim.core.simulation_manager import SimulationManager

from .layout import REPO_ROOT, load_arena_config, generate_episode_spec
from .robot_mount import (
    RobotMountConfig,
    load_robot_config,
    validate_instantiated_robot,
    validate_robot_config,
)
from .referee import ArenaReferee


def _cfg(cls, **kwargs):
    if is_dataclass(cls):
        valid = {item.name for item in fields(cls)}
        kwargs = {k: v for k, v in kwargs.items() if k in valid}
    return cls(**kwargs)


class SortingArenaEnv:
    """Standard competition simulation environment (Isaac Sim backend) for Dual-Arm Visual Sorting Line.

    Provides ONLY:
      - Standard 1200x600 mm competition table, zones, 18 Duplo small blocks, 3 wood bars,
        3 open blue bins with matte inner-bottom stickers, 3 slots, and optional final-round obstacle.
      - Generic dual-arm mounting interface via `robot_config.yaml` (URDF or USD) with runtime compliance checks.
      - Competition joint velocity limits (J1-J3 <= 180 deg/s, J4-J7 <= 225 deg/s) enforced in control & actuator.
      - Rule-compliant observation API (`get_observations()` returns ONLY 2 wrist cameras + encoders).
      - Automatic 300 s cutoff referee (`evaluate()`) using filtered left-vs-right arm contact force matrix.

    No perception, grasping, inverse kinematics, or motion-planning algorithms are included.
    """

    def __init__(
        self,
        robot_config_path: str | Path | None = None,
        seed: int = 42,
        mode: str = "color",
        stage: str = "prelim",
        device: str = "cuda:0",
    ):
        self.layout, self.catalog = load_arena_config()
        self.device = device
        self.dt = float(self.layout["physics"]["dt"])
        self.time_limit_s = float(self.layout.get("rules", {}).get("time_limit_s", 300.0))
        self._max_arm_vel_rad_s = [
            math.radians(float(v)) for v in self.layout["robot_mount_zones"]["max_joint_vel_deg_s"]
        ]
        self.robot_cfg: RobotMountConfig | None = None

        if robot_config_path is not None:
            self.robot_cfg = load_robot_config(robot_config_path)
            if self.robot_cfg.asset_type == "mjcf":
                raise ValueError("MJCF (.xml) models are supported on the MuJoCo backend (`--backend mujoco`).")
            errs = validate_robot_config(self.robot_cfg, self.layout)
            if errs:
                raise ValueError("Invalid robot_config.yaml:\n  - " + "\n  - ".join(errs))

        self.spec = generate_episode_spec(self.layout, self.catalog, seed=seed, mode=mode, stage=stage)
        self.referee = ArenaReferee(self.layout, self.spec)

        physx_cfg = sim_utils.PhysxCfg(
            solver_type=1,
            min_position_iteration_count=16,
            max_position_iteration_count=16,
            min_velocity_iteration_count=4,
            max_velocity_iteration_count=4,
            bounce_threshold_velocity=0.2,
            enable_enhanced_determinism=True,
        )
        sim_cfg = _cfg(
            sim_utils.SimulationCfg,
            dt=self.dt,
            device=device,
            gravity=(0.0, 0.0, -9.81),
            render_interval=4,
            physx=physx_cfg,
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0, dynamic_friction=1.0, restitution=0.0
            ),
        )
        sim_cfg.render = sim_utils.RenderCfg(antialiasing_mode="Off", enable_dlssg=False)
        self.sim = sim_utils.SimulationContext(sim_cfg)
        self.stage = self.sim.stage

        self._materials: dict[tuple[float, float, float], UsdShade.Material] = {}
        self.bodies: dict[str, RigidObject] = {}
        self.robots: list[Articulation] = []
        self._arm_joint_indices: list[list[int]] = []
        self._last_cmd_targets: list[torch.Tensor] = []
        self.wrist_cameras: dict[str, Camera] = {}
        self.spectator_cameras: dict[str, Camera] = {}
        self.contacts: dict[str, Any] = {}
        self.elapsed_time_s = 0.0
        self._episode_active = False

        self._build_table_and_markings()
        self._build_parts_and_fixtures()
        if self.robot_cfg is not None:
            self._mount_team_robots(self.robot_cfg)
        self._build_spectator_cameras()

        self.sim.reset()
        if self.robot_cfg is not None:
            self._verify_and_limit_mounted_robots(self.robot_cfg)
        self._init_spectator_poses()
        self._init_contact_views()
        self._initial_bin_xy = [list(c) for c in self.layout["bins"]["centers"]]
        self._initial_obs_xy = self.spec["obstacle"]["position"][:2] if self.spec["obstacle"] else None
        self.reset(seed=seed, mode=mode, stage=stage)

    # ------------------------------------------------------------------
    # Public Team Development API
    # ------------------------------------------------------------------
    def reset(self, seed: int = 42, mode: str = "color", stage: str = "prelim") -> dict[str, Any]:
        """Reset arena parts, bins, obstacle, and robots to initial settled state."""
        self.spec = generate_episode_spec(self.layout, self.catalog, seed=seed, mode=mode, stage=stage)
        self.referee = ArenaReferee(self.layout, self.spec)
        self.elapsed_time_s = 0.0
        self._episode_active = False

        zero_vel = torch.zeros((1, 6), device=self.device)
        self._last_cmd_targets = []
        for robot in self.robots:
            q = robot.data.default_joint_pos.clone()
            v = robot.data.default_joint_vel.clone()
            robot.write_joint_state_to_sim(q, v)
            robot.set_joint_position_target(q)
            self._last_cmd_targets.append(q[0].clone())

        for item in self.spec["objects"]:
            pose = torch.tensor([[*item["position"], *item["quaternion_wxyz"]]], dtype=torch.float32, device=self.device)
            self.bodies[item["id"]].write_root_pose_to_sim(pose)
            self.bodies[item["id"]].write_root_velocity_to_sim(zero_vel)

        top = float(self.layout["table"]["top_z"])
        bsz = float(self.layout["bins"]["size"][2])
        for i, xy in enumerate(self.layout["bins"]["centers"]):
            pose = torch.tensor([[xy[0], xy[1], top + bsz / 2.0 + 0.001, 1.0, 0.0, 0.0, 0.0]], dtype=torch.float32, device=self.device)
            self.bodies[f"bin_{i}"].write_root_pose_to_sim(pose)
            self.bodies[f"bin_{i}"].write_root_velocity_to_sim(zero_vel)
            self._bind_bin_sticker(i, self.spec["bin_categories"][i], self.spec["mode"])

        if "obstacle" in self.bodies:
            if self.spec["obstacle"] is not None:
                op = self.spec["obstacle"]["position"]
                pose = torch.tensor([[op[0], op[1], op[2], 1.0, 0.0, 0.0, 0.0]], dtype=torch.float32, device=self.device)
                self._initial_obs_xy = [op[0], op[1]]
            else:
                pose = torch.tensor([[0.0, 0.0, -5.0, 1.0, 0.0, 0.0, 0.0]], dtype=torch.float32, device=self.device)
                self._initial_obs_xy = None
            self.bodies["obstacle"].write_root_pose_to_sim(pose)
            self.bodies["obstacle"].write_root_velocity_to_sim(zero_vel)

        settle_steps = int(round(float(self.layout["physics"]["settle_seconds"]) / self.dt))
        self._step_physics(settle_steps, render=True, track_referee=False)
        self.elapsed_time_s = 0.0
        self._episode_active = True
        self._snapshot_referee_state()
        return self.get_observations()

    def get_observations(self) -> dict[str, Any]:
        """Return ONLY rule-compliant observations: 2 wrist cameras + robot joint encoders."""
        self._update_wrist_cameras()
        self.sim.render()
        obs: dict[str, Any] = {
            "sim_time_s": float(self.elapsed_time_s),
            "cameras": {},
            "robots": {},
        }
        for name, cam in self.wrist_cameras.items():
            cam.update(self.dt, force_recompute=True)
            rgb = cam.data.output["rgb"][0, ..., :3].detach().cpu().numpy()
            if rgb.dtype != np.uint8:
                rgb = np.clip(rgb * 255.0, 0, 255).astype(np.uint8)
            cam_obs: dict[str, Any] = {
                "rgb": rgb,
                "intrinsic": cam.data.intrinsic_matrices[0].detach().cpu().numpy(),
            }
            if "distance_to_image_plane" in cam.data.output:
                cam_obs["depth"] = cam.data.output["distance_to_image_plane"][0].squeeze(-1).detach().cpu().numpy()
            obs["cameras"][name] = cam_obs

        for idx, side in enumerate(("left", "right")):
            if idx < len(self.robots):
                r = self.robots[idx]
                obs["robots"][side] = {
                    "joint_names": list(r.joint_names),
                    "joint_pos": r.data.joint_pos[0].detach().cpu().numpy(),
                    "joint_vel": r.data.joint_vel[0].detach().cpu().numpy(),
                }
        return obs

    def step(
        self,
        left_joint_target: dict[str, float] | np.ndarray | None = None,
        right_joint_target: dict[str, float] | np.ndarray | None = None,
        substeps: int = 1,
        render: bool = True,
    ) -> dict[str, Any]:
        """Apply joint position targets (rate-limited to J1-J3<=180 deg/s, J4-J7<=225 deg/s) and advance physics."""
        requested: list[torch.Tensor | None] = [None] * len(self.robots)
        for idx, cmd in enumerate((left_joint_target, right_joint_target)):
            if idx >= len(self.robots) or cmd is None:
                continue
            robot = self.robots[idx]
            tgt = self._last_cmd_targets[idx].clone()
            if isinstance(cmd, dict):
                for jname, jval in cmd.items():
                    if jname in robot.joint_names:
                        tgt[robot.joint_names.index(jname)] = float(jval)
            else:
                arr = np.asarray(cmd, dtype=np.float32).reshape(-1)
                tgt[: len(arr)] = torch.tensor(arr, device=self.device)
            requested[idx] = tgt

        self._step_physics(max(1, int(substeps)), render=render, requested_targets=requested, track_referee=True)
        return self.get_observations() if render else {"sim_time_s": float(self.elapsed_time_s)}

    def render_spectator_views(self) -> dict[str, np.ndarray]:
        """Render third-person spectator RGB frames (for visualization/recording ONLY, never for control)."""
        self.sim.render()
        imgs = {}
        for name, cam in self.spectator_cameras.items():
            cam.update(self.dt, force_recompute=True)
            rgb = cam.data.output["rgb"][0, ..., :3].detach().cpu().numpy()
            if rgb.dtype != np.uint8:
                rgb = np.clip(rgb * 255.0, 0, 255).astype(np.uint8)
            imgs[name] = rgb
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
    # Internal Scene Construction & Verification
    # ------------------------------------------------------------------
    def _read_scene_truth(self) -> tuple[dict[str, tuple[list[float], list[float]]], dict[str, list[float]], list[list[float]]]:
        obj_states: dict[str, tuple[list[float], list[float]]] = {}
        obj_vels: dict[str, list[float]] = {}
        for item in self.spec["objects"]:
            st = self.bodies[item["id"]].data.root_state_w[0].detach().cpu().numpy()
            obj_states[item["id"]] = (st[:3].tolist(), st[3:7].tolist())
            obj_vels[item["id"]] = st[7:10].tolist()
        bin_pos = [self.bodies[f"bin_{i}"].data.root_state_w[0, :3].detach().cpu().tolist() for i in range(3)]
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

    def _verify_and_limit_mounted_robots(self, cfg: RobotMountConfig) -> None:
        self._arm_joint_indices = []
        all_errors: list[str] = []
        for idx, side in enumerate(("left", "right")):
            robot = self.robots[idx]
            jnames = list(robot.joint_names)
            bnames = list(robot.body_names)

            measured_reach: float | None = None
            if cfg.asset_type == "usd":
                flange = cfg.flange_link or cfg.cameras[f"wrist_{side}"].parent_link
                if flange in bnames and all(jn in jnames for jn in cfg.arm_joint_names):
                    measured_reach = self._measure_usd_flange_reach(robot, cfg.arm_joint_names, flange, idx)

            all_errors.extend(
                validate_instantiated_robot(jnames, bnames, cfg, self.layout, side=side, measured_reach_m=measured_reach)
            )
            if not all_errors:
                arm_idxs = [jnames.index(jn) for jn in cfg.arm_joint_names]
                self._arm_joint_indices.append(arm_idxs)
                # Enforce physics-level velocity limits on the 7 arm joints
                if hasattr(robot, "write_joint_velocity_limit_to_sim"):
                    try:
                        vel_lim = torch.tensor([self._max_arm_vel_rad_s], dtype=torch.float32, device=self.device)
                        robot.write_joint_velocity_limit_to_sim(vel_lim, joint_ids=arm_idxs)
                    except Exception:
                        pass

        if all_errors:
            raise ValueError("Instantiated robot failed competition compliance checks:\n  - " + "\n  - ".join(all_errors))

    def _measure_usd_flange_reach(self, robot: Articulation, arm_joint_names: list[str], flange_link: str, idx: int) -> float:
        """Estimate max base-to-flange Euclidean distance for USD robots via joint-limit FK sampling."""
        jnames = list(robot.joint_names)
        arm_ids = [jnames.index(jn) for jn in arm_joint_names]
        flange_idx = robot.body_names.index(flange_link)
        base_pos = robot.data.root_pos_w[0].detach().cpu().numpy()

        q_orig = robot.data.joint_pos.clone()
        v_zero = torch.zeros_like(robot.data.joint_vel)
        limits = robot.data.soft_joint_pos_limits[0, arm_ids].detach().cpu().numpy()
        lows = np.clip(limits[:, 0], -math.pi, math.pi)
        highs = np.clip(limits[:, 1], -math.pi, math.pi)
        rng = np.random.default_rng(12345 + idx)
        samples = [np.zeros(len(arm_ids)), lows, highs, 0.5 * (lows + highs)]
        samples.extend(rng.uniform(lows, highs) for _ in range(96))

        best = 0.0
        for qs in samples:
            q_test = q_orig.clone()
            for k, jid in enumerate(arm_ids):
                q_test[0, jid] = float(qs[k])
            robot.write_joint_state_to_sim(q_test, v_zero)
            self.sim.forward()
            robot.update(self.dt)
            fpos = robot.data.body_pos_w[0, flange_idx].detach().cpu().numpy()
            best = max(best, float(np.linalg.norm(fpos - base_pos)))

        robot.write_joint_state_to_sim(q_orig, v_zero)
        self.sim.forward()
        robot.update(self.dt)
        return best

    def _bind_color(self, prim, color: list[float]) -> None:
        key = tuple(round(float(c), 4) for c in color)
        if key not in self._materials:
            path = f"/World/Materials/Color_{len(self._materials)}"
            cfg = sim_utils.PreviewSurfaceCfg(diffuse_color=key, roughness=0.65)
            cfg.func(path, cfg)
            mat = UsdShade.Material(self.stage.GetPrimAtPath(path))
            phys = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
            f = float(self.layout["physics"]["friction"])
            phys.CreateStaticFrictionAttr(f)
            phys.CreateDynamicFrictionAttr(f)
            phys.CreateRestitutionAttr(0.0)
            PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr("max")
            self._materials[key] = mat
        binding = UsdShade.MaterialBindingAPI.Apply(prim)
        binding.Bind(self._materials[key])
        binding.Bind(self._materials[key], materialPurpose="physics")

    def _box(self, path: str, size: list[float], pos: list[float], color: list[float], collision: bool = False):
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        cube.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        self._bind_color(cube.GetPrim(), color)
        if collision:
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            api = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
            api.CreateContactOffsetAttr(0.001)
            api.CreateRestOffsetAttr(0.0)
        return cube

    def _frame(self, path: str, center: list[float], size: list[float], color: list[float], dashed: bool = False, width: float = 0.003):
        z = float(self.layout["table"]["top_z"]) + 0.0003
        for axis in range(2):
            other = 1 - axis
            for sign in (-1, 1):
                length = float(size[axis])
                n = max(1, int(length / 0.032)) if dashed else 1
                for j in range(n):
                    pos = [float(center[0]), float(center[1]), z]
                    pos[other] += sign * (float(size[other]) / 2.0 + width / 2.0)
                    pos[axis] += -length / 2.0 + (j + 0.5) * length / n
                    dims = [width, width, 0.00025]
                    dims[axis] = length / n * (0.60 if dashed else 1.0)
                    self._box(f"{path}/L_{axis}_{sign+1}_{j}", dims, pos, color, collision=False)

    def _textured_quad(self, path: str, size_xy: list[float], pos: list[float], img_path: Path):
        hx, hy = float(size_xy[0]) / 2.0, float(size_xy[1]) / 2.0
        mesh = UsdGeom.Mesh.Define(self.stage, path)
        mesh.CreatePointsAttr([(-hx, -hy, 0), (hx, -hy, 0), (hx, hy, 0), (-hx, hy, 0)])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDoubleSidedAttr(True)
        mesh.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        uv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        uv.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
        mat = UsdShade.Material.Define(self.stage, path + "/Mat")
        sh = UsdShade.Shader.Define(self.stage, path + "/Mat/Surface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
        tex = UsdShade.Shader.Define(self.stage, path + "/Mat/Texture")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(img_path))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        st = UsdShade.Shader.Define(self.stage, path + "/Mat/ST")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)

    def _bind_bin_sticker(self, bin_idx: int, category: str, mode: str) -> None:
        fname = f"color_{category}.png" if mode == "color" else f"shape_{'circle' if category == 'cylinder' else category}.png"
        tex_prim = self.stage.GetPrimAtPath(f"/World/Bins/Bin_{bin_idx}/BottomSticker/Mat/Texture")
        if tex_prim.IsValid():
            UsdShade.Shader(tex_prim).GetInput("file").Set(str(REPO_ROOT / "assets/stickers" / fname))

    def _rigid_root(self, path: str, pos: list[float], quat: list[float], mass: float):
        root = UsdGeom.Xform.Define(self.stage, path)
        root.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        root.AddOrientOp().Set(Gf.Quatf(float(quat[0]), Gf.Vec3f(*map(float, quat[1:]))))
        UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(mass))
        phys = PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
        phys.CreateSolverPositionIterationCountAttr(16)
        phys.CreateSolverVelocityIterationCountAttr(4)

    def _build_table_and_markings(self) -> None:
        top = float(self.layout["table"]["top_z"])
        tsx, tsy, tsz = [float(v) for v in self.layout["table"]["size"]]
        tcx, tcy = [float(v) for v in self.layout["table"]["center_xy"]]
        rear_y = tcy - tsy / 2.0
        rear_depth = max(0.02, -rear_y)

        self._box("/World/Table", [tsx, tsy, tsz], [tcx, tcy, top - tsz / 2.0], self.layout["table"]["color"], collision=True)
        self._box("/World/TableRearZone", [tsx - 0.008, rear_depth - 0.004, 0.00015], [tcx, rear_y + rear_depth / 2.0, top + 0.00008], self.layout["table"]["rear_zone_color"], collision=False)
        self._frame("/World/TableBorder", [tcx, tcy], [tsx - 0.008, tsy - 0.008], [0.12, 0.14, 0.16], dashed=False, width=0.005)
        for i, xy in enumerate(self.layout["robot_mount_zones"]["recommended_base_xy"]):
            self._frame(f"/World/BaseBox_{i}", xy, self.layout["robot_mount_zones"]["base_box_size_xy"], [0.36, 0.40, 0.45], dashed=True, width=0.0025)

        n_mid = 28
        seg_len = (tsx - 0.02) / n_mid
        for j in range(n_mid):
            mx = tcx - (tsx - 0.02) / 2.0 + (j + 0.5) * seg_len
            self._box(f"/World/Baseline/Seg_{j}", [seg_len * 0.55, 0.003, 0.0002], [mx, 0.0, top + 0.0002], [0.45, 0.49, 0.54], collision=False)

        lx, ly = tsx / 2.0 - 0.06, tsy / 2.0 - 0.06
        for i, (x, y) in enumerate([(tcx - lx, tcy - ly), (tcx + lx, tcy - ly), (tcx - lx, tcy + ly), (tcx + lx, tcy + ly)]):
            self._box(f"/World/Leg_{i}", [0.045, 0.045, top - tsz], [x, y, (top - tsz) / 2.0], [0.22, 0.25, 0.28], collision=True)
        self._box("/World/Ground", [20.0, 20.0, 0.02], [0, 0, -0.01], [0.14, 0.17, 0.20], collision=True)
        sim_utils.DomeLightCfg(intensity=700.0, color=(1.0, 1.0, 1.0)).func("/World/Light", sim_utils.DomeLightCfg(intensity=700.0, color=(1.0, 1.0, 1.0)))

        styles = [
            ("small_region", [0.16, 0.38, 0.86], False),
            ("bin_region", [0.82, 0.22, 0.20], True),
            ("bar_region", [0.18, 0.55, 0.34], False),
            ("slot_region", [0.80, 0.54, 0.16], False),
            ("obstacle_region", [0.86, 0.58, 0.18], True),
        ]
        for rname, col, dashed in styles:
            self._frame(f"/World/{rname}", self.layout[rname]["center"], self.layout[rname]["size"], col, dashed=dashed)

    def _build_parts_and_fixtures(self) -> None:
        top = float(self.layout["table"]["top_z"])
        meshes = {}
        for shape, spec in self.catalog["shapes"].items():
            mesh = trimesh.load(REPO_ROOT / spec["mesh"], force="mesh")
            rot = Rotation.from_euler("xyz", spec["source_rpy_deg"], degrees=True).as_matrix()
            verts = np.asarray(mesh.vertices, dtype=float) @ rot.T
            lo, hi = verts.min(axis=0), verts.max(axis=0)
            verts = (verts - (lo + hi) / 2.0) * (np.asarray(spec["size_m"]) / (hi - lo))
            meshes[shape] = (verts, np.asarray(mesh.faces, dtype=int))

        for item in self.spec["objects"]:
            path = "/World/Parts/" + item["id"]
            self._rigid_root(path, item["position"], item["quaternion_wxyz"], item["mass"])
            if item["kind"] == "small":
                verts, faces = meshes[item["shape"]]
                m = UsdGeom.Mesh.Define(self.stage, path + "/Geometry")
                m.CreatePointsAttr(verts.tolist())
                m.CreateFaceVertexCountsAttr([3] * len(faces))
                m.CreateFaceVertexIndicesAttr(faces.reshape(-1).tolist())
                m.CreateSubdivisionSchemeAttr("none")
                self._bind_color(m.GetPrim(), self.catalog["colors"][item["color"]])
                UsdPhysics.CollisionAPI.Apply(m.GetPrim())
                UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(self.catalog["shapes"][item["shape"]]["collision"])
            else:
                self._box(path + "/Geometry", item["size"], [0, 0, 0], self.layout["bars"]["color"], collision=True)
            self.bodies[item["id"]] = RigidObject(RigidObjectCfg(prim_path=path, spawn=None))

        bins = self.layout["bins"]
        sx, sy, sz = [float(v) for v in bins["size"]]
        w = float(bins["wall"])
        for i, xy in enumerate(bins["centers"]):
            path = f"/World/Bins/Bin_{i}"
            self._rigid_root(path, [xy[0], xy[1], top + sz / 2.0 + 0.001], [1, 0, 0, 0], float(bins["mass"]))
            walls = [
                ([sx, sy, w], [0, 0, -sz / 2.0 + w / 2.0]),
                ([w, sy, sz], [-sx / 2.0 + w / 2.0, 0, 0]),
                ([w, sy, sz], [sx / 2.0 - w / 2.0, 0, 0]),
                ([sx - 2 * w, w, sz], [0, -sy / 2.0 + w / 2.0, 0]),
                ([sx - 2 * w, w, sz], [0, sy / 2.0 - w / 2.0, 0]),
            ]
            for j, (ws, wp) in enumerate(walls):
                self._box(f"{path}/Wall_{j}", ws, wp, bins["color"], collision=True)
            cat = self.spec["bin_categories"][i]
            fname = f"color_{cat}.png" if self.spec["mode"] == "color" else f"shape_{'circle' if cat == 'cylinder' else cat}.png"
            self._textured_quad(
                f"{path}/BottomSticker",
                bins["sticker_size_xy"],
                [0.0, 0.0, -sz / 2.0 + w + 0.0005],
                REPO_ROOT / "assets/stickers" / fname,
            )
            self.bodies[f"bin_{i}"] = RigidObject(RigidObjectCfg(prim_path=path, spawn=None))

        for i, xy in enumerate(self.layout["slots"]["centers"]):
            self._frame(f"/World/Slots/Slot_{i}", xy, self.layout["slots"]["size"], [0.80, 0.54, 0.16])
            self._textured_quad(
                f"/World/Slots/Marker_{i}",
                [self.layout["slots"]["marker_size"], self.layout["slots"]["marker_size"]],
                [xy[0] + self.layout["slots"]["size"][0] / 2.0 - 0.018, xy[1], top + 0.0006],
                REPO_ROOT / "assets/stickers/slot_marker.png",
            )

        obs_cfg = self.layout["obstacle_region"]
        init_pos = self.spec["obstacle"]["position"] if self.spec["obstacle"] else [0.0, 0.0, -5.0]
        self._rigid_root("/World/Obstacle/Pillar", init_pos, [1, 0, 0, 0], float(obs_cfg["pillar_mass"]))
        cyl = UsdGeom.Cylinder.Define(self.stage, "/World/Obstacle/Pillar/Geometry")
        cyl.CreateRadiusAttr(float(obs_cfg["pillar_radius"]))
        cyl.CreateHeightAttr(float(obs_cfg["pillar_height"]))
        self._bind_color(cyl.GetPrim(), obs_cfg["pillar_color"])
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
        self.bodies["obstacle"] = RigidObject(RigidObjectCfg(prim_path="/World/Obstacle/Pillar", spawn=None))

    def _mount_team_robots(self, cfg: RobotMountConfig) -> None:
        top = float(self.layout["table"]["top_z"])
        if cfg.asset_type == "urdf":
            spawner_cls = getattr(sim_utils, "UrdfFileCfg", None)
            if spawner_cls is None:
                from isaaclab.sim.spawners.from_files.from_files_cfg import UrdfFileCfg as spawner_cls
            jdrive_cls = sim_utils.UrdfConverterCfg.JointDriveCfg
            spawn_kwargs = dict(
                asset_path=str(cfg.asset_path),
                fix_base=True,
                merge_fixed_joints=False,
                joint_drive=jdrive_cls(gains=jdrive_cls.PDGainsCfg(stiffness=None, damping=None)),
                collider_type="convex_hull",
                activate_contact_sensors=True,
            )
        else:
            spawner_cls = sim_utils.UsdFileCfg
            spawn_kwargs = dict(usd_path=str(cfg.asset_path), activate_contact_sensors=True)

        vel_limit_map = {jn: vel for jn, vel in zip(cfg.arm_joint_names, self._max_arm_vel_rad_s)}
        bases = [
            ("left", cfg.left_base_xy, cfg.left_base_yaw_deg, cfg.default_left_arm_pos),
            ("right", cfg.right_base_xy, cfg.right_base_yaw_deg, cfg.default_right_arm_pos),
        ]
        for i, (side, xy, yaw_deg, arm_q) in enumerate(bases):
            if cfg.mount_height_m > 0.0:
                self._box(f"/World/Mount_{i}", [*cfg.mount_size_xy, cfg.mount_height_m], [*xy, top + cfg.mount_height_m / 2.0], [0.20, 0.24, 0.28], collision=True)
            q_init = dict(zip(cfg.arm_joint_names, arm_q))
            q_init.update(zip(cfg.gripper_joint_names, cfg.default_gripper_pos))
            yaw = math.radians(yaw_deg)
            actuators = {
                "arm": _cfg(
                    ImplicitActuatorCfg,
                    joint_names_expr=cfg.arm_joint_names,
                    stiffness=cfg.arm_stiffness,
                    damping=cfg.arm_damping,
                    velocity_limit_sim=vel_limit_map,
                    velocity_limit=vel_limit_map,
                )
            }
            if cfg.gripper_joint_names:
                actuators["gripper"] = ImplicitActuatorCfg(
                    joint_names_expr=cfg.gripper_joint_names,
                    stiffness=cfg.gripper_stiffness,
                    damping=cfg.gripper_damping,
                )
            art_cfg = ArticulationCfg(
                prim_path=f"/World/Robot_{i}",
                spawn=_cfg(
                    spawner_cls,
                    **spawn_kwargs,
                    articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                        enabled_self_collisions=False,
                        solver_position_iteration_count=16,
                        solver_velocity_iteration_count=4,
                    ),
                ),
                init_state=ArticulationCfg.InitialStateCfg(
                    pos=(xy[0], xy[1], top + cfg.mount_height_m),
                    rot=(math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)),
                    joint_pos=q_init,
                ),
                actuators=actuators,
            )
            self.robots.append(Articulation(art_cfg))

        for cname, cspec in cfg.cameras.items():
            dtypes = ["rgb", "distance_to_image_plane"] if cspec.enable_depth else ["rgb"]
            self.wrist_cameras[cname] = Camera(
                CameraCfg(
                    prim_path=f"/World/Cameras/{cname}",
                    update_period=0.0,
                    update_latest_camera_pose=True,
                    height=cspec.height,
                    width=cspec.width,
                    data_types=dtypes,
                    spawn=sim_utils.PinholeCameraCfg(
                        focal_length=cspec.focal_length_mm,
                        horizontal_aperture=cspec.horizontal_aperture_mm,
                        clipping_range=(0.02, 5.0),
                    ),
                )
            )

    def _build_spectator_cameras(self) -> None:
        for name, cfg in self.layout["spectator_cameras"].items():
            self.spectator_cameras[name] = Camera(
                CameraCfg(
                    prim_path=f"/World/SpectatorCameras/{name}",
                    update_period=0.0,
                    height=int(cfg["height"]),
                    width=int(cfg["width"]),
                    data_types=["rgb"],
                    spawn=sim_utils.PinholeCameraCfg(
                        focal_length=float(cfg["focal_length"]),
                        horizontal_aperture=30.0,
                        clipping_range=(0.02, 10.0),
                    ),
                )
            )

    def _init_spectator_poses(self) -> None:
        for name, cam in self.spectator_cameras.items():
            cfg = self.layout["spectator_cameras"][name]
            eye, tgt = list(cfg["eye"]), list(cfg["target"])
            if abs(eye[0] - tgt[0]) < 1e-6 and abs(eye[1] - tgt[1]) < 1e-6:
                eye[1] -= 1e-3
            cam.set_world_poses_from_view(
                torch.tensor([eye], device=self.device, dtype=torch.float32),
                torch.tensor([tgt], device=self.device, dtype=torch.float32),
            )
        ov = self.layout["spectator_cameras"]["overview"]
        self.sim.set_camera_view(eye=ov["eye"], target=ov["target"])

    def _init_contact_views(self) -> None:
        if len(self.robots) < 2:
            return
        view = SimulationManager.get_physics_sim_view()
        p0 = "/World/Robot_0/(" + "|".join(self.robots[0].body_names) + ")"
        p1 = [f"/World/Robot_1/{b}" for b in self.robots[1].body_names]
        self.contacts["inter_robot"] = view.create_rigid_contact_view(p0, filter_patterns=p1, max_contact_data_count=2048)

    def _update_wrist_cameras(self) -> None:
        if self.robot_cfg is None:
            return
        for idx, cname in enumerate(("wrist_left", "wrist_right")):
            if cname not in self.wrist_cameras or idx >= len(self.robots):
                continue
            cspec = self.robot_cfg.cameras[cname]
            robot = self.robots[idx]
            if cspec.parent_link not in robot.body_names:
                raise KeyError(f"parent_link {cspec.parent_link!r} not found in Robot_{idx} bodies: {robot.body_names}")
            b_idx = robot.body_names.index(cspec.parent_link)
            link_pos = robot.data.body_pos_w[0, b_idx].detach().cpu().numpy()
            link_quat_wxyz = robot.data.body_quat_w[0, b_idx].detach().cpu().numpy()
            link_rot = Rotation.from_quat([link_quat_wxyz[1], link_quat_wxyz[2], link_quat_wxyz[3], link_quat_wxyz[0]]).as_matrix()

            cam_pos = link_pos + link_rot @ np.asarray(cspec.offset_xyz, dtype=np.float64)
            off_rot = Rotation.from_euler("xyz", cspec.offset_rpy_deg, degrees=True).as_matrix()
            cam_quat_xyzw = Rotation.from_matrix(link_rot @ off_rot).as_quat()
            cam_quat_wxyz = [cam_quat_xyzw[3], cam_quat_xyzw[0], cam_quat_xyzw[1], cam_quat_xyzw[2]]
            self.wrist_cameras[cname].set_world_poses(
                torch.tensor([cam_pos.tolist()], device=self.device, dtype=torch.float32),
                torch.tensor([cam_quat_wxyz], device=self.device, dtype=torch.float32),
                convention="ros",
            )

    def _apply_rate_limited_targets(self, requested_targets: list[torch.Tensor | None]) -> None:
        for idx, req in enumerate(requested_targets):
            if req is None or idx >= len(self.robots):
                continue
            prev = self._last_cmd_targets[idx]
            nxt = req.clone()
            if idx < len(self._arm_joint_indices):
                for k, jid in enumerate(self._arm_joint_indices[idx]):
                    max_step = self._max_arm_vel_rad_s[k] * self.dt
                    delta = torch.clamp(req[jid] - prev[jid], -max_step, max_step)
                    nxt[jid] = prev[jid] + delta
            self._last_cmd_targets[idx] = nxt
            self.robots[idx].set_joint_position_target(nxt.unsqueeze(0))

    def _step_physics(
        self,
        steps: int,
        render: bool = False,
        requested_targets: list[torch.Tensor | None] | None = None,
        track_referee: bool = False,
    ) -> None:
        for _ in range(steps):
            if requested_targets is not None:
                self._apply_rate_limited_targets(requested_targets)
            for r in self.robots:
                r.write_data_to_sim()
            self.sim.step(render=False)
            self.elapsed_time_s += self.dt
            for r in self.robots:
                r.update(self.dt)
            for b in self.bodies.values():
                b.update(self.dt)
            if track_referee and self._episode_active:
                self._update_referee_monitors()
                if not self.referee._deadline_frozen and self.elapsed_time_s >= self.time_limit_s - 1e-9:
                    self._snapshot_referee_state()
        if track_referee and self._episode_active and not self.referee._deadline_frozen:
            self._snapshot_referee_state()
        if render:
            self._update_wrist_cameras()
            self.sim.render()

    def _update_referee_monitors(self) -> None:
        inter_f = 0.0
        if "inter_robot" in self.contacts:
            # Use filtered contact force matrix (Robot_0 <-> Robot_1 ONLY), never unfiltered net contact force.
            mat = self.contacts["inter_robot"].get_contact_force_matrix(dt=self.dt)
            if mat.numel() > 0:
                inter_f = float(torch.linalg.norm(mat, dim=-1).max().item())
        bin_shift = max(
            math.hypot(
                float(self.bodies[f"bin_{i}"].data.root_state_w[0, 0]) - self._initial_bin_xy[i][0],
                float(self.bodies[f"bin_{i}"].data.root_state_w[0, 1]) - self._initial_bin_xy[i][1],
            )
            for i in range(3)
        )
        obs_shift = 0.0
        if self._initial_obs_xy is not None and "obstacle" in self.bodies:
            obs_shift = math.hypot(
                float(self.bodies["obstacle"].data.root_state_w[0, 0]) - self._initial_obs_xy[0],
                float(self.bodies["obstacle"].data.root_state_w[0, 1]) - self._initial_obs_xy[1],
            )
        self.referee.update_contacts(inter_f, bin_shift, obs_shift, elapsed_time_s=self.elapsed_time_s)
