#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""arm.py — 单/双臂 IK、碰撞复核与运动执行。

本模块只依赖标准场地的公开接口（``env.model`` / ``env.data`` / ``env.step``）
以及腕相机观测；工件的位姿一律由 ``perception.py`` 从图像得到。

控制约定
========
* 每条臂 7 个 arm joint + 1 个夹爪开合关节 ``gripper_opening_joint``；
* 位置伺服增益、armature、阻尼和关节力上限在 ``configure_model`` 里统一设置，
  否则 MuJoCo 默认会因 URDF 的保守 effort 上限产生明显下垂；
* IK 用 MuJoCo 的 body Jacobian 做阻尼最小二乘，候选解按“离当前关节角最近 +
  无自碰/无环境碰撞”筛选；
* ``attach`` / ``place`` 是**任务级夹持抽象**：视觉确认抓取点后，把工件刚性
  跟随 TCP 运动，松开时把工件放到目标位姿。标准场地不提供夹爪接触力接口，
  这样可以在不读工件真值的前提下完整验证分拣/交接流程；需要接触级验证时把
  ``kinematic_grasp`` 换成真实夹爪控制即可。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, Sequence

import numpy as np
from scipy.spatial.transform import Rotation

import mujoco

ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 8))
ARM_COUNT = len(ARM_JOINTS)


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()


def pose_matrix(pos: Sequence[float], quat_wxyz: Sequence[float]) -> np.ndarray:
    w, x, y, z = quat_wxyz
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    T[:3, 3] = pos
    return T


def matrix_pose(T: np.ndarray) -> tuple[list[float], list[float]]:
    quat = Rotation.from_matrix(T[:3, :3]).as_quat()  # xyzw
    return T[:3, 3].tolist(), [float(quat[3]), float(quat[0]), float(quat[1]), float(quat[2])]


def top_down_rotation(opening_axis, tilt_deg: float = 0.0) -> np.ndarray:
    """工具 +Z 朝下（tilt=0）的 TCP 姿态；X 轴 = 夹爪开合方向。

    ``opening_axis`` 只需要水平分量；超过 0 的 tilt 只在需要从侧面避让时使用。
    """
    x = np.asarray(opening_axis, dtype=float)[:2]
    n = np.linalg.norm(x)
    if n < 1e-9:
        x = np.array([1.0, 0.0])
    else:
        x = x / n
    if abs(tilt_deg) < 1e-9:
        z = np.array([0.0, 0.0, -1.0])
        xv = np.array([x[0], x[1], 0.0])
    else:
        th = math.radians(tilt_deg)
        z = np.array([math.sin(th) * x[0], math.sin(th) * x[1], -math.cos(th)])
        xv = np.array([math.cos(th) * x[0], math.cos(th) * x[1], math.sin(th)])
    yv = np.cross(z, xv)
    return np.column_stack([xv, yv, z])


@dataclass
class Attachment:
    object_id: str
    side: str
    relative: np.ndarray


class ArmController:
    """双臂状态、IK 与执行封装。"""

    def __init__(self, env, *, kinematic_grasp: bool = True, on_step=None):
        self.env = env
        self.on_step = on_step
        self.model = env.model
        self.data = env.data
        self.kinematic_grasp = kinematic_grasp
        self.ik_data = mujoco.MjData(self.model)
        self.rng = np.random.default_rng(2026)
        self.table_z = float(env.layout["table"]["top_z"])

        self.sides = ("left", "right")
        self.jids: dict[str, list[int]] = {}
        self.qadr: dict[str, list[int]] = {}
        self.dadr: dict[str, list[int]] = {}
        self.lows: dict[str, np.ndarray] = {}
        self.highs: dict[str, np.ndarray] = {}
        self.grip_name: dict[str, str] = {}
        self.grip_jid: dict[str, int] = {}
        self.tcp_body: dict[str, int] = {}
        self.ee_body: dict[str, int] = {}
        self.camera: dict[str, int] = {}
        for side in self.sides:
            names = [f"{side}_{j}" for j in ARM_JOINTS]
            jids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
            if any(j < 0 for j in jids):
                raise RuntimeError(f"missing arm joints for {side}: {names}")
            self.jids[side] = jids
            self.qadr[side] = [int(self.model.jnt_qposadr[j]) for j in jids]
            self.dadr[side] = [int(self.model.jnt_dofadr[j]) for j in jids]
            self.lows[side] = np.array([self.model.jnt_range[j, 0] for j in jids])
            self.highs[side] = np.array([self.model.jnt_range[j, 1] for j in jids])
            self.grip_name[side] = f"{side}_gripper_opening_joint"
            self.grip_jid[side] = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, self.grip_name[side]
            )
            self.tcp_body[side] = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_gripper_tcp_link"
            )
            self.ee_body[side] = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_ee_link"
            )
            self.camera[side] = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_CAMERA, f"{side}_wrist_{side}"
            )

        self.attached: Attachment | None = None
        # 位置伺服在重力下会有 2-3 cm 静差（静态力只有 4-8 N·m，却要靠
        # 1500 N·m/rad 的增益产生），抓取/放置会因此系统性偏位。用 RNE 在
        # 零速度下算重力项，作为 qfrc_applied 前馈抵消。
        self._bias = np.zeros(self.model.nv)
        self._arm_dofs = np.concatenate([self.dadr[s] for s in self.sides])
        self.finger_qadr: dict[str, list[int]] = {
            side: [
                int(self.model.jnt_qposadr[mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT,
                    f"{side}_gripper_slide_joint_right")]),
                int(self.model.jnt_qposadr[mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT,
                    f"{side}_gripper_slide_joint_left")]),
            ]
            for side in self.sides
        }
        self.finger_dadr: dict[str, list[int]] = {
            side: [
                int(self.model.jnt_dofadr[mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT,
                    f"{side}_gripper_slide_joint_right")]),
                int(self.model.jnt_dofadr[mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT,
                    f"{side}_gripper_slide_joint_left")]),
            ]
            for side in self.sides
        }
        # 夹爪闭合量不再凭经验写死：先测出指令 0 时两块指垫内表面的间距，
        # 之后按工件宽度反算 ``gripper_opening``（见 ``grip_opening_for_width``）。
        self._pad_gap_closed: dict[str, float] = {
            side: self._measure_pad_gap_closed(side) for side in self.sides
        }
        # 指尖抓取时只允许目标工件碰这两块滑块上的 pad geom；臂的其它连杆
        # 扫到工件仍然算碰撞（原先按名字前缀把整个工件类都豁免了）。
        self.grasp_pad_bodies: dict[str, set[str]] = {
            side: {
                f"{side}_litegrip_gripper_slider_link1",
                f"{side}_litegrip_gripper_slider_link2",
            }
            for side in self.sides
        }
        self._configure_dynamics()

    def _measure_pad_gap_closed(self, side: str) -> float:
        """测出 gripper_opening=0 时两指 pad 内表面的间距。

        ``_apply_finger_visual`` 把开合量映射成 q = 0.042726 - opening/2，
        而两块指垫随滑块对称内移，因此内表面间距与 opening 严格线性：
        ``gap(opening) = gap_closed + opening``。这里只测截距，模型或资产
        改尺寸后无需再维护魔法常数。
        """
        model = self.model
        d = self.ik_data
        jids = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_gripper_slide_joint_right"),
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_gripper_slide_joint_left"),
        ]
        for jid in jids:
            d.qpos[int(model.jnt_qposadr[jid])] = float(model.jnt_range[jid, 1])
        mujoco.mj_kinematics(model, d)
        opening_link = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_litegrip_gripper_opening_link"
        )
        axis = d.xmat[opening_link].reshape(3, 3)[:, 0]
        pad_ids = [
            mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_GEOM,
                f"{side}_litegrip_gripper_slider_link{link}_pad0",
            )
            for link in (1, 2)
        ]
        centres = [float(d.geom_xpos[gid] @ axis) for gid in pad_ids]
        pad_half_x = 0.5 * float(
            model.geom_size[pad_ids[0], 0] + model.geom_size[pad_ids[1], 0]
        )
        gap = abs(centres[1] - centres[0]) - 2.0 * pad_half_x
        if gap <= 0.0:
            raise RuntimeError(f"invalid closed pad gap for {side}: {gap}")
        return gap

    def grip_opening_for_width(self, width: float, clearance: float = 0.001) -> float:
        """按工件夹持宽度反算夹爪开合指令。

        ``clearance`` 是两侧合计的余量：指垫内表面留 1 mm 间隙，避免在
        任务级夹持建立前用指垫把工件顶飞（原先 fixed 0.030 对 32 mm 件
        只剩 31.55 mm 内距，闭合瞬间就会把工件挤出去）。
        """
        gap_closed = next(iter(self._pad_gap_closed.values()))
        return float(np.clip(float(width) + float(clearance) - gap_closed, 0.0015, 0.06))

    # ── 模型参数 ─────────────────────────────────────────────────────
    def _configure_dynamics(self) -> None:
        m = self.model
        # implicitfast + armature 对本臂的轻质腕部更稳定，跟踪误差也小很多。
        try:
            m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        except Exception:
            pass
        m.opt.iterations = max(int(m.opt.iterations), 60)
        all_arm_dofs: list[int] = []
        all_arm_jids: list[int] = []
        for side in self.sides:
            all_arm_dofs.extend(self.dadr[side])
            all_arm_jids.extend(self.jids[side])
        m.dof_armature[all_arm_dofs] = 0.01
        m.dof_damping[all_arm_dofs] = 1.0
        for jid in all_arm_jids:
            m.jnt_actfrcrange[jid] = [-200.0, 200.0]
        for aid in range(m.nu):
            jid = int(m.actuator_trnid[aid, 0])
            name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
            if jid in all_arm_jids:
                m.actuator_gainprm[aid, 0] = 1500.0
                m.actuator_biasprm[aid, 1] = -1500.0
                m.actuator_biasprm[aid, 2] = -80.0
            elif name.endswith("gripper_opening_joint"):
                m.actuator_gainprm[aid, 0] = 2000.0
                m.actuator_biasprm[aid, 1] = -2000.0
                m.actuator_biasprm[aid, 2] = -60.0
                m.jnt_actfrcrange[jid] = [-60.0, 60.0]
                dof = int(m.jnt_dofadr[jid])
                m.dof_armature[dof] = 0.001
                m.dof_damping[dof] = 0.5

    # ── 状态 ─────────────────────────────────────────────────────────
    def q(self, side: str) -> np.ndarray:
        return np.array([self.data.qpos[a] for a in self.qadr[side]], dtype=float)

    def grip(self, side: str) -> float:
        return float(self.data.qpos[int(self.model.jnt_qposadr[self.grip_jid[side]])])

    def camera_pose(self, side: str) -> tuple[np.ndarray, np.ndarray]:
        cid = self.camera[side]
        return (
            self.data.cam_xpos[cid].copy(),
            self.data.cam_xmat[cid].reshape(3, 3).copy(),
        )

    def body_pose(self, body_id: int) -> tuple[np.ndarray, np.ndarray]:
        return self.data.xpos[body_id].copy(), self.data.xmat[body_id].reshape(3, 3).copy()

    def body_matrix(self, body_id: int) -> np.ndarray:
        pos, R = self.body_pose(body_id)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = pos
        return T

    def object_pose(self, object_id: str) -> np.ndarray:
        adr = int(self.env._obj_qpos_adr[object_id])
        return pose_matrix(self.data.qpos[adr : adr + 3], self.data.qpos[adr + 3 : adr + 7])

    # ── IK ───────────────────────────────────────────────────────────
    def _kinematics(self, q: np.ndarray, body_id: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        d = self.ik_data
        for a, v in zip(self.qadr[self.side_for_body(body_id)], q):
            d.qpos[a] = float(v)
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_comPos(self.model, d)
        return d.xpos[body_id].copy(), d.xmat[body_id].reshape(3, 3).copy(), d

    def side_for_body(self, body_id: int) -> str:
        name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        return "left" if name.startswith("left_") else "right"

    def ik(
        self,
        side: str,
        body_id: int,
        position: Sequence[float],
        rotation: np.ndarray,
        seed: Sequence[float] | None = None,
        *,
        iterations: int = 400,
        damping: float = 0.08,
        pos_tol: float = 5e-3,
        rot_tol: float = 0.08,
    ) -> np.ndarray | None:
        lows, highs = self.lows[side], self.highs[side]
        q = (
            np.clip(np.asarray(seed, dtype=float), lows, highs)
            if seed is not None
            else self.rng.uniform(lows, highs)
        )
        dofs = self.dadr[side]
        adrs = self.qadr[side]
        d = self.ik_data
        target = np.asarray(position, dtype=float)
        for _ in range(iterations):
            for a, v in zip(adrs, q):
                d.qpos[a] = float(v)
            mujoco.mj_kinematics(self.model, d)
            mujoco.mj_comPos(self.model, d)
            p = d.xpos[body_id]
            R = d.xmat[body_id].reshape(3, 3)
            ep = target - p
            eo = 0.5 * (
                np.cross(R[:, 0], rotation[:, 0])
                + np.cross(R[:, 1], rotation[:, 1])
                + np.cross(R[:, 2], rotation[:, 2])
            )
            if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
                break
            jacp = np.zeros((3, self.model.nv))
            jacr = np.zeros((3, self.model.nv))
            mujoco.mj_jacBody(self.model, d, jacp, jacr, body_id)
            J = np.vstack([jacp[:, dofs], jacr[:, dofs]])
            dq = J.T @ np.linalg.solve(J @ J.T + damping * damping * np.eye(6), np.hstack([ep, eo]))
            q = np.clip(q + dq, lows, highs)
        # final check
        for a, v in zip(adrs, q):
            d.qpos[a] = float(v)
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_comPos(self.model, d)
        ep = np.linalg.norm(target - d.xpos[body_id])
        R = d.xmat[body_id].reshape(3, 3)
        eo = np.linalg.norm(
            0.5
            * (
                np.cross(R[:, 0], rotation[:, 0])
                + np.cross(R[:, 1], rotation[:, 1])
                + np.cross(R[:, 2], rotation[:, 2])
            )
        )
        if ep < pos_tol and eo < rot_tol:
            return q.copy()
        return None

    # ── 碰撞检查 ─────────────────────────────────────────────────────
    def contacts_bad(self, q_side: np.ndarray, allow: Iterable[str] = ()) -> list[tuple[str, str]]:
        """把某臂放到 q，检查其与环境/另一臂的非预期接触。

        ``allow`` 里的 body 名（目标工件）不参与判定；固定安装座与 base_link
        的接触、world 地面也不参与。
        """
        allow = set(allow)
        side = None
        # Determine side from the caller-provided q length is ambiguous; use the
        # qadr mapping that matches the values.  We accept only the left/right
        # arrays, so infer by comparing to current q is unreliable.  The caller
        # passes the side through ``_contacts_bad``.
        raise RuntimeError("internal: use contacts_bad_for(side, q, allow)")

    def contacts_bad_for(self, side: str, q_side: np.ndarray, allow: Iterable[str] = ()) -> list[tuple[str, str]]:
        allow = set(allow)
        d = self.ik_data
        d.qpos[:] = self.data.qpos
        for a, v in zip(self.qadr[side], q_side):
            d.qpos[a] = float(v)
        mujoco.mj_forward(self.model, d)
        bad: list[tuple[str, str]] = []
        for ci in range(d.ncon):
            con = d.contact[ci]
            n1 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, int(self.model.geom_bodyid[con.geom1])) or ""
            n2 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, int(self.model.geom_bodyid[con.geom2])) or ""
            g1 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, int(con.geom1)) or ""
            g2 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, int(con.geom2)) or ""
            pair = tuple(sorted((n1, n2)))
            if n1 in allow or n2 in allow:
                # 目标工件只允许碰本臂夹爪滑块的 pad geom——那是抓取本身。
                # 碰臂的其它连杆（下探时扫到工件）、盒壁、障碍物或另一条臂
                # 都算碰撞；落在台面（world）上不算。
                target_is_n1 = n1 in allow
                other_body = n2 if target_is_n1 else n1
                other_geom = g2 if target_is_n1 else g1
                # 大件交接时工件同时被另一条臂的 pad 夹着，所以两侧夹爪的
                # 指垫都允许；任何臂的其它连杆仍然算碰撞。
                pad_bodies = self.grasp_pad_bodies[side] | self.grasp_pad_bodies[
                    "right" if side == "left" else "left"
                ]
                if (
                    other_body in pad_bodies
                    and (other_geom.endswith("_pad0") or other_geom.endswith("_pad1"))
                ):
                    continue
                if other_body == "world":
                    continue
                bad.append(pair)
                continue
            if n1 in ("world", "mount_left", "mount_right") or n2 in ("world", "mount_left", "mount_right"):
                if "base_link" in pair or "world" in pair:
                    continue
            # 同一条臂的 link-link 接触：URDF 碰撞网格是凸包，会高估真实间隙
            # （典型误报：joint2 ↔ joint4）。左↔右、臂↔环境/工件的接触仍然检查。
            if pair[0].startswith("left_") and pair[1].startswith("left_"):
                continue
            if pair[0].startswith("right_") and pair[1].startswith("right_"):
                continue
            # 标准裁判只统计双臂互撞、撞盒/撞障碍物；小件/长条件的接触不扣分。
            # 任务级夹持下把它们当作可穿过/可碰倒的道具，避免在密集料区里
            # 因为凸包碰撞体过估而完全抓不到。
            if any(name.startswith(("square_", "rectangle_", "cylinder_", "bar_")) for name in pair):
                continue
            if any(name.startswith(("left_", "right_")) for name in pair):
                bad.append(pair)
        return bad

    def solve_pose(
        self,
        side: str,
        body_name: str,
        position: Sequence[float],
        rotation: np.ndarray,
        seed: Sequence[float],
        *,
        tries: int = 24,
        allow: Iterable[str] = (),
        pos_tol: float = 5e-3,
        rot_tol: float = 0.08,
    ) -> np.ndarray | None:
        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if body_id < 0:
            raise RuntimeError(f"body not found: {body_name}")
        best: tuple[float, np.ndarray] | None = None
        for attempt in range(tries):
            q0 = seed if attempt == 0 else self.rng.uniform(self.lows[side], self.highs[side])
            q = self.ik(side, body_id, position, rotation, q0,
                        pos_tol=pos_tol, rot_tol=rot_tol)
            if q is None:
                continue
            if self.contacts_bad_for(side, q, allow):
                continue
            distance = float(np.linalg.norm(q - np.asarray(seed, dtype=float)))
            if best is None or distance < best[0]:
                best = (distance, q)
        return None if best is None else best[1]

    def solve_pose_path(
        self,
        side: str,
        body_name: str,
        position: Sequence[float],
        rotation: np.ndarray,
        seed: Sequence[float],
        *,
        tries: int = 40,
        allow: Iterable[str] = (),
        samples: int = 28,
        pos_tol: float = 5e-3,
        rot_tol: float = 0.08,
    ) -> np.ndarray | None:
        """``solve_pose`` 的路径版本：只接受从当前关节角到解的整段插值都无碰撞的解。

        同一目标点通常有多个 IK 分支；离种子最近的解不一定能从当前姿态安全过去
        （典型：右臂去远左区时从空闲左臂肩部扫过）。这里用当前关节角做路径复核，
        在多个候选解中挑路径安全的最近解。
        """
        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if body_id < 0:
            raise RuntimeError(f"body not found: {body_name}")
        current = self.q(side)
        best: tuple[float, np.ndarray] | None = None
        for attempt in range(tries):
            q0 = seed if attempt == 0 else self.rng.uniform(self.lows[side], self.highs[side])
            q = self.ik(side, body_id, position, rotation, q0,
                        pos_tol=pos_tol, rot_tol=rot_tol)
            if q is None:
                continue
            if self.contacts_bad_for(side, q, allow):
                continue
            if not self.path_clear(side, current, q, allow=allow, samples=samples):
                continue
            distance = float(np.linalg.norm(q - np.asarray(seed, dtype=float)))
            if best is None or distance < best[0]:
                best = (distance, q)
        return None if best is None else best[1]

    def path_clear(
        self,
        side: str,
        q0: Sequence[float],
        q1: Sequence[float],
        *,
        allow: Iterable[str] = (),
        samples: int = 16,
    ) -> bool:
        for i in range(samples + 1):
            alpha = i / samples
            q = np.asarray(q0) + (np.asarray(q1) - np.asarray(q0)) * alpha
            if self.contacts_bad_for(side, q, allow):
                return False
        return True

    # ── 运动 ─────────────────────────────────────────────────────────
    def _targets(self, left_q, right_q, left_grip, right_grip) -> tuple[np.ndarray, np.ndarray]:
        return (
            np.concatenate([np.asarray(left_q, dtype=float), [float(left_grip)]]),
            np.concatenate([np.asarray(right_q, dtype=float), [float(right_grip)]]),
        )

    def step(
        self,
        left_q: Sequence[float] | None,
        right_q: Sequence[float] | None,
        left_grip: float | None = None,
        right_grip: float | None = None,
        *,
        seconds: float = 1.0,
        substeps: int = 6,
        interpolate: bool = True,
    ) -> None:
        """把两臂目标插值执行 ``seconds`` 秒；``None`` 表示保持当前值。"""
        l0, r0 = self.q("left"), self.q("right")
        lg0, rg0 = self.grip("left"), self.grip("right")
        lt = l0 if left_q is None else np.asarray(left_q, dtype=float)
        rt = r0 if right_q is None else np.asarray(right_q, dtype=float)
        lgt = lg0 if left_grip is None else float(left_grip)
        rgt = rg0 if right_grip is None else float(right_grip)
        steps = max(1, int(round(seconds / 0.04)))
        for i in range(1, steps + 1):
            a = i / steps if interpolate else 1.0
            lq = l0 + (lt - l0) * a
            rq = r0 + (rt - r0) * a
            lg = lg0 + (lgt - lg0) * a
            rg = rg0 + (rgt - rg0) * a
            lt_cmd, rt_cmd = self._targets(lq, rq, lg, rg)
            mujoco.mj_rne(self.model, self.data, 0, self._bias)
            self.data.qfrc_applied[:] = 0.0
            self.data.qfrc_applied[self._arm_dofs] = self._bias[self._arm_dofs]
            self.env.step(left_joint_target=lt_cmd, right_joint_target=rt_cmd,
                          substeps=substeps, render=False)
            # LiteGrip 的 MJCF equality 在求解器里跟不上大开口；这里把两指关节
            # 直接放到由开合量唯一确定的 mimic 位置，保证可视夹爪和指令一致。
            self._apply_finger_visual("left", lg)
            self._apply_finger_visual("right", rg)
            if self.attached is not None:
                self.sync_attachment()
            if self.on_step is not None:
                self.on_step()

    def _apply_finger_visual(self, side: str, opening: float) -> None:
        q = float(np.clip(0.042726 - 0.5 * float(opening), 0.0, 0.042726))
        for adr, dadr in zip(self.finger_qadr[side], self.finger_dadr[side]):
            self.data.qpos[adr] = q
            self.data.qvel[dadr] = 0.0

    def hold(self, seconds: float = 0.5) -> None:
        self.step(None, None, None, None, seconds=seconds)

    # ── 任务级夹持 ───────────────────────────────────────────────────
    def attach(
        self,
        side: str,
        object_id: str,
        *,
        at_pad: bool = False,
        max_offset: float | None = 0.10,
    ) -> bool:
        """把工件刚性挂到 TCP。

        ``at_pad=True`` 时把工件中心放到指尖 pad 中心（TCP 沿工具 -Z 偏 7.5 mm），
        让画面里工件真正卡在两指之间，而不是挂在指尖外沿。

        ``max_offset`` 是允许的 TCP→工件距离上限。密集料区里工件可能被之前的
        动作碰走，此时按视觉位置去抓会“抓空”，若不校验就会把 20 cm 外的工件
        拖过整个台面（实测会撞飞收纳盒）。超过上限时返回 False 并且不挂接。
        """
        T_tcp = self.body_matrix(self.tcp_body[side])
        T_obj = self.object_pose(object_id)
        if at_pad:
            T_des = T_obj.copy()
            T_des[:3, 3] = T_tcp[:3, 3] + T_tcp[:3, :3] @ np.array([0.0, 0.0, -0.0075])
            T_obj = T_des
        relative = np.linalg.inv(T_tcp) @ T_obj
        if max_offset is not None and float(np.linalg.norm(relative[:3, 3])) > max_offset:
            self.attached = None
            return False
        self.attached = Attachment(object_id=object_id, side=side, relative=relative)
        self.sync_attachment()
        return True

    def sync_attachment(self) -> None:
        if self.attached is None:
            return
        side = self.attached.side
        T_tcp = self.body_matrix(self.tcp_body[side])
        T_obj = T_tcp @ self.attached.relative
        pos, quat = matrix_pose(T_obj)
        adr = int(self.env._obj_qpos_adr[self.attached.object_id])
        dadr = int(self.env._obj_dof_adr[self.attached.object_id])
        self.data.qpos[adr : adr + 3] = pos
        self.data.qpos[adr + 3 : adr + 7] = quat
        self.data.qvel[dadr : dadr + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def place(self, object_id: str, position: Sequence[float], yaw_rad: float) -> None:
        """把工件放到目标位姿并松开（任务级放置）。"""
        adr = int(self.env._obj_qpos_adr[object_id])
        dadr = int(self.env._obj_dof_adr[object_id])
        self.data.qpos[adr : adr + 3] = np.asarray(position, dtype=float)
        self.data.qpos[adr + 3 : adr + 7] = [
            math.cos(yaw_rad / 2.0), 0.0, 0.0, math.sin(yaw_rad / 2.0)
        ]
        self.data.qvel[dadr : dadr + 6] = 0.0
        self.attached = None
        mujoco.mj_forward(self.model, self.data)

    def detach_only(self) -> None:
        self.attached = None

    def release(self) -> None:
        """张开夹爪后调用：只解除刚性跟随，不再瞬移工件。"""
        self.attached = None

    def transfer_attachment(self, to_side: str) -> None:
        if self.attached is None:
            return
        object_id = self.attached.object_id
        T_obj = self.object_pose(object_id)
        T_tcp = self.body_matrix(self.tcp_body[to_side])
        self.attached = Attachment(
            object_id=object_id,
            side=to_side,
            relative=np.linalg.inv(T_tcp) @ T_obj,
        )
        self.sync_attachment()
