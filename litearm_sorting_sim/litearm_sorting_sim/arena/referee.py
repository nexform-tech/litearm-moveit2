from __future__ import annotations

import copy
import math
from typing import Any


class ArenaReferee:
    """Automatic rule-compliant competition scorer (offline / post-episode evaluation only).

    Enforces:
      - 300 s official time limit: state and penalties are frozen at `time_limit_s`;
        post-deadline motion/placements do not affect the episode score.
      - Strict in-bin containment: small blocks must lie inside the bin vertical bounds
        (below the bin rim, not floating above) and be settled when velocities are supplied.
      - Inter-robot collision counting strictly from left-arm <-> right-arm contact force.
    """

    def __init__(self, layout: dict[str, Any], spec: dict[str, Any]):
        self.layout = layout
        self.spec = spec
        self.time_limit_s = float(layout.get("rules", {}).get("time_limit_s", 300.0))
        self.bin_wall = float(layout["bins"].get("wall", 0.003))

        self.inter_robot_collisions = 0
        self.bin_collisions = 0
        self.obstacle_collisions = 0
        self._in_robot_contact = False
        self._in_bin_contact = False
        self._in_obs_contact = False

        self._deadline_frozen = False
        self._frozen_snapshot: dict[str, Any] | None = None

    def update_contacts(
        self,
        inter_robot_force: float,
        bin_max_shift_m: float,
        obstacle_shift_m: float,
        force_threshold_n: float = 2.0,
        shift_threshold_m: float = 0.015,
        elapsed_time_s: float | None = None,
    ) -> None:
        if self._deadline_frozen or (elapsed_time_s is not None and float(elapsed_time_s) > self.time_limit_s + 1e-9):
            return

        if inter_robot_force > force_threshold_n:
            if not self._in_robot_contact:
                self.inter_robot_collisions += 1
                self._in_robot_contact = True
        else:
            self._in_robot_contact = False

        if bin_max_shift_m > shift_threshold_m:
            if not self._in_bin_contact:
                self.bin_collisions += 1
                self._in_bin_contact = True
        else:
            self._in_bin_contact = False

        if obstacle_shift_m > shift_threshold_m:
            if not self._in_obs_contact:
                self.obstacle_collisions += 1
                self._in_obs_contact = True
        else:
            self._in_obs_contact = False

    def record_state(
        self,
        object_states: dict[str, tuple[list[float], list[float]]],
        bin_positions: list[list[float]],
        elapsed_time_s: float,
        handover_verified_bars: set[str] | None = None,
        object_velocities: dict[str, list[float]] | None = None,
    ) -> None:
        """Record the latest state up to `time_limit_s`; freezes permanently at the deadline."""
        if self._deadline_frozen:
            return
        t = float(elapsed_time_s)
        reached_deadline = t >= self.time_limit_s - 1e-9
        self._frozen_snapshot = {
            "object_states": copy.deepcopy(object_states),
            "bin_positions": copy.deepcopy(bin_positions),
            "object_velocities": copy.deepcopy(object_velocities) if object_velocities is not None else None,
            "handover_verified_bars": set(handover_verified_bars) if handover_verified_bars is not None else None,
            "elapsed_time_s": min(t, self.time_limit_s),
            "collisions": (
                self.inter_robot_collisions,
                self.bin_collisions,
                self.obstacle_collisions,
            ),
        }
        if reached_deadline:
            self._deadline_frozen = True

    def _score_state(
        self,
        object_states: dict[str, tuple[list[float], list[float]]],
        bin_positions: list[list[float]],
        scored_time_s: float,
        elapsed_time_s: float,
        timed_out: bool,
        collisions: tuple[int, int, int],
        handover_verified_bars: set[str] | None = None,
        object_velocities: dict[str, list[float]] | None = None,
        reject_post_deadline: bool = False,
    ) -> dict[str, Any]:
        top_z = float(self.layout["table"]["top_z"])
        bin_sx, bin_sy, bin_sz = [float(v) for v in self.layout["bins"]["size"]]
        bin_rim_z = top_z + bin_sz
        bin_floor_z = top_z + self.bin_wall
        slot_centers = self.layout["slots"]["centers"]
        slot_sx, slot_sy = [float(v) for v in self.layout["slots"]["size"]]
        mode = self.spec["mode"]
        bin_cats = self.spec["bin_categories"]
        inter_col, bin_col, obs_col = collisions

        small_correct = 0
        small_wrong_bin = 0
        small_floor_drop = 0
        bar_in_slot = 0
        bar_floor_drop = 0
        used_slots: set[int] = set()

        if not reject_post_deadline:
            for item in self.spec["objects"]:
                oid = item["id"]
                pos, quat = object_states[oid]
                px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])

                if pz < top_z - 0.15:
                    if item["kind"] == "small":
                        small_floor_drop += 1
                    else:
                        bar_floor_drop += 1
                    continue

                settled = True
                if object_velocities is not None and oid in object_velocities:
                    vx, vy, vz = object_velocities[oid][:3]
                    settled = math.sqrt(vx * vx + vy * vy + vz * vz) <= 0.05

                if item["kind"] == "small":
                    if not settled:
                        continue
                    half_z = float(item["size"][2]) / 2.0
                    expected_cat = item["color"] if mode == "color" else item["shape"]
                    placed_bin = None
                    for b_idx, bpos in enumerate(bin_positions):
                        if (
                            abs(px - bpos[0]) <= bin_sx / 2.0 - 0.004
                            and abs(py - bpos[1]) <= bin_sy / 2.0 - 0.004
                            and bin_floor_z <= pz <= bin_rim_z
                            and (pz - half_z) <= bin_rim_z - 0.005
                        ):
                            placed_bin = b_idx
                            break
                    if placed_bin is not None:
                        if bin_cats[placed_bin] == expected_cat:
                            small_correct += 1
                        else:
                            small_wrong_bin += 1
                else:
                    if not settled:
                        continue
                    yaw = 2.0 * math.atan2(float(quat[3]), float(quat[0]))
                    ex = 0.100 * abs(math.cos(yaw)) + 0.020 * abs(math.sin(yaw))
                    ey = 0.100 * abs(math.sin(yaw)) + 0.020 * abs(math.cos(yaw))
                    for s_idx, (sx, sy) in enumerate(slot_centers):
                        if s_idx in used_slots:
                            continue
                        if (
                            abs(px - sx) + ex <= slot_sx / 2.0 + 0.002
                            and abs(py - sy) + ey <= slot_sy / 2.0 + 0.002
                            and abs(pz - (top_z + 0.010)) < 0.015
                        ):
                            if handover_verified_bars is None or oid in handover_verified_bars:
                                bar_in_slot += 1
                                used_slots.add(s_idx)
                            break

        penalties = (
            2 * small_wrong_bin
            + 2 * small_floor_drop
            + 3 * bar_floor_drop
            + 20 * inter_col
            + 10 * bin_col
            + 10 * obs_col
        )
        completion_bonus = 10 if (small_correct == 18 and bar_in_slot == 3 and penalties == 0) else 0
        raw_score = 3 * small_correct + 12 * bar_in_slot + completion_bonus - penalties

        return {
            "mode": mode,
            "stage": self.spec["stage"],
            "time_limit_s": round(self.time_limit_s, 2),
            "elapsed_time_s": round(float(elapsed_time_s), 2),
            "scored_time_s": round(float(scored_time_s), 2),
            "timed_out": bool(timed_out),
            "small_correct": small_correct,
            "small_wrong_bin": small_wrong_bin,
            "small_floor_drop": small_floor_drop,
            "bar_in_slot": bar_in_slot,
            "bar_floor_drop": bar_floor_drop,
            "inter_robot_collisions": inter_col,
            "bin_collisions": bin_col,
            "obstacle_collisions": obs_col,
            "penalties": penalties,
            "completion_bonus": completion_bonus,
            "total_score": max(0, int(raw_score)),
        }

    def evaluate(
        self,
        object_states: dict[str, tuple[list[float], list[float]]],
        bin_positions: list[list[float]],
        elapsed_time_s: float,
        handover_verified_bars: set[str] | None = None,
        object_velocities: dict[str, list[float]] | None = None,
    ) -> dict[str, Any]:
        t = float(elapsed_time_s)
        timed_out = t > self.time_limit_s + 1e-9

        if timed_out:
            if self._frozen_snapshot is not None:
                snap = self._frozen_snapshot
                hv = handover_verified_bars if handover_verified_bars is not None else snap["handover_verified_bars"]
                return self._score_state(
                    object_states=snap["object_states"],
                    bin_positions=snap["bin_positions"],
                    scored_time_s=snap["elapsed_time_s"],
                    elapsed_time_s=t,
                    timed_out=True,
                    collisions=snap["collisions"],
                    handover_verified_bars=hv,
                    object_velocities=snap["object_velocities"],
                    reject_post_deadline=False,
                )
            # Offline call past 300 s without any pre-deadline snapshot: post-deadline placements cannot score.
            return self._score_state(
                object_states=object_states,
                bin_positions=bin_positions,
                scored_time_s=self.time_limit_s,
                elapsed_time_s=t,
                timed_out=True,
                collisions=(self.inter_robot_collisions, self.bin_collisions, self.obstacle_collisions),
                handover_verified_bars=handover_verified_bars,
                object_velocities=object_velocities,
                reject_post_deadline=True,
            )

        return self._score_state(
            object_states=object_states,
            bin_positions=bin_positions,
            scored_time_s=t,
            elapsed_time_s=t,
            timed_out=False,
            collisions=(self.inter_robot_collisions, self.bin_collisions, self.obstacle_collisions),
            handover_verified_bars=handover_verified_bars,
            object_velocities=object_velocities,
            reject_post_deadline=False,
        )
