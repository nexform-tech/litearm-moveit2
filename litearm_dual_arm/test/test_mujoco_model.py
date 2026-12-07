"""MuJoCo 交接模型测试：关节/执行器/工件/TCP/相邻碰撞排除。"""

from __future__ import annotations

from pathlib import Path

import pytest

pytest.importorskip("mujoco")

import generate_mujoco_model as gm


ROOT = Path(__file__).resolve().parents[1]
SOURCE_ROOT = ROOT.parents[1]
MOUNTS = ROOT / "config" / "dual_arm_mounts_litegrip.yaml"
SCENE = ROOT / "config" / "dual_handover_scenes.yaml"


def _source_or_installed(path: Path, package: str, relative: str) -> Path:
    if path.exists():
        return path
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory(package)) / relative


SOURCE_URDF = _source_or_installed(
    SOURCE_ROOT
    / "litearm-description"
    / "SE"
    / "litearm_description"
    / "urdf"
    / "litearm_description.urdf",
    "litearm_description",
    "urdf/litearm_description.urdf",
)
SOURCE_SRDF = _source_or_installed(
    SOURCE_ROOT
    / "litearm-moveit2"
    / "litearm_moveit_config"
    / "config"
    / "litearm.srdf",
    "litearm_moveit_config",
    "config/litearm.srdf",
)


@pytest.fixture(scope="module")
def result():
    return gm.build_model(
        str(SOURCE_URDF),
        str(SOURCE_SRDF),
        str(MOUNTS),
        str(SCENE),
        "handover_static",
    )


def test_model_has_arms_grippers_and_object(result):
    model = result.model
    assert model.nq == 27  # 14 arm + 2 opening + 4 finger + 7 object free
    assert model.nu == 16  # 14 arm + 2 gripper opening
    assert model.neq == 6  # four mimic equalities + two grasp welds
    assert result.object_body == "handover_bar"
    assert result.object_site == "handover_bar_site"
    assert result.object_initial_pose == pytest.approx([0.32, 0.0, 0.365])
    assert result.tcp_sites == {"left": "left_tcp", "right": "right_tcp"}

    import mujoco

    joints = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, index)
        for index in range(model.njnt)
    }
    for side in ("left", "right"):
        for index in range(1, 8):
            assert f"{side}_joint{index}" in joints
        assert f"{side}_gripper_opening_joint" in joints
        assert f"{side}_gripper_slide_joint_left" in joints
        assert f"{side}_gripper_slide_joint_right" in joints
    assert "handover_bar_free" in joints

    actuators = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, index)
        for index in range(model.nu)
    }
    assert actuators == {
        *(f"left_act_joint{index}" for index in range(1, 8)),
        "left_act_gripper",
        *(f"right_act_joint{index}" for index in range(1, 8)),
        "right_act_gripper",
    }


def test_gripper_limits_and_adjacent_exclusions(result):
    import mujoco

    model = result.model
    opening = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, "left_gripper_opening_joint"
    )
    assert model.jnt_range[opening][1] == pytest.approx(0.085452)
    assert model.neq == 6
    # 每个夹爪两条 mimic equality，指向本侧总控关节；另有两根抓取 weld。
    targets = set()
    welds = set()
    for index in range(model.neq):
        if int(model.eq_type[index]) != int(mujoco.mjtEq.mjEQ_JOINT):
            if int(model.eq_type[index]) == int(mujoco.mjtEq.mjEQ_WELD):
                welds.add(
                    (
                        mujoco.mj_id2name(
                            model, mujoco.mjtObj.mjOBJ_BODY, int(model.eq_obj1id[index])
                        ),
                        mujoco.mj_id2name(
                            model, mujoco.mjtObj.mjOBJ_BODY, int(model.eq_obj2id[index])
                        ),
                    )
                )
            continue
        body1 = int(model.eq_obj1id[index])
        body2 = int(model.eq_obj2id[index])
        name1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, body1)
        name2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, body2)
        targets.add((name1, name2))
    assert ("left_gripper_slide_joint_right", "left_gripper_opening_joint") in targets
    assert ("right_gripper_slide_joint_left", "right_gripper_opening_joint") in targets
    assert ("handover_bar", "left_litegrip_base_link") in welds
    assert ("handover_bar", "right_litegrip_base_link") in welds


def test_scene_sites_and_ground(result):
    import mujoco

    model = result.model
    sites = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SITE, index)
        for index in range(model.nsite)
    }
    assert {"left_tcp", "right_tcp", "handover_bar_site", "place_target"} <= sites
    assert result.scene_sites["place_target"] == pytest.approx([0.40, 0.0, 0.42])


def test_fingertip_pad_collision_tracks_mimic(result):
    """整指网格只留作视觉，碰撞退化为指尖 box；开合必须跟随 URDF mimic。

    回归点：两指完整 STL 的凸包在闭合位互相穿插会把 mimic 约束顶死，
    MuJoCo 夹爪张不开、与 RViz 不一致。
    """
    import mujoco

    model = result.model
    for side in ("left", "right"):
        for index, mirror in ((1, 1.0), (2, -1.0)):
            body = mujoco.mj_name2id(
                model,
                mujoco.mjtObj.mjOBJ_BODY,
                f"{side}_litegrip_gripper_slider_link{index}",
            )
            assert body >= 0
            colliding = []
            for geom in range(
                int(model.body_geomadr[body]),
                int(model.body_geomadr[body]) + int(model.body_geomnum[body]),
            ):
                # 常规碰撞位为 1；整指视觉网格用独立的 sentinel 位保活渲染。
                if int(model.geom_contype[geom]) & 1:
                    colliding.append(geom)
            assert len(colliding) == 1
            pad = colliding[0]
            # 整指网格没有被 discardvisual 扔掉，仍然用于渲染。
            geoms = range(
                int(model.body_geomadr[body]),
                int(model.body_geomadr[body]) + int(model.body_geomnum[body]),
            )
            assert any(
                int(model.geom_type[geom]) == int(mujoco.mjtGeom.mjGEOM_MESH)
                for geom in geoms
            )
            assert int(model.geom_type[pad]) == int(mujoco.mjtGeom.mjGEOM_BOX)
            assert model.geom_condim[pad] == 6
            # 夹持面贴住实测的 x=±0.0235 平面。
            assert float(model.geom_pos[pad][0]) == pytest.approx(0.0215 * mirror)

    data = mujoco.MjData(model)
    opening = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, "left_gripper_opening_joint"
    )
    slide = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, "left_gripper_slide_joint_right"
    )
    actuator = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_act_gripper"
    )
    data.ctrl[actuator] = 0.02
    mujoco.mj_forward(model, data)
    for _ in range(500):
        mujoco.mj_step(model, data)
    assert float(data.qpos[int(model.jnt_qposadr[opening])]) == pytest.approx(0.02, abs=5e-3)
    assert float(data.qpos[int(model.jnt_qposadr[slide])]) == pytest.approx(
        0.042726 - 0.5 * 0.02, abs=5e-3
    )
