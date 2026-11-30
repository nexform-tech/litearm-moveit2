"""LiteGrip 双臂模型测试：夹爪链、TCP、SRDF 组/附着点/碰撞对。"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from generate_dual_arm_model import build_dual_srdf, build_dual_urdf, load_mounts


ROOT = Path(__file__).resolve().parents[1]
SOURCE_ROOT = ROOT.parents[1]
MOUNTS = ROOT / "config" / "dual_arm_mounts_litegrip.yaml"
SIDES = ("left", "right")


def _source_or_installed(path: Path, package: str, relative: str) -> Path:
    if path.exists():
        return path
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory(package)) / relative


pytest.importorskip("xacro")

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
def mounts():
    return load_mounts(str(MOUNTS))


@pytest.fixture(scope="module")
def urdf_root(mounts):
    return ET.fromstring(build_dual_urdf(ET.parse(SOURCE_URDF).getroot(), mounts))


@pytest.fixture(scope="module")
def srdf_root(mounts):
    return ET.fromstring(build_dual_srdf(ET.parse(SOURCE_SRDF).getroot(), mounts))


def test_litegrip_tool_validation(mounts):
    assert mounts["tool"]["type"] == "litegrip"
    tool = mounts["tool"]
    assert tool["link_prefix"] == "litegrip_"
    assert tool["stroke"] > 0.0
    assert tool["opening_max"] > tool["stroke"]
    assert tool["effort_n"] > 0.0


def test_urdf_adds_prefixed_gripper_chain(urdf_root, mounts):
    links = {link.get("name") for link in urdf_root.findall("link")}
    joints = {joint.get("name"): joint for joint in urdf_root.findall("joint")}
    lp = mounts["tool"]["link_prefix"]

    for side in SIDES:
        for link in (
            f"{side}_{lp}base_footprint",
            f"{side}_{lp}base_link",
            f"{side}_{lp}gripper_opening_link",
            f"{side}_{lp}gripper_slider_link1",
            f"{side}_{lp}gripper_slider_link2",
            f"{side}_gripper_tcp_link",
        ):
            assert link in links, link
        for joint in (
            f"{side}_gripper_opening_joint",
            f"{side}_gripper_slide_joint_right",
            f"{side}_gripper_slide_joint_left",
            f"{side}_gripper_mount_joint",
            f"{side}_gripper_tcp_joint",
        ):
            assert joint in joints, joint
        assert joints[f"{side}_gripper_mount_joint"].get("type") == "fixed"
        assert joints[f"{side}_gripper_tcp_joint"].get("type") == "fixed"
        assert (
            joints[f"{side}_gripper_mount_joint"].find("parent").get("link")
            == f"{side}_ee_link"
        )
        assert (
            joints[f"{side}_gripper_mount_joint"].find("child").get("link")
            == f"{side}_{lp}base_footprint"
        )

    # 两指 mimic 必须指向本侧总控关节，不能指到另一侧。
    for side in SIDES:
        for joint_name in (
            f"{side}_gripper_slide_joint_right",
            f"{side}_gripper_slide_joint_left",
        ):
            mimic = joints[joint_name].find("mimic")
            assert mimic is not None
            assert mimic.get("joint") == f"{side}_gripper_opening_joint"
            assert float(mimic.get("multiplier")) == pytest.approx(-0.5)
            assert float(mimic.get("offset")) == pytest.approx(
                mounts["tool"]["stroke"]
            )
        opening = joints[f"{side}_gripper_opening_joint"]
        limit = opening.find("limit")
        assert float(limit.get("upper")) == pytest.approx(
            mounts["tool"]["opening_max"]
        )


def test_srdf_uses_tcp_tip_and_gripper_groups(srdf_root):
    groups = {group.get("name"): group for group in srdf_root.findall("group")}
    for side in SIDES:
        chain = groups[f"{side}_arm"].find("chain")
        assert chain.get("tip_link") == f"{side}_gripper_tcp_link"
        assert groups[f"{side}_gripper"].find("joint").get("name") == (
            f"{side}_gripper_opening_joint"
        )

    states = {state.get("name"): state for state in srdf_root.findall("group_state")}
    for side in SIDES:
        assert f"{side}_gripper_closed" in states
        assert f"{side}_gripper_open" in states
        closed = states[f"{side}_gripper_closed"].find("joint")
        opened = states[f"{side}_gripper_open"].find("joint")
        assert float(closed.get("value")) == pytest.approx(0.0)
        assert float(opened.get("value")) == pytest.approx(0.085452)


def test_srdf_end_effectors_and_disables(srdf_root):
    effectors = {
        item.get("name"): item for item in srdf_root.findall("end_effector")
    }
    for side in SIDES:
        assert effectors[f"{side}_ee"].get("parent_link") == (
            f"{side}_gripper_tcp_link"
        )
        assert effectors[f"{side}_gripper_ee"].get("group") == (
            f"{side}_gripper"
        )

    pairs = {
        (item.get("link1"), item.get("link2"))
        for item in srdf_root.findall("disable_collisions")
    }
    for side in SIDES:
        assert (f"{side}_ee_link", f"{side}_litegrip_base_footprint") in pairs
        assert (f"{side}_ee_link", f"{side}_litegrip_base_link") in pairs
        assert (f"{side}_joint7", f"{side}_litegrip_base_link") in pairs
        assert (
            f"{side}_litegrip_base_link",
            f"{side}_litegrip_gripper_slider_link1",
        ) in pairs
        assert (
            f"{side}_litegrip_base_link",
            f"{side}_litegrip_gripper_slider_link2",
        ) in pairs

    for link1, link2 in pairs:
        assert not (link1.startswith("left_") and link2.startswith("right_"))
        assert not (link1.startswith("right_") and link2.startswith("left_"))


def test_default_mounts_still_have_no_gripper(mounts):
    default = load_mounts(str(ROOT / "config" / "dual_arm_mounts.yaml"))
    assert default["tool"]["type"] == "none"
    urdf = ET.fromstring(
        build_dual_urdf(ET.parse(SOURCE_URDF).getroot(), default)
    )
    links = {link.get("name") for link in urdf.findall("link")}
    assert all("litegrip" not in name for name in links)
