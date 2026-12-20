"""The model of the arm: the URDF is what the xacro gives, its tree is sound, its meshes exist."""

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("mrt_arm_description"))
URDF = SHARE / "urdf" / "mrt_arm.urdf"
MESH = "package://mrt_arm_description/"


@pytest.fixture(scope="module")
def robot():
    return ET.parse(URDF).getroot()


def parts(text):
    """The links, joints and transmissions. The gazebo elements hold a path of the install."""
    found = [part for part in ET.fromstring(text) if part.tag != "gazebo"]
    return sorted(
        ET.canonicalize(ET.tostring(p, encoding="unicode"), strip_text=True) for p in found
    )


def test_the_urdf_is_the_one_the_xacro_gives():
    made = subprocess.run(
        ["xacro", str(SHARE / "urdf" / "mrt_arm.urdf.xacro")],
        capture_output=True,
        text=True,
        check=True,
        timeout=30,
    ).stdout
    assert parts(made) == parts(URDF.read_text(encoding="utf-8"))


def test_every_link_hangs_on_one_root(robot):
    links = {link.get("name") for link in robot.iter("link")}
    joints = [j for j in robot.findall("joint")]
    parents = {j.find("child").get("link"): j.find("parent").get("link") for j in joints}
    assert len(parents) == len(joints), "a link has two parents"
    assert set(parents) | set(parents.values()) <= links
    assert links - set(parents) == {"world"}


def test_every_mesh_is_installed_with_content(robot):
    names = {mesh.get("filename") for mesh in robot.iter("mesh")}
    assert names and all(name.startswith(MESH) for name in names)
    for name in names:
        path = SHARE / name.removeprefix(MESH)
        # a Git LFS pointer is a text of about 130 bytes
        assert path.is_file() and path.stat().st_size > 1000, name


def test_the_model_has_the_joints_of_the_config(robot):
    joints = {j.get("name"): j for j in robot.findall("joint")}
    text = ConfigFiles().path("joints/arm/arm.yaml").read_text(encoding="utf-8")
    values = yaml.safe_load(text)["arm_joints"]["ros__parameters"]["joints"]
    for board in ("shoulder", "elbow"):
        joint = joints[f"{board}_pitch_joint"]
        assert joint.get("type") in ("revolute", "continuous")
        limit = joint.find("limit")
        assert float(limit.get("lower")) <= values[board]["lower"] < values[board]["upper"]
        assert values[board]["upper"] <= float(limit.get("upper"))
