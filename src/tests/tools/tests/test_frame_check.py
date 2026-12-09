"""The static frame rule on small trees of files."""

import frame_check
import pytest
from tree import write

pytestmark = pytest.mark.unit

TREE = """
future_tolerance: 0.1
other_names: {}
frames:
  base: {parent: odom, owner: ekf, kind: moving, max_age: 0.5}
  lidar: {parent: base, owner: robot_state_publisher, kind: static, max_age: null}
targets:
  sim: {model: all, frames: {base: {}}}
"""
URDF = """
<robot xmlns:xacro="x">
  <link name="base"/>
  <link name="lidar"/>
  <joint name="j" type="fixed"><parent link="base"/><child link="lidar"/></joint>
</robot>
"""


def problems(tmp_path, tree=TREE, urdf=URDF, extra=None):
    files = {
        "src/tests/ros2/frames.yaml": tree,
        "src/description/rover_description/urdf/rover.urdf.xacro": urdf,
    }
    files.update(extra or {})
    return "\n".join(frame_check.FrameCheck(write(tmp_path, files)).problems())


def test_a_matching_repository_passes(tmp_path):
    assert problems(tmp_path) == ""


@pytest.mark.parametrize(
    "old,new,word",
    [
        ('<link name="lidar"/>', '<link name="lidar"/><link name="gps"/>', "link gps"),
        ('<parent link="base"/>', '<parent link="odom"/>', "lidar: URDF parent odom"),
        ('type="fixed"', 'type="continuous"', "lidar: URDF joint is moving"),
        ('<child link="lidar"/>', '<child link="base"/>', "base"),
    ],
)
def test_a_urdf_that_differs_is_reported(tmp_path, old, new, word):
    assert word in problems(tmp_path, urdf=URDF.replace(old, new))


def test_a_model_frame_missing_from_the_urdf_is_reported(tmp_path):
    assert "lidar: not in the URDF" in problems(tmp_path, urdf='<robot><link name="base"/></robot>')


@pytest.mark.parametrize(
    "path,text",
    [
        ("src/g/p/config/a.yaml", "n:\n  ros__parameters:\n    base_frame_id: bsae\n"),
        ("src/g/p/contract.yaml", "publishes:\n  - {topic: x, frame: bsae}\n"),
        ("src/g/p/launch/a.launch.py", 'P = {"odom_frame": "bsae"}\n'),
        ("src/g/p/launch/b.launch.py", 'A = ["--frame-id", "base", "--child-frame-id", "bsae"]\n'),
        (
            "src/description/rover_description/urdf/g.xacro",
            "<robot><gazebo><gz_frame_id>bsae</gz_frame_id></gazebo></robot>",
        ),
    ],
)
def test_an_unknown_frame_name_is_reported_with_its_file(tmp_path, path, text):
    found = problems(tmp_path, extra={path: text})
    assert "bsae" in found and path in found


def test_a_name_listed_as_not_a_frame_passes(tmp_path):
    tree = TREE.replace("other_names: {}", "other_names: {bsae: a label}")
    extra = {"src/g/p/contract.yaml": "publishes:\n  - {topic: x, frame: bsae}\n"}
    assert problems(tmp_path, tree, extra=extra) == ""


def test_a_frame_written_twice_has_two_parents(tmp_path):
    twice = TREE.replace(
        "targets:", "  base: {parent: lidar, owner: x, kind: moving, max_age: 1.0}\ntargets:"
    )
    assert "base is written twice" in problems(tmp_path, twice)


def test_a_loop_is_reported(tmp_path):
    loop = TREE.replace(
        "targets:", "  odom: {parent: lidar, owner: x, kind: moving, max_age: 1.0}\ntargets:"
    )
    assert "loop" in problems(tmp_path, loop)


def test_a_known_split_is_accepted_until_it_is_mended(tmp_path):
    known = TREE.replace("frames: {base: {}}", "frames: {base: {}}, known_split: why")
    assert "remove known_split" in problems(tmp_path, known)


def test_a_target_with_two_roots_is_reported(tmp_path):
    split = TREE.replace(
        "targets:", "  b: {parent: a, owner: x, kind: moving, max_age: 1.0}\ntargets:"
    ).replace("frames: {base: {}}", "frames: {base: {}, b: {}}")
    assert "target sim" in problems(tmp_path, split)


@pytest.mark.parametrize(
    "old,new",
    [
        ("kind: moving, max_age: 0.5", "kind: moving, max_age: null"),
        ("kind: static", "kind: fixed"),
        ("owner: ekf, ", ""),
        ("frames: {base: {}}", "frames: {nope: {}}"),
    ],
)
def test_a_bad_entry_is_reported(tmp_path, old, new):
    assert problems(tmp_path, TREE.replace(old, new)) != ""


def test_the_repository_passes():
    assert frame_check.FrameCheck(frame_check.REPO).problems() == []
