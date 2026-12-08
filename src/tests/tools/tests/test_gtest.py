import gtest
import pytest
from tree import package, write

pytestmark = pytest.mark.unit

XML = """<testsuites><testsuite tests="3">
<testcase name="a" classname="S" status="run" result="completed"/>
<testcase name="b" classname="S" status="run" result="completed"><failure message="x"/></testcase>
<testcase name="c" classname="S" status="run" result="skipped">
<skipped message="vcan0: No such device"/></testcase>
</testsuite></testsuites>"""


def test_the_results_are_counted(tmp_path):
    write(tmp_path, {"r.xml": XML})
    assert gtest.read(tmp_path / "r.xml") == (2, ["S.b"], ["vcan0: No such device"])


def test_the_targets_of_a_layer_follow_the_folders(tmp_path):
    write(
        tmp_path,
        {
            "unit/hardware/demo/test_a.cpp": "",
            "ros2/hardware/demo/test_b.cpp": "",
        },
    )
    assert gtest.targets(tmp_path, "unit") == {"demo": ["demo_test_a"]}
    assert gtest.targets(tmp_path, "ros2") == {"demo": ["demo_ros2_test_b"]}


def test_a_target_without_results_or_with_a_required_bus_skip_fails(tmp_path):
    assert "ran no test" in " ".join(gtest.judge({"demo_test_a": None}, required=False))
    skipped = {"demo_test_a": (1, [], ["no vcan0 interface"])}
    assert gtest.judge(skipped, required=False) == []
    assert "skipped without the bus" in " ".join(gtest.judge(skipped, required=True))


def test_the_result_files_are_kept_where_ci_uploads_them(tmp_path):
    write(tmp_path, {"build/demo_test_a.gtest.xml": XML, "kept/demo_test_b.gtest.xml": "old"})
    names = ["demo_test_a", "demo_test_b"]
    gtest.keep(names, tmp_path / "build", tmp_path / "kept")
    assert [p.name for p in (tmp_path / "kept").iterdir()] == ["demo_test_a.gtest.xml"]


def test_colcon_test_ignores_the_packages_a_narrowed_build_left_out(tmp_path):
    root = write(
        tmp_path,
        {
            "src/controls/built/package.xml": package("built"),
            "src/controls/left/package.xml": package("left"),
            "install/built/share/built/package.xml": "",
        },
    )
    assert gtest.not_built(root) == ["left"]
