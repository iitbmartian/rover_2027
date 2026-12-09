import pytest
import test_check as check
from tree import package, write

pytestmark = pytest.mark.unit

CALL = """
import pytest
from rover_test_utils import contract_problems, unknown_parameters

pytestmark = pytest.mark.ros


def helper():
    assert contract_problems(None, {}) == []
    assert unknown_parameters(None, "one.yaml") == []


def test_it():
    helper()
"""


def tree(tmp_path, test=CALL, extra=None, folder="ros2"):
    return write(
        tmp_path,
        {
            "src/controls/demo/package.xml": package("demo"),
            "src/controls/demo/contract.yaml": "package: demo",
            "src/controls/demo/config/one.yaml": "n: {ros__parameters: {a: 1}}",
            "src/tests/support/rover_tests/package.xml": (
                "<package><name>rover_tests</name><test_depend>demo</test_depend></package>"
            ),
            f"src/tests/{folder}/controls/demo/test_demo.py": test,
            **(extra or {}),
        },
    )


def problems(root, allow=None):
    return "\n".join(check.problems(root, allow or {}))


def test_a_complete_package_passes(tmp_path):
    assert problems(tree(tmp_path)) == ""


def test_a_helper_name_in_a_comment_does_not_count(tmp_path):
    text = "import pytest\npytestmark = pytest.mark.ros\n# contract_problems unknown_parameters\n"
    found = problems(tree(tmp_path, text + 'def test_it():\n    "one.yaml"\n'))
    assert "no test calls contract_problems" in found
    assert "no test calls unknown_parameters" in found


def test_an_import_without_a_call_does_not_count(tmp_path):
    text = CALL.replace("    helper()\n", "    pass\n")
    assert "no test calls contract_problems" in problems(tree(tmp_path, text))


def test_a_nested_launch_file_needs_a_test_that_names_it(tmp_path):
    root = tree(tmp_path, extra={"src/controls/demo/launch/deep/two.launch.py": ""})
    assert "launch/deep/two.launch.py has no test" in problems(root)


def test_a_second_launch_file_is_not_covered_by_the_first_test(tmp_path):
    root = tree(
        tmp_path,
        CALL + '\nFILE = "one.launch.py"\n',
        {
            "src/controls/demo/launch/one.launch.py": "",
            "src/controls/demo/launch/other.launch.py": "",
        },
    )
    found = problems(root)
    assert "other.launch.py has no test" in found
    assert "one.launch.py has no test" not in found


def test_a_nested_parameter_file_needs_a_test(tmp_path):
    extra = {"src/controls/demo/config/sim/two.yaml": "n: {ros__parameters: {a: 1}}"}
    assert "config/sim/two.yaml has no test" in problems(tree(tmp_path, extra=extra))


def test_an_allowed_file_passes_and_a_stale_entry_fails(tmp_path):
    root = tree(tmp_path, extra={"src/controls/demo/launch/two.launch.py": ""})
    name = "src/controls/demo/launch/two.launch.py"
    assert problems(root, {"files": [name]}) == ""
    assert "no longer needed" in problems(root, {"files": [name, "src/gone.launch.py"]})


def test_the_marker_matches_the_layer_folder(tmp_path):
    assert "belongs in src/tests/ros2" in problems(tree(tmp_path, folder="unit"))


def test_a_cmake_suite_needs_colcon_ignore(tmp_path):
    root = tree(tmp_path, extra={"src/tests/unit/controls/demo/CMakeLists.txt": ""})
    assert "no COLCON_IGNORE" in problems(root)


def test_a_suite_folder_without_a_package_fails(tmp_path):
    root = tree(tmp_path, extra={"src/tests/unit/controls/ghost/test_x.py": ""})
    assert "has no package src/controls/ghost" in problems(root)


def test_a_launch_test_carries_the_marker_on_its_description(tmp_path):
    text = (
        CALL.replace("mark.ros\n", "mark.rostest\n")
        + "\ndef generate_test_description():\n    pass\n"
    )
    assert "needs @pytest.mark.rostest" in problems(tree(tmp_path / "bad", text))
    marked = text.replace("def generate", "@pytest.mark.rostest\ndef generate")
    assert problems(tree(tmp_path / "good", marked)) == ""


@pytest.mark.parametrize("folder", ["unit", "unit/system/thing", "sim/checks", "unit/nobody"])
def test_a_test_folder_that_no_layer_runs_is_reported(tmp_path, folder):
    extra = {f"src/tests/{folder}/test_lost.py": CALL}
    found = problems(tree(tmp_path, extra=extra))
    assert f"src/tests/{folder}/test_lost.py: no layer runs it" in found


def test_the_suite_of_a_config_package_is_run(tmp_path):
    extra = {
        "src/config/rover_configs/package.xml": package("rover_configs"),
        "src/tests/unit/config/rover_configs/test_a.py": (
            "import pytest\npytestmark = pytest.mark.unit\n"
        ),
    }
    assert "no layer runs it" not in problems(tree(tmp_path, extra=extra))
