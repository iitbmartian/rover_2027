"""The tests of the panel's screens need Textual, which lives in the panel's own environment.

Without it their files are left out here. A skip inside such a file would skip the whole folder: the
launch_testing plugin of ROS imports every file while pytest is still collecting.
"""

from importlib.util import find_spec

collect_ignore = (
    []
    if find_spec("textual") and find_spec("textual_plotext")
    else [
        f"test_panel_{name}.py" for name in ("app", "bench", "hardware", "params", "run", "topics")
    ]
)
