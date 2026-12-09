import sys

import pytest
from rover_test_utils import NodeProcess

pytestmark = pytest.mark.unit

PROGRAM = (
    "import sys;"
    "print('[WARN] [1.0] [rcl]: ROS_LOCALHOST_ONLY is deprecated but still honored');"
    "print(\"[WARN] [1.0] [rcl]: 'localhost_only' is enabled, 'automatic_discovery_range' and "
    "'static_peers' will be ignored.\");"
    "print('terminate called: parameter already declared')"
)


def test_the_output_leaves_out_the_rcl_notices_and_keeps_the_error():
    with NodeProcess([sys.executable, "-c", PROGRAM]) as process:
        assert process.wait_exit() == 0
        assert process.output() == "terminate called: parameter already declared\n"
