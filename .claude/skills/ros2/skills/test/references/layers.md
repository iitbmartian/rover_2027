# Test patterns by layer

Helper signatures are in `src/tests/rover_test_utils/`. Copy the closest suite under `src/tests/` when starting.

## unit

```python
import math

import pytest
from my_package.limits import SpeedClamp

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_bad_input_gives_zero(value):
    assert SpeedClamp(limit=1.0).apply(value) == 0.0
```

Pass time in as an argument, so a test sets it exactly.

## ros

Run the node and a `Probe` in one process. `Probe` plays the neighbours.

```python
import pytest
from my_package.relay_node import RelayNode
from rover_test_utils.probe import Probe
from std_msgs.msg import String

pytestmark = pytest.mark.ros


def test_relays(ros):
    node, probe = RelayNode(), Probe()
    probe.listen("out", String)
    probe.every(0.05, lambda: String(data="a"), String, "in")
    with ros.running(node, probe):
        probe.wait_for_messages("out", 1)
    assert probe.messages("out")[0].data == "a"
```

`probe.data(topic)` turns each `.data` into a list, for array messages. Match the test's QoS to the
node's, or the test waits for data that cannot arrive.

## rostest

`launch_testing` starts real processes. Active tests run beside them, post-shutdown tests after they exit.

```python
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest

pytestmark = pytest.mark.rostest


class TalkerLaunch:
    def description(self):
        return launch.LaunchDescription([
            launch_ros.actions.Node(package="demo_nodes_cpp", executable="talker"),
            launch_testing.actions.ReadyToTest(),
        ])


@pytest.mark.launch_test
def generate_test_description():
    return TalkerLaunch().description()


class TestRunning(unittest.TestCase):
    def test_publishes(self, proc_output):
        proc_output.assertWaitFor("Publishing", timeout=10, stream="stderr")


@launch_testing.post_shutdown_test()
class TestAfter(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
```

- ROS log lines go to stderr by default.
- Give each test run its own `ROS_DOMAIN_ID`, so parallel tests stay apart. The `rover_test_utils` plugin sets
  one per process.
- A test that creates its own node uses its own `rclpy` context.
- `launch_test <file>` runs such a file on its own.

## C++ with gtest

This pattern is unverified.

```cpp
#include <gtest/gtest.h>
#include <cmath>
#include "my_package/limits.hpp"

TEST(SpeedClamp, NanGivesZero) {EXPECT_EQ(SpeedClamp(1.0F).apply(std::nanf("")), 0.0F);}
```

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_limits test_limits.cpp)
  target_link_libraries(test_limits my_logic_library)
endif()
```

In this repository the C++ tests sit in the suite folder with their own `CMakeLists.txt` and a `COLCON_IGNORE`
beside it. Follow an existing suite such as `src/tests/hardware/rover_actuators/`.

## sim

Start the simulator first (`./rover sim --headless`), then `./rover test --layer sim`. Judge motion against
tolerances and the simulator's ground truth, and wait on sim time. Simulator checks that are scripts are listed
in the [rover_tests README](../../../../../../src/tests/rover_tests/README.md).

## Faults

| Symptom | Check | Fix |
|---|---|---|
| test collected by no layer | the marker | add `pytestmark` |
| passes alone, fails in the suite | leftover nodes, shared domain, shared context | destroy nodes, isolate |
| flaky | fixed sleeps, wall-clock timing | `wait_for`, `ClockPublisher` |
| subscriber in the test stays silent | QoS, namespace | match the node |
| import error | workspace built and sourced | `./rover build <package>` |

## Sources

- <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/Python.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/Cpp.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/Integration.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
