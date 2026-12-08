# rover_test_utils

Helpers shared by the ROS tests of every package. The tests are in `.rover_tests`, which lists this package as a
`test_depend`. Its pytest plugin loads by itself, so a suite needs no setup.

## Test layers

Mark every test file with one layer, `pytestmark = pytest.mark.unit` for example, and select with `-m`.

| Marker | Meaning |
|---|---|
| `unit` | needs no running ROS: plain logic, files, data |
| `ros` | nodes in this process, with fake neighbours |
| `rostest` | a launch file started as real processes (launch_testing) |
| `sim` | needs the simulator |

```bash
python3 -m pytest test -m unit          # fast, from the package folder
colcon test --packages-select <package>
```

Every test has a time limit of 120 s, set per test with `@pytest.mark.limit(30)`.

## What is in it

| Name | Use |
|---|---|
| `ros` fixture | rclpy started once, with an executor in a thread. `with ros.running(node, probe):` spins nodes for the block. |
| `ros_args` fixture | override in a `conftest.py` to pass `--ros-args` to rclpy.init |
| `Probe` | a fake neighbour: `listen`, `every`, `messages`, `data`, `wait_for_messages` |
| `wait_for(condition, timeout, what)` | wait for a condition, fail with a clear message. Use it instead of `sleep`. |
| `ClockPublisher` | publishes `/clock`, to test code that runs on simulated time |
| `NodeProcess` | a node as a real process, `stop(signal)` returns the exit code |
| `assert_clean_exit` | exit code and no traceback |
| `contract_problems` | differences between a running graph and `contract.yaml`: topics, services, actions |
| `system.*` | `Expectations`, `LaunchedStack`, `GraphProbe`, `FlowProbe`, `FrameProbe`, `FaultInjector` for the [system checks](../../README.md#system-checks) |
| `yaml_parameters`, `unknown_parameters` | keys in a params file that the node never declares |
| `frames.tree_problems` | loops, two parents and several roots in a frame tree |
| `frames.FrameTree` | the expected tree of [frames.yaml](../../ros2/frames.yaml), also read by the `frame_check` rule |

## Rules for tests

- Wait for a condition, never for a fixed time, unless the node is meant to stay quiet.
- Test on simulated time with `ClockPublisher`, not on the wall clock.
- Give every bad input a test: a non-finite value must never become a full command.
- A launch test needs its own rclpy context, because another test may already have started the default one.
