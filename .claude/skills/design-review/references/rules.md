# Design rules for rover_2027

The checklist `design-review` uses. The main rules are also in `CONTRIBUTING.md`, the layering is enforced by
`.claude/tools/dep_lint.py`, and how to organise packages, nodes and parameters is in the `ros2-structure` skill.

## Layering

Dependencies point one way: `src/interfaces` (apart from `rover_dashboard`), then subsystem packages, then
`src/bringup`.

| Rule | Break looks like |
|---|---|
| R1 A subsystem package depends only on `src/interfaces` (apart from `rover_dashboard`) and its own group | `package.xml` or an import names a package from another group |
| R2 One interfaces package | message or service defined outside `rover_msgs` |
| R3 No node imports another node's module | `from other_pkg.some_node import ...`, or shared constants taken from a node |
| R4 Shared constants live in a library | CAN ids, frame names, wheel order copied in several files |
| R5 Simulation is a consumer, not a dependency | estimation, mapping or navigation depends on a Gazebo package |
| R6 Only bringup wires packages together | a package launches or hardcodes another package's node |

## SOLID in this code base

| Principle | Check |
|---|---|
| Single responsibility | one class or module does one job. A node that parses input, runs control math, frames CAN bytes and logs diagnostics is four jobs. Over 60 lines in one function, or a class with 15 or more methods, is a prompt to look. |
| Open for extension | adding a new drive mode, planner or sensor needs a new class and a parameter value, not an edit to a long `if` chain in the node. |
| Liskov substitution | implementations of one interface behave the same for the same input shape, so they can share one contract test. Real and fake hardware are interchangeable. |
| Interface segregation | small interfaces, for example sender and receiver kept apart. No message with many fields that most readers ignore. |
| Dependency inversion | logic receives its collaborators through the constructor. Logic does not call `rclpy`, open a device or read a file by itself. |

Only recommend a new interface when there are two implementations or a test needs a fake.

## ROS 2 specific checklist

Structure
- Logic is in plain Python or C++ with no `rclpy` or `rclcpp` import, and the node is a thin wrapper.
- Topics are relative names in code. Remapping happens in launch files. Absolute names, `/wheel_state`
  style, are a finding.
- Frame names, device paths (`/dev/...`), CAN interface names, IP addresses and file paths are
  parameters, not literals.
- Parameters are declared with defaults and ranges in YAML where possible. Defaults that change vehicle
  behavior are called out.
- Every cross-package topic is described in `contract.yaml` next to the package.

Runtime
- No blocking calls (`sleep`, long loops, network or disk waits) inside callbacks. Use timers.
- No `rclpy.spin` inside `__init__`. Shutdown is clean.
- Callback groups and executor choice make sense when a node has timers and subscribers that share state.
- Shared mutable state between callbacks is protected or avoided.
- Simulation time is respected where it matters: `use_sim_time` is a parameter, timestamps come from the
  node clock, not `time.time()`.
- QoS is chosen on purpose, for example sensor data best effort, commands reliable, latched state
  transient local. Mismatches between publisher and subscriber are a finding.
- Timestamps and `frame_id` are set on stamped messages. Covariances are not left at zero by accident.
- Units and sign conventions are documented where a value crosses a package boundary (rad, deg, m, mm,
  ticks, direction flips).

Safety and hardware
- A command path has a timeout or watchdog behavior when input stops, or the finding says it does not.
- Limits (speed, steering angle, current) are enforced in one place and come from parameters.
- Hardware-only behavior is isolated behind an interface so it can be faked in tests.

Code quality
- Bare `except`, swallowed errors, `print` instead of the logger, mutable default arguments.
- Dead code, commented-out blocks, unused imports and dependencies, unreachable branches.
- Tests: logic has unit tests, nodes have at least a launch test, and tests do not need hardware.
  Lint boilerplate alone is not a test suite.
- Generated files in the tree (`.pyc`, build output, logs) and large binaries not in LFS.
- `package.xml` lists what the code really uses and nothing that does not exist.

## Severity guide

- **blocker**: package cannot build, imports something that does not exist, wrong behavior, or an unsafe
  command path.
- **should-fix**: breaks a layering rule, hardcodes something that must be a parameter, missing tests for
  logic, duplicated logic.
- **nit**: naming, comments, local style. Mention only when it is cheap and clear.
