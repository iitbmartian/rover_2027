# Parameters

## Where a value lives

| Value | Place |
|---|---|
| tunable: gains, limits, rates, timeouts, frame names, device paths, addresses | node parameter, set in `config/*.yaml` |
| robot geometry and masses | one data file of the description package, generated from CAD, passed to nodes as a file path |
| differs per machine (Jetson, NUC, laptop, sim) | override file or launch argument in `rover_bringup` |
| fixed by a standard or a protocol | named constant in the code |
| secrets | never in the repository |

A value has one home. A node does not keep a second copy of a limit another node owns.

## Where the shared values live

| Value | Home | Others |
|---|---|---|
| wheel names and order (`fl fr bl br`), the CAN order (`fr fl br bl`) | `rover_ros_utils/wheels.py`: `WHEELS`, `CAN_ORDER`, `check_order`, `to_canonical`, `from_canonical` | `command_order` in the target files and the C++ `kWheelNames` are proved equal by `test_shared_values.py`. The EKF still has its own `wheel_rl`, `wheel_rr` (on hold) |
| motor, gearbox, joint plant, encoder counts | `rover_description/config/rover_motors.yaml`, read by `rover_ros_utils.rover_config.rover_motors()` | mock, Gazebo, Unity, real adapter, fake wheels and `sim.launch.py` take their defaults from it. A target file lists a key only to change it |
| largest plausible joint speed and angle | `plausible` in `rover_description/config/rover_motors.yaml`, read by `rover_config.plausible_limits()` | a measured or commanded value beyond it is dropped like one that is not finite, on every target |
| PWM of a full wrist, link base or gripper command | `command.pwm_max` of the board in `rover_actuators/config/arm.yaml` | |
| PWM scale (255, the 8 bit field) | `rover_actuators/protocol.py`: `PWM_FIELD_MAX` | the adapter and fake wheels defaults use it. `drive_actuator.pwm_max` and `elec_fake_wheels.pwm_max` in `real_drive.yaml` and `kPwmField` in `wheel_node.cpp` are compared with it by a test |
| topic and service names of the CAN nodes | `rover_can/config/can_topics.yaml`, loaded by every launch of one of them | the code defaults repeat them, `test_can_topics.py` proves them equal and that renaming in the file alone works |
| CAN node ids, board table, frame types and lengths | `rover_can/config/can_bus.yaml` (read by the driver) | `wheels.yaml` and `arm.yaml` repeat them because each C++ node reads its own file at start. `test_shared_values.py` fails if they differ |
| speeds, yaw rates, turn radius, steering range | `rover_description/config/rover_limits.yaml`, read by `rover_config.rover_limits()` | `SwerveLimits`, `TeleopCore`, the mock adapter, fake wheels and Nav2 take their defaults from it. `test_limits_parity.py` checks that no settings file goes above it |
| adapter defaults (rate, timeouts, duty) | in code, once per adapter | the target file lists them for the operator, `test_parameter_files.py` proves they are equal (mock, Gazebo, Unity, real) |

A new shared value gets a class or frozen dataclass as its home. The module functions named above move into
classes through a planned task of their own.

For what differs between mock, simulator and the real rover, see [targets.md](targets.md).

## One rule

Every value an operator may tune is a YAML parameter and also has a safe default in code. A per-target file lists
only what differs from the shared file, except the parameters of that target's own adapter, which no shared file
holds, so it lists all of them. Where a code default and a YAML value exist for the same node, a test proves they
are equal (`src/tests/bringup/rover_bringup/test_parameter_files.py`, all four adapters).
[targets.md](targets.md) applies this to the targets.

## Declaring

- Declare every parameter in the node's constructor, with a safe default. Declaring from a dataclass keeps the
  names, defaults and the logic object together.
- Names are lowercase with underscores, grouped with dots (`pid.kp`).
- The unit goes in the comment next to the value: `max_speed: 1.0  # m/s`.
- Use a `ParameterDescriptor` for the description and range. Mark a parameter `read_only` when it is only read at
  start, so that setting it later fails instead of doing nothing.
- Check values at start and stop with a message naming the parameter: rates and periods above zero, limits
  positive, no NaN.
- A parameter that may change at run time has a set callback that validates and then applies it. Reject a bad
  value, do not clamp it silently.

## Files

- `config/<subject>.yaml`, or `config/<feature>/<subject>.yaml` ([folders.md](folders.md#config-and-launch)),
  one block per node name. `/**` only for values every node in the file shares.
- Order of precedence, later wins: default in code, package YAML, bringup override, launch argument.
- The package YAML lists every value an operator is expected to tune, with a comment saying why the value is what it
  is when that is not obvious. History of tuning goes in the commit message or the package docs.
- Every key must be declared by its node. ROS ignores a misspelt key without a word, so the suite tests this
  with `unknown_parameters`.
- Changing a default that alters how the rover moves is a design change: ask.

When a second package needs a helper such as `params.py`, move it to `interfaces`, do not copy it.
