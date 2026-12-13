# Parameters

## Where a value lives

| Value | Place |
|---|---|
| tunable: gains, limits, rates, timeouts, frame names, device paths, addresses | node parameter, set in `config/*.yaml` |
| robot geometry and masses | one data file of the description package, generated from CAD, passed to nodes as a file path |
| differs per machine (Jetson, NUC, laptop, sim) | override file or launch argument in `rover_bringup` |
| fixed by a standard or a protocol: field widths, ids, enum codes, conversion factors | node parameter, set in `config/*.yaml` |
| secrets | never in the repository |

A value has one home. A node does not keep a second copy of a limit another node owns.

## Where the shared values live

| Value | Home | Others |
|---|---|---|
| wheel names and order (`fl fr bl br`), the CAN order (`fr fl br bl`) | `rover_node_kit/values/wheels.py`: `WHEELS`, `CAN_ORDER`, `WheelOrder` | `command_order` in the target files and the C++ `kWheelNames` are proved equal by `test_shared_values.py`. The EKF still has its own `wheel_rl`, `wheel_rr` (on hold) |
| motor, gearbox, encoder counts | `rover_description/config/rover_motors.yaml`, read by `RoverValues.motors()` of `rover_node_kit/values` | mock, Gazebo, Unity, real adapter, fake wheels and `sim.launch.py` take their defaults from it. A target file lists a key only to change it |
| joint plant (inertia, friction of a simulated joint) | `rover_motor_model/config/joint_plants.yaml`, read by `motor_settings.py` of that package | the mock, Gazebo and Unity adapters and the fake wheels take their defaults from it. No real adapter reads it. A target file lists a key only to change it |
| largest plausible joint speed and angle | `plausible` in `rover_description/config/rover_motors.yaml`, read by `RoverValues.plausible_limits()` of `rover_node_kit/values` | a measured or commanded value beyond it is dropped like one that is not finite, on every target |
| PWM of a full wrist, link base or gripper command | `pwm_max` in `configs/boards/<board>.yaml` | |
| duty scale of a wheel command | the `motors` fields and `settings.motors_raw_max` in `configs/can/classes/wheel.yaml` | |
| topic and service names of the CAN nodes | `configs/can/names.yaml`, loaded by every launch of one of them | `rover_can` holds none: its nodes stop at start when a name is missing, naming the parameter and the file. The board nodes and `fake_wheels` repeat them as code defaults, `drive_actuator` and `drive_sensor` take them from the file alone; `test_can_topics.py` proves that, and that renaming in the file alone works. `brake_topic` of the guarded board nodes is not one of them: it stays in `arm.yaml` and `wheels.yaml` as the brake placeholder that `configs/mobility/names.yaml` renames for the whole rover |
| every CAN setting: buses, node ids, frames, layouts, bus timeouts | `configs/` ([README](../../configs/README.md)), given to each node by its launch file | `rover_can` has no fallback values: a missing one stops the node, naming the parameter and its file in `configs/can/`; the `configs_check` rule refuses a copy in a package's files |
| speeds, yaw rates, turn radius, steering range | `configs/mobility/limits.yaml`, read through `ConfigFiles`, as `RoverValues.limits()` | `SwerveLimits`, `TeleopCore`, the mock adapter, fake wheels and Nav2 take their defaults from it. `test_limits_parity.py` checks that no settings file goes above it |
| the drive nodes' own settings (loops, steering modes, odometry, health) | `configs/mobility/nodes/{loops,steering,odometry,health}.yaml`, found through `ConfigFiles` of `rover_configs` ([README](../../configs/mobility/README.md)) | `PackageFiles` of `rover_drive_control` names the file of each node, and `mobility.launch.py` loads it after the limits and before the target's file |
| the real rover's drive settings (`drive_actuator`, `drive_sensor`, `wheel_controller` and `wheel_odometry` overrides) | `configs/mobility/targets/real_drive.yaml`, one file for both halves of the real adapter | `mobility.launch.py` loads it for the real target; no launch pairs two files |
| `require_health` and `health_timeout` of the wheel boards | `configs/mobility/board_health.yaml`, one `/**` block | `drive_sensor`; the wheel actuator nodes keep a copy of `health_timeout` in the `wheel_actuator` block of `wheels.yaml`, kept equal by a test |
| the exact topic and service names of the drive stack, and the `twist_mux` sources | `configs/mobility/names.yaml` and `configs/mobility/mux.yaml`, read through `ConfigFiles` | `interface_check` compares the names with the one list, `interfaces.yaml`. The placeholders of each drive node stay in `rover_drive_control/config/names.yaml` |
| adapter settings (rate, timeouts, duty) | the target's settings file | the drive adapters read them from YAML alone, `test_parameter_files.py` proves a missing one stops the node (mock, Gazebo, Unity, real) |

A new shared value gets a class or frozen dataclass as its home. The module functions named above move into
classes through a planned task of their own.

For what differs between mock, simulator and the real rover, see [targets.md](targets.md).

## One rule

**Every data value lives in YAML, and logic and ROS code read it from there.** That covers tunables, limits, timeouts, rates,
gains, geometry, conversion factors, protocol field widths, ids, enum codes, topic, service and action names, QoS
depths and delivery settings, Unity Inspector values and every other setting. Nodes write
[placeholder names](../../.claude/skills/ros2/skills/nodes/references/names.md), and constants in `.msg` files stay there. The only values
written in code are constants that the language and its libraries provide, such as `math.pi`, and the 0 and 1 of
ordinary arithmetic and indexing. Tests write their expected numbers as literals.

**Each value comes from YAML alone.** A missing or unset value stops the node at start, with an error that names the parameter
and the file that should hold it. Everything stays still until every value is read and checked.

A per-target file lists only what differs from the shared file. The parameters of that target's own adapter belong to
that file alone, so the target file lists all of them. [targets.md](targets.md) applies this to the targets.

Existing code still holds defaults and named constants, as the table above shows, with tests that prove them equal
to the YAML (`src/tests/ros2/bringup/rover_bringup/test_parameter_files.py`). They move to YAML in the later code
reorganisation. New and changed code follows the rule now.

## Declaring

- Declare every parameter in the node's constructor with its type, then check that it has a value. The Python and
  C++ forms are in [ros2:nodes parameters](../../.claude/skills/ros2/skills/nodes/references/parameters.md#declare).
- Plain logic takes its settings as a [frozen dataclass](../../.claude/skills/code/skills/principles/references/oop.md#data)
  that the node builds from the loaded values.
- Names are lowercase with underscores, grouped with dots (`pid.kp`).
- The unit goes in the comment next to the value: `max_speed: 1.0  # m/s`.
- Use a `ParameterDescriptor` for the description. Mark a parameter `read_only` when it is only read at start, so
  that setting it later fails instead of doing nothing.
- Check values at start and stop with a message naming the parameter: rates and periods above zero, limits
  positive, no NaN.
- A parameter that may change at run time has a set callback that validates and then applies it. Reject a bad
  value, do not clamp it silently.

### Live and restart

A node that takes changes while it runs sorts each parameter into one of two kinds. A **live** parameter is applied
at once and the node keeps running: timeouts, periods, rates, warning periods. A **restart** parameter is structural
(a channel, a topic name, a depth, a thread priority, the list of boards) and is applied by rebuilding the parts that
use it. The change is checked before it is set, and a refused value changes nothing and starts nothing.

A restart waits `restart_delay` seconds after the first changed value, so several changes give one restart.
`restart_delay` is a parameter in the node's YAML file and is itself live. `rover_can` does this with
`LiveParameters` ([README](../../src/hardware/can_bus/rover_can/README.md)); its lists are in
[driver](../can/driver.md#live-parameters) and [manager](../can/manager.md#live-parameters). Use it for a new node
that takes changes: declare the parameters without read-only, give each a kind and a check, and keep the logic taking
every value as an argument.

## Files

- Configuration is YAML in the package's `config/` folder (or, for a setting a person tunes for the whole
  drive stack, in `configs/mobility/`, read through `rover_configs`),
  [named](../../.claude/skills/write/skills/content/references/naming.md) for its subject: `config/<subject>.yaml`,
  or `config/<feature>/<subject>.yaml` ([folders.md](folders.md#config-and-launch)). A package with a single file may
  call it `config.yaml`.
- One block per node name. `/**` only for values every node in the file shares.
- A shared value keeps one home, and every node that needs it loads that file.
- Order of precedence, later wins: package YAML, bringup override, launch argument.
- The package YAML lists every parameter of its nodes, with a comment saying why the value is what it is when that
  is not obvious. History of tuning goes in the commit message or the package docs.
- Every key must be declared by its node. ROS ignores a misspelt key without a word, so the suite tests this
  with `unknown_parameters`.
- Changing a value that alters how the rover moves is a design change: ask.
- Unity reads its values from a YAML file loaded at start ([sim:unity](../../.claude/skills/sim/skills/unity/references/scripts.md#settings-from-yaml)).
- Boards run from compiled values and use the
  [firmware form](../../.claude/skills/code/skills/structure/references/firmware.md#configuration).

When a second package needs a helper such as `params.py`, move it to `common`, do not copy it.
