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
| motor, gearbox, encoder counts | `rover_description/config/rover_motors.yaml`, read by `RoverValues.motors()` of `rover_node_kit/values` | mock, Gazebo, Unity, real adapter, fake wheels and the simulator adapters take their defaults from it. A target file lists a key only to change it |
| joint plant (inertia, friction of a simulated joint) | `rover_motor_model/config/joint_plants.yaml`, read by `motor_settings.py` of that package | the mock, Gazebo and Unity adapters and the fake wheels take their defaults from it. No real adapter reads it. A target file lists a key only to change it |
| largest plausible joint speed and angle | `plausible` in `rover_description/config/rover_motors.yaml`, read by `RoverValues.plausible_limits()` of `rover_node_kit/values` | a measured or commanded value beyond it is dropped like one that is not finite, on every target |
| PWM of a full wrist or link base duty | `full` of the `motors` fields of the wrist and base classes in `configs/can/boards.yaml`, applied by the board nodes | |
| which board motor an arm motor drives, its sign, the zero lock and the command age | `configs/arm/boards.yaml`, read by `arm_boards` of `rover_arm_control` | |
| gears, signs, angle limits and gains of the shoulder and the elbow | `configs/joints/arm/arm.yaml`, read by `arm_joints` of `rover_joints` | `arm_ik` and `arm_joint_control` get the angle limits from `arm/joint_health`; the Bench reads the CANSimple numbers from the same file |
| duty scale of a wheel command | the `motors` fields and `settings.motors_raw_max` in `configs/can/boards.yaml`, class `wheel` | |
| topic and service names of the CAN nodes, but the `rx`, `tx` and `health` topics of a board | `configs/can/names.yaml`, loaded by every launch of one of them | `rover_can_bus` holds none: a missing name is named with its file (the driver stays unconfigured and reports it, the manager and supervisor stop at start). The board nodes take them from the file alone; `test_can_topics.py` proves that renaming in the file alone works. |
| topics and times of the command muxes | `configs/can/mux.yaml`, through `rover_configs` | one file for every board; the bench node takes its topics from there too |
| the `rx`, `tx` and `health` topics of a board | `defaults.topics` of `configs/can/boards.yaml`, written by `rover_configs` into the files of the drivers, the supervisor and the board nodes | `rover_can_bus` holds none; `ConsistencyCheck` refuses a board whose topic is not the pattern; `test_can_topics.py` renames both files and proves nothing stays unmoved |
| every CAN setting: buses, node ids, frames, layouts, bus timeouts | `configs/` ([README](../../configs/README.md)), given to each node by its launch file | `rover_can_bus` has no fallback values: a missing one is named with its file in `configs/can/` (the driver stays unconfigured and reports it, the manager and supervisor stop at start); the `configs_check` rule refuses a copy in a package's files |
| speeds, yaw rates, turn radius, steering range | `configs/mobility/limits.yaml`, read through `ConfigFiles`, as `RoverValues.limits()` | `SwerveLimits`, `TeleopCore`, the mock adapter, fake wheels and Nav2 take their defaults from it. `test_limits_parity.py` checks that no settings file goes above it |
| the drive nodes' own settings (loops, steering modes, odometry, health, model joints) | `configs/mobility/nodes/{loops,steering,odometry,health,model}.yaml`, found through `ConfigFiles` of `rover_configs` ([README](../../configs/mobility/README.md)) | `PackageFiles` of `rover_drive_control` names the file of each node, and `mobility.launch.py` loads it after the limits and before the `parameters` file |
| the drive settings of one target (`wheel_controller` and `wheel_odometry` overrides, top speed) | `configs/mobility/parameters/<name>.yaml`: `hardware`, `gazebo`, `unity`, and `unity_effort`, `unity_lockstep` as `extra_params` ([README](../../configs/mobility/parameters/README.md)) | `mobility.launch.py parameters:=<name>` loads it, the same four nodes for every target |
| the calibration of the wheel sensors, and how it is measured | `configs/joints/mobility/calibration/` `sensors.yaml`, `filter.yaml` and `runs.yaml` | `wheel_joints` loads the first two; `rover calibrate sensors` and `rover calibrate filter` (`rover_joints`) read all three and write the first two, with comments kept |
| `require_health` and `health_timeout` of the wheel boards | `configs/joints/mobility/wheels.yaml` | `wheel_joints` |
| the exact topic and service names of the drive stack, and the `twist_mux` sources | `configs/mobility/names.yaml` and `configs/mobility/mux.yaml`, read through `ConfigFiles` | `interface_check` compares the names with the one list, `interfaces.yaml`. The placeholders of each drive node are in `configs/mobility/nodes/names.yaml` |
| adapter settings (rate, timeouts, duty) | the adapter's own file: `rover_fakes/config/mock_drive.yaml`, `rover_gazebo/config/gazebo_drive.yaml`, `rover_unity/config/unity_drive.yaml` | the drive adapters read them from YAML alone, `test_parameter_files.py` proves a missing one stops the node (mock, Gazebo, Unity, real) |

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

A node that takes changes while it runs gives each parameter a kind, live or restart, and checks every change before
it is set. The rule, the `LiveParameters` example and the generic package rule are in
[live-parameters.md](live-parameters.md).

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
