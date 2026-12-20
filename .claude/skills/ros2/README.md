# ros2 skills

Designing, writing, testing and debugging ROS 2 Jazzy nodes, interfaces and the stacks around them.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [ros2:design](#ros2design) | [SKILL.md](skills/design/SKILL.md) |
| [ros2:nodes](#ros2nodes) | [SKILL.md](skills/nodes/SKILL.md) |
| [ros2:interfaces](#ros2interfaces) | [SKILL.md](skills/interfaces/SKILL.md) |
| [ros2:test](#ros2test) | [SKILL.md](skills/test/SKILL.md) |
| [ros2:debug](#ros2debug) | [SKILL.md](skills/debug/SKILL.md) |
| [ros2:stack](#ros2stack) | [SKILL.md](skills/stack/SKILL.md) |
| [ros2:hardware](#ros2hardware) | [SKILL.md](skills/hardware/SKILL.md) |

## ros2:design

Designs nodes and interfaces from how they are used, adding ROS content to the `plan:work` steps.

**When:** A new node or feature, or a question such as "topic or service?".

**Steps**

1. Read the contracts and launch files.
2. Poll the usage round and the language of each new node.
3. Choose topic, service, action or parameter, node split, QoS and executor.
4. Extend the skeleton with rates, owners and behaviour on silence.

**The person:** Answers the usage polls, picks each node's language and approves the skeleton.

**Outputs:** A skeleton with classes, interfaces, QoS and safe states.

| File | Open it |
|---|---|
| [usage-polls.md](skills/design/references/usage-polls.md) | before asking how the feature is used |
| [decisions.md](skills/design/references/decisions.md) | for edge cases between topic, service, action, parameter, lifecycle and QoS |
| [patterns.md](skills/design/references/patterns.md) | when splitting into nodes: mux, watchdog, adapter, manager |
| [debuggable-hardware.md](skills/design/references/debuggable-hardware.md) | when the node talks to a bus or device: diagnostics, stats, dump, loggers, trace |

## ros2:nodes

Writes Python or C++ nodes and launch files, each as a class.

**When:** Creating or changing a node, or moving logic out of one.

**Steps**

1. Design first with `ros2:design` inside `plan:work`.
2. Put the node and its plain modules in a feature folder.
3. Keep callbacks to convert, call and publish.
4. Command the safe state on silence and on exit.
5. Check shutdown, QoS, YAML keys and shape.

**The person:** Confirms the language during design.

**Outputs:** A thin node, logic with `unit` tests, launch and parameter files.

| File | Open it |
|---|---|
| [python-node.md](skills/nodes/references/python-node.md) | for a Python node, its settings or an action server |
| [cpp-node.md](skills/nodes/references/cpp-node.md) | for a C++ node, logic library and CMake |
| [launch.md](skills/nodes/references/launch.md) | for launch files |
| [parameters.md](skills/nodes/references/parameters.md) | for parameters and YAML |
| [lifecycle-composition.md](skills/nodes/references/lifecycle-composition.md) | for lifecycle nodes and containers |
| [qos.md](skills/nodes/references/qos.md) | when choosing or matching QoS |
| [executors.md](skills/nodes/references/executors.md) | for callback groups and calls made from callbacks |

## ros2:interfaces

Creates and changes messages, services and actions in `rover_msgs`: a changed message moves every user with it, and an unused one is deleted.

**When:** Any new or changed `.msg`, `.srv` or `.action`.

**Steps**

1. Look for a standard type first.
2. Find publishers and readers, and draft the file text.
3. Get approval, add the file, then lint, build and test.
4. Update every user, its `contract.yaml` and the test that pins the fields.

**The person:** Approves the definitions before they are written.

**Outputs:** The interface file, updated users and a pinning test, with `src/interfaces` named in the pull request.

| File | Open it |
|---|---|
| [types.md](skills/interfaces/references/types.md) | for field syntax, arrays, constants and naming |
| [lint_msgs.py](skills/interfaces/scripts/lint_msgs.py) | after editing an interface file |

## ros2:test

Runs ROS 2 tests, records bags and builds with colcon. Writing tests is [test:write](../test/README.md).

**When:** Recording or replaying data, reading test results, or a build that misbehaves.

**Steps**

1. Build the packages and run their stage with `rover`.
2. Read the counts from `rover` or `colcon test-result`.
3. For data, record named topics, then replay them with command topics left out.

**The person:** Operates any real hardware.

**Outputs:** Results, bags and a report of the layers run and unrun.

| File | Open it |
|---|---|
| [colcon.md](skills/test/references/colcon.md) | for package selection, build options, result files and stale builds |
| [rosbag.md](skills/test/references/rosbag.md) | to record, replay or feed a bag into a test |

## ros2:debug

Finds the cause of a fault in a running ROS 2 system.

**When:** Silent topics, a missing node, ignored parameters, a launch failure, TF or time errors, or a crash.

**Steps**

1. Write the symptom in one line and get the first error.
2. Save the graph and compare it with the contract and launch file.
3. Follow the symptom table.
4. Prove one hypothesis at a time, read-only first.

**The person:** Approves the exact command before anything that can move the rover, and operates hardware.

**Outputs:** Symptom, cause, proof and a proposed fix.

| File | Open it |
|---|---|
| [no-data.md](skills/debug/references/no-data.md) | for a silent topic, service or node |
| [network.md](skills/debug/references/network.md) | when it works on one machine only |
| [start-crash.md](skills/debug/references/start-crash.md) | for start failures, ignored parameters and crashes |
| [timing.md](skills/debug/references/timing.md) | for deadlocks, sim time, rates and transforms |
| [cli.md](skills/debug/references/cli.md) | to look up a command and whether it changes the system |
| [graph_snapshot.sh](skills/debug/scripts/graph_snapshot.sh) | first, to save nodes, topics, QoS, parameters and the doctor report |

## ros2:stack

Covers TF, URDF, xacro, ros2_control, Gazebo, Nav2, SLAM and robot_localization.

**When:** Transforms, the robot model, controllers, simulation, navigation or mapping.

**Steps**

1. Read the one or two matching references.
2. Take frame, topic and controller names from the project's files.
3. Keep one publisher per transform.
4. For a fault, check clock, TF, sensors, estimate, then planner.

**The person:** Powers and moves real hardware; changes are proven in simulation or with mock hardware first.

**Outputs:** A change or answer whose commands were run or are marked unverified.

| File | Open it |
|---|---|
| [frames-tf.md](skills/stack/references/frames-tf.md) | for frames and lookup errors |
| [urdf-xacro.md](skills/stack/references/urdf-xacro.md) | for the robot model, inertia and macros |
| [ros2-control.md](skills/stack/references/ros2-control.md) | for controllers and hardware components |
| [gazebo.md](skills/stack/references/gazebo.md) | for worlds, spawning, the bridge and sim time |
| [nav2.md](skills/stack/references/nav2.md) | for navigation servers, costmaps and failing goals |
| [slam-localization.md](skills/stack/references/slam-localization.md) | for RTAB-Map, slam_toolbox, EKF and GPS |

## ros2:hardware

Connects ROS 2 to devices: SocketCAN, serial, drivers with fakes, reconnect and timeouts.

**When:** Code that opens a device or talks to a board.

**Steps**

1. State the protocol, command timeout and safe state.
2. Put framing and scaling in one pure codec node per board class, and physics and safety in the control package.
3. Build a fake and test silence, bad data and disconnect.
4. Hand over the bring-up order.

**The person:** Performs every bring-up step on real hardware, with the power stop in reach.

**Outputs:** A driver with a fake and tests, and a list of unverified hardware steps.

| File | Open it |
|---|---|
| [socketcan.md](skills/hardware/references/socketcan.md) | for CAN interfaces, `vcan`, can-utils and bus errors |
| [drivers.md](skills/hardware/references/drivers.md) | for driver structure, reconnect, safe state and diagnostics |
