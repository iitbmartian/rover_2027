# Names

For files, folders, scripts, documents, packages, nodes, classes, functions, variables and branches.

## Choose a name

1. Say what the thing holds or does, in one plain sentence.
2. Search the repository for the word the team already uses for it, and take that word.
3. Look at the neighbours and follow their pattern.
4. Keep it short, with one subject. A thing that needs "and" in its name may be two things.
5. Read the whole path or call aloud: `rover_drive_control/estop_latch.py`. Each part adds information.

Names follow the team's domain words (`estop`, `wheel`, `gripper`, `codec`). Standard short forms (`fl`, `can`,
`pwm`, `imu`, `odom`) stay. Give a value's unit in its name or a comment. Other words are spelled out.

## Case and pattern

| Thing | Pattern | Home of the rule |
|---|---|---|
| package | `snake_case`, starting `rover_` | [layout.md](../../../../../../docs/structure/layout.md#one-package-or-several) |
| feature folder | the feature in the rover's words | [folders.md](../../../../../../docs/structure/folders.md#feature-folders) |
| Python module, function, variable | `snake_case`, constants `UPPER_CASE` | [PEP 8](https://peps.python.org/pep-0008/#naming-conventions) |
| class | `CapWords` | PEP 8 |
| node file and class | `<what_it_does>_node.py`, `<WhatItDoes>Node` | [layout.md](../../../../../../docs/structure/layout.md#files-in-a-package) |
| node, topic, parameter | `snake_case`, standard ROS names kept | [nodes.md](../../../../../../docs/structure/nodes.md#names) |
| message, service, action | `CamelCase` noun | [ros2:interfaces](../../../../ros2/skills/interfaces/references/types.md) |
| C++ file, C# file | `snake_case.cpp`, `ClassName.cs` | neighbours, [Google C++ guide](https://google.github.io/styleguide/cppguide.html#Naming) |
| configuration file | `<subject>.yaml`, or `config.yaml` for a package's only file | [parameters.md](../../../../../../docs/structure/parameters.md#files) |
| launch file | `<what_it_starts>.launch.py` | [code:structure](../../../../code/skills/structure/references/python.md) |
| script | the action or the node it runs: `derive_ratios.py` | neighbours |
| document | its subject: `parameters.md`; `README.md` for a folder's entry page | neighbours in `docs/` |
| skill and reference file | `lower-case-with-hyphens` | neighbours in `.claude/skills` |
| branch | the group branch you change | [CONTRIBUTING.md](../../../../../../CONTRIBUTING.md#make-a-change) |

## Red flags

Each of these asks for a second look.

| Red flag | Replace with |
|---|---|
| `utils`, `helper`, `common`, `misc`, `core` | the subject the code serves: `qos`, `estop`, `teleop` |
| `manager`, `handler`, `processor` | the job done: `latch`, `decoder`, `sender` |
| `new`, `final`, `v2`, `old` | the real difference (`fast`, `noisy`), or the plain name, with history in git |
| `enhanced`, `improved`, `advanced`, `smart`, `unified`, `comprehensive`, `simple` | what it does that its neighbour leaves out |
| stacked nouns: `wheel_speed_control_logic_system` | the two or three words a person would search for |
| grand or metaphorical: `orchestrator`, `brain`, `sentinel` | the literal job: `sequencer`, `planner`, `watchdog` |
| summary and report files: `IMPLEMENTATION_SUMMARY.md`, `NOTES_FINAL.md` | a page named for its subject; the account of a change goes in the PR |
| invented abbreviations: `mtr_tmp_mon` | the words: `motor_temperature` |
| words the folder already says: `estop/estop_utils_file.py` | the part: `estop/estop_latch.py` |

## Where an established name stands

- A framework or field term: `controller_manager`, `params`, `bringup`, `conftest.py`, `PID`, `golden` file.
- A team pattern its neighbours share: `<what>_node.py`, `<subject>_logic.hpp`, `estop/estop_node.py`.
- An existing team folder, package or installed name that others open by name.
- Vendored and generated files keep the names they arrive with.

## Examples

| Weak | Better | Reason |
|---|---|---|
| `motor_utils.py` | `duty_limits.py` | says which motor code it holds |
| `DataProcessor` | `EncoderCounts` | names the data a reader looks for |
| `SmartDriveManager` | `StaleFeedback` | states the job |
| `enhanced_estop_v2.py` | `estop_latch.py` | one e-stop file, history in git |
| `handle_data()` | `publish_wheel_feedback()` | verb and object |
| `self.u` | `effort_by_joint` | says what the values are and how they are keyed |
| `timeout` | `command_timeout_s` | which timeout, and its unit |
| `gt_pub.py` | `ground_truth_publisher.py` | words spelled out |
| `FINAL_CAN_NOTES.md` | `can_bus_wiring.md` | named for its subject |
| `rover_new_camera` | `rover_cameras` | stays true next year |

## New files and renames

Show the proposed names to the person in the plan or [skeleton](../../../../plan/skills/work/references/skeleton.md)
before creating the files.

Renaming an existing file is its own planned task, since imports, launch files and documents open it by name
([moving](../../../../code/skills/structure/references/moving.md)). Report a weak name you come across.
