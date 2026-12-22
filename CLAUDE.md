# Working in this repository

ROS 2 Jazzy software for the IITB Mars Rover Team, on Ubuntu 24.04. Setup and layout are in
[README.md](README.md), the change process in [CONTRIBUTING.md](CONTRIBUTING.md), and the code rules in
[docs/structure](docs/structure/README.md).

## Start here

**Load `/repo:start` before creating or porting anything.** It sets the route: read the structure in `docs/`,
confirm every name from a file, ask the open questions, then plan.

## The loop

Work runs in this order. [loop.md](.claude/skills/repo/skills/start/references/loop.md) gives each step's gate, other
entries and the three round limit. A small fix and a question about the code skip steps 1 and 2.

1. Start: `repo:start`
2. Plan: `plan:work`, which the person approves
3. Build: `execute:build`
4. Verify: `execute:verify`
5. Review: `execute:review`
6. Record in docs: `write:content`
7. Commit and pull request, on request: `git:commit`, `git:pull-request`
8. Learn: `repo:learn`

## Essentials

| Topic | Rule |
|---|---|
| Entry point | `tools/rover setup` once, then `rover build`, `test`, `check`, `create`, `sim`, `can`; `tools\rover.cmd` on Windows. `rover help` lists all, `--dry-run` prints the commands ([tools](tools/README.md)). |
| Branches | Work on the branch of the group you change, as [CONTRIBUTING.md](CONTRIBUTING.md) lists them. Merge through a pull request with one approval and green checks. |
| Commits | Gitmoji and the imperative: `✨ Add ...`, `🐛 Fix ...`, `♻️ Refactor ...`, `📝 Update docs`. |
| Git requests | Commit and push only when the person asks. Each is its own request. |
| GitHub text | The person approves the exact text before it is posted. |
| Merge | A person merges, approves and closes. |
| Credit lines | Git and GitHub text is the person's own, free of AI co-author trailers, session links and "Generated with" lines. |
| Dependencies | A package depends on `src/interfaces`, `src/description`, `src/common`, `src/config`, `rover_drive_kinematics`, `rover_drive_joints`, `rover_drive_adapter_kit` and its own group. `src/bringup` and `src/tests` reach across groups. |
| Shared areas | Changes to `src/interfaces`, `src/description`, `src/common`, `src/config`, `configs`, `docker`, `deps`, `.github`, `tools` and root files affect everyone. Say so in the pull request. |
| Object-oriented | Everything is class based, with data in frozen dataclasses. Required entry functions are thin shells. C firmware uses a struct with its functions. |
| Names | Plain words from the team's domain: [naming](.claude/skills/write/skills/content/references/naming.md). |
| Nodes | Logic lives in plain classes, nodes stay thin, topic names are relative and listed in `contract.yaml`. |
| Messages | Defined in `rover_msgs`. A change to a message moves every user of it in the same change. Delete a message that nothing uses. |
| Float fields | Pass floats from Python (`0.0`). An integer can abort the process or send wrong values. |
| Tests | Test first. Tests, mocks and fakes live in `src/tests`; suites are `src/tests/<unit\|ros2\|sim>/<group>/<package>`, each file with one marker: `unit`, `ros`, `rostest` or `sim`. |
| Large files | Meshes and other large binaries go through Git LFS. Rosbags and credentials stay out of git. |
| Hardware | Tests use fakes, recorded bags or the simulator. A person flashes, powers and moves real hardware. |
| Rover computers | Change code and config on the laptop only, then `rover sync`: the NUC takes it, the Pi and Jetson take it from the NUC. A file changed on a rover computer is replaced at the next sync. With the NUC off: `rover sync <computer> --direct`. |

## Standing behaviours

- Load every matching skill before work, and follow it to the end.
- Delegate longer work to subagents and show their progress, as `execute:delegate` sets.
- Get the proper documentation before working on firmware, hardware or an unfamiliar library, assume nothing it
  leaves open, and add what was learned to the skills or `docs/`.
- Ask questions as chat polls.
- After making a change a person suggested, ask whether to update the skill, through `repo:learn`.

## Which skills a task needs

| Task | Load |
|---|---|
| New feature, node or package | `repo:start`, `plan:work`, `test:write`, `ros2:design`, `ros2:nodes`, `code:structure`, `code:principles`, `write:code-docs` |
| Message, service or action | `plan:work`, `ros2:interfaces` |
| Refactor or file move | `plan:work`, `code:characterize`, `code:structure`, `code:principles`, `write:code-docs` |
| Port of a package | `repo:start`, which orders the `port`, `code` and `bug` skills |
| Small fix | `test:write`, `code:principles`, `write:content`, `execute:verify` |
| Bug to find or fix | `bug:hunt`, `bug:fix`, `test:write` |
| Fault in a running system | `ros2:debug`, plus `ros2:stack` or `ros2:hardware` for that area |
| Tests | `test:write`, `execute:verify` |
| Bags or build trouble | `ros2:test` |
| CI failure, workflow or repository check | `repo:ci` |
| Board code | `firmware:structure`, `firmware:stm32-change` or `firmware:esp32-change`, with `firmware:stm32` or `firmware:esp32` |
| Test on real hardware | `field:session` |
| Unity | `sim:unity` |
| Documentation or comments | `write:content`, plus `write:code-docs` for code files |
| A failure, debug session or incident to record | `write:report`, plus `write:flowchart` for the sequence of events |
| Commit, pull request, issue or git trouble | the matching `git` skill |

## Skills

Run one with `/<category>:<name>` and the target, or describe the task. Start the session at the repository root and
trust the folder, so the categories load. Each category README summarises its skills, references and scripts.

| Category | Skill | Load it when |
|---|---|---|
| [repo](.claude/skills/repo/README.md) | [`repo:start`](.claude/skills/repo/skills/start/SKILL.md) | creating or porting anything |
| | [`repo:dependencies`](.claude/skills/repo/skills/dependencies/SKILL.md) | a package, tool or version is added or moved |
| | [`repo:learn`](.claude/skills/repo/skills/learn/SKILL.md) | a correction, suggestion or lesson should last |
| | [`repo:ci`](.claude/skills/repo/skills/ci/SKILL.md) | a CI run fails or skips, or a check changes |
| [plan](.claude/skills/plan/README.md) | [`plan:work`](.claude/skills/plan/skills/work/SKILL.md) | anything beyond a small fix, before code |
| [execute](.claude/skills/execute/README.md) | [`execute:build`](.claude/skills/execute/skills/build/SKILL.md) | a plan is approved |
| | [`execute:verify`](.claude/skills/execute/skills/verify/SKILL.md) | build, test or CI state matters |
| | [`execute:review`](.claude/skills/execute/skills/review/SKILL.md) | checks pass, before a pull request |
| | [`execute:delegate`](.claude/skills/execute/skills/delegate/SKILL.md) | work is long or parallel |
| [code](.claude/skills/code/README.md) | [`code:structure`](.claude/skills/code/skills/structure/SKILL.md) | a file or folder is created, moved, split or renamed |
| | [`code:principles`](.claude/skills/code/skills/principles/SKILL.md) | any code is written or changed |
| | [`code:characterize`](.claude/skills/code/skills/characterize/SKILL.md) | behaviour must survive a refactor or port |
| | [`code:design-review`](.claude/skills/code/skills/design-review/SKILL.md) | existing code is audited |
| [write](.claude/skills/write/README.md) | [`write:content`](.claude/skills/write/skills/content/SKILL.md) | writing prose or choosing a name |
| | [`write:code-docs`](.claude/skills/write/skills/code-docs/SKILL.md) | a code, launch, config or interface file changes |
| | [`write:report`](.claude/skills/write/skills/report/SKILL.md) | after a failure, debugging session, incident or decision |
| | [`write:flowchart`](.claude/skills/write/skills/flowchart/SKILL.md) | a flow, decision tree, node graph or state diagram helps |
| [test](.claude/skills/test/README.md) | [`test:write`](.claude/skills/test/skills/write/SKILL.md) | writing a test, or changing behaviour |
| [bug](.claude/skills/bug/README.md) | [`bug:hunt`](.claude/skills/bug/skills/hunt/SKILL.md) | looking for faults and edge cases |
| | [`bug:fix`](.claude/skills/bug/skills/fix/SKILL.md) | repairing a bug or failing test |
| [port](.claude/skills/port/README.md) | [`port:inventory`](.claude/skills/port/skills/inventory/SKILL.md) | reading an old package |
| | [`port:duplication-scan`](.claude/skills/port/skills/duplication-scan/SKILL.md) | code may exist twice |
| | [`port:package`](.claude/skills/port/skills/package/SKILL.md) | writing an approved port |
| | [`port:verify`](.claude/skills/port/skills/verify/SKILL.md) | signing off a port |
| [ros2](.claude/skills/ros2/README.md) | [`ros2:design`](.claude/skills/ros2/skills/design/SKILL.md) | designing a node or interface |
| | [`ros2:nodes`](.claude/skills/ros2/skills/nodes/SKILL.md) | writing a node or launch file |
| | [`ros2:interfaces`](.claude/skills/ros2/skills/interfaces/SKILL.md) | a `.msg`, `.srv` or `.action` changes |
| | [`ros2:test`](.claude/skills/ros2/skills/test/SKILL.md) | recording bags, building, reading results |
| | [`ros2:debug`](.claude/skills/ros2/skills/debug/SKILL.md) | a running system misbehaves |
| | [`ros2:stack`](.claude/skills/ros2/skills/stack/SKILL.md) | TF, URDF, control, Gazebo, Nav2 or SLAM |
| | [`ros2:hardware`](.claude/skills/ros2/skills/hardware/SKILL.md) | code opens a device or talks to a board |
| [firmware](.claude/skills/firmware/README.md) | [`firmware:structure`](.claude/skills/firmware/skills/structure/SKILL.md) | board code is written or moved |
| | [`firmware:review`](.claude/skills/firmware/skills/review/SKILL.md) | board code is checked for faults |
| | [`firmware:can-protocol`](.claude/skills/firmware/skills/can-protocol/SKILL.md) | a CAN id or frame changes or reads wrong |
| | [`firmware:stm32-change`](.claude/skills/firmware/skills/stm32-change/SKILL.md) | changing code under `firmware/stm32` |
| | [`firmware:esp32-change`](.claude/skills/firmware/skills/esp32-change/SKILL.md) | changing code under `firmware/esp32` |
| | [`firmware:stm32`](.claude/skills/firmware/skills/stm32/SKILL.md) | STM32 chip and HAL questions |
| | [`firmware:esp32`](.claude/skills/firmware/skills/esp32/SKILL.md) | ESP32 chip and Arduino core questions |
| [sim](.claude/skills/sim/README.md) | [`sim:unity`](.claude/skills/sim/skills/unity/SKILL.md) | working on the Unity project |
| [field](.claude/skills/field/README.md) | [`field:session`](.claude/skills/field/skills/session/SKILL.md) | before and after a bench or field test |
| [git](.claude/skills/git/README.md) | [`git:commit`](.claude/skills/git/skills/commit/SKILL.md) | committing or wording a commit |
| | [`git:pull-request`](.claude/skills/git/skills/pull-request/SKILL.md) | pushing, opening or checking a pull request |
| | [`git:review`](.claude/skills/git/skills/review/SKILL.md) | reviewing a pull request or answering comments |
| | [`git:issue`](.claude/skills/git/skills/issue/SKILL.md) | filing or triaging issues |
| | [`git:hygiene`](.claude/skills/git/skills/hygiene/SKILL.md) | repairing git state |
| | [`git:commands`](.claude/skills/git/skills/commands/SKILL.md) | any other git command |

## Where knowledge lives

| What | Where | In git |
|---|---|---|
| General rules and procedures | `.claude/skills/<category>/skills/<name>/` | yes |
| Documentation and designs | `docs/` and package READMEs | yes |
| Port plans | `docs/porting/` | yes |
| Other work plans | `docs/plans/`, opened when the person asks for a plan | no |
| Local tracker of the repository reorganisation | `.claude/plan/todo.md` | no |

## Map of docs

| Page | Holds |
|---|---|
| [structure](docs/structure/README.md) | which code rule page answers which question |
| [layout](docs/structure/layout.md) | groups, packages and the files in a package |
| [folders](docs/structure/folders.md) | feature folders, size signals and naming |
| [nodes](docs/structure/nodes.md) | node split, interfaces, names, QoS, time and launch |
| [parameters](docs/structure/parameters.md) | where values live and how they are declared |
| [targets](docs/structure/targets.md) | mock, Gazebo, Unity and real rover differences |
| [mobility](docs/structure/mobility.md) | the drive: node graph, topics between controls and joints, launch files, what stops a motor |
| [mobility layers](docs/structure/mobility-layers.md) | the packages of each layer, the simulators, where each value lives |
| [verification](docs/verification/README.md) | check rungs, where they run and what stays unverified |
| [CAN](docs/can/README.md) | bus architecture and the files that must match firmware |
| [hardware](docs/hardware/README.md) | computers, boards, buses, sensors and actuators, with sources |
| [boards](docs/hardware/boards.md) | each board class: peripherals, motors, frames, who owns what, adding a board |
| [board firmware](docs/hardware/board-firmware.md) | rules the firmware follows, checks before a rover test, open questions |
| [field](docs/field/README.md) | bench and field test records, and where the rover's facts are |
| [porting](docs/porting/README.md) | porting phases and the plan template |
| [autonomy port](docs/porting/autonomy.md) | plan for EKF, SLAM and Nav2 |
| [Gazebo port](docs/porting/rover_gazebo.md) | plan for the Gazebo simulation |
| [mobility port](docs/porting/rover_drive_control.md) | plan for the drive stack |
| [Unity port](docs/porting/rover_unity.md) | plan for the ROS side of the Unity simulation |

## Checks before reporting a task done

Run from the repository root. Script findings are leads for a person to judge. On Windows, see
[commands on Windows](.claude/skills/repo/skills/start/references/windows.md).

| Check | Command | Run it after |
|---|---|---|
| Wording | `python3 .claude/skills/write/skills/content/scripts/prose_check.py` | any text change |
| File and folder shape | `python3 .claude/skills/code/skills/structure/scripts/shape_check.py` | any code or file change |
| Copied code | `python3 .claude/skills/code/skills/principles/scripts/find_duplicates.py <folder> ...` | any code change |
| Style, ruff and repository rules | `rover test lint` | every change |
| Tests | `rover test unit <package>`, `rover test ros2 <package>` | every code change |
| Coverage | `rover test coverage <package>` | changed Python |
| Simulator | `rover test sim --report` | a [significant change](.claude/skills/git/skills/pull-request/SKILL.md#simulator), before its commit |
| Test report | write `docs/test-reports/YYYY-MM-DD-<topic>.md` | local tests of a [big change](.claude/skills/git/skills/pull-request/SKILL.md#test-report) |

## Keeping this index current

A new category needs `.claude/skills/<category>/.claude-plugin/plugin.json`. The change that adds, moves or removes
a skill, reference or script also updates its row here and its category README.
