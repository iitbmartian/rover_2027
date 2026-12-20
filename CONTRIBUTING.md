# Contributing

Run `tools/rover setup` once. The [rover command](tools/README.md) lists the commands.

## Make a change

1. Work on the branch of the group you change: `simulation`, `autonomy`, `controls`, `hardware`, `interfaces`, `config`,
   `common`, `description`, `station` or `bringup`. Start it from an up to date `main`. Nothing goes straight to `main`.
2. Keep the change inside one package where you can.
3. `rover check` and `rover test <package>`.
4. Commit with a gitmoji and the imperative: `✨ Add ...`, `🐛 Fix ...`, `✅ Add tests ...`, `♻️ Refactor ...`,
   `📝 Update docs`, `🔧 Change config`, `🔥 Remove ...`.
5. Rebase on `origin/main`, push, open a pull request. It needs one approval and green checks.

Changes to `src/interfaces/`, `src/description/`, `src/common/`, `src/config/`, `configs/`, `docker/`, `deps/`,
`.github/`, `tools/` and the root files affect everyone. Say so in the pull request.

## I want to

| Task | Do |
|---|---|
| add a package | `rover create <group> <name> --type python\|library\|cpp\|interface`, see [layout](docs/structure/layout.md) |
| add a node | [nodes](docs/structure/nodes.md): logic in a plain module, a thin `*_node.py`, an entry in `contract.yaml` |
| add or change a parameter | [parameters](docs/structure/parameters.md) |
| add a message | in `src/interfaces/rover_msgs`. A message in use only gains fields; a breaking change is a new message name, and the old one is deleted |
| add a test | in `src/tests/<layer>/<group>/<package>/`, see [Tests](#tests) |
| bring in existing code | [porting](docs/porting/README.md): analysis, an approved plan, then the code |

## Rules

- A package depends on `src/interfaces`, `src/description`, `src/common`, `src/config`, `rover_drive_kinematics`,
  `rover_drive_joints`, `rover_drive_adapter_kit` and packages of its own group, nothing else in `src/`.
- Every package that publishes or subscribes has a `contract.yaml` listing its topics, services and actions.
  Topic names are relative, launch files remap them.
- Logic sits in plain classes, nodes are thin, dependencies come in through the constructor.
- Python code passes floats to float message fields (`0.0`, not `0`). The generated type accepts an integer and
  then aborts the process, or sends wrong values in a release build.
- Meshes and other large binaries go through Git LFS, anything else over 2 MB is rejected. Rosbags are not
  committed. No credentials.

## Tests

All tests live in `src/tests`. Those of `src/<group>/<package>` are in `src/tests/<layer>/<group>/<package>/`, and
every test file carries a layer marker. [src/tests/README.md](src/tests/README.md) lists every command. Helpers:
[rover_test_utils](src/tests/support/rover_test_utils/README.md).

| Folder | Marker | What it needs |
|---|---|---|
| `unit` | `unit` | Python or C++ alone |
| `ros2` | `ros` | nodes with fake neighbours |
| `ros2` | `rostest` | real processes |
| `sim` | `sim` | Gazebo, runs only with `rover test --layer sim` |

A package needs:

| It has | It needs |
|---|---|
| anything | a test, and a `test_depend` line in `src/tests/support/rover_tests/package.xml` |
| `contract.yaml` | a test that calls `contract_problems` |
| a launch file | a test that names the file |
| a parameter file | a test that names the file, and one that calls `unknown_parameters` |
| a subscribed topic that comes from outside the contracts | `source:` or `gap:` on the contract entry |
| a suite with a `CMakeLists.txt` (C++ gtests) | a `COLCON_IGNORE` next to it, `rover create <group> <name> --type cpp` writes it |

An exception is listed in `src/tests/tools/lint/test_check_allow.yaml` or `dep_lint_allow.yaml` with the reason.
For a change in how the rover moves or is wired, run the simulator tests and attach their report to the pull
request.

## My checks failed

CI (`.github/workflows/ci.yml`) runs on pull requests, on `main` and weekly: `1 lint` first, then `2 unit`,
`3 ros2` and `3 firmware` side by side, and `gate`. A pull request covers the packages it touches, those that
depend on them and the suites that read them; `3 firmware` covers the boards the change reaches. A change to text
or skills alone runs lint. Results and logs are attached to each run. [docs/ci](docs/ci/README.md) shows the job graph, and
[docs/ci/failures.md](docs/ci/failures.md) leads from a red job to its cause.

| Job or step | Run this | Usual cause |
|---|---|---|
| `1 lint` | `rover check` | style, or a repository rule; a rule message ends with a `fix:` line |
| Install dependencies | `rover setup` | a dependency missing from a `package.xml` |
| Build packages | `rover build` | build error |
| Test Python units, Test nodes | `rover test --layer unit <package>` (or `ros`) | the table above the log names the package |
| Test launch files | `rover test --layer rostest <package>` | same |
| Test C++ units | `rover test <package>` | the gtest name in the log |
| `gate`, Check coverage | see [src/tests/README.md](src/tests/README.md#commands) | changed lines that miss a test |
| CAN bus tests | `sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0` | the machine needs `vcan0` |
