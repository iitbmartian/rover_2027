# Contributing

Run `./rover setup` once. The [README](README.md) has the commands.

## Make a change

1. Work on the branch of the group you change: `simulation`, `autonomy`, `controls`, `hardware`, `interfaces` or
   `bringup`. Start it from an up to date `main`. Nothing goes straight to `main`.
2. Keep the change inside one package where you can.
3. `./rover check` and `./rover test <package>`.
4. Commit with a gitmoji and the imperative: `✨ Add ...`, `🐛 Fix ...`, `✅ Add tests ...`, `♻️ Refactor ...`,
   `📝 Update docs`, `🔧 Change config`, `🔥 Remove ...`.
5. Rebase on `origin/main`, push, open a pull request. It needs one approval and green checks.

Changes to `src/interfaces/`, `docker/`, `deps/`, `.github/`, `rover` and the root files affect everyone. Say so
in the pull request.

## I want to

| Task | Do |
|---|---|
| add a package | `./rover new <group> <name> --type python\|library\|cpp\|interface`, see [layout](docs/structure/layout.md) |
| add a localisation package | `./rover new localisation <name>`, see [localisation](src/autonomy/rover_localisation/LOCALISATION.md) |
| add a node | [nodes](docs/structure/nodes.md): logic in a plain module, a thin `*_node.py`, an entry in `contract.yaml` |
| add or change a parameter | [parameters](docs/structure/parameters.md) |
| add a message | in `src/interfaces/rover_msgs`, append only: a breaking change is a new message name |
| add a test | in `src/tests/<group>/<package>/`, see [Tests](#tests) |
| bring in existing code | [porting](docs/porting/README.md): analysis, an approved plan, then the code |

## Rules

- A package depends on the base packages in `src/interfaces` and on packages of its own group, nothing else in
  `src/`.
- Every package that publishes or subscribes has a `contract.yaml` listing its topics, services and actions.
  Topic names are relative, launch files remap them.
- Logic sits in plain classes, nodes are thin, dependencies come in through the constructor.
- Python code passes floats to float message fields (`0.0`, not `0`). The generated type accepts an integer and
  then aborts the process, or sends wrong values in a release build.
- Meshes and other large binaries go through Git LFS, anything else over 2 MB is rejected. Rosbags are not
  committed. No credentials.

## Tests

All tests live in `src/tests`. Those of `src/<group>/<package>` are in `src/tests/<group>/<package>/`, and every
test file carries a layer marker. Helpers: [rover_test_utils](src/tests/rover_test_utils/README.md).

The packages in `src/autonomy/rover_localisation` sit one folder deeper and keep their tests in
`src/tests/autonomy/<package>/`. Their simulator and performance tests are the exception: those compare the
filters and are in `src/autonomy/rover_localisation/localisation_testing/sim/`. `./rover check` enforces it.

| Layer | Marker | What it needs |
|---|---|---|
| unit | `unit` | no running ROS |
| ROS | `ros` | nodes with fake neighbours |
| launch | `rostest` | real processes |
| simulation | `sim` | Gazebo, runs only with `./rover test --layer sim` |

A package needs:

| It has | It needs |
|---|---|
| anything | a test, and a `test_depend` line in `rover_tests/package.xml` |
| `contract.yaml` | a test that calls `contract_problems` |
| `launch/*.launch.py` | a launch test (`generate_test_description`) |
| a parameter file | a test that calls `unknown_parameters` |
| a suite with a `CMakeLists.txt` (C++ gtests) | a `COLCON_IGNORE` next to it, `./rover new --type cpp` writes it |

An exception is listed in `.claude/tools/test_check_allow.yaml` with the reason.

## My checks failed

CI (`.github/workflows/ci.yml`) runs on pull requests, on `main` and nightly. A pull request covers the packages
it touches and those that depend on them. Results and logs are attached to each run.

| Job or step | Run this | Usual cause |
|---|---|---|
| `lint` | `./rover check` | style. Most of it is fixed for you, add the files again |
| `rules` | `./rover check` | the message ends with a `fix:` line |
| `test`, Setup | `./rover setup` | a dependency missing from a `package.xml` |
| `test`, Build | `./rover build` | build error |
| `test`, a layer | `./rover test --layer unit <package>` (or `ros`, `rostest`) | the table above the log names the package |
| `test`, C++ gtests | `./rover test <package>` runs the pytest layers and the package's gtests | the gtest name in the log |
| CAN bus tests skipped | `sudo ip link add vcan0 type vcan && sudo ip link set up vcan0`, then `BUS_TESTS_REQUIRED=1 ./rover test rover_can` | no `vcan0` on the machine; with `BUS_TESTS_REQUIRED=1` a missing bus fails the test |
