# Contributing

Work on a branch and open a pull request against `main`. Nobody pushes to `main` directly. A pull request needs
one approval and green checks.

## Branches and commits

- Branch name: `<name>/<package>-<short-description>`, for example `sohan/rover_slam-rtabmap-bringup`.
- Rebase on `origin/main` before you start and before you open the pull request. After a rebase push with
  `--force-with-lease`.
- Commit subjects start with a gitmoji and use the imperative: `✨ Add rover_nav2 package`, `🐛 Fix ...`, `✅ Add tests ...`,
  `♻️ Refactor ...`, `📝 Update docs`, `🔧 Change config`, `🔥 Remove ...`.

## Before opening a pull request

```bash
pre-commit run --all-files
python3 .claude/tools/dep_lint.py && python3 .claude/tools/contract_check.py
python3 .claude/tools/test_check.py
colcon build --symlink-install --packages-up-to <package>
python3 .claude/tools/run_layer.py unit --packages <package>    # then ros, then rostest
colcon test --packages-select <package> && colcon test-result --verbose
```

## Rules

- Keep a change inside one package where you can.
- A package depends on the base packages in `src/interfaces` (`rover_msgs`, `rover_frames`) and on
  packages of its own group, nothing else in `src/`.
  `dep_lint.py` checks this.
- Every package that publishes or subscribes has a `contract.yaml` next to its `package.xml` listing its
  topics, services and actions with their types. Use relative topic names and remap them in launch files.
- Messages are append-only inside a release. A breaking change is a new message name.
- Python code passes floats to float message fields (`0.0`, not `0`). The generated Python type accepts an integer
  and then aborts the process, or sends wrong values in a release build.
- Put logic in plain classes and keep nodes thin, so it can be tested without ROS or hardware. Pass dependencies in
  through the constructor.
- New logic comes with tests, see Tests below. Meshes and other large binaries go through Git LFS, anything else over 2 MB is
  rejected by CI. Rosbags are not committed.
- No credentials in the repository.

Changes to `src/interfaces/`, `docker/`, `deps/`, `.github/` and these root files affect everyone. Say so in the pull
request description.

## Porting a package

Existing code comes in through an analysis, a plan that is approved before any code is written, then the
implementation. See [docs/porting](docs/porting/README.md).

## Adding a package

```bash
python3 .claude/tools/new_package.py <group> <name> --type python|library|cpp|interface
```

It creates the package with passing tests and, for `python`, a `contract.yaml`.

## Checks on GitHub

Every pull request and every push to `main` runs `.github/workflows/ci.yml`:

| Job | What it runs |
|---|---|
| `lint` | pre-commit: ruff, format, yaml and xml, gitleaks, large files |
| `rules` | `dep_lint`, `contract_check`, `test_check`, LFS pointers, file size |
| `test` | build, then the layers in order: unit, ROS, launch, then `colcon test`. A failed layer stops the rest. |

A pull request builds and tests only the packages it touches and the packages that depend on them. Pushes to
`main` and the nightly run (20:00 UTC) cover everything. Test results and logs are attached to each run.

## Tests

All tests live in `src/tests`, none inside a package. The tests of `<package>` are in
`src/tests/<group>/<package>/`, and every test file carries a layer marker (`unit`, `ros`, `rostest`,
`sim`). The `sim` tests start Gazebo and run only with `python3 .claude/tools/run_layer.py sim`.
The helpers they share are in `src/tests/rover_test_utils`, see its README.

`python3 .claude/tools/test_check.py` fails when a package lacks what its contents call for:

| The package has | It needs |
|---|---|
| anything | a suite folder with at least one test, and a `test_depend` line in `rover_tests/package.xml` |
| `contract.yaml` | a test that calls `contract_problems` |
| `launch/*.launch.py` | a launch test (`generate_test_description`) |
| a parameter file | a test that calls `unknown_parameters` |

A package that cannot follow a rule is listed in `.claude/tools/test_check_allow.yaml` with the reason.
