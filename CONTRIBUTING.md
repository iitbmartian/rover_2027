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
colcon build --symlink-install --packages-up-to <package>
colcon test --packages-select <package> && colcon test-result --verbose
```

## Rules

- Keep a change inside one package where you can.
- A package depends on `rover_msgs`, `src/common` and packages of its own group, nothing else in `src/`.
  `dep_lint.py` checks this.
- Every package that publishes or subscribes has a `contract.yaml` next to its `package.xml` listing its
  topics, services and actions with their types. Use relative topic names and remap them in launch files.
- Messages are append-only inside a release. A breaking change is a new message name.
- Python code passes floats to float message fields (`0.0`, not `0`). The generated Python type accepts an integer
  and then aborts the process, or sends wrong values in a release build.
- Put logic in plain classes and keep nodes thin, so it can be tested without ROS or hardware. Pass dependencies in
  through the constructor.
- New logic comes with tests. Meshes and other large binaries go through Git LFS, anything else over 2 MB is
  rejected by CI. Rosbags are not committed.
- No credentials in the repository.

Changes to `src/interfaces/`, `docker/`, `deps/`, `.github/` and these root files affect everyone. Say so in the pull
request description.

## Adding a package

```bash
python3 .claude/tools/new_package.py <group> <name> --type python|cpp|interface
```

It creates the package with a passing test and, for non-interface packages, a `contract.yaml`.
