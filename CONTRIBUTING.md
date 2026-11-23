# Contributing

Everyone works on a branch and merges into `main` through a pull request. Nobody pushes to `main`.

## Branches and commits

- Branch name: `<name>/<package>-<short-description>`, for example `sohan/rover_slam-rtabmap-bringup`.
- Fetch and rebase on `origin/main` at the start of every session and before you open a PR.
- Use `git push --force-with-lease` after a rebase, never plain `--force`.
- Keep commits small, with a clear message that says why.

## Before you open a PR

```bash
pre-commit run --all-files
python3 tools/dep_lint.py && python3 tools/contract_check.py
colcon build --symlink-install --packages-up-to <your_package>
colcon test --packages-select <your_package> && colcon test-result --verbose
```

## Rules

1. **Stay inside your package.** A PR that edits several unrelated packages is hard to review and
   to revert. Split it.
2. **Dependency direction.** Subsystem packages depend only on `rover_msgs` and `src/common`.
   `tools/dep_lint.py` enforces this.
3. **Topics go in the contract.** New or changed topics are described in
   `contract/<package>.yaml`, and `tools/contract_check.py` must pass.
4. **Messages are append-only inside a release.** A breaking change means a new message name, a
   deprecation period and a changelog fragment. The `rover_msgs` owner reviews it.
5. **Tests with the code.** New logic comes with a test. Keep logic in plain Python or C++ libraries
   and keep nodes thin, so tests need no ROS and no hardware.
6. **No secrets, no large binaries.** Meshes and similar assets use Git LFS. Everything else over
   2 MB is rejected by CI. Rosbags go to cloud storage.
7. **Changelog fragment.** Add `changes/<pr-number>.<type>.md` with one line for user-visible changes.

## Adding a package

```bash
python3 tools/new_package.py <group> <name> --type python|cpp|interface
```

The template gives you `package.xml`, setup, a README with scope and owner, a passing test, a launch
file and a contract file, so CI is green from the first commit.

## Shared areas

These affect everyone, so say so in the PR description and announce the merge in the team channel:
`src/interfaces/`, `docker/`, `deps/`, `.github/`, root `README.md` and `CONTRIBUTING.md`.

## Pull requests

- Open against `main`, at least one approval, owners from `CODEOWNERS` review their paths.
- Describe what changed and what you tested it against: unit tests, simulator, replayed bag or
  hardware.
- Rebase on the latest `main` before asking for the merge. `main` uses a merge queue.
