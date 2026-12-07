# CI

What the checks on a pull request do, how to run them yourself and how to add one. The workflow is
[ci.yml](../../.github/workflows/ci.yml). Commands run from the repository root on Ubuntu 24.04 with ROS 2 Jazzy,
after `./rover build` for tests. On Windows, `rover.cmd` runs them in a container
([cli/README.md](../../cli/README.md)).

## Pipeline

```text
ci
├─ 0 scope        selects packages and boards
├─ 1 lint         files, Python, C++, shell, workflows, repository rules
│   ├─ 2 unit         tool tests, Python and C++ units      (skipped: no package selected)
│   ├─ 3 ros2         nodes, launch files, dependencies     (skipped: no package selected)
│   └─ 3 firmware     boards against their ROS drivers      (skipped: no board selected)
└─ gate           every needed stage passed, then coverage  (always runs)

docker            builds docker/Dockerfile.ci for amd64 and arm64
```

`docker` ([docker.yml](../../.github/workflows/docker.yml)) runs when `docker/` or `deps/` change, and on a pull
request that changes the workflow itself. A push to `main` publishes `ghcr.io/<repository>/ci:jazzy`. The test jobs
of `ci` use `ros:jazzy-ros-base`.

A new push cancels the older run of the same branch. Runs on `main` finish.

## Stages

| Job | Checks | Run it locally | Fails when |
|---|---|---|---|
| `0 scope` | what the change reaches | `python3 src/tests/tools/run/affected.py origin/main` | the script errors |
| `1 lint` | pre-commit hooks: whitespace, YAML, XML, merge markers, large files, line endings, secrets, ruff | `./rover check` | a hook reports or rewrites a file |
| `1 lint` | repository rules | `./rover check --rules` | a rule prints a problem and a `fix:` line |
| `1 lint` | report-only linters | `bash src/tests/tools/lint/report_lint.sh <kind>` | [report only](#report-only-today) |
| `2 unit` | the rules and runners | `python3 -m pytest src/tests/tools/tests` | a test fails |
| `2 unit` | Python and C++ units | `./rover test unit [package ...]` | a test fails, or a package or target runs none |
| `3 ros2` | `package.xml` dependencies resolve | `rosdep check --from-paths src --ignore-src --rosdistro jazzy` | a dependency is missing |
| `3 ros2` | node and launch tests | `./rover test ros2 [package ...]` | as for units |
| `3 ros2` | each launched system against its `expectations.yaml` ([system checks](../../src/tests/README.md#system-checks)) | `python3 src/tests/tools/run/run_layer.py system` | a node, link, rate, frame or stop differs |
| `3 ros2` | the firmware test framework, when `rover_can` is selected | see [Firmware tests](#firmware-tests) | a sample board test fails |
| `3 firmware` | each selected board | `python3 src/tests/tools/run/board_runner.py test --boards "<name>"` | a test fails or is skipped for a missing tool or bus |
| `gate` | stage results and coverage | `./rover test coverage [package ...]` | a needed stage failed, was cancelled or was skipped, or coverage drops |

`2 unit`, `3 ros2` and `3 firmware` create `vcan0` and set `BUS_TESTS_REQUIRED=1`, so a CAN test without the bus
fails. To create the bus on Ubuntu:

```bash
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
```

## Repository rules

The list is `check.rules` in [cli/config.yaml](../../cli/config.yaml). Scripts are in
[src/tests/tools/lint](../../src/tests/tools/lint).

| Rule | Requires | Exceptions |
|---|---|---|
| `dep_lint` | imports, includes, `find_package` and launch package names are in `package.xml`; group layering | `dep_lint_allow.yaml` |
| `contract_check` | each `contract.yaml` names its folder, has a status, and gives relative names with types | |
| `wiring_check` | one type per topic, service or action; each subscribed topic is published or marked | `source:` or `gap:` on the entry |
| `message_check` | `rover_msgs` only grows against `origin/main`: nothing removed, renamed, retyped or reordered | |
| `test_check` | the tests each package calls for, markers that match folders, the files of each firmware board | `test_check_allow.yaml` |
| `check_lfs_pointers` | LFS files are downloaded | |
| `check_file_size` | files over 2 MB are in LFS | |

`wiring_check` compares the contracts of all packages. `3 ros2` also watches the live node graph of each launch
test: type and QoS mismatches appear as warnings.

## What runs for which change

| Changed | `2 unit`, `3 ros2` | `3 firmware` |
|---|---|---|
| `docs/`, any `*.md`, `.claude/skills/`, issue templates | skipped | skipped |
| `src/<group>/<package>` | the package, its dependents, the suites that read them | boards that name the changed file or folder |
| `rover_can` | as above | every board |
| `src/tests/<layer>/<group>/<package>` | that suite and the suites that read the package | skipped |
| `src/tests/ros2/system/<name>` | as the suite of `rover_bringup` | skipped |
| `firmware/<chip>/<board>`, `src/tests/ros2/firmware/<board>` | skipped | that board |
| shared files directly under `firmware/` or `firmware/<chip>/` | skipped | every board |
| root files, `.github`, `cli`, `docker`, `deps`, `tools`, shared test code, unknown paths | all | all |

A system suite runs when a package in its `expectations.yaml` is selected.
`1 lint` always covers the whole repository. Everything runs on:

| Trigger | When |
|---|---|
| push to `main` | each merge |
| schedule | Monday 01:30 IST |
| manual | Actions, `ci`, Run workflow |

## Coverage

`gate` merges the Python coverage of `2 unit` and `3 ros2`, child processes included. It counts code under `src/`
apart from tests, third-party code, `setup.py` and `tools/` folders.

| Check | Limit |
|---|---|
| changed Python statements of a pull request | at least 90% ran |
| each compared package | within 0.5 points of its number on `main` |

Each run on `main` stores its numbers as the artifact `coverage-baseline` for 90 days. While no stored result
exists, the package numbers are reported and the changed-line limit still applies. A failing `gh` command in
`baseline_fetch.py` fails `gate`. `./rover test coverage` checks
changed lines against `origin/main`; the comparison with `main` happens in CI.

## Retry

| Runner | A failure | Shown as |
|---|---|---|
| Python layers and boards | the failed tests run once more | "Retried once" in the summary |
| C++ (`gtest.py`) | the failed target runs once more | `retried:` in the summary |
| tool tests and rules | one run | |

A test that passes on the retry passes the job. Treat a listed retry as a flaky test to fix.

## Simulator tests

A person runs them. For a change in how the rover moves or is wired:

```bash
./rover test sim --report          # writes test-results/sim_report.md
```

Share the report with the pull request, as [Test reports](#test-reports) sets. It holds the commit, uncommitted files, results per package, retries and
what was left out. On Windows the report and `bags/` recordings come back to your checkout, and the command prints
the report's Windows path.

The check scripts that need a running simulator are in [src/tests](../../src/tests/README.md#simulator-checks).

## Test reports

A big change tested locally gets a tracked report in [docs/test-reports](../test-reports/README.md), linked from the
pull request. The [test report rule](../../.claude/skills/git/skills/pull-request/SKILL.md#test-report) says which
changes are big.

## Firmware tests

A board has four tests: settings, frames, talk and build. [Firmware tests](../../src/tests/ros2/firmware/README.md)
describes them and how to add a board. The repository holds no board yet, so `3 firmware` is skipped and `gate`
prints `no boards yet`. The framework runs on a sample board, after `./rover build` and `source install/setup.bash`:

```bash
python3 -m pytest src/tests/support/boards/sample/suite/sample/test_talk.py -rs    # also settings, frames, build
```

## Reading and reproducing a failure

1. Open the run and take the first red job. `gate` prints the result of each stage.
2. Read the job summary: it has the selection, a table per layer, retries and coverage.
3. Download `results-unit`, `results-ros2` or `firmware-results` (`test-results/` and `log/`, kept 14 days).
4. Run the command from [Stages](#stages) with the package in the failing row.

| To reproduce | Run |
|---|---|
| one layer | `./rover test --layer unit\|ros\|rostest <package>` |
| C++ tests | `source install/setup.bash`, then `python3 src/tests/tools/run/gtest.py unit\|ros2 --packages <package>` |
| the ladder from Windows | `py -3 src/tests/tools/local/in_jazzy.py ladder` ([verification](../verification/README.md)) |

## Adding a test

1. Put it in `src/tests/<unit|ros2|sim>/<group>/<package>/`.
2. Mark the file `unit`, `ros`, `rostest` or `sim`.
3. A new package also needs a `test_depend` line in `src/tests/support/rover_tests/package.xml`.
4. Run `./rover test <package>` and `./rover check --rules`.

[src/tests](../../src/tests/README.md) has the folder and C++ naming rules.

## Adding a check

| Kind | Do |
|---|---|
| blocking rule | `src/tests/tools/lint/<name>.py`, exit 1 with a `fix:` line; add `<name>` to `check.rules`; add tests in `src/tests/tools/tests` and update the rule count in `test_cli_commands.py` |
| report-only linter | a case in `report_lint.sh` and a step in `1 lint` |
| new stage | a job in `ci.yml`, listed in `gate`'s `needs` and in its `gate.py` arguments |

## Report only today

| Item | Where to read it |
|---|---|
| ruff rules `UP`, `SIM`, `RUF`, `PT` | `1 lint` summary |
| `ament_uncrustify`, `ament_cpplint` | `1 lint` summary |
| `ament_lint_cmake`, `ament_xmllint` | `1 lint` summary |
| `shellcheck`, `actionlint` | `1 lint` summary |
| node graph of the launch tests | `3 ros2` warnings and summary |

A linter that is not installed prints `not run`.

## Unverified

| Item | Proven when |
|---|---|
| this workflow on GitHub runners | its first pull request run is green |
| `vcan0` inside the job containers | that run's CAN tests pass |
| the data flow and stop checks of `ros2/system/can_hardware` | a run with `vcan0` |
| coverage comparison with `main` | a pull request opened after the first run on `main` |
| `3 firmware`, with the STM32 compiler and ESP32 core installs | the first board |
| simulator tests in the Windows container | a run with the dependency image |

## Settings a person makes in GitHub

The ruleset `Main Protection` targets no branch (read on 2026-12-07), so `main` accepts direct pushes. In the
repository's rules settings:

1. Add `main` to the ruleset's target branches.
2. Require a pull request with one approval.
3. Require the status check `gate`. It reports on every pull request.

## Deployment

Deployment is not built. CI tests the code, and a person puts it on the rover.
