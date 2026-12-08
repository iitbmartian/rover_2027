# Jobs, step by step

The [job graph](README.md#the-pipeline) shows how the jobs connect. Here each job has its steps and what makes it
fail. A step that fails stops its job, apart from the steps marked "always". Commands run from the repository root
on Ubuntu 24.04 with ROS 2 Jazzy, and tests need `rover build` first. On Windows use `tools\rover.cmd`
([tools](../../tools/README.md)). [src/tests](../../src/tests/README.md#commands) lists every test command.

## 0 scope

```mermaid
flowchart LR
    accTitle: Steps of 0 scope
    a([Check out full history]) --> b[Run affected.py] --> c([Publish the selection])
```

| Checks | Command | Fails when |
|---|---|---|
| what the change reaches ([selection](selection.md)) | `python3 src/tests/tools/run/affected.py origin/main` | the script errors |

The selection appears in the job summary.

## 1 lint

It covers the whole repository for every change.

```mermaid
flowchart TD
    accTitle: Steps of 1 lint
    a([Install lint tools]) --> b[Check files]
    b --> c[Check Python and its format]
    c --> d["Report extra Python, C++, manifest, shell and workflow lint"]
    d --> e[Check repository rules]
    e --> f([Done])
```

| Checks | Command | Fails when |
|---|---|---|
| whitespace, YAML, XML, merge markers, large files, shebangs, line endings, secrets | `rover check` | a hook reports or rewrites a file |
| ruff and ruff format | `rover check` | a finding, or a file needs formatting |
| extra linters | `bash src/tests/tools/lint/report_lint.sh <python\|cpp\|manifests\|shell\|workflows>` | report only |
| repository rules | `rover check --rules` | a rule finds a problem |

The rules are listed under `check.rules` in [tools/config.yaml](../../tools/config.yaml), and
[src/tests](../../src/tests/README.md#what-the-rules-require) says what each requires.

Report only means the findings appear in the job summary and the step passes:

| Kind | Linters |
|---|---|
| `python` | ruff rules `UP`, `SIM`, `RUF`, `PT` |
| `cpp` | `ament_uncrustify`, `ament_cpplint` |
| `manifests` | `ament_lint_cmake`, `ament_xmllint` |
| `shell` | `shellcheck` |
| `workflows` | `actionlint` |

A linter that is not installed prints `not run`.

## 2 unit

```mermaid
flowchart TD
    accTitle: Steps of 2 unit
    a([Install dependencies]) --> b[Create vcan0] --> c[Build selected packages]
    c --> d[Test repository tools] --> e[Test Python units] --> f[Test C++ units]
    f --> g["Check CAN bus skips (always)"] --> h(["Keep results (always)"])
```

| Checks | Command | Fails when |
|---|---|---|
| dependencies install | `tools/rover setup --ci` | a dependency cannot be installed |
| packages build | `rover build` | a build error |
| the rules and runners themselves | `python3 -m pytest src/tests/tools/tests` | a test fails |
| Python units | `rover test --layer unit [package ...]` | a test fails, or a package with unit tests runs none |
| C++ units | `python3 src/tests/tools/run/gtest.py unit [--packages ...]` | a test fails, or a target runs none |
| CAN tests ran | the step greps the result files | a test was skipped with `no vcan0 interface` |

`rover test unit [package ...]` runs the Python and C++ units together.

## 3 ros2

```mermaid
flowchart TD
    accTitle: Steps of 3 ros2
    a([Install, create vcan0, build]) --> b[Check the dependency graph]
    b --> c[Test nodes] --> d[Test launch files] --> e[Test the launched systems]
    e --> f{"Everything or rover_can selected?"}
    f -->|yes| g[Test the sample board]
    f -->|no| h["Report node graph, check CAN skips (always)"]
    g --> h
    h --> i(["Keep results (always)"])
```

| Checks | Command | Fails when |
|---|---|---|
| `package.xml` dependencies resolve | `rosdep check --from-paths src --ignore-src --rosdistro jazzy` | a dependency is missing |
| nodes, Python and C++ | `rover test --layer ros`, `python3 src/tests/tools/run/gtest.py ros2` | a test fails, or none runs |
| launch files | `python3 src/tests/tools/run/run_layer.py rostest --graph` | a test fails, or none runs |
| each [launched system](../../src/tests/README.md#system-checks) against its `expectations.yaml` | `python3 src/tests/tools/run/run_layer.py system` | a node, link, rate, frame or stop differs |
| the firmware test framework | the command in [Firmware framework](#firmware-framework) | a sample board test fails |
| live node graph of the launch tests | part of `--graph` | warnings only |
| CAN tests ran | the step greps the result files | a test was skipped with `no vcan0 interface` |

`rover test ros2 [package ...]` runs the node, launch, system and C++ node tests together.

### Firmware framework

The sample board proves the board tests while the repository holds no board:

```bash
source install/setup.bash
python3 -m pytest src/tests/support/boards/sample/suite/sample/test_talk.py -rs    # also settings, frames, build
```

## 3 firmware

```mermaid
flowchart TD
    accTitle: Steps of 3 firmware
    a([Install dependencies]) --> b["Install compilers for the selected chips"]
    b --> c[Create vcan0] --> d[Build the board drivers] --> e[Test the boards]
    e --> f(["Keep results (always)"])
```

| Checks | Command | Fails when |
|---|---|---|
| each selected board: settings, frames, talk, build | `python3 src/tests/tools/run/board_runner.py test --boards "<name>"` | a test fails, or is skipped for a missing compiler or bus |

[Firmware tests](../../src/tests/ros2/firmware/README.md) describes the four tests, how to run them and how to add a
board.

## What the test jobs share

- `2 unit`, `3 ros2` and `3 firmware` run in `ros:jazzy-ros-base` and set `BUS_TESTS_REQUIRED=1`, so a CAN test
  without the bus fails. `3 firmware` also sets `BOARD_BUILD_REQUIRED=1`.
- A failed Python or board test runs once more, and a failed C++ target runs once more. A pass on the retry passes
  the job and is listed in the summary. Treat it as a flaky test to fix. Tool tests and rules run once.
- `test-results/` and `log/` are kept for 14 days as `results-unit`, `results-ros2` and `firmware-results`.

## gate

`gate` runs even when earlier jobs fail, so a pull request always gets one verdict.

```mermaid
flowchart TD
    accTitle: Steps of gate
    a{"Every stage passed, or skipped by selection?"}
    a -->|no| red([gate fails])
    a -->|yes| b{"packages empty?"}
    b -->|yes| ok([gate passes])
    b -->|no| c[Fetch coverage of unit and ros2]
    c --> d["Fetch coverage of main (pull requests)"]
    d --> e{"Coverage within limits?"}
    e -->|no| red
    e -->|yes| f["Store coverage-baseline (on main)"]
    f --> ok
```

| Checks | Command | Fails when |
|---|---|---|
| stage results | `src/tests/tools/run/gate.py` | `scope` or `lint` did not succeed; `unit`, `ros2` or `firmware` did not succeed and was not skipped by selection |
| coverage of `main` is readable | `src/tests/tools/run/baseline_fetch.py` | a `gh` command fails |
| coverage | `rover test coverage [package ...]` | a limit below is missed |

`gate` merges the Python coverage of `2 unit` and `3 ros2`, child processes included. It counts Python under `src/`
apart from `src/tests`, `third_party`, `setup.py` and folders named `tools`.

| Limit (pull requests) | Value |
|---|---|
| changed Python statements that ran | at least 90% |
| each compared package | at most 0.5 points below its number on `main` |

A run that covers a selection compares only the packages whose every relevant suite ran. While `main` has no stored
result, package numbers are reported and pass. Each run on `main` stores its numbers as `coverage-baseline` for
90 days. `rover test coverage` checks changed lines against `origin/main`; the comparison with `main` happens in CI.

## badges

```mermaid
flowchart LR
    accTitle: Steps of badges
    a([Download results and coverage]) --> b[Render the badges] --> c([Push to branch badges])
```

| Does | Command | Fails when |
|---|---|---|
| renders `tests.svg`, `coverage.svg`, `coverage.md` | `python3 src/tests/tools/run/render_badges.py <artifacts folder> <coverage.json> <out folder>` | a result file or the coverage file is missing |
| commits them to the branch `badges` | `src/tests/tools/run/publish_badges.py` | the branch holds any other file, or git fails |

It is the one job allowed to write to the repository. The test count covers the Python layers, C++ targets and
firmware boards. Colours, coverage steps and the publishing repository are in
[badges.yaml](../../src/tests/tools/run/badges.yaml).

## Adding a test or a check

- A test: put it where [src/tests](../../src/tests/README.md#where-a-test-lives) says. A new package also needs a
  `test_depend` line in `src/tests/support/rover_tests/package.xml`.
- A rule or linter: follow [adding a check](../../.claude/skills/repo/skills/ci/references/adding-a-check.md). A new
  rule also updates the rule count in `src/tests/tools/tests/test_cli_commands.py`.
- A new job: add it to `ci.yml`, to the `needs` of `gate` and to the `gate.py` arguments, then update these pages.
