# Jobs, step by step

The [job graph](README.md#the-pipeline) shows how the jobs connect. Here each job has its steps and what makes it
fail. A step that fails stops its job, apart from the steps marked "always". Commands run from the repository root
on Ubuntu 24.04 with ROS 2 Jazzy, and tests need `rover build` first. On Windows use `tools\rover.cmd`
([tools](../../tools/README.md)). [src/tests](../../src/tests/README.md#commands) lists every test command.

## 0 scope

<p align="center"><img src="diagrams/scope-steps.svg" alt="Steps of 0 scope: check out the full history, run affected.py, publish the selection."></p>

| Checks | Command | Fails when |
|---|---|---|
| what the change reaches ([selection](selection.md)) | `python3 src/tests/tools/run/affected.py origin/main` | the script errors |

The selection appears in the job summary.

## 1 lint

It covers the whole repository for every change.

<p align="center"><img src="diagrams/lint-steps.svg" alt="Steps of 1 lint: install tools, check files, check Python, report extra lint, check repository rules."></p>

Steps: install the lint tools, check files, check Python and its format, run the extra linters, check the
repository rules.

| Checks | Command | Fails when |
|---|---|---|
| whitespace, YAML, XML, merge markers, large files, shebangs, line endings, secrets | `rover check` | a hook reports or rewrites a file |
| ruff and ruff format | `rover check` | a finding of the rules in `ruff.toml`, `UP`, `SIM` and `RUF` among them, or a file needs formatting |
| extra linters | `bash src/tests/tools/lint/report_lint.sh <python\|cpp\|manifests\|shell\|workflows>` | a finding of `ament_uncrustify`, `ament_cpplint`, `ament_lint_cmake`, `ament_xmllint`, shellcheck or actionlint; the pending ruff rules report only |
| repository rules | `rover check --rules` | a rule finds a problem |

The rules are listed under `check.rules` in [tools/config.yaml](../../tools/config.yaml), and
[src/tests](../../src/tests/README.md#what-the-rules-require) says what each requires. `message_check` also fails
when an old field of `rover_msgs` gains, loses or changes its default, and when a deleted message still has a user. It skips the branches whose name starts with an entry
of `message_check.skip_branches` there (today `boards-restructure/`), judged from `GITHUB_HEAD_REF`, `GITHUB_REF_NAME` or the
checked out branch; `main` keeps the rule.

Each kind runs these linters. Report only means the findings appear in the job summary and the step passes:

| Kind | Blocking | Report only |
|---|---|---|
| `python` | | ruff rules `PT`, `SIM102`, `SIM105`, `SIM115`, `SIM117`, `RUF007`, `RUF012`, until their clean-up in issue #49 |
| `cpp` | `ament_uncrustify`, `ament_cpplint` | |
| `manifests` | `ament_lint_cmake`, `ament_xmllint` | |
| `shell` | `shellcheck` | |
| `workflows` | `actionlint` | |

A linter that is not installed prints `not run`. `ament_cpplint` reads the `CPPLINT.cfg` files: the one at the root
turns off the copyright check, since no file carries a copyright line.

## 2 unit

<p align="center"><img src="diagrams/unit-steps.svg" alt="Steps of 2 unit: install, create vcan0, build, test repository tools, Python units and C++ units, then check CAN skips and keep results."></p>

Steps: install dependencies, create `vcan0`, build, test the repository tools, Python units and C++ units. The CAN
skip check and the upload of results run always.

| Checks | Command | Fails when |
|---|---|---|
| dependencies install | `tools/rover setup --ci` | a dependency cannot be installed |
| the [selected packages](selection.md#what-a-targeted-run-builds) build | `rover build` | a build error |
| the rules and runners themselves | `python3 -m pytest src/tests/tools/tests` | a test fails |
| Python units | `rover test --layer unit [package ...]` | a test fails, or a package with unit tests runs none |
| C++ units | `python3 src/tests/tools/run/gtest.py unit [--packages ...]` | a test fails, or a target runs none |
| CAN tests ran | the step greps the result files | a test was skipped with `no vcan0 interface` |

`rover test unit [package ...]` runs the Python and C++ units together.

## 3 ros2

<p align="center"><img src="diagrams/ros2-steps.svg" alt="Steps of 3 ros2: set up, check the dependency graph, test nodes, launch files and launched systems, test the sample board when everything or rover_can_bus is selected, then report and keep results."></p>

The job runs on two machines at the same time: `3 ros2 nodes` checks the dependency graph and tests the nodes,
`3 ros2 launch` tests the launch files, the launched systems and the sample board. Node suites run up to three at
once, each in its own ROS domain; those on the virtual CAN bus take turns. Launch tests judge timing, so they run
alone. Coverage uses the `sysmon` tracer: the default one takes so much CPU that the drive loops run late.

The sample board runs
when everything or `rover_can_bus` is selected. The node graph report, CAN skip check and upload run always.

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

<p align="center"><img src="diagrams/firmware-steps.svg" alt="Steps of 3 firmware: install dependencies when boards are selected, install compilers, build the imported projects and run their host tests, then for boards create vcan0, build the board drivers and test the boards, keep results."></p>

Steps: install the compilers of the selected chips and build the imported projects. For boards, also install
dependencies, create `vcan0`, build the board drivers and test the boards. Keep the results (always).

| Checks | Command | Fails when |
|---|---|---|
| each selected imported project: compile, link, host tests | `python3 src/tests/tools/run/project_build.py --projects "<chip>/<name>"` | a compile or link error, a failing host test, an unknown STM32 part, a missing compiler |
| each selected board: settings, frames, talk, build | `python3 src/tests/tools/run/board_runner.py test --boards "<name>"` | a test fails, or is skipped for a missing compiler or bus |

An imported project is a folder that `firmware/<chip>/imported.txt` lists. The board tests need a `board.yaml`,
so an imported project gets a compile check instead. STM32 projects build with `arm-none-eabi-gcc` from their
CubeMX layout, ESP32 sketches with `arduino-cli`. A host test is a `*_host_test.c` or `*_offline_test.c` in the
project folder, built with `gcc` and run. Warnings are counted in the summary table and pass. A pull
request compiles the projects it changes, so an old project cannot block other work. Runs on `main`, weekly and
manual runs compile every one.

[Firmware tests](../../src/tests/ros2/firmware/README.md) describes the four tests, how to run them and how to add a
board.

## What the test jobs share

- `2 unit`, `3 ros2` and `3 firmware` run in the dependency image ([README](README.md#the-dependency-image)) and set `BUS_TESTS_REQUIRED=1`, so a CAN test
  without the bus fails. `3 firmware` also sets `BOARD_BUILD_REQUIRED=1`.
- A failed Python or board test runs once more, and a failed C++ target runs once more. A pass on the retry passes
  the job and is listed in the summary. Treat it as a flaky test to fix. Tool tests and rules run once.
- `test-results/` and `log/` are kept for 14 days as `results-unit`, `results-ros2-nodes`, `results-ros2-launch` and `firmware-results`.

## gate

`gate` runs even when earlier jobs fail, so a pull request always gets one verdict.

<p align="center"><img src="diagrams/gate-steps.svg" alt="Steps of gate: fail unless every stage passed or was skipped by selection; pass when packages is empty; otherwise check coverage and store it on main."></p>

`gate` fails on a stage result it does not accept. With `packages` empty it passes at once. Otherwise it fetches
coverage, fails when a limit is missed, stores the numbers on `main` and passes.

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

<p align="center"><img src="diagrams/badges-steps.svg" alt="Steps of badges: download results and coverage, render the badges, push them to the branch badges."></p>

| Does | Command | Fails when |
|---|---|---|
| renders `coverage.svg`, `coverage.md` | `python3 src/tests/tools/run/render_badges.py <artifacts folder> <coverage.json> <out folder>` | a result file or the coverage file is missing |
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
