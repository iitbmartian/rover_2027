# CI

CI is the set of checks GitHub runs on your change. The workflow is [ci.yml](../../.github/workflows/ci.yml). Read
this page to understand a run, then open the page that answers your question.

| Question | Page |
|---|---|
| What does a job do, step by step? | [stages.md](stages.md) |
| Why did a job run or skip for my change? | [selection.md](selection.md) |
| A job is red. What now? | [failures.md](failures.md) |

## The pipeline

A **job** is one box on the run page, on its own fresh machine. An arrow means the next job waits for the one
before it. `scope` reads the change and prints three values used below: `packages` (ROS packages to test),
`boards` and `chips` (firmware boards to test, and their chip families).

![Job graph: an event starts 0 scope, then 1 lint. 2 unit and 3 ros2 follow when packages is not empty, 3 firmware when chips is not empty. gate always runs. badges runs after a green gate on a push to main.](diagrams/jobs.svg)

In words: `0 scope`, then `1 lint`, then the three test jobs side by side, then `gate`, then `badges`. The table
below gives each job's `needs` and condition. Redraw after a change of `ci.yml`: edit
[jobs.flow.yaml](diagrams/jobs.flow.yaml) and run
[draw.py](../../.claude/skills/write/skills/flowchart/scripts/draw.py).

In `ci.yml` terms:

| Job | `needs` | Runs when |
|---|---|---|
| `0 scope` | none | every run |
| `1 lint` | `scope` | `scope` succeeded |
| `2 unit`, `3 ros2` | `scope`, `lint` | both succeeded and `packages` is not empty |
| `3 firmware` | `scope`, `lint` | both succeeded and `chips` is not empty |
| `gate` | `scope`, `lint`, `unit`, `ros2`, `firmware` | always |
| `badges` | `gate` | the run is not cancelled, `gate` succeeded, the event is a push to `main`, the repository is `iitbmartian/rover_2027` |

`2 unit`, `3 ros2` and `3 firmware` run side by side. A skipped job is normal when the change does not reach it.
`gate` accepts a skip only in that case, and fails for any other result than success
([gate](stages.md#gate)). **The repository holds no firmware board yet, so `3 firmware` is skipped in every run.**

## The jobs

| Job | In one line |
|---|---|
| [`0 scope`](stages.md#0-scope) | selects what to test |
| [`1 lint`](stages.md#1-lint) | style, secrets and repository rules, on the whole repository |
| [`2 unit`](stages.md#2-unit) | logic tests in Python and C++ |
| [`3 ros2`](stages.md#3-ros2) | nodes, launch files and whole launched systems |
| [`3 firmware`](stages.md#3-firmware) | firmware boards against their ROS drivers |
| [`gate`](stages.md#gate) | one verdict for the run, then coverage |
| [`badges`](stages.md#badges) | publishes the coverage badge and table of `main` |

## When it runs

| Trigger | Tests | Title of the run |
|---|---|---|
| pull request | what the change reaches | GitHub's default |
| push to `main` | everything | GitHub's default |
| schedule, Monday 01:30 IST | everything | "Weekly full test of main" |
| manual: Actions, `CI`, Run workflow | everything | "Manual full test" |

A new push to a pull request cancels its older run. A run on `main` that has started is left to finish.

## The dependency image

[docker/Dockerfile.ci](../../docker/Dockerfile.ci) is the one dependency image for CI and local checks:
`ros:jazzy-ros-base` pinned by digest, plus everything `tools/rover setup --ci` installs (the `setup.apt` list, rosdep
keys of every package and of `deps/`, git-lfs, ccache, pre-commit). It holds no source code.
[docker/ci_image.py](../../docker/ci_image.py) lists its inputs (`docker/`, `deps/`, every `package.xml` and
`tools/config.yaml`), hashes them and writes the build context from them alone.

| Where | What happens |
|---|---|
| `docker` workflow ([docker.yml](../../.github/workflows/docker.yml)), pull request changing an input | builds for amd64 and arm64, pushes nothing |
| `docker` workflow, push to `main` changing an input | publishes `ghcr.io/<repository>/ci:jazzy` and `ci:<input hash>` |
| `0 scope` of `CI` | picks `ci:<input hash>` when it is published, else `ros:jazzy-ros-base` |
| `2 unit`, `3 ros2`, `3 firmware` | run in the picked image, then `tools/rover setup --ci`, which in the image only imports `deps/` |
| `in_jazzy.py setup` and `tools\rover.cmd setup` | build `rover-jazzy:<input hash>` locally once; a new hash builds again |

A pull request that changes an input has a new hash, so its tests run on the base image plus setup and never on an
older image. So does the push to `main` that changes one, until `docker` has published.

A person makes the package public once, in GitHub: Packages, `rover_2027/ci`, Package settings, Change visibility,
Public. Until then the scope job cannot see it and every run falls back to the base image.

## Not yet proven

| Item | Proven when |
|---|---|
| coverage comparison with `main` | a pull request's `gate` compares against the numbers a run on `main` stored |
| `3 firmware`, with the STM32 compiler and ESP32 core installs | the first board |
| simulator tests in the Windows container | a run with the dependency image |
| test jobs in the published image | a run on `main` after the first publish shows `kind=image` in its summary |

## Outside CI

- **Simulator tests** are run by a person. For a change in how the rover moves or is wired, run
  `rover test sim --report` and share `test-results/sim_report.md` with the pull request. On Windows the report and
  the `bags/` recordings come back to your checkout. Scripts that need a running simulator are listed in
  [src/tests](../../src/tests/README.md#simulator-checks).
- **A big change tested locally** gets a report in [docs/test-reports](../test-reports/README.md). The
  [test report rule](../../.claude/skills/git/skills/pull-request/SKILL.md#test-report) says which changes are big.
- **Deployment** is not built. CI tests the code, and a person puts it on the rover.
