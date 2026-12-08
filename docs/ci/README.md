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

```mermaid
flowchart TD
    accTitle: Jobs of the ci workflow and the conditions between them
    trigger([Pull request, push to main, weekly or manual run]) --> scope[0 scope]
    scope -->|success| lint[1 lint]
    scope -->|"failed or cancelled: lint, unit, ros2, firmware are skipped"| gate{{"gate (always runs)"}}
    lint -->|"success and packages not empty"| unit[2 unit]
    lint -->|"success and packages not empty"| ros2[3 ros2]
    lint -->|"success and chips not empty"| firmware[3 firmware]
    lint -->|"failed or cancelled: unit, ros2, firmware are skipped"| gate
    lint -->|"packages empty: unit and ros2 skipped"| gate
    lint -->|"chips empty: firmware skipped"| gate
    unit -->|any result| gate
    ros2 -->|any result| gate
    firmware -->|any result| gate
    gate --> main{"gate passed, push to main of iitbmartian/rover_2027, run not cancelled?"}
    main -->|yes| badges[badges]
    main -->|no| skipped([badges skipped])
    badges --> done([Run finished])
    skipped --> done
```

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
| [`badges`](stages.md#badges) | publishes the test and coverage badges of `main` |

## When it runs

| Trigger | Tests | Title of the run |
|---|---|---|
| pull request | what the change reaches | GitHub's default |
| push to `main` | everything | GitHub's default |
| schedule, Monday 01:30 IST | everything | "Weekly full test of main" |
| manual: Actions, `ci`, Run workflow | everything | "Manual full test" |

A new push to a pull request cancels its older run. A run on `main` that has started is left to finish.

A second workflow, `docker` ([docker.yml](../../.github/workflows/docker.yml)), builds `docker/Dockerfile.ci` for
amd64 and arm64. It runs on a pull request that changes `docker/`, `deps/` or the workflow itself, and on a push to
`main` that changes `docker/` or `deps/`. The push publishes `ghcr.io/<repository>/ci:jazzy`. It is separate from
`gate`, and the test jobs of `ci` use the image `ros:jazzy-ros-base`.

## Protect `main`, or `gate` blocks nothing

A red `gate` stops a merge only when GitHub requires that check. The ruleset `Main Protection` targeted no branch
when read on 2026-12-07, so `main` accepted direct pushes. A person with admin rights does this in the repository's
rules settings:

1. Add `main` to the ruleset's target branches.
2. Require a pull request with one approval.
3. Require the status check `gate`. It reports on every pull request.

## Not yet proven

| Item | Proven when |
|---|---|
| this workflow on GitHub runners, job order and artifacts included | a run of it is green |
| `vcan0`, the virtual CAN bus, inside the job containers | that run's CAN tests pass |
| the data flow and stop checks of `ros2/system/can_hardware` | a run with `vcan0` |
| coverage comparison with `main` | a pull request opened after a run on `main` has stored its numbers |
| `3 firmware`, with the STM32 compiler and ESP32 core installs | the first board |
| the `badges` job and the badge images in the README | the first push to `main` with this workflow |
| simulator tests in the Windows container | a run with the dependency image |

## Outside CI

- **Simulator tests** are run by a person. For a change in how the rover moves or is wired, run
  `rover test sim --report` and share `test-results/sim_report.md` with the pull request. On Windows the report and
  the `bags/` recordings come back to your checkout. Scripts that need a running simulator are listed in
  [src/tests](../../src/tests/README.md#simulator-checks).
- **A big change tested locally** gets a report in [docs/test-reports](../test-reports/README.md). The
  [test report rule](../../.claude/skills/git/skills/pull-request/SKILL.md#test-report) says which changes are big.
- **Deployment** is not built. CI tests the code, and a person puts it on the rover.
