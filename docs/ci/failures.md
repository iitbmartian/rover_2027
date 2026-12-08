# A red run

Start with the **first** red job in the [graph](README.md#the-pipeline): a failed `scope` or `lint` also turns
`gate` red and skips the test jobs.

## Find the cause

```mermaid
flowchart TD
    accTitle: From a red job to its cause
    a{Which job is red first?}
    a -->|0 scope| s([Read the traceback of affected.py])
    a -->|1 lint| l{Which step?}
    l -->|"Check files, Python, format"| l1([Run rover check, commit what it fixed])
    l -->|Check repository rules| l2([Follow the rule's fix line])
    a -->|"2 unit, 3 ros2, 3 firmware"| t{Which step?}
    t -->|"Install or Build"| t1([Read the first error, check package.xml])
    t -->|"Create the virtual CAN bus"| t2([The runner lacks vcan, tell the CI owner])
    t -->|"A test step"| t3([Open the summary table, reproduce that package])
    t -->|"Check CAN bus skips"| t4([Find why vcan0 was missing])
    a -->|gate only| g{Which step?}
    g -->|Require every stage| g1([A stage failed or was cancelled, open it])
    g -->|Fetch coverage of main| g2([Read the gh error, rerun the job])
    g -->|Check coverage| g3([Test the listed lines])
    a -->|badges| b([Read the badges error line])
```

## Read the log

The job summary on the run page holds the selection, a table per test layer, retries, coverage and report-only
lint. With the [GitHub CLI](https://cli.github.com/):

```bash
gh pr checks <pr number>
gh run list --workflow ci.yml --branch <branch> --limit 5
gh run view <run id>                  # jobs and failed steps
gh run view <run id> --log-failed     # the log of the failed steps
gh run download <run id> --name results-ros2 --dir <folder outside the repository>
```

The artifacts are `results-unit`, `results-ros2` and `firmware-results`, kept 14 days.

## Reproduce it

Run from the repository root after `rover build`. `<names>` are the packages in the failing row.

| Job | Command |
|---|---|
| `0 scope` | `python3 src/tests/tools/run/affected.py origin/main` |
| `1 lint` | `rover check` |
| `2 unit` | `python3 -m pytest src/tests/tools/tests`, then `rover test unit <names>` |
| `3 ros2` | `rover test ros2 <names>` |
| `3 firmware` | [running the board tests](../../src/tests/ros2/firmware/README.md#running) |
| `gate` coverage | `rover test coverage <names>` |

To match CI for CAN tests on Ubuntu:

```bash
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
export BUS_TESTS_REQUIRED=1
```

On Windows use `tools\rover.cmd`, or `py -3 src/tests/tools/local/in_jazzy.py ladder` for all checks
([verification](../verification/README.md)). CAN bus tests are skipped where the container has no `vcan0`.

## Common failures

| Symptom | Cause | Fix |
|---|---|---|
| `Permission denied` for `tools/rover`, a ROS program is not found, or `test_installed_programs_are_executable_in_git` fails | a script lost its executable flag, often after a move or an edit on Windows | `git update-index --chmod=+x <file>`, then commit |
| `FAILED: no test ran` | marker and folder disagree, or a launch test lacks the `rostest` marker | fix the marker ([test folders](../../src/tests/README.md#where-a-test-lives)) |
| `CAN bus tests were skipped` | a test was skipped for want of `vcan0` | read the "Create the virtual CAN bus" step |
| `changed lines: ...% is required` | new code without a test | add tests for the listed lines |
| `<package>: ...% is below main` | tests removed, or code added without tests | add tests |
| passes locally, fails in CI | slow runner timing, an undeclared dependency, a file left out of git | compare with the job log |
| listed under retried | a [flaky test](../../.claude/skills/test/skills/write/SKILL.md#flaky-tests) | fix the test |
| `badges holds other content` | someone put files on the branch `badges` | move them off the branch, rerun the job |
| `gate: ... cancelled` | a newer push replaced the run | read the newer run |
