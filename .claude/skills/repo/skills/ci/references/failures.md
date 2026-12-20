# A failed run

## Read it

```bash
gh pr checks <n>
gh run list --workflow ci.yml --branch <branch> --limit 5
gh run view <run-id>                      # jobs and failed steps
gh run view <run-id> --log-failed
gh run download <run-id> --name results-ros2-launch --dir <folder outside the repository>
```

The job summary on the run page holds the selection, the test tables, retries, coverage and report-only lint.

Start with the first failed job. When `gate` alone is red, read its Check coverage step.

## Reproduce

| Job | Command |
|---|---|
| `0 scope` | `python3 src/tests/tools/run/affected.py origin/main` |
| `1 lint` | `rover test lint` |
| `2 unit` | `rover build`, `python3 -m pytest src/tests/tools/tests`, `~/.rover/venv/bin/python -m pytest src/tests/tools/panel`, `rover test unit <names>` |
| `3 ros2` | `rover build`, `rover test ros2 <names>` |
| `3 firmware` | [running the board tests](../../../../../../src/tests/ros2/firmware/README.md#running) |
| `gate` coverage | `rover test coverage <names>` |

On Windows use `tools\rover.cmd`, or `py -3 src/tests/tools/local/in_jazzy.py ladder`. CAN bus tests are skipped there.
On Ubuntu create `vcan0` and set `BUS_TESTS_REQUIRED=1` to match CI.

## Common causes

| Symptom | Cause |
|---|---|
| `no test ran` | marker or folder mismatch, or a launch test without `@pytest.mark.rostest` |
| `CAN bus tests were skipped` | the runner could not create `vcan0`: read that step |
| `radio bridge tests were skipped` | `zenoh-bridge-ros2dds` is missing: read `Install dependencies`; it comes from `setup.debs` |
| passed locally, failed in CI | timing on a slow runner, an undeclared dependency, a file left untracked |
| C++ lint red, and the log shows only a tail | `report_lint.sh` prints the tail: the full `ament_uncrustify` and `ament_cpplint` findings are in the job summary. Locally, the official uncrustify 0.78.1 build with ament's `ament_code_style_0_78.cfg` and `--check` names the same files |
| Docker image job fails on a 403 from a third-party clone | a network fault outside the repository: rerun the job |
| retried then passed | a [flaky test](../../../../test/skills/write/SKILL.md#flaky-tests) to fix |
