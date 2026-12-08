# Filled example: CI failure

**Invented case.** The paths, run ids, hashes and times show the shape of a report. Take real ones from your run.

---

# `3 ros2` stops at "Permission denied": a moved script lost its executable flag

Type: CI failure. Date: 2026-11-14. Status: fixed. Author: <login>.

## Summary
Job `3 ros2` failed because `vcan_up.sh` was recorded as a plain file after a folder move. The workflow runs it
directly, so the shell refused it. Restoring the flag in git turned the job green.

## Impact
One pull request was blocked for 50 minutes. The ROS tests of that run were left unstarted, and `gate` was red.

## Timeline
| Time (IST) | Event |
|---|---|
| 18:05 | run 1001 green on `1a2b3c4` |
| 18:40 | scripts moved to `tools/can/` in `5d6e7f8`, run 1002 red |
| 19:02 | file mode compared across the move |
| 19:30 | run 1003 green on `9a0b1c2` |

## Evidence
Run 1002, job `3 ros2`, step "Create the virtual CAN bus":

```text
./tools/can/vcan_up.sh: Permission denied
Error: Process completed with exit code 126.
```

```text
$ git diff --summary -M 1a2b3c4 5d6e7f8
 rename tools/{ => can}/vcan_up.sh (100%)
 mode change 100755 => 100644
$ git config core.filemode
false
```

## Cause
- **Root cause:** `5d6e7f8` records `tools/can/vcan_up.sh` with mode `100644`. The same content with `100755` runs.
- **Contributing:** the move was committed on Windows, where `core.filemode` is `false` and git ignores the flag on
  disk. Local checks passed: they read file content only.
- **Hypothesis:** the editor moved the file as a copy and a delete, which drops the recorded mode. `git mv` keeps it.
  Settled by repeating the same editor move in a scratch clone.

## Fix
`9a0b1c2` restores the flag:

```bash
git update-index --chmod=+x tools/can/vcan_up.sh
```

## Verification
`git ls-files -s tools/can/vcan_up.sh` shows `100755`. Run 1003 on `9a0b1c2` passed `3 ros2` and `gate`.

## Not verified
Other open branches that carry the same move. The hypothesis about the editor.

## Follow-ups
| Action | Done when | Owner |
|---|---|---|
| Add a repository rule: a tracked script with a `#!` line has mode `100755` | the rule and its failing test are merged | open |
| Add `git mv` to the move steps of the structure skill | the line is merged | open |
