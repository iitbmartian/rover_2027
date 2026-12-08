# CI or build failure

Save as `docs/reports/YYYY-MM-DD-<topic>.md`. Commands to read and reproduce a run are in
[failures.md](../../../../repo/skills/ci/references/failures.md). A local build log is under `log/latest_build/`.

Quote the first error of the first failed step: later errors often follow from it.

```markdown
# <What failed>: <short cause or "cause open">

Type: CI failure. Date: <YYYY-MM-DD>. Status: open | fixed | closed. Author: <login>.

## Summary
<Two to four sentences: what failed, effect, cause or open, state of the fix.>

## Impact
<Blocked pull requests or branches, from when to when, checks that were skipped as a result.>

## Timeline
| Time (IST) | Event |
|---|---|
| <time> | last green run <run id>, commit <hash> |
| <time> | first red run <run id>, commit <hash> |

## Evidence
| Item | Value |
|---|---|
| Run, job, step | <run id>, <job>, <step> |
| Commit | <full hash>, branch <name> |
| Machine and tools | <runner or image, versions that matter> |
| Reproduced locally | <command and result, or "not reproduced"> |

<First error lines, verbatim, in a code block.>

## Cause
- **Root cause:** <proven cause and the proof, or "open">
- **Contributing:** <what let it through, with the observation>
- **Hypotheses:** <unproven ideas and what would settle each, or "none">

## Fix
<Files and what changed. Commit hash once there is one.>

## Verification
<Command or run id, commit it ran on, result with test counts.>

## Not verified
<Each item and why.>

## Follow-ups
| Action | Done when | Owner |
|---|---|---|
```
