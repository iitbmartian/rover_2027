# Debugging session

Save as `docs/reports/YYYY-MM-DD-<topic>.md`. The method is in [ros2:debug](../../../../ros2/skills/debug/SKILL.md).

The ruled-out list saves the next person the same hours, so keep the dead ends that were checked.

```markdown
# <Symptom>: <short cause or "cause open">

Type: debugging session. Date: <YYYY-MM-DD>. Status: open | fixed | closed. Author: <login>.

## Summary
<Symptom, cause or open, state of the fix.>

## Impact
<What was blocked or behaved wrongly, on which target: mock, Gazebo, Unity, bench, rover.>

## Timeline
| Time | Done | Seen |
|---|---|---|

## Evidence
- Expected: <behaviour, with the file that defines it>
- Actual: <behaviour, exact error text>
- Version: commit <hash>, uncommitted changes <list or none>, <tool and firmware versions>
- Reproduce: <commands, launch file, bag name and time>

<Command output and log lines, verbatim, in code blocks.>

## Cause
- **Root cause:** <how the fault appears and disappears with it, or "open">
- **Contributing:** <conditions, each with its observation>
- **Hypotheses:** <what would settle each>
- **Ruled out:** <idea: the observation that disproved it>

## Fix
<Change or workaround, with files. Say which of the two it is.>

## Verification
<Command or test, commit, result. A regression test is named here.>

## Not verified
<Each item and why, such as "on hardware".>

## Follow-ups
| Action | Done when | Owner |
|---|---|---|
```
