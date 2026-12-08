# Test report

[The test report rule](../../../../git/skills/pull-request/SKILL.md#test-report) says when one is needed and
[docs/test-reports](../../../../../../docs/test-reports/README.md) lists its parts. Save it there.

Open with the outcome and add follow-ups to the listed parts:

```markdown
# Test report: <change>

<Summary: tree id, passed, failed and skipped counts, defects found, what was left unrun.>

## What was tested
## Change areas
<Per area: what verifies it, and what stays unverified. This is the impact of the result.>
## Results
## Coverage
## Failures
<First error, root cause or hypothesis, introduced by this change or present on the base, fix and its rerun.
Give the order of runs when a fix led to a second tree.>
## Not run
## Reproduce
## Follow-ups
| Action | Done when | Owner |
|---|---|---|
```
