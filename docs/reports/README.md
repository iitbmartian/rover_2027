# Reports

Failure reports, debugging sessions, hardware incidents and decision records. One tracked file each beside this page,
named `YYYY-MM-DD-<topic>.md`, with the date of the event or choice. The
[write:report](../../.claude/skills/write/skills/report/SKILL.md) skill holds the templates and a filled example.

## What a report holds

| Part | Content |
|---|---|
| Header | type, date, status, author |
| Summary | what happened, effect, cause or `open`, state of the fix |
| Impact | what was blocked, broken or at risk |
| Timeline | what was done and seen, in order |
| Evidence | commands, log lines, versions, commit |
| Cause | root cause, contributing causes and hypotheses, each labelled |
| Fix and verification | the change, and what proves it |
| Not verified | each open item and why |
| Follow-ups | action, done check, owner |

A decision record holds context, options, the choice and its consequences in place of timeline and cause.

Reports describe what the system allowed and name people only as owners. Full logs, bags and video stay outside git.

## Records kept elsewhere

| Record | Home |
|---|---|
| test report of a change | [test-reports](../test-reports/README.md) |
| bench or field session | [field](../field/README.md) |
| bug to track | a GitHub issue |
