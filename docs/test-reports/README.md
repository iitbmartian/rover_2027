# Test reports

A report records one test run of one change. Name it `YYYY-MM-DD-<topic>.md`, with the date of the run.

## When one is required

Write one for a big change:

- a shared area, such as `interfaces` packages or shared test code
- CI
- several packages
- driving behaviour or the rover model
- more than about 400 changed lines

## What it holds

| Part | Content |
|---|---|
| What was tested | commit base, tree id, machine, image, date |
| Change areas | each area and what verifies it |
| Results | per stage and per package: tests, passed, failed, skipped with reason, time |
| Coverage | per package and total |
| Failures | cause, and whether the change introduced it |
| Not run | each item and why |
| Reproduce | the `rover` commands |

Take every number from the run the report describes. [CI](../ci/README.md) lists the stages.
