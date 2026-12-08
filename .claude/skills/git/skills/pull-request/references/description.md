# PR description

## Sections

Keep the template's three headings. The sections below go under "What and why" as `###` headings, apart from test
results. A small fix needs the opening sentences, each changed area with how it was tested, and
the summary table. Add a section when it has content.

```markdown
## What and why

<What changed and why, in a few plain sentences. Fixes #<n>>

### What was required
| Area | Requirement |
|---|---|

### Issues
| Issue | Effect | Fixed here, or what it needs |
|---|---|---|

### Behaviour
| Case | Before | After |
|---|---|---|

### Changes
| Path (file or folder) | Change | What changed there | Why | Tested by |
|---|---|---|---|---|

### Examples
<command and its output, or input and result, from a run on this branch>

### Reading order
1. <file>: <what to understand there>

Glance only: <mechanical moves, renames, generated files>

### Look closely
- Safety: <path and concern>
- Interfaces and shared areas: <what others must do>
- Owners: <logins>

### Questions for the reviewer
- <question, with a recommendation>

### Hardware checks still needed
- <check, who runs it>

### Follow-ups
- <work left for another change>

## Tested with

<template boxes>

Test report: <link to the file on the branch, for a big change>

| Stage | Result |
|---|---|
| <stage> | <passed count, failed, skipped, or not run with the reason> |
| red run | <the new test and its failing line before the code> |

<small change: the text of test-results/sim_report.md or `Simulator: not run: <reason>`, when the simulator is required>

## Checklist

<template boxes>
```

## Filled example

The package, files and numbers are invented to show the shape.

```markdown
## What and why

The drive node now commands zero speed when `cmd_vel` goes quiet. Before, a lost link left the wheels at the last
command. Fixes #31

### Behaviour
| Case | Before | After |
|---|---|---|
| `cmd_vel` stops | last speed held | zero after 0.5 s |

### Changes
| Path (file or folder) | Change | What changed there | Why | Tested by |
|---|---|---|---|---|
| `drive/command_watchdog.py` | added | tracks the age of the last command | testable without ROS | unit |
| `drive/drive_node.py` | modified | checks the watchdog on its timer | the node owns the output | ros2 |
| `config/drive.yaml` | modified | `command_timeout: 0.5` (s) | tunable per rover | ros2 |
| `test_command_watchdog.py` | added | silence, recovery, bad timeout | covers the new rule | red run, unit |

### Reading order
1. `command_watchdog.py`: the rule.
2. `drive_node.py`: where the zero command is sent.

### Look closely
- Safety: the age uses the node clock, so a paused simulator clock also pauses the timeout.
- Owners: example-login

### Questions for the reviewer
- Is 0.5 s right for the radio link? Recommended: keep it until a field test.

### Hardware checks still needed
- Wheels lifted: stop the base station and see the wheels stop. Run by a team member.

## Tested with

- [x] unit tests
- [ ] simulator
- [ ] recorded bag
- [ ] hardware

Test report: https://github.com/iitbmartian/rover_2027/blob/example-branch/docs/test-reports/2026-01-15-drive-timeout.md

| Stage | Result |
|---|---|
| lint | passed |
| unit | 14 passed, 0 failed, 0 skipped |
| ros2 | 5 passed, 0 failed, 0 skipped |
| simulator | not run: Gazebo failed to start in the container |
| red run | `test_silence_commands_zero` failed: speed held at 0.8 |

## Checklist

- [ ] `contract.yaml` updated for new or changed topics
- [ ] dependencies in `package.xml`
- [x] tests added or updated
- [ ] touches a shared area (`src/interfaces/`, `src/common/`, `docker/`, `deps/`, `.github/`)? Say so above
```
