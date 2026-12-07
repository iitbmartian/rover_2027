# PR description

## Sections

Keep the template's three headings. The sections below go under "What and why" as `###` headings, apart from test
results. A small fix needs the opening sentences and the test line only. Add a section when it has content.

```markdown
## What and why

<What changed and why, in a few plain sentences. Fixes #<n>>

### Behaviour
| Case | Before | After |
|---|---|---|

### Changes
| Area | Files | What changed | Why |
|---|---|---|---|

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

| Command | Result |
|---|---|
| <command> | <passed count, failed, skipped, or not run with the reason> |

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
| Area | Files | What changed | Why |
|---|---|---|---|
| logic | `drive/command_watchdog.py` (new) | tracks the age of the last command | testable without ROS |
| node | `drive/drive_node.py` | checks the watchdog on its timer | the node owns the output |
| config | `config/drive.yaml` | `command_timeout: 0.5` (s) | tunable per rover |
| tests | `test_command_watchdog.py` (new) | silence, recovery, bad timeout | covers the new rule |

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

| Command | Result |
|---|---|
| `./rover test drive` | 14 passed, 0 failed, 0 skipped |
| `./rover check` | passed |
| simulator | not run: no display |

## Checklist

- [ ] `contract.yaml` updated for new or changed topics
- [ ] dependencies in `package.xml`
- [x] tests added or updated
- [ ] touches a shared area (`src/interfaces/`, `docker/`, `deps/`, `.github/`)? Say so above
```
