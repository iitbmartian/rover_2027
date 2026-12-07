---
name: session
description: >-
  Writes the run sheet for a bench or field test that a person performs, then records the results. Use before
  powering, flashing or driving hardware, to calibrate, for "test this on the rover" and after a run.
argument-hint: "[subsystem or untested item]"
---

# Test session on hardware

**Warning: powered hardware can move, heat or discharge a battery.** It can injure people and break parts. The
operator powers, flashes and moves it, with a stop in reach.

| Role | Does |
|---|---|
| Operator, a person | powers, flashes, wires, moves, runs every command that reaches hardware, reports what happened |
| Assistant | reads code and config, writes the run sheet, reads the logs and output handed over, writes the record |

A result is what a person reported, or what a file they handed over shows. A step without a report is "not run".

## Run sheet

1. Pick the goal: the untested lines this session should close. Look in the package READMEs, their interface pages
   and earlier records in [docs/field](../../../../../docs/field/README.md).
2. Confirm every command, topic, limit and setting from a file.
3. Ask the operator what hardware is present, how motor power is cut and who else is there.
4. Prove the software on a fake or virtual bus first ([ros2:hardware](../../../ros2/skills/hardware/SKILL.md)).
5. Write the sheet from [references/run-sheet.md](references/run-sheet.md), in the order of
   [references/bring-up.md](references/bring-up.md). Directions, zeros, ratios and sensors follow
   [references/calibration.md](references/calibration.md).
6. Start the record file with the sheet in it, before the power goes on.

## During

- Give one step at a time and wait for the report. Ask what was seen, with the number or the exact text.
- Change one thing, then repeat the step it affects.
- A surprise ends the step: the operator stops, then reports. Continue once the cause is understood, or skip every
  step that depends on it.
- Read-only commands help find a cause ([ros2:debug](../../../ros2/skills/debug/SKILL.md)).
- A config or code change made on site goes into the record with the version before and after.

## Record

Fill in the record as reports arrive, following [references/record.md](references/record.md). Read the sheet back to
the operator at the end and ask about every step that lacks a result.

## Follow up

| Finding | Next |
|---|---|
| fault seen, cause open | [ros2:debug](../../../ros2/skills/debug/SKILL.md), then [bug:hunt](../../../bug/skills/hunt/SKILL.md) for a reproducing test |
| fault with a reproducing test | [bug:fix](../../../bug/skills/fix/SKILL.md) |
| calibration value | write it to its config home, as the person approves |
| untested line now confirmed | propose the README edit, with a link to the record |
| a rule would have prevented a problem | [repo:learn](../../../repo/skills/learn/SKILL.md) |

## Check

- Each step has a result from a person, or says "not run".
- The record names the version tested and where each bag and log is.
- Prose follows [write:content](../../../write/skills/content/SKILL.md).
