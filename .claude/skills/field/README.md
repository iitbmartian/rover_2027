# field skills

Bench and field tests that a person performs.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [field:session](#fieldsession) | [SKILL.md](skills/session/SKILL.md) |

## field:session

Writes the run sheet for a hardware test, then records what the operator reports.

**When:** Before powering, flashing or driving hardware, to calibrate, and after a run.

**Steps**

1. Pick the untested lines the session should close.
2. Confirm commands and limits from files, and prove the software on a fake or virtual bus.
3. Write the run sheet and start the record before power goes on.
4. Give one step at a time and record each report.
5. Route faults, calibration values and lessons to their homes.

**The person:** Powers, flashes, wires and moves the hardware, runs every command that reaches it and reports
results.

**Outputs:** A session record in [docs/field](../../../docs/field/README.md).

| File | Open it |
|---|---|
| [run-sheet.md](skills/session/references/run-sheet.md) | when writing the sheet |
| [bring-up.md](skills/session/references/bring-up.md) | for the order from power to first motion |
| [calibration.md](skills/session/references/calibration.md) | for directions, zeros, ratios and sensors |
| [record.md](skills/session/references/record.md) | while filling in results |
