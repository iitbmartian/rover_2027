# test skills

Writing tests before the code they check.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [test:write](#testwrite) | [SKILL.md](skills/write/SKILL.md) |

## test:write

Writes a failing test first, then the code that passes it.

**When:** New or changed behaviour, a bug, a newly found edge case, a rule script or dependency rule, and board
logic.

**Steps**

1. List the behaviour and its edge cases.
2. Pick the lowest layer that shows each one.
3. Write the test and see it fail for the expected reason.
4. Write the smallest code that passes, then tidy with the tests green.
5. Run the stage and read the counts, retries and coverage.

**The person:** Settles intended behaviour and operates real hardware.

**Outputs:** Tests under `src/tests/`, the red and green output, and the layers left unrun.

| File | Open it |
|---|---|
| [tdd.md](skills/write/references/tdd.md) | for the red, green and tidy cycle, bugs and rule checks |
| [edge-cases.md](skills/write/references/edge-cases.md) | when listing cases |
| [naming.md](skills/write/references/naming.md) | before naming a test, file or double |
| [fakes.md](skills/write/references/fakes.md) | to fake a neighbour, a device or a clock |
| [layers.md](skills/write/references/layers.md) | for a worked pattern in each layer |
