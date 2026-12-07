# plan skills

Planning with the person before any code is written.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [plan:work](#planwork) | [SKILL.md](skills/work/SKILL.md) |

## plan:work

Settles the problem, compares approaches and shows the intended code as names. Files stay unchanged until the person
approves.

**When:** A new feature, node, package, interface or parameter, a refactor, a port, a firmware change, or a fix with
several reasonable answers.

**Steps**

1. Read what the request touches, and sort findings into facts, assumptions and decisions.
2. Ask in rounds of polls, then play the problem back in at most ten lines.
3. Show two to four approaches and recommend one.
4. Propose the skeleton tree and tables, with a test table, and poll for approval.
5. Save the plan, then hand it to `execute:build`.

**The person:** Answers polls, picks an approach, approves the skeleton and each later change to it.

**Outputs:** A plan in `docs/plans/YYYY-MM-DD-<topic>.md`, or `docs/porting/<package>.md` for a port.

| File | Open it |
|---|---|
| [questions.md](skills/work/references/questions.md) | before each round of polls |
| [approaches.md](skills/work/references/approaches.md) | when building and showing the options |
| [skeleton.md](skills/work/references/skeleton.md) | when writing the names-only skeleton |
| [plan-file.md](skills/work/references/plan-file.md) | when saving the plan |
