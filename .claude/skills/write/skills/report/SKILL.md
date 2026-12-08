---
name: report
description: >-
  Writes reports on CI or build failures, debugging, rover incidents, bugs, test runs and decisions. Use for "write
  up what happened", "postmortem", "root cause" or after a long fix.
argument-hint: "[failure, session or decision]"
---

# Reports

A report lets a reader who was away understand the event, trust each claim and act. Wording follows
[write:content](../content/SKILL.md). Finding and fixing the fault belongs to the skills in the table.

## Pick the type

| Type | Template | Saved in | Work before writing |
|---|---|---|---|
| CI or build failure | [ci-failure.md](references/ci-failure.md) | `docs/reports/` | [reading a failed run](../../../repo/skills/ci/references/failures.md) |
| debugging session | [debug-session.md](references/debug-session.md) | `docs/reports/` | [ros2:debug](../../../ros2/skills/debug/SKILL.md), [bug:fix](../../../bug/skills/fix/SKILL.md) |
| incident on the rover or hardware | [incident.md](references/incident.md) | `docs/reports/` | [field:session](../../../field/skills/session/SKILL.md) |
| bug report | [bug-report.md](references/bug-report.md) | GitHub issue or `bugs.md` | [git:issue](../../../git/skills/issue/SKILL.md), [bug:hunt](../../../bug/skills/hunt/SKILL.md) |
| test report | [test-report.md](references/test-report.md) | `docs/test-reports/` | [the test report rule](../../../git/skills/pull-request/SKILL.md#test-report) |
| decision record | [decision-record.md](references/decision-record.md) | `docs/reports/` | the options, each checked |

Files in `docs/` are named `YYYY-MM-DD-<topic>.md` and tracked: [docs/reports](../../../../../docs/reports/README.md).
Field records stay in [docs/field](../../../../../docs/field/README.md), and an incident report links its record.

Write a report when the person asks. Offer one when the cause was surprising, took several attempts or can return,
and after any unexpected motion, failed stop or damage. A small obvious fix is covered by its commit message.

## Steps

1. **Capture evidence first**, while the logs and the failing tree still exist.

   ```bash
   git rev-parse HEAD && git status --short   # version tested
   python3 --version && printenv ROS_DISTRO   # add the tools the fault involves
   ```

   Save full logs and bags outside git. Quote the few lines that carry the point, with secrets and addresses removed.
2. **Open the template** and fill timeline and evidence from commands, logs and the person's reports.
3. **Sort the causes** with the labels below.
4. **State the fix and its proof**, then list what stays unverified.
5. **Write the summary last and put it first:** what failed, effect, cause or `open`, state of the fix.
6. **Check**, show the person the draft, and ask for missing facts and owners.

For speed, one line per fact is enough, and an empty section reads `none`. A report on an open fault is
useful: set its status to `open` and update it.

## Facts and causes

Every fact comes from something run, read or reported by a person. Name the source: command, file and line, log, run
id or "reported by the operator". Write `unknown` for a missing fact.

| Label | Meaning | Must carry |
|---|---|---|
| Root cause | the change or condition that produces the fault | proof: the fault appears and disappears with it |
| Contributing cause | a condition that let it happen, spread or stay hidden | the observation that shows it |
| Hypothesis | a possible cause, unproven | what would settle it |

While proof is missing, write `Root cause: open`, followed by the hypotheses and what was ruled out. Several causes are
normal: list each.

"Five whys" helps to push past the first symptom. It follows one chain, stops wherever the writer stops and tends to
end at a person. At each step also ask "what else had to be true?" and "how did the checks let it through?".

Describe what the system allowed. Refer to people by role in the story ("the operator"), and use logins only as
follow-up owners.

## Follow-ups

Each row is an action that starts with a verb, a check that shows it is done, and an owner. A person names or accepts
the owner. Until then write `open`. `.github/CODEOWNERS` suggests who to ask. A lesson for a skill or rule goes to
[repo:learn](../../../repo/skills/learn/SKILL.md).

## Flowchart

Add one when the failure path or the decision branches and a list is hard to follow:
[write:flowchart](../flowchart/SKILL.md).

## Check

1. The first paragraph alone tells the outcome.
2. Each claim has a source, and each cause has a label.
3. "Verified" names a command or observation made after the fix, on a stated commit.
4. Open items are visible under "Not verified" and "Follow-ups".
5. `python3 .claude/skills/write/skills/content/scripts/prose_check.py <report>` has been run.

A filled report: [example-ci-failure.md](references/example-ci-failure.md).
