---
name: review
description: >-
  A fresh reviewer judges my change against its approved plan: "review my change", before a PR. Design of
  existing code: code:design-review. A GitHub PR: git:review.
argument-hint: "[plan file] [base]"
effort: high
---

# Independent review

The reviewer has seen none of the work. It is one safeguard among tests, CI and a person's review.

## When

After the checks of [execute:verify](../verify/SKILL.md) pass, and before a pull request. Board code comes here
after its build check and [firmware:review](../../../firmware/skills/review/SKILL.md).

## Inputs

1. The approved plan. Without one, ask the person for the goal and the done check, and write them to
   `test-results/evidence/<topic>/goal.md`.
2. The base: the tree recorded when the work started, or `git merge-base HEAD origin/main`.
3. The diff:

```bash
python3 src/tests/tools/local/in_jazzy.py diff <base> --topic <topic>
```

Note the tree it prints.

## Dispatch

Start one `execute:reviewer` agent, a fresh one each time, with the brief in
[references/reviewer-brief.md](references/reviewer-brief.md). The brief holds those lines alone: writer reports,
earlier evidence and your opinion stay out.

The reviewer judges the tests against the behaviour ([test:write](../../../test/skills/write/SKILL.md)).

## Act on findings

Severity follows the [shared scale](../../../code/skills/design-review/references/rules.md#severity).

| Finding | Action |
|---|---|
| Blocker, Should fix | the file's owner fixes it, the ladder runs again, a new reviewer judges |
| Nit | record it for the person |

Two rounds, then bring the open findings to the person. A finding you dispute goes to them with both sides. The
person asks for each commit and push.

## Check

1. `in_jazzy.py sync` prints the same tree as before the review.
2. The report gives the verdict, the findings with `file:line`, the rung table and what was skipped or not run.
