---
name: design-review
description: >-
  Checks existing code against design and safety rules: "audit this package", "is this code ok", "SOLID". My
  change against its plan: execute:review. A GitHub PR: git:review.
argument-hint: "[package, path or diff]"
---

# Design review

Judge code against the repository's rules, look for defects and hand back a ranked list. Code and monorepo stay
as they are: a later change applies the fixes. The one file written is the report.

## Scope

| Review of | Read | Report goes |
|---|---|---|
| old source before a port | the fresh clone under `../sources/`, at the commit in `inventory.md`. Run [port:inventory](../../../port/skills/inventory/SKILL.md) first if it is missing | `../porting/<package>/review.md` |
| a package in `src/` | the whole package and its suite | chat, or the file above on request |
| a diff or branch | `git diff main...HEAD`, `git diff HEAD` and untracked files | chat |

In a diff review, read each changed file in full and the callers of what changed. Rank findings the diff causes,
and list older ones separately. The built-in `/code-review` adds a general correctness pass.

Old source names, URLs and commit ids stay in `../porting/`.

## Read

1. Read `inventory.md` and `duplication.md` when they exist, then [references/rules.md](references/rules.md).
2. Read the entry point node, the logic it calls, then launch and config files. A scan only points to places.

## Findings

Each finding holds:

- id and severity
- the rule it breaks
- `path:line`
- what is wrong, with the evidence, in one or two sentences
- the concrete fix
- handling

| Handling | Applies to |
|---|---|
| `fix` | one obvious correction: formatting, dead or unused code, hardcoded names |
| `question` | a decision with more than one answer |

`fix` also covers unused dependencies, hardcoded device or frame names and bugs with one correct behaviour.
`question` covers moving or splitting a package, a new or changed message or topic, and a change to what is
computed. It also covers a value that alters how the rover moves.

Handling is a recommendation. Each change waits for the person's approval through
[plan:work](../../../plan/skills/work/SKILL.md).

## Severity

Use the guide in [references/rules.md](references/rules.md#severity). Judgement:

- A few findings that matter serve better than many. Leave to the formatter what it fixes.
- Recommend an interface where [solid.md](../principles/references/solid.md#composition-interfaces-and-inheritance)
  calls for one. Over-abstraction is a defect.
- When only hardware or a sim run can tell whether behaviour is a bug, mark it `question` and name that test.
- Judge simulation-only tools less strictly, and check that rover code stays independent of them.

## Report

1. Summary: what the code is like and the three issues that matter most.
2. Findings table, sorted by severity.
3. Each `question` with a recommended answer and the alternative.
4. What is good here, in one or two lines, so a port keeps it.

Reply in a few lines: counts by severity, the questions, where the report is.
