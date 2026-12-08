# Saved plan

| Work | Plan lives in | In git |
|---|---|---|
| porting a package | `docs/porting/<package>.md` only | committed |
| everything else | `docs/plans/YYYY-MM-DD-<topic>.md` | untracked |

An untracked plan stays on one machine, and `git clean -x` removes it. After the work is built, record what was done
in tracked documentation under `docs/` or in the package README.

## Porting plan

Follow the template and approval steps in [docs/porting/README.md](../../../../../../docs/porting/README.md), with two
points for this skill:

- Add a `## Skeleton` section after "Before and after", holding the names-only [skeleton](skeleton.md) and its test table.
- Write the file with `Status: proposed` once the problem is played back. At approval, set
  `Status: approved by <name> on <date>`.

The person who asked for the port is its approver. At the gate, say in chat the summary, the riskiest items, the
behaviour changes and each question with your recommendation.

## Template for other work

Save it after approval.

```markdown
# Plan: <topic>

Status: approved by <name> on <date> | built | replaced by <file>

## Goal
## Done when
Checks to run, and what only hardware can show.
## Out of scope
## Approaches
The comparison table, the one picked and why.
## Decisions
Question, answer, reason. Include open items and unconfirmed assumptions.
## Nouns
Name and a one line meaning.
## Skeleton
The tree and tables, as approved.
## Tests
Behaviour, edge cases, layer, file.
## Stages
For staged work.
## Added after approval
Date, lines added or changed, reason.
```
