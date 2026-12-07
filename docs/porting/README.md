# Porting a package

Code comes into this repo one package at a time. Nothing is written until a person has approved a plan.

| Phase | What happens | Result |
|---|---|---|
| 1. Analyse | read the old code: what it does, duplicates, design review, bugs, record its behavior | working notes, kept outside the repo |
| 2. Plan | turn the findings into one short plan | `docs/porting/<package>.md` |
| Approval | the reviewer approves, rejects or changes items, until agreed | the plan marked approved |
| 3. Implement | only the approved items, on a branch | code, tests, docs |
| Verify and review | `execute:verify`, `port:verify`, then `execute:review`; each item marked done or not, with evidence | results in the plan |
| Close | docs record the behaviour; commit and pull request when asked; a person merges; lessons go to `repo:learn` | merged package |

## Analysis first

Run these before writing the plan. Each reads the old code and leaves its notes in `../porting/<package>/`.

| Analysis | Skill | Notes |
|---|---|---|
| what it depends on, publishes and hardcodes | `port:inventory` | `inventory.md` |
| copies of the same code | `port:duplication-scan` | `duplication.md` |
| design review | `code:design-review` | `review.md` |
| bugs | `bug:hunt` | `bugs.md` |
| behaviour as it is today | `code:characterize` | `characterization.md` |

## Keep what works

Making code smaller never removes functionality. A mode, node, tool, parameter or world that does something
stays, unless the reviewer approves removing that item by name. What may go without that: duplicated code, dead
code that nothing runs, and generated or history files. When unsure whether something is used, keep it and ask.

## Approval

One approval covers the whole plan. Stop again only if something comes up that the plan does not cover, or the
plan asked for a checkpoint (for example after the structural changes of a large package). The new item is added
to the plan and approved before it is done. Small things get the same treatment, nothing is slipped in.

## The plan

About two pages. Write for someone who has not read the code. No names, links or commit ids of the old source.

- Every change gets a row, obvious fixes and deletions included. Findings that change nothing stay in the notes.
- Anything the rover would do differently goes under Behavior, bug fixes included.
- Each Check names a real test or comparison, and says when only hardware can show the result.

```markdown
# Port plan: <package>

Status: proposed | approved by <name> on <date> | built

## Summary
What it does, its main problems, how big the work is. A few sentences.

## Before and after
Nodes, topics and folders, as a small diagram or two short lists.

## Changes
### Structure
Group and package, node split, plain logic and node, decoupling, shared code, parameters, interfaces, files.

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | | | | |

### Code
Bugs, duplicates, dead code to delete, simplification. Same table, IDs C1, C2.

### Behavior
Everything the rover would do differently. Same table, IDs B1, B2. "None" if none.

## Removed
Every feature, tool or file that goes, with what it did. "None" if none.
## Stays the same
## Not doing
## Questions
Each with a recommendation.

## Result
Filled after implementing: each ID, done or not, with the evidence. What is untested on hardware.
```

Follow [the structure rules](../structure/README.md) for where things go, and prefer the least code that does the job.
