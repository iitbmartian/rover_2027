---
name: build
description: >-
  Builds an approved plan with writer agents, step checks, full checks and review. Use after plan:work approval,
  or for "implement the plan" or "build it".
argument-hint: "[plan file]"
effort: high
---

# Build an approved plan

The main session leads: it splits, checks and judges, and writers write.

## When

An approved plan exists. Planning and changes to a plan belong to
[plan:work](../../../plan/skills/work/SKILL.md). A small fix, as `plan:work` defines it, is written by the main
session, with the same step check and [execute:verify](../verify/SKILL.md). A bug follows
[bug:fix](../../../bug/skills/fix/SKILL.md).

## Rules

- **Gate:** the plan says `Status: approved by <name>` and the checkout is on a work branch. Otherwise ask.
- The person asks for each commit and push.
- A person flashes, powers and moves hardware.
- Tests come first and are seen failing ([test:write](../../../test/skills/write/SKILL.md)). ruff passes.
- Writers share one checkout, one owner per file. Writers use git to read.
- A result counts for the exact tree it ran on. A later edit makes it stale.
- Report skipped and not run as what they are, apart from passed.

## Start

1. Read the plan. Note the changes already in the checkout.
2. Record the **base** tree with `in_jazzy.py sync` ([execute:verify](../verify/SKILL.md)).
3. Build and run the unit tests of the plan's packages. Record a failure that predates the work as such.
4. Open `test-results/evidence/<plan topic>/progress.md`: base tree, parts, status. A fresh session resumes from it.

For a refactor, record behaviour first with [code:characterize](../../../code/skills/characterize/SKILL.md).

## Split

Make a table: part, owned files, read files, waits for, tests. Read [references/split.md](references/split.md).
Each skeleton line is in one part and each file has one owner.

## Write

Start the writers of one wave in one message, each an `execute:writer` agent with a brief from
[references/writer-brief.md](references/writer-brief.md). A plan with one part gets one writer.

## Step check

After each wave, check the work yourself. A writer's report is a claim.

1. `in_jazzy.py diff <base> --name-only`: every changed file is within the ownership of its part. Ask the person
   about any other file.
2. Read the diff. Names match the skeleton.
3. Run the part's tests, and `ruff check` with `ruff format --check` on its Python. New tests ran and passed, the
   red run is shown, and the part's rows of the test table each have a test.

Send findings to the same writer. For failures, status codes and plan gaps, read
[references/failures.md](references/failures.md).

## Integrate

Write the shared files of the integration part, then the tracked docs (package README, `docs/`) so they describe
the built behaviour. Prose follows [write:content](../../../write/skills/content/SKILL.md).

## Verify

Run [execute:verify](../verify/SKILL.md) with `ladder --clean` on the final tree. Each rung passed, or is listed as
skipped or not run with its reason. A failure goes back to the file's owner, then the ladder runs again, within the
[loop limit](../../../repo/skills/start/references/loop.md#limit). A port then passes
[port:verify](../../../port/skills/verify/SKILL.md).

Board code is verified and reviewed in the loop of [firmware:stm32-change](../../../firmware/skills/stm32-change/SKILL.md#loop)
or [firmware:esp32-change](../../../firmware/skills/esp32-change/SKILL.md#loop).

## Review

Run [execute:review](../review/SKILL.md). Close every Blocker and Should fix.

## Record

1. Set the plan to `Status: built` and add the results. A port fills its Result section.
2. Report: the rung table, differences from the plan, what only hardware can show, and what is uncommitted.
3. The goal, decisions and rung table go in the pull request text through
   [git:pull-request](../../../git/skills/pull-request/SKILL.md), when the person asks. Commits go through
   [git:commit](../../../git/skills/commit/SKILL.md), also on request. A big change takes a
   [test report](../../../git/skills/pull-request/SKILL.md#test-report).
4. Offer any lesson through [repo:learn](../../../repo/skills/learn/SKILL.md).

## Check

- `in_jazzy.py sync` prints the tree named in the evidence.
- The changed files match the ownership table.
- Every "Done when" line of the plan has a result or a named person who runs it.
