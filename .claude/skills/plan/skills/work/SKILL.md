---
name: work
description: >-
  Plans work with the person before code: polls, approaches, skeleton, approval. Use for a new feature, node,
  package, refactor, port or firmware change, even "just add X".
argument-hint: "[what to plan]"
effort: high
---

# Plan work for rover_2027

Settle the problem with the person, let them pick an approach, show the intended code as names, get approval,
then build.

**The gate: until the person approves the skeleton, the work is reading only.** New files, edits, scaffolding
(`rover create`) and branches come after approval. The one earlier write is a port's proposed plan
([plan-file.md](references/plan-file.md)).

Run this in the main conversation, where `AskUserQuestion` is available. Every question to the person is a poll
through that tool. The [write:content](../../../write/skills/content/SKILL.md) skill sets the wording of polls and plans.

## When to plan

| Goes straight ahead | Gets planned |
|---|---|
| typo, wording, formatting | new feature, node, package, interface or parameter |
| small fix | refactor, port, firmware change |
| question about the code | fix with more than one reasonable answer |

A **small fix** is one obvious correction that adds no new file, class, function or topic, apart from its
regression test. A small fix that changes how the rover moves gets one poll first. When the size is unclear, poll: plan it, or do it now?

## 1. Look before asking

Read what the request touches:

- [docs/structure](../../../../../docs/structure/README.md) and `CODEOWNERS`
- `contract.yaml`, launch and config files, `rover_msgs`
- similar code, its tests, and planned folders (marked by `COLCON_IGNORE`)
- code to reuse, searched as the [Reuse rules](../../../code/skills/principles/SKILL.md#reuse) say
- for a port, [docs/porting](../../../../../docs/porting/README.md) and the analysis of the old code
- the matching skill for the area, for example `ros2:interfaces` or `firmware:stm32-change`

Sort what you find into three lists.

| List | Holds | What happens to it |
|---|---|---|
| Facts | what a file shows, with the file | report them |
| Assumptions | what you believe but the files leave open | the person confirms each before use |
| Decisions | choices that belong to the person | ask |

Ask a question when the repository leaves it open and its answer changes what gets built.

## 2. Ask in rounds

Read [references/questions.md](references/questions.md) for the topics and how to write a poll. Each round:

1. Look up what the last answers raised.
2. Say in two lines what is settled and how many topics are open.
3. Send one `AskUserQuestion` call.

Rounds end when every topic is settled or marked not relevant. If the person says to move on, list the remaining
assumptions above the skeleton and name them in the approval question.

## 3. Play it back

Write at most ten lines in chat: goal, done check, out of scope, decisions. Then poll: is this the problem?

## 4. Compare approaches

Read [references/approaches.md](references/approaches.md). Show two to four approaches with what each uses, adds,
gains and costs, recommend one, and poll the person to pick. Invite their own approach in the same poll.

## 5. Propose the skeleton

**Every plan is shown as a skeleton tree and tables, with a test table.** Read
[references/skeleton.md](references/skeleton.md). Before showing it:

- Search for code that already does each job ([Reuse](../../../code/skills/principles/SKILL.md#reuse)) before naming anything new.
- Shape it on the approach the person picked, and check it against `docs/structure`.
- Place files by [code:structure](../../../code/skills/structure/SKILL.md) and shape them by [code:principles](../../../code/skills/principles/SKILL.md).
- Search the repository for clashes with each new name.
- Fill the test table: each behaviour, its [edge cases](../../../test/skills/write/references/edge-cases.md), layer
  and file.
- Check that every decision shows up as a name or a behaviour line, and every new name traces to a decision.

## 6. The gate

Post the skeleton as a chat message, then poll "Approve this skeleton?" with these options:

- Approve
- Change names or shape
- Reopen the problem

Approval is the first option, or the person saying so in words. A question, silence, a dismissed poll or
"yes, but" keeps the gate closed. After a change, show the changed lines and poll again.

The person who asked for the work approves the plan. Code owners review the pull request. Flag shared areas
(`src/interfaces`, `src/common`, `docker`, `deps`, `.github`, `tools`, root files) above the skeleton.

In a plan mode session, present the skeleton with `ExitPlanMode`, and save the plan right after approval.

## 7. Save the plan

Follow [references/plan-file.md](references/plan-file.md). A port's plan goes in `docs/porting/<package>.md`.
Every other approved plan goes in `docs/plans/YYYY-MM-DD-<topic>.md` and stays untracked. The plan holds enough for
a fresh session to build from it.

Open `docs/plans/` only when the person asks for a plan.

## 8. Build to the plan

Hand the approved, saved plan to [execute:build](../../../execute/skills/build/SKILL.md).

During the build, a new file, public name or ROS name, a removal, or a changed behaviour pauses the work that
depends on it:

1. Show the added or changed lines.
2. Poll for approval.
3. Record the addition in the plan.

## Check before handing over

1. The person approved the skeleton, and the saved plan records the approval.
2. Each decision and open assumption is in the plan.
