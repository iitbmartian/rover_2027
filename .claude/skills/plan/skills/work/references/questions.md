# Questions

## Topics

Mark each topic settled, open or not relevant. Ask in the order of the groups, and hold a question until the
answers it depends on are in.

| Group | Topic | Settles |
|---|---|---|
| 1 | Purpose | the problem and who has it |
| 1 | Done check | what shows the work is finished |
| 1 | Out of scope | what stays for later |
| 2 | Behaviour | start, stop, restart, normal running |
| 2 | Failure and safety | lost input, a dead node, e-stop, limits |
| 3 | Targets | which [targets](../../../../../../docs/structure/targets.md) it runs on |
| 3 | What stays or goes | existing features, files and names that change or are removed |
| 3 | Constraints | hardware, compute, date, dependencies |
| 4 | Interfaces | who sends and reads, units, rates |
| 4 | Operator settings | what a person tunes or switches |
| 4 | Team words | the name the team uses for each thing |

For firmware, also settle how the change shows on the bus or board, which sibling board projects share it, and
the bench test a person runs.

## Writing a poll

One call holds 1 to 4 questions with 2 to 4 options each. The `header` is at most 12 characters. The person can
always type their own answer.

- Each question covers one decision and makes sense on its own.
- Quote the fact that raised it.
- Put the recommended option first and mark it "(Recommended)".
- Give each option's consequence in its description.

> **Low battery**: The motor driver accepts commands at any voltage. What happens when the battery runs low?
> 1. Warn the operator (Recommended): driving continues and the operator chooses when to stop.
> 2. Lower the speed limit: the pack lasts longer, and the rover drives differently.
> 3. Stop the motors: protects the pack, and may strand the rover far from base.

## Confirming assumptions

| Assumption about | Ask |
|---|---|
| safety, rover behaviour, shared interfaces, removals, hardware | one question each |
| anything else | multi-select groups of 2 to 4: "Tick each one that is right" |

An unticked assumption returns as its own question. A single low-risk assumption gets a yes or no question.

## Unanswered polls

Only the person's answer settles an item. Ask a timed out or dismissed poll again, and keep to reading while it
is open. This holds when the tool result says to continue on your own judgement.

When the answer is "I do not know", propose a measurement or experiment. Otherwise the item stays open and
outside the build.
