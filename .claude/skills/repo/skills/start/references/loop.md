# The development loop

A small fix and a question about the code skip steps 1 and 2.

| Step | Skill | The person | To move on | A failure goes back to |
|---|---|---|---|---|
| 1. Start | [repo:start](../SKILL.md) | states the problem | the route is chosen and names are confirmed | the person, with a poll |
| 2. Plan | [plan:work](../../../../plan/skills/work/SKILL.md) | answers polls, picks an approach, approves the skeleton | the saved plan records the approval | the questions or the approaches |
| 3. Build | [execute:build](../../../../execute/skills/build/SKILL.md) | approves plan changes | each part's tests were [written first](../../../../test/skills/write/SKILL.md) and it passes its step check on a work branch | its writer; a plan gap goes to 2 |
| 4. Verify | [execute:verify](../../../../execute/skills/verify/SKILL.md) | runs what needs hardware or other tools | every rung passed, or is listed as skipped or not run with its reason | 3 |
| 5. Review | [execute:review](../../../../execute/skills/review/SKILL.md) | settles disputed findings | every Blocker and Should fix is closed | 3, then 4 again |
| 6. Record | [write:content](../../../../write/skills/content/SKILL.md) | reads the report | docs match the built behaviour and the plan says built | 3; changed code repeats 4 and 5 |
| 7. Commit and pull request | [git:commit](../../../../git/skills/commit/SKILL.md), [git:pull-request](../../../../git/skills/pull-request/SKILL.md) | asks for each commit and push, approves posted text, merges | checks are green and a person approves | 3, also for [review comments](../../../../git/skills/review/SKILL.md) |
| 8. Learn | [repo:learn](../../../../repo/skills/learn/SKILL.md) | approves each rule change | each open lesson is placed or declined | the proposed wording |

## Other entries

| Work | Difference |
|---|---|
| bug | starts at [bug:fix](../../../../bug/skills/fix/SKILL.md), which says when step 2 applies |
| port | the [porting route](porting.md) adds analysis before step 2 and [port:verify](../../../../port/skills/verify/SKILL.md) to step 4 |
| board code | steps 4 and 5 follow the loop in [firmware:stm32-change](../../../../firmware/skills/stm32-change/SKILL.md#loop) or [firmware:esp32-change](../../../../firmware/skills/esp32-change/SKILL.md#loop), ending in a bench test by a person |

## Limit

A round is one fix followed by the checks again. **After three failed rounds on the same fault, stop and ask the
person.** Show what fails, the evidence and the options. A failed bench test counts as a round. Review findings
come to the person sooner, as [execute:review](../../../../execute/skills/review/SKILL.md#act-on-findings) sets.
