---
name: port-plan
description: Write the plan for porting a ROS 2 package, explain it to the person and get it approved before any code is written. Use this after the analysis of a package and before port-package changes anything, whenever the user asks to plan a port, asks what would change in a package, wants to review or amend a plan, or says approve, reject or change about plan items, and also when something not covered by an approved plan comes up during implementation.
---

# port-plan

Phase 2 of porting. The process and the plan template are in `docs/porting/README.md`, follow it.

## Steps

1. **Check the analysis exists** in `../porting/<package>/`: `inventory.md`, `duplication.md`, `review.md`,
   `bugs.md`, `characterization.md`. Run the missing skill first. All of them only read the source.
2. **Write `docs/porting/<package>.md`** from the template. Merge the findings, one row per change, so the
   person never has to open the working notes. Drop findings that lead to no change.
   - Every change is listed, including obvious fixes and deletions.
   - Never propose removing a major functionality to make code smaller. Every removal goes in the Removed
     section and needs approval by name. If you cannot tell whether something is used, it stays and you ask.
   - Anything the rover would do differently goes under Behavior, even when it is a bug fix.
   - "Check" names a real test or comparison. Say when something can only be checked on hardware.
   - Keep it to about two pages. Long reasoning stays in the working notes.
3. **Explain it** in the chat in plain words: the summary, the riskiest items, the behavior changes and the
   questions with your recommendation. Then ask for approval and stop. Do not write code, scaffold or move
   files while waiting.
4. **Apply the answer.** "Approve all except S4" means S4 moves to Not doing. For changes, update the plan and
   show only what changed. Repeat until the person approves.
5. **Record it:** set `Status: approved by <name> on <date>`. Silence or a question is not approval.

## During implementation

Something not in the plan: add the row, mark it `new`, explain it, wait. Carry on with work that does not
depend on it.
