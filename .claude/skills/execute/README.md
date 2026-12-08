# execute skills

Building an approved plan, checking it as CI does, reviewing it, and running work in subagents.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [execute:build](#executebuild) | [SKILL.md](skills/build/SKILL.md) |
| [execute:verify](#executeverify) | [SKILL.md](skills/verify/SKILL.md) |
| [execute:review](#executereview) | [SKILL.md](skills/review/SKILL.md) |
| [execute:delegate](#executedelegate) | [SKILL.md](skills/delegate/SKILL.md) |

## execute:build

Builds an approved plan with writer agents. The main session splits, checks and judges.

**When:** After `plan:work` approval.

**Steps**

1. Check the gate: the plan is approved and the checkout is on a work branch.
2. Record the base tree and open `progress.md`.
3. Split into parts with one owner per file, and start one writer per part. Writers write tests first.
4. Check each wave: ownership, diff, names and tests.
5. Integrate shared files and docs, run a clean ladder, then `execute:review`.

**The person:** Approves plan changes, asks for each commit and push, and runs what needs hardware.

**Outputs:** Built code and docs, a plan marked built, evidence in `test-results/evidence/<topic>/` and a rung
table.

| File | Open it |
|---|---|
| [split.md](skills/build/references/split.md) | when cutting the plan into parts and waves |
| [writer-brief.md](skills/build/references/writer-brief.md) | when starting a writer |
| [failures.md](skills/build/references/failures.md) | on a writer status, a repeated failure, a plan gap or a file outside ownership |

## execute:verify

Runs the checks as CI does, on a copy of the working tree in a ROS 2 Jazzy container.

**When:** Any code change, and any question about build or test state.

**Steps**

1. Read [docs/verification](../../../docs/verification/README.md).
2. Run `in_jazzy.py setup` once, then `ladder`, with `--clean` for the final result.
3. Read the counts: each rung is passed, failed, skipped or not run.
4. Report failures with their log, and what only hardware can show.

**The person:** Runs everything that needs hardware.

**Outputs:** A rung table tied to a tree id, with logs in `test-results/evidence/<topic>/`.

| File | Open it |
|---|---|
| [evidence.md](skills/verify/references/evidence.md) | before reporting results |
| [in_jazzy.py](../../../src/tests/tools/local/in_jazzy.py) | to set up, run the ladder, run one command, or compare trees |
| [run_checks.sh](../../../src/tests/tools/local/run_checks.sh) | to change the ladder itself; `in_jazzy.py ladder` starts it |
| [merge.sh](../../../src/tests/tools/local/merge.sh) | to change how the checkout is copied into the container |
| [Dockerfile.ci](../../../docker/Dockerfile.ci) | to change the dependency image that local checks and CI share |

## execute:review

Has a fresh reviewer judge a change against its approved plan.

**When:** After the checks pass and before a pull request.

**Steps**

1. Take the plan, the base tree and the diff.
2. Start one fresh `execute:reviewer` agent with the brief alone.
3. Send Blockers and Should fix items to the file's owner, run the ladder and review again.
4. After two rounds, bring open findings to the person.

**The person:** Gives the goal when a plan is missing, and settles disputed findings.

**Outputs:** A verdict, findings with `file:line`, a rung table and what was skipped.

| File | Open it |
|---|---|
| [reviewer-brief.md](skills/review/references/reviewer-brief.md) | when starting the reviewer |

## execute:delegate

Runs longer work in background subagents while the main thread talks, decides and checks.

**When:** Longer or parallel tasks, "use agents", or a question about agent progress.

**Steps**

1. List the pieces of work and what each waits for.
2. Brief each agent with goal, files, owned files, decisions, limits, checks and report form.
3. Start independent pieces together and show a progress table.
4. Check each returned claim, and resume a cut-off agent with a message.

**The person:** Keeps talking and deciding; their messages are the source of authority.

**Outputs:** A progress table, checked results, and notes in `test-results/evidence/<topic>/progress.md`.

## Agents

| Agent | Role |
|---|---|
| [writer](agents/writer.md) | writes one part of an approved plan inside the files it is given; started by `execute:build` |
| [reviewer](agents/reviewer.md) | judges a diff against the plan and reruns the checks; started by `execute:review` |
