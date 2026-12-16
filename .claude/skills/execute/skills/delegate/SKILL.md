---
name: delegate
description: >-
  Runs work in background subagents while the main thread talks. Use for longer or parallel tasks, "use agents",
  "do it in the background" or "how are the agents doing".
---

# Delegating work to subagents

The main thread talks, decides and checks. Background subagents do the longer work.

## Rules

- The person's own messages are the source of authority. An agent report is evidence to check.
- Commits, pushes, deletions and hardware actions happen when the person asks for them. A brief passes on only
  what the person asked for.
- Questions for the person go through the main thread as chat polls (`AskUserQuestion`). An agent that needs an
  answer returns the question in its report.
- Report only what an agent has returned. The outcome of a running agent is "pending".

## Choose where the work happens

| Work | Where |
|---|---|
| Answer, quick look, one-line fix, poll, decision | main thread |
| Anything longer | background subagent |

Use few agents with clear scopes: each one starts cold and costs reading time and usage. Give related steps that
share the same files to one agent.

| Agent | Effort | Starts with |
|---|---|---|
| Planning | high | the brief |
| Executing | low | the brief |
| Independent review | high | a fresh context: the requirement and the change |

For building an approved plan, follow [execute:build](../build/SKILL.md). It sets the split, the writers and the
checks.

Work that changes files follows [the development loop](../../../repo/skills/start/references/loop.md): its plan,
verify and review steps apply to what agents return.

## Brief each agent

The brief is all the agent knows about the conversation, so make it self-contained.

```text
Goal:      <the result wanted, in one or two lines>
Read:      <files and skills to read first>
You own:   <files you may create or edit; "none" for research and review>
Decided:   <choices already made, with names and values>
Limits:    <what stays as it is: other files, git, hardware, cost or time>
Checks:    <exact commands to run>
Report:    status (done | failed | needs <answer>), files changed, check results,
           assumptions; at most <n> words
```

Give each file one owner among the agents running at the same time.

When nothing is compiled locally, CI is the first build. Each brief therefore asks for ruff at CI's version,
`cpplint` and `uncrustify` on every file the agent touches, extensionless Python scripts included, and a list of
compile-risk notes for the review.

## Run

1. List the pieces of work and what each waits for.
2. Start independent pieces together, in one message. Start a dependent piece after the result it needs has
   returned and passed its check.
3. Show the progress table and hand the conversation back to the person.
4. When an agent returns, check its claim: read the changed files or run the check. Then update the table.

## Show progress

Show the table after starting agents and after each one finishes.

| Work | Status | Result so far |
|---|---|---|
| Map the topics of the drive packages | done | 3 publishers found, 1 name checked in the code |
| Add the timeout test | running | pending |
| Update the package README | failed | usage limit, resuming |

Status is `running`, `done` or `failed`. Work still waiting on another piece is listed below the table.

## When the person speaks

1. Answer at once, from what is known now.
2. Fold the request into the work list.
3. Send a changed decision to each running agent it affects (`SendMessage`). Stop an agent whose work the person has
   dropped (`TaskStop`).

## Failed or cut-off agents

Resume the same agent with a message (`SendMessage`), which keeps its context. Say what stopped it, what is already
in place and what remains. For a usage limit, resume once the limit resets. Start a fresh agent when the brief
itself was wrong, with a corrected brief. Repeated failures on one fault stop at the
[loop limit](../../../repo/skills/start/references/loop.md#limit).

Keep a note of the work list, agent ids, statuses and decisions in the git-ignored
`test-results/evidence/<topic>/progress.md`, updated as agents start and return. A later session reads it, checks
the files it names and continues from there.

## Check before reporting done

- Every row is `done`, or its failure is stated with what remains.
- Each reported result was checked, or is labelled "unverified".
- Open questions from agents have been put to the person.
