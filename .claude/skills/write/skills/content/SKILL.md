---
name: content
description: >-
  Style for prose and names. Use when naming or renaming anything, or writing a README, doc, comment, log
  message, SKILL.md, commit or PR text.
---

# Writing for rover_2027

This covers prose in files and in git or GitHub text. Apply it to every paragraph you add or touch.

## Core rules

1. Name the reader and the content type before writing. The depth table sets what goes in.
2. State what is true or what to do.
3. Write for a person who joins next year and has only the repository.
4. Describe the present.
5. Take names, numbers and units from the code or a run.
6. **Write without em dashes, everywhere:** files, code comments, log messages, commit, PR, issue and review text,
   and replies. Use a full stop, a comma, a colon or parentheses. En dashes and ` -- ` as punctuation follow the
   same rule. `scripts/prose_check.py` reports them.
7. **Say only what the reader cannot already see.** Cut words that restate what the layout, the table or the context
   shows. A heading names its subject: "What changed", where a table below already lists folders and files. The
   same goes for captions, column titles, file names, commit text and replies.

## Depth: pick the content type first

A fact goes in when this reader needs it to act, decide or stay safe. Other facts stay in the code or get a link.
Check the code or ask a person when a required part is still unknown.

| Content | Reader | Contains, in order | Length |
|---|---|---|---|
| Code comment | person editing the line | reason, unit, sign or hazard | 1 line, up to 3 |
| Config comment | operator tuning | meaning, unit, reason for a surprising value | up to 2 lines |
| Docstring | caller | formats and examples: `write:code-docs` skill | 1 line, up to 5 |
| Log or error message | operator during a run | event, value, next action | 1 sentence |
| Planned package README | person seeking the feature | purpose, status | 3 to 5 lines |
| Package README | person running or changing it | usage, what all, debugging, where things are, tests: [template](../code-docs/references/readme.md) | 30 to 100 lines, extra goes to `docs/` |
| Docs page | person with one question | answer, then steps or table, then reasons | up to 120 lines |
| Plan or design | person approving | summary, changes with reasons, risks, questions | up to 3 pages |
| SKILL.md | assistant at work | when, steps, check | up to 150 lines |
| Commit subject | person scanning history | gitmoji, imperative | 72 characters |
| PR description | reviewer | what and why, changes, reading order, risks, tests run | PR template, a few lines for a small fix, scaled to the change |

## Wording

### R1. State what is true or what to do

Name the actual behaviour: refuses, holds, stays at zero, runs only when.

> The motor driver holds zero output until the first command arrives.

### R2. Write for the file's reader

A fact learned in conversation goes in as a fact with its technical reason. The conversation keeps the request,
the approval and the account of your work.

> Also in the package, unused today: the current logger.

### R3. Describe the present

History goes in the commit message. A heading names what the section holds today.

**Remove what a fix makes stale, in the same change.** When something is fixed, proven or done, delete the warnings,
setup instructions, open items, "not yet" rows and workarounds that described it, in docs, READMEs, skills, comments
and the pull request text. Search for them before calling the work done.

> Motor drivers

Porting plans and test logs are records: they keep dated decisions and measurements with their reasons.

### R4. Lead with what the thing is, in literal words

> The command side of the motors: it turns speed commands into bus frames.

### R5. One idea per sentence

Keep a sentence to about 25 words. Join ideas with full stops, and use commas or colons inside a sentence.

> Wall time: the command timeout expires on this clock.

### R6. Give each fact one home

Explain it where the reader meets it first and link to it from elsewhere. Write a warning once, where the reader
acts on it.

### R7. Match shape to content

| Content | Shape |
|---|---|
| reasons | sentences |
| steps | numbered list |
| parallel facts | table, one short fact per cell |
| a flow with branches, or order across parts (README, docs page) | coloured flowchart ([write:flowchart](../flowchart/SKILL.md)), with the facts also in words |

Move a long cell's detail into sentences below the table.

### R8. Be specific and checked

Label an unchecked claim "unverified". Delete a sentence that would fit any project's README.

## Names

Read [references/naming.md](references/naming.md) before naming or renaming a file, folder, document, package,
node, class, function or branch.

## Warnings, limits and gaps

Keep every fact, condition and level of severity. Quote error messages, log lines and identifiers verbatim.
A hardware warning has three parts in this order: hazard, consequence, action.

Read [references/hard-cases.md](references/hard-cases.md) before writing a warning, a safety limit, a test status,
a known gap, a prohibition or a refusal.

## Editing existing prose

Read [references/rewrites.md](references/rewrites.md) for worked pairs.

## Check the draft once

1. The content type and reader are clear, the required parts are present and the length fits the row.
2. Each claim traces to code or a run.
3. Each sentence makes sense to the next year's reader.
4. Each negative sentence is rewritten, with facts and severity compared against the original.
5. The reader would miss every remaining sentence.

Then run the checker:

```bash
python3 .claude/skills/write/skills/content/scripts/prose_check.py              # lines added since HEAD
python3 .claude/skills/write/skills/content/scripts/prose_check.py README.md    # whole files or folders
python3 .claude/skills/write/skills/content/scripts/prose_check.py - < draft.md # commit or PR text
```

A test name reads as a sentence ([test names](../../../test/skills/write/references/naming.md)). Python style is
ruff's job.

Its findings are leads. Judge each one: a quoted message or an identifier stays as written.
