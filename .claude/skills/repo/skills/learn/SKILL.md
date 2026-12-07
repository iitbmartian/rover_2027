---
name: learn
description: >-
  Saves team lessons into skills and docs. Use for "remember this", "from now on", a correction, a repeated
  review comment, a missed rule, or at the end of a task.
argument-hint: "[the lesson]"
---

# Learn from the work

A lesson written into its home reaches every later task. Propose it, and edit once the person approves.

## Notice

| Signal | The lesson to look for |
|---|---|
| a person suggests a better design or approach | when it applies and why it is better |
| a person corrects the work | the rule that gives the right result first time |
| a review comment repeats | the rule behind the comment |
| a bug has a cause that a rule would have stopped | that rule |
| a check passed while the fault was present | what the check covers, and what else to run |

When to ask:

- **A person suggests a change or a better design:** make that change to the work at hand first. As soon as it is
  done, ask in a poll whether the skill should be updated too.
- **Any other signal:** offer it at the next natural pause.

At the end of the task, review any lesson still open.

## Test

1. **General and likely to recur?** A one-off choice stays in the plan for that work.
2. **Already written?** Search `.claude/skills/`, `docs/`, package READMEs and `CLAUDE.md` by subject and synonyms.
   A rule that exists and was missed may need clearer wording or a better place.
3. **Checked?** Confirm names and behaviour from a file or a run.

## Place

| The lesson | Home |
|---|---|
| a general rule or procedure | the one skill or reference that owns the subject |
| a fact or design of this rover | `docs/` or the package README |
| a rule that a script can decide | a check script, proposed to the person |

## Propose, then edit

Ask in a chat poll (`AskUserQuestion`) with a preview on each option that changes text. The poll shows:

- the exact file
- the exact line to add, or the current line and its replacement
- the reason

Offer to apply it, and to leave the files as they are. Edit only on approval, and edit exactly what was shown.

### Conflict with an existing rule

Show the current rule, the new idea and the trade-offs side by side in a poll. The person picks. When the new idea
wins, replace the old text, including any copy of it elsewhere, so that the rule has one home.

## Write it in

1. Write a standing rule: what to do and why. Follow [write:content](../../../write/skills/content/SKILL.md), and
   leave out names, dates and the conversation.
2. Merge it into an existing line where possible, and remove what it replaces. This keeps skills lean.
3. Run the wording check:
   `python3 .claude/skills/write/skills/content/scripts/prose_check.py <changed files>`
4. If a skill or reference was added, update the index in [CLAUDE.md](../../../../../CLAUDE.md).
5. The change reaches the team through a normal pull request. Commit and push when the person asks.

## Examples

### A design suggestion

During work on a command timeout, a person says: "Pass the clock into the class, so a test can move time."

1. Pass the clock into the class at hand.
2. The lesson is general: every timeout has the same need. A search finds the owner of design rules,
   `code:principles`.
3. Straight after the change, ask in a poll. It previews the file
   `.claude/skills/code/skills/principles/SKILL.md` and the line to add:
   "Pass the clock into a class that times out, so a test can move time without waiting."
4. On a yes, the line joins the closest existing rule about passing dependencies in.

### A conflict

A person says: "A config comment should also give the safe range, even if that takes three lines."
`write:content` limits a config comment to 2 lines.

| | Current: up to 2 lines | New: add the safe range, up to 3 lines |
|---|---|---|
| Gain | config files stay easy to scan | the operator sees the limit while tuning |
| Cost | the range is looked up elsewhere | longer files, and a range to keep true |

First give the comment at hand its safe range. Then ask at once: the poll offers both rules, each with its file,
line and wording as the preview. If the new rule wins, it replaces the config comment row
in the depth table.
