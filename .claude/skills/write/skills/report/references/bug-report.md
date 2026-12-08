# Bug report

A bug found by testing code goes in `bugs.md` as [bug:hunt](../../../../bug/skills/hunt/SKILL.md#report) sets. A bug
to track for the team is a GitHub issue: [git:issue](../../../../git/skills/issue/SKILL.md) covers searching first,
the title, redaction and posting.

Keep the headings of [bug.md](../../../../../../.github/ISSUE_TEMPLATE/bug.md). One report holds one problem, and the
reproduce steps are the shortest ones that still show it.

```markdown
**Package and machine** (jetson, nuc, laptop, sim):
<package, machine, commit hash, versions that matter>

**What happened:**
<Summary first: the symptom in one sentence. Then impact and how often: every time, or 3 of 10 runs.
First seen <date>, last known good <commit or "unknown">.>

**What you expected:**
<Behaviour, with the file or document that states it.>

**How to reproduce** (commands, launch file, bag name):
1. <step>

**Logs:**
<Verbatim lines in a code block.>

Cause: <proven, hypothesis (what would settle it) or open>
Workaround: <what works today, or none>
Not checked: <machines, targets or versions left untried>
```

The fix, its verification and the owner are added through the pull request and the issue's assignee.
