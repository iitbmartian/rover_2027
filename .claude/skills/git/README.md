# git skills

Commits, pull requests, issues, reviews and a healthy repository. Commit and push happen on the person's request,
and a person merges, approves and closes.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [git:commit](#gitcommit) | [SKILL.md](skills/commit/SKILL.md) |
| [git:pull-request](#gitpull-request) | [SKILL.md](skills/pull-request/SKILL.md) |
| [git:review](#gitreview) | [SKILL.md](skills/review/SKILL.md) |
| [git:issue](#gitissue) | [SKILL.md](skills/issue/SKILL.md) |
| [git:hygiene](#githygiene) | [SKILL.md](skills/hygiene/SKILL.md) |
| [git:commands](#gitcommands) | [SKILL.md](skills/commands/SKILL.md) |

## git:commit

Makes commits and their messages.

**When:** "Commit this", a commit message, a gitmoji, an amend or a fixup.

**Steps**

1. Split into steps that make sense alone.
2. Stage by path and read the whole staged diff.
3. Write a gitmoji and imperative subject.
4. Read the message for credit lines, commit, and read it again.

**The person:** Asks for each commit, push and history rewrite.

**Outputs:** Local commits reported with hashes, or a message draft.

## git:pull-request

Opens and updates a pull request.

**When:** "Open a PR", "push it" or "is my PR green".

**Steps**

1. Read the whole change and split by purpose.
2. Bring check and review results up to date.
3. Describe from the diff and the plan, using the template.
4. Show the exact text, poll, then post.
5. Report checks and review status.

**The person:** Approves posted text, asks for pushes and merges.

**Outputs:** A pull request that a reviewer can follow, and its status.

| File | Open it |
|---|---|
| [description.md](skills/pull-request/references/description.md) | when writing the body, with a filled example |
| [splitting.md](skills/pull-request/references/splitting.md) | when a change holds more than one purpose |
| [gh.md](skills/pull-request/references/gh.md) | to set up `gh`, or when it is absent |

## git:review

Reviews a GitHub pull request, and handles review comments received.

**When:** "Review PR 42" or "address the review comments".

**Steps**

1. Fetch and read the diff and earlier threads.
2. Run the checks in a separate worktree.
3. Judge with `code:design-review` and mark each comment by severity.
4. Show the text, poll, post.
5. For received comments, group them, fix what is agreed and draft replies.

**The person:** Approves posted text and chooses request changes; approves and merges on GitHub.

**Outputs:** A posted comment review, or fixes and replies.

| File | Open it |
|---|---|
| [threads.md](skills/review/references/threads.md) | to list unresolved threads and post line comments |

## git:issue

Files and triages GitHub issues.

**When:** "File a bug", a feature request, triage, or the status of an issue.

**Steps**

1. Search for an existing issue.
2. Draft from the repository's template with exact facts.
3. Use labels and assignees that the repository returns.
4. Show the text, poll, post.

**The person:** Approves each post and closes issues.

**Outputs:** A posted issue or comment, or a triage table.

## git:hygiene

Fixes git state: stale branch, rejected push, conflict, LFS, ignored files, secrets or lost work.

**When:** Something about the repository state is wrong.

**Steps**

1. Look first with status, branches, log and stash.
2. Open the matching reference and say what each command changes.
3. Show what a rewriting command affects, and keep a backup branch.
4. Prove the fix.

**The person:** Asks for anything that discards work or rewrites history.

**Outputs:** A repaired state with the command that proves it.

| File | Open it |
|---|---|
| [sync.md](skills/hygiene/references/sync.md) | to start or update a branch, or for a rejected push or conflict |
| [lfs.md](skills/hygiene/references/lfs.md) | for meshes, pointer files and large files |
| [files.md](skills/hygiene/references/files.md) | for ignore rules, secrets and line endings |
| [recovery.md](skills/hygiene/references/recovery.md) | to undo, or find a lost commit or file |

## git:commands

Looks up and runs any git command, each with a level: read, local or ask.

**When:** "How do I ... in git", or the group branch routine.

**Steps**

1. Look first with `git status -sb`.
2. Find the task, open its reference and say what changes.
3. Run it, run its check and report what is still local.

**The person:** Asks for every command at the ask level.

**Outputs:** The command run and checked.

| File | Open it |
|---|---|
| [setup.md](skills/commands/references/setup.md) | for identity, settings and SSH keys |
| [remote.md](skills/commands/references/remote.md) | for clone, fetch, pull, push and `gh` |
| [inspect.md](skills/commands/references/inspect.md) | to look and search |
| [changes.md](skills/commands/references/changes.md) | to stage, restore, move, stash and clean |
| [branches.md](skills/commands/references/branches.md) | to switch, merge, rebase, cherry-pick, worktree and submodule |
| [history.md](skills/commands/references/history.md) | for tags, undo, recovery and bisect |
| [flows.md](skills/commands/references/flows.md) | for the group branch routine |
| [windows.md](skills/commands/references/windows.md) | for line endings, long paths and the executable bit |
