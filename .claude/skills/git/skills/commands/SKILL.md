---
name: commands
description: >-
  Runs any git command for the team. Use for "how do I ... in git", clone, log, blame, stash, switch, merge,
  tag, cherry-pick, bisect, worktree, SSH keys or a group branch routine.
---

# Git commands

Find the task below, open its reference, run the command, then run the check beside it. Branch rules:
[CONTRIBUTING.md](../../../../../CONTRIBUTING.md), "Make a change". Wording of messages: `write:content`.

## Levels

Every command in the references carries one.

| Level | Covers | Run it |
|---|---|---|
| **read** | looks, searches, `fetch` | freely |
| **local** | changes files, the index, refs or settings and keeps all work | when it serves the person's request |
| **ask** | history, the remote or lost work | only when the person's current request asks, after showing what it affects |

**ask** covers commit, push, amend, merge commits, rebase, cherry-pick, revert, reset, clean, force, and deleting
a branch, tag or stash.

- A request to commit covers the commit. A push is a separate request.
- Merging, approving and closing on GitHub are done by a person.
- Commit messages, tags and release notes follow the [credit line rule](../commit/SKILL.md#rules): the text is the
  person's own, with no AI credit line.
- Before a rewrite, keep a way back: `git branch backup/<name>`.

## I want to

| I want to | Command | Level | Details |
|---|---|---|---|
| set my name and email | `git config user.email <email>` | local | [setup](references/setup.md) |
| use SSH or a second account | `ssh-keygen -t ed25519` | local | [SSH](references/setup.md#ssh-keys) |
| get the repository | `git clone <url>` | local | [remote](references/remote.md) |
| see what changed on GitHub | `git fetch --prune origin` | read | [remote](references/remote.md) |
| get teammates' commits | `git pull --ff-only` | local | [remote](references/remote.md) |
| see my state | `git status -sb` | read | [inspect](references/inspect.md) |
| see my edits | `git diff`, `git diff --staged` | read | [inspect](references/inspect.md) |
| find who changed a line | `git blame -L <a>,<b> <file>` | read | [search](references/inspect.md#search) |
| find text, now or in history | `git grep <text>`, `git log -S <text>` | read | [search](references/inspect.md#search) |
| stage or unstage | `git add <path>`, `git restore --staged <path>` | local | [changes](references/changes.md) |
| throw away an edit | `git restore <path>` | ask | [changes](references/changes.md) |
| rename or remove a file | `git mv`, `git rm` | local | [changes](references/changes.md) |
| set work aside | `git stash push -u -m <note>` | local | [stash](references/changes.md#stash) |
| delete untracked files | `git clean -nd`, then `-fd` | ask | [clean](references/changes.md#clean) |
| commit or amend | [git:commit](../commit/SKILL.md) | ask | |
| change branch | `git switch <branch>` | local | [branches](references/branches.md) |
| bring in `main` | `git rebase origin/main` | ask | [flow](references/flows.md#update-after-main-moves) |
| solve a conflict | [conflict steps](../hygiene/references/sync.md#conflicts) | local | [merge](references/branches.md#merge-and-rebase) |
| copy one commit here | `git cherry-pick -x <hash>` | ask | [cherry-pick](references/branches.md#cherry-pick) |
| work on two branches at once | `git worktree add <folder> <branch>` | local | [worktree](references/branches.md#worktree) |
| use a submodule | `git submodule update --init --recursive` | local | [submodule](references/branches.md#submodule) |
| mark a version or release | `git tag -a <tag>` | local | [tags](references/history.md#tags-and-releases) |
| undo a pushed commit | `git revert <hash>` | ask | [undo](references/history.md#undo) |
| undo a local commit | `git reset --soft HEAD~1` | ask | [undo](references/history.md#undo) |
| find lost work | `git reflog` | read | [recovery](references/history.md#recovery) |
| find the commit that broke it | `git bisect start <bad> <good>` | local | [bisect](references/history.md#bisect) |
| store a mesh or large file | [LFS](../hygiene/references/lfs.md) | local | |
| publish my commits | `git push` | ask | [push](references/remote.md#push) |
| use GitHub from the terminal | `gh` | per command | [gh](references/remote.md#gh) |
| fix line endings, long paths or `chmod` | `git config`, `git update-index` | local | [Windows](references/windows.md) |

## Group branch routine

[references/flows.md](references/flows.md) has the worked steps: start, sync, update after `main` moves, after
merge.

## Check

1. Look first: `git status -sb` and `git branch -vv`.
2. Say what the command changes. For **ask**, show the commits or files it affects.
3. Run it, run its check, and report the result. Say what is still only local.

For a command beyond these tables, read `git help <command>` or [git-scm.com/docs](https://git-scm.com/docs), then
give it a level from the table above.
