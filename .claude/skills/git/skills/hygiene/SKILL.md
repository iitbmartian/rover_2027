---
name: hygiene
description: >-
  Fixes git state. Use for "update my branch", a rejected push, conflict, LFS pointer, .gitignore, large file,
  committed password, CRLF noise, undo or lost work.
---

# Git hygiene

Branch and commit rules: [CONTRIBUTING.md](../../../../../CONTRIBUTING.md), "Make a change". Commits: `git:commit`. Preparing a PR:
`git:pull-request`.

## Look first

```bash
git status
git branch -vv
git log --oneline --graph -15
git stash list
```

Say what the state is and what each proposed command changes.

## Who decides

Commit, push and credit lines follow the [git:commit rules](../commit/SKILL.md#rules).

These discard work or rewrite history. Run one only when the person asks for it, after showing what it affects:

| Command | Show first |
|---|---|
| `git reset --hard`, `git restore <path>` | `git status`, `git diff HEAD` |
| `git clean -fd` | `git clean -nd` |
| `git branch -D`, `git stash drop` | `git log origin/main..<branch>`, `git stash show -p <stash>` |
| `git commit --amend`, `git rebase`, `git filter-repo`, `git lfs migrate` | the commits, and whether they are pushed |
| force-push | the remote commits that would be replaced, and their authors |

Before a rewrite, keep a way back with `git branch backup/<name>`.

## Pick the topic

| Task | Read |
|---|---|
| start or update a branch, rejected push, conflict | [references/sync.md](references/sync.md) |
| meshes, textures, pointer files, large files | [references/lfs.md](references/lfs.md) |
| ignored or tracked by mistake, secret, line endings | [references/files.md](references/files.md) |
| undo, lost commit, lost file | [references/recovery.md](references/recovery.md) |

## Check

End with `git status` and the command that proves the fix, and report both. Say what stays on the remote or in
teammates' clones.
