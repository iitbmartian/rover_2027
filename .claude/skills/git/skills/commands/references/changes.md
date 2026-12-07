# Add, restore, move, remove, stash and clean

## Stage and unstage

| When | Command | Level | Check after |
|---|---|---|---|
| stage files | `git add <path> ...` | local | `git diff --staged --stat` |
| stage chosen hunks (the person, interactive) | `git add -p <path>` | local | `git diff --staged` |
| stage edits and deletions of tracked files | `git add -u <path>` | local | `git status -sb` |
| unstage, keeping the edit | `git restore --staged <path>` | local | `git status -sb` |
| discard an unstaged edit | `git restore <path>` | ask | `git diff <path>` is empty |
| take a file from another commit | `git restore --source=<commit> -- <path>` | ask | `git diff <path>` |

`git restore <path>` and `--source` overwrite the working file. Show `git diff <path>` first: an unstaged edit is
gone for good. Committing: [git:commit](../../commit/SKILL.md).

## Move and remove

| When | Command | Level | Check after |
|---|---|---|---|
| rename or move | `git mv <old> <new>` | local | `git status -sb` shows `R` |
| delete a tracked file | `git rm <path>`, `-r` for a folder | local | `git status -sb` shows `D` |
| stop tracking, keep the file | `git rm --cached <path>` | local | `git ls-files <path>` is empty |

`git rm` refuses a file with uncommitted changes. `-f` overrides that and is **ask**. Untracking affects
teammates: [ignored files](../../hygiene/references/files.md#why-is-it-ignored-or-tracked).

## Stash

| When | Command | Level | Check after |
|---|---|---|---|
| set work aside, new files included | `git stash push -u -m "<note>"` | local | `git stash list` |
| set aside some paths | `git stash push -m "<note>" -- <path>` | local | `git status -sb` |
| list and read | `git stash list`, `git stash show -p stash@{0}` | read | |
| bring back and keep the entry | `git stash apply stash@{0}` | local | `git status -sb` |
| bring back and remove the entry | `git stash pop` | local | `git stash list` |
| open it on a new branch | `git stash branch <name> stash@{0}` | local | `git status -sb` |
| delete one or all | `git stash drop stash@{0}`, `git stash clear` | ask | `git stash list` |

A `pop` that conflicts keeps the entry.

## Clean

| When | Command | Level | Check after |
|---|---|---|---|
| preview untracked files and folders | `git clean -nd` | read | |
| preview ignored files too | `git clean -ndx` | read | |
| delete the previewed untracked files | `git clean -fd` | ask | `git status -sb` |
| delete ignored files too | `git clean -fdx` | ask | `git status -sb --ignored` |

Cleaned files are gone for good, so show the preview first. `-x` also removes `.env`, local settings and checkouts
under ignored folders. A path narrows it: `git clean -fd -- <path>`.
