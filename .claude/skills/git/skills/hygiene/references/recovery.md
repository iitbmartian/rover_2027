# Undo and recovery

## Undo

| To undo | Command | Effect |
|---|---|---|
| staging | `git restore --staged <path>` | keeps the edit |
| an uncommitted edit | `git restore <path>` | **the edit is gone for good** |
| the last commit, unpushed | `git reset --soft HEAD~1` | keeps changes staged |
| a message or a forgotten file, unpushed | `git commit --amend` | new commit hash |
| a pushed commit | `git revert <commit>` | new commit, history kept |
| a merged PR | `git revert <squash commit>` on a branch, then a PR | `main` changes through review |
| a merge commit | `git revert -m 1 <commit>` | keeps the first parent's side |

All but unstaging run when the person asks, after showing what they change. `git stash push -u` sets work aside safely when unsure.

## Recover

| Lost | Find it | Bring it back |
|---|---|---|
| commits after reset, rebase or amend | `git reflog` | `git branch rescue <hash>` |
| a deleted branch | `git reflog`, look for its last checkout or commit | `git branch <name> <hash>` |
| a file removed in a commit | `git log --diff-filter=D --oneline -- <path>` | `git restore --source=<commit>~1 -- <path>` |
| a dropped stash, or staged work lost to a reset | `git fsck --lost-found` | `git stash apply <hash>`, or read `.git/lost-found/` |

Recover onto a new branch and compare before moving the old one. The reflog is local and expires, and edits that
were never staged or stashed are outside git: check the editor's local history.
