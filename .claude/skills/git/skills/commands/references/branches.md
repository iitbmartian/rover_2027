# Branches, merge, rebase, cherry-pick, worktree and submodule

## Branch and switch

| When | Command | Level | Check after |
|---|---|---|---|
| list with upstream, ahead and behind | `git branch -vv`, `-a` adds remote ones | read | |
| change branch | `git switch <branch>` | local | `git status -sb` |
| go back to the previous branch | `git switch -` | local | `git status -sb` |
| new branch from `main` | `git switch -c <name> --no-track origin/main` | local | `git log --oneline -1` |
| look at an old commit or tag | `git switch --detach <commit>` | local | `git switch -` returns |
| rename a local branch | `git branch -m <old> <new>` | local | `git branch -vv` |
| set the upstream | `git branch -u origin/<branch>` | local | `git branch -vv` |
| find merged branches | `git branch --merged origin/main` | read | |
| delete a merged branch | `git branch -d <name>` | ask | `git branch` |
| delete an unmerged branch | `git branch -D <name>` | ask | note the printed hash |

Show `git log origin/main..<name>` before deleting. `--no-track` keeps a new branch from taking `origin/main` as
its upstream.

## Merge and rebase

| When | Command | Level | Check after |
|---|---|---|---|
| preview whether a merge conflicts | `git merge-tree --write-tree HEAD origin/main` | read | exit code 1 means conflicts |
| move forward only | `git merge --ff-only <branch>` | local | `git log --oneline -3` |
| join two histories | `git merge <branch>` | ask | `git log --graph --oneline -10` |
| replay my commits on new `main` | `git rebase origin/main` | ask | `git log --oneline origin/main..HEAD` |
| same, with uncommitted work | `git rebase --autostash origin/main` | ask | `git status -sb` |
| replay only the commits after a point | `git rebase --onto origin/main <commit>` | ask | `git log --oneline origin/main..HEAD` |
| list conflicted files | `git diff --name-only --diff-filter=U` | read | |
| continue after resolving | `git rebase --continue`, `git merge --continue` | ask | `git status` |
| give up and return | `git rebase --abort`, `git merge --abort` | ask | `git status` |

The team rebases on `origin/main`. Resolve conflicts by
[these steps](../../hygiene/references/sync.md#conflicts): `ours` and `theirs` swap meaning during a rebase.
`--abort` drops the resolutions made so far. Squashing and reordering:
[splitting](../../pull-request/references/splitting.md).

## Cherry-pick

For one fix that another group branch needs before it reaches `main`.

| When | Command | Level | Check after |
|---|---|---|---|
| see which commits `main` lacks | `git cherry -v origin/main` | read | `+` marks a missing patch |
| copy a commit, recording its source | `git cherry-pick -x <hash>` | ask | `git show --stat HEAD` |
| copy a range, `<a>` excluded | `git cherry-pick -x <a>..<b>` | ask | `git log --oneline -5` |
| continue after resolving, or give up | `git cherry-pick --continue`, `--abort` | ask | `git status` |

## Worktree

A second folder on another branch, sharing one repository. Use it to review or test while your edits stay put.

| When | Command | Level | Check after |
|---|---|---|---|
| add one for a branch | `git worktree add <folder> <branch>` | local | `git worktree list` |
| add one to look at a commit | `git worktree add --detach <folder> <commit>` | local | `git worktree list` |
| list | `git worktree list` | read | |
| remove | `git worktree remove <folder>` | ask | `git worktree list` |
| remove with changes inside | `git worktree remove --force <folder>` | ask | `git worktree list` |
| forget folders deleted by hand | `git worktree prune -v` | local | `git worktree list` |

Put the folder outside the repository. A branch is checked out in one worktree at a time. `remove` also deletes
ignored files in that folder, such as build output and `.env`.

## Submodule

Another repository pinned at one commit. Dependencies of this project are pinned under `deps/`, so a new submodule
is a shared change to agree on first.

| When | Command | Level | Check after |
|---|---|---|---|
| see pins | `git submodule status` | read | `-` uninitialised, `+` differs from the pin |
| fetch after clone or pull | `git submodule update --init --recursive` | local | `git submodule status` |
| follow a changed URL | `git submodule sync --recursive` | local | `git submodule update --init` |
| add one | `git submodule add <url> <path>` | local | `git diff --staged` |
| move the pin | switch commits inside the submodule, then `git add <path>` | local | `git diff --staged --submodule` |
| empty a checkout | `git submodule deinit <path>` | ask | `git submodule status` |
| remove from the repository | `git rm <path>` | ask | `git diff --staged` |

`update` leaves the submodule on a detached commit. Switch to a branch there before editing.
