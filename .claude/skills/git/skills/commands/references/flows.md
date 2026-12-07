# Group branch routine

The group branches named in [CONTRIBUTING.md](../../../../../../CONTRIBUTING.md) are shared, so look at teammates'
commits before rewriting. The examples use `autonomy`.

## Start

1. `git fetch --prune origin` (read)
2. `git branch -a --list "*autonomy"` (read): shows whether the branch exists.
3. Switch (local):

   | The branch | Command |
   |---|---|
   | exists here or on `origin` | `git switch autonomy`, then `git pull --ff-only` |
   | is new | `git switch -c autonomy --no-track origin/main` |

4. Check: `git status -sb`, and `git log --oneline origin/main..HEAD` for work still waiting for `main`.

## Sync

During work, to take teammates' commits and share yours.

1. `git fetch origin` (read)
2. `git log --format='%h %an %s' HEAD..origin/autonomy` (read)
3. `git pull --ff-only` (local). With commits on both sides: `git pull --rebase` (ask).
4. Commit when asked, through [git:commit](../../commit/SKILL.md) (ask).
5. Push when asked: `git push`, or `git push -u origin autonomy` the first time (ask).
6. Check: `git status -sb` shows ahead and behind `origin/autonomy`.

## Update after main moves

1. `git fetch origin` (read)
2. `git log --oneline HEAD..origin/main` (read): what arrived.
3. `git status -sb` must be clean. `git stash push -u` sets work aside (local).
4. Take teammates' commits as in Sync, then `git branch backup/autonomy` (local).
5. `git rebase origin/main` (ask). Conflicts: [steps](../../hygiene/references/sync.md#conflicts).
6. `./rover check` and `./rover test <package>`.
7. `git stash pop` if step 3 stashed.
8. When a push is asked: `git push --force-with-lease --force-if-includes origin autonomy` (ask). Tell teammates
   on the branch.
9. Check: `git log --oneline origin/main..HEAD` lists only the branch's own commits.

A teammate whose copy predates the rewrite runs `git fetch origin`, then `git rebase origin/autonomy` (ask).

## After merge

A person has merged the pull request. A squash merge puts the work on `main` as one new commit, so the old branch
commits still look unmerged.

1. `git fetch --prune origin` (read)
2. `git switch autonomy` (local), and `git pull --ff-only` if the remote branch exists.
3. `git log --oneline origin/main..HEAD` (read). Find the last commit the pull request contained:
   `gh pr view <n> --json commits` (read).
4. `git branch backup/autonomy` (local). If that name exists, pick another.
5. `git rebase --onto origin/main <last-merged-commit>` (ask). Later commits are replayed. With none, the branch
   equals `origin/main`.
6. When a push is asked: `git push --force-with-lease --force-if-includes origin autonomy` (ask). When GitHub has
   removed the remote branch: `git push -u origin autonomy`.
7. Check: `git log --oneline origin/main..HEAD` shows only unmerged work.
8. Offer to delete the backup: `git branch -D backup/autonomy` (ask).

After a merge that keeps the commits, `git merge --ff-only origin/main` (local) brings the branch up to date.
