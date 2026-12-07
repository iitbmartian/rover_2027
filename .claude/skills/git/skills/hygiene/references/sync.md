# Branches, syncing and conflicts

## Start or update

```bash
git fetch origin
git switch <group>                     # first time: git switch -c <group> origin/main
git log --oneline HEAD..origin/<group> # teammates' commits you lack (skip if the branch is local only)
git pull --ff-only
git log --oneline origin/main..HEAD    # what the branch adds
git rebase origin/main                 # when asked
```

Commit or `git stash push -u` uncommitted work before a rebase. `git stash pop` brings it back.

## After a squash merge

`main` holds the merged work as one new commit, so the branch's old commits look unmerged and a plain rebase can
conflict with them. Find the last merged commit and show what follows it. When the person asks, replay only that:

```bash
git log --oneline origin/main..HEAD
git rebase --onto origin/main <last-merged-commit>
```

## Rejected push

A group branch can be shared. Read the other side before choosing:

```bash
git fetch origin
git log --format='%h %an %s' HEAD..origin/<branch>
```

| The remote has | Do |
|---|---|
| new work from others | show their commits and yours; when asked, `git pull --rebase` and run the checks |
| only your own commits from before a rebase | force-push with the lease below, when asked |
| both | show both sides; when asked, `git rebase origin/<branch>` first, so their commits are kept |

```bash
git push --force-with-lease --force-if-includes origin <branch>
```

The lease refuses if the remote moved since your last fetch. `--force-if-includes` also refuses if a fetched
update was never part of your branch. Tell teammates on the branch before replacing it.

## Conflicts

1. `git diff --name-only --diff-filter=U` lists the files.
2. Learn both intents: `git log --merge -p -- <file>` during a merge, `git show REBASE_HEAD` during a rebase.
3. Know the sides. `git show :2:<file>` and `:3:<file>` print them.

   | During | `ours`, `:2` | `theirs`, `:3` |
   |---|---|---|
   | merge | your branch | the branch merged in |
   | rebase, cherry-pick | the base being built on | your commit being replayed |

4. Combine both intents. Ask the author when they contradict, above all for limits, signs, timeouts and message
   fields.
5. For a binary or LFS file pick one side whole: `git restore --theirs <file>` or `--ours`.
6. Unity scenes and prefabs are YAML with object references: after resolving, a person opens the project to check.
7. `git add <file>`, build and test, then `git rebase --continue` or `git merge --continue`.

`git rebase --abort` or `git merge --abort` returns to the state before.
