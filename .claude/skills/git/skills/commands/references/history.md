# Tags, undo, recovery and bisect

## Tags and releases

A tag names one commit. Agree on the version name with a maintainer, and tag a commit on `main`.

| When | Command | Level | Check after |
|---|---|---|---|
| list, highest version first | `git tag -n --sort=-v:refname` | read | |
| nearest tag to here | `git describe --tags` | read | |
| create an annotated tag | `git tag -a <tag> -m "<message>" <commit>` | local | `git show <tag> --no-patch` |
| publish it | `git push origin <tag>` | ask | `git ls-remote --tags origin` |
| delete locally | `git tag -d <tag>` | ask | `git tag` |
| delete on the remote | `git push origin --delete <tag>` | ask | `git ls-remote --tags origin` |
| draft a release | `gh release create <tag> --verify-tag --draft --title "<title>" --notes-file <file>` | ask | `gh release view <tag>` |

Show the release title and notes and wait for a yes. A person publishes the draft. A published tag stays where it
is: a correction gets a new version.

## Undo

Pick by whether the commit is pushed. The full table, merge commits included:
[undo](../../hygiene/references/recovery.md#undo).

| When | Command | Level | Check after |
|---|---|---|---|
| reverse a pushed commit with a new one | `git revert <hash>` | ask | `git show HEAD` |
| uncommit, keep changes staged | `git reset --soft HEAD~1` | ask | `git status -sb` |
| uncommit, keep changes unstaged | `git reset HEAD~1` | ask | `git status -sb` |
| drop commits and uncommitted edits | `git reset --hard <commit>` | ask | `git log --oneline -3` |

Before `reset --hard`, show `git status`, `git diff HEAD` and `git log --oneline <commit>..HEAD`.

## Recovery

| When | Command | Level | Check after |
|---|---|---|---|
| find where `HEAD` has been | `git reflog` | read | |
| find where a branch has been | `git reflog show <branch>` | read | |
| find unreferenced commits and files | `git fsck --lost-found` | local | read `.git/lost-found/` |
| put a found commit on a branch | `git branch rescue <hash>` | local | `git log --oneline rescue -5` |

More cases, such as a deleted file or a dropped stash: [recover](../../hygiene/references/recovery.md#recover).

## Bisect

Finds the first bad commit by halving. Run it on a clean tree, or in a [worktree](branches.md#worktree).

| When | Command | Level | Check after |
|---|---|---|---|
| start with a bad and a good commit | `git bisect start <bad> <good>` | local | git checks out a middle commit |
| mark the commit you tested | `git bisect good`, `git bisect bad` | local | git names the next one |
| skip one that cannot be tested | `git bisect skip` | local | |
| let a command decide | `git bisect run <command>` | local | prints the first bad commit |
| see the steps | `git bisect log` | read | |
| finish | `git bisect reset` | local | `git status -sb` |

For `run`, exit code 0 means good, 125 means skip, and other codes from 1 to 127 mean bad. A build failure counts
as bad unless the command returns 125. Read `git show <hash>` of the result before reporting it.
