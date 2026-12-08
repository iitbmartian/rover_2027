# Clone, remotes, fetch, pull, push and gh

## Clone and remote

| When | Command | Level | Check after |
|---|---|---|---|
| first copy, HTTPS | `git clone https://github.com/iitbmartian/rover_2027.git` | local | `git lfs ls-files`, then `tools/rover setup` |
| first copy, SSH | `git clone git@github.com:iitbmartian/rover_2027.git` | local | same |
| list remotes | `git remote -v` | read | |
| inspect one, with its branches | `git remote show origin` | read | |
| see remote refs and their hashes | `git ls-remote origin` | read | |
| add a fork or second remote | `git remote add <name> <url>` | local | `git remote -v` |
| change a URL, such as HTTPS to SSH | `git remote set-url origin <url>` | local | `git fetch origin` |
| rename or remove a remote | `git remote rename <old> <new>`, `git remote remove <name>` | local | `git remote -v` |

## Fetch and pull

| When | Command | Level | Check after |
|---|---|---|---|
| learn what is new, keeping your files | `git fetch --prune origin` | read | `git branch -vv` shows ahead and behind |
| take new commits when you have none of your own | `git pull --ff-only` | local | `git log --oneline -5` |
| take new commits under your unpushed ones | `git pull --rebase` | ask | `git log --oneline @{u}..` |

`--ff-only` stops when both sides have commits. Show both sides, then follow
[rejected push](../../hygiene/references/sync.md#rejected-push).

## Push

A push publishes. Show the target and `git log --oneline @{u}..` (`origin/main..` for a new branch) first.

| When | Command | Level | Check after |
|---|---|---|---|
| rehearse | `git push --dry-run origin <branch>` | read | |
| first push of a branch | `git push -u origin <branch>` | ask | `git branch -vv` |
| later pushes | `git push` | ask | `git status -sb` shows level with the remote |
| replace the branch after a rebase | `git push --force-with-lease --force-if-includes origin <branch>` | ask | `git log --oneline origin/<branch> -5` |
| publish one tag | `git push origin <tag>` | ask | `git ls-remote --tags origin` |
| delete a remote branch or tag | `git push origin --delete <name>` | ask | `git ls-remote origin` |

A force push takes the lease form above, on a group branch only, after
[reading what it replaces](../../hygiene/references/sync.md#rejected-push). `main` changes through pull requests.

## gh

Install, login and work without `gh`: [gh.md](../../pull-request/references/gh.md). Before posting anything (PR,
issue, comment, release), show the exact text and wait for a yes.

| When | Command | Level | Rules |
|---|---|---|---|
| clone | `gh repo clone iitbmartian/rover_2027` | local | |
| open the repository page | `gh browse` | read | |
| my PRs, one PR, its diff and checks | `gh pr status`, `gh pr view <n>`, `gh pr diff <n>`, `gh pr checks <n>` | read | [git:pull-request](../../pull-request/SKILL.md) |
| check out a PR | `gh pr checkout <n>` | local | [git:review](../../review/SKILL.md) before running its code |
| open or edit a PR | `gh pr create`, `gh pr edit <n>` | ask | [git:pull-request](../../pull-request/SKILL.md) |
| find or read issues | `gh issue list`, `gh issue view <n>` | read | [git:issue](../../issue/SKILL.md) |
| file or comment on an issue | `gh issue create`, `gh issue comment <n>` | ask | [git:issue](../../issue/SKILL.md) |
| comment review on a PR | `gh pr review <n> --comment --body-file <file>` | ask | [git:review](../../review/SKILL.md) |
| CI runs and failing logs | `gh run list`, `gh run view <id> --log-failed` | read | |
| run failed CI jobs again | `gh run rerun <id> --failed` | ask | |
| releases | `gh release list`, `gh release view <tag>` | read | [releases](history.md#tags-and-releases) |

A person merges, approves and closes.
