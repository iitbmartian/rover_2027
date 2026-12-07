# Look and search

All commands here are **read**, and their output is the check. `git --no-pager <command>` prints straight through.

## State and differences

| When | Command |
|---|---|
| branch, staged, edited, untracked | `git status -sb` |
| edits still unstaged | `git diff` |
| what the next commit holds | `git diff --staged` |
| all uncommitted work in tracked files | `git diff HEAD` |
| what my branch adds to `main` | `git diff --stat origin/main...HEAD` |
| two commits or branches directly | `git diff <a> <b> -- <path>` |
| renames across a change | `git diff --name-status -M <a> <b>` |
| whitespace errors | `git diff --check` |

Three dots compare with the common ancestor. Two names compare the two tips.

## History

| When | Command |
|---|---|
| recent commits as a graph | `git log --oneline --graph --all -20` |
| commits I have and `main` lacks | `git log --oneline origin/main..HEAD` |
| teammates' commits I lack | `git log --format='%h %an %s' HEAD..@{u}` |
| by author or date | `git log --author=<name> --since="2 weeks ago"` |
| one file, across renames | `git log --follow -p -- <path>` |
| commit counts by author | `git shortlog -sn origin/main` |
| one commit | `git show <hash>`, `--stat` for the files |
| a file as it was | `git show <commit>:<path>` |
| a branch before and after a rebase | `git range-diff origin/main <old-tip> HEAD` |

## Search

| When | Command |
|---|---|
| text in tracked files | `git grep -n <text> -- <path>` |
| text in another branch | `git grep -n <text> origin/main` |
| commits that added or removed this text | `git log -S '<text>' --oneline` |
| commits whose changed lines match a pattern | `git log -G '<regex>' -p` |
| commit messages | `git log -i --grep=<word> --all` |
| history of some lines | `git log -L <start>,<end>:<path>` |
| history of a function | `git log -L :<function>:<path>` |
| who last changed each line | `git blame -w -C -L <start>,<end> <path>` |
| the commit that deleted a file | `git log --diff-filter=D --oneline -- <path>` |
| branches or tags holding a commit | `git branch -a --contains <hash>`, `git tag --contains <hash>` |

`blame -w` ignores whitespace changes and `-C` follows lines moved between files in the same commit. Read
`git show <hash>` before naming a cause.
