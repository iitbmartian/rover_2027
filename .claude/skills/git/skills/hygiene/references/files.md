# Ignored files, secrets and line endings

## What belongs in .gitignore

Output a machine can make again (builds, caches, test results), checkouts pinned elsewhere (`src/third_party/`),
personal editor and OS files, rosbags and local secrets. A personal habit goes in `.git/info/exclude`.
[.gitignore](../../../../../../.gitignore) is a shared root file.

## Why is it ignored or tracked?

| Question | Command |
|---|---|
| Which rule ignores this untracked file? | `git check-ignore -v <path>` |
| Is it tracked? | `git ls-files --error-unmatch <path>` |
| Which rule would match a tracked file? | `git check-ignore -v --no-index <path>` |
| Which tracked files match ignore rules? | `git ls-files -ci --exclude-standard` |
| Who added it? | `git log --diff-filter=A --oneline -- <path>` |

Ignore rules apply to untracked files only. To untrack and keep the local copy:

```bash
git rm --cached <path>      # -r for a folder
```

Add the rule in the same commit. Teammates lose their copy of the file when they pull that commit: warn them.

## Secrets

Keep credentials outside the repository. For one that was committed, in this order:

1. **Rotate or revoke it now**, by the person who controls it. A pushed secret counts as stolen, and removing the
   commit leaves it valid.
2. Replace it in the code with an environment variable or an ignored `.env`.
3. Find where it went: `git log --all --oneline -S '<part of it>'` and `git branch -a --contains <commit>`.
4. Never pushed: show the commits, then amend or rebase it out when asked.
5. Pushed: decide with a maintainer whether rotation is enough. A purge uses `git filter-repo` and a force-push of
   every affected ref, and teammates must clone again. Follow GitHub's
   [removing sensitive data](https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/removing-sensitive-data-from-a-repository),
   which also covers cached views and PR references.

Keep the secret's value out of commit messages, PR text and replies. The `gitleaks` hook catches known patterns
only, so read the staged diff too.

## Line endings

The repository stores LF. `.gitattributes` forces LF for `*.sh`. Other files follow each clone's
`core.autocrlf`: with `true`, common on Windows, they are checked out with CRLF. A CRLF script such as `tools/rover`
fails on Linux or in a mounted container with a `bad interpreter` error.

```bash
git config --show-origin --get core.autocrlf
git ls-files --eol <path>      # i/ is the stored ending, w/ the working copy
```

Fix one clone, when the person asks. The last command overwrites tracked files, so `git status` must be clean
(commit or stash first):

```bash
git config core.autocrlf input
git rm --cached -r -q .
git reset --hard
```

If `git ls-files --eol` shows `i/crlf`, the stored file is wrong: `git add --renormalize <path>` and commit. The
`mixed-line-ending` hook also converts files to LF.
