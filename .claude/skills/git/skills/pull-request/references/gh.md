# GitHub CLI

Commands and flags of `gh` in these skills follow the [manual](https://cli.github.com/manual). They are unrun:
confirm with `gh <command> --help` when one fails. `gh api` endpoints and queries are marked where used.

## Install

The person runs the install and the login.

| System | Command |
|---|---|
| Windows | `winget install --id GitHub.cli --source winget` |
| Windows with Chocolatey (community package) | `choco install gh` |
| Ubuntu | `sudo apt install gh`, after adding GitHub's apt repository |

For Ubuntu, copy the repository setup from the official
[Linux instructions](https://github.com/cli/cli/blob/trunk/docs/install_linux.md#debian). Ubuntu's own `gh`
package can be too old to work with GitHub. On Windows, open a new terminal window after installing.

```bash
gh auth login        # run by the person, in their own terminal
gh auth status       # check, safe to run
```

Tokens stay with the person: leave them out of chat, files and commands, and run `gh auth status` without
`--show-token`.

## Read

These change nothing.

| Need | Command |
|---|---|
| open PRs, issues | `gh pr list`, `gh issue list` |
| one with its comments | `gh pr view <n> --comments`, `gh issue view <n> --comments` |
| diff of a PR | `gh pr diff <n>`, `--name-only` for the files |
| CI state | `gh pr checks <n>` |
| my work | `gh pr status`, `gh issue status` |

Lists stop at 30 entries: raise with `--limit`.

## Long text

Write bodies to a file outside the repository and pass `--body-file <file>`. This keeps backticks and `@` safe from
the shell.

## Without gh

When `gh --version` fails or the login is missing:

1. Say so, and offer the install lines above.
2. Draft the full title and body in the chat, in a code block, ready to paste.
3. Give the page: `https://github.com/iitbmartian/rover_2027/compare/main...<branch>` for a PR,
   `https://github.com/iitbmartian/rover_2027/issues/new/choose` for an issue, the PR's own page for comments.
4. List labels, assignees and reviewers to set by hand.
5. For anything to be read, ask the person to paste it. `git fetch origin pull/<n>/head` gets a PR's commits.
