# Windows notes

Running `./rover` on Windows: [commands on Windows](../../../../repo/skills/start/references/windows.md).

## Line endings

The repository stores LF. Check with `git ls-files --eol <path>` (read), and set `git config core.autocrlf input`
(local) when asked. Converting an existing checkout:
[line endings](../../hygiene/references/files.md#line-endings).

## Long paths

A `Filename too long` error comes from the 260 character limit.

| When | Command | Level | Check after |
|---|---|---|---|
| allow long paths in this clone | `git config core.longpaths true` | local | `git config core.longpaths` |
| clone a repository that needs them | `git clone -c core.longpaths=true <url>` | local | `git status` |

Some other Windows programs keep the limit. A short clone folder such as `E:\rover_2027` helps them.

## Executable bit

Windows files carry no executable bit, and git sets `core.filemode false` there. Record the bit in the index so
that Linux can run the script.

| When | Command | Level | Check after |
|---|---|---|---|
| see the stored mode | `git ls-files -s <path>` | read | `100755` is executable, `100644` is plain |
| mark a tracked or staged file | `git update-index --chmod=+x <path>` | local | `git ls-files -s <path>` |
| stage a new script as executable | `git add --chmod=+x <path>` | local | `git ls-files -s <path>` |

## Shells and names

- PowerShell reads `{` and `}`: quote `'stash@{0}'`, `'HEAD@{1}'` and `'@{u}'`.
- `^` is an escape in `cmd.exe`: write `HEAD~1`.
- Names that differ only in case are one file here. Change a name's case with `git mv <old> <new>`.
