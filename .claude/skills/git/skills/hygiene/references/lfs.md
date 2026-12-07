# Git LFS and large files

## What goes in

[.gitattributes](../../../../../../.gitattributes) is the list. Meshes (`stl`, `STL`, `dae`, `obj`) are stored in
LFS everywhere, and `fbx`, `tif`, `png` inside the Unity project. Text assets such as Unity scenes stay in git.
Anything else over 2 MB is rejected. Rosbags go to cloud storage.

## Add a new binary type

```bash
git lfs track "*.step"             # writes .gitattributes; keep the quotes
git add .gitattributes <file>
git check-attr filter -- <file>    # expect: filter: lfs
git lfs status
```

`.gitattributes` is a root file, so the PR names it as a shared area. Patterns are case sensitive.

## Verify

| Question | Command |
|---|---|
| Which files are in LFS? | `git lfs ls-files` |
| Did a file that matches a pattern go into plain git? | `git lfs fsck --pointers` |
| Is a working file still a pointer? | `python3 src/tests/tools/lint/check_lfs_pointers.py` |
| Is a tracked file over 2 MB outside LFS? | `python3 src/tests/tools/lint/check_file_size.py` |

`git lfs ls-files` and `fsck` read the last commit. The size check can therefore flag a large LFS file that is
staged and still uncommitted.

A file that is a few lines starting `version https://git-lfs...` is a pointer: `git lfs install`, then
`git lfs pull`.

## A file added the wrong way

The sign: `git lfs fsck --pointers` names it, or `git status` keeps showing it modified.

| Where it is | Fix, when the person asks |
|---|---|
| staged | `git restore --staged <file>`, set the pattern, `git add .gitattributes <file>` |
| committed, small enough to leave in history | `git add --renormalize <file>`, then commit |
| in unpushed commits, history must shrink | `git lfs migrate import --include="<pattern>"` |
| pushed, history must shrink | agree with everyone first, see below |

`migrate import` rewrites commits: show them before running it. By default it covers the current branch's unpushed commits and wants a clean
tree. For pushed history it needs `--include-ref` or `--everything` and a force-push, and every clone is then
cloned again or reset. `git lfs migrate info --everything` shows sizes by type and changes nothing.

## Find what is large

```bash
git count-objects -vH
git rev-list --objects --all |
  git cat-file --batch-check='%(objecttype) %(objectsize) %(rest)' |
  awk '$1=="blob"' | sort -k2 -nr | head
```

Deleting a file in a new commit leaves its old versions in history.
