# Splitting a change

## Find the seams

```bash
git diff --stat origin/main...HEAD
git diff --name-status -M origin/main...HEAD     # R marks a rename, with its similarity
git log --stat --oneline origin/main..HEAD
```

| Seam | Split into | Order |
|---|---|---|
| owner | one PR per package, with its tests, per `.github/CODEOWNERS` | the package others depend on first |
| shared area | `src/interfaces`, `src/common`, `docker`, `deps`, `.github`, `tools`, root files apart from package work | first |
| kind of change | move, then split, then behaviour (`code:structure`) | that order |
| formatting | mechanical reformatting alone | before or after the logic |
| assets | meshes, textures, generated files with the code that loads them, or alone if large | alone first |

Each part builds and passes its tests on its own. Keep a change together when a part alone would break `main`,
such as a message and its only publisher.

## Carry it out

The group branch is the place for the work, one PR from it at a time. Splitting commits or files that already
exist creates or rewrites history: propose the parts, their files and their order, and act when the person asks.

| State | Way to split |
|---|---|
| uncommitted | stage by path or `git add -p`, one commit per part |
| one commit per part already | `git switch -c <branch> origin/main`, then `git cherry-pick <commits>` |
| mixed commits, unshared | back up with `git branch backup/<name>`, then `git reset origin/main` and commit again by part |
| mixed commits, others build on them | leave history, open one PR and give its reading order |

`git add -p` is interactive: where the shell cannot answer prompts, the person runs it.

After splitting, compare the result with the backup. Empty output means nothing was lost:

```bash
git diff backup/<name> HEAD
```

## Stacked pull requests

One branch per stage, each PR based on the branch before it.

- Once the PRs are open, bring a change up by merging the lower branch into the next one. A merge resolves each
  conflict once and keeps pushed history as it is.
- GitHub skips the `pull_request` workflows of a PR that conflicts with its base. A new commit whose CI
  never starts means `gh pr view <n> --json mergeable` shows `CONFLICTING`: merge the base in.
- A generated file in a conflict, such as a diagram SVG, is redrawn from its source.
