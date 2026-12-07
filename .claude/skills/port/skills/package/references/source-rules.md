# Bringing files over

## Source

Copy from the fresh clone in `../sources/` at the recorded commit, and leave the clone as it is.

## What stays outside the repository

- Old repository names, URLs and commit ids, "ported from" comments, migration tables and text from the working
  notes. Plans in `docs/porting/` and commit messages describe the package itself.
- Junk: `.pyc`, build and log folders, working reports and progress notes, IDE files, and what the inventory
  marked as junk.

## Third-party code

Upstream drivers and libraries become entries in `deps/<vendor>.repos`, pinned to a tag or full commit id. Ask
when the version cannot be told from the vendored copy. A copy carrying the team's own patch sits in the group
that uses it, and its README says what the patch is and when to drop it.

## Large files

Meshes, models and images go through Git LFS by `.gitattributes`. After staging, check `git lfs ls-files`.
