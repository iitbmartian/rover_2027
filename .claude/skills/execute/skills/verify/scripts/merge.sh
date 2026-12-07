#!/usr/bin/env bash
# Merge /cache/stage into /cache/ws and print the tree id of the copy. Runs inside the container.
# Only changed files get a new time, so colcon rebuilds what changed.
set -euo pipefail

stage=/cache/stage
ws=/cache/ws
previous=/cache/manifest

# delete files that left the checkout
if [ -f "$previous" ]; then
  comm -z -23 <(sort -zu "$previous") <(sort -zu "$stage/manifest") |
    while IFS= read -r -d '' path; do
      rm -f -- "$ws/$path"
      (cd "$ws" && rmdir -p --ignore-fail-on-non-empty -- "$(dirname "$path")" 2>/dev/null) || true
    done
fi
rsync -rlpc "$stage/tree/" "$ws/"
cp "$stage/manifest" "$previous"

# take the host's .git, keeping the copy's own objects: earlier base trees live there
mkdir -p "$ws/.git"
find "$ws/.git" -mindepth 1 -maxdepth 1 ! -name objects ! -name lfs -exec rm -rf {} +
cp -af "$stage/git/." "$ws/.git/"

cd "$ws"
git config core.autocrlf false
git config core.filemode true
git config core.symlinks true
git config core.fsmonitor false
# build the index from the copied files, so the tree id depends on content and modes alone
rm -f .git/index
git --literal-pathspecs add -f --pathspec-from-file="$previous" --pathspec-file-nul
git write-tree
