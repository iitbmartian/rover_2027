#!/usr/bin/env bash
# Run the standard checks for one ported package and print a pass/fail table.
# usage: verify_package.sh <package_name> [repo_dir]
# repo_dir defaults to the current directory. Needs ROS 2 Jazzy installed.
# Exit status is 1 if any check failed. Nothing here touches hardware.
set -u
PKG="${1:?usage: verify_package.sh <package_name> [repo_dir]}"
REPO="${2:-.}"
cd "$REPO" || exit 2
PRE=pre-commit
rows=()
fail=0
check() { # name, command...
  local name="$1"; shift
  local out
  if out=$("$@" 2>&1); then rows+=("PASS|$name|"); else
    rows+=("FAIL|$name|$(echo "$out" | tail -3 | tr '\n' ' ' | cut -c1-160)"); fail=1; fi
}
skip() { rows+=("SKIP|$1|$2"); }

if [ -x "$PRE" ] || command -v "$PRE" >/dev/null 2>&1; then
  check "pre-commit (all files)" "$PRE" run --all-files
else skip "pre-commit" "not installed"; fi
check "dependency lint" python3 .claude/tools/dep_lint.py
check "contract check" python3 .claude/tools/contract_check.py
check "test check" python3 .claude/tools/test_check.py
check "file size and LFS" bash -c 'python3 .claude/tools/check_file_size.py && python3 .claude/tools/check_lfs_pointers.py'

if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  set +u; source /opt/ros/jazzy/setup.bash; set -u
  if colcon list --names-only 2>/dev/null | grep -qx "$PKG"; then
    check "colcon build (package and its dependencies)" colcon build --symlink-install --packages-up-to "$PKG"
    # shellcheck disable=SC1091
    set +u; source install/setup.bash 2>/dev/null; set -u
    check "colcon test (package)" bash -c "colcon test --packages-select $PKG && colcon test-result --verbose"
    dependents=$(colcon list --names-only --packages-above "$PKG" 2>/dev/null | grep -vx "$PKG" | tr '\n' ' ')
    if [ -n "$dependents" ]; then
      # shellcheck disable=SC2086
      check "colcon build and test dependents ($dependents)" bash -c "colcon build --symlink-install --packages-select $dependents && colcon test --packages-select $dependents && colcon test-result --verbose"
    else skip "dependents" "none"; fi
  else
    rows+=("FAIL|package found by colcon|$PKG is not in the workspace, or still has a COLCON_IGNORE"); fail=1
  fi
else skip "colcon" "ROS 2 Jazzy not installed here"; fi

printf '\n| result | check | detail |\n|---|---|---|\n'
for r in "${rows[@]}"; do IFS='|' read -r a b c <<<"$r"; printf '| %s | %s | %s |\n' "$a" "$b" "$c"; done
echo
[ "$fail" -eq 0 ] && echo "ALL CHECKS PASSED for $PKG" || echo "SOME CHECKS FAILED for $PKG"
exit "$fail"
