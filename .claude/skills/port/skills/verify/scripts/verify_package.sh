#!/usr/bin/env bash
# Check, build and test one ported package and its dependents through tools/rover.
# usage: verify_package.sh [--dry-run] <package> [repo_dir]
# Prints a result table. Exit 1 when a check fails or the package ran no passing test.
set -u
usage="usage: verify_package.sh [--dry-run] <package> [repo_dir]"
dry=()
if [ "${1:-}" = "--dry-run" ]; then dry=(--dry-run); shift; fi
PKG="${1:?$usage}"
cd "${2:-.}" || exit 2
[ -f tools/rover ] || { echo "no tools/rover here: run from the repository root"; exit 2; }

log=$(mktemp)
marker=$(mktemp)
trap 'rm -f "$log" "$marker"' EXIT
rows=()
fail=0

row() { # result, check, detail
  rows+=("| $1 | $2 | $3 |")
  [ "$1" = FAIL ] && fail=1
  return 0
}
check() { # name, command...
  local name="$1"; shift
  if "$@" 2>&1 | tee "$log"; [ "${PIPESTATUS[0]}" -eq 0 ]; then
    if [ ${#dry[@]} -gt 0 ]; then row SKIP "$name" "dry run"; else row PASS "$name" ""; fi
  else
    row FAIL "$name" "$(tail -n 3 "$log" | tr '\n|' '  ' | cut -c1-160)"
  fi
}

# packages that depend on this one, without the test containers
dependents=()
if command -v colcon >/dev/null 2>&1; then
  mapfile -t dependents < <(colcon list --names-only --packages-above "$PKG" 2>/dev/null |
    grep -vxE "$PKG|rover_tests|rover_test_utils")
else
  row SKIP "dependents" "colcon not found"
fi

check "rover check" tools/rover "${dry[@]}" check
check "rover build" tools/rover "${dry[@]}" build "$PKG" "${dependents[@]}"
check "rover test $PKG" tools/rover "${dry[@]}" test "$PKG"

if [ ${#dry[@]} -eq 0 ]; then
  # pytest layers: rows of the tables "| package | passed | failed | skipped | |"
  passed=$(awk -F'|' -v p="$PKG" '{gsub(/ /, "", $2)} $2 == p {n += $3} END {print n + 0}' "$log")
  # gtests: result files of this package written by this run
  for xml in build/rover_tests/test_results/rover_tests/"$PKG"_*.gtest.xml; do
    if [ ! -f "$xml" ] || [ ! "$xml" -nt "$marker" ]; then continue; fi
    head=$(grep -m1 '<testsuites' "$xml")
    attr() { n=$(sed -n "s/.* $1=\"\([0-9]*\)\".*/\1/p" <<<"$head"); echo "${n:-0}"; }
    passed=$((passed + $(attr tests) - $(attr failures) - $(attr errors) - $(attr skipped)))
  done
  if [ "$passed" -gt 0 ]; then
    row PASS "test count" "$passed passed"
  else
    row FAIL "test count" "no passing test ran for $PKG"
  fi
else
  row SKIP "test count" "dry run"
fi

if [ ${#dependents[@]} -gt 0 ]; then
  check "rover test dependents (${dependents[*]})" tools/rover "${dry[@]}" test "${dependents[@]}"
fi

printf '\n| result | check | detail |\n|---|---|---|\n'
printf '%s\n' "${rows[@]}"
echo
if [ "$fail" -ne 0 ]; then echo "SOME CHECKS FAILED for $PKG"
elif [ ${#dry[@]} -gt 0 ]; then echo "DRY RUN for $PKG: nothing was run"
else echo "ALL CHECKS PASSED for $PKG"; fi
exit "$fail"
