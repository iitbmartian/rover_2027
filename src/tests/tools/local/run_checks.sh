#!/usr/bin/env bash
# Run the verification ladder in the container copy and write /out/summary.md.
# usage: run_checks.sh [--clean] [--sim] [--packages NAME ...]      started by in_jazzy.py ladder
set -uo pipefail

[ "${ROVER_COPY:-}" = 1 ] || { echo "not run: start this through in_jazzy.py ladder" >&2; exit 3; }
cd /cache/ws || exit 3
out=/out
clean=0
sim=0
wanted=()
while [ $# -gt 0 ]; do
  case $1 in
    --clean) clean=1 ;;
    --sim) sim=1 ;;
    --packages) shift; wanted=("$@"); break ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done

tree=$(cat /cache/tree)
echo "$tree" > "$out/tree"
set +u
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
set -u

[ "$clean" = 1 ] && rm -rf build install log
rm -rf test-results build/*/test_results

vcan=absent
if ip link add dev vcan0 type vcan 2>/dev/null && ip link set up vcan0; then
  vcan=up
  export BUS_TESTS_REQUIRED=1
fi

# scope, as CI computes it: changed packages, their dependents and the suites that read them
base=$(git merge-base HEAD origin/main 2>/dev/null || true)
changed_files=$(git diff --name-only "${base:-HEAD}" "$tree" -- . ':(exclude)docs/plans')
names=()
build=()
ignore=()
build_scope=()
if [ ${#wanted[@]} -gt 0 ]; then
  changed="${wanted[*]}"
  names=("${wanted[@]}")
elif [ -z "$base" ]; then
  changed=all
else
  selection=$(printf '%s\n' "$changed_files" | python3 -c '
import sys
from pathlib import Path
sys.dont_write_bytecode = True
sys.path[:0] = ["src/tests/tools/run", "src/tests/tools/lint"]
import affected
files = [line for line in sys.stdin.read().splitlines() if line]
print("\n".join(affected.select(Path.cwd(), files).lines(Path.cwd())))') || { echo "scope failed" >&2; exit 1; }
  changed=$(sed -n 's/^packages=//p' <<< "$selection")
  read -ra names <<< "$(sed -n 's/^names=//p' <<< "$selection")"
  read -ra build <<< "$(sed -n 's/^build=//p' <<< "$selection")"
  read -ra ignore <<< "$(sed -n 's/^ignore=//p' <<< "$selection")"
fi
export ROVER_SUITES=""
if [ ${#build[@]} -gt 0 ]; then
  build_scope=(--packages-up-to "${build[@]}" --packages-ignore "${ignore[@]}")
  ROVER_SUITES="${names[*]}"
elif [ ${#names[@]} -gt 0 ]; then
  build_scope=(--packages-up-to "${names[@]}" rover_tests)
fi

rows=""
failed=""
row() { rows+="| $1 | \`$2\` | $3 | $4 | $5 | $6 |"$'\n'; }

# passed failed skipped bus-skipped, summed over the result files given
count() {
  python3 - "$@" <<'PY'
import sys
import xml.etree.ElementTree as ET

passed = failed = skipped = bus = 0
for path in sys.argv[1:]:
    for suite in ET.parse(path).getroot().iter("testsuite"):
        total, fails, errors, skips = (int(suite.get(k, 0)) for k in ("tests", "failures", "errors", "skipped"))
        passed += total - fails - errors - skips
        failed += fails + errors
        skipped += skips
        bus += sum("no vcan0" in (s.get("message") or "") for s in suite.iter("skipped"))
print(passed, failed, skipped, bus)
PY
}

bus_total=0
# rung <name> <result files: glob or -> <command ...>
rung() {
  local name=$1 results=$2
  shift 2
  local shown="$*" log="$name.log"
  if [ -n "$failed" ]; then
    row "$name" "$shown" "not run: $failed failed" - - -
    return
  fi
  echo "=== $name" >&2
  local start=$SECONDS code=0
  "$@" > "$out/$log" 2>&1 || code=$?
  local seconds=$((SECONDS - start)) result=passed counts=-
  if [ "$results" != - ]; then
    local files=()
    mapfile -t files < <(compgen -G "$results" | grep -v -- '-coverage.xml$')
    local p=0 f=0 s=0 b=0
    [ ${#files[@]} -gt 0 ] && read -r p f s b < <(count "${files[@]}")
    counts="$p/$f/$s"
    bus_total=$((bus_total + b))
    if [ "$f" -gt 0 ]; then result=failed
    elif [ $((p + s)) -eq 0 ]; then result="not run: zero tests in scope"
    elif [ "$p" -eq 0 ]; then result="skipped: all $s"
    fi
  fi
  [ "$code" -ne 0 ] && result=failed
  [ "$result" = failed ] && failed=$name
  row "$name" "$shown" "$result" "$counts" "$seconds" "$log"
}

if command -v pre-commit > /dev/null; then
  rung lint - pre-commit run --all-files
  # hook auto-fixes go back to the file's owner; later rungs test the tree as it is
  git diff --binary > "$out/lint-changes.patch"
  if [ -s "$out/lint-changes.patch" ]; then git checkout -q -- .; else rm -f "$out/lint-changes.patch"; fi
else
  row lint "pre-commit run --all-files" "not run: pre-commit is missing, run setup" - - -
fi
lint_failed=$failed
failed=""
rung rules - tools/rover check --rules
rung tools - python3 -m pytest src/tests/tools/tests -q -p no:cacheprovider
failed=${failed:-$lint_failed}

# leads for a person to judge, outside the pass or fail result
{
  for script in code/skills/structure/scripts/shape_check.py write/skills/content/scripts/prose_check.py; do
    echo "== $script"
    PYTHONDONTWRITEBYTECODE=1 python3 ".claude/skills/$script"
  done
  folders=$(printf '%s\n' "$changed_files" | grep -E '^src/' | cut -d/ -f1-3 | sort -u |
    while read -r d; do [ -d "$d" ] && echo "$d"; done)
  if [ -n "$folders" ]; then
    echo "== find_duplicates.py"
    # shellcheck disable=SC2086
    PYTHONDONTWRITEBYTECODE=1 python3 .claude/skills/code/skills/principles/scripts/find_duplicates.py $folders
  fi
} > "$out/leads.log" 2>&1

if [ -z "$changed" ]; then
  for name in build unit ros rostest gtest; do
    row "$name" - "not run: no package changed" - - -
  done
else
  # configure again: ROVER_SUITES may differ from the cached build
  rung build - tools/rover build -- --event-handlers console_cohesion+ --cmake-force-configure "${build_scope[@]}"
  rung unit 'test-results/*-unit*.xml' tools/rover test --layer unit --cov "${names[@]}"
  rung ros 'test-results/*-ros.xml' tools/rover test --layer ros --cov "${names[@]}"
  rung rostest 'test-results/*-rostest.xml' tools/rover test --layer rostest "${names[@]}"
  # single quotes: the inner bash expands $layer and $@
  # shellcheck disable=SC2016
  gtest='for layer in unit ros2; do python3 src/tests/tools/run/gtest.py $layer "$@" || exit 1; done'
  rung gtest 'build/rover_tests/test_results/*/*.gtest.xml' bash -c "$gtest" gtest ${names[@]:+--packages "${names[@]}"}
fi
if [ "$sim" = 1 ] && [ -n "$changed" ]; then
  rung sim 'test-results/*-sim.xml' tools/rover test --layer sim "${names[@]}"
else
  row sim "tools/rover test --layer sim" "not run: on request" - - -
fi
if [ "$bus_total" -gt 0 ]; then
  row "CAN bus" - "skipped: no vcan0, runs in CI or on Ubuntu" "0/0/$bus_total" - -
fi
if grep -q '^firmware/' <<< "$changed_files"; then
  row firmware - "not run: a person builds the board code" - - -
fi
if grep -q '^src/simulation/rover_unity/' <<< "$changed_files"; then
  row unity - "not run: a person runs it in the Unity editor" - - -
fi
row hardware - "not run: a person, from the checklist" - - -

compgen -G 'test-results/*.xml' > /dev/null && cp test-results/*.xml "$out/"
{
  echo "# Verification"
  echo
  echo "Tree: $tree"
  echo "Image: ${ROVER_IMAGE:-unknown}"
  echo "vcan0: $vcan"
  echo "Clean build: $([ "$clean" = 1 ] && echo yes || echo "no, cached")"
  echo "Changed packages: ${changed:-none}"
  echo
  echo "| rung | command | result | passed/failed/skipped | seconds | log |"
  echo "|---|---|---|---|---|---|"
  printf '%s' "$rows"
} > "$out/summary.md"
cat "$out/summary.md"
[ -z "$failed" ]
