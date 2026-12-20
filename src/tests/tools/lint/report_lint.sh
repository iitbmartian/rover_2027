#!/usr/bin/env bash
# Extra linters. Blocking ones fail on a finding; the others report and pass until their clean-up.
# usage: report_lint.sh <python|cpp|manifests|shell|workflows>
set -uo pipefail
cd "$(dirname "$0")/../../../.." || exit 1

BLOCKING=" ament_uncrustify ament_cpplint ament_lint_cmake ament_xmllint shellcheck actionlint "
failed=0

report() { # report <title> <command ...>
  local title=$1 output code=0
  shift
  if ! command -v "$1" > /dev/null; then
    echo "$title: not run, $1 is not installed"
    return
  fi
  output=$("$@" 2>&1) || code=$?
  echo "$output" | tail -n 60
  local result="clean"
  if [ "$code" -ne 0 ]; then
    if [[ $BLOCKING == *" $title "* ]]; then
      result="findings"
      failed=1
    else
      result="findings (report only)"
    fi
  fi
  echo "$title: $result"
  if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
    # shellcheck disable=SC2016
    printf '### %s: %s\n\n```text\n%s\n```\n\n' "$title" "$result" "$(echo "$output" | tail -n 20)" >> "$GITHUB_STEP_SUMMARY"
  fi
}

# the projects firmware/stm32/imported.txt names are kept as they came, so they are not linted
cpp_dirs() {
  local skip=()
  while read -r name; do
    [[ -z $name || $name == \#* ]] || skip+=(":!firmware/stm32/$name")
  done < firmware/stm32/imported.txt
  # Core/ and Drivers/ of a board project are CubeMX's layout and the vendor's code, in their style
  skip+=(':!firmware/stm32/*/Core/*' ':!firmware/stm32/*/Drivers/*')
  git ls-files '*.cpp' '*.hpp' '*.h' ':!src/simulation/gz_ros2_control' "${skip[@]}"
}

case ${1:-} in
  # UP, SIM and RUF block through ruff.toml; these rules wait for their clean-up in #49
  python) report "ruff PT SIM RUF" ruff check --extend-select PT,SIM102,SIM105,SIM115,SIM117,RUF007,RUF012 --statistics . ;;
  cpp)
    mapfile -t files < <(cpp_dirs)
    report "ament_uncrustify" ament_uncrustify "${files[@]}"
    report "ament_cpplint" ament_cpplint "${files[@]}"
    ;;
  manifests)
    mapfile -t cmake < <(git ls-files '*CMakeLists.txt' '*.cmake' ':!src/simulation/gz_ros2_control')
    mapfile -t xml < <(git ls-files '*package.xml' ':!src/simulation')
    report "ament_lint_cmake" ament_lint_cmake "${cmake[@]}"
    report "ament_xmllint" ament_xmllint "${xml[@]}"
    ;;
  shell)
    mapfile -t scripts < <(git ls-files '*.sh' ':!src/simulation/gz_ros2_control')
    report "shellcheck" shellcheck "${scripts[@]}"
    ;;
  workflows) report "actionlint" actionlint ;;
  *) echo "usage: report_lint.sh <python|cpp|manifests|shell|workflows>" >&2; exit 2 ;;
esac
exit "$failed"
