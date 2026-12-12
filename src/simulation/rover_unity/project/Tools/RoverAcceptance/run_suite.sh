#!/bin/bash
# Runs the ROVER_CONTROLS.md section 12 acceptance suite headless, on flat ground,
# in a throwaway copy of this project (the project must have been opened once, for Library/PackageCache). It never opens mars_1 (no YoloCapture, no cameras),
# and it never touches this project's Assets.
#
# usage: Tools/RoverAcceptance/run_suite.sh <tag> [suite] [overrides]
#   suite      "all" or a comma list, e.g. "pid_45,pid_hold_30"
#   overrides  e.g. "wheelCollision=1;pid.wheelKp=300;coupler.damping=200"
# Results land in /tmp/rover_acceptance/<tag>.json (+ .csv trace, .log).
set -e
TAG=${1:?tag}; SUITE=${2:-all}; SETS=${3:-}
HERE=$(cd "$(dirname "$0")" && pwd); PROJ=$(cd "$HERE/../.." && pwd)
UNITY=${UNITY_EDITOR:-$HOME/Unity/Hub/Editor/6000.1.17f1/Editor}/Unity   # editor folder 6000.1.17f1
WORK=/tmp/rover_acceptance; T=$WORK/project; mkdir -p $WORK
FREE=$(df --output=avail -BG "$WORK" | tail -1 | tr -dc 0-9)
if [ "$FREE" -lt 3 ]; then echo "only ${FREE} GB free, refusing to build the test project"; exit 1; fi
if [ ! -d $T ]; then
  mkdir -p $T/Assets/PreFabs $T/Assets/Scripts $T/Assets/Test/Editor $T/Library
  cp -r "$PROJ/ProjectSettings" "$PROJ/Packages" $T/
  cp -al "$PROJ/Library/PackageCache" $T/Library/      # hard links, ~no extra disk
  for d in urdf_full_withdifferential Materials Settings Editor; do cp -r "$PROJ/Assets/$d" "$PROJ/Assets/$d.meta" $T/Assets/; done
  cp "$PROJ"/Assets/PreFabs/urdf_full_withdifferential_coupled.prefab* $T/Assets/PreFabs/
fi
rm -rf $T/Assets/Scripts/CoupledDiff && cp -r "$PROJ/Assets/Scripts/CoupledDiff" "$PROJ/Assets/Scripts/CoupledDiff.meta" $T/Assets/Scripts/
cp "$HERE/RoverAcceptance.cs" $T/Assets/Test/ && cp "$HERE/TestBoot.cs" $T/Assets/Test/Editor/
timeout 1800 "$UNITY" -batchmode -nographics -disable-assembly-updater -projectPath $T \
  -executeMethod TestBoot.Run -logFile "$WORK/$TAG.log" -testOut "$WORK/$TAG.json" -suite "$SUITE" -set "$SETS"
python3 "$HERE/summarise.py" "$WORK/$TAG.json"
echo "Delete $T when done (rm -rf $T) to free its Library."
