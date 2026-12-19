#!/bin/sh
# Usage: sh runner.sh P1.xml P1.json P2.xml P2.json folder_with_feedback_py [P1.npz P2.npz]
set -eu
if [ $# -eq 0 ]; then
  sim=$(dirname "$0")/../simulation
  set -- "$sim/p1.xml" "$sim/p1.json" "$sim/balance.xml" "$sim/tuned.json" "$sim"
fi
if [ $# -ne 5 ] && [ $# -ne 7 ]; then echo 'Pass 2 pairs of XML/JSON paths, then the feedback.py directory and optionally both NPZ paths.'; exit 1; fi
base=$(dirname "$0")
python_cmd=${PYTHON:-python3}
if [ $# -eq 7 ]; then
  "$python_cmd" -B "$base/impact.py" --xml "$1" --profile "$2" --policy-dir "$5" --trace "$6" --name P1
  "$python_cmd" -B "$base/impact.py" --xml "$3" --profile "$4" --policy-dir "$5" --trace "$7" --name P2
else
  "$python_cmd" -B "$base/impact.py" --xml "$1" --profile "$2" --policy-dir "$5" --name P1
  "$python_cmd" -B "$base/impact.py" --xml "$3" --profile "$4" --policy-dir "$5" --name P2
fi
"$python_cmd" -B "$base/compare.py"
