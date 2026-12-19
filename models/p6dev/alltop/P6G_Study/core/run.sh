#!/bin/sh
set -eu
cd "$(dirname "$0")"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
PY=${PYTHON:-/tmp/microduck-cad-env/bin/python}
if [ "$(uname)" = "Darwin" ]; then
  clang++ -std=c++17 -O3 -dynamiclib -framework Accelerate spd.cpp -o spd.so
fi
set -- rear_tray trunk left_yaw_roll right_yaw_roll left_roll_pitch right_roll_pitch
"$PY" -B opt.py "$@"
"$PY" -B - <<'PY'
from extract import *
for k in keys:
    ts=[.40,.52,.66,.72,.80] if k=='rear_tray' else [.32,.35,.37,.40,.46,.52,.66] if k=='trunk' else [.06,.18,.24,.36,.55]
    for t in ts:emit(k,t)
PY
"$PY" -B tune.py
"$PY" -B exact.py
"$PY" -B head_clearance.py
"$PY" -B plugs.py
"$PY" -B hornfit.py
"$PY" -B horncheck.py
"$PY" -B coupled.py
"$PY" -B checkcoupled.py 110
"$PY" -B finalhorn.py
for grid in 0 1; do "$PY" -B validate.py "$grid" "$@"; done
"$PY" -B validate.py 2 "$@" --only=72,06,32,90,91,92,93,94,95,97,99,100,101,110
"$PY" -B report.py
