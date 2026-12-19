#!/bin/sh
# Run from this project's working copy. Uses fit_42, agile_hardware, reference CAD and form15.
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
PYTHON="${CAD_PYTHON:-/tmp/microduck-cad-env/bin/python}"
"$PYTHON" -B construct.py
"$PYTHON" -B interface.py
"$PYTHON" -B sweep.py F03 case plugs saddle
"$PYTHON" -B interval.py
"$PYTHON" -B stiffness.py 1.8 1.5
"$PYTHON" -B summarize.py
"$PYTHON" -B sections.py
