#!/bin/bash
set -eu
cd "$(dirname "$0")"
PY=${PYTHON:-/tmp/microduck-cad-env/bin/python}
T=${CURA_ROOT:-/tmp/microduck-slicer-cj4j/wasm}
"$PY" -B make.py
for k in guard head_R; do
  node slice.mjs "$T/package/dist" "$T/defs" skin "$k" shell12 >stats/$k.json &
done
wait
for job in check loads draw sim/derive; do "$PY" -B "$job.py"; done
