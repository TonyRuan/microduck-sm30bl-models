#!/bin/bash
set -eu
cd "$(dirname "$0")"
PY=${PYTHON:-/tmp/microduck-cad-env/bin/python}
T=${CURA_ROOT:-/tmp/microduck-slicer-cj4j/wasm}
if (($#==0)); then set -- lower_bill head_L head_R; fi
for k in "$@"; do
  ( "$PY" -B build.py "$k" && node slice.mjs "$T/package/dist" "$T/defs" skin "$k" shell12 >stats/$k.json ) &
done
wait
"$PY" -B audit.py
