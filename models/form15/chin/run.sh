#!/bin/bash
set -eu
cd "$(dirname "$0")"
C=${PYTHON:-/tmp/microduck-cad-env/bin/python}
T=${CURA_ROOT:-/tmp/microduck-slicer-cj4j/wasm}
"$C" -B shape.py
for k in head_L head_R;do node slice.mjs "$T/package/dist" "$T/defs" skin "$k" shell12 >stats/$k.json & done
wait
"$C" -B derive.py
"$C" -B check.py
"$C" -B audit_lip.py
"$C" -B figure.py
"$C" -B insertion.py
