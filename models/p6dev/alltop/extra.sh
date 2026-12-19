#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B rangecheck.py >adj.log 2>&1 &
q=$!
$r -B dynamics.py >inertia.log
$r -B walk.py P6G_Sim/P6/simulation walkG >walking.log
$r -B assembly/frame.py >assembly/render.log 2>&1
wait $q
