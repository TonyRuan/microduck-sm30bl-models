#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
$c -B slicecheck.py core >finalslice.log 2>&1
for i in {1..90};do grep -q '"o49"' neck/summary.json && break;sleep 2;done
grep -q '"o49"' neck/summary.json
$c -B slicecheck.py neck >>finalslice.log 2>&1
mv P6G_Sim/out provisional
zsh testall.sh >all.log 2>&1 & main=$!
for i in {1..150};do grep -q 'nominal' all.log && break;sleep 2;done
grep -q 'nominal' all.log
$c -B coupled.py >coupled.log 2>&1 & p=$!
zsh extra.sh >extra2.log 2>&1
wait $p;wait $main
