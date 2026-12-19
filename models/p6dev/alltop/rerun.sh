#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
$c -B slicecheck.py core neck >finalslice.log 2>&1
mv P6G_Sim/out first/out
mv all.log first/all.old.log
mv P6G_Sim/data/results.json first/results.json
mv P6G_Sim/data/results.csv first/results.csv
$c -B gallery.py >gallery3.log 2>&1 &
zsh testall.sh >all.log 2>&1 & main=$!
for i in {1..150};do grep -q 'nominal' all.log && break;sleep 2;done
grep -q 'nominal' all.log
$c -B coupled.py >coupled.log 2>&1 & p=$!
zsh extra.sh >extra2.log 2>&1
wait $p;wait $main
