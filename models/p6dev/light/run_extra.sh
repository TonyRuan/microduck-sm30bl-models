#!/bin/zsh
set -eu
cd "$(dirname "$0")"/..
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
for i in {1..80};do if grep -q 'balance.xml' light/final.log;then break;fi;sleep 2;done
grep 'balance.xml' light/final.log
$c -B light/render.py P6D_Sim >light/rend.log &
pic=$!
$c -B light/assembly/audit.py >light/assembly/audit.log &
a=$!
$r -B light/assembly/frame.py >light/assembly/render.log &
b=$!
cd P6D_Sim 
$r -B run.py new blind --jobs 6 >blind.log
wait $a; wait $b; wait $pic
$c -B checks/audit.py out/blind_new --jobs 6 >blind_audit.log &
ch=$!
$r -B run.py new range --jobs 4 >range.log
wait $ch
$c -B checks/audit.py out/range_new --jobs 7 >range_audit.log
