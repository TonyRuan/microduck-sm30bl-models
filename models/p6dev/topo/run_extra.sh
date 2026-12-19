#!/bin/zsh
set -eu
cd "$(dirname "$0")"/..
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
for i in {1..80};do if grep -q 'balance.xml' topo/final.log;then break;fi;sleep 2;done
grep 'balance.xml' topo/final.log
$c -B topo/render.py P6E_Sim >topo/rend.log &
pic=$!
$c -B topo/assembly/audit.py >topo/assembly/audit.log &
a=$!
$r -B topo/assembly/frame.py >topo/assembly/render.log &
b=$!
cd P6E_Sim 
$r -B run.py new blind --jobs 6 >blind.log
wait $a; wait $b; wait $pic
$c -B checks/audit.py out/blind_new --jobs 6 >blind_audit.log &
ch=$!
$r -B run.py new range --jobs 4 >range.log
wait $ch
$c -B checks/audit.py out/range_new --jobs 7 >range_audit.log
