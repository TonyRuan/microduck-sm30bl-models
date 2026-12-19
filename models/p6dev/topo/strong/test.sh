#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B work/slice.py head_L head_R
$c -B sim/sync.py geom
$r -B sim/sync.py
cd P6F_Sim
$c -B seat_cert.py >certify.log &
pid=$!
$r -B run.py new nominal --jobs 6 >nominal.log
wait $pid
$c -B checks/audit.py out/nominal_new --jobs 4 >audit.log &
a=$!
$r -B run.py new blind --jobs 7 >blind.log
wait $a
$c -B checks/audit.py out/blind_new --jobs 6 >blind_audit.log &
b=$!
$r -B run.py new range --jobs 5 >range.log
wait $b
$c -B checks/audit.py out/range_new --jobs 7 >range_audit.log
$r -B report.py
