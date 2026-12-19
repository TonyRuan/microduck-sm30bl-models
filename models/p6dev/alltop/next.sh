#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B work/arrange.py slice >plates.log 2>&1 & a=$!
$c -B work/arrange.py verify >verification.log 2>&1 & b=$!
cd P6G_Sim
$r -B run.py new blind --jobs 5 >blind.log 2>&1
for i in {1..150};do [[ -s P6/geom/seat_intervals.json ]] && break; sleep 2; done
$c -B checks/audit.py out/blind_new --jobs 5 >blind_audit.log 2>&1 & d=$!
$r -B run.py new range --jobs 4 >range.log 2>&1
wait $d
$c -B checks/audit.py out/range_new --jobs 7 >range_audit.log 2>&1
$r -B report.py
wait $a;wait $b
cd ..
$c -B work/sheet.py >sheet.log 2>&1
