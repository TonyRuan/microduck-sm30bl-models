#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B sync.py geom "$@" >ck.log 2>&1
$r -B sync.py >>ck.log 2>&1
$c -B stopcheck.py >stop.log 2>&1
echo 'zero and assembly'
$c -B static.py >zero.log 2>&1 & z=$!
$c -B assembly/audit.py >assembly/audit.log 2>&1 & a=$!
(
 $c -B work/arrange.py >arrange.log 2>&1
 $c -B work/arrange.py slice >plates.log 2>&1
 $c -B work/arrange.py verify >verification.log 2>&1
 $c -B work/sheet.py >sheet.log 2>&1
) & b=$!
cd P6G_Sim
$c -B checks/accelerate.py
$c -B seat_cert.py >certify.log 2>&1 & e=$!
$r -B run.py new nominal --jobs 4 >nominal.log 2>&1
wait $e
echo 'nominal'
$c -B checks/audit.py out/nominal_new --jobs 3 >audit.log 2>&1 & n=$!
$r -B run.py new blind --jobs 5 >blind.log 2>&1
wait $z;wait $a;wait $n
echo 'blind'
$c -B checks/audit.py out/blind_new --jobs 5 >blind_audit.log 2>&1 & d=$!
$r -B run.py new range --jobs 4 >range.log 2>&1
echo 'range'
$r -B rl/selftest.py --jobs 2 --out rl/selftest.json >rl/selftest.log 2>&1 & t=$!
wait $d
$c -B checks/audit.py out/range_new --jobs 7 >range_audit.log 2>&1
$r -B report.py
wait $b;wait $t
echo 'finished'
