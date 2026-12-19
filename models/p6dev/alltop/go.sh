#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B sync.py geom "$@" >ck.log 2>&1
$r -B sync.py >>ck.log 2>&1
$c -B assembly/audit.py >assembly/audit.log 2>&1 & a=$!
$c -B work/arrange.py >arrange.log 2>&1 & b=$!
cd P6G_Sim
$c -B checks/accelerate.py
$c -B seat_cert.py >certify.log 2>&1 & e=$!
$r -B run.py new nominal --jobs 4 >nominal.log 2>&1
wait $e;wait $a;wait $b
$c -B checks/audit.py out/nominal_new --jobs 4 >audit.log 2>&1
