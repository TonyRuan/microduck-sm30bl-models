#!/bin/zsh
set -eu
cd "$(dirname "$0")"/..
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
cp topo/models/*.stl P6E_FDM/print/
$c -B topo/work/slice.py body_L body_R lower_bill head_L head_R face
$c -B topo/sim/sync.py geom
$r -B topo/sim/sync.py
cd P6E_Sim
$c -B seat_cert.py >certify.log &
pid=$!
$r -B run.py new nominal --jobs 5 >nominal.log
wait $pid
$c -B checks/audit.py out/nominal_new --jobs 5 >audit.log
$r -B rl/selftest.py --jobs 4 --out rl/selftest.json >rl/selftest.log
