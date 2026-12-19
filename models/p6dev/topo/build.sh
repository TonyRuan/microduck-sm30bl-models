#!/bin/zsh
set -eu
cd "$(dirname "$0")"/..
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
for i in {1..150};do [[ -s topo/models/lower_bill.stl ]] && break; sleep 2; done
[[ -s topo/models/lower_bill.stl ]]
cp topo/models/*.stl P6E_FDM/print/
cp topo/models/*.stl P6E_Skins/print/
zsh topo/start.sh >topo/final.log 2>&1 &
main=$!
zsh topo/run_extra.sh >topo/sweep.log 2>&1 &
sweep=$!
$c -B topo/work/arrange.py
$c -B topo/work/arrange.py slice >topo/plates.log &
plates=$!
$c -B topo/work/arrange.py verify >topo/verify.log
wait $main
$c -B topo/sim/envelope.py nominal_new >topo/env.log &
env1=$!
$r -B topo/sim/dynamics.py >topo/grav.log
wait $plates
$c -B topo/work/sheet.py >topo/sheet.log
cp P6E_FDM/plates/{09*,10*,11*,12*} P6E_Skins/plates/
$c -B topo/work/exterior.py >topo/ext.log
wait $env1
for i in {1..180};do [[ -f P6E_Sim/out/blind_new/summary.json ]] && break; sleep 2; done
$c -B topo/sim/envelope.py blind_new >topo/envblind.log &
env2=$!
wait $sweep
$r -B P6E_Sim/report.py
wait $env2
$c -B topo/sim/envelope.py range_new >topo/envrange.log
