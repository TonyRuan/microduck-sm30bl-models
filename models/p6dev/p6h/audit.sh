set -eu
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
cd P6H_Sim
for x in derate blind range; do
 until test -s out/${x}_new/summary.json;do sleep 2;done
 $c -B checks/audit.py out/${x}_new --no-ground --jobs 8 >${x}_audit.log 2>&1
done
cd ..
$r -B torque/analyze.py P6H_Sim --out P6H_Sim/torque --suites nominal blind range derate --baseline baseline > torque_complete.log 2>&1
$r -B torque/plot.py P6H_Sim/torque >> torque_complete.log 2>&1
