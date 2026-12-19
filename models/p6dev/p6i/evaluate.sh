set -eu
r=/tmp/microduck-rl-env/bin/python
c=/tmp/microduck-cad-env/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
$r -B torque/steps.py P6I_Sim --jobs 5 >derate.log 2>&1 &
p=$!
cd P6I_Sim
$r -B run.py new blind --jobs 5 >blind.log 2>&1
wait $p
$r -B run.py new range --jobs 5 >range.log 2>&1 &
t=$!
$r -B rl/selftest.py --out rl/selftest.json --jobs 3 >rl/selftest.log 2>&1 || tail -4 rl/selftest.log
wait $t
cd ..
$r -B torque/analyze.py P6I_Sim --out P6I_Sim/torque --suites nominal blind range derate --baseline baseline > torque.log 2>&1
$r -B torque/plot.py P6I_Sim/torque >> torque.log 2>&1
