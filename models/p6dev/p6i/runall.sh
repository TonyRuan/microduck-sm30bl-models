set -eu
r=/tmp/microduck-rl-env/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 
$r -B checkloads.py >loads.log &
$r -B torque/steps.py P6I_Sim --jobs 4 >derate.log 2>&1 &
p=$!
cd P6I_Sim
$r -B run.py new blind --jobs 4 >blind.log 2>&1
wait $p
cd ..
$r -B torque/steps.py P6I_Sim --jobs 3 --percent 99 97 96 --folder P6I_Sim/out/fine_new >fine.log 2>&1 &
t=$!
cd P6I_Sim
$r -B run.py new range --jobs 3 >range.log 2>&1
wait $t
cd ..
$r -B sensitivity.py >sens.log 2>&1 &
cd P6I_Sim
$r -B run.py legacy nominal --jobs 2 >original.log 2>&1
$r -B rl/selftest.py --out rl/selftest.json --jobs 3 >rl/selftest.log 2>&1
$r -B rl/train.py --task getup --randomize --steps 256 >rl/ppo_test.log 2>&1 
wait
