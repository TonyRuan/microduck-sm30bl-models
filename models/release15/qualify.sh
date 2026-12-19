set -e
r=/tmp/microduck-rl-env/bin/python; c=/tmp/microduck-cad-env/bin/python; export OPENBLAS_NUM_THREADS=1
$c -B qualify.py
cd MicroDuck_SM30BL_P1/simulation
$r -Bu verify.py >/tmp/p1test.log 2>&1 &
pid=$!
$r -Bu loadtest.py >/tmp/p1load.log 2>&1
for i in {1..90}; do if [ -f ../checks/walk_tests.json ] && [ ../checks/walk_tests.json -nt tuned.json ];then break;fi; sleep 1; done
$r -Bu duck_env.py >/tmp/p1env.log 2>&1
cd ../..
$c -Bu guard.py >/tmp/p1guard.log 2>&1 &
guard=$!
wait $pid
wait $guard
