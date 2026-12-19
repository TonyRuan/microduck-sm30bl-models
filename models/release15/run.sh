set -e
r=/tmp/microduck-rl-env/bin/python; c=/tmp/microduck-cad-env/bin/python; export OPENBLAS_NUM_THREADS=1
$c -uB slice.py left_shin right_shin
$c -uB dynamics.py create
$r -uB dynamics.py trim
cd MicroDuck_SM30BL_P1/simulation
$r -Bu verify.py > /tmp/p1walk.log 2>&1 &
pid=$!
$r -Bu loadtest.py > /tmp/p1load.log 2>&1
wait $pid
$r -Bu duck_env.py 
