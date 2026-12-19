set -e
r=/tmp/microduck-rl-env/bin/python; c=/tmp/microduck-cad-env/bin/python; export OPENBLAS_NUM_THREADS=1
$c -uB slice.py left_roll_pitch right_roll_pitch head_yaw_roll
$c -uB dynamics.py create
$r -uB dynamics.py trim
bash qualify.sh
