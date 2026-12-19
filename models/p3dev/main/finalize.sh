set -eu
export OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
r=/tmp/microduck-rl-env/bin/python
c=/tmp/microduck-cad-env/bin/python
cd "$(dirname "$0")"
$c -B make.py "$1"
$r -B -c "from rebuild import *;preload(D.parent/'MicroDuck_SM30BL_P3/simulation/balance.xml')"
$r -B pick.py >/tmp/p3pick.log 2>&1 &
( $c -B slice.py left_shin right_shin && $c -B arrange.py && PYTHONPATH=/tmp/duck-3mf-test $c -B arrange.py verify && $c -B arrange.py slice && $c -B sheet.py ) >/tmp/p3print.log 2>&1 &
( $c -B view.py && blender -b -t 2 -P compare_render.py && blender -b -t 2 -P render.py ) >/tmp/p3view.log 2>&1 &
$r -B demonstrate.py >/tmp/p3asm.log 2>&1 &
wait
