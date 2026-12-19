set -e
r=/tmp/microduck-rl-env/bin/python;c=/tmp/microduck-cad-env/bin/python
$r -Bu solve/finish.py >/tmp/finish
$r -Bu P6/evaluate.py >/tmp/finals
cat /tmp/finals
ls P6/verified/*.npz|xargs -P3 -n3 $c -Bu P6/cad.py &
$r -Bu P6/evaluate.py --mode stress >/tmp/stress6
$r -Bu P6/evaluate.py --mode single >/tmp/single6
wait
