set -e
cd "$(dirname "$0")"
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$r -B design.py > /tmp/duck_design.log
$r -B motion.py >/tmp/duck_act.log 2>&1 &
for k in rocker rockdirect;do $c -B support/compare.py $k >/tmp/duck_contact_$k.log 2>&1 & done
$r -B walk_test.py >/tmp/duck_rock_walk.log 2>&1 &
blender -b -t 4 -P combined_render.py > /tmp/duck_final_combined.log 2>&1 &
wait
$c -B rock_check.py >/tmp/duck_rockcad.log 2>&1
