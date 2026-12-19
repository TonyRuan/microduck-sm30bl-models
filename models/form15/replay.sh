set -eu
cd "$(dirname "$0")"
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
export PYTHONDONTWRITEBYTECODE=1
$c finaltest.py > /tmp/regression_duck.log 2>&1 & walk=$!
sleep 3
$c balance.py simple > /tmp/regression_poses.log 2>&1 & p=$!
$c contact15.py >/tmp/regression_pressure.log 2>&1 & press=$!
$c prone.py simple >/tmp/regression_scan.log 2>&1 & sr=$!
$r bench15.py >/tmp/regression_motion.log 2>&1 & q=$!
blender -b -t 4 -P render15.py >/tmp/regression_render.log 2>&1 & b=$!
wait $p; wait $press; wait $q
$c diagram.py >/tmp/regression_chart.log 2>&1 & chart=$!
wait $walk
$c check15.py verify simple >/tmp/regression_cross.log 2>&1 & cross=$!
$r video15.py --scene scene/simple.xml --trace data/simple.npz --output simple.mp4 >/tmp/regression_video.log 2>&1 & v=$!
wait $sr;wait $b;wait $v;wait $cross;wait $chart
$c kit.py >/tmp/regression_kit.log
$r Simple15/simulation/duck_env.py >>/tmp/regression_kit.log 2>&1
$r Simple15/simulation/recheck.py >>/tmp/regression_kit.log
echo ALL_DONE
