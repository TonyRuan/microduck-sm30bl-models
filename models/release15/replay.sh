set -e
r=/tmp/microduck-rl-env/bin/python
cd MicroDuck_SM30BL_P1
for i in {1..60}; do if [ checks/walk_tests.json -nt simulation/tuned.json ];then break;fi; sleep 1; done
test checks/walk_tests.json -nt simulation/tuned.json
$r -B ../../form15/video15.py --scene simulation/balance.xml --trace checks/balance_tuned.npz --output walk.mp4
$r -B ../../form15/video15.py --scene simulation/balance.xml --trace checks/balance_tuned.npz --output feet.mp4 --slow
