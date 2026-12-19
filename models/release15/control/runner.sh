r=/tmp/microduck-rl-env/bin/python
export OPENBLAS_NUM_THREADS=1 MODEL=../MicroDuck_SM30BL_P1/simulation/balance.xml
OUT=stable_check $r -uB probe.py stable > stable.log 2>&1
$r -uB adaptive.py > adapt.log 2>&1
tail -4 adapt.log
