r=/tmp/microduck-rl-env/bin/python
export OPENBLAS_NUM_THREADS=1 MODEL=../MicroDuck_SM30BL_P1/simulation/balance.xml
OUT=$1 $r -uB latest.py $2 > $1.log 2>&1
tail -6 $1.log
