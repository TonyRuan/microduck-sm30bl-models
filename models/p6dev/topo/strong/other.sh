#!/bin/zsh
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B ../head/firm.py >validate.log
$c -B work/arrange.py >arrange.log
$c -B work/arrange.py slice >slice.log &
a=$!
$c -B assembly/audit.py >assembly/audit.log &
b=$!
$r -B assembly/frame.py >assembly/render.log &
f=$!
$c -B render.py P6F_Sim >render.log
$c -B work/arrange.py verify >verify.log
wait $a;wait $b;wait $f
$c -B work/sheet.py >sheet.log
for k in head_L head_R face lower_bill body_L body_R;do cp P6F_FDM/print/$k.stl P6F_Skins/print;done
cp P6F_FDM/plates/{09*,10*,11*,12*} P6F_Skins/plates
$c -B work/exterior.py >ext.log
$r -B sim/dynamics.py >gravity.log
$r -B P6F_Sim/rl/selftest.py --jobs 3 --out P6F_Sim/rl/selftest.json >P6F_Sim/rl/selftest.log
for k in nominal blind range;do
  for i in {1..150};do [[ -s P6F_Sim/out/${k}_new/summary.json ]] && break; sleep 2; done
  $c -B sim/envelope.py ${k}_new >${k}_envelope.log
done
