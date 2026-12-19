set -eu
r=/tmp/microduck-rl-env/bin/python
c=/tmp/microduck-cad-env/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
cd P6I_Sim
for x in nominal_new derate_new fine_new blind_new range_new nominal_legacy sensitivity_new;do
 until test -s out/${x}/summary.json; do sleep 2;done
 opt='';if test "$x" != nominal_new;then opt=--no-ground;fi
 $c -B checks/audit.py out/${x} $opt --jobs 8 >${x}_audit.log 2>&1
done
$r -B report.py >result.log
cd ..
$r -B trajectory.py >trajectory.log
$r -B torque/analyze.py P6I_Sim --out P6I_Sim/torque --suites nominal blind range derate fine --baseline ../p6h/baseline >final_torque.log 2>&1
$r -B torque/plot.py P6I_Sim/torque >>final_torque.log 2>&1
$r -B torque/analyze.py P6I_Sim --out P6I_Sim/data/original_controller --suites nominal --version legacy --baseline ../p6h/baseline >raw.log 2>&1
