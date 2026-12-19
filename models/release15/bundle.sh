set -e
r=/tmp/microduck-rl-env/bin/python; c=/tmp/microduck-cad-env/bin/python; export OPENBLAS_NUM_THREADS=1
$c -Bu pack.py zip
wk=$(mktemp -d /tmp/p1_unpacked.XXXXXX)
echo "$wk" >/tmp/p1_verified_dir
$c -B -m zipfile -e MicroDuck_SM30BL_P1.zip "$wk"
cd "$wk/MicroDuck_SM30BL_P1"
shasum -a 256 -c SHA256SUMS >/tmp/p1_unpacked_hash
wc -l /tmp/p1_unpacked_hash
cd simulation
$r -Bu duck_env.py
$r -Bu - <<'PY'
from verify import *
orig=read(O/'walk_tests.json')[0]
a=run(('balance','tuned',1.,0,.75,0,0))
for k in ['rms','dx','dy','alternations','sat','mass']: np.testing.assert_allclose(a[k],orig[k],atol=1.e-9)
print('20s target reproduced')
from loadtest import bodyload
b=bodyload('ready',9.7)
assert abs(b['nod2.5']['neck_max']-read(O/'loadcases.json')['ready']['nod2.5']['neck_max'])<1e-7
print('ready tested')
PY
