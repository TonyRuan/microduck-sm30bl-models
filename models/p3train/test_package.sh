set -eu
"$c" -B package_r1.py
a=$(mktemp -d /tmp/p3test.XXXXXX)
echo "$a" >/tmp/testr1path
unzip -q ../MicroDuck_P3_Sim_R1.zip -d "$a"
cd "$a/MicroDuck_P3_Sim_R1"
"$r" -Bu verify.py
(cd observer; "$r" -B selftest.py)
(cd hop; "$r" -B audit.py)
(cd walk; "$r" -B check.py > "$a/walkcheck.log")
shasum -a 256 -c SHA256SUMS > "$a/checksum.log"
"$r" -B - <<'PY'
from pathlib import Path
import re
import imageio.v2 as iio
for p in Path('.').rglob('*.html'):
 if p.parts[0] in ('jump','simulation'):continue
 for x in re.findall('(?:href|src)="(.*?)"',p.read_text()):
  if not x.startswith(('http','#')):assert (p.parent/x).exists(), (p,x)
for file,n in [('recovery',782),('skills',650)]:
 with iio.get_reader('media/'+file+'.mp4')as reader:
  assert reader.count_frames()==n
  assert reader.get_data(n-1).shape==(624,1120,3)
 print(file,n,'frames')
PY
echo PASS
