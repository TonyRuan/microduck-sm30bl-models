from prepare import *
import tempfile,subprocess,sys,zipfile,csv
import xml.etree.ElementTree as ET
import numpy as np
def checkzip(z,d):
 with zipfile.ZipFile(D/(z+'.zip'))as f:f.extractall(d)
 root=d/z
 for row in (root/'SHA256SUMS').read_text().splitlines():
  val,rel=row.split('  ',1);assert sha(root/rel)==val
 return root
with tempfile.TemporaryDirectory()as folder:
 d=Path(folder);f=checkzip('P6I_FDM',d);mini=checkzip('P6I_shins',d);s=checkzip('P6I_Sim',d)
 db=read(s/'data/parts.json');assert len(db)==27
 for k,row in db.items():
  assert sha(f/f'print/{k}.stl')==row['print_sha']==read(f/f'slicing/{k}.json')['sha256']
  assert sha(s/'P6/simulation'/row['dest'])==row['cad_sha']
  if 'shin'in k:assert sha(mini/f'{k}.stl')==row['print_sha']
 for k in ['seat','balance']:
  xml=s/f'P6/simulation/{k}.xml'
  for m in ET.parse(xml).findall('.//*[@file]'):assert (xml.parent/m.get('file')).is_file(),m.get('file')
  assert sha(xml)==read(s/f'checks/validated/{k}_assets.json')['xml_sha256']
 for p in s.rglob('*.py'):compile(p.read_text(),str(p),'exec')
 for p in (s/'out').glob('*/*.npz'):assert read(p.with_name(p.stem+'_cad.json'))['sha256']==sha(p)
 for p in s.rglob('*.md'):
  import re
  for url in re.findall(r'\]\((.*?)\)',p.read_text()):
   if not url.startswith(('http','#')) and not(p.parent/url).is_file():print('link?',p.relative_to(s),url[:65])
 def run(args):
  print(args,flush=True);subprocess.run([sys.executable,'-B',*args.split()],cwd=s,check=True)
 run('rl/selftest.py --checks-only')
 run('run.py new nominal --tags prone --jobs 1 --out verify')
 with np.load(s/'verify/nominal_new/prone.npz')as z,np.load(s/'out/nominal_new/prone.npz')as stored:
  for k in ['qpos','torque','vel','ctrl']:assert np.array_equal(stored[k],z[k]),k
 run('tools/analyze.py . --out tmp_torque --suites nominal')
 run('report.py')
 print('OK archives + XML + reproducible 18500 steps',flush=True)
