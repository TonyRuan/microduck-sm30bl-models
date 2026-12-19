from common import *
import re,zipfile,collections
import numpy as np
from urllib.parse import unquote
from html.parser import HTMLParser
from xml.etree import ElementTree as ET
class Links(HTMLParser):
 def handle_starttag(self,tag,attrs):
  for k,v in attrs:
   if k in ('src','href'):check(f,v)
issues=[]
def check(p,s):
 if s.startswith('http'):return
 location=(p.parent/unquote(s.split('#')[0])).resolve()
 if not location.exists() or not location.is_relative_to(K):issues.append((p.name,s))
for f in K.rglob('*'):
 if not f.is_file():continue
 assert f.stat().st_size>0,f
 if f.suffix in ('.md','.json','.csv','.py','.html','.xml','.txt'):
  s=f.read_text()
  if '/Users/' in s or '/private/tmp' in s or '/tmp/' in s:print('LOCAL PATH',f.name)
  if f.suffix=='.md':
   for a in re.findall(r'\]\(([^)]+)\)',s):check(f,a)
  if f.suffix=='.html':
   Links().feed(s)
  if f.suffix=='.py':compile(s,f.name,'exec')
  if f.suffix=='.json':read(f)
  if f.suffix=='.xml':
   doc=ET.parse(f)
   for item in doc.findall('asset/mesh'):check(f,item.get('file'))
   assert sha(f)==read(E/(f.stem+'_trim.json'))['sha']
print('links',issues)
assert not issues
q=read(K/'guide/checks.json')
assert set(q['printing'])==set(num)
assert len(q['bolts'])==152 and sum(k['poses']for k in q['steps'])==53907 and all(k['peak_mm3']<q['cutoff_mm3']for k in q['steps'])
assert len(list(P.glob('*.stl')))==27 and len(list(G.glob('*.stl')))==3 and len(list(L.glob('*.3mf')))==13
for k in list(num)+gauge:
 meta=read(E/'slicing'/f'{k}.json')
 assert meta['sha256']==sha(out(k)) and meta['skips']==[] and meta['mass']>0
 if k in num:assert meta['sha256']==q['printing'][k]['sha256']
 if k in ['trunk','left_foot','right_foot','left_shin','right_shin','left_roll_pitch','right_roll_pitch','head_yaw_roll']:
  assert sha(S/'assets'/(k+'.stl'))==sha(D/'cad'/(k+'.stl'))
  v=read(E/f'{k}.json')
  if isinstance(v.get("sha256"),dict):v=dict(sha256=v["sha256"]["print"],cad_sha256=v["sha256"]["cad"])
  for key in ['sha256','cad_sha256']:
   if key in v: assert v[key]==sha(out(k)if key=='sha256'else S/'assets'/(k+'.stl')),(key,k)
allpieces=collections.Counter()
for p in read(E/'plates.json'):
 k=p['id'];f=L/(k+'.3mf')
 assert sha(f)==p['sha256']
 u=read(E/'slicing'/(k+'.json'))
 assert u['sha256']==sha(D/'bed/print'/(k+'.stl')) and not u['skips']
 assert np.min(u['bounds_xy'])>=0 and np.max(u['bounds_xy'])<=220
 for v in p['objects']:
  assert v['sha256']==sha(out(v['type']))
  allpieces[v['type']]+=p['count']
assert allpieces==dict(**num,**dict.fromkeys(gauge,1))
a=read(E/'balance_tuned.json')
for k,n in [('long',6),('walk_tests',15),('jitter',20),('jitter5',20)]:
 vals=read(E/(k+'.json'));assert len(vals)==n and all(abs(j['mass']-j['g']*.001-a['mass'])<1.e-10 for j in vals)
assert sum(v['count'] for v in read(E/'surface_checks.json').values()if not v['clashes'])==4288
assert abs(a['mass']*1000-sum(x['mass_g'] for x in read(E/'mass.json')))<1.e-6
assert np.load(E/'balance_tuned.npz')['torque'].shape==(20000,15)
assert len(list((K/'guide').glob('step_*.png')))==37
assert (K/'index.html').read_text().count('type="checkbox"')==15
if 'zip' not in sys.argv:exit()
def keep(p):return p.is_file() and p.name not in ('.DS_Store','SHA256SUMS')and not p.name.endswith('.pyc')and '__pycache__'not in str(p)
files=sorted(p for p in K.rglob('*')if keep(p));hashes=K/'SHA256SUMS'
hashes.write_text(''.join(sha(p)+'  '+str(p.relative_to(K))+'\n' for p in files))
path=K.with_suffix('.zip')
with zipfile.ZipFile(path,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5)as z:
 for p in files+[hashes]:
  z.write(p,p.relative_to(D))
with zipfile.ZipFile(path)as z:
 assert z.testzip() is None
 assert len(z.namelist())==len(files)+1
print('archive',len(files),path.stat().st_size,sha(path))
(D/'MicroDuck_SM30BL_P1.zip.sha256').write_text(sha(path)+'  '+path.name+'\n')
