from pathlib import Path
import json,csv,hashlib,zipfile,re,subprocess,sys,tempfile
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
O=D/'kit'
files=sorted([f for f in O.rglob('*') if f.is_file() and not f.name.startswith('.') and '__pycache__' not in f.parts and f.name!='SHA256SUMS'])
for p in O.rglob('*.md'):
 for ref in re.findall(r'\]\(([^)]+)\)',p.read_text()):
  if '://' not in ref: assert (p.parent/ref).exists(),(p,ref)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for row in list(csv.reader((O/'打印件清单.csv').open(encoding='utf-8-sig')))[1:]:
 assert sha(O/row[0])==row[-1]
for tag in ['full','pod']:
 src=ET.parse(D/'model'/(tag+'.xml')); dst=ET.parse(O/'simulation'/(tag+'.xml'))
 for a,b in zip(src.findall('asset/mesh'),dst.findall('asset/mesh'),strict=True):
  assert sha(D/'model'/a.get('file'))==sha(O/'simulation'/b.get('file'))
  a.set('file',b.get('file'))
 assert ET.tostring(src.getroot())==ET.tostring(dst.getroot())
 out=json.loads((O/'simulation'/(tag+'_walk.json')).read_text())
 assert out['scene_sha256']==sha(D/'model'/(tag+'.xml'))
 assert out['reference_sha256']==sha(O/'simulation'/(tag+'_control.json'))
 assert not out['out_of_bounds_ms']
 assert sum(a['mass_g']for a in json.loads((O/'simulation'/(tag+'_masses.json')).read_text()) if a['key']=='cargo')==250
(O/'SHA256SUMS').write_text(''.join(sha(p)+'  '+p.relative_to(O).as_posix()+'\n'for p in files))
fn=D/'SM30BL_Agile_Duck.zip'
with zipfile.ZipFile(fn,'w',zipfile.ZIP_DEFLATED,compresslevel=5) as z:
 for p in files+[O/'SHA256SUMS']:z.write(p,Path('SM30BL_Agile_Duck')/p.relative_to(O))
print(fn.stat().st_size,len(files))
with zipfile.ZipFile(fn) as z,tempfile.TemporaryDirectory() as tmp:
 assert z.testzip() is None
 z.extractall(tmp)
 sim=Path(tmp)/'SM30BL_Agile_Duck/simulation'
 subprocess.run([sys.executable,'-B','duck_env.py'],cwd=sim,check=True)
