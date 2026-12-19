from pathlib import Path
import zipfile,hashlib,os,sys,tempfile,re,json,subprocess,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
B=D/'study'
Z=D/'Balance15-study.zip'
with zipfile.ZipFile(Z,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as w:
 for f in sorted(B.rglob('*')):
  if not f.is_file() or f.name.startswith('.') or '__pycache__' in f.parts:continue
  if f.suffix=='.npz' and f.stem not in ('balance_tuned','simple_full_control','balance_poses_deg','ready_poses_deg'):continue
  w.write(f,'Balance15/'+str(f.relative_to(B)))
with tempfile.TemporaryDirectory()as t:
 with zipfile.ZipFile(Z)as w:
  assert w.testzip() is None;print(len(w.namelist()),Z.stat().st_size,flush=True);w.extractall(t)
 r=Path(t)/'Balance15';s=r/'simulation'
 for f in r.glob('*.md'):
  for url in re.findall(r'\]\(([^)]+)\)',f.read_text()):
   if not url.startswith('http'):assert (r/url).exists(),url
 for f in s.glob('*.xml'):
  for mesh in ET.parse(f).findall('asset/mesh'):
   assert (s/mesh.get('file')).is_file()
 def read(p):return json.loads((r/'metrics'/p).read_text())
 def run(script):subprocess.run([sys.executable,'-B',script],cwd=s,check=True)
 old=read('trials.json');sc=read('loadcases.json')
 run('duck_env.py');run('reserve.py')
 if len(sys.argv)>1:
  run('loadtest.py');run('verify.py')
  n=read('trials.json');assert len(n)==len(old)
  for a,b in zip(old,n):
   for k in ['rms','dx','dy','sat','sec','lift','slip']:assert abs(a[k]-b[k])<1.e-7,(a,b)
  for case,z in sc.items():
   for motion in ['dip_15','nod2.5','stand']:assert abs(z[motion]['max_Nm']-read('loadcases.json')[case][motion]['max_Nm'])<1.e-8
 print('PASS',flush=True)
