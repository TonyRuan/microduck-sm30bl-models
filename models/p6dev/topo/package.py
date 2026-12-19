from pathlib import Path
import hashlib,zipfile,csv,json,re
from urllib.parse import unquote
H=Path(__file__).resolve().parent;D=H.parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def include(f):
 if f.name in ('.DS_Store','SHA256SUMS') or '__pycache__' in f.parts or f.suffix in ('.so','.pyc'):return False
 if 'out' in f.parts and f.suffix=='.npz' and 'nominal_new' not in f.parts:return False
 if 'probe' in f.parts and 'runs' in f.parts:return False
 if f.name=='balance_intervals.json':return False
 return True
def get(p):return json.loads(p.read_text())
import sys
ver=sys.argv[1];assert ver in 'EF'
root=D if ver=='E' else H/'strong'
dirs=[root/('P6'+ver+'_'+t) for t in ['Skins','FDM','Sim']]
T,K,R=dirs
for p in (D/'P6B_FDM/print').glob('*.stl'):
 assert ((T/'print'/p.name).exists())==(sha(p)!=sha(K/'print'/p.name))
for k,v in get(K/'checks/change.json').items():
 assert sha(T/f'print/{k}.stl')==sha(K/f'print/{k}.stl')==v['sha256']
 assert sha(R/f'P6/simulation/assets/{k}.stl')==v['assembly_sha256']
assert sha(K/'simulation/seat.mass.json')==sha(R/'P6/simulation/seat.mass.json')
assert all(not any(vals)for vals in get(K/'guide/hits.json').values())
for f in (R/'out').glob('*/*_cad.json'):assert get(f)['geometry_sha256']==get(R/'P6/geom/seat_intervals.json')['sig']
assert len(list((R/'out').glob('*/*_cad.json')))==120
for d in dirs:
 paths=sorted(p for p in d.rglob('*')if p.is_file() and include(p))
 for p in paths:
  if p.suffix=='.html':
   for name in re.findall(r'(?:src|href)="([^"]+)"',p.read_text()):
    if name.startswith(('data:','http','#','mailto:')):continue
    t=(p.parent/unquote(name).split('#')[0]).resolve()
    if not t.exists() or not t.is_relative_to(d) or (t.is_file() and t not in paths): print('BROKEN',p.relative_to(d),name)
 if d!=R:
  for csvfile in ('分盘清单.csv','打印件清单.csv'):
   for a in list(csv.reader((d/csvfile).open(encoding='utf-8-sig')))[1:]:
    assert sha(d/a[0])==a[-1]
  assert all(not get(p)['skips'] for p in (d/('checks' if d==T else 'checks/slicing')).glob('*.json') if 'skips' in get(p))
 sums=d/'SHA256SUMS';sums.write_text(''.join(sha(p)+'  '+str(p.relative_to(d))+'\n'for p in paths))
 name=D/(d.name+'.zip')
 with zipfile.ZipFile(name,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
  for p in paths+[sums]:z.write(p,p.relative_to(d.parent))
 with zipfile.ZipFile(name) as z:
  assert z.testzip() is None
  for row in sums.read_text().splitlines():
   h,f=row.split('  ',1);assert hashlib.sha256(z.read(d.name+'/'+f)).hexdigest()==h
 print(name.name,len(paths),round(name.stat().st_size/1e6,2),'MB',flush=True)
(D/('P6'+ver+'_SHA256SUMS')).write_text(''.join(sha(D/(d.name+'.zip'))+'  '+d.name+'.zip\n'for d in dirs))
