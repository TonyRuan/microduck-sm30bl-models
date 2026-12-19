from document import *
import zipfile,unicodedata
from urllib.parse import unquote
def keep(f):
 if f.name in ('.DS_Store','SHA256SUMS') or '__pycache__' in f.parts or f.suffix in ('.so','.pyc','.dylib'):return False
 if 'out' in f.parts and f.suffix=='.npz' and 'nominal_new' not in f.parts and R in f.parents:return False
 return f.is_file()
def check():
 for name in ['打印件清单.csv','分盘清单.csv']:
  for row in tab(P/name)[1:]:assert sha(P/row[0])==row[-1],row
 assert sha(P/'simulation/seat.mass.json')==sha(S/'seat.mass.json')
 assert all(not any(vals)for vals in read(P/'guide/hits.json').values())
 assert len(list((P/'print').glob('*.stl')))==27 and len(list((P/'plates').glob('*.3mf')))==13
 sig=read(R/'P6/geom/seat_intervals.json')['sig']
 files=list((R/'out').glob('*/*_cad.json'))
 assert len(files)==120
 for f in files:
  c=read(f)
  assert c['geometry_sha256']==sig and c['count']==18500 and c['stride']==1 and sha(f.with_name(f.stem[:-4]+'.npz'))==c['source_sha256']==c['sha256'],f
 assert len(tab(R/'data/results.csv'))==121
 for k,v in read(D/'changes.json').items():
  assert sha(P/'print'/(k+'.stl'))==v['final_sha256']
  if v['adopt']:assert sha(S/v.get('asset',v['file']))==v['assembly_sha256'],k
 for k,v in read(A/'checks/change.json').items():
  assert sha(P/f'print/{k}.stl')==v['sha256']
  assert sha(S/f'assets/{k}.stl')==v['assembly_sha256']
 assert sum(x['adopt'] for x in read(D/'changes.json').values())==14
 print('verified meshes and trajectories')
 errors=[]
 for root in (P,R,Z):
  for p in root.rglob('*.html'):
   for val in re.findall(r'(?:src|href)="([^"]+)"',p.read_text()):
    if val.startswith(('http:','https:','data:','#','mailto:')):continue
    tg=p.parent/unquote(val.split('#')[0])
    if not tg.exists() or not tg.resolve().is_relative_to(root):errors.append((str(p.relative_to(D)),unquote(val)[:100]))
 if errors:print(errors[:20]);raise ValueError(len(errors))
 print('verified offline links')
def build(root):
 dest=D.parent/(root.name+'.zip')
 files=sorted(f for f in root.rglob('*')if keep(f))
 rel=lambda f:unicodedata.normalize('NFC',f.relative_to(root).as_posix())
 h={rel(f):sha(f)for f in files}
 assert len(h)==len(files)
 sums=root/'SHA256SUMS'
 sums.write_text(''.join(f'{s}  {n}\n'for n,s in h.items()))
 with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=4)as z:
  for f in files+[sums]:z.write(f,root.name+'/'+rel(f))
 with zipfile.ZipFile(dest)as z:
  assert z.testzip()is None and len(z.namelist())==len(files)+1
  for n,s in h.items():assert hashlib.sha256(z.read(root.name+'/'+n)).hexdigest()==s,n
 print(dest.name,len(files),round(dest.stat().st_size/1e6,2),'MB',flush=True)
 return f'{sha(dest)}  {dest.name}\n'
if __name__=='__main__':
 for name in ['density.html','overlay.png']:cp(base/'P6F_Sim'/name,Z/name)
 for name in ['document.py','studyplus.py','pack.py']:cp(D/name,Z/'integration'/name)
 check()
 (D.parent/'P6G_SHA256SUMS').write_text(''.join(build(root)for root in (P,R,Z)))
