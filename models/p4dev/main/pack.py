from doc import *
from pathlib import Path
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def package(root):
 assert not check(root)
 allfiles=sorted(p for p in root.rglob('*')if p.is_file() and p.name not in ('.DS_Store','SHA256SUMS') and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.tmp'))
 for name in allfiles:
  if name.suffix=='.py':compile(name.read_bytes(),str(name),'exec')
  if name.suffix=='.json':json.loads(name.read_text())
 h=root/'SHA256SUMS';h.write_text(''.join(sha(f)+'  '+f.relative_to(root).as_posix()+'\n' for f in allfiles))
 zpath=root.with_suffix('.zip')
 with zipfile.ZipFile(zpath,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
  for p in [h]+allfiles:z.write(p,p.relative_to(root.parent))
 with zipfile.ZipFile(zpath)as z:
  assert z.testzip() is None
  for row in h.read_text().splitlines():
   key,name=row.split('  ',1)
   assert hashlib.sha256(z.read(root.name+'/'+name)).hexdigest()==key
 print(zpath.name,len(allfiles),round(zpath.stat().st_size/2**20,1),'MiB',sha(zpath),flush=True)
 return sha(zpath)+'  '+zpath.name+'\n'
docs()
(K.parent/'P4_SHA256SUMS').write_text(package(L)+package(K))
