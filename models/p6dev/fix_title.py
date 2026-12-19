from pathlib import Path
import hashlib,zipfile,io,shutil
D=Path('P6')
records={}
def sha(s):return hashlib.sha256(s).hexdigest()
for path in (D/'plates').glob('*.3mf'):
 b=io.BytesIO();old=path.read_bytes()
 with zipfile.ZipFile(path)as p,zipfile.ZipFile(b,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=7) as q:
  for x in p.namelist():q.writestr(x,p.read(x).replace(b'SM30BL P4 /',b'SM30BL P6 /'))
 with zipfile.ZipFile(path) as p,zipfile.ZipFile(b)as q:
  assert q.testzip()is None
  for x in p.namelist():assert p.read(x).replace(b'SM30BL P4 /',b'SM30BL P6 /')==q.read(x)
 records[sha(old)]=sha(b.getvalue());path.write_bytes(b.getvalue())
 s=Path('P6_First_Print')/path.name
 if s.exists():shutil.copy2(path,s)
for root in (D,Path('P6_First_Print'),Path('prod/bed')):
 for x in root.rglob('*'):
  if x.suffix not in ('.json','.csv','.md','.txt'):continue
  src=x.read_bytes();v=src
  for k,p in records.items():v=v.replace(k.encode(),p.encode())
  if v!=src:x.write_bytes(v);print(x)
