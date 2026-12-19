from package import *
import zipfile,tempfile,re,urllib.parse
def audit():
 for h in K.rglob('index.html'):
  for path in re.findall(r'(?:href|src)="([^"]+)"',h.read_text()):
   if '://' in path:continue
   name=h.parent/urllib.parse.unquote(path.split('#')[0]);assert name.is_file(),(h,name)
 for row in list(csv.reader((K/'打印件清单.csv').open(encoding='utf-8-sig')))[1:]:assert sha(K/row[0])==row[-1]
 for f in K.rglob('*.json'):read(f)
 for src in V.glob('*.xml'):
  for mesh in ET.parse(src).findall('asset/mesh'):assert (V/mesh.get('file')).is_file()
 for n in ['P2_1_shin','P2_2_foot']:assert sha(A/(n+'.3mf'))==read(H/(n+'.json'))['sha3mf']
 for n in ['left_shin','right_shin','left_foot','right_foot']:assert read(H/'assembly.json')['sources'].get(n)==sha(V/'assets/P2'/(n+'.stl'))
 for file,n in [('p1_p1','P1'),('balance_tuned','P2')]:
  z=read(K/'impact'/(n+'_impact.json'))
  assert z['replay_max_abs_error']==0
  assert z['xml_sha256']==sha(V/z['xml']) and z['profile_sha256']==sha(V/z['profile'])
  archived=read(E/(file+'.json'))
  assert abs(archived['sat']-({'P1':5.255,'P2':.305}[n]))<1.e-10
 assert len(read(E/'sweep.json'))==67
 assert all(v['clashes']==0 for v in read(E/'surface_checks.json').values())
 for f in list(K.rglob('*.json'))+list(K.rglob('*.xml'))+list(K.rglob('*.py')):
  assert '/Users/'not in f.read_text(),f
def ship():
 audit()
 files=[f for f in sorted(K.rglob('*')) if f.is_file() and f.name not in ['SHA256SUMS','.DS_Store'] and '__pycache__'not in str(f)]
 index=K/'SHA256SUMS';index.write_text(''.join(sha(x)+'  '+str(x.relative_to(K))+'\n'for x in files))
 z=K.with_suffix('.zip')
 with zipfile.ZipFile(z,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5)as out:
  for f in files+[index]:out.write(f,str(f.relative_to(K.parent)))
 tmp=Path(tempfile.mkdtemp(prefix='p2-recheck-'))
 with zipfile.ZipFile(z)as test:
  assert not test.testzip();test.extractall(tmp)
 for f in files:assert sha(f)==sha(tmp/f.relative_to(K.parent))
 print(len(files),z.stat().st_size,sha(z))
 (D/'testlocation.txt').write_text(str(tmp/K.name))
if __name__=='__main__':ship()
