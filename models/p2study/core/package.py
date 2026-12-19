from build import *
import csv,hashlib
K=D.parent/'MicroDuck_P2';V=K/'simulation';E=K/'checks';A=K/'trial_parts';H=K/'hardware'
for x in (K,V,E,A,H):x.mkdir(exist_ok=True,parents=True)
def cp(x,y):
 y.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(x,y)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def table(f,rows):
 with f.open('w',encoding='utf-8-sig',newline='')as out:csv.writer(out).writerows(rows)
def sim(pf='g90'):
 for n,src in [('balance',O/'b10.xml'),('p1',S/'balance.xml')]:
  root=ET.parse(src)
  for a in root.findall('asset/mesh'):
   actual=(src.parent/a.get('file')).resolve()
   path=Path('assets')/actual.name
   if not actual.is_relative_to(S):path=Path('assets/P2')/actual.name
   cp(actual,V/path);a.set('file',str(path))
  root.write(V/(n+'.xml'),encoding='utf-8',xml_declaration=True)
 for f in ['bounds.json','duck_env.py','requirements.txt','foot.py','feedback.py','residual_test.py']:cp(S/f,V/f)
 cp(S/'tuned.json',V/'p1.json');cp(D/(pf+'.json'),V/'tuned.json')
 cp(O/'b10_mass.json',E/'mass.json')
 replay=(D/'replay.py').read_text().replace("D.parent/'results'","D.parent/'checks'")
 (V/'verify.py').write_text(replay)
 shutil.copytree(P/'licenses',K/'licenses',dirs_exist_ok=True)
 shutil.copytree(D.parent/'push/report',K/'jump',dirs_exist_ok=True)
 f=K/'jump/README.md'
 f.write_text(f.read_text().replace('/path/to/P1/simulation/balance.xml','../simulation/p1.xml').replace('/path/to/P2/simulation/b10.xml','../simulation/balance.xml').replace('P1 取 P1 工程包中的 simulation/balance.xml，P2 取对应的 b10 版本。','P1 和 P2 文件都放在本包 simulation 目录。'))
 for n in ['primary','shape','legs','duel','choice','choiceB','robustness','long']:
  if (D/(n+'.json')).exists():cp(D/(n+'.json'),E/'trials'/(n+'.json'))
def assembly():
 for side in ['left','right']:
  for b,src in [('foot',L/'m0'),('shin',L/'d10_x0')]:
   k=side+'_'+b;g=src/'check' if b=='foot' else src
   sfile=src/'print'/(k+'.stl');cp(sfile,A/sfile.name)
   for suf in ['.json','_slice.json']:cp(g/(k+suf),H/(k+suf))
   assert sha(sfile)==read(H/(k+'_slice.json'))['sha256']
 shutil.copytree(L/'accepted',H,dirs_exist_ok=True)
def plate():
 import trimesh as tm,subprocess
 sys.path.insert(0,str(R/'release15'));from arrange import mf
 for j,(elem,mode) in enumerate([('shin','grid35'),('foot','flat25')]):
  name='P2_'+str(j+1)+'_'+elem
  vlist=[];xs=[]
  for side in ['left','right']:
   k=side+'_'+elem
   v=tm.load(A/(k+'.stl'));assert v.is_volume and v.body_count==1 and abs(v.bounds[0,2])<.0001
   vlist.append((k,v));xs.append(v.extents[0])
  x=110-(sum(xs)+18)*.5
  for k,v in vlist:
   v.apply_translation([x,110-v.extents[1]/2,0]-v.bounds[0]);x+=v.extents[0]+18
  mf(A/(name+'.3mf'),vlist)
  g=tm.load_scene(A/(name+'.3mf'));a=list(g.dump());assert len(a)==2
  for k,v in vlist:
   nr=min(a,key=lambda t:np.linalg.norm(t.bounds-v.bounds))
   np.testing.assert_allclose(nr.triangles,v.triangles,atol=1.e-5);assert nr.is_volume and nr.body_count==1
  tm.util.concatenate([v for _,v in vlist]).export(O/(name+'.stl'))
  f=Path('/tmp/microduck-slicer-cj4j/wasm')
  st=subprocess.check_output(['node',str(R/'release15/slice.mjs'),str(f/'package/dist'),str(f/'defs'),'frame',name,mode,str(O)])
  z=json.loads(st);assert not z['skips'] and z['sha256']==sha(O/(name+'.stl'))
  z['sha3mf']=sha(A/(name+'.3mf'));z['geometry']={k:v.extents for k,v in vlist}
  save(H/(name+'.json'),z);print(name,z['layers'],z['mass'],z['total_g'],z['bounds_xy'])
if __name__=='__main__':
 for arg in sys.argv[1:]:globals()[arg]()
