"""Rebuild the selected solids from P3, including optional fresh 6-DOF FE and plane ranking.
The generated files live under src/work and are for analysis, not the master print folder."""
from base import *
from zipfile import ZipFile
import fea, hashlib, rate
from scipy.linalg import eigvalsh
from scipy.spatial import cKDTree
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build():
 master=read(D.parent/'summary.json')['parts']
 with ZipFile(D/'P3_inputs.zip')as z:
  for k in keys:z.extract(k+'.stl',D/'raw')
 for sub in ['work/cad','work/print','trial']:(D/sub).mkdir(exist_ok=True,parents=True)
 for k in keys:
  row=master[k];assert sha(source(k))==row['stock_sha256']
  base=shape(stock(k));s=base
  for n,d in row['cuts']:
   v=np.asarray(n);s=s.trim_by_plane(v/np.linalg.norm(v),d/np.linalg.norm(v));s=max(s.decompose(),key=lambda b:b.volume())
  s=s.simplify(.000035);dst=D/'work/cad'/f'{k}.stl';asmesh(s).export(dst)
  m=tm.load(dst);q=shape(m)
  loss=[];entry=[]
  for v in layout[k]['ports']:
   for h in v['holes']:
    h=np.array(h);n=np.array(v['normal'])
    land=pin(4.3,h,n,.01,3.49)
    loss.append(float((base^land).volume()-(q^land).volume()))
    entry.append(float((q^pin(2.85,h,n,5.15,120)).volume()))
  assert max(map(abs,loss))<.001 and max(map(abs,entry))<.001 and abs((q-base).volume())<.1
  assert m.is_volume and m.body_count==1 and abs(m.volume-row['new_volume_mm3'])<.1
  v=m.copy().apply_transform(print_tf(k));v.apply_translation(-v.bounds[0]);pp=D/'work/print'/dst.name;v.export(pp)
  assert cKDTree(tm.load(pp).vertices).query(tm.transform_points(m.vertices,row['print_transform_mm']))[0].max()<.00005
  print(k,'CAD hash matches',sha(dst)==row['cad_sha256'],'print hash matches',sha(pp)==row['print_sha256'],flush=True)
  if '--fea' in sys.argv:
   for dx in (1.8,1.6):
    x=fea.run(k,dx,'work')
    ck=read(D.parent/'checks'/f'{k}_fea.json')[str(dx)]['modified']
    print('max abs ratio error',np.max(abs(np.array(x['eigen'])-ck['eigen'])),flush=True)
  if '--rank' in sys.argv:
   fea.test(k,1.6,source(k),base=True)
   rate.screen(k)
if __name__=='__main__':build()
