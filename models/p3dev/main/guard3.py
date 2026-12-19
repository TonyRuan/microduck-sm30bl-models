from init import *
import numpy as np
V=S
save=write
import multiprocessing as mp
def init():
 global g,scan
 sys.path.insert(0,str(R/'form15'))
 import check15
 from validate import init as new,add
 from base import shift
 from audit import files as lightweight,parts
 import trimesh as tm
 g,_=new();scan=check15.check
 for j,k in enumerate(g.joint_names):g.centers[j]+=shift(k+'/',10,0,0)
 files={k:S/'assets'/(k.split('/')[-1]+'.stl')for k in ['trunk','head_yaw_roll','skin/head_L','skin/head_R','left_roll_pitch','right_roll_pitch']}
 for side in ['left','right']:
  files[side+'_shin']=S/'assets/P3'/(side+'_shin.stl')
  files['skin/'+side+'_foot']=S/'assets/P2'/(side+'_foot.stl')
 assert set(files)<=set(g.names)
 with np.load(R/'fit_42/training/cad_guard/triangles.npz')as arr:
  for i,k in enumerate(g.names):
   v=shift(k,10,0,0)
   if k not in files and not np.any(v):continue
   if k in files:M=tm.load(files[k])
   elif k.split('/')[-1]in lightweight:M=tm.load(lightweight[k.split('/')[-1]]).apply_transform(parts[k.replace('skin/','').replace('/','__')]['matrix'])
   else:M=tm.Trimesh(arr[f'v{i}'],arr[f'f{i}'],process=False)
   add(g,k,g.node[i],M.apply_translation(v))
 assert list(g.joint_names)==list(read(V/'bounds.json'))
def job(z):
 n,q=z;a=scan(q,g);print(n,a['count'],a['clashes'],list(a['hits'])[:5],flush=True);return n,a
if __name__=='__main__':
 init()
 rng=np.random.default_rng(33309);low,high=np.deg2rad(list(read(V/'bounds.json').values())).T
 jobs=[('balance_walk',np.load(E/'balance_tuned.npz')['qpos'][:,7:]),('sample',rng.uniform(low,high,(1200,15))),('corners',np.where(rng.integers(0,2,(800,15)),low,high))]

 for f in ['balance_quick','balance_p2','balance_head']:
  path=E/(f+'.npz')
  if path.exists():jobs.append((f,np.load(path)['qpos'][:,7:]))
 for path in (D/'traces').glob('*.npz'):
  jobs.append((path.stem,np.load(path)['qpos'][::4,7:]))
 out=dict(map(job,jobs))
 save(E/'surface_checks.json',out)
