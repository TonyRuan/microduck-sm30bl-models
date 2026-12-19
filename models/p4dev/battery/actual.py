from pathlib import Path
import sys,numpy as np,hashlib,trimesh as tm,json
from scipy.spatial.transform import Rotation
D=Path(__file__).resolve().parent;K=D.parent/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(K/'geom'))
from cadcheck import Guard,make,dump,sha,fcl
from scipy.spatial import ConvexHull
def build(t):
 return make(np.array(t.vertices,float),np.array(t.faces,np.int32))
def check(g,p):
 a=np.load(p);q=a['qpos'];R,t=g.fk(q)
 assert np.allclose(g.origin,[0,0,180])
 up=Rotation.from_quat(np.roll(q[:,3:7],-1,axis=1)).as_matrix()[:,2]
 hits={};floor={};gaps={};boxCounts={}
 for key in ['battery','controller','rear_tray','bands','pads','exit']:
  v=tm.load_mesh(D/(key+'.stl'))
  mesh=build(v)
  plane=np.min(up@(v.convex_hull.vertices-g.origin).T,axis=1)+q[:,2]*1000
  k=int(np.argmin(plane))
  floor[key]={'min_mm':float(plane[k]),'sample':k,'under_zero_samples':int(np.sum(plane<0))}
  for i,(n,j,verts,faces)in enumerate(g.raw):
   if j==0:continue
   o=g.objects[i];M=R[:,j]
   mid=M@g.mid[i]+t[:,j];h=np.abs(M)@g.half[i]
   ix=np.flatnonzero((mid+h>v.bounds[0]).all(axis=1)&(mid-h<v.bounds[1]).all(axis=1))
   if ix.size==0:continue
   boxCounts[key+'/'+n]=len(ix)
   for k in ix:
    o.setTransform(fcl.Transform(M[k],t[k,j]))
    if fcl.collide(o,mesh,fcl.CollisionRequest(),fcl.CollisionResult()):hits.setdefault(key+'/'+n,[]).append(int(k))
 print(p.stem,len(q),'min_floor',[(a,round(v['min_mm'],2))for a,v in floor.items()],'collisions',[(k,len(v))for k,v in hits.items()],flush=True)
 return dict(file_sha256=sha(p),sample_count=len(q),dt=float(a['dt']) if 'dt' in a else None,ground=floor,hits=hits,box_candidates=boxCounts)
if __name__=='__main__':
 g=Guard(K/'simulation/trainer.xml')
 files=list(map(Path,sys.argv[1:]))or sorted((D.parent/'recovery/results').glob('*.npz'))
 print('origin',g.origin,len(g.names),flush=True)
 rows={p.stem:check(g,p)for p in files}
 dump(D/'p4recovery.json',{'hashes':g.hashes,'records':rows})
