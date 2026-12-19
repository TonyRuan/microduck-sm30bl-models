from pathlib import Path
import sys,inspect
D=Path(__file__).resolve().parent;P=D.parents[2]
sys.path.insert(0,str(P/'fit_42/paths/head'))
from build import dies,BooleanStation,md,tm,np,pin
import json
A=(P/'agile_hardware/frame/cut.py').read_text()
exec(A[A.index('def envelope'):A.index('def build(')])
def mesh(s):
 m=s.to_mesh64();return tm.Trimesh(m.vert_properties[:,:3],m.tri_verts)
def solid(m):
 return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='float64'),np.array(m.faces,dtype='uint64')))
if __name__=='__main__':
 die=dies(BooleanStation())
 lay=json.loads((P/'compact_small/outputs/frame/placement.json').read_text())['links']
 for k in ['head_carrier','head_pitch_yaw','head_yaw_roll']:
  s=solid(tm.load(D/f'prior/full/STL/{k}.stl'))
  for c in trim(k):s=s^c
  s=s-die[k]
  for p in lay[k]['ports']:
   n=np.array(p['normal'])
   for h in p['holes']:
    s-=pin(3.05,np.array(h),n,3.51,120.)
  s=max(s.decompose(),key=lambda x:x.volume())
  f=mesh(s);print(k,f.is_volume,f.volume,len(f.faces))
  np.savez_compressed(D/f'prior/{k}.npz',v=f.vertices,f=f.faces)
