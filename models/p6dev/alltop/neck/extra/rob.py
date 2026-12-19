from pathlib import Path
import sys
E=Path(__file__).resolve().parent
sys.path.insert(0,str(E.parent))
from mouth import *
import solver, extract as ext
from validate import grids
from scipy.linalg import eigvalsh
def recon(radius=.67):
 arr=np.load(D/'arc.npz');h=float(arr['h']);lo=arr['lo']
 val=radius-arr['delta']
 val[[0,-1]]=-.6;val[:,[0,-1]]=-.6;val[:,:,[0,-1]]=-.6
 tool=isosurface(val,lo+h*.5,h,.058)
 B=bodies();s=solid(gross(k))
 for tag in [k1,k2]:
  ref=solid(B[tag]);cur=s^ref
  if cur.volume()<.000001:continue
  a,b=np.array(cur.bounding_box()).reshape(2,3)
  box=md.Manifold.cube(b-a+3.6).translate(a-1.8)
  s-= (ref^box).hull().minkowski_sum(md.Manifold.sphere(.54,32))
 return max((s-tool).decompose(),key=lambda q:q.volume())
def check(m,dx):
 a=read(D/f'verify/{k}/print_{dx:.3f}.json')
 C=np.array(a['compliance']);c=solver.System(k,m,dx).C
 return min(eigvalsh(C,c)),min(C.diagonal()/c.diagonal())
def opt():
 m=mesh(recon())
 np.savez_compressed(E/'raw.npz',v=m.vertices,f=m.faces)
 print('gross',m.volume,check(m,1.54),flush=True)
 solver.gross=lambda name:m
 solver.params[k]=(1.46,.63,3.96)
 solver.out=E;solver.spectral=True
 solver.Opt(k,*solver.params[k][1:]).solve()
def cut(ts):
 s=solid(fromnpz(E/'raw.npz'));ext.source='extra'
 for t in ts:
  p=E/f'{t}.stl'
  try:u,e,lost=ext.export(k,s-ext.headtool(k,t),p)
  except Exception as err:print('fail',t,err,flush=True);continue
  m=u.apply_transform(pose(k))
  print('candidate',t,round(m.volume),np.round(check(m,1.54),4),flush=True)
if __name__=='__main__':
 if 'cut'not in sys.argv:opt()
 cut([.38,.45,.50,.54,.57,.60,.63,.66])
