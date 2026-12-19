from system_base import *
from validate import run,grids
import solver
import extract as ext
from remap import dies,BooleanStation,pin
k='head_carrier';path=D/'opened'
def raw():
 # Remove early XY/XZ envelope pair, retain datum, maximum print and assembly extents and fitting dies.
 old=loadpart(k);s=solid(tm.load(D/f'prior/full/STL/{k}.stl'))
 for m,T in [(old,np.eye(4)),(tm.load(PR/f'{k}.stl'),pose(k))]:
  box=md.Manifold.cube(m.extents-.36).translate(m.bounds[0]+.18).transform(T[:3])
  s=s^box
 s-=dies(BooleanStation())[k]
 for q in ports(k):
  n=np.array(q['normal'])
  for h in q['holes']:s-=pin(3.05,np.array(h),n,3.51,120.)
 s-=ext.guards(k)
 out=solid(old)+s
 out=max(out.decompose(),key=lambda x:x.volume())
 m=mesh(out);print('change',old.volume,m.volume,'islands',m.body_count,flush=True)
 np.savez_compressed(path/'gross.npz',v=m.vertices,f=m.faces)
 return m
def optimize(m):
 solver.gross=lambda name:m
 solver.params[k]=(1.41,.71,4.)
 solver.out=path
 solver.spectral=True
 solver.Opt(k,*solver.params[k][1:]).solve()
def generate(m):
 ext.source='opened'
 from validate import run,grids
 tags=[]
 for t in [.14,.21,.27,.33,.39,.44,.49]:
  tag=f'o{round(t*100):02d}'
  try:
   u,e,l=ext.export(k,solid(m)-ext.headtool(k,t),ext.path(k,tag))
   print(tag,u.volume,e,len(l),flush=True);tags.append(tag)
  except ValueError as ex:print(ex,flush=True)
 run(k,tags,grids[k])
if __name__=='__main__':
 if len(sys.argv)==1:
  m=raw();optimize(m)
 else:m=fromnpz(path/'gross.npz')
 generate(m)
