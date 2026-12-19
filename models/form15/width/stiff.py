"""Linear elastic voxel comparison, port-to-port loading; no claim of printed strength."""
import sys, json, copy
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parents[1]/'agile_hardware/frame'))
import check as fe
def grid(k,dx,mesh):
 origin=np.array(fe.layout[k]['ports'][0]['center'])+dx*np.array([.231,.426,.327])
 lo=np.floor((mesh.bounds[0]-origin)/dx).astype(int)-1
 hi=np.ceil((mesh.bounds[1]-origin)/dx).astype(int)+1
 edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
 mask=fe.inside_grid(mesh,edges)
 return origin+lo*dx,mask
fe.grid=grid
k='left_shin'
orig=copy.deepcopy(fe.layout[k]['ports'])
if __name__=='__main__':
 dx=float(sys.argv[1])
 old=fe.test(k,dx,fe.REV/(k+'.stl'))
 for tag in sys.argv[2:]:
  p=D/tag
  cfg=fe.read(p/(k+'.json'))
  fe.layout[k]['ports']=copy.deepcopy(orig)
  for t,(c,n,holes) in zip(fe.layout[k]['ports'],cfg['ports']):
   t.update(center=c,normal=n,holes=holes)
  v=fe.test(k,dx,p/(k+'.stl'))
  ratios=np.array(old['compliance'])/np.array(v['compliance'])
  ev=fe.eigvalsh(v['stiffness'],old['stiffness'])
  print(tag,dx,ratios.round(3),ev.min(),flush=True)
  fe.save(p/f'stiff_{dx}.json',dict(stock=old,candidate=v,retained_stiffness_axis=ratios.tolist(),retained_stiffness_all=ev.tolist()))
