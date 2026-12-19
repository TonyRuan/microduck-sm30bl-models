import sys,json,copy
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent;R=D.parents[1];P=R/'release15/MicroDuck_SM30BL_P1/simulation/assets'
sys.path.insert(0,str(R/'form15/width/open'))
import stiff
fe=stiff.fe
k='left_shin';orig=copy.deepcopy(fe.layout[k]['ports'])
candidate=D/'d10_x0'
for dx in (1.8,1.4):
 fe.layout[k]['ports']=copy.deepcopy(orig)
 old=fe.test(k,dx,P/(k+'.stl'))
 meta=fe.read(candidate/(k+'.json'))
 for f,(c,n,h) in zip(fe.layout[k]['ports'],meta['ports']):f.update(center=c,normal=n,holes=h)
 new=fe.test(k,dx,candidate/(k+'.stl'))
 ratios=np.array(old['compliance'])/np.array(new['compliance']);ev=fe.eigvalsh(new['stiffness'],old['stiffness'])
 lever=[-19.5+11.63,-.696,-10.-31.5]
 def compare(old,new):
  samples={}
  for a,x,y in [('neutral',11.,0.),('heel',-12.,0.),('toe',42.,0.),('inner',8.,-20.),('outer',8.,20.),('inner_toe',37.,-16.),('outer_toe',37.,16.)]:
   r=np.array([x-19.5,y,0.]);w=np.r_[0.,0.,1.,np.cross(r,[0.,0.,1.])]
   def deform(q):return w@np.linalg.inv(q['stiffness'])@w*40
   samples[a]=dict(xy=[x,y],P1_mm_40N=deform(old),B10_mm_40N=deform(new),retention=deform(old)/deform(new))
  return samples
 pos=compare(old,new)
 print(dx,ratios,ev.min(),[round(t['retention'],3)for t in pos.values()],flush=True)
 fe.save(D/'accepted'/f'shin_{dx}.json',dict(P1=old,B10=new,retained_stiffness_axis=ratios.tolist(),retained_stiffness_all=ev.tolist(),patches=pos))
