import numpy as np
def cases():
 F={}
 for label,p in [('center',(11.,0.)),('heel',(-12.,0.)),('toe',(42.,0.)),('inside',(8.,-20.)),('outside',(8.,20.)),('inner_toe',(37.,-16.)),('outer_toe',(37.,16.))]:
  for n,f in [('vertical',[0,0,1]),('brake',[-.3,0,1]),('propel',[.3,0,1]),('inward',[0,-.3,1]),('outward',[0,.3,1])]:
   F[label+'_'+n]=(p,np.array(f)*40)
 for n,f in [('pitch_torque',[0,0,0,0,980,0]),('fore_aft',[12,0,0]),('lateral',[0,12,0])]:F[n]=([0.,0.],np.array(f))
 return F
def tests(P,H):
 inv=np.linalg.inv(P['stiffness'])
 out={}
 for k,(p,f) in cases().items():
  point=np.array([p[0]-19.5,p[1],-H-10])
  w=np.r_[f,np.cross(point,f)] if len(f)==3 else f
  x=inv@w
  out[k]=dict(work_Nmm=w@x,displacement=x,wrench=w)
 return out
def compare(P,V):
 o=tests(P,40.047952);v=tests(V,31.5)
 return {k:o[k]['work_Nmm']/v[k]['work_Nmm'] for k in o}
