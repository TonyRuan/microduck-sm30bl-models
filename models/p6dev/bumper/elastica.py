import numpy as np
from scipy.optimize import minimize
# neck coords, mm. Approx CE piece follows from fixed neck-front plate, bends around radially and returns
# to a rounded toe which presses the top front edge of the P6 trunk, next to F02.
def geom(R=5,X=6,Z=0,L=5,A=0,h=3):
 base=np.array([27.,Z])
 top=base+[X,0]
 t=np.linspace(0,np.pi,13)
 a=np.linspace(base,top,6)[:-1];b=top+np.stack([R*np.sin(t),R*(np.cos(t)-1)],axis=-1)
 c=np.linspace(b[-1],b[-1]-[L,A],7)[1:]
 return np.vstack((a,b,c))
def solve(points,q,s,h=3.,E=48.4,B=8.,verbose=False,model=None):
 v=np.diff(points,axis=0);ds=np.linalg.norm(v,axis=1)
 ang0=np.arctan2(v[:,1],v[:,0]);xy0=points[0]
 phi=np.radians(-q);M=np.array([[np.cos(phi),np.sin(phi)],[-np.sin(phi),np.cos(phi)]])
 # moments by differential energy method, no end friction.
 k=E*B*h**3/12/(.5*(ds[1:]+ds[:-1]))
 kn=120.
 if model is not None:
  c0,c1,c2=model
  pts,w=np.polynomial.legendre.leggauss(8)
  step=.5*(ds[1:]+ds[:-1])
  factor=pts*h/2/step[:,None]
  vol=step[:,None]*B*h*.5*w
 def eval_s(s,get=False):
  ang=ang0+np.r_[0,s];d=np.column_stack([np.cos(ang),np.sin(ang)])*ds[:,None]
  xy=np.r_[xy0[None,:],xy0+np.cumsum(d,axis=0)]
  world=xy@M.T
  e=np.diff(np.r_[0,s])
  if model is None:
   loss=.5*np.sum(k*e**2);bending=k*e
  else:
   strain=factor*e[:,None];ab=np.abs(strain)
   sat=-np.expm1(-c1*ab)
   stress=np.sign(strain)*(c0*sat+c2*ab)
   loss=np.sum(vol*(c0*(ab-sat/c1)+.5*c2*ab**2))
   bending=(vol*stress*factor).sum(1)
  gradpt=np.zeros_like(xy)
  tau=0.;reactions=[]
  for pt in (np.array([10.,-19.988]),np.array([11.141,-25.248])):
   r=world-pt;dr=np.maximum(r,0);dist=np.linalg.norm(dr,axis=1)
   delta=np.minimum(dist-h/2,0)
   f=kn*delta[:,None]*dr/np.maximum(dist[:,None],1e-9)
   tau+=np.sum(f[:,0]*world[:,1]-f[:,1]*world[:,0])/1000
   loss+=.5*kn*np.sum(delta**2);gradpt+=f@M;reactions.append(-f.sum(0))
  gradD=np.cumsum(gradpt[::-1],axis=0)[::-1][2:]
  grad=np.sum(gradD*np.stack([-d[1:,1],d[1:,0]],axis=1),axis=1)
  grad+=bending;grad[:-1]-=bending[1:]
  if get:return tau,loss,xy,reactions,np.max(abs(e)*h/(ds[1:]+ds[:-1]))
  return loss,grad
 r=minimize(eval_s,np.zeros(len(v)-1) if s is None else s,jac=True,method='L-BFGS-B',options=dict(ftol=1e-10,maxiter=400))
 vals=eval_s(r.x,True)
 if verbose:print(q,r.success,round(vals[0],4),np.array(vals[3]).round(2).tolist(),round(vals[-1],3),vals[2][-1].round(3))
 return r.x,vals
