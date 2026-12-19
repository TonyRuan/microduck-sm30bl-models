"""Check continuous sufficient separating bound via interval arithmetic on transverse projections."""
from pathlib import Path
from itertools import product
import json,numpy as np
D=Path(__file__).resolve().parent
R=D.parents[1]
src=R/'fit_42/training/cad_guard'
cfg=json.loads((src/'geometry.json').read_text())
mesh=np.load(src/'triangles.npz')
joints=cfg['joints']
lim=json.loads((R/'function_first/portable/limits.json').read_text())
from scipy.spatial import ConvexHull
def read(side='left'):
 sign=1 if side=='left'else -1
 names=[k for k in joints if k.startswith(side+'_')]
 centers=np.array([joints[k]['center']for k in names])
 axes=np.array([joints[k]['axis']for k in names])
 cap=np.deg2rad(np.array([lim[k]for k in names]))
 groups={}
 for n in (3,4):
  modes=[]
  for i,c in enumerate(cfg['components']):
   tag=c['name']
   if (tag.startswith(side+'_ankle/') or tag=='skin/'+side+'_foot') and c['motion']==names[n]:
    modes.append(mesh['v'+str(i)])
  pts=np.vstack(modes).astype(float);h=ConvexHull(pts);groups[n]=pts[h.vertices]
 return sign,centers,axes,cap,groups
def rot(axis,q):
 e=np.eye(3);j=np.argmax(abs(axis));p=(j+1)%3;z=(j+2)%3
 c=np.cos(q);s=np.sin(q)*axis[j];e[p,p]=e[z,z]=c;e[p,z]=-s;e[z,p]=s
 return e
def trace(params,d,x):
 sig,C,A,cap,g=params
 shift=np.array([x,-sig*d,0])
 def f(q):
  o=sig*np.eye(3)[1];y=o@C[0];minv=1e4
  for i,a in enumerate(q):
   o=o@rot(A[i],a)
   if i in g:
    v=g[i]-C[i]+(shift if i==3 else 0)
    minv=min(minv,y+(v@o).min())
   if i<4:y+=o@(C[i+1]-C[i]+(shift if i==3 else 0))
  return minv
 return min((float(f(q)),np.round(np.rad2deg(q),2).tolist()) for q in product(*cap))
if __name__=='__main__':
 P=[read(s)for s in ('left','right')]
 for d in [0,4,6,8,9,10,12]:
  print(d,[trace(p,d,0)for p in P])
def bound(params,d,x,m=6):
 sig,C,A,cap,g=params
 shift=np.array([x,-sig*d,0])
 h=cap[:,1]-cap[:,0]
 Q=np.array(list(product(*[np.linspace(a,b,m+1) for a,b in cap])))
 T=np.tile(sig*np.eye(3)[1],(len(Q),1));Y=T@C[0]
 b={}
 for i in range(5):
  ax=A[i];j=abs(ax).argmax();p=(j+1)%3;z=(j+2)%3
  c=np.cos(Q[:,i]);s=np.sin(Q[:,i])*ax[j]
  T[:,p],T[:,z]=T[:,p]*c+T[:,z]*s,-T[:,p]*s+T[:,z]*c
  if i in g:
   V=g[i]-C[i]+(shift if i==3 else 0)
   lo=np.concatenate([np.min(v@V.T,axis=1)for v in np.array_split(T,30)])+Y
   # Analytical bound on each partial second derivative: distance to local pivot, bounded by triangle inequality.
   arm=np.max(np.linalg.norm(V,axis=1))
   delta=np.diff(C[:i+1],axis=0)
   if i==4:delta[3]+=shift
   r=arm+np.r_[np.flip(np.cumsum(np.flip(np.linalg.norm(delta,axis=1)))),0.]
   err=np.sum((h[:i+1]/m)**2*r/8)
   b[i]=dict(min_at_grid_mm=lo.min(),error_bound_mm=err,lower_bound_mm=lo.min()-err,angle_deg=np.round(np.degrees(Q[lo.argmin()]),5).tolist())
  if i<4:Y+=T@(C[i+1]-C[i]+(shift if i==3 else 0))
 return b
if __name__=='__main__':
 result=[]
 for d,x in [(6,0),(6,2),(8,0),(8,2)]:
  z=[bound(p,d,x)for p in P];v=sum(min(t[i]['lower_bound_mm']for i in t)for t in z)
  result.append(dict(d=d,x=x,per_side=z,lower_bound_mm=v));print(d,x,v)
 (D/'edge.json').write_text(json.dumps(result,indent=1))
