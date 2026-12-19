import numpy as np, trimesh as tr, manifold3d as md
from pathlib import Path
import json, hashlib, argparse
D=Path(__file__).resolve().parent
p=D.parents[1]/'P6B_FDM/print/lower_bill.stl'
a=D.parents[1]/'P6C/P6/simulation/assets/lower_bill.stl'
m=tr.load(p); s=tr.load(a)
# pairwise rigid alignment, no scale or reflections
def body(m):return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
from scipy.ndimage import label
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from shapely import Polygon,contains_xy
import time,sys
def cells(part,h):
 base=np.array([28.246,-75.342,327.379])
 edges=[np.arange(origin,sup+2*h,h)for origin,sup in zip(base,s.bounds[1])]
 grid=[q[:-1]+h/2 for q in edges]; X,Y=np.meshgrid(*grid[:2],indexing='ij')
 inside=np.zeros(tuple(map(len,grid)),dtype=bool)
 mdl=body(part)
 for j,height in enumerate(grid[2]):
  for p in mdl.slice(float(height)).to_polygons():
   if len(p)>2: inside[:,:,j]^=contains_xy(Polygon(p),X,Y)
 ids,n=label(inside);count=np.bincount(ids.ravel())[1:]
 chosen=np.argwhere(ids==1+np.argmax(count))
 return base,chosen,int(count.sum()-count.max())
def local_matrix(h):
 offsets=np.indices((2,2,2)).reshape(3,-1).T; signs=offsets*2-1
 E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
 C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
 ke=np.zeros((24,24))
 for pt in signs/np.sqrt(3):
  fac=1+signs*pt
  B=np.zeros((6,24))
  for i in range(3):
   j=(i+1)%3;l=(i+2)%3
   B[i,i::3]=signs[:,i]*fac[:,j]*fac[:,l]/(4*h)
  for i in range(3):
   j=(i+1)%3
   B[i+3,j::3]=B[i,i::3]
   B[i+3,i::3]=B[j,j::3]
  ke+=B.T@C@B*h**3/8
 return offsets,ke
T,q,err=tr.registration.procrustes(m.triangles.reshape(-1,3),s.triangles.reshape(-1,3),scale=False,reflection=False)
assert np.linalg.norm(q-s.triangles.reshape(-1,3),axis=1).max()<1e-5
