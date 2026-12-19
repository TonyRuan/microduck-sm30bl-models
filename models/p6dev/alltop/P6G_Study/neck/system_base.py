from pathlib import Path
import numpy as np,trimesh as tm,manifold3d as md
import json,sys,hashlib,itertools,time,math
from scipy.ndimage import distance_transform_edt as edt,label,gaussian_filter
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from skimage.measure import marching_cubes
from shapely import Polygon,contains_xy
D=Path(__file__).resolve().parent
P=D.parents[1]
ROOT=P.parent
F=P/'topo/strong'
PR=F/'P6F_FDM/print'
SIM=F/'P6F_Sim/P6'
PAD=SIM/'probe/cad'
parts=['head_carrier','head_pitch_yaw','head_yaw_roll','neck_front','neck_rear']
def cadfile(k):return (PAD if k=='neck_front' else SIM/'simulation/assets')/(k+'.stl')
def loadpart(k):return tm.load(cadfile(k))
def pose(k):
 a=tm.load(PR/(k+'.stl'),process=False);b=tm.load(cadfile(k),process=False)
 T,v,err=tm.registration.procrustes(a.vertices,b.vertices,scale=False,reflection=False)
 assert np.max(abs(v-b.vertices))<.00005
 return T
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def save(p,r):p.write_text(json.dumps(r,indent=1,default=lambda a:a.tolist(),allow_nan=False))
def mesh(s):
 m=s.to_mesh64();return tm.Trimesh(m.vert_properties[:,:3],m.tri_verts)
def solid(m):
 z=md.Manifold(md.Mesh64(np.array(m.vertices,dtype='float64'),np.array(m.faces,dtype='uint64')))
 assert z.status()==md.Error.NoError
 return z
def fromnpz(f):
 z=np.load(f);return tm.Trimesh(z['v'],z['f'])
def gross(k):
 f=D/f'prior/stock_{k}.npz'
 return fromnpz(f)if f.exists()else loadpart(k)
def ports(k):return read(D/'ports.json')[k]
def grid(m,edges):
    stock=solid(m)
    x,y,z=[(a[:-1]+a[1:])/2 for a in edges]
    X,Y=np.meshgrid(x,y,indexing='ij')
    inside=np.zeros((len(x),len(y),len(z)),dtype=bool)
    for i,height in enumerate(z):
        for loop in stock.slice(float(height)).to_polygons():
            if len(loop)>=3:inside[:,:,i]^=contains_xy(Polygon(loop),X,Y)
    return inside
def geomEdges(k,dx):
 ext=loadpart(k).bounds
 return [np.arange(l-2.31*dx,h+3*dx,dx)for l,h in ext.T]
def protect(k,v):
 fix=np.zeros(len(v),bool)
 for p in ports(k):
  u,w,n,pt=[np.array(p[k])for k in ['u','v','normal','center']]
  l=v-pt
  fix|=(abs(l@u)<11.45)&(abs(l@w)<11.45)&(l@n>-3.5)&(l@n<5.0)
  for h in p['holes']:
   t=v-h;r=t@n
   fix|=(np.linalg.norm(t-r[:,None]*n,axis=-1)<5.65)&(r>-1.7)&(r<9.)
 if k=='neck_front':fix|=(v[:,2]<242.)
 if k=='neck_rear':fix|=(v[:,2]<242.)
 if k.startswith('neck_'):fix|=(v[:,2]>277.)
 return fix
def isosurface(y,origin,dx,eps=.1):
 v,f,*_=marching_cubes(y,0.,allow_degenerate=False)
 m=tm.Trimesh(v*dx+origin,f)
 if m.volume<0:m.invert()
 return solid(m).simplify(eps)
if __name__=='__main__':
 lay=read(ROOT/'compact_small/outputs/frame/placement.json')['links']
 save(D/'ports.json',{k:lay[k]['ports']for k in parts})
 for k in parts:
  m=loadpart(k)
  print(k,m.volume,m.bounds,len(m.split(only_watertight=False)),[round(q.volume,1)for q in m.split(only_watertight=False)][:5])
