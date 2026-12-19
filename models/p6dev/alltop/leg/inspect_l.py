from pathlib import Path
import trimesh as tr,manifold3d as md,numpy as np
from PIL import Image,ImageDraw
D=Path(__file__).resolve().parent
top=D.parents[1]/'topo/strong'
Pr=top/'P6F_FDM/print'
As=top/'P6F_Sim/P6/simulation/assets'
S=As.parent.parent
def paths(name):
 a=Pr/f'{name}.stl'
 b=As/f'{name}.stl'
 if name.endswith('thigh'):b=S/f'probe/cad/{name}.stl'
 if name.endswith("shin"):b=As/f"P3/{name}.stl"
 if name.endswith("foot"):b=As/f"P2/{name}.stl"
 if not a.is_file() or not b.is_file():a,b=D/"stock/print"/a.name,D/"stock/cad"/b.name
 return a,b
def get(name):
 a,b=paths(name)
 p,w=tr.load(a,process=False),tr.load(b,process=False)
 T,q,e=tr.registration.procrustes(p.vertices,w.vertices,scale=False,reflection=False)
 return tr.load(a),tr.load(b),T,e
def unit(v):return np.array(v)/np.linalg.norm(v)
def render(m,path):
 C=Image.new("RGB",(2100,2100),'#e0e8f0');d=ImageDraw.Draw(C)
 for i,(Z,X) in enumerate([([0,0,1],[1,0,0]),([0,-1,0],[1,0,0]),([-.63,-.62,.4],[1,0,0]),([.65,.8,-.53],[-1,0,0])]):
  z=unit(Z);y=unit(np.cross(z,X));x=np.cross(y,z)
  p=m.vertices@np.stack([x,-y,z]).T
  ratio=min(900/np.ptp(p[:,0]),910/np.ptp(p[:,1]))
  p[:,:2]=(p[:,:2]-(p.max(0)[:2]+p.min(0)[:2])*.5)*ratio+[530+1050*(i%2),530+1050*(i//2)]
  pix=p[m.faces]
  norm=m.face_normals
  shade=(.35+.45*np.maximum(0,norm@unit(z+.55*y-.55*x))+.2*np.maximum(0,norm@z))
  colors=np.uint8(shade[:,None]*np.array([235,176,65])[None,:])
  for n in np.argsort(pix[:,:,2].mean(1)):
   if norm[n]@z>=0:d.polygon([tuple(pt) for pt in pix[n,:,:2]],fill=tuple(map(int,colors[n])))
 C.resize((840,840),Image.Resampling.LANCZOS).save(path)
if __name__=='__main__':
 for k in ('thigh','shin','foot'):
  for side in ('left','right'):
   n=f'{side}_{k}'
   p=tr.load(paths(n)[0]);w=tr.load(paths(n)[1])
   print(n,p.bounds.round(3),w.bounds.round(3),len(p.faces),len(w.faces),p.volume,w.volume,p.euler_number,w.euler_number)
   if len(p.faces)==len(w.faces):
    _,_,T,e=get(n);print(T.round(4),e)
   if side=='left':render(w,D/(k+'.png'))
