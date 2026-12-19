import numpy as np, trimesh as tr
from pathlib import Path
from PIL import Image,ImageDraw
D=Path(__file__).resolve().parent
m=tr.load(D/'../../P6B_FDM/print/lower_bill.stl')
s=tr.load(D/'../../P6C/P6/simulation/assets/lower_bill.stl')
def unit(v): return v/np.linalg.norm(v)
def render(m,path):
 C=Image.new("RGB",(2000,2000),'#e0e8f0'); d=ImageDraw.Draw(C)
 for i,(Z,X) in enumerate([([0,0,1],[1,0,0]),([0,0,-1],[-1,0,0]),([.35,-.8,.5],[1,0,0]),([-.3,.8,.4],[-1,0,0])]):
  z=unit(Z);y=unit(np.cross(z,X));x=np.cross(y,z)
  p=m.vertices@np.stack([x,-y,z]).T
  ratio=min(880/np.ptp(p[:,0]),890/np.ptp(p[:,1]))
  p[:,:2]=(p[:,:2]-(p.max(0)[:2]+p.min(0)[:2])*.5)*ratio+[500+1000*(i%2),500+1000*(i//2)]
  pix=p[m.faces]
  norm=m.face_normals
  shade=(.4+.45*np.maximum(0,norm@unit(z+.55*y-.55*x))+.15*np.maximum(0,norm@z))
  colors=np.uint8(shade[:,None]*np.array([230,168,55])[None,:])
  for n in np.argsort(pix[:,:,2].mean(1)):
   if norm[n]@z>=0:d.polygon([tuple(pt) for pt in pix[n,:,:2]],fill=tuple(map(int,colors[n])))
 C.resize((1200,1200),Image.Resampling.LANCZOS).save(path)
if __name__=='__main__':
 render(m,D/'before.png')
 render(tr.load(D/'small.stl'),D/'small.png')
