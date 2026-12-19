from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
D=Path(__file__).parent
def sample(s):
 a=np.load(D/f'field{s}.npz');x,y,z=a['xyz'].T;y=abs(y);h=a['rho'][-1];fixed=a['fixed']
 m=Image.new('RGB',(1030,1250),'#f9f9f9');p=ImageDraw.Draw(m)
 for i,(u,v,w,b,t) in enumerate([(x,z,y,-52,426),(x,y,z,-52,85),(x,y,-z,-52,85),(y,z,-x,0,426)]):
  top=[0,510,940,510][i]
  if i==3:continue
  for j in w.argsort():
   color=(55,65,78) if fixed[j] else (round(240-220*h[j]),round(120+35*h[j]),round(55+95*h[j]))
   X=round((u[j]-b)*5);Y=round((t-v[j])*5)+top
   p.rectangle([X-2,Y-2,X+2,Y+2],fill=color)
  for x1 in range(-50,151,10):
   for y1 in (range(330,425,10) if not i else range(0,81,10)):
    xx=5*(x1-b);yy=5*(t-y1)+top
    p.point((xx,yy),fill='blue')
    if x1==-50:p.text((xx,yy),str(y1),fill='#2d6eb2')
   p.text((xx,top+5),str(x1),fill='#2d6eb2')
 m.resize((824,1000)).save(D/f'grid{s}.png')
if __name__=='__main__':
 for s in 'LR':sample(s)
