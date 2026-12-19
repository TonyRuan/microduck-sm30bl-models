from pathlib import Path
import numpy as np,trimesh as t
from PIL import Image,ImageDraw,ImageFont
def plot(s,model,file):
 gp=np.load(f'../../head_review/head_{s}.npz')
 red=gp['v'][gp['gap'].min(0)<=.5]
 S=4
 M=Image.new('RGB',(S*224*2,S*115*3),'white');d=ImageDraw.Draw(M)
 for row,(axis,f,dx,dy) in enumerate([([0,2,1],1,60,-320),([0,1,2],1,60,12),([0,1,2],-1,60,12)]):
  for col,sf in enumerate([1,-1] if not row else [1,0]):
   if not sf:continue
   a=np.array(axis)
   def trans(v):return v[:,a]*[1,(-1 if s=='R' and row else 1), (1 if s=='L' or row else -1)*f*sf]
   tri=trans(model.vertices)[model.faces]
   r=trans(red)
   n=model.face_normals[:,a]*[1,(-1 if s=='R' and row else 1),(1 if s=='L' or row else -1)*f*sf]
   light=np.dot(n,[-.36,.51,.78]).clip(0,1);shade=(72+107*light+48*n[:,2]).astype(int)
   X=dx+224*col;Y=dy+115*row+100
   Y=115*row+100+(-dy)
   for i in np.argsort(tri[:,:,2].mean(1)):
    if n[i,2]<=0:continue
    ps=tri[i,:,:2]*[S,-S]+[S*X,S*Y]
    d.polygon([tuple(p) for p in ps],fill=(int(shade[i]),int(shade[i]),int(shade[i])))
   for x,y,z in r:d.ellipse((S*(X+x)-1,S*(Y-y)-1,S*(X+x)+1,S*(Y-y)+1),fill='#FD4323')
   for x in range(-50,161,10):
    u=S*(X+x)
    d.text((u,S*115*(row+1)-50),str(x),fill='#116688')
    for y in range(330,425,10) if not row else range(0,81,10):
     d.point((u,S*(Y-y)),fill='blue')
     d.ellipse((u-1,S*(Y-y)-1,u+1,S*(Y-y)+1),fill='#44bbfe')
     d.text((S*(X-58),S*(Y-y)),str(y),fill='#116688')
 M.save(file)
if __name__=='__main__':
 for s in 'LR':
  model=t.load(f'../../P6C/P6/simulation/assets/head_{s}.stl')
  plot(s,model,f'base{s}.png')
