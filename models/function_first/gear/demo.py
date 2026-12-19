"""Sections of actual neutral mesh at Y=34/44, in the pelvis reference frame."""
import numpy as np,json,math
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
import imageio.v2 as iio
from functools import lru_cache
D=Path(__file__).resolve().parent
raw=json.loads((D/'profile.json').read_text())
g={k:sorted([np.array(pol) for pol in polys],key=lambda p:-np.prod(np.ptp(p,axis=0))) for k,polys in raw.items()}
bg='#F5F3E9';ink='#142F38';teal='#187F7D';yellow='#F4AE42';red='#CD532B';gold='#B76C19';blue='#366692'
S=2
@lru_cache(None)
def font(n):
 return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',n*S)
def txt(x,y,s,n,c=ink,anc='lm'):
 dr.text((S*x,S*y),s,fill=c,font=font(n),anchor=anc)
def dot(p,r,c):
 x,y=p;dr.ellipse([x-S*r,y-S*r,x+S*r,y+S*r],fill=c)
def rot(t):
 return np.array([[np.cos(t),np.sin(t)],[-np.sin(t),np.cos(t)]])
def draw(a):
 global dr
 im=Image.new('RGB',(1280*S,768*S),bg);dr=ImageDraw.Draw(im)
 q=np.deg2rad(a);R=(32/24)**2
 txt(50,50,'颈根传动  /  同轴输入与输出',34)
 txt(1222,49,'SM30BL     ·     1.78 ∶ 1',23,teal,'rm')
 txt(50,103,'A 带动 B     24 齿 → 32 齿',23)
 txt(676,103,'C 沿固定扇齿 D 滚动     24 齿 → 32 齿',23)
 dr.line([S*640,S*104,S*640,S*610],fill='#C3C8BC',width=S)
 for j,keys in enumerate(['AB','DC']):
  origin=np.array([233+630*j,351])*S
  def point(v):return np.array(v)*[6.65*S,-6.65*S]+origin
  O=np.zeros(2);P=np.array([33.6,0.]);p=P@rot(q);pc=point(p)
  dr.line([tuple(origin),tuple(pc)],fill='#C0CAC9',width=S*38)
  for k in keys:
   t={'A':1-R,'B':1+32/24,'C':1+32/24,'D':0}[k]*q
   shift=P if k in 'BC' else O
   center=p if k in 'BC' else O
   col={'A':red,'B':teal,'C':teal,'D':blue}[k]
   for i,loop in enumerate(g[k]):
    pts=point((loop-shift)@rot(t)+center)
    dr.polygon(list(map(tuple,pts.tolist())),fill=bg if i else col,outline=ink,width=1*S)
   mark=center+np.array([7.8 if k in 'DC' else 10.8,0.])@rot(t+.66)
   dot(point(mark),4.7,yellow)
   dot(point(center),16,ink);txt(*list(point(center)/S),k,19,'white','mm')
  dr.line([tuple(origin),tuple(pc)],fill='#FAE6BB',width=S)
  txt(origin[0]/S-2,213 if j==0 else 199,'同一颈轴',16,ink,'mm')
 dr.rectangle([0,S*626,S*1280,S*768],fill=ink)
 txt(50,659,'颈部角度',19,'#A3DED2');txt(50,711,f'{a:+5.1f}°',36,'white')
 txt(315,659,'舵盘相对机壳角度',19,'#A3DED2');txt(315,711,f'{-a*R:+5.1f}°',36,'white')
 txt(652,660,'B、C 同轴固连，黄色圆点标出转动方向',20,'white')
 txt(652,707,'截面运动示意   ·   不含受力、间隙回差与变形',18,'#A3DED2')
 return im.resize((1280,768),Image.Resampling.LANCZOS)
if __name__=='__main__':
 draw(-28).save(D/'drive.png')
 with iio.get_writer(str(D/'drive.mp4'),fps=25,codec='libx264',pixelformat='yuv420p',ffmpeg_log_level='error',output_params=['-crf','17','-movflags','+faststart'])as w:
  for i in range(250):w.append_data(np.asarray(draw(-19+36*np.cos(2*np.pi*i/250))))
