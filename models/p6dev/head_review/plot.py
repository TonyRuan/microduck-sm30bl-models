from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
H=Path(__file__).resolve().parent
scale=2
C=Image.new('RGB',(1440*scale,770*scale),'#f4f6f4')
p=ImageDraw.Draw(C)
def text(x,y,t,s,col='#16393d'):
 p.text((scale*x,scale*y),t,font=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',s*scale),anchor='lt',fill=col)
def box(x,y,w,h,col,rad=0):p.rounded_rectangle((x*scale,y*scale,(x+w)*scale,(y+h)*scale),radius=rad*scale,fill=col)
def dot(x,y,r,col):p.ellipse(((x-r)*scale,(y-r)*scale,(x+r)*scale,(y+r)*scale),fill=col)
box(0,0,1440,113,'#0c393c')
text(44,22,'MICRODUCK    /    P6B  ×  P6C',17,'#87d6c1')
text(42,57,'头壳哪些地方靠近地面？',33,'white')
text(995,62,'8 种标准姿势      ·      每 1 ms 检查一次',21,'#e3f0e8')
def unit(a):return np.array(a)/np.linalg.norm(a)
def draw(part,sign,cx):
 z=unit([.38,sign,.36]);x=unit(np.cross([0,0,1],z));y=np.cross(z,x)
 M=np.stack([x,-y,z]).T;f=np.load(H/(part+'.npz'));v=f['v'];tri=f['f'];gap=f['gap']
 a=(v-np.array([52,0,376]))@M
 ratio=min(608/np.ptp(a[:,0]),385/np.ptp(a[:,1]));a[:,:2]=(a[:,:2]-(a.max(0)[:2]+a.min(0)[:2])*.5)*ratio+[cx,418]
 a[:,:2]*=scale;pix=a[tri];pp=v[tri]
 norm=np.cross(pp[:,1]-pp[:,0],pp[:,2]-pp[:,0]);norm/=np.clip(np.linalg.norm(norm,axis=1)[:,None],1e-10,None)
 light=unit(z+.55*[1][0]*y-.55*x);lum=.55+.29*np.maximum(0,norm@light)+.16*np.maximum(0,norm@z)
 colors=np.uint8(lum[:,None]*np.array([211,226,222])[None,:])
 for n in np.argsort(pix[:,:,2].mean(1)):
  if norm[n]@z<0:continue
  p.polygon([tuple(pt)for pt in pix[n,:,:2]],fill=tuple(colors[n]))
 for use,col in [(np.logical_and(gap[0]<=.5,gap[1]>.5),'#e29428'),(gap[1]<=.5,'#c83d29')]:
  for pt in a[use]:dot(pt[0]/scale,pt[1]/scale,2.9,col)
for i,(name,col,sign,label) in enumerate([('head_L',53.,1,'左半壳'),('head_R',58.9,-1,'右半壳')]):
 tx=32+698*i;box(tx,143,676,491,'white',15);text(tx+30,171,label+'    /    '+name,24);text(tx+550,171,f'{col:.1f} g',23,'#226457');draw(name,sign,tx+338)
dot(54,678,7,'#c83d29');text(73,668,'起身时靠地',21)
dot(274,678,7,'#e29428');text(294,668,'仅落地阶段靠地',21)
text(528,668,'标记为距地面 0.5 mm 以内的网格顶点，包含仿真压入。',20)
text(46,718,'两侧分别沿斜上方观察。标记按投影叠加，不表示受力大小。未标记区仍需复核螺丝座、内部支撑与载荷路径。',18,'#476267')
C.resize((1440,770),Image.Resampling.LANCZOS).save(H/'head_ground.png')
