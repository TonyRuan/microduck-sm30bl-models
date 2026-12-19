from simp import *
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
N=2;arr=np.load(D/'web/density.npz');x=arr['xy'];it=arr['frames'];inside=arr['inside'].reshape(it[0].shape)
d=np.genfromtxt(D/'web/history.csv',delimiter=',',skip_header=1)
C=Image.new('RGB',(1580*N,1020*N),'#eef2ef');b=ImageDraw.Draw(C)
@lru_cache(None)
def font(k):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',k*N)
def txt(x,y,string,k=22,c='#16393a'):
 b.text((N*x,N*y),string,font=font(k),fill=c,anchor='lt')
def rect(x,y,w,h,c):b.rectangle((x*N,y*N,(x+w)*N,(y+h)*N),fill=c)
dark='#0c4141';green='#11796d';faint='#567172'
rect(0,0,1580,110,dark)
txt(30,19,'P6   /   SM30BL     ·     前面板',18,'#92e2d0')
txt(27,50,'材料分布如何形成 9 处开窗',38,'white')
txt(934,29,'平面应力 SIMP    /    7 组载荷    /    190 次迭代',24,'white')
txt(934,72,'19,201 个四边形单元    ·    9,833 个独立密度变量',19,'#b8e4d7')
for j,(i,cap) in enumerate([(0,'初始均匀分布'),(12,'载荷路径出现'),(189,'迭代终点'),(-1,'平滑后的打印轮廓')]):
 X=22+(j%2)*782;Y=130+(j//2)*412
 rect(X,Y,753,395,'white')
 txt(X+20,Y+14,cap,24)
 if i>=0:
  txt(X+560,Y+16,f'第 {i+1} 轮   ·   p = {d[i,1]:.1f}',19,green)
  rho=it[i].astype(float)
  T=np.array([0,.25,.5,.75,1]);vals=np.array([[250,245,227],[237,192,111],[157,174,143],[49,126,113],[8,62,66]])
  pic=np.stack([np.interp(rho,T,vs)for vs in vals.T],axis=-1).astype(np.uint8)
  pic[~inside]=255
  view=Image.fromarray(pic[::-1]).resize((690*N,342*N),Image.Resampling.BILINEAR)
  C.paste(view,((X+31)*N,(Y+46)*N))
 else:
  txt(X+496,Y+17,'密度阈值 0.425   ·   实体复核',19,green)
  for z,p in enumerate(sections(tm.load(D.parent/'models/face.stl'))):
   b.polygon([(int(N*(X+31+u*4.9)),int(N*(Y+387-v*4.9))) for u,v in p.exterior.coords],fill='white' if z else dark)
  for p in [Point(*eye).buffer(18.45),Point(31.59,42.93).buffer(7.8)]:
   b.line([(int(N*(X+31+u*4.9)),int(N*(Y+387-v*4.9))) for u,v in p.exterior.coords],fill='#92e2d0',width=3)
txt(36,970,'相对密度',20)
for j,v in enumerate(vals):rect(140+60*j,963,60,27,tuple(v))
txt(140,994,'0',14);txt(429,994,'1',14)
txt(534,971,'深色代表保留材料。圆环、原孔边和外轮廓受保护。求解域中的相对密度与切片填充率含义不同。',19,faint)
C.resize((1580,1020),Image.Resampling.LANCZOS).save(D/'density.png')
C.resize((790,510),Image.Resampling.LANCZOS).save(D/'small.png')
