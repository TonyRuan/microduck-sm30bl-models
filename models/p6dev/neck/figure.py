"""Render sections of actual STL and connector solids, viewed along Y."""
from ranges import *
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
import shapely as sh
import os
fontfile=next(f for f in (os.getenv('FONT'),'/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','C:/Windows/Fonts/msyh.ttc')if f and Path(f).exists())
S=2
ink='#113039';muted='#506571';paper='#f2f5f4';navy='#103e45';teal='#047b70';terr='#ba502e';gray='#d4dfdc';blue='#4277a7';gold='#eed485'
W,H=1540,1030
canvas=Image.new('RGB',(S*W,S*H),paper)
p=ImageDraw.Draw(canvas)
def rect(x,y,w,h,color):
 p.rectangle((S*x,S*y,S*(x+w),S*(y+h)),fill=color)
def line(a,b,color=gray,w=1):
 p.line([tuple(S*u for u in a),tuple(S*u for u in b)],fill=color,width=w*S)
@lru_cache(None)
def font(sz):return ImageFont.truetype(fontfile,S*sz)
def label(x,y,string,sz=21,color=ink,anchor='lt'):
 p.text((S*x,S*y),string,font=font(sz),fill=color,anchor=anchor)
def section(mesh,y):
 path=mesh.section([0,1,0],[0,y,0])
 f=sh.Polygon()
 for ring in path.discrete:f=f.symmetric_difference(sh.Polygon(ring[:,::2]).buffer(0))
 return f
def transform(mesh):
 q=np.zeros(15);q[5]=np.deg2rad(17)
 R,t=g.fk(q);v=mesh.copy();v.vertices=v.vertices@R[0,6].T+t[0,6]
 return v
stock=tm.load(A);new=tm.load(D/'assets/body_R.stl');plug=transform(body('neck_pitch/rear_plugs'));bracket=transform(body('neck_pitch/F01_fixed_saddle'))
def panel(x,tag,sub,center,y,target,mag):
 left=x+24;top=306;w,h=648,350;sx,sz=center
 def point(pt):
  a,b=pt[:2];return (round(S*(left+w/2+mag*(a-sx))),round(S*(top+h/2-mag*(b-sz))))
 def draw(poly,fill,edge):
  poly=poly.intersection(sh.box(sx-w*.5/mag,sz-h*.5/mag,sx+w*.5/mag,sz+h*.5/mag))
  if poly.area<1.e-6:return
  pieces=poly.geoms if hasattr(poly,'geoms')else [poly]
  for part in pieces:
   if part.area<1.e-6:continue
   for i,ring in enumerate([part.exterior,*part.interiors]):
    pts=[point(a)for a in ring.coords]
    p.polygon(pts,fill=fill if not i else '#eff5f4');p.line(pts,fill=edge,width=S*2)
 rect(x,203,696,681,'white')
 label(x+25,229,tag,27)
 label(x+25,268,sub,18,muted)
 rect(left,top,w,h,'#eff5f4')
 z0=section(stock,y);z=section(new,y)
 draw(z,'#afd9cd',teal)
 draw(z0.difference(z),'#f1ac8e',terr)
 draw(section(target,y),'#a5c4e1',blue)
 # Short scale bar
 line((left,top+h+22),(left+5*mag,top+h+22),ink,2)
 for a in [left,left+5*mag]:line((a,top+h+17),(a,top+h+27),ink,2)
 label(left+5*mag+14,top+h+13,'5 mm',17)
 label(left+w,top+h+13,'截面 Y = %.2f mm'%y,17,muted,'rt')
rect(0,0,W,125,navy)
label(72,28,'MICRODUCK    /    P6    +    SM30BL',20,'#b9dad6')
label(72,64,'颈根接插件与右躯壳的间隙',36,'white')
label(1463,69,'局部剖面   /   颈根俯仰 +17°',24,'#d6e8e4','rt')
for i,(n,c) in enumerate([('保留的右躯壳',teal),('去除材料',terr),('活动部件 / 插头占位',blue)]):
 x=[73,353,588][i];rect(x,154,23,18,c);label(x+35,152,n,21)
label(1465,151,'数值为三维最小间隙，剖面仅示意相对位置',19,muted,'rt')
panel(60,'01   后插头让位','沿插头扫过的一侧削去约 27.19 mm³',(35,230),-25.7,plug,20)
panel(784,'02   F01 固定座与下缘','下缘保持原有结构，需要限制实际俯仰角',(36,208.7),-27.1,bracket,47)
for x,lt,rt,v,w in [(60,'旧壳  +17°','新壳  +17°','0.111','0.997'),(784,'新壳  +17°','新壳  +16°','0.254','0.541')]:
 line((x+25,720),(x+671,720));line((x+348,749),(x+348,852))
 for i,(tag,num) in enumerate([(lt,v),(rt,w)]):
  xx=x+36+335*i
  label(xx,755,tag,21,muted);label(xx,800,num+'  mm',38,terr if not i else teal)
label(72,916,'建议在仿真中把颈根俯仰的实际角度控制在 +16° 以内，另核对实物插头包胶、线束弯曲和打印偏差。',23,ink)
label(72,964,'保持所有关节的轴位和名义行程。此图只核对两个部件对，不代表所有姿态无干涉或已验证跌落强度。',20,muted)
canvas.resize((W,H),Image.Resampling.LANCZOS).save(D/'neck.png')
canvas.resize((930,622),Image.Resampling.LANCZOS).save(D/'preview.png')
