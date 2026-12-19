"""Geometric orthographic and cutaway views of the assembly path from STEP-derived STLs."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon,Circle,Arc,Rectangle,FancyArrowPatch
from shapely.geometry import Polygon as Poly
from shapely.ops import unary_union
from verify_path import tm,part,HERE,get
font=next(Path(x) for x in ('/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc') if Path(x).exists())
font_manager.fontManager.addfont(str(font));plt.rcParams['font.family']=font_manager.FontProperties(fname=font).get_name()
ink='#193733'; gray='#485e5a'; house='#c4d2d2';dark='#45625e';blue='#347c78';gold='#edac4e';red='#b6402a';cream='#f6f6f0'; paper='#ffffff'
saddle=part("F01_fixed_saddle");motor=part('REF_SM30BL_case');new=tm.load_mesh(HERE/'parts/F02_moving_fork.stl')
old=part('F02_moving_fork');cover=part('F03_drive_cheek');horn=part('REF_SM30BL_horn')

def section(mesh,z,side=False):
 axis=0 if side else 2
 plane=np.zeros(3);plane[axis]=z
 contour=mesh.section(plane_normal=np.eye(3)[axis],plane_origin=plane)
 xy=[1,2] if side else [0,1]
 out=Poly()
 for loop in contour.discrete:
  out=out.symmetric_difference(Poly(loop[:,xy]).buffer(0))
 return out

def fill(ax,shape,color,edge=dark,width=.82,holes=paper,hatch=None):
 polys=[shape] if shape.geom_type=='Polygon' else list(shape.geoms)
 for p in polys:
  if p.is_empty or p.area<1e-5:continue
  ax.add_patch(Polygon(np.array(p.exterior.coords),facecolor=color,edgecolor=edge,linewidth=width,hatch=hatch))
  for h in p.interiors: ax.add_patch(Polygon(np.array(h.coords),facecolor=holes,edgecolor=edge,linewidth=width*.82))
def arrow(ax,start,end,color=ink,lw=1.3):
 ax.add_patch(FancyArrowPatch(start,end,color=color,arrowstyle='-|>',mutation_scale=15,linewidth=lw))
def art(ax,x,y,s,**kw):ax.text(x,y,s,fontsize=kw.pop('size',12),color=kw.pop('color',ink),ha=kw.pop('ha','center'),va='center',**kw)

fig=plt.figure(figsize=(16,9.2),facecolor=cream)
fig.text(.036,.932,'SM30BL 关节试装',fontsize=28,color=ink)
fig.text(.964,.935,'F02 内缘修订件    /    装配前检查',fontsize=16,color=blue,ha='right')
fig.text(.036,.869,'先在独立模组中预放接口螺母、装好轴承和从动轴。装舵机时，外连杆、舵盘和 F03 驱动板暂缓安装。',fontsize=15,color=gray)
for j,(title,caption) in enumerate([('旧叉架会挡住安装耳','侧剖面   X = 4.9 mm'),('将修订叉架转开约 84°','从输出轴上方看   短耳朝上'),('锁好耳部，转回装配零位','从输出轴上方看   舵盘和 F03 最后安装')]):
 left=.034+j*.317
 fig.add_artist(Rectangle((left,.171),.299,.656,facecolor=paper,edgecolor='#dde4e0',transform=fig.transFigure,zorder=-1))
 fig.text(left+.012,.777,title,fontsize=17,color=red if j==0 else ink)
 fig.text(left+.012,.74,caption,fontsize=12,color=gray)
 ax=fig.add_axes((left+.006,.293,.287,.422));ax.set_aspect('equal');ax.axis('off')
 if j==0:
  ax.set_xlim(-43,29);ax.set_ylim(-16,59)
  f=section(old,4.9,True);plate=section(saddle,4.9,True)
  raised=motor.copy().apply_translation([0,0,11])
  servo=section(raised,4.9,True);fill(ax,plate,blue);fill(ax,f,gold)
  fill(ax,servo,house);fill(ax,servo.intersection(f),red,red,1.6)
  ax.add_patch(Circle((15.5,41.5),5.8,fill=False,color=red,lw=1.6));arrow(ax,(6.,52),(12,47),red)
  art(ax,4,53.5,'干涉区',color=red,ha='right',size=12)
  arrow(ax,(-11,32),(-11,16));art(ax,-12,35,'插入方向',size=12)
  art(ax,-11,4,'距就位还差 11 mm',color=gray,size=11)
  detail='保持零位直插时，旧 F02 顶桥会挡住短耳。\n换用内侧退让 1.6 mm 的 F02。'
 else:
  ax.set_xlim(-42,38);ax.set_ylim(-41,32)
  base=section(saddle,27.9);fill(ax,base,blue)
  outline=section(motor,30.4);fill(ax,outline,house)
  if j==1:
   turned=new.copy().apply_transform(tm.transformations.rotation_matrix(np.deg2rad(84),[0,0,1]))
   fill(ax,section(turned,44.),gold)
   ax.add_patch(Arc((0,0),56,56,theta1=90,theta2=174,lw=1.5,color=ink))
   arrow(ax,(-26.0,10.40),(-28,3.3));art(ax,-27.5,24,'84°',size=16)
   ax.add_patch(Circle((0,0),6.45,fc='#e1e8e7',ec=dark,lw=.8))
   ax.add_patch(Circle((0,0),2.4,fc=dark,ec=ink,lw=.8))
   art(ax,0,-12,'舵机',size=13)
   art(ax,0,-18,'后盖先入',size=11,color=gray)
   for xx in (-4.9,4.9):
    for yy in (-34.2,14.2):ax.add_patch(Circle((xx,yy),2.2,fc='none',ec=ink,lw=.9))
   detail='将舵机后盖朝下放入，托住短耳和长耳。\n从下方穿入四颗 M3×12，顶部装螺母。'
  else:
   fill(ax,section(new,44.),gold)
   fill(ax,section(horn,45.),'#a3b4b5')
   fill(ax,section(cover,48.7),'#fdce83')
   art(ax,0,-18,'F03',size=15);arrow(ax,(0,-15),(0,-10.2))
   art(ax,16.2,27.9,'2 × M3×8',ha='center',size=12);arrow(ax,(11.,26.),(5.5,21.))
   art(ax,26.,-18.,'4 × M3×6',ha='center',size=11);arrow(ax,(22.,-16.),(9.,-.8))
   detail='将叉架转回，装原厂舵盘和中心螺钉。\nF03 同时贴平舵盘与叉架，再锁六颗螺钉。'
 fig.text(left+.012,.205,detail,fontsize=11.5,color=ink,linespacing=1.5)
for i,(name,c) in enumerate([('F01 固定座',blue),('舵机',house),('F02 叉架',gold),('干涉位置',red)]):
 x=[.04,.192,.291,.427][i];fig.add_artist(Rectangle((x,.093),.014,.022,transform=fig.transFigure,facecolor=c,edgecolor='#7f9590',lw=.5))
 fig.text(x+.02,.094,name,fontsize=12,color=ink)
fig.text(.966,.094,'84° 只用于装配时手转裸叉。整机关节行程另按各轴限位。',fontsize=12,color=ink,ha='right')
fig.text(.04,.038,'取自本项目关节 STL 的剖面与分层视图。为显示操作面，省略部分紧固件与后出线。尺寸单位为 mm。',fontsize=11,color=gray)
fig.savefig(HERE/'installation.png',dpi=129)
