"""Cross sections at +0.10 mm. Volumes read from the independently computed 3D audit."""
from pathlib import Path
import json,hashlib
from PIL import Image,ImageDraw,ImageFont
import trimesh as tm, shapely as s
from functools import lru_cache
H=Path(__file__).resolve().parent;P=H.parent
q=json.loads((H/'restore.json').read_text())['face']
def section(p,z):
 polys=[s.Polygon(v[:,:2]).buffer(0)for v in p.section([0,0,1],[0,0,z]).discrete]
 return sorted(polys,key=lambda r:-r.area)
Q=[]
for i,key in enumerate(('P6B_FDM','P6D_FDM','P6E_Skins')):
 f=P/key/'print/face.stl'
 assert hashlib.sha256(f.read_bytes()).hexdigest()==q['sha256_BDEF'][i]
 m=tm.load(f);Q.append(section(m,.1))
features=section(m,2.1)
rings=[p for p in features if 34<p.bounds[2]-p.bounds[0]<38 or 12<p.bounds[2]-p.bounds[0]<13]
outer=Q[0][0]
func=s.union_all(Q[0][1:])
D,E=[s.union_all(z[1:]).difference(func)for z in Q[1:]]
old_holes=len(Q[1])-len(Q[0]);new_holes=len(Q[2])-len(Q[0])
assert old_holes==5 and new_holes==9
k=3;W,Ht=1600,1160
bg='#EFF3F1';ink='#10343B';green='#005D5B';solid='#195058';muted='#405F64';blue='#22C8A5';orange='#FF9954';port='#A7C2E3';white='#FFFFFF'
im=Image.new('RGB',(W*k,Ht*k),bg);b=ImageDraw.Draw(im)
@lru_cache(None)
def ft(sz):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',sz*k)
def label(x,y,t,z=24,col=ink,anchor='lt'):
 b.text((int(x*k),int(y*k)),t,font=ft(z),fill=col,anchor=anchor)
def box(x,y,w,h,c,r=0):
 b.rounded_rectangle([v*k for v in (x,y,x+w,y+h)],radius=r*k,fill=c)
def face(x,y,w,overlay=False,holes=None):
 def pts(loop):return [(round((x+u*w/139.98)*k),round((y+(68.734-v)*w/139.98)*k))for u,v in loop.coords]
 def fill(a,c):
  for poly in s.get_parts(a):
   if poly.geom_type=='Polygon' and poly.area>.0001:
    b.polygon(pts(poly.exterior),fill=c)
    for h in poly.interiors:b.polygon(pts(h),fill=solid)
 fill(outer,solid)
 if overlay:
  fill(D.intersection(E),white)
  fill(D.difference(E),blue)
  fill(E.difference(D),orange)
 else:fill(holes,white)
 fill(func,port)
 for p in rings:b.line(pts(p.exterior),fill='#739894',width=max(3,round(w/170)),joint='curve')
box(0,0,1600,155,ink)
label(42,24,'MICRODUCK    /    SM30BL     ·     前面板',21,'#97E1CD')
label(39,70,'开窗的位置发生了哪些变化？',49,white)
label(1555,51,'P6D   →   P6E',34,'#9BE3CE','rt')
label(1555,101,'同一截面，按打印坐标对齐',21,'#D0E4E1','rt')
for i,(p,n,method,count)in enumerate([(D,'P6D','参数化开窗',old_holes),(E,'P6E','SIMP 拓扑优化',new_holes)]):
 x=31+782*i
 box(x,180,756,424,white,18)
 label(x+27,203,n,29,green)
 label(x+126,204,method,27)
 label(x+726,206,f'{count} 个减重窗',22,muted,'rt')
 face(x+53,258,650,holes=p)
box(31,629,1538,451,white,18)
label(60,655,'两版叠合',28)
face(64,704,717,True)
box(820,661,2,386,'#DFE9E6')
def legend(y,c,t,description):
 box(862,y+1,29,29,c,5);label(908,y,t,26);label(1525,y+3,description,23,muted,'rt')
z=q['E'];plus=z['restored_mm3'];minus=z['newly_removed_mm3']
legend(665,blue,'旧窗内恢复的材料',f'恢复 {plus:,.1f} mm³')
legend(719,orange,'新挖去的材料',f'挖去 {minus:,.1f} mm³')
legend(773,solid,'两版都保留的材料','含圆环与安装座区域')
legend(827,port,'原有功能孔','白色为两版共有开窗或外部')
box(853,884,678,161,'#EBF5F0',11)
label(876,906,'旧窗体积中恢复的比例',21,muted)
label(876,948,f"{z['restored_percent']:.1f}%",47,green)
label(1192,906,'面板净减材体积',21,muted)
label(1192,948,f"{minus-plus:.1f} mm³",42,green)
label(43,1105,'图形取距打印底面 0.10 mm 的截面，细线示意正面圆环。数值由三维实体差集计算，实际减重以切片和称量为准。',22,muted)
im.resize((W,Ht),Image.Resampling.LANCZOS).save(H/'overlay.png')
