from design import *
from numba import njit
from PIL import Image,ImageDraw,ImageFont,ImageColor
import scipy.ndimage as nd
paper='#FAF8F3';navy='#142E41';body='#304C5D';shade='#E8F0F1';muted='#66808C';accent='#007E76';orange='#CC5928';cyan='#269B9F';steel='#9BAFB6';ivory='#FFFFFF';gold='#DC9723';grey='#B4C3C8'
fontfile='/System/Library/Fonts/Hiragino Sans GB.ttc'
S=2
def font(sz):return ImageFont.truetype(fontfile,round(sz*S))
def xy(x):return tuple(round(i*S) for i in x)
def fix(f):return np.array(ImageColor.getrgb(f),np.float64)
def start():
 global canvas,draw
 canvas=Image.new('RGB',(1800*S,1272*S),paper);draw=ImageDraw.Draw(canvas)
def text(x,y,strg,size=30,c=navy,bold=False,anchor='la'):
 draw.text(xy((x,y)),strg,font=font(size),fill=c,stroke_width=1 if bold else 0,stroke_fill=c,anchor=anchor)
def line(points,color=body,w=2):
 draw.line([xy(x)for x in points],fill=color,width=max(1,int(w*S)),joint='curve')
def panel(b,c=ivory):
 draw.rounded_rectangle(xy(b),radius=18*S,fill=c)
def page(k,heading,subtitle,num='01'):
 start();text(56,37,k,24,accent,True);text(56,78,heading,48,navy,True)
 text(1744,46,num,27,muted,True,'ra');text(1744,96,subtitle,24,body,False,'ra');line([(56,155),(1744,155)],navy,3)
def bottom(words):
 line([(56,1185),(1744,1185)],'#B7CBCE',2);text(56,1208,words,24,muted)
def savepng(path):
 canvas.resize((1800,1272),Image.Resampling.LANCZOS).save(path)
def tag(x,y,n,c):
 draw.ellipse(xy((x-22,y-22,x+22,y+22)),fill=c)
 text(x,y-1,str(n),23,ivory,True,'mm')
def unit(v):return v/np.linalg.norm(v)
@njit
def raster(points,faces,lights,clr,idx,depth,pix,mask,normal):
 N,W=pix.shape[:2]
 for f,tri in enumerate(faces):
  i,j,k=tri
  x0,y0,z0=points[i]
  x1,y1,z1=points[j]
  x2,y2,z2=points[k]
  den=(y1-y2)*(x0-x2)+(x2-x1)*(y0-y2)
  if abs(den)<.00001:continue
  xlo=max(0,int(min(x0,x1,x2)));xhi=min(W-1,int(max(x0,x1,x2)))
  ylo=max(0,int(min(y0,y1,y2)));yhi=min(N-1,int(max(y0,y1,y2)))
  for y in range(ylo,yhi+1):
   for x in range(xlo,xhi+1):
    w0=((y1-y2)*(x+.5-x2)+(x2-x1)*(y+.5-y2))/den
    w1=((y2-y0)*(x+.5-x2)+(x0-x2)*(y+.5-y2))/den
    w2=1-w0-w1
    if min(w0,w1,w2)<-.00001:continue
    z=w0*z0+w1*z1+w2*z2
    if z>depth[y,x]:
     depth[y,x]=z;mask[y,x]=idx;normal[y,x]=lights[f]
     for c in range(3):pix[y,x,c]=min(255,int(clr[c]*lights[f]+5.))
def view(drawables,rect,look=(.55,1,.45),up=(0,0,1),anchor=None,pad=8,bg=ivory):
 left,top,right,bottom=rect;scaleS=S
 W=round((right-left)*scaleS);H=round((bottom-top)*scaleS)
 z=unit(np.array(look));x=unit(np.cross(up,z));y=np.cross(x,z);A=np.stack([x,y,z],axis=1)
 selected=drawables if anchor is None else anchor
 projected=np.concatenate([m.vertices@A for m,c in selected]);center=(projected.max(0)+projected.min(0))*.5
 scale=min((W-2*pad*scaleS)/np.ptp(projected[:,0]),(H-2*pad*scaleS)/np.ptp(projected[:,1]))
 def proj(v):return (np.asarray(v)@A-center)*scale+[W/2,H/2,0]
 depth=np.full((H,W),-1.e8);pix=np.zeros((H,W,3),np.uint8);pix[:]=fix(bg)
 mask=np.zeros((H,W),np.int32);light=np.zeros((H,W),np.float32)
 for i,(m,c)in enumerate(drawables):
  points=proj(m.vertices)
  lightval=.76+.31*(m.face_normals@A@unit(np.array([-.35,-.7,.93])))
  raster(np.asarray(points),np.asarray(m.faces),np.asarray(lightval),fix(c),i+1,depth,pix,mask,light)
 for dx,dy in ((1,0),(0,1)):
  hit=(mask!=np.roll(mask,(dx,dy),(0,1)))|(abs(depth-np.roll(depth,(dx,dy),(0,1)))>3*scale)|(abs(light-np.roll(light,(dx,dy),(0,1)))>.29)
  pix[hit]=(pix[hit]*.56+fix(navy)*.44).astype(np.uint8)
 canvas.paste(Image.fromarray(pix),xy((left,top)))
 def project(v):return proj(v)[:2]/scaleS+np.array([left,top])
 return project
def leader(q,location,label,c=navy):
 line([q,location],c,2)
 draw.ellipse(xy((q[0]-4,q[1]-4,q[0]+4,q[1]+4)),fill=c)
 tag(*location,label,c)
def show_parts():
 page('MICRODUCK   /   SM30BL      •      P6   /   机械止挡试件','三处止挡改在端板上，沿用原 F02','橙色为新增材料，朝向仅供辨认','01   /   01')
 for i,k in enumerate(('left_thigh','right_thigh','neck_front')):
  x=56+i*568; panel((x,182,x+548,599))
  text(x+25,204,['左大腿','右大腿','颈前板'][i],30,navy,True)
  text(x+516,211,'+ %.2f g'%([.278,.278,.286][i]),24,accent,True,'ra')
  new=mesh(pad(k));old=local(k)
  def pose(a):return a.copy().apply_transform(transform(k))
  if i==2:
   raw=[(old,steel),(new,'#EE7029')];look=(.9,.44,-.39);up=(1.,0.,0.)
  else:
   raw=[(pose(old),steel),(pose(new),'#EE7029')];look=(.62,1 if i==0 else -1,-.76);up=(0,0,1)
  view(raw,(x+17,261,x+531,516),look,up)
  text(x+274,544,k+'.stl',24,body,False,'ma')
def cut(k,x):
 a=config[k][0]
 file=np.load(report/'F02_reference.npz');f=tm.Trimesh(file['vertices'],file['faces'])
 y=-3.
 def xy2(p):return (x+139+(p[0]-10)*28,918-(p[1]+21.65)*28)
 for m,col in ((f,dark), (oriented(local(k),a),steel),(oriented(mesh(pad(k)),a),'#F6843A')):
  for v in section(m,y):
   from shapely.geometry import box,Polygon
   shape2=Polygon(v).intersection(box(5.6,-25.4,19.0,-15.7))
   if shape2.is_empty:continue
   for poly in getattr(shape2,'geoms',[shape2]):
    if not getattr(poly,'exterior',None):continue
    draw.polygon([xy(xy2(p))for p in poly.exterior.coords],fill=col,outline=navy,width=1*S)
 line([xy2([10,-20.3]),xy2([10,-23])],accent,5)
 text(x+52,901,'F02',23,ivory,True,'ma')
 text(x+178,1044,'接触面长 2.70 mm',22,accent,True,'ma')
 line([(x+131,966),(x+131,1034)],accent,1.5)
def lower():
 panel((56,623,1066,1151));panel((1090,623,1740,1151),shade)
 text(82,644,'名义角度下的局部剖面',28,navy,True)
 text(83,694,'双髋   -54°',25,muted);text(578,694,'颈部   -55°',25,muted)
 cut('left_thigh',103);cut('neck_front',596)
 text(84,1092,'止挡与叉架的名义间隙为 0.01 mm，低于家用打印的尺寸分辨能力。',23,body)
 text(1122,649,'按 1.2 N·m 估算',30,navy,True)
 text(1122,713,'有效力臂 21.65 mm，名义面宽 14 mm。',24,body)
 text(1122,761,'全接触时法向力 55.4 N，均压 1.47 MPa。',24,body)
 text(1122,827,'局部弹性转角估计',25,navy,True)
 for i,row in enumerate([('','双髋各侧','颈部'),('整面受压','0.257°','0.274°'),('仅外半面受压','0.324°','0.337°')]):
  for j,t in enumerate(row):
   text([1122,1397,1587][j],871+i*44,t,23,body if i==0 else accent,i!=0)
 text(1122,1030,'到 2.4 N·m 时，髋部可能发生第二处接触。',24,orange,True)
 text(1122,1081,'数据取 0.40 mm 局部体素网格。',22,muted)
 bottom('只供止挡试装。打印后须确认接触位置和角度。图中的理想均压与静态位移无法保证层间强度、冲击承载或重复寿命。')
dark='#294B61'
if __name__=='__main__':
 show_parts();lower();savepng(report/'stop.png')
