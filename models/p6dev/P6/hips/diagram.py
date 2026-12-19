from build import *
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
from clearance import object3,clearance
def curves(k):
 path=root/f'checks/{k}_curves.csv'
 if path.exists():return np.loadtxt(path,skiprows=1,delimiter=',')
 side=k.split('_')[0]
 ang=np.linspace(75.,86.,441)
 ys=[ang]
 with np.load(root/'stock/targets.npz',allow_pickle=False) as tg:
  for part in ('stock','cad'):
   a=load_stock(k) if part=='stock' else tm.load(root/f'{part}/{k}.stl');A=object3(a.vertices,a.faces);ds=[]
   for label in [side+'_hip_pitch/F01_fixed_saddle',side+'_hip_pitch/REF_SM30BL_case']:
    v,f=tg[label+'_v'],tg[label+'_f']
    B=object3(v,f)
    ds.append([clearance(A,B,x) for x in ang])
   ys.append(np.min(ds,0))
 arr=np.asarray(ys).T
 np.savetxt(path,arr,header='physical_deg,P5_mm,P6_mm',comments='',delimiter=',',fmt='%.7f')
 return arr
def chart(x,y,k):
 a=curves(k)
 f=lambda t:x+61+(t-75)*62
 g=lambda v:y+272-v*261
 for j in range(9):
  d=.1*j
  line([(f(75),g(d)),(f(86),g(d))],shade,1.25)
  if j%2==0:text(f(75)-12,g(d),'%.1f'%d,19,muted,False,'rm')
 for j in [75,77,79,81,83,85,86]:
  text(f(j),g(0)+12,f'{j}°',19,body,False,'ma')
 for j in range(0,676,12):
  line([(f(75)+j,g(.5)),(f(75)+j+7,g(.5))],steel,2)
 for j,col in ((1,orange),(2,accent)):
  line([(f(t),g(max(0,row[j]))) for t,row in zip(a[:,0],a)],col,3.6)
  q=f(86);r=g(a[-1,j]);draw.ellipse(xy((q-5,r-5,q+5,r+5)),fill=col)
  text(q+13,r,'%.2f'%a[-1,j],22,col,True,'lm')
 text(x+48,y+6,'较小净距  /  mm',22,body,True)
 for j,(col,txt) in enumerate([(orange,'P5'),(accent,'P6'),(steel,'0.50 mm')]):
  xx=x+335+j*136
  line([(xx,y+20),(xx+35,y+20)],col,3.8 if j<2 else 2)
  text(xx+44,y+6,txt,21,body,True)
def render():
 page('MICRODUCK   /   SM30BL      •      P5   →   P6','双髋俯仰桥局部让位，保留 86° 屈髋','橙色标出切去的材料，左右桥分别建模','01   /   01')
 for j,(k,s) in enumerate([('left_roll_pitch',1),('right_roll_pitch',-1)]):
  side='左' if s==1 else '右';x=55+j*856
  panel((x,181,x+833,1151))
  text(x+31,208,side+'髋俯仰桥',32,navy,True)
  info=json.loads((root/f'{k}.json').read_text())
  text(x+799,215,'去料 %.0f 立方毫米   /   %.2f%%'%(info['removed_mm3'],100*info['removed_mm3']/info['stock_volume_mm3']),24,accent,True,'ra')
  m=load_stock(k);new=tm.load(root/f'cad/{k}.stl')
  slices=[];b=shape(m)
  for cut in profile(s):
   slices.append((mesh(b^cut),'#F27835'))
   b=b-cut
  look=(-1.,.24*s,.46)
  view([(new,steel)]+slices,(x+15,280,x+409,590),look,anchor=[(m,steel)])
  view([(new,'#24918B')],(x+422,280,x+816,590),look,anchor=[(m,steel)])
  old,now=[json.loads((root/f'checks/{k}_{q}_slice.json').read_text())['mass'] for q in ('P5','P6')]
  text(x+212,597,'P5   %.2f g'%old,24,body,False,'ma')
  text(x+619,597,'P6   %.2f g'%now,24,accent,True,'ma')
  line([(x+34,652),(x+799,652)],shade,2)
  chart(x+16,680,k)
  text(x+411,1004,'物理屈髋角',21,muted,False,'ma')
  stats=json.loads((root/'checks/stiffness.json').read_text())
  single=min(q[k]['min_single'] for q in stats.values());anymode=min(q[k]['min_combined'] for q in stats.values())
  text(x+416,1070,'相对刚度最低值     单方向 %.1f%%      组合 %.1f%%'%(100*single,100*anymode),25,body,False,'ma')
 bottom('曲线取俯仰桥到 F01 固定座和 SM30BL 外壳间隙的较小值。质量按 PETG 切片估算。刚度按三种网格的最低比值，不能推算实物寿命。')
 savepng(root/'comparison.png')
if __name__=='__main__':render()
