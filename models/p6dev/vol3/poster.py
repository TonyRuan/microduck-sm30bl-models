from views import *
from PIL import ImageDraw,ImageFont,ImageChops
import shapely as sh
W,H=1620,1488;paper='#fafbf8';fg='#16373b';dim='#51696b';green='#08765d'
im=Image.new('RGB',(W,H),paper);dr=ImageDraw.Draw(im)
def txt(x,y,text,size=24,c=fg,bold=False):
 font=ImageFont.truetype('/System/Library/Fonts/STHeiti '+('Medium'if bold else 'Light')+'.ttc',size)
 dr.text((x,y),text,fill=c,font=font,anchor='lt')
def best(seq,ax):
 def shape(lines):
  obj=sh.GeometryCollection()
  for line in lines:
   if len(line)>2:obj=obj.symmetric_difference(sh.Polygon(line).buffer(0))
  return obj
 select=[]
 for i,q in enumerate(seq[ax]):
  a=shape(q[1]);b=shape(q[2]);c=a.intersection(b);s=(b.area-c.area)*.7+(a.area-c.area)*.3
  select.append((s*min(1.,c.area/max(1.,s)),i))
 return max(select)[1]
def section(box,ax,i,x,y,w,h):
 q=box['seq'][ax][i];lines=q[1]+q[2];pts=np.vstack(lines);lo=pts.min(0);hi=pts.max(0);s=min(w/(hi[0]-lo[0]),h/(hi[1]-lo[1]));ctr=(hi+lo)/2
 def mask(polys):
  mask=Image.new('1',(3*w,3*h),0)
  for pp in polys:
   A=Image.new('1',mask.size,0);co=np.array([w/2,h/2])+(np.array(pp)-ctr)*[s,-s];ImageDraw.Draw(A).polygon([tuple(v)for v in 3*co],1);mask=ImageChops.logical_xor(mask,A)
  return mask
 a=mask(q[1]);b=mask(q[2]);canvas=Image.new('RGB',a.size,paper)
 for color,ms in [('#ec894a',a),('#27b583',b),('#2a5364',ImageChops.logical_and(a,b))]:canvas.paste(color,mask=ms,box=(0,0,*a.size))
 im.paste(canvas.resize((w,h),Image.Resampling.LANCZOS),(x,y))
 txt(x+w//2-81,y+h+11,'XYZ'[ax]+' = %.2f mm'%q[0][0],19,dim)
dr.rectangle((0,0,W,178),fill=fg)
txt(46,29,'MICRODUCK    /    SM30BL        ·        3D  SIMP',23,'#a0d8cb')
txt(44,81,'三维拓扑优化后的壁厚与筋位',43,'#ffffff',True)
txt(1090,33,'打印件净重   −52.04 g',36,'#bcf0b8',True)
txt(1092,99,'19 种换件   /   8 种沿用   ·   试配估算',24,'#e2f4ec')
for px,name in [(46,'装机变化'),(315,'P6G 基准'),(738,'三维优化候选'),(1202,'同坐标截面')]:txt(px,214,name,24,dim,True)
rows={r['id']:r for r in read(D/'results.json')['parts']}
for row,(k,rev,ax,i)in enumerate([('head_L',0,0,26),('trunk',0,2,-1),('left_yaw_roll',0,2,-1),('left_shin',1,2,-1)]):
 x=rows[k];v=read(getpath(parts()[k]));y=260+row*273;dr.line((44,y,W-40,y),fill='#ccd7d4',width=2)
 txt(46,y+56,x['name'],25,fg,True);txt(46,y+101,'−%.2f g'%x['delta'],35,green,True);txt(46,y+168,'刚度比 %.1f%%'%(x['min_ratio']*100),21,dim);txt(46,y+206,f"{x['variables']:,} 个变量",20,dim)
 for j in (0,1):
  model=Image.open(io.BytesIO(base64.b64decode(v['img'][rev][j])))
  im.paste(model.resize((398,250),Image.Resampling.LANCZOS),(310+420*j,y+12))
 section(v,ax,i if i>0 else best(v['seq'],ax),1190,y+13,360,209)
dr.line((44,1354,W-40,1354),fill='#ccd7d4',width=2)
for i,(col,tag)in enumerate([('#2a5364','共同保留'),('#27b583','新增材料'),('#ec894a','去除材料')]):
 x=46+i*168;dr.rectangle((x,1382,x+18,1400),fill=col);txt(x+28,1379,tag,22)
txt(590,1379,'刚度比取各工况和复核网格最低值，未验证 FDM 层间强度与跌倒冲击。',21,dim)
txt(46,1435,'基于 Pollen Robotics MicroDuck 改制     ·     CC BY-NC-SA 4.0     ·     2026.12',19,dim)
im.save(D/'overview.png')
