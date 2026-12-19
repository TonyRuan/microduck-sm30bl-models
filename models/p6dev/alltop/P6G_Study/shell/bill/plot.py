"""SIMP density history and postprocessed design on original 3-D bill."""
from extract import *
from PIL import Image,ImageDraw,ImageFont
from scipy.ndimage import map_coordinates

def figure(key):
 q=json.loads((D/(key+'.json')).read_text());n=q['density'];d=np.load(D/(n+'.npz'));meta=json.loads((D/(n+'.json')).read_text())
 S=2
 im=Image.new('RGB',(S*1580,S*880),'#f6f8f6')
 dr=ImageDraw.Draw(im)
 def txt(x,y,label,size,color='#163e43'):
  font=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',size*S)
  dr.text((x*S,y*S),label,font=font,anchor='lt',fill=color)
 def box(x,y,w,h,col):dr.rectangle((x*S,y*S,(x+w)*S,(y+h)*S),fill=col)
 box(0,0,1580,122,'#103b40')
 txt(38,24,'MICRODUCK    /    SM30BL    /    SIMP',20,'#89d4c6')
 txt(36,61,'下喙底板的材料分布',37,'#ffffff')
 txt(861,33,'六组载荷   ·   3D 八节点六面体   ·   逐轮重算刚度',26,'#ffffff')
 txt(860,78,f'{len(d["xy"]):,} 个密度变量    /    按厚度贯通    /    {len(d["rho"])} 轮',21,'#9dc8c4')
 steps=[0,14,len(d['rho'])-1];w=458;h=176
 for j,t in enumerate(steps):
  x=34+j*509
  txt(x,156,f'第 {t+1} 轮',27)
  f,c,g=arrays(d,t)
  # x projects to vertical and y projects to horizontal
  xi=np.linspace(131,94,h*S);yi=np.linspace(60,-60,w*S)
  xx,yy=np.meshgrid(xi,yi,indexing='ij')
  density=map_coordinates(f,[(xx-c[0])/g,(yy-c[1])/g],order=1,cval=1.)
  active=np.zeros_like(f)
  active[tuple((d['ij']-d['ij'].min(0)+5).T)]=1.
  design=map_coordinates(active,[(xx-c[0])/g,(yy-c[1])/g],order=0,cval=0)
  col=np.array([239,243,238])[None,None,:]+density[:,:,None]*np.array([-222,-144,-134])[None,None,:]
  col[design<.5]=[196,202,202]
  im.paste(Image.fromarray(col.astype('uint8')),(S*x,S*211))
  txt(x,402,f'惩罚因子 {meta["history"][t]["penalty"]:.2f}',19,'#456868')
 for x,y,text,color in [(35,456,'白色   低密度','#eff3ee'),(290,456,'青色   高密度','#116368'),(535,456,'灰色   保护区','#c4caca')]:
  box(x,y,31,22,color);txt(x+45,y,text,20)
 txt(877,456,'同一网格范围   ·   图示颜色表示相对密度',19,'#426166')
 txt(37,525,'密度等值线提取与圆滑处理后的实际底板',26)
 width=930;ht=275
 m=tr.load(D/(key+'.stl')).apply_transform(T)
 proj=m.vertices[:,[1,0]]
 where=(np.array([76.,139.])-proj)*6.1
 where+=np.array([35,570])
 # Project all surfaces; only the front 46 mm are shown.
 for i in np.argsort(-m.triangles_center[:,2]):
  poly=where[m.faces[i]]
  if poly[:,1].min()>861:continue
  if m.face_normals[i,2]>0:continue
  lum=.66+.34*max(0,float(m.face_normals[i]@np.array([.38,.35,-.85])))
  tone=tuple(int(v*lum)for v in [236,167,53])
  dr.polygon([tuple(a) for a in poly*S],fill=tone)
 box(0,862,1000,18,'#f6f8f6')
 for p in windows(d,q['threshold'],q['radius_mm']):
  dr.polygon([((35+(76-y)*6.1)*S,(570+(139-x)*6.1)*S)for x,y in p.exterior.coords],fill='#ffffff',outline='#805228',width=S)
 txt(1020,548,'贯穿窗数量',20);txt(1020,583,str(q['windows']),31)
 txt(1234,548,'移除实体体积',20);txt(1234,583,'%.2f cm³'%(q['removed_mm3']/1000.),31)
 txt(1020,654,'开窗间最小平面间距',20);txt(1020,688,'%.2f mm'%q['gap_mm'],30)
 txt(1020,766,'保持铰接耳、边沿和原横筋。',21)
 txt(1020,808,'未验证实物强度和耐久。',20,'#995320')
 im.resize((1580,880),Image.Resampling.LANCZOS).save(D/'density.png')
 im.resize((735,410),Image.Resampling.LANCZOS).save(D/'preview.png')
if __name__=='__main__':figure(sys.argv[1])
