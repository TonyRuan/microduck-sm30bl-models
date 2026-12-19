from build import *
from PIL import Image,ImageDraw,ImageFont
from render import actor,render
import shapely as sh
import shapely.ops
from vtk.util.numpy_support import numpy_to_vtk
K=D
s=2
def font(n):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',int(n*s))
W,H=1440,1320;bg='#f8faf7';fg='#12383c';mut='#4f6b73';teal='#18a889';grey='#aabec5';orange='#e67b39';red='#db532d'
a=Image.new('RGB',(W*s,H*s),bg);dr=ImageDraw.Draw(a)
def txt(x,y,t,n,c=fg,anchor='lt'):dr.text((x*s,y*s),t,font=font(n),fill=c,anchor=anchor)
def line(x,y,x2,y2,c,width=1):dr.line([x*s,y*s,x2*s,y2*s],fill=c,width=int(width*s))
def box(x,y,x2,y2,c):dr.rectangle([s*x,s*y,s*x2,s*y2],fill=c)
def model(m,view,colors,sz):
 rep,v=actor(m,'#ffffff');mapper=rep.GetMapper()
 aa=numpy_to_vtk(np.ascontiguousarray(colors,dtype='uint8'),deep=True)
 mapper.Update();mapper.GetInput().GetCellData().SetScalars(aa)
 mapper.SetScalarModeToUseCellData();mapper.SetColorModeToDirectScalars()
 return render({0:(rep,v)},{0},view,size=sz,pad=.08,bg=bg)
def pieces(m,c):return np.tile(np.array(c)[None,:],(len(m.faces),1))
box(0,0,W,120,fg);txt(42,19,'MICRODUCK     /     SM30BL     ·     P6I',20,'#b3e9dc')
txt(42,58,'膝部全行程机械让位',38,'white');txt(1395,38,'左膝  −86° 至 +50°     /     右膝  −50° 至 +86°',25,'#e1f3e9','rt')
txt(1395,78,'大腿保留原件，左右小腿各去除约 282 mm³',20,'#bedcd7','rt')
m0=tr.load(basefiles['left_shin']);m1=tr.load(K/'cad/left_shin.stl');th=tr.load(K/'cad/left_thigh.stl')
for idx,m in enumerate([m0,m1]):
 px=42+idx*700;txt(px,149,['01    vol3  小腿上翼','02    P6I  小腿上翼与前缘'][idx],26)
 c=pieces(m,[156,186,194] if not idx else [69,184,164])
 if idx:
  q=tr.proximity.closest_point(m0,m1.triangles_center)[1]
  c[q>.002]=[245,143,56]
 else:
  loss=tr.proximity.closest_point(m1,m0.triangles_center)[1]
  pass
 img=model(m,[1.07,1.11,.98],c,(620*s,290*s))
 a.paste(img,((px+7)*s,187*s))
 # Exact cross-section at Y=90.1
 def slice(o,y=90.1,bounds=(-32,105,-7,119)):
  f=o.transform(np.eye(3,4)[[2,0,1]]).slice(y).to_polygons();v=sh.Polygon()
  for p in f:
   v=v.symmetric_difference(sh.Polygon(p[:,::-1]).buffer(0))
  return v.intersection(sh.box(*bounds))
 t0=slice(solid(th));u=slice(solid(m).transform(np.column_stack((R,t))))
 factor=22.5;ox=px+36;oz=543
 def pp(p):return [round(s*(ox+factor*(p[0]+32))), round(s*(oz+factor*(119-p[1])))]
 def poly(o,col):
  for p in sh.get_parts(o):
   if p.is_empty or p.geom_type!='Polygon':continue
   dr.polygon([pp(v)for v in p.exterior.coords],fill=col)
   for q in p.interiors:dr.polygon([pp(v)for v in q.coords],fill=bg)
 line(px,489,px+636,489,'#cbdbda')
 txt(px,508,'A  ·  大腿与小腿   /   左膝 +50°，Y = 90.1 mm',20,mut)
 poly(t0,grey);poly(u,teal);poly(t0.intersection(u),red)
 if not idx:
  txt(px+295,656,'相交',20,'white','mm')
 else:
  x=pp((-20,0))[0]/s
  zt=pp((-20,112.398))[1]/s;zb=pp((-20,111.22))[1]/s
  line(x,zt,x,zb,fg,2);line(x-5,zt,x+5,zt,fg,2);line(x-5,zb,x+5,zb,fg,2)
  txt(x+11,(zt+zb)/2,'1.18 mm',18,fg,'lm')
 txt(px+319,878,['极限实体重叠   102.87 mm³','极限实体重叠   0 mm³'][idx],24,[red,fg][idx],'mt')
 line(px,924,px+636,924,'#cbdbda')
 txt(px,938,'B  ·  髋部固定座 F01 与小腿   /   左膝 +50°，Y = 80.5 mm',20,mut)
 st=np.load(K/'saddle.npz')
 saddle=solid(tr.Trimesh(st['v'],st['f']))
 bounds=(-26.5,117.5,-8.5,123.3)
 slot=slice(saddle,80.5,bounds)
 plate=slice(solid(m).transform(np.column_stack((R,t))),80.5,bounds)
 factor=31.25;oz=976
 def pp(p):return [round(s*(ox+factor*(p[0]+26.5))), round(s*(oz+factor*(123.3-p[1])))]
 poly(slot,grey);poly(plate,teal)
 x=pp((-17.7090716,0))[0]/s
 zt=pp((0,121.747952))[1]/s;zb=pp((0,120.660 if idx else 121.204966))[1]/s
 line(x,zt,x,zb,fg,2);line(x-5,zt,x+5,zt,fg,2);line(x-5,zb,x+5,zb,fg,2)
 txt(x+11,(zt+zb)/2,['0.543 mm','1.088 mm'][idx],17,fg,'lm')
 txt(px+319,1175,['原固定座间隙   0.543 mm','新固定座间隙   1.088 mm'][idx],24,[mut,fg][idx],'mt')
for i,(name,c) in enumerate([('大腿或 F01',grey),('小腿',teal),('重叠区',red),('上图让位面',orange)]):
 x=43+146*i;box(x,1233,x+16,1249,c);txt(x+24,1232,name,18,fg)
txt(1394,1231,'A 剖面局部间隔 1.18 mm   /   大小腿三维最小采样间隙 0.95 mm',19,mut,'rt')
txt(43,1275,'左右膝均保留原始 136° 行程。图中尺寸为无载装配几何，需实物核对公差与挠度。',18,mut)
a.resize((W,H),Image.Resampling.LANCZOS).save(K/'knee.png')
a.resize((720,660),Image.Resampling.LANCZOS).save(K/'small.png')
