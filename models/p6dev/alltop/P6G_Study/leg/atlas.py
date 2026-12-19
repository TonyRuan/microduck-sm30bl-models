"""Reproducible load-bearing density evolution and final contour overlay."""
from report import *
from PIL import ImageFont
C=Image.new('RGB',(1820,1440),'#f7f8f5')
draw=ImageDraw.Draw(C)
dark='#15343b';muted='#526a73';green='#146764'
def label(x,y,t,s=26,c=dark,a='la'):
 try:font=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',s)
 except OSError:font=ImageFont.truetype('NotoSansCJK-Regular.ttc',s)
 draw.text((x,y),t,font=font,fill=c,anchor=a)
def scene(n,t,sz=340):
 dom=Hard(n);k=dom.kind;meta=raw(D/'summary.json')[n]
 group=raw(D/'candidates'/meta['tag']/(n+'.json'))
 loc={'thigh':(1,126.7),'shin':(2,85.45),'foot':(2,13.5)}[k]
 base=sheet(dom.w,*loc,dom.uv)
 fields=np.load(D/'robust'/(n+'.npz'))
 uv=fields['xy']; h=float(fields['h'])
 colors=fields['rho'][t]
 def polygons(shape,fill,outline=None,width=1):
  for q in sh.get_parts(shape):
   for i,ring in enumerate([q.exterior,*q.interiors]):
    pts=[tuple(z)for z in ((np.array(ring.coords)-mid)*ratio*[1,-1]+[w/2,b/2])]
    d.polygon(pts,fill=fill if i==0 else 'white',outline=outline,width=width)
 lo=np.array(base.bounds[:2]);hi=np.array(base.bounds[2:]);mid=(lo+hi)*.5
 w,b=1552,1320;ratio=min((w-60)/(hi-lo)[0],(b-60)/(hi-lo)[1])
 im=Image.new('RGB',(w,b),'white');d=ImageDraw.Draw(im)
 polygons(base,'#d5e0e3')
 if t!=0:
  for a,p in zip(colors,uv):
   x,y=(p-mid)*ratio*[1,-1]+[w*.5,b*.5]
   m=h*ratio*.5
   color=tuple(map(int,np.array([250,164,66])*(1-a)+np.array([6,76,85])*a))
   d.rectangle([x-m,y-m,x+m,y+m],color)
 else:
  polygons(base,'#34616b')
  for pts in group['cut_perimeters']:polygons(Polygon(pts),'#ffffff','#e38b2c',10)
 return im.resize((388,330),Image.Resampling.LANCZOS)
label(55,41,'机器鸭腿部   /   材料密度拓扑优化',46)
label(55,112,'左件截面示意，右件独立求解。灰色为保护区，橙色代表低密度，深青色代表高密度。',25,muted)
for i,t in enumerate(['第 2 步','第 12 步','第 48 步','导出轮廓']):
 label(390+i*395,201,t,26,green,'mm')
for j,(n,z) in enumerate([('left_thigh','大腿外板'),('left_shin','小腿上板'),('left_foot','脚板')]):
 y=232+j*365
 meta=raw(D/'summary.json')[n]
 label(46,y+29,z,31)
 label(46,y+90,'体积减少',23,muted)
 label(46,y+127,'%.2f%%'%meta['percent_removed'],35,green)
 label(46,y+210,'最低刚度比',23,muted)
 label(46,y+247,'%.2f%%'%(100*meta['min_ratio']),35,green)
 for i,t in enumerate([1,11,47,0]):
  C.paste(scene(n,t),(196+i*395,y))
label(55,1364,'仅示意可优化层。右列橙线标出新增通孔。刚度比取全部工况及三种网格中最低值，相对 P6F 同一零件。',24,muted)
C.save(D/'density.png')
C.resize((1000,791),Image.Resampling.LANCZOS).save(D/'density_preview.png')
