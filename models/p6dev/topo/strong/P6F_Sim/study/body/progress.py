from extract import *
from PIL import Image,ImageDraw,ImageFont
im=Image.new('RGB',(1560,960),'#f8faf9');d=ImageDraw.Draw(im)
font=lambda z:ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',z)
def label(x,y,t,z=21,c='#183a40'):d.text((x,y),t,font=font(z),fill=c,anchor='lt')
d.rectangle((0,0,1560,116),fill='#0d4647')
label(35,21,'MICRODUCK  /  SIMP',18,'#9aead2')
label(34,53,'躯壳材料密度迭代',37,'white')
label(805,47,'每一轮同时计算前壁、侧壁与顶面。右壳翻转后对齐显示。',23,'white')
for i,t in enumerate(['01   均匀初值','05   载荷路径形成','16   惩罚指数达到 3','44   最终密度与取孔轮廓']):label(85+374*i,147,t,21)
for row,(a,s) in enumerate([(2,'L'),(1,'L'),(2,'R'),(1,'R')]):
 data=dict(np.load(D/f'{s}_0.32.npz'))
 result=json.load(open(D/'t50'/f'body_{s}.json'))
 m=original(s);ix=[q for q in range(3)if q!=a]
 mn=m.bounds[0,ix]
 if a==1:mn[1]-=2
 yy=190+165*row
 label(14,yy+53,('左' if s=='L'else '右')+('顶' if a==2 else '侧'),20)
 ids=data[f'ids{a}'];u,v=[data[k+str(a)]for k in 'uv']
 for col,it in enumerate([1,5,16,44]):
  xx=73+374*col
  d.rounded_rectangle((xx,yy,xx+353,yy+155),12,fill='#e6efed')
  sc=2.2 if a==1 else 2.54
  def xy(pts):
   return [(int((x-(15 if a==2 else 0))*sc+xx+(54 if a==2 else 42)),int(yy+150-y*sc))for x,y in np.asarray(pts)-mn]
  for t in m.triangles[m.triangles[:,:,a].mean(1)>lo[a]]:
   d.polygon(xy(t[:,ix]),fill='#bbc8d1')
  for x,y,vv in [(u[i,j],v[i,j],data['density'][it-1,ids[i,j]])for i,j in np.argwhere(ids>=0)]:
   x0,y0=xy([[x,y]])[0]
   d.rectangle((x0-1,y0-1,x0+1,y0+1),fill=tuple(int(q)for q in np.array([255,248,216])*(1-vv)+np.array([12,75,91])*vv))
  if it==44:
   for item in result['openings']:
    if item['projection']==a:d.line(xy(item['contour']),width=3,fill='#e45311')
for i,(c,caption) in enumerate([('#bbc8d1','非设计区'),('#fff8d8','低密度'),('#0c4b5b','高密度'),('#e45311','实际开窗轮廓')]):
 xx=90+210*i;d.rectangle((xx,884,xx+23,906),fill=c,outline='#b4c0bf');label(xx+35,884,caption)
label(964,884,'投影仅展示局部壳面，密度不等同于填充率。',20)
im.save(D/'iterations.png')
im.resize((920,566)).save(D/'sample.png')
