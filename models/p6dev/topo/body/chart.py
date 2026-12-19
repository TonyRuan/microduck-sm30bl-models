from extract import *
from PIL import Image,ImageDraw,ImageFont
im=Image.new('RGB',(1470,750),'#f8faf9');d=ImageDraw.Draw(im)
font=lambda z:ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',z)
for r,s in enumerate('LR'):
 m=original(s)
 data=dict(np.load(D/f'{s}_0.32.npz'))
 result=json.load(open(D/sys.argv[1]/f'body_{s}.json'))
 for a in [0,1,2]:
  ix=[q for q in range(3)if q!=a]
  mn=m.bounds[0,ix]
  def xy(pts):
   return [(int(x*4+[1160,580,30][a]),int(r*360+335-y*4))for x,y in pts-mn]
  for t in m.triangles[m.triangles[:,:,a].mean(1)>lo[a]]:
   d.polygon(xy(t[:,ix]),fill='#b8cfca')
  ids=data[f'ids{a}'];u,v=[data[k+str(a)]for k in 'uv']
  for x,y,rho in [(u[i,j],v[i,j],data['density'][-1,ids[i,j]])for i,j in np.argwhere(ids>=0)]:
   x0,y0=xy(np.array([[x,y]]))[0]
   d.rectangle((x0-2,y0-2,x0+1,y0+1),fill=tuple(int(q)for q in np.array([255,240,223])*(1-rho)+np.array([20,88,95])*rho))
  for item in result['openings']:
   if item['projection']==a:d.line(xy(np.array(item['contour'])),width=3,fill='#e46010')
  d.text(([1160,580,30][a],18+r*360),['前壁','侧壁','顶面'][a]+' '+s,font=font(22),fill='#163942')
im.save(D/sys.argv[1]/'plot.png')
