from compare import *
import json
A=json.loads((B/'metrics/loadcases.json').read_text())
N=2
im=Image.new('RGB',(1540*N,1080*N),paper);p=ImageDraw.Draw(im)
def label(x,y,v,n,c=dark,anc='lt'):box(p,x*N,y*N,v,n*N,c,anc)
def stroke(seq,c,w=1):p.line([(round(x*N),round(y*N)) for x,y in seq],fill=c,width=round(w*N),joint='curve')
def dot(z,r,c,b=None,w=2):
 x,y=z;p.ellipse([(x-r)*N,(y-r)*N,(x+r)*N,(y+r)*N],fill=c,outline=b,width=w*N)
def dash(a,b,c):
 a,b=map(np.array,[a,b]);k=max(1,int(np.linalg.norm(b-a)/10))
 for j in range(k):stroke([a+(b-a)*j/k,a+(b-a)*(j+.57)/k],c,1.4)
label(52,37,'为什么收膝、前移头颈能省力？',44)
label(53,108,'同一比例的侧视投影   /   两种站姿均为 15 轴直驱，保留颈部和活动喙',24,gray)
label(1480,49,'MICRODUCK     +     SM30BL',24,gray,'rt')
stroke([(54,162),(1486,162)],line,2)
stroke([(768,190),(768,973)],line,2)
for i,name in enumerate(['simple','balance']):
 dx=i*755;x=dx+49;c=colors[i]
 label(x,190,['Simple15   原站姿','Balance15   新承重姿态'][i],31,c)
 a=A[name];g=1.36;X=dx+275;Y=912
 def pixel(z):return X+(z[0]-a['cm'][0])*g,Y-z[-1]*g
 m=mj.MjModel.from_xml_path(str(B/'simulation'/(name+'.xml')));d=mj.MjData(m)
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 for k in range(0,451,50):
  by=Y-k*g;stroke([(x,by),(x+360,by)],'#e5e7e1',1)
 ids=sorted([j for j in range(m.ngeom) if m.geom_group[j]==2],key=lambda j:-d.geom_xpos[j,1])
 for j in ids:
  v=m.geom_dataid[j];f0=m.mesh_faceadr[v];u0=m.mesh_vertadr[v]
  fac=m.mesh_face[f0:f0+m.mesh_facenum[v]];pts=m.mesh_vert[u0:u0+m.mesh_vertnum[v]]@d.geom_xmat[j].reshape(3,3).T+d.geom_xpos[j]
  xy=np.rint((pts[:,[0,2]]*[1000*g,-1000*g]+[X-a['cm'][0]*g,Y])*N).astype(np.int32)
  key=m.geom(j).name
  color='#c0cbcb' if ('case' in key or 'F03' in key) else '#d1d9d7'
  if 'foot' in key or 'bill' in key:color='#e7cf9f'
  if 'face' in key:color='#91a4a4'
  if 'body_' in key or 'head_L' in key or 'head_R' in key:color='#dce1dc'
  for tri in xy[fac].reshape((-1,6)).tolist():p.polygon(tri,fill=color)
 stroke([(x,Y),(x+368,Y)],gray,2)
 hip,knee,ank=map(pixel,a['points_mm']);neck=pixel(a['neck_mm']);head=pixel(a['head_cm_mm']);com=pixel(a['cm'])
 dash((com[0],com[1]),(com[0],Y),gray);dot(com,6,gray,paper,1)
 stroke([hip,knee,ank],c,6)
 for z in [hip,knee,ank,neck]:dot(z,8,paper,c,3)
 dot(head,9,c,paper,2)
 for high,low,dy,title,key in [(head,neck,-25,'头颈质心到颈根的水平距离','neck_arm_mm'),(knee,hip,31,'髋、膝两轴的水平距离','hip_knee_mm')]:
  yy=low[1]+dy;dash(high,(high[0],yy),c);dash(low,(low[0],yy),c)
  stroke([(high[0],yy),(low[0],yy)],c,2.5)
  for xx in [high[0],low[0]]:stroke([(xx,yy-6),(xx,yy+6)],c,2)
  stroke([(low[0]+6,yy),(x+390,yy)],'#a4b4ae',1.2)
  label(x+404,yy-50,title,20,gray);label(x+403,yy-12,'%.1f mm'%a[key],37,c)
 label(x+405,Y-87,'几何上还能向上伸腿',20,gray)
 label(x+405,Y-49,'%.1f mm'%a['extra_z_mm'],32,dark)
 label(x+223,Y+17,'整机质心投影',18,gray,'mt')
stroke([(54,984),(1486,984)],line,2)
label(52,1013,'两图按整机质心的地面投影对齐。髋膝间距反映腿的折叠程度，实际关节力矩还取决于足底受力与加速度。',24,gray)
im.resize((1540,1080),Image.Resampling.LANCZOS).save(B/'geometry.png')
