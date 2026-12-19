from pathlib import Path
import numpy as np,json
from PIL import Image,ImageDraw,ImageFont
D=Path(__file__).resolve().parent;G=D/'guide'
def read(f):return json.loads(Path(f).read_text())
A=read('sweep2.json');B=read('../../fit_42/assembly/paths.json')
W,H=1640,1240
canvas=Image.new('RGB',(W,H),'#f1f5ef')
ink='#193936';teal='#067667';rust='#b0351a';dim='#577373'
pen=ImageDraw.Draw(canvas)
def word(x,y,t,s=23,c=ink,a='lt'):
 pen.text((x,y),t,font=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',s),fill=c,anchor=a)
def vec(v):
 xyz=np.array(v);return xyz/np.linalg.norm(xyz)
def mesh(k):
 p=Path('../../fit_42/revisions' if 'body' in k else '../../form15/chin/cad')/(k+'.stl')
 return np.frombuffer(p.read_bytes(),offset=84,dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')]))['v'].astype(float)
def draw(x,y,step,k,cn,target):
 sign=1 if k.endswith('L') else -1
 d=vec(next(r['d']for r in B if r['seq']==step))
 pen.rounded_rectangle((x,y,x+782,y+512),radius=18,fill='white')
 word(x+24,y+21,f'{step}   {cn}',30);word(x+752,y+24,k,25,teal,'rt')
 v=mesh(k)
 # camera catches the internal face from the opposite half.
 h=np.array([sign,0.,0.]);n=vec([0.,-sign,-.18]);u=np.cross(n,h)
 tri=v@np.column_stack([h,-u,n])
 mi=tri.reshape(-1,3).min(0);mx=tri.reshape(-1,3).max(0)
 magn=min(702/(mx[0]-mi[0]),300/(mx[1]-mi[1]))
 mid=(mi+mx)/2
 Q=(tri-mid)*magn+np.array([x+391,y+224,0])
 def project(pt):return ((pt@np.column_stack([h,-u,n])-mid)*magn)[:2]+[x+391,y+224]
 normal=np.cross(Q[:,1]-Q[:,0],Q[:,2]-Q[:,0]);normal/=np.maximum(1.e-7,np.linalg.norm(normal,axis=1)[:,None])
 layers=Q.mean(axis=1)[:,2]
 fromcolors=np.array([57.,96.,98.]);to=np.array([185.,216.,212.])
 L=np.clip(.35+.5*(normal@vec([.35,-.62,-.68]))+.22*(layers-layers.min())/max(1,np.ptp(layers)),.02,1.)
 rgb=(fromcolors[None,:]*(1-L[:,None])+to[None,:]*L[:,None]).astype(int)
 for i in np.argsort(layers):
  if normal[i,2]>.05:continue
  pen.polygon(Q[i,:,:2].ravel().tolist(),fill=tuple(rgb[i]))
 word(x+27,y+62,'内侧视图    喙朝'+('右  →' if sign==1 else '左  ←'),19,dim)
 for idx,(key,name) in enumerate(target):
  f=next(v for t,v in A[str(step)].items() if t.endswith(key))
  a,b=project(np.array(f['p'][0])-d*f['q'])
  nr=idx+1
  pen.ellipse((a-14,b-14,a+14,b+14),fill=rust,outline='#ffffff',width=2)
  word(a,b-1,str(nr),19,'white','mm')
  aa=x+36+245*(idx%3);bb=y+418+43*(idx//3);pen.ellipse((aa-13,bb-13,aa+13,bb+13),fill=rust)
  word(aa,bb-1,str(nr),18,'white','mm');word(aa+21,bb-2,f"{name}  {f['min']:.2f}",21,ink,'lm')
word(32,24,'合壳前，先检查这些内缘',41)
word(32,87,'按鸭子自身左右分件。圆点标出装入过程中靠得最近的区域，数字为该处对相邻零件的采样间距，单位 mm。',23,dim)
draw(24,143,32,'body_L','左躯壳',[('trunk','腰梁'),('rear_plugs','后插头'),('case','偏航机壳'),('yaw_roll','偏航桥')])
draw(830,143,33,'body_R','右躯壳',[('trunk','腰梁'),('rear_plugs','后插头'),('case','偏航机壳'),('yaw_roll','偏航桥'),('roll_pitch','俯仰桥')])
draw(24,676,35,'head_R','右头壳',[('lower_bill','下喙'),('head_carrier','头承架'),('rear_plugs','后插头'),('case','横滚机壳')])
draw(830,676,36,'head_L','左头壳',[('lower_bill','下喙'),('head_carrier','头承架'),('head_roll/F02_moving_fork','横滚叉'),('mouth/F02_moving_fork','下喙叉'),('case','下喙机壳')])
word(34,1206,'先清支撑和毛刺，再干装找印。仅处理凸点，保留螺钉座、上喙连接条及承力面。',22,teal)
canvas.save(G/'shell_fit.png')
canvas.resize((1066,806)).save('small.png')
