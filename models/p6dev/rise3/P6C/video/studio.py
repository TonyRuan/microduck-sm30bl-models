"""Render P6 recorded physics states. Run after the walking and recovery scripts."""
import sys,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import imageio.v2 as iio
import mujoco as mj
from functools import lru_cache
OUT=Path(__file__).resolve().parent
D=OUT.parent
CJK=next((f for f in ('/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','C:/Windows/Fonts/msyh.ttc') if Path(f).exists()),None)
def annotation(scene,typ,size,pos,rgba):
    if scene.ngeom>=scene.maxgeom: return
    g=scene.geoms[scene.ngeom]
    mj.mjv_initGeom(g,typ,np.asarray(size,dtype=float),np.asarray(pos,dtype=float),np.eye(3).ravel(),np.asarray(rgba,dtype=np.float32))
    scene.ngeom+=1
BG='#f5f5ed';INK='#132b32';GREY='#506062';DARK='#0a3942';GREEN='#007869';RED='#b8412b';BORDER='#c3ccc6'
@lru_cache(None)
def font(sz):
 return ImageFont.truetype(CJK or 'DejaVuSans.ttf',sz)
def graph(draw,t,u,b,w,h,top,color):
 v=np.clip(u/top,0,1)
 draw.rectangle((b[0],b[1],b[0]+w,b[1]+h),fill='#e4eae4')
 for f in (0,.5,1):
  y=b[1]+h*(1-f);draw.line((b[0],y,b[0]+w,y),fill=BORDER)
 x=b[0]+w*np.arange(len(v))/len(v)
 y=b[1]+h*(1-v)
 draw.line(list(zip(x,y)),fill='#9eb5ad',width=2)
 if t>1:draw.line(list(zip(x[:t+1],y[:t+1])),fill=color,width=3)
 xx=x[min(t,len(x)-1)];draw.line((xx,b[1]-4,xx,b[1]+h+4),fill=INK,width=2)
def build():
 spec=mj.MjSpec.from_file(str(D/'P6/simulation/seat.xml'))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.47,.62,.63])
 m=spec.compile();m.vis.global_.offwidth=832;m.vis.global_.offheight=650
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=2.2;m.vis.map.fogend=7.;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.40;m.vis.headlight.diffuse[:]=.4;m.vis.headlight.specular[:]=.025
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 return m,d,cam
TITLES={'ff':'前跌','fb':'后跌','fl':'左倾倒','fr':'右倾倒','prone':'俯卧','back':'仰卧','left':'左侧卧','right':'右侧卧'}
WHITE='#fbfdfb';MINT='#91edcb';ORANGE='#ffca83';GOLD='#9a5816'
def read(p):return json.loads(p.read_text())
class Trial:
 def __init__(self,suite,tag):
  path=D/'out'/suite
  self.z=z=dict(np.load(path/(tag+'.npz')));self.tag=tag
  self.j=j=read(path/(tag+'.json'));self.k=j['case'];c=read(path/(tag+'_cad.json'))
  hits=np.zeros(len(z['qpos']),int)
  hits[c['other_ms']]=1;hits[c['secondary_risk_ms']]=1;self.other=hits.cumsum()
  self.q=z['qpos'];self.cm=z['com']
  f=z['touch'][:,2].astype(float)
  self.forces=[np.maximum.accumulate(np.r_[np.zeros(4),np.convolve(v,np.ones(5)*.2,'valid')]) for v in (f[:2000],f[2000:])]
  self.steady=np.convolve(z['ok'].astype(int),np.ones(50,dtype=int),'full')>=50
 def frame(self,t):
  i=max(0,min(len(self.q)-1,round(t*1000)-1));j=i//20
  key=self.z['phase'][j];retry=key.startswith('retry_')
  label=dict(land='落地缓冲',left='从左侧调整支点',right='从右侧调整支点',roll='错峰摆腿翻身',rise='协调抬身',hold='双足平衡',reject='停止尝试',rest='未到位 · 等待落稳',bus_hold='指令短暂中断',unload_press='撑起受阻 · 收回双腿',front='俯卧撑起',side='调整侧卧姿态',turn='摆腿翻身',settle='释放与落稳',brace='落地缓冲')
  self.i=i;self.done=bool(self.steady[j]);self.retry=retry
  self.a=label.get(key.removeprefix('retry_'),key)
  if retry:self.a='二次自救  /  '+self.a
  if self.done:self.a='双脚持续站稳'
  elif key=='hold' and not self.j['getup'] and t>self.j['rise_start']/50+2.65:self.a='未站稳'
  self.f1=self.forces[0][min(i,1999)]
  self.f2=self.forces[1][i-2000]if i>=2000 else 0.
 def draw(self,m,d,cam,ren):
  i=self.i;d.qpos[:]=self.q[i];mj.mj_forward(m,d)
  tx,ty=self.cm[max(0,i-160):i+161,:2].mean(0)
  cam.azimuth=dict(fl=139,fr=53,right=57,left=124,fb=119,back=121,ff=102,prone=109)[self.k];cam.elevation=-13;cam.distance=.889;cam.lookat[:]=[tx,ty,.18]
  ren.update_scene(d,camera=cam);scene=ren.scene
  scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
  return Image.fromarray(ren.render())
def outvideo(f):
 return iio.get_writer(str(f),fps=25,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-movflags','+faststart','-threads','2'])
def write(p,x,y,s,sz,color=INK):
 p.text((x,y),s,font=font(sz),fill=color,anchor='lt')
