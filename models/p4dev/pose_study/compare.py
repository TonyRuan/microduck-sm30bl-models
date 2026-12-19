"""Render P4 recorded physics states. Run after the walking and recovery scripts."""
import sys,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import imageio.v2 as iio
import mujoco as mj
from functools import lru_cache
OUT=Path(__file__).resolve().parent
D=OUT.parent/'MicroDuck_SM30BL_P4'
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
def render(kind,preview=False):
 model='balance' if kind=='walk' else 'trainer'
 spec=mj.MjSpec.from_file(str(D/'simulation'/(model+'.xml')))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.47,.62,.63])
 m=spec.compile();m.vis.global_.offwidth=768;m.vis.global_.offheight=624
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=2.2;m.vis.map.fogend=7.;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.37;m.vis.headlight.diffuse[:]=.38;m.vis.headlight.specular[:]=.022
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 a,b=[dict(np.load(f,allow_pickle=False))for f in (D/'recovery/results/back.npz',OUT/'c-45_35_0.npz')]
 steps=np.r_[np.arange(0,1800,10),np.arange(1800,5400,40)]
 with mj.Renderer(m,height=624,width=768,max_geom=2400)as ren,iio.get_writer(str(OUT/'compare.mp4'),fps=25,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-movflags','+faststart'])as wr:
  for i in steps:
   canvas=Image.new('RGB',(1440,800),BG);p=ImageDraw.Draw(canvas)
   def txt(x,y,s,size,col=INK):p.text((x,y),s,font=font(size),anchor='lt',fill=col)
   p.rectangle((0,0,1440,69),fill=DARK)
   txt(25,20,'P4   /   仰卧起身对照      ·      235 g 电池   /   带护架   /   无助力簧',24,'white')
   txt(1090,21,'MuJoCo  '+('0.25×'if i<1800 else '1.00×')+'    %.2f s'%(i/1000),23,'white')
   for k,z in enumerate((a,b)):
    x=k*720
    d.qpos[:]=z['qpos'][i];mj.mj_forward(m,d)
    cam.azimuth=102;cam.elevation=-10;cam.distance=1.07
    cam.lookat[:]=[*z['com'][max(0,i-80):i+81,:2].mean(0),.218]
    ren.update_scene(d,camera=cam);scene=ren.scene
    annotation(scene,mj.mjtGeom.mjGEOM_BOX,[12.,.03,3.],[0,1.55,2.94],[.25,.38,.40,1])
    scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
    canvas.paste(Image.fromarray(ren.render()).resize((716,582)),(x+2,70))
    p.rectangle((x+2,70,x+717,121),fill=GREY if k==0 else GREEN)
    txt(x+25,84,['A    原始仰卧姿势','B    先收颈，再随身体回正展开'][k],23,'white')
    v=z['vel'][:i+1,11];force=z['torque'][:i+1,5]
    lim=.980665*np.clip(3*(1-np.sign(force)*v/(73*np.pi/30)),.0001,1)
    ms=np.sum(abs(force)>lim-1e-6)
    txt(x+24,676,'颈部累计限幅',20,GREY);txt(x+177,672,f'{ms} ms',29,RED if k==0 else GREEN)
    txt(x+394,676,'颈部力矩',20,GREY);txt(x+506,673,'%.2f N·m'%abs(force[-1]),26)
   txt(23,752,'右侧从已收颈的姿态释放。两侧均从静止开始，尚未模拟跌倒过程中如何收颈。',21,GREY)
   if i in (0,450,1000):canvas.save(OUT/(str(i)+'.png'))
   wr.append_data(np.array(canvas))
if __name__=='__main__':render('recover')
