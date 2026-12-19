"""Render P4 recorded physics states. Run after the walking and recovery scripts."""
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
def render(kind,preview=False):
 model='balance' if kind=='walk' else 'trainer'
 spec=mj.MjSpec.from_file(str(D/'simulation'/(model+'.xml')))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.47,.62,.63])
 m=spec.compile();m.vis.global_.offwidth=768;m.vis.global_.offheight=624
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=2.2;m.vis.map.fogend=7.;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.37;m.vis.headlight.diffuse[:]=.38;m.vis.headlight.specular[:]=.022
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 targets={'walk':[('walk','无护架  /  步行',0,12),('walk','足底  /  0.4 倍速',12,14.4)],'recover':[('ff','前倒  +28°',0,8),('fb','后倒  −41°',0,7.5),('back','仰卧  −90°',0,6.6),('prone','俯卧  +90°',0,8),('fl','侧倒  −47°',0,3.5)],'chain':[('chain','前倒  /  接续步行',0,17)]}
 fps=25
 with mj.Renderer(m,height=624,width=768,max_geom=2400)as ren,iio.get_writer(str(OUT/(kind+('_test' if preview else '')+'.mp4')),fps=fps,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-movflags','+faststart'])as wr:
  for no,(k,title,start,end)in enumerate(targets[kind]):
   motion=k in ('walk','chain'); close=k=='walk' and no==1
   z=dict(np.load((D/'results' if motion else D/'recovery/results')/(k+'.npz'),allow_pickle=False))
   q=z['qpos'];com=z['com'];N=len(q);load=z['fz'] if motion else z['load']
   speed=.4 if close else 1.
   frames=np.arange(round((end-start)*fps/speed))*speed/fps+start
   if preview:frames=np.array([.1 if not close else 12.4,2.8 if not close else 13.2,end-.2])
   inds=np.clip(np.round(frames*1000).astype(int)-1,0,N-1)
   sat=(abs(z['torque'])>.980664).any(axis=1).cumsum();smooth=np.convolve(load,np.full(5,.2),'same')
   if len(com)!=N:com=np.array([np.interp(np.arange(1,N+1),np.arange(len(com))*20,v)for v in com.T]).T
   for it,(t,i)in enumerate(zip(frames,inds)):
    d.qpos[:]=q[i];mj.mj_forward(m,d)
    cx,cy=np.mean(com[max(i-150,0):i+151,:2],axis=0)
    cam.azimuth=129 if motion else (155 if k=='fl' else 112);cam.elevation=-12;cam.distance=1.01 if k=='walk' else 1.12
    cam.lookat[:]=[cx,cy,.208]
    if close:cam.distance=.385;cam.lookat[2]=.073;cam.elevation=-6;cam.azimuth=116
    ren.update_scene(d,camera=cam);scene=ren.scene
    annotation(scene,mj.mjtGeom.mjGEOM_BOX,[12.,.03,3.],[0,1.55,2.94],[.25,.38,.40,1])
    scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
    for ix in range(-10,24):
     for yy in (-.185,.185):
      annotation(scene,mj.mjtGeom.mjGEOM_BOX,[.0012,.021 if ix%5==0 else .010,.00025],[ix*.1,yy,.0003],[.76,.84,.76,1])
    canvas=Image.new('RGB',(1120,624),BG);canvas.paste(Image.fromarray(ren.render()));p=ImageDraw.Draw(canvas)
    def text(x,y,s,size,color=INK):p.text((x,y),s,font=font(size),anchor='lt',fill=color)
    p.rectangle((0,0,767,43),fill=DARK)
    text(20,13,'MICRODUCK    /    P4     +     SM30BL',17,'#e2f4ea')
    text(555,13,'MuJoCo   ·   '+('1×'if speed==1 else f'{speed:g}×')+'  回放',16,'#dcece5')
    text(791,26,'电池   235 g      /      '+('3.394 kg' if model=='balance' else '3.700 kg   含护架'),16,GREEN)
    text(791,65,title,27)
    if k=='walk':stage='站姿过渡' if i<1600 else '向前行走'
    else:
     mode=str(z['mode'][min(i//20,len(z['mode'])-1)])
     stage={'rock':'收腿与回正','block':'未能起身','rise':'双腿撑起','hold':'站立保持','walk':'继续行走','prepare':'站姿过渡'}.get(mode,mode)
    p.line((792,119,1096,119),fill=BORDER)
    text(792,141,stage,22,RED if k=='fl' else GREEN);text(996,143,f'{t:5.2f} s',18)
    text(792,204,'质心高度',17,GREY);text(966,200,f'{com[i,2]*1e3:.1f} mm',22)
    graph(p,it,com[inds,2]*1e3,(792,241),302,78,300,GREEN)
    text(792,347,'地面反力  /  5 ms 均值',15,GREY);text(1000,343,f'{max(smooth[i],0):.0f} N',20)
    text(792,387,'达到额定力矩的累计时间',15,GREY);text(1001,385,f'{sat[i]} ms',18,RED if sat[i]>0 else INK)
    text(792,428,'质心前移',15,GREY);text(974,424,f'{com[i,0]-com[0,0]:+.3f} m',20)
    p.line((792,478,1096,478),fill=BORDER)
    note={'walk':['地面刻度间隔 10 cm','50 Hz 控制   /   1 ms 物理步长'],'chain':['连续动作，中途未重置','仅仿真，护架按刚体处理'],'back':['颈部软限位超出约 0.17°','仅作仿真研究'],'prone':['俯卧有头部冲击风险','仅作仿真研究'],'fl':['超出侧向恢复范围','控制器已停止尝试起身']}.get(k,['最低点离地 2 mm 释放','仅仿真，护架按刚体处理'])
    for row,a in enumerate(note):text(792,510+row*37,a,17,RED if k in ('fl','prone','back')else GREY)
    if (preview and it==1)or(not preview and it==60):canvas.save(OUT/(k+('_detail' if close else '')+'.png'))
    wr.append_data(np.array(canvas))
if __name__=='__main__':render(sys.argv[1],'--preview' in sys.argv)
