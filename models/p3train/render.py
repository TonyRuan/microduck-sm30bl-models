"""Render only measured states, with independent CAD results overlaid."""
import sys,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import imageio.v2 as iio
import mujoco as mj
from functools import lru_cache
from simulation.video import annotation,CJK
D=Path(__file__).resolve().parent
OUT=D/'media';OUT.mkdir(exist_ok=True)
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
def get(k):
 file={'ff':'recovery/full_ff.npz','fb':'route/full.npz','failed':'runs/delay.npz','hop':'runs/sequence_ppo.npz'}.get(k,'runs/'+k+'.npz')
 z=np.load(D/file)
 dat={n:z[n]for n in z.files}
 n=len(z['qpos']);hit=np.zeros(n,dtype=int)
 if k in ('ff','fb'):
  obj=json.loads((D/('recovery/ff_cad.json' if k=='ff'else 'route/cad.json')).read_text())
  for frames in next(iter(obj.values()))['hits'].values():hit[frames]=1
 return dat,hit
def make(kind,preview=False):
 spec=mj.MjSpec.from_file(str(D/'simulation/balance.xml'))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.47,.62,.63])
 m=spec.compile();m.vis.global_.offwidth=768;m.vis.global_.offheight=624
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=2.2;m.vis.map.fogend=7.;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.37;m.vis.headlight.diffuse[:]=.38;m.vis.headlight.specular[:]=.022
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 targets={'recovery':[('ff','前倒后起身',0,None,1),('fb','后倒后起身',0,None,1),('failed','延后 20 ms 起身',0,None,1)],
  'skills':[('sequence_ppo','行走与小跳',0,None,1),('hop','小跳慢放',7.31,7.68,.10),('balance','提早纠偏',.25,4.6,1),('trip','走路失衡',2.5,6.2,.75)]}
 fps=25;out=OUT/(kind+'.mp4')
 with mj.Renderer(m,height=624,width=768,max_geom=2400)as ren, iio.get_writer(str(out) if not preview else '/tmp/previewduck.mp4',fps=fps,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','19','-movflags','+faststart'])as wr:
  for no,(k,title,start,end,speed)in enumerate(targets[kind]):
   z,hits=get(k);q=z['qpos'];com=z['com'];load=z['load'];N=len(q)
   end=end or N/1000
   frames=np.arange(round((end-start)*fps/speed))*speed/fps+start
   if preview:frames=np.array([2.7,4.56,8.8])if k in ('ff','fb')else np.array([.5*(start+end)])
   inds=np.clip(np.round(frames*1000).astype(int)-1,0,N-1)
   smooth=np.convolve(load,np.full(5,.2),'same')
   sat=(abs(z['torque'])>.980664).any(axis=1).cumsum()
   for it,(t,i)in enumerate(zip(frames,inds)):
    d.qpos[:]=q[i];mj.mj_forward(m,d)
    cx,cy=np.mean(com[max(i-150,0):i+151,:2],axis=0)
    cam.azimuth=111;cam.elevation=-10;cam.distance=.91
    cam.lookat[:]=[cx,cy,.216]
    if k in ('ff','fb','failed'):
     cam.azimuth=103 if k!='fb'else 120;cam.elevation=-12;cam.distance=.98;cam.lookat[2]=.213
    if k=='hop':cam.distance=.33;cam.lookat[2]=.057;cam.elevation=-4;cam.azimuth=106
    ren.update_scene(d,camera=cam);scene=ren.scene
    annotation(scene,mj.mjtGeom.mjGEOM_BOX,[6.,.03,2.],[0,1.55,1.96],[.25,.38,.40,1])
    scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
    for ix in range(-14,16):
     for yy in (-.185,.185):
      annotation(scene,mj.mjtGeom.mjGEOM_BOX,[.0012,.021 if ix%5==0 else .010,.00025],[ix*.1,yy,.0003],[.76,.84,.76,1])
    canvas=Image.new('RGB',(1120,624),BG);canvas.paste(Image.fromarray(ren.render()));p=ImageDraw.Draw(canvas)
    def text(x,y,s,size,color=INK):p.text((x,y),s,font=font(size),anchor='lt',fill=color)
    p.rectangle((0,0,767,43),fill=DARK)
    text(20,13,'MICRODUCK    /    P3     +     SM30BL',17,'#e2f4ea')
    text(570,13,'MuJoCo   ·   '+('1×'if speed==1 else f'{speed:g}×')+'  回放',16,'#dcece5')
    text(791,26,'运动测试      /      0'+str(no+1)+'    —    0'+str(len(targets[kind])),16,GREEN)
    text(791,65,title,30)
    if k in ('ff','fb','failed'):
     mark=5.42 if k=='failed' else (5.4 if k!='fb' else 4.94)
     stage='倾倒与静止'if t<(2.02 if k=='failed' else 2.) else '起身搜索轨迹'if t<mark else '站立检查'if t<mark+2.5 else '继续步行'
     if k=='failed' and t>mark:stage='起身失败'
    else:
     stage={'walk':'PPO 步行' if k in ('sequence_ppo','hop') else '基准步行','settle':'站稳检查','stand':'站立','hop':'准备与落地','wait':'等待静止','down':'锁定后续动作','brace':'倒地缓冲','reflex':'姿态纠偏'}[str(z['mode'][i//20])]
     if k in ('hop','sequence_ppo')and 7462<=i<7507:stage='双脚离地'
    p.line((792,119,1096,119),fill=BORDER)
    text(792,141,stage,22,RED if stage in ('起身失败','锁定后续动作')else GREEN)
    text(996,143,f'{t:5.2f} s',18)
    text(792,204,'质心高度',17,GREY);text(966,200,f'{com[i,2]*1e3:.1f} mm',22)
    graph(p,it,com[inds,2]*1e3,(792,241),302,78,265,GREEN)
    text(792,347,'地面反力  /  5 ms 均值',15,GREY);text(1000,343,f'{max(smooth[i],0):.0f} N',20)
    text(792,387,'任一轴达限累计',15,GREY);text(972,384,f'{sat[i]:5d} ms',20)
    p.line((792,429,1097,429),fill=BORDER)
    if k in ('ff','fb'):
     h=int(hits[:i+1].sum());recent=hits[max(i-180,0):i+1].any()
     text(792,454,'CAD 自交累计',16,RED);text(981,451,f'{h:3d} / {hits.sum()} 帧',17,RED)
     text(792,499,'每毫秒检查 278 个实体。',16,GREY)
     text(792,529,'标称动作含干涉，禁止上机。',16,RED)
     msg='检测到零件交叠' if recent else '诊断轨迹    /    仿真成功仍有干涉'
    elif k=='failed':
     text(792,458,'同一条前倒起身指令',18,RED)
     text(792,500,'地面多静置一个控制周期。',16,GREY)
     text(792,530,'只改变起步时刻即可失败。',16,GREY)
     msg='敏感性试验    /    未通过'
    else:
     msg='自由机身    /    无外部支撑'
     if k=='hop':a,b,c='连续动作中的小跳','腾空约 45 ms。','落地后重新检查站姿。'
     elif k=='trip':a,b,c='前向速度扰动 +0.68 m/s','第 3.20 秒施加扰动。','倒地后屏蔽下一次跳跃。'
     elif k=='balance':a,b,c='后向速度扰动 −0.222 m/s','第 0.70 秒施加扰动。','稳住后才允许继续走。'
     else:a,b,c='步行  /  停稳  /  小跳','整段仿真连续积分。','地面每小格相距 10 cm。'
     text(792,457,a,18,GREEN);text(792,500,b,16,GREY);text(792,530,c,16,GREY)
    p.rectangle((0,577,767,623),fill=('#883d32' if kind=='recovery' else DARK))
    text(21,591,msg,17,'white');text(791,588,'仅限仿真     ·     物理步长 1 ms',16,GREY)
    p.rectangle((0,618,int(767*(it+1)/len(frames)),623),fill='#e1b154')
    wr.append_data(np.asarray(canvas))
    if preview:canvas.save(f'/tmp/{k}{it}.png')
    if not no and it==min(len(frames)-1,115 if kind=='recovery'else 91):canvas.save(OUT/(kind+'.png'))
   print(k,len(inds),flush=True)
if __name__=='__main__':make(sys.argv[1],len(sys.argv)>2)
