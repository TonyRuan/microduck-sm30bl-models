"""Render P5 recorded physics states. Run after the walking and recovery scripts."""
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
 model='balance'
 spec=mj.MjSpec.from_file(str(D/'simulation'/(model+'.xml')))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.47,.62,.63])
 m=spec.compile();m.vis.global_.offwidth=768;m.vis.global_.offheight=624
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=2.2;m.vis.map.fogend=7.;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.37;m.vis.headlight.diffuse[:]=.38;m.vis.headlight.specular[:]=.022
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 sys.path.insert(0,str(D))
 from replay import prefix
 from core import load
 episodes={'walk':[('pushF0_walk','行走中向前失衡',-1.6,13.4)],'recover':[('prone','俯卧',0,5.6),('back','仰卧',0,5.6),('fl','左侧倒地',0,8.4),('right','右侧卧',0,8.4),('pushL1','左向扰动  /  未站起',-1.0,7.4)]}
 episodes['adaptive']=[('prone0_unseen','俯卧  /  双足接地',0,5.6),('back0_unseen','仰卧  /  途中调整',0,5.6),('right0_unseen','右侧卧  /  翻身再起',0,8.4),('left1_unseen','左侧卧  /  交接失败',0,8.4)]
 episodes['edge']=[('left1_unseen','训练前  /  侧卧未翻正',0,6.4),('left1_edge','补训后  /  左侧借力',0,10.4)]
 fps=25;out=OUT/(kind+('_preview'if preview else '')+'.mp4')
 with mj.Renderer(m,height=624,width=768,max_geom=2400)as ren,iio.get_writer(str(out),fps=fps,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','19','-movflags','+faststart'])as wr:
  for no,(tag,title,start,end) in enumerate(episodes[kind]):
   base=D/'verified';z=dict(np.load(base/(tag+'.npz'),allow_pickle=False));j=json.loads((base/(tag+'.json')).read_text())
   cad=json.loads((base/(tag+'_cad.json')).read_text());hit=np.zeros(len(z['qpos']),bool)
   for ls in cad['hits'].values():hit[ls]=True
   q=z['qpos'];com=z['com'];offset=0;f=z['touch'][:,2]
   if start<0:
    md=load();_,pre=prefix(md,j);offset=len(pre)
    dd=mj.MjData(md);extra=[]
    for row in pre[::20]:
     dd.qpos[:]=row;mj.mj_forward(md,dd);extra.append(dd.subtree_com[1].copy())
    com=np.vstack((np.repeat(extra,20,axis=0),com));q=np.vstack((pre,q))
   smooth=np.convolve(f,np.ones(5)*.2,'same');peak=np.maximum.accumulate(z['stop'].max(axis=1));frames=np.arange(start,end,.04)
   if preview:frames=np.array([start,.28,2.40,3.4,5.1])
   head=bool(cad['recovery_overlap']);old=None
   for t in frames:
    step=round(t*1000);i=max(0,min(len(q)-1,offset+step-1));ix=max(0,min(len(f)-1,step-1))
    d.qpos[:]=q[i];mj.mj_forward(m,d)
    cx,cy=np.mean(com[max(0,i-165):i+166,:2],axis=0)
    cam.azimuth={'fl':133,'right':52,'pushL1':124,'back':104}.get(tag,115);cam.elevation=-12;cam.distance=.99
    cam.lookat[:]=[cx,cy,.203]
    ren.update_scene(d,camera=cam);scene=ren.scene
    annotation(scene,mj.mjtGeom.mjGEOM_BOX,[12.,.03,3.],[0,1.55,2.94],[.25,.38,.40,1])
    scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
    for x in range(-12,24):
     for yy in (-.22,.22):
      annotation(scene,mj.mjtGeom.mjGEOM_BOX,[.0012,.02 if x%5==0 else .01,.00025],[x*.1,yy,.0003],[.76,.84,.76,1])
    canvas=Image.new('RGB',(1120,624),BG);canvas.paste(Image.fromarray(ren.render()));p=ImageDraw.Draw(canvas)
    def text(x,y,s,size,color=INK):p.text((x,y),s,font=font(size),anchor='lt',fill=color)
    p.rectangle((0,0,767,43),fill=DARK);text(20,13,'MICRODUCK     /     P5      +      SM30BL',17,'#e2f4ea');text(539,13,'无护架    ·    MuJoCo   1×',16,'#dcece5')
    stage=str(z['phase'][ix//20])
    label={'brace':'侧倒缓冲','settle':'释放与落稳','left':'侧翻转正','right':'侧翻转正','front':'收腿起身','back':'屈髋起身','stop':'中止动作','prepare':'过渡到步态','walk':'恢复行走'}.get(stage,stage)
    if step<0:label='向前行走'
    elif j.get('dv')and step<300:label='施加失衡扰动'
    elif stage in ('front','back') and j['settle']is not None and t>=j.get('wait',2)+j['settle']:label='双脚站稳'
    info='无护架   /   3.394 kg   /   电池 235 g'
    if kind in ('adaptive','edge'):
     info=f"留出测试  /  {j['g']:.1f} g 电池  /  延迟 {j['lag']} ms"
     if kind=='edge':info='原失败场景复测  /  非独立验证'
     if tag=='left1_edge' and j['wait']<t<j['wait']+1.42:label='预摆转体'
     if j['planner'] is not None:
      updates=[v['i'] for v in j['planner']['updates'] if v['mode']=='refine']
      k=step//20-j['rise_start']
      if any(x<=k<x+10 for x in updates):label='修正动作'
     elif t>=6.:label='未能翻正'
    text(791,28,info,16,GREEN);text(791,70,title,26)
    p.line((792,114,1097,114),fill=BORDER);text(792,143,label,23,RED if stage=='stop' else GREEN);text(997,147,f'{t:5.2f} s',18)
    text(792,203,'质心高度',17,GREY);text(981,202,f'{com[i,2]*1000:.0f} mm',21)
    values=com[offset+round(start*1000):offset+round(end*1000):20,2]*1000
    graph(p,max(0,min(len(values)-1,round((t-start)*50))),values,(792,240),305,70,255,GREEN)
    text(792,340,'头颈触地力  /  5 ms 均值',15,GREY);text(998,337,f'{smooth[ix] if step>=0 else 0:.0f} N',19)
    text(792,388,'止挡反力矩峰值',16,GREY);text(968,385,f'{peak[ix] if step>=0 else 0:.2f} N·m',19,RED)
    text(792,431,'累计实体相交',16,GREY);text(991,429,f'{int(hit[:ix+1].sum())if step>=0 else 0} 帧',19,RED if hit[:ix+1].any() else INK)
    p.line((792,477,1098,477),fill=BORDER)
    notes=['起身时髋部有实体干涉','本段不能用于实机'] if head else (['未找到可站稳的动作','保留失败记录'] if not j['getup'] else ['有止挡承力及关节越限','仅供仿真研究'])
    if tag=='left1_unseen':notes=['未达到仰卧交接条件','保留失败记录']
    for line,n in enumerate(notes):text(792,515+line*35,n,17,RED if line==0 else GREY)
    if abs(t-2.4)<.01 or (t<0 and old is None):canvas.save(OUT/(tag+'.png'))
    old=t;wr.append_data(np.array(canvas))
if __name__=='__main__':render(sys.argv[1],'--preview'in sys.argv)
