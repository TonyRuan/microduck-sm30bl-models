from prepare import *
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
import numpy as np,mujoco as mj,imageio.v2 as iio,sys,time
@lru_cache(None)
def font(n):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',n)
names={'back':'仰卧','prone':'俯卧','ff':'前跌','fb':'后跌','fl':'左斜跌','fr':'右斜跌','left':'左侧卧','right':'右侧卧'}
bg='#f0f3f0';ink='#113739';dark='#112f36';mint='#b7e3ce'
def init():
 spec=mj.MjSpec.from_file(str(H/'P6/simulation/seat.xml'))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.52,.65,.68])
 m=spec.compile();m.vis.global_.offwidth=600;m.vis.global_.offheight=380
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=1.1;m.vis.map.fogend=3.5;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.42;m.vis.headlight.diffuse[:]=.36;m.vis.headlight.specular[:]=.025
 m.vis.quality.shadowsize=1024;m.vis.quality.offsamples=2
 return m
def frame(t,jobs,data,ren,d,m,show=0):
 W=1224;H0=1002 if len(jobs)==4 else 570
 im=Image.new('RGB',(W,H0),bg);pen=ImageDraw.Draw(im)
 def txt(x,y,s,size=18,cl=ink):pen.text((x,y),s,fill=cl,font=font(size),anchor='lt')
 pen.rectangle((0,0,W,77),fill=dark)
 txt(21,17,'P6H   /   MicroDuck     +     SM30BL',19,mint)
 txt(21,44,'标称跌倒起身测试' if not show else '同一俯卧初态  ·  舵机限扭对照',22,'white')
 txt(902,20,'MuJoCo    /    1 ×',17,mint);txt(1081,24,'%05.2f s'%t,26,'white')
 for j,n in enumerate(jobs):
  z=data[n];tag=n.split('_')[0];i=max(0,int(t*1000)-1)
  d.qpos[:]=z['qpos'][i];mj.mj_forward(m,d)
  x=8+608*(j%2);y=86+433*(j//2)
  cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
  cam.azimuth={'fl':133,'right':58,'back':110,'fb':104,'fr':65,'left':126}.get(tag,114)
  cam.elevation=-16;cam.distance=1.065
  center=z['com'][max(0,i-225):i+226,:2].mean(0);cam.lookat[:]=[*center,.209]
  opt=mj.MjvOption();mj.mjv_defaultOption(opt);opt.geomgroup[3:]=0
  ren.update_scene(d,camera=cam,scene_option=opt);ren.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
  im.paste(Image.fromarray(ren.render()),(x,y))
  title=names[tag] if not show else '上限 '+n.split('_')[1]+'%'
  pen.rounded_rectangle((x+10,y+9,x+150,y+42),7,fill=dark);txt(x+22,y+16,title,19,'white')
  i1=max(i,199);val=np.sqrt(np.mean(z['torque'][max(0,i-199):i+1,5]**2));pct=val/.980665
  textcolor='#b1462a' if pct>.9 else '#156355'
  txt(x+10,y+391,'颈俯仰',17);pen.rounded_rectangle((x+81,y+392,x+255,y+406),6,fill='#d5ddd7')
  if pct>.01:pen.rounded_rectangle((x+81,y+392,x+81+174*pct,y+406),6,fill=textcolor)
  txt(x+269,y+389,'%.2f N·m'%val,18,textcolor)
  txt(x+412,y+390,'双膝   %+4.0f°  %+4.0f°'%tuple(np.rad2deg(d.qpos[[10,20]])),17)
  if show and t>5:
   pen.rounded_rectangle((x+422,y+10,x+586,y+42),7,fill=dark);txt(x+437,y+17,'最终站稳' if z['pass'] else '最终未站稳',18,mint if z['pass']else '#ffca97')
 txt(19,H0-39,'颈俯仰显示近 200 ms 的输出扭矩均方根。条形满格为 0.981 N·m。双膝角度按左、右顺序。',17)
 pen.rectangle((0,H0-7,W*min(1,t/10.6),H0),fill='#258370')
 return np.asarray(im)
if __name__=='__main__':
 m=init();d=mj.MjData(m)
 js=[['ff','fb','prone','back'],['fl','fr','left','right'],['prone_98','prone_95']]
 with mj.Renderer(m,height=380,width=600,max_geom=2400)as ren:
  for a,jobs in enumerate(js):
   data={};base=H/'out'/('nominal_new'if a<2 else'derate_new')
   for n in jobs:
    with np.load(base/(n+'.npz'))as p:data[n]={k:p[k]for k in ['com','qpos','torque']}
    data[n]['pass']=read(base/(n+'.json'))['getup']
   if len(sys.argv)>1:
    for no,t in enumerate([0.,3.26,10.3]):Image.fromarray(frame(t,jobs,data,ren,d,m)).resize((612,501)).save(D/f'preview{no}.png')
    break
   vid=D/('nominal_'+str(a)+'.mp4'if a<2 else'derating.mp4')
   with iio.get_writer(vid,fps=20,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-threads','2','-movflags','+faststart'])as wr:
    for i in range(212):
     if i%50==0:print(a,i,time.time(),flush=True)
     wr.append_data(frame(i*.05,jobs,data,ren,d,m,a==2))
