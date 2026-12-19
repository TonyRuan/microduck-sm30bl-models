"""Replay unmodified qpos frames. Changing camera/visuals cannot affect the simulation."""
import argparse
from pathlib import Path
from functools import lru_cache
import numpy as np
import imageio.v2 as iio
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont
D=Path(__file__).resolve().parent
INK='#102c32';SOFT='#466365';MINT='#007568';RED='#b6482d';BLUE='#146ba1';PAPER='#f4f6f0'
CJK=next((q for q in ['/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','C:/Windows/Fonts/msyh.ttc']if Path(q).exists()),None)
@lru_cache(None)
def font(s):return ImageFont.truetype(CJK,size=s) if CJK else ImageFont.load_default(size=s)
def tr(zh,en):return zh if CJK else en
def main():
 p=argparse.ArgumentParser()
 p.add_argument('--xml',type=Path,default=D.parent/'simulation'/'balance.xml')
 p.add_argument('--source',type=Path,default=D/'raw'/'120_hold.npz')
 p.add_argument('--output',type=Path,default=D/'jump120.mp4')
 p.add_argument('--still',action='store_true')
 a=p.parse_args()
 with np.load(a.source) as d:raw={k:d[k] for k in d.files}
 spec=mj.MjSpec.from_file(str(a.xml.resolve()))
 spec.add_texture(name='flight_sky',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.16,.26,.33],rgb2=[.55,.67,.69])
 m=spec.compile();m.vis.global_.offwidth=600;m.vis.global_.offheight=640
 m.vis.headlight.ambient[:]=.44;m.vis.headlight.diffuse[:]=.48;m.vis.headlight.specular[:]=.04
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 gaps=1000*raw['clear'].min(1);air=(gaps>0)&~raw['contact'];pk=np.argmax(gaps)
 tstart=np.where(~air[:pk])[0][-1]+1;tend=pk+np.where(~air[pk:])[0][0]
 rise=1000*(raw['com'][:,2]-raw['com'][tstart,2]);torque=abs(raw['torque'][:,[4,14]]).max(1)
 def frame(at):
  d.qpos[:]=raw['qpos'][at];mj.mj_forward(m,d)
  im=Image.new('RGB',(1200,720),PAPER)
  for close in (False,True):
   cam.azimuth=176 if close else 125;cam.elevation=-.75 if close else -11.
   cam.distance=1.3 if close else .87;cam.lookat[:]=[-.012,0,.022 if close else .194]
   m.vis.global_.fovy=11.4 if close else 40.0
   renderer.update_scene(d,camera=cam)
   scene=renderer.scene
   for flag in (mj.mjtRndFlag.mjRND_REFLECTION,mj.mjtRndFlag.mjRND_SHADOW):scene.flags[flag]=0
   view=Image.fromarray(renderer.render())
   if close: im.paste(view.crop((0,185,600,427)),(600,80))
   else: im.paste(view,(0,80))
  g=ImageDraw.Draw(im)
  def tx(x,y,content,size=20,color=INK):g.text((x,y),content,font=font(size),fill=color,anchor='lt')
  g.rectangle((0,0,1199,79),fill=INK)
  tx(24,16,'MicroDuck   /   P3',24,'white')
  tx(24,49,tr('15 轴直驱   ·   仿真回放','15 axes  /  simulation'),15,'#bad1c9')
  tx(297,26,tr('目标每帧 ≤ 2.4°    ·    50 Hz','Target steps up to 2.4°   /   50 Hz'),20,'white')
  tx(703,27,tr('10 倍慢放','10x slow') if at<720 else tr('正常速度','Real time'),20,'#aee5d5')
  tx(936,26,f't  =  {at/1000:5.3f} s',23,'white')
  g.rectangle((600,80,602,322),fill=PAPER)
  tx(626,349,tr('双足最低净空','Min. clearance'),17,SOFT)
  tx(823,349,tr('两踝较大扭矩','Peak ankle'),17,SOFT)
  tx(1032,349,tr('机身倾角变化','Tilt change'),17,SOFT)
  tx(626,379,f'{max(0,gaps[at]):.2f} mm',24,MINT)
  tx(823,379,f'{torque[at]:.3f} N·m',24,RED if torque[at]>.98066 else INK)
  tx(1032,379,f'{np.rad2deg(raw["tilt"][at]):.2f}°',24)
  l=628;w=540;end=540
  tx(l,436,tr('离地窗口','Flight')+f'   {tstart} – {tend} ms    /    {tend-tstart} ms',19)
  g.rectangle((l+tstart,473,l+tend,628),fill='#d3e6e1')
  for y in (473,533,568,628):g.line((l,y,l+w,y),fill='#cedbd7')
  for v,col,y,scale in [(gaps,MINT,533,17.),(torque,RED,628,60.)]:
   g.line([(l+j,y-scale*max(0,v[j]))for j in range(end+1)],fill=col,width=2)
   if at<=end:g.ellipse((l+at-4,y-scale*max(0,v[at])-4,l+at+4,y-scale*max(0,v[at])+4),fill=col)
  tx(l,479,tr('足底净空','Gap')+f'   ≤ {gaps[pk]:.2f} mm',15,MINT)
  tx(l,545,tr('两踝扭矩上限  0.981 N·m','Ankle torque cap   0.981 N·m'),15,RED)
  if at<=end:g.line((l+at,470,l+at,629),fill=INK,width=1)
  for i in range(0,501,100):tx(l+i,640,str(i),14,SOFT)
  tx(l+515,640,'ms',14,SOFT)
  tx(l,675,tr('离地后质心上升','COM rise in flight')+f'   {rise[tstart:tend].max():.2f} mm',19,MINT)
  return im
 with mj.Renderer(m,height=640,width=600,max_geom=2200)as renderer:
  frame(pk).save(a.output.with_suffix('.png'))
  if not a.still:
   with iio.get_writer(str(a.output),fps=25,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-threads','2','-crf','18','-movflags','+faststart'])as writer:
    for at in np.r_[0:720:4,720:len(raw['qpos']):40]:writer.append_data(np.array(frame(at)))
if __name__=='__main__':main()
