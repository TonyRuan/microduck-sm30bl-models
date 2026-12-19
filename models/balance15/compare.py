import numpy as np, mujoco as mj, imageio.v2 as io
from PIL import Image, ImageDraw, ImageFont
from pathlib import Path
from functools import lru_cache
import sys
B=Path(__file__).resolve().parent/'study'
fontfile='/System/Library/Fonts/STHeiti Medium.ttc'
@lru_cache(None)
def font(size):return ImageFont.truetype(fontfile,size=size)
paper='#f6f6f1';dark='#123035';gray='#54676b';colors=['#a84f26','#00766f'];line='#ccd5cf'
def box(draw,x,y,txt,n,c=dark,anchor='lt'):
 draw.text((x,y),str(txt),font=font(n),fill=c,anchor=anchor)
def geom(sc,typ,w,pos,rgb):
 g=sc.geoms[sc.ngeom];mj.mjv_initGeom(g,typ,np.array(w,dtype=float),np.array(pos,dtype=float),np.eye(3).ravel(),np.array(rgb,np.float32));sc.ngeom+=1
W=632;H=562
class Duck:
 def __init__(self,idx):
  self.idx=idx;v=['simple','balance'][idx];name=['simple_full_control','balance_tuned'][idx]
  self.hist=a=np.load(B/'metrics'/(name+'.npz'));self.q=a['qpos'];self.c=a['com'];self.f=a['clear'];self.rms=(np.cumsum(a['torque']**2,axis=0)/np.arange(1,len(a['torque'])+1)[:,None])**.5
  spec=mj.MjSpec.from_file(str(B/'simulation'/(v+'.xml')))
  spec.add_texture(name='sky',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.19,.29,.33],rgb2=[.54,.65,.67])
  self.model=m=spec.compile()
  self.data=mj.MjData(m)
  m.vis.global_.offwidth=W;m.vis.global_.offheight=H
  m.vis.headlight.ambient[:]=.48;m.vis.headlight.diffuse[:]=.49;m.vis.headlight.specular[:]=.03
  m.geom_rgba[m.geom('ground').id]=[.75,.79,.77,1]
  m.vis.rgba.haze[:]=[.6,.68,.7,1];m.vis.rgba.fog[:]=[.6,.68,.7,1]
  self.cam=cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
  self.ren=mj.Renderer(m,height=H,width=W,max_geom=2000)
 def render(self,i):
  m=self.model;d=self.data;cam=self.cam;ren=self.ren
  d.qpos[:]=self.q[i];mj.mj_forward(m,d)
  cx=np.mean(self.c[max(0,i-8):i+9,0])
  cam.azimuth=114;cam.elevation=-9;cam.distance=.784;cam.lookat[:]=[cx,0,.222]
  ren.update_scene(d,camera=cam);sc=ren.scene;sc.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;sc.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
  for j in range(-5,25):
   for y in [-.17,.17]:
    geom(sc,mj.mjtGeom.mjGEOM_BOX,[.001,.012 if j%5 else .025,.0003],[j*.1,y,.00034],[.24,.39,.38,1])
  return Image.fromarray(ren.render())
def dash(ducks,i):
 im=Image.new('RGB',(1344,864),paper);p=ImageDraw.Draw(im)
 box(p,32,23,'SM30BL   /   全身承重构型对照',32);box(p,1311,29,f'MuJoCo     ·     {i*.02:05.2f} s',22,gray,'rt')
 for j,o in enumerate(ducks):
  c=colors[j];x=32+j*648
  box(p,x,84,['Simple15    原站姿','Balance15    收膝、头颈前移'][j],24,c)
  box(p,x+W,87,f'前进  {o.c[i,0]-o.c[0,0]:.3f} m',20,gray,'rt')
  im.paste(o.render(i),(x,126))
  for k,tag in enumerate(['双膝中较高值','颈根','双踝中较高值']):
   z=x+[0,216,424][k]
   val=max(o.rms[max(0,20*i-1),[[3,13],[5],[4,14]][k]])if i else 0
   box(p,z,708,tag,19,gray);box(p,z,741,f'{val:.3f}',32,c)
   p.rectangle([z,783,z+183,788],fill=line)
   if val:p.rectangle([z,783,z+min(183,round(183*val/.60)),788],fill=c)
 box(p,32,818,'从起步累计的关节均方根力矩  /  N·m        地面刻度间隔 10 cm        两侧均为 15 轴直驱',19,gray)
 return im
if __name__=='__main__':
 ducks=[Duck(j)for j in (0,1)]
 dash(ducks,1000).save(B/'compare.png')
 if len(sys.argv)>1:
  with io.get_writer(str(B/'walk.mp4'),fps=25,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','19','-movflags','+faststart'])as w:
   for i in range(2,1001,2):w.append_data(np.array(dash(ducks,i)))
 for o in ducks:o.ren.close()
