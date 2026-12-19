"""Render a measured MuJoCo trajectory with world-fixed markers and foot-contact telemetry."""
import argparse
from functools import lru_cache
import json
from pathlib import Path

import imageio.v2 as iio
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE=Path(__file__).resolve().parent
PAPER='#edf0e9'; INK='#172e2c'; GRAY='#526663'; RULE='#bccac2'
LEFT='#007d73'; RIGHT='#a14622'; SIDE=(LEFT,RIGHT)
TINT=((.05,.60,.53,.9),(.95,.40,.19,.9))
CJK=next((f for f in ('/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','C:/Windows/Fonts/msyh.ttc') if Path(f).exists()),None)


@lru_cache(None)
def font(size):
    return ImageFont.truetype(CJK,size=size) if CJK else ImageFont.load_default(size=size)


def tr(cn,en):
    return cn if CJK else en


def txt(d,xy,s,size,color=INK):
    d.text(xy,s,font=font(size),fill=color,anchor='lt')


def annotation(scene,typ,size,pos,rgba):
    if scene.ngeom>=scene.maxgeom: return
    g=scene.geoms[scene.ngeom]
    mj.mjv_initGeom(g,typ,np.asarray(size,dtype=float),np.asarray(pos,dtype=float),np.eye(3).ravel(),np.asarray(rgba,dtype=np.float32))
    scene.ngeom+=1


def dashboard(scene,hist,at,events,start,slow,label):
    h,w,_=scene.shape
    im=Image.new('RGB',(w+304,h),PAPER);im.paste(Image.fromarray(scene))
    d=ImageDraw.Draw(im);x=w+19; right=w+285
    txt(d,(x,21),'MicroDuck / SM30BL',22)
    txt(d,(x,58),label,23,LEFT)
    d.line((x,97,right,97),fill=RULE)
    t=hist['t'][at];dx=(hist['com'][at,0]-hist['com'][0,0])
    txt(d,(x,114),tr('仿真时间','Simulation time'),15,GRAY)
    txt(d,(x,140),f'{t:5.2f} s',28)
    txt(d,(x+137,114),tr('向前位移','Forward'),15,GRAY)
    txt(d,(x+137,140),f'{dx:4.2f} m',28)
    txt(d,(x,194),tr('足底离地高度','Whole-foot clearance'),18)
    txt(d,(x,225),tr('左脚','Left'),15,LEFT)
    txt(d,(x+137,225),tr('右脚','Right'),15,RIGHT)
    for s in (0,1):
        v=max(0.,hist['clear'][at,s]*1000)
        txt(d,(x+s*137,249),f'{v:4.1f} mm',21,SIDE[s])
    txt(d,(x,298),tr('承重变化','Vertical ground loads'),18)
    txt(d,(x,327),tr('最近 1 秒','Last second'),13,GRAY)
    plot_top=350; plot_h=73
    for f in (0,35,70):
        y=plot_top+plot_h-np.clip(f/90,0,1)*plot_h
        d.line((x,y,right,y),fill=RULE)
    start_i=max(0,np.searchsorted(hist['t'],t-1))
    for s in (0,1):
        ind=np.arange(start_i,at+1,max(1,round((at-start_i)/180)))
        if len(ind)>1:
            xx=x+(1+hist['t'][ind]-t)*(right-x)
            yy=plot_top+plot_h-np.clip(hist['loads'][ind,s]/90,0,1)*plot_h
            d.line(list(zip(xx,yy)),fill=SIDE[s],width=3)
    d.line((x,451,right,451),fill=RULE)
    completed=[e for e in events if e['land_s']<=t]
    ns=[sum(e['side']==side for e in completed) for side in ('left','right')]
    txt(d,(x,471),tr('已落脚','Completed steps'),16,GRAY)
    txt(d,(x+94,469),f'{ns[0]}',20,LEFT)
    txt(d,(x+164,469),f'{ns[1]}',20,RIGHT)
    txt(d,(x,519),tr('0.25× 慢放','0.25x replay') if slow else tr('1× 实时播放','1x real time'),16)
    txt(d,(x,544),tr('地面标线间隔 10 cm','Ground ticks: 10 cm'),14,GRAY)
    return im


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene',type=Path,default=HERE/'model/scene.xml')
    p.add_argument('--trace',type=Path,required=True,help='NPZ from verify_walk.py; uses the adjacent JSON report.')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--policy',choices=['teacher','ppo'],default='teacher')
    p.add_argument('--slow',action='store_true',help='Foot-level view of 1.5 seconds played at 0.25x.')
    args=p.parse_args()
    with np.load(args.trace) as raw:
        hist={k:raw[k] for k in ('t','qpos','com','clear','loads','sole')}
    events=json.loads(args.trace.with_suffix('.json').read_text())['events']
    spec=mj.MjSpec.from_file(str(args.scene.resolve()))
    spec.add_texture(name='walking_sky',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.20,.30,.34],rgb2=[.55,.66,.67])
    model=spec.compile(); model.vis.global_.offwidth=736;model.vis.global_.offheight=576
    model.vis.headlight.ambient[:]=.41;model.vis.headlight.diffuse[:]=.48;model.vis.headlight.specular[:]=.035
    model.vis.rgba.haze[:]=[.45,.54,.54,1];model.vis.rgba.fog[:]=[.45,.54,.54,1]
    data=mj.MjData(model);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
    start=5.0 if args.slow else 0.;end=min(hist['t'][-1],start+1.5) if args.slow else hist['t'][-1]
    rate=.25 if args.slow else 1.;fps=30
    times=np.arange(round((end-start)/rate*fps))*rate/fps+start
    label=tr('PPO 残差步态','Residual PPO gait') if args.policy=='ppo' else tr('反馈参考步态','Feedback reference gait')
    folder=args.output.parent;folder.mkdir(exist_ok=True,parents=True)
    cover=None;best=-1
    with mj.Renderer(model,height=576,width=736,max_geom=2200) as ren, iio.get_writer(str(args.output),fps=fps,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','19','-movflags','+faststart']) as writer:
        for t in times:
            at=min(len(hist['t'])-1,np.searchsorted(hist['t'],t))
            data.qpos[:]=hist['qpos'][at];mj.mj_forward(model,data)
            # Software camera tracks only the forward coordinate; ground marks are stationary.
            t0=np.searchsorted(hist['t'],t-.16);t1=max(t0+1,np.searchsorted(hist['t'],t+.16))
            cx=hist['com'][t0:t1,0].mean()
            cam.azimuth=119 if not args.slow else 105;cam.elevation=-12 if not args.slow else -6
            cam.distance=.83 if not args.slow else .49
            cam.lookat[:]=[cx,0,.205 if not args.slow else .090]
            ren.update_scene(data,camera=cam);scene=ren.scene
            scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
            scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
            for ix in range(-3,26):
                xx=ix*.1
                for yy in (-.185,.185):
                    half=.026 if ix%5==0 else .012
                    annotation(scene,mj.mjtGeom.mjGEOM_BOX,[.0013,half,.0003],[xx,yy,.00035],[.72,.81,.73,1])
            # Ground annotations of actual past landing points, staggered by true world coordinates.
            for e in events:
                if e['land_s']>t:break
                j=int(np.searchsorted(hist['t'],e['land_s']-1e-9));s=int(e['side']=='right')
                pt=hist['sole'][j,s]
                annotation(scene,mj.mjtGeom.mjGEOM_CYLINDER,[.006,.00032,0],[pt[0],pt[1],.00045],TINT[s])
            arr=ren.render();im=dashboard(arr,hist,at,events,start,args.slow,label)
            writer.append_data(np.asarray(im))
            # Use a frame with the entire left sole clearly airborne, to make the still informative.
            if 6<=t<=8 and hist['clear'][at,0]>best:
                cover=im.copy();best=hist['clear'][at,0]
            elif cover is None:cover=im.copy()
    cover.save(args.output.with_suffix('.png'))
    print(f'{len(times)} frames at {fps} fps, {start:.2f}–{end:.2f} simulation seconds; {args.output}')


if __name__=='__main__':main()
