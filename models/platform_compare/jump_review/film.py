"""Draw two time-aligned jump trajectories from verify.py data.

Run python film.py from jump_review/. Uses the original scenes, render.py
for stage lighting and typography, and the adjacent verified JSON and NPZ pairs.
"""
from __future__ import annotations

import sys
sys.dont_write_bytecode = True
import argparse
from contextlib import ExitStack
from pathlib import Path
import json

import imageio.v2 as iio
import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from render import (load_model, marker, digest, write, VIEW_W, VIEW_H, WIDTH,
                    INK, MUTED, PAPER, LINE)

HEIGHT, FPS, SPEED = 1008, 50, .1
BEGIN, END, PREVIEW = -420, 580, 34
CLR, RISE = '#007c74', '#ab5018'
KIND = ('biped', 'quad')
MOVIE = HERE/'media'/'jump_240.mp4'


def read_event(t, gap, force):
    """Mirror verify.py: exclude isolated contact solver fluctuations shorter than two samples."""
    airborne = (force < 1.e-6) & (gap > 0.) & (t > .12)
    diff = np.diff(np.r_[False, airborne, False].astype(int))
    starts, ends = np.where(diff==1)[0], np.where(diff==-1)[0]
    return next((int(i),int(j)) for i,j in zip(starts,ends) if j-i>=2 and j<len(t))


class Hop:
    def __init__(self, kind):
        self.kind=kind
        self.name='轻量双足' if kind=='biped' else '四足机器狗'
        self.xml=ROOT/kind/'scene.xml'
        self.path=HERE/'data'/(kind+'_240.npz')
        self.report=json.loads(self.path.with_suffix('.json').read_text())
        self.event=e=self.report['event']
        assert self.report['model']=='bounded' and self.report['mass_profile']=='original'
        assert abs(self.report['slew_deg_s']-240)<1.e-5
        assert self.report['dt_s']==.001
        with np.load(self.path,allow_pickle=False) as raw:
            self.t, self.qpos, self.com, self.clear, self.force=(
                raw[s] for s in ('t','qpos','com','clear','force'))
        assert all(np.isfinite(a).all() for a in (self.t,self.qpos,self.com,self.clear,self.force))
        assert np.allclose(np.diff(self.t),.001,rtol=0.,atol=1.e-12)
        self.gap=self.clear.min(axis=1)
        self.start,self.finish=read_event(self.t,self.gap,self.force)
        self.air=self.finish-self.start
        self.air_ix=np.arange(self.start,self.finish)
        self.rise=(self.com[:,2]-self.com[self.start,2])*1000.
        self.peak_gap=float(self.gap[self.air_ix].max())
        self.peak_rise=float(self.rise[self.air_ix].max())
        np.testing.assert_allclose([self.t[self.start]*1e3,self.air,self.peak_gap,self.peak_rise],
            [e['start_ms'],e['air_ms'],e['clear_mm'],e['rise_mm']],rtol=0.,atol=1.e-7)
        assert self.start+BEGIN>=0 and self.start+END<=len(self.t)
        self.model=load_model(self.xml)
        assert self.model.nq==self.qpos.shape[1]
        assert abs(self.model.body_mass.sum()-self.report['kg'])<1.e-7
        self.data=mj.MjData(self.model)
        self.cam=mj.MjvCamera()
        mj.mjv_defaultCamera(self.cam)
        self.cam.azimuth=115.
        self.cam.elevation=-11.
        self.cam.distance=.612
        # Static camera. Neither vertical body motion nor ground heights are rescaled.
        self.cam.lookat[:]=[self.com[0,0],self.com[0,1],.12]
        self.model.light_pos[-1,:2]=self.cam.lookat[:2]+[.4,-.3]
        self.stats=dict(xml_sha256=digest(self.xml),npz_sha256=digest(self.path),
                        json_sha256=digest(self.path.with_suffix('.json')),
                        takeoff_ms=self.start,touchdown_ms=self.finish,
                        flight_ms=self.air,peak_clearance_mm=self.peak_gap,peak_com_rise_mm=self.peak_rise,
                        peak_clearance_offset_ms=int(np.argmax(self.gap[self.air_ix])),
                        peak_com_offset_ms=int(np.argmax(self.rise[self.air_ix])))
        self.chart=self.draw_chart()

    def open(self,stack):
        self.ren=stack.enter_context(mj.Renderer(self.model,height=VIEW_H,width=VIEW_W,max_geom=2000))

    def world(self,i):
        self.data.qpos[:]=self.qpos[i]
        mj.mj_forward(self.model,self.data)
        com=self.data.subtree_com[self.model.body('torso').id]
        assert np.max(abs(com-self.com[i]))<1.e-7
        self.ren.update_scene(self.data,camera=self.cam)
        scene=self.ren.scene
        scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
        scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=1
        # Ground ticks, on a 10 cm grid in the original world coordinates.
        for j in range(-16,17):
            shade=[.305,.390,.45,1] if j%5 else [.39,.47,.52,1]
            marker(scene,[.0007,1.7,.00008],[j*.1,0.,.00010],shade)
            marker(scene,[1.7,.0007,.00008],[0.,j*.1,.00010],shade)
            for sign in (-1,1):
                marker(scene,[.0017,.008,.00006],[j*.1,.20*sign,.00028],[.78,.86,.88,1])
        return Image.fromarray(self.ren.render())

    @staticmethod
    def xp(ms):
        return 43+ms*5.28

    @staticmethod
    def yp(z):
        return 155-18*z

    def draw_chart(self):
        # A static full-flight chart is deliberately separate from the live readouts.
        im=Image.new('RGB',(VIEW_W,280),PAPER)
        d=ImageDraw.Draw(im)
        write(d,0,25,'腾空轨迹',23,INK,True)
        write(d,142,26,'mm',18,MUTED)
        write(d,475,25,'以离地为 0 ms',18,MUTED,align='r')
        d.rectangle((self.xp(0),self.yp(5),self.xp(self.air),self.yp(-5)),fill='#e6edeb')
        for z in (-5,0,5):
            y=self.yp(z)
            d.line((self.xp(0),y,self.xp(80),y),fill=MUTED if z==0 else LINE,width=2 if z==0 else 1)
            write(d,27,y,str(z),17,MUTED,align='r')
        for ms in (0,20,40,60,80):
            x=self.xp(ms)
            d.line((x,self.yp(5),x,self.yp(-5)),fill=LINE,width=1)
            write(d,x,265,str(ms) if ms<80 else '80 ms',17,MUTED,align='m')
        x=self.xp(self.air)
        d.line((x,self.yp(5),x,self.yp(-5)),fill='#82999f',width=2)
        for vals,col in ((self.gap,CLR),(self.rise,RISE)):
            pts=[(self.xp(j),self.yp(val)) for j,val in enumerate(vals[self.air_ix])]
            d.line(pts,fill=col,width=4,joint='curve')
            x,y=pts[int(np.argmax(vals[self.air_ix]))]
            d.ellipse([x-5,y-5,x+5,y+5],fill=col)
        d.line((517,11,517,266),fill=LINE,width=1)
        for j,(caption,value,col) in enumerate((
                ('腾空时长',f'{self.air} ms',INK),
                ('最大脚底净空',f'{self.peak_gap:.2f} mm',CLR),
                ('腾空时重心升幅峰值',f'{self.peak_rise:.2f} mm',RISE))):
            top=25+93*j
            write(d,545,top,caption,20,col,True)
            write(d,545,top+40,value,32,col,True)
        return im

    def panel(self,canvas,x,relative):
        i=self.start+relative
        airborne=0<=relative<self.air
        color=CLR if airborne else MUTED
        d=ImageDraw.Draw(canvas)
        d.rectangle((x,96,x+6,125),fill=INK)
        write(d,x+17,110,self.name,27,INK,True)
        write(d,x+181,111,f'仿真 {self.t[i]:.3f} s',21,MUTED)
        phase='离地前' if relative<0 else '腾空中' if airborne else '落地后'
        write(d,x+386,111,phase,21,color,True)
        write(d,x+752,111,f'地面支持力  {self.force[i]:.1f} N',21,INK,True,align='r')
        canvas.paste(self.world(i),(x,144))
        if airborne:
            d.rounded_rectangle((x+14,158,x+290,205),radius=6,fill=INK)
            write(d,x+30,181,f'当前净空   {self.gap[i]:.2f} mm',22,'#c2f3df',True)
        canvas.paste(self.chart,(x,623))
        if 0<=relative<=80:
            cx=x+self.xp(relative)
            d.line((cx,623+self.yp(5),cx,623+self.yp(-5)),fill=INK,width=2)
            if airborne:
                for v,c in ((self.gap[i],CLR),(self.rise[i],RISE)):
                    cy=623+self.yp(v)
                    d.ellipse([cx-6,cy-6,cx+6,cy+6],fill=c,outline=PAPER,width=2)


def draw(hops, relative):
    canvas=Image.new('RGB',(WIDTH,HEIGHT),PAPER)
    d=ImageDraw.Draw(canvas)
    d.rectangle([0,0,WIDTH,74],fill=INK)
    write(d,32,37,'SM30BL',31,'#b6f0db',True)
    d.line((199,17,199,55),fill='#50707b',width=2)
    write(d,224,37,'240°/s 目标变化率试验 · 非实机',27,'white',True)
    write(d,900,37,'MuJoCo',21,'#c3d5dc',align='r')
    write(d,1137,37,'相对离地时刻',22,'#c3d5dc',align='r')
    write(d,1318,37,('0' if relative==0 else f'{relative:+d}')+' ms',29,'white',True,align='r')
    write(d,1568,37,'0.1× 慢放',27,'#b6f0db',True,align='r')
    d.rectangle((0,72,(WIDTH-1)*(relative-BEGIN)/(END-BEGIN),75),fill='#60cdad')
    d.line((800,92,800,901),fill=LINE,width=1)
    for k,hop in enumerate(hops):
        hop.panel(canvas,32+784*k,relative)
    d.line((32,922,1568,922),fill=LINE,width=1)
    d.line((33,953,61,953),fill=CLR,width=4)
    write(d,74,953,'净空取所有脚中最低点到地面的距离',20,INK)
    d.line((544,953,572,953),fill=RISE,width=4)
    write(d,586,953,'重心位移从离地瞬间算起',20,INK)
    write(d,1568,953,'灰底标出腾空时段，曲线以 1 ms 采样',19,MUTED,align='r')
    write(d,32,987,'定机位同尺度回放，左、右分别按首次连续离地对齐。',16,MUTED)
    write(d,1568,987,'离地判据为所有脚净空为正且无地面支持力，连续至少 2 ms。',16,MUTED,align='r')
    return canvas


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--still',action='store_true')
    args=parser.parse_args()
    hops=[Hop(k) for k in KIND]
    MOVIE.parent.mkdir(exist_ok=True)
    spacing=round(1000*SPEED/FPS)
    stamps=range(BEGIN,END,spacing)
    assert abs(spacing*FPS-1000*SPEED)<1.e-9 and PREVIEW in stamps
    with ExitStack() as stack:
        for h in hops:
            h.open(stack)
        cover=draw(hops,PREVIEW)
        cover.save(MOVIE.with_suffix('.png'))
        if args.still:
            return
        writer=stack.enter_context(iio.get_writer(str(MOVIE),fps=FPS,codec='libx264',
            pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',
            output_params=['-crf','17','-movflags','+faststart']))
        for relative in stamps:
            im=cover if relative==PREVIEW else draw(hops,relative)
            writer.append_data(np.asarray(im))
    doc=dict(fps=FPS,frames=len(stamps),speed=SPEED,frame_spacing_ms=spacing,
             first_relative_ms=BEGIN,last_relative_ms=stamps[-1],still_relative_ms=PREVIEW,
             data={h.kind:h.stats for h in hops})
    MOVIE.with_suffix('.json').write_text(json.dumps(doc,indent=2)+'\n')
    print(MOVIE,len(stamps),FPS)

if __name__=='__main__':
    main()
