"""Side-by-side MuJoCo replay of the two saved robot trajectories.

Run "python render.py --task walk" from the comparison directory.
Custom examples: --task turn --start 3 --end 10, --task push --speed 0.5.
Requires the simulation environment plus Pillow, imageio, imageio-ffmpeg
and a Chinese font (Hiragino Sans GB, Noto Sans CJK, or Microsoft YaHei).
"""
import argparse
from contextlib import ExitStack
from functools import lru_cache
import hashlib
import json
import warnings
from pathlib import Path

import imageio.v2 as iio
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
WIDTH, HEIGHT = 1600, 912
VIEW_W, VIEW_H = 752, 464
PAPER, INK, MUTED, LINE = '#f5f6f2', '#112c37', '#4c626f', '#c6d1d1'
AQUA, GOLD, ALERT = '#007d76', '#af5916', '#b43b2e'
NAMES = ('biped', 'quad')
TITLES = {'walk': '直行', 'turn': '左转', 'turn_r': '右转', 'push': '左向扰动', 'push_r': '右向扰动', 'stop': '走停切换',
          'fast': '加速', 'stand': '站立', 'slow': '慢走'}
FONTS = [
    ('/System/Library/Fonts/Hiragino Sans GB.ttc', 0, 2),
    ('/System/Library/Fonts/STHeiti Medium.ttc', 1, 1),
    ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', 2, 2),
    ('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc', 0, 0),
    ('C:/Windows/Fonts/msyh.ttc', 0, 0),
]
LATIN = [
    ('/System/Library/Fonts/HelveticaNeue.ttc', 0, 1),
    ('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 0, 0),
    ('C:/Windows/Fonts/arial.ttf', 0, 0),
]


@lru_cache(None)
def font(size, heavy, latin):
    for path, regular, bold in ((LATIN + FONTS) if latin else FONTS):
        if Path(path).is_file():
            return ImageFont.truetype(path, size=size, index=bold if heavy else regular)
    raise OSError('Please install Noto Sans CJK or add the local font path to render.py')


def write(d, x, y, value, size, color=INK, heavy=False, align='l'):
    face = font(size, heavy, value.isascii() or all(ord(ch)<256 for ch in value))
    d.text((x, y), value, fill=color, font=face, anchor=align + 'm')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def marker(scene, size, xyz, color):
    if scene.ngeom >= scene.maxgeom:
        raise ValueError('Too many geometry annotations')
    mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_BOX,
                   np.asarray(size), np.asarray(xyz), np.eye(3).ravel(), np.asarray(color, dtype=np.float32))
    scene.ngeom += 1


def load_model(path):
    """Visual-only changes are confined to the in-memory replay."""
    spec = mj.MjSpec.from_file(str(path.resolve()))
    if not any(s.type == mj.mjtTexture.mjTEXTURE_SKYBOX for s in spec.textures):
        spec.add_texture(name='stage_sky', type=mj.mjtTexture.mjTEXTURE_SKYBOX,
                         builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,
                         width=64, height=192, rgb1=[.17,.24,.30], rgb2=[.54,.62,.65])
    spec.worldbody.add_light(name='key', pos=[.4,-.3,1.5], dir=[-.4,.3,-1.5],
                             type=mj.mjtLightType.mjLIGHT_DIRECTIONAL, castshadow=True,
                             diffuse=[.415,.415,.415], specular=[.04,.04,.04])
    model = spec.compile()
    model.vis.global_.offwidth, model.vis.global_.offheight = VIEW_W, VIEW_H
    model.vis.global_.fovy = 42
    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = .47
    model.vis.headlight.diffuse[:] = .51
    model.vis.headlight.specular[:] = .03
    model.vis.rgba.haze[:] = [.36,.45,.52,1]
    model.vis.rgba.fog[:] = [.36,.45,.52,1]
    model.vis.map.fogstart = .6
    model.vis.map.fogend = 3.3
    # Fix the rendering illumination so the two camera views remain comparable.
    model.light_active[:-1] = 0
    model.vis.quality.shadowsize = 2048
    model.vis.map.shadowclip = 1.3
    floor = model.geom('ground')
    floor.matid[:] = -1
    floor.rgba[:] = [.25,.335,.395,1]
    return model


class Track:
    def __init__(self, name, args):
        self.name = name
        self.key = NAMES.index(name)
        self.label = ('轻量双足', '四足机器狗')[self.key]
        self.color = (AQUA, GOLD)[self.key]
        self.legs = (('左脚','右脚'), ('左前','右前','左后','右后'))[self.key]
        self.scene = HERE / name / 'scene.xml'
        self.source = args.results / name / (args.task + '.npz')
        self.model = load_model(self.scene)
        self.data = mj.MjData(self.model)
        self.camera = mj.MjvCamera()
        mj.mjv_defaultCamera(self.camera)
        self.camera.azimuth = args.azimuth
        self.camera.elevation = args.elevation
        self.camera.distance = args.distance
        self.camera_height = args.height
        doc = self.source.with_suffix('.json')
        summary = json.loads(doc.read_text()) if doc.is_file() else {}
        known_hash = summary.get('files',{}).get('scene.xml')
        if known_hash and digest(self.scene)!=known_hash:
            warnings.warn(f'The saved scene hash for {name} differs from the current XML.')
        self.cap = args.cap or float(summary.get('cap_Nm',.980665))
        self.reason = {'tilt':'倾角超限', 'height':'高度过低', 'body_ground':'机体触地',
                       'sim_error':'仿真异常'}.get(summary.get('reason'),'轨迹结束')
        self.config = summary.get('config',{})
        self.frozen = None
        with np.load(self.source, allow_pickle=False) as data:
            self.t, self.q, self.com, self.loads, tau = [
                np.asarray(data[k], dtype=float) for k in ('t','qpos','com','loads','tau')]
            self.along = data['along'] if 'along' in data else self.com[:,0]-self.com[0,0]
            self.yaw = np.degrees(data['yaw']) if 'yaw' in data else None
            self.goal_yaw = np.degrees(data['goal_yaw']) if 'goal_yaw' in data else None
            self.command = data['command'] if 'command' in data else None
        if (self.t.ndim!=1 or not self.t.size or np.any(np.diff(self.t)<=0)
                or not np.all(np.isfinite(self.t))):
            raise ValueError(f'{self.source} needs increasing finite timestamps')
        for a, n in zip((self.q,self.com,self.loads,tau),
                        (self.model.nq,3,len(self.legs),self.model.nu)):
            if a.shape != (len(self.t),n) or not np.isfinite(a).all():
                raise ValueError(f'{self.source} expected finite {(len(self.t),n)}, got {a.shape}')
        self.peak = np.max(np.abs(tau), axis=1)
        self.metadata = {'model_sha256': digest(self.scene), 'trace_sha256': digest(self.source),
                         'mass_kg': float(self.model.body_mass.sum()),
                         'first_s': float(self.t[0]), 'last_s': float(self.t[-1]),
                         'frames': len(self.t), 'n_actuators': self.model.nu}

    def open(self, stack):
        self.renderer = stack.enter_context(
            mj.Renderer(self.model, height=VIEW_H, width=VIEW_W, max_geom=2300))

    def view(self, i):
        self.data.qpos[:] = self.q[i]
        # Only the camera tracks the COM. The ground and all ticks stay in world space.
        t = self.t[i]
        lo,hi = np.searchsorted(self.t, [t-.23, t+.23])
        cx,cy = self.com[lo:hi,:2].mean(0)
        self.camera.lookat[:] = [cx,cy,self.camera_height]
        self.model.light_pos[-1,:2] = [cx+.4,cy-.3]
        mj.mj_forward(self.model, self.data)
        self.renderer.update_scene(self.data, camera=self.camera)
        scene = self.renderer.scene
        scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
        scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 1
        # World-aligned ten-centimetre grid plus long ticks at half-metre intervals.
        thin = [.304,.387,.45,1]
        thick = [.384,.455,.512,1]
        bright = [.87,.93,.93,1]
        gx,gy = int(round(10*cx)), int(round(10*cy))
        for ix in range(gx-21,gx+22):
            marker(scene, [.00066,2.25,.00009], [.1*ix,.1*gy,.00016], thin if ix%5 else thick)
            for side in (-1,1):
                marker(scene,[.0019,.019 if ix%5==0 else .008,.00007],
                       [ix*.1,side*.20,.00028],bright)
        for iy in range(gy-21,gy+22):
            marker(scene, [2.25,.00066,.00009], [.1*gx,.1*iy,.00016], thin if iy%5 else thick)
        return Image.fromarray(self.renderer.render())

    def paint(self, canvas, d, timestamp, scale):
        i = int(np.clip(np.searchsorted(self.t,timestamp+1e-7,side='right')-1,0,len(self.t)-1))
        ended = timestamp > self.t[-1] + 1e-6
        early = timestamp < self.t[0]-1e-6
        x = 32 + self.key*784
        right = x+VIEW_W
        d.rectangle((x,96,x+6,126),fill=self.color)
        write(d,x+20,111,self.label,28,INK,True)
        write(d,x+197,113,f'{self.model.nu} 轴   /   {self.metadata["mass_kg"]:.2f} kg',21,MUTED)
        write(d,right-154,113,'沿程位移' if self.config.get('turn') else '前向位移',20,MUTED,align='r')
        dx = self.along[i]
        write(d,right,111,f'{dx:+.3f} m' if abs(dx)>=.0005 else '0.000 m',29,self.color,True,'r')
        if self.frozen is None:
            view = self.view(i)
            if i == len(self.t)-1:
                self.frozen = view
        else:
            view = self.frozen
        canvas.paste(view,(x,144))
        if ended or early:
            msg = (self.reason if ended else '轨迹始于')+f'   {self.t[i]:.2f} s'
            d.rounded_rectangle([x+15,158,x+253,203],radius=6,fill=INK)
            write(d,x+29,180,msg,22,'white',True)
        elif self.config.get('turn') and self.yaw is not None and self.goal_yaw is not None:
            d.rounded_rectangle([x+15,158,x+310,202],radius=6,fill=INK)
            write(d,x+29,180,f'航向 {self.yaw[i]:+.1f}°    目标 {self.goal_yaw[i]:+.1f}°',20,'white',True)
        d.line((x+407,636,x+407,823),fill=LINE,width=1)
        # Peak absolute motor torque per recorded simulation interval, in N·m.
        write(d,x,651,'全轴扭矩峰值',21,INK,True)
        p = self.peak[i]
        write(d,x+379,651,f'{p:.3f} N·m' if i>0 else '—',25,ALERT if p>=self.cap-1e-6 else self.color,True,'r')
        top,bottom = 690,792
        x0, x1 = x+1, x+374
        d.rectangle([x0,top,x1,bottom],fill='#e8edeb')
        d.line((x0,top,x1,top),fill='#cb685b',width=2)
        d.line((x0,(top+bottom)/2,x1,(top+bottom)/2),fill=LINE,width=1)
        first = max(1,np.searchsorted(self.t,self.t[i]-2.))
        xs = x1+(x1-x0)*(self.t[first:i+1]-self.t[i])/2
        ys = bottom - np.clip(self.peak[first:i+1]/self.cap,0,1)*(bottom-top)
        pts = list(zip(xs,ys))
        if len(pts)>1:
            d.line(pts,fill=self.color,width=3,joint='curve')
        if i>0:
            d.ellipse((x1-5,ys[-1]-5,x1+5,ys[-1]+5),fill=self.color)
        write(d,x0,817,'近 2 秒',17,MUTED)
        write(d,x1,817,'当前',17,MUTED,align='r')
        write(d,x+437,651,'足底载荷',21,INK,True)
        write(d,right,651,'N',20,MUTED,align='r')
        for a,(leg,value) in enumerate(zip(self.legs,self.loads[i])):
            yy=694+int((a+.5)*132/len(self.legs)-12)
            write(d,x+437,yy,leg,19,MUTED)
            bar=x+501
            frac=float(np.clip(value/scale,0,1))
            d.rounded_rectangle((bar,yy-6,bar+174,yy+6),radius=5,fill='#dce3e1')
            if frac>0.002:
                d.rounded_rectangle((bar,yy-6,bar+round(174*frac),yy+6),radius=4,fill=self.color)
            write(d,right,yy,f'{value:.1f}',22,INK,True,'r')
        return i,ended or early


def compose(tracks, args, stamp, begin, end, load_max, title):
    canvas=Image.new('RGB',(WIDTH,HEIGHT),PAPER)
    d = ImageDraw.Draw(canvas)
    d.rectangle([0,0,WIDTH,75],fill=INK)
    write(d,31,37,'SM30BL',32,'#b6f0db',True)
    d.line((204,18,204,55),fill='#51707a',width=2)
    write(d,230,37,title,29,'white',True)
    cfg = tracks[0].config
    if cfg.get('push'):
        a = cfg['at']
        text = f'{a:.1f} s 施加侧向扰动'
        if a<=stamp<a+.1:
            text = '正在施加侧向扰动'
        elif stamp>=a+.1:
            text = f'扰动结束后 {stamp-a-.1:.2f} s'
    elif cfg.get('speed'):
        v = 0. if cfg.get('stop') and 5.<=stamp<8. else cfg['speed']
        text = f'目标速度  {v:.2f} m/s'
    else:
        text = ''
    if text:
        write(d,920,38,text,21,'#b6f0db',align='r')
    write(d,WIDTH-406,38,'MuJoCo   /   同步回放',21,'#c2d8da',align='r')
    write(d,WIDTH-291,38,f'{args.speed:g}×',24,'#b6f0db',True,'r')
    write(d,WIDTH-32,38,f'{stamp:05.2f} / {end:.2f} s',25,'white',True,'r')
    d.rectangle((0,73,round((WIDTH-1)*(stamp-begin)/(end-begin)),76),fill='#5acaac')
    d.line((800,98,800,826),fill=LINE,width=1)
    rows = [tr.paint(canvas,d,stamp,load_max) for tr in tracks]
    d.line((32,845,1568,845),fill=LINE,width=1)
    write(d,32,876,'地面网格  10 cm      /      两侧相同视角及比例',19,MUTED)
    d.line((665,875,694,875),fill=ALERT,width=3)
    write(d,711,876,f'模型扭矩上限  {args.cap:.3f} N·m',19,MUTED)
    write(d,1568,876,'每 20 ms 取各关节绝对扭矩的最大值',19,MUTED,align='r')
    return canvas,rows


def render(args):
    tracks = [Track(k,args) for k in NAMES]
    if not np.isclose(tracks[0].cap, tracks[1].cap):
        raise ValueError('The two runs have different actuator limits.')
    args.cap = tracks[0].cap
    title = args.title or ('基准控制器   /   '+TITLES.get(args.task,args.task))
    begin=max(0.,args.start)
    last=max(tr.t[-1] for tr in tracks)
    end=last if args.end is None else min(args.end,last)
    if begin>=end or args.speed<=0 or args.fps<=0:
        raise ValueError('Select a positive playback speed and a non-empty time interval')
    output = args.output or HERE/'media'/f'{args.task}.mp4'
    output.parent.mkdir(parents=True,exist_ok=True)
    load_max=max(5.,5*np.ceil(max(tr.loads.max() for tr in tracks)/5))
    n=max(1,round((end-begin)*args.fps/args.speed))
    stamps=np.arange(n)*args.speed/args.fps+begin
    if args.still is not None:
        stamps=[float(np.clip(args.still,begin,end))]
    best,cover,cover_time=-np.inf,None,None
    with ExitStack() as stack:
        for tr in tracks:
            tr.open(stack)
        if args.still is None:
            writer=stack.enter_context(iio.get_writer(
                str(output),fps=args.fps,codec='libx264',pixelformat='yuv420p',macro_block_size=1,
                ffmpeg_log_level='error',output_params=['-crf','18','-movflags','+faststart']))
        for stamp in stamps:
            im,rows=compose(tracks,args,stamp,begin,end,load_max,title)
            if args.still is None:
                writer.append_data(np.asarray(im))
            # Use a real frame with changes in contact and populated traces on both sides.
            score = sum(float(np.ptp(tr.loads[j]))/max(1.,tr.loads[j].sum())
                        - 6*stopped for tr,(j,stopped) in zip(tracks,rows))
            center = .47 if args.task.startswith('turn') else .45
            score -= 3*(stamp<begin+2.) + .7*abs((stamp-begin)/(end-begin)-center)
            if args.task.startswith('turn'):
                score -= 0.5 * (stamp<7.5 or stamp>11.0)
            # Show a balanced, legible landing; avoid frames with impact spikes.
            if max(np.max(tr.loads[j]) for tr,(j,_) in zip(tracks,rows)) > 40:
                score -= 1
            if score>best:
                best,cover,cover_time=score,im,float(stamp)
    cover.save(output.with_suffix('.png'))
    if args.still is None:
        metadata = dict(task=args.task,title=title,start_s=begin,end_s=float(end),
                        fps=args.fps,frames=n,speed=args.speed,cover_s=cover_time,
                        load_scale_N=float(load_max),cap_Nm=args.cap,
                        trajectories={tr.name:tr.metadata for tr in tracks})
        output.with_suffix('.json').write_text(json.dumps(metadata,indent=2,ensure_ascii=False)+'\n')
        print(f'{output}   {n} frames at {args.fps} fps   cover at {cover_time:.2f}s')


if __name__ == '__main__':
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('--task',default='walk')
    arg.add_argument('--title')
    arg.add_argument('--results',type=Path,default=HERE/'results')
    arg.add_argument('--output',type=Path)
    arg.add_argument('--start',type=float,default=0.)
    arg.add_argument('--end',type=float)
    arg.add_argument('--fps',type=int,default=50)
    arg.add_argument('--speed',type=float,default=1.)
    arg.add_argument('--cap',type=float,help='Torque cap in Nm, read from the adjacent JSON by default')
    arg.add_argument('--azimuth',type=float,default=118.)
    arg.add_argument('--elevation',type=float,default=-17.)
    arg.add_argument('--distance',type=float,default=.64)
    arg.add_argument('--height',type=float,default=.12)
    arg.add_argument('--still',type=float,help='Only export a PNG at the specified simulation time')
    render(arg.parse_args())
