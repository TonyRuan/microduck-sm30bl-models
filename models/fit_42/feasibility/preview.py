"""Render at real time from MuJoCo samples, comparing bilateral motions and the verified gait."""
from poses import D,T,pose,cap,Path,np,mj,json
from verify_walk import replay
from render_walk import Image,ImageDraw,iio,txt,LEFT,RIGHT,INK,GRAY,PAPER,RULE
import tempfile

def trace(name):
    if name=='walk':
        p=T/'results/verified.npz'
        with np.load(p) as a:return {k:a[k] for k in ('t','qpos','torque_Nm','com','loads')}
    bend,nod,pan,period={'combo':(10,4,2,4),'deeper':(30,0,0,4),'quick':(30,0,0,.9)}[name]
    u=np.clip((np.arange(0,period+2,.02)-1)/period,0.,1.)
    ctrl=np.array([pose(bend*s/2,bend*s,nod*t,pan*t)['control_rad'] for s,t in zip(.5-.5*np.cos(u*2*np.pi),np.sin(2*np.pi*u)**3)])
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)
        np.savez_compressed(p/'ctrl.npz',ctrl=ctrl,dt=.02)
        r=replay(T/'model/scene.xml',p/'ctrl.npz',p/'probe',0)
        with np.load(p/'probe.npz') as a:
            h={k:a[k] for k in ('t','qpos','torque_Nm','com','loads')}
        if (D/'motions'/f'{name}.json').is_file():
            original=json.loads((D/'motions'/f'{name}.json').read_text())
            assert abs(original['max_abs_torque_Nm']-r['max_abs_torque_Nm'])<1e-9
        return h

def panel(view,at,h,title,sub,context):
    im=Image.new('RGB',(1136,608),PAPER)
    im.paste(Image.fromarray(view),(0,0))
    d=ImageDraw.Draw(im);x=666
    txt(d,(x,25),'MicroDuck   /   SM30BL     +     MuJoCo',19,GRAY)
    txt(d,(x,69),title,31)
    txt(d,(x,114),sub,20,GRAY)
    d.line((x,155,1107,155),fill=RULE,width=2)
    txt(d,(x,181),'膝关节扭矩绝对值',21)
    txt(d,(x+243,184),'模型上限  0.981 N·m',18,GRAY)
    y=318
    d.rectangle((x,y-91,x+440,y),fill='#f9faf6')
    d.line((x,y-91,x+440,y-91),fill='#bc7760',width=2)
    t=h['t'];k=max(0,at-1500)
    tau=np.abs(h['torque_Nm'][:,[3,13]])
    for i,(color,label) in enumerate([(LEFT,'左膝'),(RIGHT,'右膝')]):
        a=x+i*225
        pts=list(zip((x+440*(1+(t[k:at+1]-t[at])/1.5)).tolist(),(y-91*tau[k:at+1,i]/cap[3]).tolist()))
        if len(pts)>1:d.line(pts,fill=color,width=3)
        txt(d,(a,341),f'{label}    {tau[at,i]:.3f} N·m',20,color)
        txt(d,(a,376),f'脚底载荷  {h["loads"][at,i]:4.1f} N',17,GRAY)
    d.line((x,425,1107,425),fill=RULE,width=2)
    txt(d,(x,452),'本段完整动作的膝关节峰值',19,GRAY)
    txt(d,(x,487),f'{tau.max():.3f} N·m',31,LEFT if tau.max()<.98 else RIGHT)
    txt(d,(x,554),context,18,INK)
    d.rounded_rectangle((18,18,228,63),radius=10,fill='#122e30')
    txt(d,(32,30),f'仿真   {t[at]:05.2f} s    /    1×',19,'white')
    return im

if __name__=='__main__':
    spec=mj.MjSpec.from_file(str((T/'model/scene.xml').resolve()))
    spec.add_texture(name='sky',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.20,.30,.34],rgb2=[.55,.66,.67])
    m=spec.compile();m.vis.global_.offwidth=640;m.vis.global_.offheight=608
    m.vis.headlight.ambient[:]=.41;m.vis.headlight.diffuse[:]=.48;m.vis.headlight.specular[:]=.035
    m.vis.rgba.haze[:]=[.45,.54,.54,1];m.vis.rgba.fog[:]=[.45,.54,.54,1]
    d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
    cam.azimuth=122;cam.elevation=-10;cam.distance=.75
    fps=25
    scenes=[
        ('combo',.4,5.6,'01   点头、转头和屈膝','双脚支撑   /   目标屈膝 10°','按预设轨迹控制，叠加重力补偿'),
        ('deeper',.4,5.6,'02   两脚站定，缓慢下蹲','双脚支撑   /   目标屈膝 30°，往返 4 秒','超出现有步行训练角度，单独仿真'),
        ('quick',.3,2.7,'03   加快下蹲速度','双脚支撑   /   目标屈膝 30°，往返 0.9 秒','超出现有步行训练角度，单独仿真'),
        ('walk',4.0,9.,'04   左右脚交替行走','原步行策略   /   展示 20 秒中的 5 秒','20 秒全程约 31% 和 26% 的时间达到上限')]
    rows={}
    with mj.Renderer(m,height=608,width=640,max_geom=2200) as ren, iio.get_writer(str(D/'comparison.mp4'),fps=fps,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-movflags','+faststart']) as w:
        for name,start,end,title,sub,context in scenes:
            h=trace(name);rows[name]={'samples':len(h['t']),'peak_Nm':float(np.abs(h['torque_Nm']).max()),'knees_Nm':np.abs(h['torque_Nm'][:,[3,13]]).max(axis=0).tolist()}
            print(name,rows[name],flush=True)
            for frame in range(round((end-start)*fps)):
                i=round((start+frame/fps)*1000)
                d.qpos[:]=h['qpos'][i];mj.mj_forward(m,d)
                cam.lookat[:]=[h['com'][i,0] if name=='walk' else -.038,0,.211]
                ren.update_scene(d,camera=cam)
                ren.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
                ren.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
                im=panel(ren.render(),i,h,title,sub,context)
                w.append_data(np.array(im))
                if frame==round((end-start)*fps/2): im.save(D/'motions'/f'{name}.png')
    (D/'preview.json').write_text(json.dumps(rows,indent=2)+'\n')
