"""Paired simulations, both clocks start at release. No state interpolation across trials."""
from render import *
def make(tags):
 spec=mj.MjSpec.from_file(str(D/'P6/simulation/seat.xml'))
 spec.add_texture(name='studio',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.12,.24,.31],rgb2=[.47,.62,.63])
 m=spec.compile();m.vis.global_.offwidth=640;m.vis.global_.offheight=512
 m.vis.rgba.haze[:]=[.37,.51,.53,1];m.vis.rgba.fog[:]=[.37,.51,.53,1];m.vis.map.fogstart=2.2;m.vis.map.fogend=7.;m.vis.map.zfar=45.
 m.vis.headlight.ambient[:]=.39;m.vis.headlight.diffuse[:]=.38;m.vis.headlight.specular[:]=.022
 d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
 names=dict(fr='右侧倾倒',fl='左侧倾倒',right='右侧卧',left='左侧卧',ff='前跌',fb='后跌',back='仰卧',prone='俯卧')
 def data(k,tag):
  src=D/('out/paired_'+k)
  cfg=json.loads((src/(tag+'.json')).read_text())
  q=np.load(src/(tag+'.npz'))['qpos']
  c=json.loads((src/(tag+'_cad.json')).read_text())
  return cfg,q,c
 with mj.Renderer(m,height=512,width=640,max_geom=2000)as ren,iio.get_writer(str(OUT/'comparison.mp4'),fps=25,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','19','-movflags','+faststart'])as wr:
  for n,tag in enumerate(tags):
   cases=[data(k,tag)for k in ('old','new')];a=cases[0][0];k=a['case']
   for i in range(313):
    ix=min(12499,max(0,i*40-1));t=i/25
    canvas=Image.new('RGB',(1280,720),BG);p=ImageDraw.Draw(canvas)
    def text(x,y,s,sz,color=INK):p.text((x,y),s,fill=color,font=font(sz),anchor='lt')
    p.rectangle((0,0,1280,76),fill=DARK)
    text(26,24,f"{n+1:02d}    /    {names[k]}     ·     相同扰动",26,'#ffffff')
    text(566,28,f"电池 {a['g']} g     摩擦 {a['mu']:.2f}     力矩 {a['ratio']*100:.1f}%     延迟 {a['lag']} ms",19,'#dcece5')
    text(1130,24,f'{t:5.2f} s',24,'#ffffff')
    for j,(cfg,q,cad) in enumerate(cases):
     x=640*j;d.qpos[:]=q[ix];mj.mj_forward(m,d)
     cx,cy=np.mean(q[max(0,ix-160):ix+161,:2],axis=0)
     cam.azimuth=dict(fr=48,right=56,back=121,fl=125).get(k,112);cam.elevation=-13;cam.distance=.91;cam.lookat[:]=[cx,cy,.182]
     ren.update_scene(d,camera=cam);scene=ren.scene
     scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0;scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0
     canvas.paste(Image.fromarray(ren.render()),(x,77))
     p.rectangle((x+17,94,x+205,133),fill=DARK if j else '#465658')
     text(x+30,105,('P6R    本轮训练' if j else 'P6B    原动作'),19,'#ffffff')
     done=cfg['getup']and t>2+cfg['settle']+1
     problem=any(any(f<=ix for f in ids)for ids in cad['other_hits'].values())
     if problem:msg='出现干涉，仅供诊断'
     elif done:msg='双脚持续站稳'
     elif t>=11.8 and not cfg['getup']:msg='未站稳'
     elif t<2:msg='释放与落地'
     elif t<cfg['turn_start']/50:msg='侧卧转仰卧'
     elif t<cfg['rise_start']/50:msg='错峰翻身'
     elif cfg['aborted']:msg='交接未通过，回退'
     else:msg='起身与平衡'
     text(x+26,607,msg,24,RED if problem or ('未' in msg)else GREEN if done else INK)
     text(x+403,611,f"躯干高度   {q[ix,2]*1000:.0f} mm",17,GREY)
    p.line((639,77,639,649),fill=BORDER,width=2)
    p.line((0,655,int(t*1280/12.48),655),fill=GREEN,width=4)
    text(27,677,f'P6B 结构    /    无护架    /    MuJoCo 仿真 1×    /    对比样本 {tag}',17,GREY)
    text(963,677,'仅限仿真  ·  禁止实机回放',18,RED)
    if i==266:canvas.save(OUT/(tag+'_pair.png'))
    wr.append_data(np.asarray(canvas))
if __name__=='__main__':make(sys.argv[1:])
