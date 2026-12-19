from video import *
D=HERE.parent
p=D/'jump/raw/120_hold.npz'
q=dict(np.load(p)); k=q['clear'].min(1)*1000
flights=np.where(np.diff(np.r_[0,~q['contact']&(k>0),0]))[0].reshape(-1,2)
a,b=max(flights,key=lambda x:x[1]-x[0]);y=(q['com'][:,2]-q['com'][a,2])*1000
spec=mj.MjSpec.from_file(str(HERE/'balance.xml'))
spec.add_texture(name='sky',type=mj.mjtTexture.mjTEXTURE_SKYBOX,builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,width=64,height=192,rgb1=[.20,.30,.34],rgb2=[.55,.66,.67])
m=spec.compile();m.vis.global_.offwidth=640;m.vis.global_.offheight=640;m.vis.headlight.ambient[:]=.43;m.vis.headlight.diffuse[:]=.44
d=mj.MjData(m);cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
with mj.Renderer(m,height=640,width=640,max_geom=2000)as ren,iio.get_writer(str(D/'jump.mp4'),fps=25,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-movflags','+faststart']) as writer:
 for i in sorted(set(list(range(0,160,10))+list(range(160,440,2))+list(range(440,1040,10))+list(range(1040,2460,40)))):
  im=Image.new('RGB',(1280,640),PAPER);d.qpos[:]=q['qpos'][i];mj.mj_forward(m,d)
  for j in [0,1]:
   cam.azimuth=[108,91][j];cam.elevation=[-9,-2][j];cam.distance=[.9,.25][j];cam.lookat[:]=[[0,0,.224],[-.032,-.070,.017]][j]
   ren.update_scene(d,camera=cam);ren.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=0;ren.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION]=0
   part=ren.render()
   im.paste(Image.fromarray(part if not j else part[135:441,:,:]),(0 if not j else 640,0))
  pen=ImageDraw.Draw(im)
  def label(x,y,t,n,c=INK):pen.text((x,y),t,fill=c,font=font(n),anchor='lt')
  label(668,330,'P3   /   双足起跳     ·     120°/s    位置指令',24)
  label(667,376,f'{i:04d} ms     '+('双足腾空' if a<=i<b else ('准备起跳'if i<a else '着地回稳')),26,LEFT)
  label(1050,380,'× 0.05'if 160<=i<440 else '× 0.25' if i<1040 else '× 1.00',22,GRAY)
  label(668,432,'两脚最低点离地',20,GRAY);label(960,432,'质心离地后再升',20,GRAY)
  label(665,468,f'{max(0.,k[i]):.2f} mm',35,LEFT);label(959,468,(f'{y[i]:+.2f} mm'if a<=i<b else '—'),35,RIGHT)
  pen.line((668,530,1242,530),fill=RULE,width=2)
  label(668,550,f'主腾空段 {b-a} ms     最大净空 {k[a:b].max():.2f} mm     质心升幅 {y[a:b].max():.2f} mm',18)
  label(668,592,'自由基座仿真    /    图像按真实比例回放    /    未做实机试跳',18,GRAY)
  if i==int(round((a+b)/4))*2:im.save(D/'jump.png')
  writer.append_data(np.asarray(im))
print(a,b,k[a:b].max(),y[a:b].max())
