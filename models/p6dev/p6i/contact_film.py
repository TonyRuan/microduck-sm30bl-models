from replay import *
import imageio_ffmpeg as ff,subprocess
def draw(t,jobs,data,ren,d,m,speed):
 im=Image.fromarray(frame(t,jobs,data,ren,d,m,True))
 pen=ImageDraw.Draw(im)
 def label(x,y,text,size=19,col='white'):pen.text((x,y),text,font=font(size),anchor='lt',fill=col)
 pen.rectangle((0,38,814,76),fill=dark);label(21,44,'俯卧撑起   /   只改变膝关节的数值限位支撑',22)
 pen.rectangle((850,0,1224,76),fill=dark);label(879,20,'速度  '+speed,18,mint);label(1070,21,'%06.3f s'%t,24)
 for j,k in enumerate(jobs):
  x=8+608*j
  z=data[k];i=min(18499,max(0,round(1000*t)-1))
  peak=z['peak'][i]
  pen.rounded_rectangle((x+8,93,x+231,131),7,fill=dark)
  label(x+20,101,'保留 50° 数值限位' if j==0 else '取消 50° 数值限位',20)
  pen.rounded_rectangle((x+10,414,x+282,454),7,fill=dark)
  label(x+20,422,'最大屈角  %.2f°'%peak,20,('#ffbc89' if peak>50.01 else mint))
  if peak>51.52925:
   pen.rounded_rectangle((x+292,414,x+586,454),7,fill='#913c25')
   label(x+314,422,'已触及实体干涉角',19)
 pen.rectangle((0,522,1224,570),fill=dark)
 label(20,536,'角度按两膝屈曲方向取大值。右侧保留几何碰撞，触及干涉角后的运动仅供诊断。下条为颈俯仰近 200 ms 输出 RMS。',17,mint)
 return np.asarray(im)
if __name__=='__main__':
 m=init();d=mj.MjData(m)
 js=['prone_50','prone_56'];data={}
 for n,a in zip(js,['nominal','sensitivity']):
  base=H/f'out/{a}_new'
  with np.load(base/'prone.npz') as p:data[n]={k:p[k]for k in ('com','qpos','torque')}
  data[n]['pass']=read(base/'prone.json')['getup']
  data[n]['peak']=np.maximum.accumulate((np.degrees(data[n]['qpos'][:,[10,20]])*[1,-1]).max(1))
 video=D/'knee_support.mp4'
 with mj.Renderer(m,height=380,width=600,max_geom=2400)as ren, iio.get_writer(video,fps=20,codec='libx264',pixelformat='yuv420p',macro_block_size=1,ffmpeg_log_level='error',output_params=['-crf','18','-threads','2','-movflags','+faststart']) as wr:
  for start,end,step,rate in [(2.,3.2,.05,'1 ×'),(3.2,3.32,.002,'1/25 ×'),(3.32,4.32,.0125,'1/4 ×'),(4.32,7.32,.05,'1 ×')]:
   for j in range(round((end-start)/step)):
    t=start+j*step;a=draw(t,js,data,ren,d,m,rate)
    wr.append_data(a)
    if abs(t-3.28)<.00001:Image.fromarray(a).save('knee_frame.png')
 print(ff.count_frames_and_secs(str(video)),flush=True)
 subprocess.run([ff.get_ffmpeg_exe(),'-v','error','-xerror','-i',video,'-f','null','-'],check=True)
