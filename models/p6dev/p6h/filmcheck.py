from prepare import *
import imageio_ffmpeg as f,subprocess
exe=f.get_ffmpeg_exe()
(D/'clips.txt').write_text("file 'nominal_0.mp4'\nfile 'nominal_1.mp4'\n")
subprocess.run([exe,'-loglevel','error','-y','-f','concat','-safe','0','-i','clips.txt','-c','copy','-movflags','faststart','getups.mp4'],cwd=D,check=True)
for f0,n in [('getups.mp4',424),('derating.mp4',212)]:
 k=f.count_frames_and_secs(str(D/f0));print(f0,k);assert k[0]==n
 subprocess.run([exe,'-v','error','-xerror','-i',f0,'-f','null','-'],cwd=D,check=True)
