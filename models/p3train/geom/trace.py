import sys
from pathlib import Path
G=Path(__file__).resolve().parent
sys.path.insert(0,str(G.parent/'recovery'))
from search import *
def runtrajectory(file,case,rate,dt):
 m=load(dt=dt);d=setup(m,case);run(m,d,d.ctrl,2);a=np.array(read(file)['x'])
 out=[];end=0;u=path(a,d.ctrl,m,rate*.02*DEG,1.2)
 for j,t in enumerate(u):
  run(m,d,t,.02);out.append(d.qpos.copy())
 np.savez(G/f'contact_{case}.npz',qpos=out)
if __name__=='__main__':
 for case in ('back','prone'):runtrajectory(G.parent/'recovery'/f'deep_{case}_260_18.json',case,260,.002)
