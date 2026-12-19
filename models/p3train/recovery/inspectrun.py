from search import *
def test(file,case,rate,dt,sk=5,savefile=None):
 m=load(dt=dt);d=setup(m,case);run(m,d,d.ctrl,2);a=np.array(read(file)['x'])
 out=[];end=0;u=path(a,d.ctrl,m,rate*.02*DEG,1.6)
 for j,t in enumerate(u):
  run(m,d,t,.02);out.append(d.qpos.copy())
  if j%sk==sk-1:
   print(j+1,*[round(v)for v in [1e3*d.qpos[2],np.arctan2(-rot(d.qpos[3:7])[0],rot(d.qpos[3:7])[2])/DEG,d.qvel[4]]],np.round(d.qpos[9:14]/DEG).astype(int),','.join(a.removeprefix('col_').replace('right','R').replace('left','L')for a in contacts(m,d)if '_sole'not in a)[:35])
 if savefile:np.savez(savefile,qpos=out)
if __name__=='__main__':test(sys.argv[1],sys.argv[2],int(sys.argv[3]),float(sys.argv[4]),int(sys.argv[5]))
