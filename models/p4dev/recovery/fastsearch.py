from newgains import *
import newgains as ng
def runfast(args):
 c,profile,dt,duration=args;m=ng.m
 m.opt.timestep=dt;d=mj.MjData(m);d.qpos[:]=ng.s[c].qpos;d.ctrl[:]=ng.s[c].ctrl
 count=round(.02/dt);N=round(duration*50);values=np.empty((N*count,14));i=0
 for tpl in profile:
  dur,slew,p,k,a,n,h=tpl
  goal=make(np.r_[p,k,a,n,h],m);goal[9]=DEG
  while i<N and i<dur*50:
   d.ctrl[:]+=np.clip(goal-d.ctrl,-slew*.02*DEG,slew*.02*DEG)
   for j in range(count):
    v=d.qvel[6:];sl=v/(73*2*np.pi/60)
    m.actuator_forcerange[:,0]=-.980665*np.clip((1+sl)*3,.0001,1.)
    m.actuator_forcerange[:,1]=.980665*np.clip((1-sl)*3,.0001,1.)
    mj.mj_step(m,d)
    z=values[i*count+j]
    z[0]=d.qfrc_constraint[2];z[1:6]=d.qpos[9:14]
    z[6:11]=d.qvel[8:13];z[11]=d.qvel[4];z[12]=d.qpos[2];z[13]=np.max(abs(d.actuator_force))
   i+=1
 P=values[:i*count,1:6]/DEG;V=abs(values[:i*count,6:11])
 peak=values[round(.1/dt):i*count,0].max();nms=round(.005/dt)
 sm=np.convolve(values[round(.1/dt):i*count,0],np.ones(nms)/nms,'valid').max()
 err=np.maximum(P-m.jnt_range[3:8,1]/DEG,m.jnt_range[3:8,0]/DEG-P).max()
 rate=V.max()
 return [c,profile,round(angle(d),2),round(d.qpos[2]*1e3,1),float(err.round(2)),float(rate.round(2)),round(peak),round(sm),round(P[:,3].min(),1),round(P[:,3].max(),1),round(P[:,4].min(),1),round(P[:,4].max(),1)]
if __name__=='__main__':
 rng=np.random.default_rng(679)
 def seg(d):
  return [d,rng.uniform(150,300),rng.uniform(-43,36),rng.uniform(-65,30),rng.uniform(-30,48),16,rng.uniform(-42,48)]
 cases=[]
 for _ in range(780):
  p=[seg(rng.uniform(.1,.22)),seg(rng.uniform(.28,.5)),seg(1.2)]
  p[1][6]=rng.uniform(35,48)
  p[2][6]=rng.uniform(25,46)
  cases.append(['prone',p,.002,.85])
 with Pool(3,initializer=start)as pool:
  out=list(pool.imap(runfast,cases))
  save(THIS/'v3.json',out)
  for j in sorted(out,key=lambda x:x[7]*.01+max(0,x[5]-7)*10+max(-3,x[4])*15)[:5]:print(j,flush=True)
