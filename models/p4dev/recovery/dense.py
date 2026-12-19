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
 return [c,profile,round(angle(d),2),round(d.qpos[2]*1e3,1),float(err.round(2)),float(rate.round(2)),round(peak),round(sm),round(P[:,3].min(),1),round(P[:,3].max(),1),round(P[:,4].min(),1),round(P[:,4].max(),1),np.mean(np.maximum(0.,-P[:,3]-37)**2),float(P[-1,3]),float((P[:,3] < -54.9).mean())]
