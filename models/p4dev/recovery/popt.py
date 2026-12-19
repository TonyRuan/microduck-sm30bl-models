from validate_recovery import *
from coach import pitch, side
def one(arg):
 idx,k,h,wt,delay,dt=arg
 profile=json.loads((ROOT/'v8.json').read_text())[idx][1]
 for cmd in profile:cmd[0]=np.ceil(cmd[0]*50)*.02
 cfg=json.loads((ROOT/'opts.json').read_text())
 cfg['prone']['fold']=profile;cfg['prone']['feedback'][0]=k;cfg['prone']['hip_offset']=h
 m=build(battery_g=wt);m.opt.timestep=dt;d=setup(m,'prone')
 bot=Controller(m,gains=cfg);bot.reset(d)
 count=round(.02/dt);N=round(4.2*50);values=np.empty((N*count,18));i=0
 for i in range(N):
  goal=bot.act(d)
  for j in range(count):
   if j==round(delay*.001/dt):d.ctrl[:]=goal
   v=d.qvel[6:];sl=v/WMAX
   m.actuator_forcerange[:,0]=-TMAX*np.clip((1+sl)*3,.0001,1.)
   m.actuator_forcerange[:,1]=TMAX*np.clip((1-sl)*3,.0001,1.)
   mj.mj_step(m,d)
   z=values[i*count+j]
   z[0]=d.qfrc_constraint[2];z[1:6]=d.qpos[9:14]
   z[6:11]=d.qvel[8:13];z[11]=d.qvel[4];z[12]=d.qpos[2];z[13]=np.max(abs(d.actuator_force));z[14]=d.qpos[16];z[15:18]=d.qpos[19:22]
  if bot.phase=='rise':break
 P=values[:(i+1)*count,1:6]/RAD;V=abs(values[:(i+1)*count,6:11]);L=values[:(i+1)*count,0]
 peak=L.max();nms=round(.005/dt)
 sm=np.convolve(L,np.ones(nms)/nms,'valid').max()
 err=np.maximum(P-m.jnt_range[3:8,1]/RAD,m.jnt_range[3:8,0]/RAD-P).max()
 rate=V.max();mouth=values[:(i+1)*count,14].min()/RAD
 return [idx,k,h,wt,delay,dt,round(pitch(d),2),round(d.qpos[2]*1e3,1),float(err.round(2)),float(rate.round(2)),round(peak),round(sm),round(P[:,3].min(),1),round(P[:,3].max(),1),round(P[:,4].min(),1),round(P[:,4].max(),1),round(mouth,3),bot.phase]
if __name__=='__main__':
 args=[(i,k,0,235,0,.001)for i in range(15)for k in (14,26)]
 with Pool(3)as pool:
  out=list(pool.imap(one,args));save(ROOT/'v6.json',out)
  for v in sorted(out,key=lambda q:q[11]+max(q[8]+2,0)*20+max(q[9]-7,0)*60+abs(q[16])*250+(200 if q[-1]!='rise' else 0))[:6]:print(v)
