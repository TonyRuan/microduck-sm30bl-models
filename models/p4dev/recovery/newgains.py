from p4test import *
import itertools
def start():
 global m,s,bot,pix,ctrl
 m=mj.MjModel.from_xml_path(str(sim/'trainer.xml'))
 s={c:init(m,c)for c in ('ff','fb','prone','back')}
 ctrl=m.key_ctrl[0].copy()
 bot=Controller(m)
def run(args):
 c,x,dt,horizon=args
 m.opt.timestep=dt
 d=mj.MjData(m);d.ctrl[:]=s[c].ctrl;d.qpos[:]=s[c].qpos;bot.reset(d)
 count=round(.02/dt);N=round(horizon*50)
 values=np.empty((N*count,14))
 for i in range(N):
  if x:
   k,p,a,n,h,u=x
   if c in ('ff','fb'):bot.crouch[c]=stance(m,[ -12.7,p,k,a,-6.6,-.3])[1]
   else:
    if i<=u*50:
     goal=make(np.r_[p,k,a,n,h],m);goal[9]=DEG
     bot.i+=1
     bot.old+=np.clip(goal-bot.old,-4.2*DEG,4.2*DEG)
     d.ctrl[:]=bot.old
    else:d.ctrl[:]=bot.act(d)
  if not x or c in ('ff','fb'):d.ctrl[:]=bot.act(d)
  for j in range(count):
   v=d.qvel[6:];sl=v/(73*2*np.pi/60)
   m.actuator_forcerange[:,0]=-.980665*np.clip((1+sl)*3,.0001,1.)
   m.actuator_forcerange[:,1]=.980665*np.clip((1-sl)*3,.0001,1.)
   mj.mj_step(m,d)
   z=values[i*count+j]
   z[0]=d.qfrc_constraint[2];z[1:6]=d.qpos[9:14]
   z[6:11]=d.qvel[8:13];z[11]=d.qvel[4];z[12]=d.qpos[2];z[13]=np.max(abs(d.actuator_force))
 P=values[:,1:6]/DEG;V=abs(values[:,6:11])
 peak=values[round(.1/dt):,0].max();nms=round(.005/dt)
 sm=np.convolve(values[round(.1/dt):,0],np.ones(nms)/nms,'valid').max()
 err=np.maximum(P-m.jnt_range[3:8,1]/DEG,m.jnt_range[3:8,0]/DEG-P).max()
 rate=V.max()
 return [c,x,round(angle(d),2),round(d.qpos[2]*1e3,1),float(err.round(2)),float(rate.round(2)),round(peak),round(sm),round(P[:,3].min(),1),round(P[:,3].max(),1),round(P[:,4].min(),1),round(P[:,4].max(),1)]
if __name__=='__main__':
 cases=[]
 for c in ('ff','fb'):
  for k in range(-40,31,6):
   p=-27.9+.396*(k+36.9);a=12.7-p+k
   for h in [-11,0,11]:
    cases.append([c,[k,p+h,a-h,-6.6,-.3,.3],.001,3.5])
 for c in ('prone','back'):
  for n in ([-45] if c=='back'else[15]):
   for h in ([-46,-30]if c=='back'else [46,30]):
    for p,k in [(-33,-60),(-35,-24),(0,-18),(22,12),(-8,28)]:
     for u in (.32,.52,.7):
      cases.append([c,[k,p,20,n,h,u],.001,1.])
 with Pool(3,initializer=start)as pool:
  out=list(pool.imap(run,cases))
  save(THIS/'v2.json',out)
  for c in ['ff','fb','prone','back']:
   a=[j for j in out if j[0]==c]
   for j in sorted(a,key=lambda x:x[7]*.1+max(0,x[5]-7)*10+max(-3,x[4])*15 + (abs(x[2]+12.7)*20 if c in ('ff','fb')else 0))[:5]:print(j)
