from scan import *
orig=verify.Test
class Measured(orig):
 def __init__(self,*args):
  super().__init__(*args)
  m,d=self.model,self.data
  cfg(m,p)
  mj.mj_resetDataKeyframe(m,d,0);d.qvel[1]+=args[-1];mj.mj_forward(m,d);self.r.reset(d)
  self.up=d.xmat[1].reshape(3,3)[:,2].copy();self.origin=d.subtree_com[1].copy();self.step_count=0;self._measure()
  self.sid=[m.body(side+'_ankle_link').id for side in ('left','right')]
  self.hist=np.zeros((66000,2,7));self.k=0
 def advance(self,m,d):
  step(m,d)
  tmp=self.hist[self.k]
  for j,site in enumerate(self.site_ids):
   mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,site,self.spatial[j],0)
   ti=j*10+4
   tmp[j,4:]=d.actuator_velocity[ti],d.actuator_force[ti],(d.ctrl[ti]-d.actuator_length[ti])*12-.22*d.actuator_velocity[ti]
  for i,c in enumerate(d.contact):
   a,b=c.geom
   if self.ground not in (a,b):continue
   g=b if a==self.ground else a
   if g not in self.foot:continue
   j=self.foot[g];mj.mj_contactForce(m,d,i,self.buffer)
   f=max(0,self.buffer[0]);x,y,z=c.pos-d.site_xpos[self.site_ids[j]]
   wx,wy,wz,vx,vy,_=self.spatial[j]
   tmp[j,0]+=f
   tmp[j,1]+=f*math.hypot(vx+wy*z-wz*y,vy+wz*x-wx*z)
   tmp[j,2]+=f*(c.pos[0]-d.xpos[self.sid[j],0])
   tmp[j,3]=max(tmp[j,3],-c.dist)
  self.k+=1
def init_m(*args):
 global inst
 inst=Measured(*args);return inst
def tick(m,d):
 inst.advance(m,d)
step=mj.mj_step
def assess(opt):
 global p
 p=opt
 verify.Test=init_m;verify.save=lambda *arg:None;verify.np.savez_compressed=lambda *args,**kw:None
 mj.mj_step=tick
 with contextlib.redirect_stdout(open(os.devnull,'w')):
  v=verify.run(('balance','tuned',1.,0,.75,0.,0.),True)
 hist=inst.hist[:inst.k]
 force,slip,x,pen,rpm,tau,req=hist.transpose((2,0,1))
 sat=abs(tau)>.980664
 mask=force>3
 v.update(p=p,ank=sat.any(1).mean()*100,aa=max((tau**2).mean(0)**.5),ap=max(np.quantile(abs(req),.99,axis=0)),slip1k=(slip[mask]/force[mask]).mean()*1000,fslip=slip.sum()/force.sum()*1000,pen=pen.max()*1000,satbrake=(sat&(tau*rpm<0)).sum()/max(1,sat.sum()),fmax=force.max(),f99=np.quantile(force,.99),shock=100*(abs(rpm)>3).any(1).mean())
 return v
if __name__=='__main__':
 y=[json.loads(i) for i in open('phase4.jsonl')]
 cfgs=[[-10,0,2,.97,1],[-14.57,2.49,4.33,.97,1],[-9.52,2.68,4,.72,2],[-2,2,2,.97,2]]
 cfgs+=[x['p'] for x in sorted([x for x in y if x['sec']==6 and x['ds']>.355],key=lambda x:x['sat']+.1*x['slip'])[:6]]
 with mp.Pool(2) as w:
  for v in w.imap(assess,cfgs):
   print(json.dumps(v,default=lambda o:o.tolist()),flush=True)
