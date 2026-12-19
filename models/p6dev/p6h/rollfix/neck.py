from validate import *
class Relax(Tune):
 def enter(self,k,g):
  super().enter(k,g)
  if k=='roll':
   self.seq[:,5]+=self.trim_ang*RAD*np.interp(np.arange(140),[55,70,110,135],[0,1,1,0])
def sim(name,angle,b):
 d=loadstate(name+'init'); ag=Relax(m,d);ag.abort=False;ag.angle=angle;ag.trim_ang=b;ag.enter('roll',fwd(d.qpos[3:7]));ag.t=4
 info=[]
 for i in range(4,140):
  u,k=ag.act(d);d.ctrl[:]=u
  for j in range(20):
   limit(m,d);s=support({},d);mj.mj_step(m,d);info.append([u[5]/RAD,d.qpos[12]/RAD,d.actuator_force[5],*fwd(d.qpos[3:7])])
 x=np.array(info)
 return np.hstack([x[-1,3:],np.mean(x[:,2]**2)**.5]),x
if __name__=='__main__':
 y,a=sim('back',7.,0.);print(y)
 print(a[::180].round(3))
 for angle in (-20.,-10.,10.,20.):
  y,a=sim('back',7.,angle);print(angle,y.round(3))
