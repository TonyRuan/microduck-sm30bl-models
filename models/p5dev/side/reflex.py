from scan import *
def pretarget(m,z,s):
 lr,ly,lp,lk,la,hp,hk,n,h,u,v,mouth=z[:12]
 delta=np.array([ly,lr,lp,lk,la,n,h,u,v,mouth,0.,0.,-hp,-hk,0.])
 if s>0:
  delta=delta[[10,11,12,13,14,5,6,7,8,9,0,1,2,3,4]]
  delta[[0,1,2,3,4,7,8,10,11,12,13,14]]*=-1.
 return np.clip(m.key_ctrl[0]+delta*R,*m.actuator_ctrlrange.T)
def reflex(m,d,z,s):
 n=round(z[12]);stop=round(z[13]);end=round(z[14])
 ref=m.key_ctrl[0].copy();ref[9]=.5*R
 goal=pretarget(m,z,s)
 return np.vstack([seq(d.ctrl.copy(),goal,n),np.tile(goal,(max(0,stop-n),1)),seq(goal,ref,end),np.tile(ref,(20,1))])
def assess(m,d,z,s):
 u=reflex(m,d,z,s)
 o=trial(m,copy.copy(d),u)
 tilt=up(o[:,3:7]);jr=m.jnt_range[1:];err=np.maximum(jr[:,0]-o[:,7:22],o[:,7:22]-jr[:,1])/R
 err[:,9]-=.05;peak=err.max();k=np.argmax(err.max(axis=0));soft=np.maximum(0.,err.max(0)+np.array([.5]*5+[.5,.5,.4,.4,-.05]+[.5]*5))
 speed=np.max(abs(o[:,28:43]));force=np.convolve(o[:,58],np.ones(5)*.2,'valid').max();v=np.linalg.norm(o[-1,22:43])
 dist=min(np.linalg.norm(tilt[-1]-[.72,s*.63,-.29]),np.linalg.norm(tilt[-1]-[.984,0,-.18]))
 cost=90*dist+v*3+force*.14+speed*.4+o[:,58].max()*.015+np.sum(soft)*42+max(0,speed-7.64)*2+max(0,np.max(abs(np.diff(u,axis=0)))/R-5.5)*7
 return np.r_[cost,dist,speed,force,v,peak,k,tilt[-1],o[:,58].max()]
def run(s):
 m=build(XML);d0=setup(m,'fl'if s<0 else'fr')
 rng=np.random.default_rng(32834)
 lo=np.array([-8,-7,-15,-25,-18,-13,-21,-20,-20,-4,-5,1,6,15,10])
 hi=np.array([9,8,45,49,30,44,46,16,28,4,5,15,16,25,20])
 mu=(lo+hi)*.5;sd=(hi-lo)/3
 for j in range(16):
  pop=np.clip(mu+rng.normal(size=(30,len(mu)))*sd,lo,hi)
  all=[]
  for i,z in enumerate(pop):
   v=assess(m,d0,z,s);all.append(v[0])
   print(j,i,*np.round(v,5),*np.round(z,7),flush=True)
  elite=pop[np.argsort(all)[:6]];mu=.28*mu+.72*elite.mean(0)
  sd=np.maximum((hi-lo)*.03,.25*sd+.75*elite.std(0))
if __name__=='__main__':run(int(sys.argv[1]))
