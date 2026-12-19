from rank import *
from reflex import reflex
def initial(m,c,pre=None,lag=0,roll=0.,extra=0.,drop=.002):
 d=setup(m,c,roll=roll,extra=extra,drop=drop)
 s=-1 if c in ('left','fl')else 1
 ref=m.key_ctrl[0].copy()
 if pre is not None:
  z=np.load('fall'+str(s)+'.npy')[pre]
  u=reflex(m,d,z,s)
  ref[9]=.5*R
  u=np.vstack([u,np.tile(ref,(100-len(u),1))])
 else:u=np.tile(ref,(100,1))
 o0=trial(m,d,u)
 return d,o0
def measure(m,d,z):
 goal=target(m,z[:10],1);ref=m.key_ctrl[0].copy();goal[9]=ref[9]=.5*R
 a,b,c=map(round,z[-3:])
 u=np.vstack([seq(d.ctrl.copy(),goal,a),np.tile(goal,(b,1)),seq(goal,ref,c),np.tile(ref,(27,1))])
 o=trial(m,copy.copy(d),u);v=score(m,o,1)
 jr=m.jnt_range[1:];err=np.maximum(jr[:,0]-o[:,7:22],o[:,7:22]-jr[:,1])/R;err[:,9]-=.06
 e=err.max(0)
 cost=100*np.linalg.norm(v[:3]-[.98389,0,-.17874])+v[-1]+max(0,v[6]-6.)+max(0,v[7]-55)*.06+np.maximum(0,e+np.r_[np.full(9,.3),.0,.3,.5,.3,.3,.3]).sum()*12+max(0,-v[4]-.05)*14.
 return o,np.r_[cost,e.max(),v]
def search(mode):
 m=build(XML);g=Guard(groups=True)
 ds=[initial(m,'fr',pre=p)[0]for p in [0,7,None]]
 for p in (*ds,initial(m,'right')[0]):print('#',up(p.qpos[3:7]).round(3),np.round(p.qpos[7:]/R,1).tolist(),flush=True)
 rng=np.random.default_rng(3293+mode)
 lo=np.array([0,-5,49,15,15,-6,3,-24,-5,-3,13,3,16])
 hi=np.array([9,6,75,55,67,34,18,7,5,6,27,21,32])
 mu=np.load('best1.npy')[0]
 sd=(hi-lo)/6.
 for j in range(10):
  pop=np.clip(mu+rng.normal(size=(30,len(mu)))*sd,lo,hi);cost=[]
  for i,z in enumerate(pop):
   o,v=measure(m,ds[mode],z);loss=v[0];secondary=0
   if loss<16:
    for q in o[::85,:22]:
     if g.contacts(q):loss+=35;break
   if loss<11:
    _,w=measure(m,ds[1-mode],z);secondary=w[0];loss+=min(40,secondary)*.6
   cost.append(loss)
   print(j,i,*np.round([loss,secondary,*v],5),*np.round(z,7),flush=True)
  elite=pop[np.argsort(cost)[:6]];mu=.2*mu+.8*elite.mean(0);sd=np.maximum((hi-lo)*.03,.25*sd+.75*elite.std(0))
if __name__=='__main__':search(int(sys.argv[1]))
