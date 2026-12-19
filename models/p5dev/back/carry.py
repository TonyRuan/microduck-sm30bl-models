from release9 import *
def pre():
 global state,ref0
 restore()
 ref0=np.load('candidate8.npz')['ctrl']
 mj.mj_setState(E.m,E.d,E.x0,st);solve(ref0[:46]);state=current()
def apply(v):
 q=ref0.copy()
 h,b,n,c,k,a,dy,dr=v
 q[46:int(b),6]=h*RAD
 q[46:int(b),5]=n*RAD
 q[int(b):int(c),6]=40*RAD
 q[int(b):int(c),5]=8*RAD
 q[50:62,3:5]+=np.array([k,a])*RAD
 q[50:62,13:15]-=np.array([k,a])*RAD
 q[50:66,:2]+=np.array([dy,dr])*RAD;q[50:66,10:12]=-q[50:66,:2]
 return np.clip(q,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def testCarry(v):
 q=apply(v)
 mj.mj_setState(E.m,E.d,state,st)
 a=solve(q[46:70],13.);p=a.max(axis=0);b=a[-1]
 return np.r_[p[:7],p[25],a[:,2].sum(),b[[8,9,10,16]],v]
if __name__=='__main__':
 rng=np.random.default_rng(6683)
 rows=rng.uniform([-34,51,-22,60,-11,-12,-2,-1],[17,60,17,68,12,12,3,3],(940,8))
 rows[:140,4:]=0
 with Pool(3,initializer=pre)as pool:
  res=list(pool.imap(testCarry,rows,chunksize=4))
  np.save('carry',np.array(res))
