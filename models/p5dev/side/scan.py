from fast import *
import copy
R=np.pi/180.
def target(m,z,sign):
 lowroll,lowyaw,lp,lk,hp,hk,n,h,u,v=z
 delta=np.array([lowyaw,lowroll,lp,lk,0,n,h,u,v,.03,0,0,-hp,-hk,0])
 if sign==1:
  delta=delta[[10,11,12,13,14,5,6,7,8,9,0,1,2,3,4]]
  delta[[0,1,2,3,4,7,8,10,11,12,13,14]]*=-1.
 return np.clip(m.key_ctrl[0]+delta*R,*m.actuator_ctrlrange.T)
def seq(theta0,theta1,steps):
 a=np.minimum(np.arange(1,steps+1)/steps,1.)
 return theta0+(theta1-theta0)*a[:,None]
def score(m,q,sign):
 tilt=up(q[:,3:7]);jr=m.jnt_range[1:]
 err=np.maximum(jr[:,0]-q[:,7:22],q[:,7:22]-jr[:,1])/R
 above=np.maximum(0,err-.2)
 return np.array([*tilt[-1],np.max(tilt[:,0]),np.min(tilt[:,1]*sign),above.max(),np.max(np.abs(q[:,28:43])),np.convolve(q[:,58],np.ones(5)*.2,'valid').max(),np.linalg.norm(q[-1,22:43])])
def start(s):
 m=build(XML);d,o=rested(m,'left'if s<0 else'right')
 return m,d
if __name__=='__main__':
 s=int(sys.argv[1]);m,d=start(s)
 rng=np.random.default_rng(420);ref=m.key_ctrl[0]
 for i in range(600):
  z=rng.uniform([-10,-9,-17,-37,-14,-37,-26,-25,-6,-6],[10,10,102,78,110,78,20,42,4,6])
  if i%2==0:z[4]=rng.uniform(55,110)
  if i%5==0:z[0]=8
  goal=target(m,z,s);steps=rng.integers(10,29)
  y=trial(m,copy.copy(d),np.r_[seq(ref,goal,steps),[goal]*10]);v=score(m,y,s)
  print(i,steps,*np.round(v,4),*np.round(z,4),flush=True)
