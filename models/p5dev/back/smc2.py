from newpath import *
import newpath as B
def seed(v):
 u=launch([int(v[0]),v[1],v[2]])
 a=rerun(u,40)
 return (current(),u[:40],a[:,:7].max(0),a[-1,8:])
def grow(arg):
 old,x=arg
 state,u,stats,_=old
 mj.mj_setState(E.m,E.d,state,st)
 a=solve(x)
 q=a[-1,8:]
 return current(),np.vstack([u,x]),np.maximum(stats,a[:,:7].max(0)),q
def grade(z):
 state,u,s,y=z
 t=len(u)
 goal=ev.a0[t-1,8:]
 p=max(0,y[10]-84)
 err=abs(y-goal)
 c=err[[0,1,2,3,4,6,7,8,10,11,12,13,14]]@np.array([1.4,1.2,.2,.12,2.,3.,1.,4.,.25,.13,.09,.07,.04])
 if t<=73:c+=-y[8]*6-y[0]*1.1-.12*y[3]
 return c+max(s[0]-8.25,0)*2+max(0,s[3]-.18)*35+155*s[4]+4*s[2]+max(0,s[5]-570)*.02+max(0,s[6]-200)*.03+max(0,y[10]-84)*2
def choose(vals,n=48):
 vals.sort(key=grade)
 out=[];centers=[]
 for v in vals:
  center=v[-1][[0,1,2,8,10,11,12,13,14]]/[4,2,4,.6,5,8,7,4,9]
  if centers and np.min(np.linalg.norm(np.array(centers)-center,axis=1))<.85:continue
  centers.append(center);out.append(v)
  if len(out)>=n:break
 return out
def perturb(z):
 t=len(z[1]);u=z[1][-1]
 x=B.u0[t:t+4].copy()
 w=rng.uniform(.05,1.2)
 diff=rng.normal(size=5)*[10,15,16,14,19]*RAD*w
 y=np.clip((u[2:7]-x[0,2:7]),-10*RAD,10*RAD)
 delta=(1.-np.arange(1,5)[:,None]/4)*y+np.arange(1,5)[:,None]/4*diff
 if t in [48,52,56,60]:
  delta[:,1]+=rng.uniform(-12,23)*RAD
  delta[:,2]+=rng.uniform(-5,27)*RAD
 x[:,2:7]+=delta;x[:,12:15]-=delta[:,:3]
 x[:,[0,1]]+=rng.normal(size=(1,2))*w*RAD*2;x[:,10:12]=-x[:,:2]
 x=np.clip(x,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
 return z,x
if __name__=='__main__':
 loadbase();rng=np.random.default_rng(9276)
 with Pool(3,initializer=loadbase)as pool:
  seeds=list(pool.map(seed,np.load('prelim.npy')))
  pop=choose(seeds,12)
  for j in range(13):
   args=[perturb(pop[rng.integers(0,len(pop))])for _ in range(720)]
   vals=list(pool.imap(grow,args,chunksize=7))
   pop=choose(vals)
   save(D/f'new{j}.json',[dict(score=grade(v),u=v[1],stats=v[2],obs=v[3])for v in pop[:32]])
   z=pop[0];print(j,len(z[1]),round(grade(z),1),np.round(z[2],2),np.round(z[-1][[0,1,2,8,10,11,12,13,14]],1),flush=True)
