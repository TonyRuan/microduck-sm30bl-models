from catch6 import *
def init_catch():
 global cache
 restore();cache={}
def run_end(arg):
 idx,v,n,r,f=arg
 if idx not in cache:
  u=trajectory(v)
  mj.mj_setState(E.m,E.d,E.x0,st);a=solve(u[:70]);cache[idx]=current(),u
 state,u=cache[idx]
 mj.mj_setState(E.m,E.d,state,st)
 if f is None:
  z=buildcontrol((v,n,r,None))[70:151]
 else:
  ramp=motion([f],u[n-1]);q=ramp[-1];lim=np.arange(1,20)[:,None]*r*RAD*.02
  z=np.vstack([u[70:n],ramp,q+np.clip(E.ref-q,-lim,lim),np.tile(E.ref,(50,1))])
 a=solve(z);q=a[-1]
 crit=np.linalg.norm(q[4:10])+.6*abs(q[0])+abs(q[8]+12.7)+abs(q[9])+abs(q[10]-203.3)*.5
 return [idx,n,r,q[8],q[9],q[10],q[16],q[12],crit,*v]
if __name__=='__main__':
 x=np.load('rev2.npy');top=x[np.argsort(-x[:,10])[:31]]
 rng=np.random.default_rng(734)
 args=[(i,v[:10],int(rng.integers(72,83)),rng.uniform(115,480),None)for i,v in enumerate(top)for j in range(14)]
 with Pool(3,initializer=init_catch)as p:
  result=[]
  for z in p.imap(run_end,args,chunksize=5):
   result.append(z)
   if z[8]<6:print(np.round(z,2),flush=True)
   if len(result)%40==0:np.save('terminal',np.array(result))
 np.save('terminal',np.array(result))
