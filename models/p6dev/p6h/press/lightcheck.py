from fit import *
def get_start(name):
 m,p,d=setupjob({'case':name});c=Controller(m,d)
 for i in range(860):
  a=copy.deepcopy(c)if c.phase=='rise' and c.t-c.start==40 else None
  u,k=c.act(d)
  if a is not None:return m,p,d,a
  step(m,p,d,u[None,:])
 return None
def init2():
 global configs
 configs={n:get_start(n)for n in ['prone','ff','left','fb']}
def simulate(prefix,dx,trace=False):
 m,p,st,a=prefix
 c=copy.deepcopy(a);d=copy.copy(st);traj=[];zz=[];u0=[]
 for j in range(115):
  u,k=c.act(d)
  if j<52:u=np.clip(u+dx[j],*m.actuator_ctrlrange.T)
  z,t,q=step(m,p,d,u);zz.append(z);traj.append(t[0]);u0.append(u)
 z=np.vstack(zz);t=np.stack(traj);g=gravity(t);head=np.convolve(z[:,6],np.ones(5)/5,'valid').max()
 if trace:print(np.c_[t[::5,2],g[::5,0],t[::5,26],t[::5,9:12]/RAD].round(2))
 return np.array([min(g[-10:,2]),g[-1,0],g[-1,1],t[-1,2],t[-1,26],head,z[:,:4].max(),z[:,11].max(),z[:,9].mean()])
def evaluate(x):
 return np.stack([simulate(v,action(x))for v in configs.values()if v is not None])
if __name__=='__main__':
 f=np.load('light.npz');ys=f['Y'];xs=f['X'];best=np.argsort(ys[:,0]+ys[:,5]*80+ys[:,7]*20)[:20]
 with Pool(4,initializer=init2)as pool:
  out=[]
  for i,u in zip(best,pool.imap(evaluate,xs[best])):
   print(i,ys[i,0].round(1),u[:,0].round(2),u[:,3].round(2),u[:,5].round(),u[:,6].round(1),u[:,7].round(2),flush=True);out.append(u)
 np.savez('lightmeasure.npz',xs=xs[best],data=out)
