from fit import *
import fit as f
def setup0():
 f.init()
def cost(x,show=False):
 m,p,u=f.m,f.p,f.u
 a=np.clip(u+action(x),*m.actuator_ctrlrange.T)
 z,t,q=step(m,p,copy.copy(f.d),a[:55],True);gg=gravity(t)
 g=gg[:,0];gx=f.refg[:55,0]
 head=np.convolve(z[:,6],np.ones(5)/5,'valid').max();limit=z[:,3].max()
 knees=np.maximum(q[:,10],-q[:,20])/RAD;ankles=np.maximum(q[:,11],-q[:,21])/RAD
 err=np.abs(g-gx);spin=t[-1,26]
 e=np.linalg.norm(t[-1,9:14]-f.ref[54,9:14])
 term=125*abs(g[-1]-.185)+65*abs(gg[-1,1])+500*abs(t[-1,2]-.199)+11*abs(spin)+13*abs(t[-1,25])+8*e
 err1=7*err[12::4].sum()+150*abs(t[12:51:4,2]-f.ref[12:51:4,2]).sum()
 # Avoid joint reaction forces and excess compression. Give a smooth preference for early unloading.
 guard=5*z[:,:3].max()+11*limit+4*np.mean(z[:,3])+.55*np.maximum(0,knees-40).sum()/20+.28*np.maximum(0,ankles-72).sum()/20+2*max(0,knees.max()-47)+110*max(0,z[:,11].max())
 regular=.03*np.square(x).sum()+.008*np.square(np.maximum(0,abs(np.diff(a[:,2:7],axis=0))/RAD-7)).sum()
 score=term+err1+guard+.02*head+.4*max(head-65,0)+regular
 if show:print(np.c_[t[::4,2],gg[::4,0],t[::4,26],t[::4,9:12]/RAD].round(2))
 return np.array([score,term,err1,guard,head,knees.max(),ankles.max(),limit,z[:,:3].max(),g[-1],spin,t[-1,2],z[:,11].max()])
if __name__=='__main__':
 ix=int(sys.argv[1]);a0=np.load('fit.npz')['X'][ix]
 es=cma.CMAEvolutionStrategy(a0,.43,dict(popsize=16,seed=2252+ix,verbose=-9))
 start=time.time();best=1e9;X=[];Y=[]
 with Pool(5,initializer=setup0)as pool:
  for i in range(155):
   xs=es.ask();ys=np.stack(pool.map(cost,xs));scores=ys[:,0];es.tell(xs,scores)
   X.extend(xs);Y.extend(ys);n=scores.argmin()
   if scores[n]<best:
    best=scores[n];print(i,round(time.time()-start,2),' '.join('%.2f'%v for v in ys[n]),flush=True);np.save('light.npy',xs[n])
   if i%5==4:np.savez('light.npz',X=X,Y=Y)
