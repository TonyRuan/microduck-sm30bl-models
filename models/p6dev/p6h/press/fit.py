from engine import *
sys.path.insert(0,str(R.parent))
from legacy import Controller
import cma
idx=np.r_[2:7]
def make(name):
 a={'case':name};m,p,d=setupjob(a);c=Controller(m,d);i=0
 while True:
  u,k=c.act(d)
  if k.endswith('rise')and c.t-c.start==41:break
  step(m,p,d,u[None,:])
  if c.t>850:raise ValueError(name)
 seq=[]
 for j in range(40,100):
  if j>40:u,k=c.act(d)
  seq.append(u.copy());step(m,p,d,u[None,:])
 m,p,d=setupjob(a);c=Controller(m,d)
 while True:
  u,k=c.act(d)
  if k.endswith('rise')and c.t-c.start==41:break
  step(m,p,d,u[None,:])
 return m,p,d,np.stack(seq)
knots=[40,46,51,55,58,62,67,72,76,80,86,92]
P=np.stack([np.interp(np.arange(40,100),knots,a)for a in np.eye(len(knots))[1:-1]],1)
W=np.array([4.,9.,6.,6.,6.])
def action(x):
 adj=P@x.reshape(-1,5)*W*RAD
 y=np.zeros((60,15));y[:,2:7]=adj;y[:,12:15]=-adj[:,:3]
 return y
def init():
 global m,p,d,u,ref,refg
 m,p,d,u=make('prone')
 q=np.load(root.parent/'baseline/out/nominal_new/prone.npz')
 ref=q['qpos'][2819:4000:20];refg=gravity(ref)
def sample(x,trace=False):
 y=u+action(x);y=np.clip(y,*m.actuator_ctrlrange.T)
 z,t,q=step(m,p,copy.copy(d),y[:52])
 g=gravity(t)
 e=abs(g-refg[:52]);jp=abs(t[:,[9,10,11,12,13]]-ref[:52,[9,10,11,12,13]])
 head=np.max(np.convolve(z[:,6],np.ones(5)/5,'valid'));over=np.maximum(0,z[:,:4].max()-1.4)
 sl=[14,20,26,31,36,40,44,48,51];spin=t[-1,26];height=t[-1,2]
 score=13*e[sl,0].sum()+40*e[-1,0]+75*e[-1,1]+30*e[-1,2]+4*jp[sl].mean(1).sum()+8*jp[-1].sum()+105*abs(t[sl,2]-ref[sl,2]).sum()+8*abs(spin-.6)+.02*head+.28*max(head-75,0)+6*over+.022*(x*x).sum()+6*max(0,z[:,11].max())+2*abs(t[-1,25])
 if trace:print(np.c_[t[::4,2],g[::4,0],refg[:52:4,0],t[::4,26],t[::4,9:12]/RAD,ref[:52:4,10]/RAD].round(2))
 return np.array([score,head,height,g[-1,0],spin,t[-1,10]/RAD,z[:,:4].max(),z[:,11].max()])
if __name__=='__main__':
 init()
 start=np.zeros((len(knots)-2,5));start[2:6,1]=[-.65,-1.6,-1.2,-.65]
 y=sample(start.flatten(),True);print(y,flush=True)
 es=cma.CMAEvolutionStrategy(start.flatten(),.85,dict(popsize=16,seed=9352,verbose=-9))
 starttime=time.time();best=1e9;pool=Pool(5,initializer=init);X=[];Y=[]
 for i in range(90):
  xs=es.ask();Y0=np.array(pool.map(sample,xs));scores=Y0[:,0];es.tell(xs,scores)
  X.extend(xs);Y.extend(Y0);a=scores.argmin()
  if scores[a]<best:
   best=scores[a];print(i,round(time.time()-starttime,1),Y0[a].round(3),flush=True);np.save('best.npy',xs[a])
  if i%5==4:np.savez('fit.npz',X=X,Y=Y)
 pool.close();pool.join()
