from press import *
import cma,copy
def cliprange(A):
 out=A.copy();prev=A[0]
 for i,a in enumerate(A):
  out[i]=prev+np.clip(a-prev,-6.8*RAD,6.8*RAD);prev=out[i]
 return out
def metrics(t):
 q=t[:,7:22]
 err=np.maximum(m.jnt_range[1:,0]-q,q-m.jnt_range[1:,1])/RAD
 pk=np.maximum(-.1,np.max(err,axis=0))
 nch=err[:,5]
 return pk,nch,err
def train(c,s,base,pre=0):
 seed=int(s)
 ind=0 if c=='prone' else 1
 T0=np.load(base)
 lead=55 if c=='prone' else 44
 d,_=start(c)
 if pre:lead+=pre
 step(d,T0[:lead])
 anchor=np.arange(lead+3,lead+31,5);n=len(anchor)
 times=np.r_[lead-1,anchor,lead+36]
 print('offset',lead,n,flush=True)
 a0=np.zeros((n,6));a0[:,5]=.9
 X=np.stack([np.interp(np.arange(len(T0)),times,v)for v in np.eye(len(times))[1:-1]],axis=1)
 def profile(x):
  delta=X@x.reshape(n,6)*RAD*[1,1,1,1,1,.5]
  T=T0.copy()
  T[:,2:7]+=delta[:,:5];T[:,12:]-=delta[:,:3];T[:,9]+=delta[:,5]
  T[:,9]=np.clip(T[:,9],.25*RAD,6*RAD)
  T=np.clip(T,m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1])
  return cliprange(T)
 def calc(x):
  U=profile(x);w=copy.copy(d)
  z,t=step(w,U[lead:lead+53],True)
  pk,nch,err=metrics(t)
  angle=ang(t)
  # Capture speed and stance error weighted against joint stops.
  stand=np.hypot(angle[-1]+12.7,t[-1,26]*7)
  score=abs(t[-1,2]-.2033)*100 + stand*.12+np.linalg.norm(t[-1,22:25])*1.8+max(0,35-np.sum(np.abs(angle[-140:]+12.7)<17))*.45
  risk=np.maximum(err-.003,0)
  worst=np.max(risk)
  E=np.sum(np.minimum(risk,.5))
  score+=np.sum(np.maximum(pk-.004,0))*5+worst*5+.026*E+max(z[3]-7.6445,0)*35+.002*max(z[4]-180,0)
  score+=z[8]*1.7+.014*z[9]+.008*z[10]+.7*z[11]+np.linalg.norm(x)*.002
  return score,U,np.round([score,stand,pk[2],pk[12],pk[5],pk[9],z[3],z[8],z[9],z[11],z[12]],3)
 es=cma.CMAEvolutionStrategy(a0.ravel(),.85,{'seed':seed,'popsize':12,'verbose':-9,'CMA_diagonal':True})
 best=1e9
 for i in range(100):
  p=es.ask()
  if i==0:p[0]=a0.ravel()*0.
  scores=[]
  for x in p:
   loss,T,log=calc(x)
   scores.append(loss)
   if loss<best:
    best=loss
    np.save('stop'+s+'.npy',T)
    print(i,round(es.sigma,2),log,flush=True)
  es.tell(p,scores)
if __name__=='__main__':train(*sys.argv[1:])
