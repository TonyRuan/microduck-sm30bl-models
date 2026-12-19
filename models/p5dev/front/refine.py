from press import *
import cma,copy
def cliprange(A):
 out=A.copy();prev=A[0]
 for i,a in enumerate(A):
  out[i]=prev+np.clip(a-prev,-6.8*RAD,6.8*RAD);prev=out[i]
 return out
def train(c,seed):
 T0=np.load('variant2/'+c+'.npy')
 lead=52 if c=='prone' else 42
 d,_=start(c);step(d,T0[:lead])
 anchor=np.arange(lead+2,lead+30,4);n=len(anchor)
 times=np.r_[lead-1,anchor,lead+32]
 X=np.stack([np.interp(np.arange(len(T0)),times,v)for v in np.eye(len(times))[1:-1]],axis=1)
 def profile(x):
  delta=X@x.reshape(n,5)*RAD*[.55,.55,.55,3,3]
  T=T0.copy()
  T[:,2:7]+=delta[:,:5];T[:,12:]-=delta[:,:3]
  T=np.clip(T,m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1])
  out=cliprange(T)
  out[:lead]=T0[:lead]
  return out
 def calc(x):
  U=profile(x);w=copy.copy(d)
  z,t=step(w,U[lead:lead+46],True)
  angle=ang(t)
  stand=np.hypot(angle[-1]+12.7,t[-1,26]*7)
  score=abs(t[-1,2]-.2033)*120 + stand*.096+np.linalg.norm(t[-1,22:25])*1.8+max(0,35-np.sum(np.abs(angle[-140:]+12.7)<17))*.45
  q=t[:,7:22]
  risk=np.maximum(np.maximum(m.jnt_range[1:,0]-q,q-m.jnt_range[1:,1])/RAD-.004,0)
  pk=np.max(risk,axis=0)
  E=np.sum(np.minimum(risk,.5))
  score+=np.sum(pk)*5+np.max(pk)*8+.045*E+max(z[3]-7.6445,0)*45+.003*max(z[4]-180,0)
  score+=z[8]*1.0+.02*z[9]+.013*z[10]+.3*z[11]+np.linalg.norm(x)*.001
  return score,U,np.round([score,stand,pk[2],pk[12],pk[5],pk[9],z[3],z[8],z[9],z[11],z[12]],3)
 es=cma.CMAEvolutionStrategy(np.zeros(n*5),.65,{'seed':seed,'popsize':12,'verbose':-9})
 best=1e9
 for i in range(100):
  p=es.ask()
  if i==0:p[0]=np.zeros(n*5)
  scores=[]
  for x in p:
   loss,T,log=calc(x)
   scores.append(loss)
   if loss<best:
    best=loss
    np.save('ref'+str(seed)+'.npy',T)
    print(i,round(es.sigma,2),log,flush=True)
  es.tell(p,scores)
if __name__=='__main__':train(sys.argv[1],int(sys.argv[2]))
