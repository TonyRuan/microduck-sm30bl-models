from eval6 import *
import eval6 as E
def boot():
 global nominal,a0
 restore();nominal=np.load('ec12.npz')['ctrl'].copy()
 a0=solve(nominal[:92])
def modify(x,src=None):
 if src is None:src=nominal
 out=src.copy()
 i=np.arange(len(out))
 for t,f in zip([20,28,34,41],np.array(x).reshape(-1,5)):
  y=np.clip(1-abs((i-t)/7.5),0,1)
  out[:,2:7]+=y[:,None]*f*RAD
  out[:,12:15]-=y[:,None]*f[:3]*RAD
 return np.clip(out,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def rerun(u,n=92,lim=16):
 mj.mj_setState(E.m,E.d,E.x0,st)
 return solve(u[:n],lim)
def score1(x):
 u=modify(x)
 n=48
 a=rerun(u,n)
 if len(a)!=n:return 500,None
 z=(a-a0[:n])
 ix=np.r_[17:45]
 err= np.mean(abs(z[ix][:,[8,9,10,11,16,18,19,20,21,22]])@np.array([1,.7,.5,.3,5,.2,.1,.15,.10,.10]))
 p=a[:,:7].max(axis=0)
 # Contact pressure, overshoot, stability of the leg bridge and momentum.
 value=err*.33+np.mean(abs(z[-5:][:,[8,9,10,16,18,19,20,21,22]]))*1.5
 value+=max(0,p[0]-7.6)*3+max(0,p[3]-.01)*22+max(0,p[4])*42
 value+=max(0,p[5]-565)*.016+max(0,p[6]-130)*.018
 value+=np.maximum(a[:,3]-.025,0.).sum()*5
 return value,p
def generation(top,rng,std,j,N,sig=1):
 x=top[rng.integers(0,len(top),size=N)]
 y=top[rng.integers(0,len(top),size=N)]
 f=rng.random((N,1))
 coeff=np.where(rng.random((N,len(std)))<.5,x,y)
 a=np.where(rng.random((N,1))>.65,f*x+(1-f)*y,coeff)
 w=rng.uniform(.06,1,(N,1))
 return a+rng.normal(size=x.shape)*std*sig*w*(rng.random(x.shape)<rng.uniform(.16,.99,(N,1)))
if __name__=='__main__':
 rng=np.random.default_rng(478)
 std=np.tile(np.array([4,8,5,12,11]),4)
 top=np.zeros((12,len(std)))
 top[1:,[1,6]]=6
 top[1:,[9,14]]=-11
 with Pool(3,initializer=boot)as pool:
  prior=[]
  for j in range(13):
   args=generation(top,rng,std,j,64,max(.18,1.-j*.064))
   res=list(pool.imap(score1,args,chunksize=2))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:16]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'evo1.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
