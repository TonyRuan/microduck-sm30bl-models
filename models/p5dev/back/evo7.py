from eval7 import *
import eval7 as E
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
def init7():
 global start,x0
 boot()
 start=modify(json.load(open('evo1.json'))[0][1])
 rerun(start,38);x0=current()
def mod2(x):
 out=start.copy()
 i=np.arange(len(out))
 for t,f in zip([46,52,58,64,70,76],np.array(x).reshape(-1,5)):
  y=np.clip(1-abs((i-t)/6.),0,1)
  out[:,2:7]+=y[:,None]*f*RAD
  out[:,12:15]-=y[:,None]*f[:3]*RAD
 return np.clip(out,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def score2(x):
 u=mod2(x)
 mj.mj_setState(E.m,E.d,x0,st)
 a=solve(u[38:84])
 if len(a)!=46:return 500,None
 b=a[:,:7].max(axis=0)
 delta=abs(a[-10:]-a0[74:84])
 e=np.mean(delta[:,[8,9,10,11,12,14,16,18,19,20,21,22]]@np.array([1.,1.5,.25,.2,10.,6.,5.,.06,.06,.08,.1,.05]))
 p=e*.4+max(0,b[0]-7.6)*3+max(0,b[3]-.02)*22+max(0,b[4])*33
 p+=max(0,b[5]-500)*.02+max(0,b[6]-60)*.06
 p+=a[:,2].sum()*.07+np.maximum(a[:,3]-.03,0.).sum()*2.4
 return p,np.r_[b,a[:,2].sum(),a[-1,[8,9,10,16]]]
if __name__=='__main__':
 rng=np.random.default_rng(300)
 std=np.tile(np.array([9,11,15,14,15]),6)
 top=np.zeros((16,len(std)));top[4:,:10]=[-6,7,8,-15,-15,-8,4,8,-10,-14]
 with Pool(3,initializer=init7)as pool:
  prior=[]
  for j in range(24):
   args=generation(top,rng,std,j,64,max(.24,1.-j*.032))
   res=list(pool.imap(score2,args,chunksize=2))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:16]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'evo2.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
