from eval8 import *
import eval8 as E
from evo7 import generation
def prepare():
 global nom,state
 restore()
 nom=np.load('new12ix0.npz')['ctrl']
 solve(nom[:42]);state=current()
def boost(y):
 u=nom.copy()
 for j,dlt in zip([46,50,54,58,62,66],np.asarray(y).reshape(-1,7)):
  f=np.maximum(0,1.-abs(np.arange(len(u))-j)/4.)[:,None]
  u[:,:7]+=dlt*f*RAD;u[:,10:15]-=dlt[:5]*f*RAD
 return np.clip(u,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def score(y):
 u=boost(y)
 mj.mj_setState(E.m,E.d,state,st)
 a=solve(u[42:68]);b=a[-1];p=a.max(axis=0)
 if len(a)<26:return 180,None
 cost=abs(b[8]+61.)*.6+abs(b[9])*2+max(0,4.-b[16])*5+abs(b[16]-4.)*1.5+.25*abs(b[10]-130)
 cost+=max(0,p[25]-84.5)*3+max(0,p[0]-9.6)*3+max(0,p[1]-7.65)*5+max(0,p[3]-.2)*9+max(0,p[6]-160)*.022
 cost+=p[4]*35+a[:,2].sum()*.8
 return cost,np.r_[p[:7],a[:,2].sum(),p[25],b[[8,9,10,16,18,19,20,21,22]]]
if __name__=='__main__':
 rng=np.random.default_rng(8646)
 std=np.tile([2,2,12,13,12,16,12],6)
 top=np.zeros((24,len(std)))
 top[8:,2::7]=-15
 top[10:,3::7]=-7
 with Pool(3,initializer=prepare)as pool:
  prior=[]
  for j in range(36):
   args=generation(top,rng,std,j,78,max(.19,1.-j*.023))
   res=list(pool.imap(score,args,chunksize=3))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:20]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'boost.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
