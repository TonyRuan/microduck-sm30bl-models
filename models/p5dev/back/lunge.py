from eval8 import *
import eval8 as E
from evo7 import generation
def begin():
 global src,initstate
 restore();src=np.load('candidate8.npz')['ctrl'];mj.mj_setState(E.m,E.d,E.x0,st);solve(src[:34]);initstate=current()
def pose(x):
 cmd=src.copy();frames=np.arange(len(cmd))
 for t,dx in zip([39,44,49,54,59,64],np.array(x).reshape(-1,7)):
  v=dx*np.maximum(0.,1.-abs(frames-t)/5.)[:,None]*RAD
  cmd[:,:7]+=v;cmd[:,10:15]-=v[:,:5]
 return np.clip(cmd,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def score(x):
 u=pose(x)
 mj.mj_setState(E.m,E.d,initstate,st);a=solve(u[34:68],13.)
 if len(a)<34:return 999,None
 p=a.max(0);q=a[-1]
 z=abs(q[8]+60.)*.65+1.5*abs(q[9])+abs(q[16]-4)*3.6+max(0,q[18]-83)*2.+abs(q[19]+8)*.16
 z+=max(0,p[0]-9.)*1.2+max(0,p[1]-7.65)*5.5+max(0,p[3]-.2)*24+max(p[5]-470,0)*.02+max(p[6]-135,0)*.04
 z+=max(0,p[25]-85.7)*15+p[4]*80+a[:,2].sum()*.78
 return z,np.r_[p[:7],a[:,2].sum(),p[25],q[[8,9,10,16,18,19,20,21,22]]]
if __name__=='__main__':
 rng=np.random.default_rng(213)
 std=np.tile([1.6,1.6,10,14,15,27,29],6)
 top=np.zeros((27,len(std)))
 top[0:12,5::7]=-42
 top[6:14,6::7]=-35
 top[15:,5::7]=-20
 with Pool(3,initializer=begin)as pool:
  prior=[]
  for j in range(39):
   args=generation(top,rng,std,j,64,max(.18,1.05-j*.022))
   res=list(pool.imap(score,args,chunksize=2))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:21]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'lunge.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
