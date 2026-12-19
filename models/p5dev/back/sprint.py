from boost import *
def begin():
 global state,u0
 prepare()
 u0=boost(json.load(open('boost.json'))[0][1])
 mj.mj_setState(E.m,E.d,E.x0,st);solve(u0[:46]);state=current()
def ctrl(x):
 k0,a0,n0,h0,t1,k1,a1,n1,h1,t2=x
 u=u0.copy()
 for i,y in enumerate([k0,a0,n0,h0]):
  u[46:int(t1),3+i]=y*RAD
 for i,y in enumerate([k1,a1,n1,h1]):
  u[int(t1):int(t2),3+i]=y*RAD
 u[46:int(t2),13:15]+=u0[46:int(t2),3:5]-u[46:int(t2),3:5]
 return u
def run(x):
 u=ctrl(x)
 mj.mj_setState(E.m,E.d,state,st);a=solve(u[46:70],14.)
 if len(a)<24:return None
 p=a.max(axis=0);q=a[-1]
 value=q[8]+5*q[16]-.5*abs(q[18]-70)-2*abs(q[9])-4*max(0,p[0]-9)-50*p[4]-50*max(p[3]-.23,0)-1.3*a[:,2].sum()-max(0,p[5]-600)*.04
 return np.r_[value,p[:7],a[:,2].sum(),q[[8,9,10,16,18,19,20,21,22]],x]
if __name__=='__main__':
 rng=np.random.default_rng(544)
 pop=rng.uniform([-79,-50,-39,-30,49,-60,-50,-43,-32,58],[-34,20,12,35,58,23,25,12,50,65],size=(1260,10))
 with Pool(3,initializer=begin)as pool:
  final=[]
  for r in pool.imap(run,pop,chunksize=5):
   if r is not None:final.append(r)
   if r is not None and len(final)%140==0:
    x=np.array(final);np.save('wide',x);print(len(final),x[x[:,0].argmax()].round(2),flush=True)
 np.save('wide',np.asarray(final))
