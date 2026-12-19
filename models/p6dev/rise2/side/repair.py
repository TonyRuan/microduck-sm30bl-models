from compare import *
s=int(sys.argv[1]);rng=np.random.default_rng(82+s)
if not s:
 baseline=np.load('v2.npy')
 ids=[13,6,0,22,25]
 for j in ids:prep(j)
else:
 baseline=np.load('fr_land.npy')
 ids=[2,26,0,13,6]
 for j in ids:begin(j)
best=np.inf;pool=[]
for j in range(900):
 if j and len(pool):u=pool[rng.integers(min(6,len(pool)))][1].copy()
 else:u=baseline.copy()
 if j:
  x=rng.uniform(.2,1.3)*RAD*rng.normal(size=15)*[2,3,5,6,2,6,6,2,2,0,2,4,6,6,2]
  t=rng.integers(4,15) if not s else rng.integers(5,24)
  w=np.interp(np.arange(len(u)),[-1,t,t+rng.integers(5,16)],[0,1,0])
  u=u+w[:,None]*x
  if np.max(abs(np.diff(u,axis=0)))>RAD*(6.8 if s else 5.5):continue
 ys=[];val=0
 for i in ids:
  q=(eval1(i,u[:30])if s else test(i,u[:23]))
  ys.append(q)
  sc=45*(q[5]+q[6])+58*(q[5]+q[6]>.001)+.04*q[10]+.022*q[11]+.012*q[12]+.8*q[8]
  if not s:sc+=7*abs(q[1]-.15)+3*abs(q[2]+.24)
  if s:sc+=4*abs(q[1]-.62)+3*abs(q[2]+.31)
  val=max(val,sc)
  if val>best+4 and len(pool)>=3:break
 if len(ys)<len(ids):continue
 if not s:
  ys=np.array([test(i,u[:70]) for i in ids[:2]])
  val+=200*(np.max(ys[:,6])>0)+np.max(abs(ys[:,1]))*300+150*np.max(abs(ys[:,2]+.184))+max(0,ys[:,13].max()-15)*10+ys[:,4].max()*2
 if val<best:
  best=val;print(j,round(best,3),np.round(np.array(ys)[:,[1,2,6,10,11,13]].T,2),flush=True);np.save('repair'+str(s)+'.npy',u)
 pool.append((val,u));pool.sort(key=lambda k:k[0]);pool=pool[:7]
 if (H/'exit3').exists():break
