from base import *
from policy import profile,choose
def sample(seed,count):
 rng=np.random.default_rng(seed)
 for i in range(count):
  yield dict(name='new'+str(i),g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5))
if __name__=='__main__':
 m,d,p=prepare(J[0]);o,t,q=run(m,d,p,old)
 ref=np.load(A/'runs'/'back.npz')['qpos'][2000:4820]
 print('kernel_error',np.max(abs(q[:,:22]-ref)),flush=True)
 res=[];cases=list(sample(60273598,32))
 for i,j in enumerate(cases):
  m,d,p=prepare(j);pair=[]
  for x in (old,choose(d)):
   r,q=sim((m,d,p),x)
   pair.append(r)
  res.append(dict(job=j,profile=profile(d),baseline=pair[0],updated=pair[1]))
  save(B/'fresh.json',res)
  print(i,profile(d),*[int(z['ready']) for z in pair],flush=True)
