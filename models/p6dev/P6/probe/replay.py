from seat import *
from multiprocessing import Pool
def verify(f):
 y=read(f.with_suffix('.json'));m=apparatus(y);d=setup(m,y['case'],y.get('pitch',0.),y.get('roll',0.));cap=LIMIT*y.get('ratio',1.);lag=y.get('lag',0)
 z=np.load(f);ctrl=z['ctrl'];q=z['qpos'];t=0;err=0
 assert np.allclose(z['q0'],d.qpos,rtol=0,atol=1.e-14)
 for cmd in ctrl:
  for j in range(20):
   if j==lag:d.ctrl[:]=cmd
   limit(m,d,cap);support(y,d);mj.mj_step(m,d);err=max(err,float(np.max(abs(d.qpos-q[t]))));t+=1
 return dict(tag=f.stem,ms=t,max_qpos_error=err)
if __name__=='__main__':
 files=[*sorted((here/'runs').glob('*.npz')),D/'failed/challenge.npz']
 with Pool(4)as p:results=p.map(verify,files)
 save(here/'replay.json',results)
 print('replayed',sum(r['ms']for r in results),'steps',max(r['max_qpos_error']for r in results))
 assert max(r['max_qpos_error']for r in results)<1e-8
