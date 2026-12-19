"""Compare final closed-loop targets with recorded actions using each observed state and a 1 ms velocity difference."""
from run import *
from recovery import Controller
from probe.seat import apparatus
def check(args):
 folder,tag=args
 j=read(folder/(tag+'.json'));m=plant();d=mj.MjData(m)
 with np.load(folder/(tag+'.npz'))as v:q=v['qpos'];u=v['ctrl'];q0=v['q0']
 mj.mj_resetDataKeyframe(m,d,0);d.qpos[:]=q0
 class Policy(Controller):allow_retry=not folder.name.endswith('single')
 pi=Policy(m,d);err=0.
 for i,r in enumerate(u):
  if i:
   t=i*20-1;d.qpos[:]=q[t]
   mj.mj_differentiatePos(m,d.qvel,.001,q[t-1],q[t])
  target,k=pi.act(d)
  if j.get('drop_at',-1)<=i<j.get('drop_at',-1)+j.get('miss',0):target=u[i-1]
  err=max(err,np.max(abs(r-target)))
  if err>1e-8:return [folder.name,tag,float(err),i]
 return [folder.name,tag,float(err),len(u)]
from functools import lru_cache
@lru_cache(None)
def plant():return apparatus({})
if __name__=='__main__':
 folders=sys.argv[1:] or ['nominal_new','old64_new','fresh_new','stalls_new','stalls_single','fresh_single']
 jobs=[(H/'out'/f,p.stem) for f in folders for p in sorted((H/'out'/f).glob('*.npz'))]
 with Pool(2)as p:rows=p.map(check,jobs)
 print('records',len(rows),'max abs',max(j[2]for j in rows))
 print([j for j in rows if j[2]>1e-8][:10])
 if not sys.argv[1:]:save(H/'data/verified_controls.json',rows)
