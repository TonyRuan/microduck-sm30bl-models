"""Re-run completed regressions with released controller. Compare every ms, including command holds."""
from run import *
sys.path.insert(0,str(H/'train'))
from engine import step,setupjob
from recovery import Controller
def again(x):
 suite,tag=x;path=H/'out'/suite
 a=read(path/(tag+'.json'));m,p,d=setupjob(a)
 class Policy(Controller):allow_retry=not suite.endswith('single')
 pi=Policy(m,d);z=np.load(path/(tag+'.npz'));q=z['qpos'];ctrl=z['ctrl'];y=[]
 for i in range(len(ctrl)):
  u,k=pi.act(d)
  if a.get('drop_at',-1)<=i<a.get('drop_at',-1)+a.get('miss',0):u=d.ctrl.copy()
  if np.max(abs(ctrl[i]-u))>1e-11:return [suite,tag,'different command',i]
  y.append(step(m,p,d,[u],True)[2])
 err=np.max(abs(q-np.vstack(y)))
 if err>1e-11:return [suite,tag,'different movement',float(err)]
 return [suite,tag,'same',float(err)]
if __name__=='__main__':
 suites=['nominal_new','old64_new','fresh_new','stalls_new','dropout_new','stalls_single','fresh_single','dropout_single']
 jobs=[(k,x.stem)for k in suites for x in sorted((H/'out'/k).glob('*.npz'))]
 if len(sys.argv)>1:jobs=[v for v in jobs if v[0]in sys.argv[1:]]
 with Pool(4)as pool:
  rows=[]
  for j in pool.imap(again,jobs):
   if j[2]!='same':print(j,flush=True)
   rows.append(j)
   if len(rows)%20==0:print(len(rows),flush=True)
 save(H/'data/replay.json',rows)
 print('same',sum(j[2]=='same' for j in rows),len(rows))
