from scan import *
import verify
verify.O=P
class Alter(Test):
 def __init__(self,*args):
  super().__init__(*args)
  m,d=self.model,self.data;cfg(m,params)
  mj.mj_resetDataKeyframe(m,d,0);d.qvel[1]+=args[-1];mj.mj_forward(m,d);self.r.reset(d)
  self.up=d.xmat[1].reshape(3,3)[:,2].copy();self.origin=d.subtree_com[1].copy();self.step_count=0;self._measure()
def runone(p):
 global params
 params=p;verify.Test=Alter;verify.save=lambda *arg:None;verify.np.savez_compressed=lambda *args,**kw:None
 with contextlib.redirect_stdout(open(os.devnull,'w')):
  v=verify.run(('balance','tuned',1.,0,.75,0.,0.),True)
 v['p']=p
 v['ank']=sum(g['sat']for k,g in v['axes'].items()if 'ankle'in k);v['aa']=max(g['rms']for k,g in v['axes'].items()if 'ankle'in k);v['ap']=max(g['p99']for k,g in v['axes'].items()if 'ankle'in k)
 return v
if __name__=='__main__':
 y=[json.loads(i)for f in ['phase1.jsonl','phase2.jsonl']for i in open(f)]
 rows=[k for k in y if k['sec']==6 and k['ds']>.35 and k['slip']<9 and k['sat']<3.65]
 score=lambda k:k['sat']+.3*k['ank']+.18*k['slip']-6*k['ds']
 pars=[[-10,0.,2,.97,1]]+[p['p']for p in sorted(rows,key=score)[:28]]
 with mp.Pool(2)as w:
  for v in w.imap(runone,pars):
   print(json.dumps(v,default=lambda o:o.tolist()),flush=True)
