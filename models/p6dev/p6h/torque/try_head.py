from pathlib import Path
import sys,argparse,os
import numpy as np
from multiprocessing import get_context
D=Path(__file__).resolve().parent
H=D.parent/'P6H_Sim'
sys.path.insert(0,str(H))
from run import cases,evaluate,save
sys.path.insert(0,str(D.parent/"raw"))
from legacy import Controller
from relief_head import relaxed
class Test(Controller):
 def act(self,d):
  u,phase=super().act(d)
  if self.abort:
   u=relaxed(self.base,d.qpos[7:],self.lo,self.hi)
  return u,phase
def one(item):
 args,path=item
 evaluate.Controller=Test
 q=evaluate.run(dict(args,seat=True,tuned=True,after=16.5),path)
 print(q['tag'],q['getup'],q['rise']['limit_ms'],q['rise']['peak5_head'],flush=True)
 return q
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('suite');p.add_argument('--jobs',type=int,default=3);p.add_argument('--out',type=Path,default=D/'head');p.add_argument('--cases',nargs='+');a=p.parse_args()
 out=a.out/'out'/(a.suite+'_new');out.mkdir(parents=True,exist_ok=True)
 jobs=[(q,out)for q in cases(a.suite)if not a.cases or q['tag'] in a.cases]
 with get_context('spawn').Pool(a.jobs)as pool:rows=list(pool.imap(one,jobs))
 save(out/'summary.json',rows)
