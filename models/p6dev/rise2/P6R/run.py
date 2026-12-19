"""Same physical model, conditions and acceptance functions in both groups."""
from pathlib import Path
import sys,argparse
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H/'P6'))
from core import *
from multiprocessing import Pool
import evaluate
def cases(which):
 if which=='nominal':return [dict(case=k,tag=k)for k in POSES]
 if which=='prior':return read(H/'data/prior.json')
 assert which=='paired'
 rng=np.random.default_rng(61720317)
 return [dict(case=k,g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5),tag=k+str(i))for k in POSES for i in range(8)]
def one(item):
 a,version,suite,out=item
 if version=='new':
  from recovery import Controller
 else:
  from controller import Controller
 evaluate.Controller=Controller
 j=evaluate.run(dict(a,seat=True,tuned=True),out)
 x=out/(j['tag']+'.npz')
 if suite!='nominal':
  with np.load(x)as z:q=z['qpos'].copy()
  np.savez(x,qpos=q)
 return j
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('version',choices=['old','new']);p.add_argument('suite',choices=['nominal','prior','paired'])
 p.add_argument('--out',type=Path,default=H/'out');p.add_argument('--jobs',type=int,default=4)
 a=p.parse_args();out=a.out/(a.suite+'_'+a.version);out.mkdir(parents=True,exist_ok=True)
 with Pool(a.jobs)as pool:rows=list(pool.imap(one,[(x,a.version,a.suite,out)for x in cases(a.suite)]))
 save(out/'summary.json',rows)
 print(len(rows),sum(x['getup']for x in rows))
