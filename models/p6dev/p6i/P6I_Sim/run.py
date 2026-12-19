"""Matched, deterministic testing. No motion selection uses the test key or parameters."""
import sys, argparse
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H/'P6'))
from core import *
from multiprocessing import Pool
import evaluate
def cases(which):
 if which=='nominal':return [dict(case=k,tag=k) for k in POSES]
 if which=='stalls':
  rng=np.random.default_rng(980055)
  return [dict(case=k,g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5),drop_at=110,miss=int(rng.integers(5,8)),tag=k+str(i))for k in ('ff','prone','fr','right') for i in range(8)]
 if which=='dropout':
  return [dict(case=k,tag=k+str(i),lag=2,mu=.75,g=235,ratio=1.,drop_at=t,miss=n)
          for k in POSES for i,(t,n) in enumerate([(110,6),(124,8),(135,5),(148,6)])]
 assert which in ('old64','fresh','wide','unseen','range','blind')
 rng=np.random.default_rng(dict(old64=61720317,fresh=61730319,wide=719321,unseen=80206171,range=820318,blind=98240510)[which])
 if which in ('wide','range'):
  return [dict(case=k,g=int(rng.integers(200,301)),mu=rng.uniform(.55,.90),ratio=rng.uniform(.90,1.),lag=int(rng.integers(0,8)),pitch=rng.uniform(-3,3),roll=rng.uniform(-3,3),tag=k+str(i)) for k in POSES for i in range(6)]
 return [dict(case=k,g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5),tag=k+str(i))for k in POSES for i in range(8)]
def one(item):
 a,version,suite,out=item
 if version=='legacy':from legacy import Controller
 elif version=='old':from base import Controller
 else:
  from recovery import Controller
  Controller.allow_retry=version!='single'
 evaluate.Controller=Controller
 j=evaluate.run(dict(a,seat=True,tuned=True,after=16.5),out)
 print(suite,version,j['tag'],int(j['getup']),j['settle'],j['retries'],round(j['rise']['peak5_head'],1),round(j['fall']['peak5_head'],1),round(j['rise']['stop_Nm'],2),flush=True)
 return j
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('version',choices=['old','new','single','legacy']);p.add_argument('suite',choices=['nominal','old64','fresh','wide','dropout','stalls','unseen','range','blind'])
 p.add_argument('--out',type=Path,default=H/'out');p.add_argument('--jobs',type=int,default=4)
 p.add_argument('--tags',nargs='+')
 x=p.parse_args();out=x.out/(x.suite+'_'+x.version);out.mkdir(parents=True,exist_ok=True)
 jobs=[(a,x.version,x.suite,out) for a in cases(x.suite) if not x.tags or a['tag']in x.tags]
 with Pool(x.jobs)as pool:rows=list(pool.imap(one,jobs))
 if not x.tags:save(out/'summary.json',rows)
 print(len(rows),sum(x['getup']for x in rows))
