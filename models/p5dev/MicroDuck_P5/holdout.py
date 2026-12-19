"""Fixed out-of-sample continuous perturbations, same algorithm for every trial."""
from online_test import *
def cases():
 rng=np.random.default_rng(1973517)
 for rep in range(2):
  for case in POSES:
   yield dict(case=case,brace=case in ('fl','fr'),after=8.5,plan='refine',tag=case+str(rep)+'_unseen',
       pitch=float(rng.uniform(-2,2)),roll=float(rng.uniform(-1.5,1.5)),
       g=float(rng.uniform(230.,240.)),mu=float(rng.uniform(.66,.84)),ratio=float(rng.uniform(.95,1.)),
       wait=int(rng.integers(94,110))*.02,lag=int(rng.integers(1,5)))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=D/'replay');p.add_argument('--jobs',type=int,default=5);a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 with Pool(a.jobs)as pool:
  values=[]
  for item in pool.imap_unordered(infer,[(x,None)for x in cases()]):
   values.append(item);save(a.out/'unseen.json',sorted(values,key=lambda x:x['tag']))
