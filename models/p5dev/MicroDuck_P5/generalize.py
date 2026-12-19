"""Independent combined perturbations. Simulation only, never connected to a device."""
from suite import *
def jobs():
 rng=np.random.default_rng(50291)
 for rep in range(3):
  for case in ['ff','prone','fb','back','left','right','fl','fr']:
   base=dict(case=case,brace=case in ('fl','fr'),after=8.5,tries=2,
    pitch=round(float(rng.uniform(-2.,2.)),3),roll=round(float(rng.uniform(-1.5,1.5)),3),
    g=int(rng.integers(230,241)),mu=round(float(rng.uniform(.66,.84)),4),
    ratio=round(float(rng.uniform(.95,1.)),4),wait=int(rng.integers(94,110))*.02,lag=int(rng.integers(1,5)))
   for name in ['matched','blind']:
    yield dict(base,tag=case+str(rep)+'_'+name,plan=name)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--jobs',type=int,default=5);p.add_argument('--out',type=Path,default=D/'replay');a=p.parse_args()
 a.out.mkdir(exist_ok=True,parents=True);values=[]
 with Pool(a.jobs)as pool:
  for t in pool.imap_unordered(work,[(j,None)for j in jobs()]):
   values.append(t);save(a.out/'mixed.json',sorted(values,key=lambda x:x['tag']))
