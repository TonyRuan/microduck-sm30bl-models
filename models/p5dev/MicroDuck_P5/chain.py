"""A continuous walk, perturbation, fall, recovery and walk trial."""
from suite import *
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=D/'replay');a=p.parse_args()
 for k in ('prone','ff','left'):
  work((dict(case=k,plan='matched',tag=k+'_walk',after=5. if k!='left' else 7.4,walk=6.6),a.out))
 for params in conditions('moving'):
  if params['tag']in ('pushF0','pushR1'):
   params.update(tag=params['tag']+'_walk',after=4.4,walk=7.)
   x=work((params,a.out));print(x['walk_m'],flush=True)
