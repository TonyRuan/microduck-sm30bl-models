from common import *
v=S/'verify.py';copy(D/'control/z17.json',S/'tuned.json')
base=v.read_text()
if 'seed=None' not in base:
 base=base.replace('save_trace=False,seconds=20','save_trace=False,seconds=20,seed=None').replace('rng=np.random.default_rng(8765+abs(lag))','if seed is None:seed=8765+abs(lag)\n rng=np.random.default_rng(seed)').replace('mu=mu,g=grams','seed=seed,mu=mu,g=grams').replace('def run_one(args):',"""def randomized(seed):
 return run(('balance','tuned',1.,-10,.75,0,0),seconds=60,seed=seed)
def run_one(args):""").rstrip()+"""
  save(O/'jitter.json',pool.map(randomized,range(8775,8795),chunksize=1))
"""
 v.write_text(base)
