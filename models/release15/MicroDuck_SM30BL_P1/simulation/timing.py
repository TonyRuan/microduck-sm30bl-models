"""Run an extra set of bounded delay trials. No device I/O."""
from verify import O, save, run, mp

def trial(seed):
    return run(('balance','tuned',1.,-5,.75,0,0), seconds=60, seed=seed)

if __name__=='__main__':
    with mp.Pool(5) as pool:
        save(O/'jitter5.json',pool.map(trial, range(8775,8795), chunksize=1))
