"""Final fixed policy, fresh draws. Preserve unsuccessful rollouts in the denominator."""
from validation import *
if __name__=='__main__':
 rng=np.random.default_rng(130612006)
 jobs=[dict(case=k,g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5),tag=k+str(i))for k in POSES for i in range(5)]
 with Pool(4)as p:out=p.map(testjob,jobs,chunksize=1)
 save(here/'runs/holdout.json',out)
 print(sum(x['getup']for x in out),sum(x['within']for x in out),len(out))
