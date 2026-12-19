from validate import *
if __name__=='__main__':
 rng=np.random.default_rng(10122709)
 seq=[dict(case=k,g=int(rng.integers(200,301)),mu=rng.uniform(.55,.90),ratio=rng.uniform(.90,1.),lag=int(rng.integers(0,8)),pitch=rng.uniform(-3,3),roll=rng.uniform(-3,3),tag=k+str(i))for k in CASES for i in range(6)]
 index=int(sys.argv[1]);rows=[]
 for x in seq[index::2]:
  r=verify(x,[0.,10.]);rows+=[dict(inputs=x,records=r)]
  save(P/f'holdout{index}.json',rows)
