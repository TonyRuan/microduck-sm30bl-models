from rank import *
def study(name,seed_names,gen_count=3,count=12):
 vals=pool_unique(seed_names)
 rng=np.random.default_rng(53115)
 with mp.Pool(3,initializer=start)as pool:
  for gen in range(gen_count):
   candidates=vals[:min(3,len(vals))]
   while len(candidates)<count:
    i=len(candidates)
    x=vals[0 if i%2==0 else rng.integers(len(vals))].copy()
    if gen==0 and 0<i<=4:
     k,h=[(30,.065),(30,.14),(28,-.09),(21,.015)][i-1]
     x[k]+=h
    else:
     z=rng.uniform(.16,.65)*scale*rng.normal(size=len(scale))
     mask=rng.random(len(scale))<.12
     mask[[3,5,6,7,19,21,25,26,28,29,30,31,32]]=rng.random(13)<.36
     x+=z*mask
    candidates.append(x)
   cases=[(0,1.),(10,1.),(5,.9)]
   if gen>0:cases.extend([(0,.85)] if gen%2 else [(5,1.)])
   ranked=rank(candidates,pool,name+str(gen)+'_',19.52+3.2*gen,cases)
   vals=[u['x'] for u in ranked[:4]]
   print('top',gen,[u['name'] for u in ranked[:4]],flush=True)
if __name__=='__main__':
 study(sys.argv[1],sys.argv[4:],int(sys.argv[2]),int(sys.argv[3]))
