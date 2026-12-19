from search import *
def rank(z):
 score=z['s']+.48*z['end']-.07*z['tilt']-min(.05,.006*z['coll'])
 return score
def train(case,rate,n,seed,dt=2):
 rng=np.random.default_rng(seed)
 initial=read('prone200.json') if case=='prone'else read('back200.json')
 low=np.r_[lo,.14];high=np.r_[hi,.8];high[0]=60
 steps=np.array([15.,20.,22.,14.,19.,.125])
 candidates=[np.vstack((i['x'][:2],ref.tolist()+[.26]))for i in initial[:12]]
 out=[]
 with Pool(4,initializer=begin,initargs=(case,.001*dt,rate))as pool:
  for j in range(n):
   arr=list(candidates[:2])
   while len(arr)<32:
    x=candidates[rng.integers(len(candidates))].copy()
    if rng.uniform()<.3:x=(x+candidates[rng.integers(len(candidates))])*.5
    x+=steps*rng.normal(size=x.shape)*rng.uniform(.25,1.35)*(rng.random(x.shape)<.56)
    x=np.clip(x,low,high);x[:,4]=np.maximum(x[:,4],1.25*x[:,3]-53)
    arr.append(x)
   results=sorted(pool.map(eva,[(x,.92)for x in arr],chunksize=1),key=rank,reverse=True)
   candidates=[z['x'] for z in results[:8]];out+=results[:4];z=results[0];print(j,*[round(z[k],3)for k in ['s','end','angle','end_angle','tilt','vel','coll']],flush=True)
   save(f'evo{case}{rate}_{seed}.json',out)
if __name__=='__main__':train(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]))
