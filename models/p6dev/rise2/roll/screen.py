from search import *
from functools import lru_cache
groups=[[2,3,6,9],[4,14],[1,7,8,10,13,15],[5,11,12]]
def classify(d):
 z=fwd(d.qpos[3:7])[2]
 return int(np.searchsorted([.164,.25,.343],-z))
def evaluate(pair):
 i,x=pair
 m,d0,p=candidates(i)
 d=copy.copy(d0);u=motion(x)
 o,t,q=run(m,d,p,u);z=score(d,o,t,q)
 z.update(tag=J[i]['name'],group=classify(d0),axis=int(o[1]),maxseattq=t[:,3:].max(0))
 return z,q
def dump(tags,names,models):
 rows=[]
 for i in range(len(groups)):
  xs=models[i];ids=groups[i]
  x=xs[names[i]];z=motion(x);np.save(tags+str(i),z)
  for j in ids:
   rec,q=evaluate((j,x));rows.append(rec);np.save(tags+'_q'+str(j),q[:,:22])
   print(tags,j,rec['group'],int(rec['ready']),rec['axis'],np.round([rec[k]for k in ('stop','cad','speed','head5','qvel')],3),np.round(rec['maxseattq'],2),flush=True)
 save(B/(tags+'.json'),rows)
if __name__=='__main__':
 init()
 xn=np.load('zneg.npz')['x'];xp=np.load('zpos.npz')['x'];names=list(map(int,sys.argv[2:]))
 dump(sys.argv[1],names,[xn,xn,xp,xp])
