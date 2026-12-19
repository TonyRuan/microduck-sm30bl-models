import reference as r
from reference import *
def deps(g):
 a=[np.zeros(15,dtype=bool)]
 for j,p in enumerate(g.parents):
  x=a[p].copy();x[j]=True;a.append(x)
 return np.array(a)[g.node]
def restrict(g,idx):
 a=deps(g);d=np.logical_xor(*a[g.pairs].transpose(1,0,2))
 if idx is not None:d=d[:,idx]
 g.pairs=g.pairs[d.sum(1)>=2]
def run():
 r.init();g=r.g
 ix=[2,3,4,5,6,12,13,14]
 restrict(g,ix)
 rng=np.random.default_rng(221)
 bounds=np.array([[-51,82],[-82,36],[-51,70],[-51,14],[-51,51]])
 v=np.array(list(itertools.product(*[np.linspace(*q,4)for q in bounds]))) 
 w=rng.uniform(*bounds.T,(2500,5))
 rows=np.zeros((len(v)+len(w),15));rows[:,ix[:5]]=np.vstack((v,w));rows[:,ix[5:]]=-rows[:,ix[:3]]
 print(len(g.pairs),flush=True)
 hits={};st=time.time()
 for j,q in enumerate(np.deg2rad(rows)):
  for a,b in g.contacts(q):hits.setdefault(a+' <> '+b,[]).append(j)
  if j%500==100:print(j,list(hits)[:10],round(time.time()-st,2),flush=True)
 write(D/'combined.json',dict(hits=hits,rows=rows))
if __name__=='__main__':run()
