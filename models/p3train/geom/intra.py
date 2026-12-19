import reference as r
from reference import *
def getpairs(g,j=0):
 meta=read(R/'fit_42/training/cad_guard/geometry.json')
 c=meta['components'];jname=names[j]
 ids=[i for i,v in enumerate(c)if v['module']==jname]
 return np.array([(i,k) for i,k in itertools.combinations(ids,2)if g.node[i]!=g.node[k]])
def run():
 r.init();g=r.g
 for j in range(0,15):
  st=time.time();g.pairs=getpairs(g,j)
  if len(g.pairs)==0:print([v['module']for v in read(R/'fit_42/training/cad_guard/geometry.json')['components']][:10]);break
  qs=np.arange(*[lim[j,0],lim[j,1]+.01],1.)
  rows=np.outer(qs,np.eye(15)[j])
  d=r.scan(np.deg2rad(rows),g)
  print(j,names[j],len(g.pairs),{k:ranges(qs,np.isin(np.arange(len(qs)),v))for k,v in d['hits'].items()},round(time.time()-st,2),flush=True)
if __name__=='__main__':run()
