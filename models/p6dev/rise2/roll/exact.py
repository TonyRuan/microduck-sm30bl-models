from geom import *
g=Guard(P/'simulation/seat.xml');result=[]
for dataset in ['v','base']:
 for i in range(16):
  p=B/(dataset+'_q'+str(i)+'.npy')
  q=np.load(p);stride=1 if dataset=='v' else 4;a=g.audit(q[::stride],ground=False)
  print(dataset,i,a['clashes'],{k:[min(v)*stride,max(v)*stride]for k,v in a['hits'].items()},flush=True)
  result.append(dict(index=i,stride=stride,report=a,stage=dataset))
  save(B/'exact.json',result)
