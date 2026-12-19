from cadcheck import *
from reference import names,ranges,lim
g=Guard();t=time.time()
out={}
for j in range(15):
 cert=json.loads((D/f'cert_{j}.json').read_text());bands=cert['uncertain']
 if j in [3,13]:bands.append([[('left'if j==3 else 'right')+h for h in ['_shin','_thigh']],[np.deg2rad([41,50]if j==3 else [-50,-41])]])
 for pair,bands in bands:
  i,k=[g.names.index(n)for n in pair]
  if g.node[i]!=g.parents[j]:i,k=k,i
  a,b=g.node[i],g.node[k];assert a==g.parents[j]and b==j+1
  g.objects[i].setTransform(fcl.Transform(np.eye(3),np.zeros(3)))
  low,high=np.rad2deg(bands).min(),np.rad2deg(bands).max()
  q=np.arange(max(lim[j,0]-.5,round(low-.2,1)),min(lim[j,1]+.5,round(high+.2,1))+.001,.02)
  if not len(q):continue
  ds=[]
  for theta in q:
   R=Rotation.from_rotvec(np.deg2rad(theta)*g.axes[j]).as_matrix();x=g.anchors[j]-R@g.anchors[j]
   g.objects[k].setTransform(fcl.Transform(R,x))
   ds.append(fcl.collide(g.objects[i],g.objects[k],g.request,g.result))
  bad=ranges(q,np.array(ds)>0)
  out['/'.join(pair)]=bad
  print(j,pair,np.round(bad,2).tolist(),round(time.time()-t,2),flush=True)
dump(D/'adjacent_clashes_deg.json',out)
