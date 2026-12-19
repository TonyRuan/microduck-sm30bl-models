from geom import *
from mixed import mix
def run():
 config=mix();config.update({k:D/f'cad/{k}.stl'for k in keys});g=setup(config)
 data={}
 for s,j,sign in [('left',3,1),('right',13,-1)]:
  i=g.names.index(s+'_thigh');h=g.names.index(s+'_shin');other=np.flatnonzero(g.node==j);movers=np.flatnonzero(g.node==j+1)
  q=np.zeros((1361,15));q[:,j]=sign*np.deg2rad(np.linspace(-86.,50.,len(q)))
  rr,tt=g.fk(q);req=fcl.DistanceRequest()
  pairs=[(k,h)for k in other]+[(i,k)for k in movers if k!=h]
  print(s,len(pairs),flush=True)
  minimum={};length=0
  for a,r,t in zip(q,rr,tt):
   for k in movers:g.objects[k].setTransform(fcl.Transform(r[j+1],t[j+1]))
   for k,l in pairs:
    z=fcl.distance(g.objects[k],g.objects[l],req,fcl.DistanceResult());length+=1
    key=str(g.names[k])+' / '+str(g.names[l])
    if key not in minimum or minimum[key][0]>z:minimum[key]=(z,float(np.rad2deg(a[j])))
  data[s]=dict(samples=len(q),counts=length,minima=minimum)
  print(s,sorted(minimum.items(),key=lambda row:row[1])[:6],flush=True)
  save(D/'assembly.json',data)
if __name__=='__main__':run()
