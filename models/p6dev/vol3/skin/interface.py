from model import *
a=tm.load(G/'lower_bill.stl'); b=tm.load(D/'cad/lower_bill.stl')
report={}
for name,lo,hi in [('flange',[0,-99,300],[91,99,400]),('rim',[135,-99,300],[160,99,400]),('top',[0,-99,338],[160,99,400]),('left',[0,59,300],[160,99,400]),('right',[0,-99,300],[160,-59,400])]:
 c=box(lo,hi)
 row=dict(lo=lo,hi=hi,delta_mm3=abs((solid(a)^c).volume()-(solid(b)^c).volume()),reference_mm3=(solid(a)^c).volume())
 for direct,u,v in [('old2new',a,b),('new2old',b,a)]:
  z=u.vertices;z=z[((z>=lo)&(z<=hi)).all(1)]
  d=cKDTree(v.vertices).query(z)[0]
  mask=d>.0001
  if mask.any():d[mask]=tm.proximity.closest_point(v,np.array(z[mask]))[1]
  row[direct]=dict(n=len(z),max_mm=d.max(),p=z[d.argmax()])
 report[name]=row
 print(name,row,flush=True)
save(D/'interface.json',report)
