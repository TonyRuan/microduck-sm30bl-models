from fresh import *
from geom import Guard
g=Guard(P/'simulation/seat.xml');rows=[];stride=12
for i,j in enumerate(sample(60273598,32)):
 m,d,p=prepare(j);row={}
 for tag,x in [('base',old),('profile',choose(d))]:
  r,q=sim((m,d,p),x)
  z=g.audit(q[::stride,:22],ground=False)
  row[tag]=dict(clashes=z['clashes'],hits=list(z['hits']),ready=r['ready'],clean=r['clean'])
 rows.append(row);save(B/'freshcad.json',dict(stride=stride,rows=rows))
 print(i,*(x['clashes']for x in row.values()),flush=True)
