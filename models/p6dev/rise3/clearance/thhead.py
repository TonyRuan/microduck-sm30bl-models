from pathlib import Path
import numpy as np,sys,json
K=Path(__file__).resolve().parents[2]/'rise2/P6R'
sys.path.insert(0,str(K/'P6/geom'))
from cadcheck import Guard,fcl
g=Guard(K/'P6/simulation/seat.xml')
pairs={}
for f in (K/'out/paired_new').glob('*_cad.json'):
 for pair,ids in json.loads(f.read_text())['other_hits'].items():
  a,b=[g.names.index(y)for y in pair.split(' <> ')]
  if pair not in pairs:
   q=np.rad2deg(np.load(f.with_name(f.stem[:-4]+'.npz'))['qpos'][ids[len(ids)//2],7:])
   pairs[pair]=(a,b,q)
pairs={}
for i,j in [(7,1),(8,-1)]:
 for p,zz in json.loads((K/'P6/geom/seat_intervals.json').read_text())['intervals'][i]['uncertain']:
  if zz[0][0]*j<0:continue
  q=np.zeros(15);q[i]=j*9.49
  pairs[' <> '.join(p)]=(g.names.index(p[0]),g.names.index(p[1]),q)
for k,(a,b,q) in pairs.items():
 def chain(a):
  i=g.node[a];c=set()
  while i:c.add(i-1);i=g.parents[i-1]
  return c
 js=sorted(chain(a)^chain(b))
 print(k,g.node[a],g.node[b],js,q[js].round(2),end=' ',flush=True)
 def coll(q):
  R,t=g.fk(q*np.pi/180)
  for j in [a,b]:
   g.objects[j].setTransform(fcl.Transform(R[0,g.node[j]],t[0,g.node[j]]))
  return fcl.collide(g.objects[a],g.objects[b],g.request,fcl.CollisionResult())
 def find(q,j,x):
  if not coll(q):return None
  y=q[j]
  q=q.copy()
  for _ in range(19):
   q[j]=(x+y)/2
   if coll(q):y=q[j]
   else:x=q[j]
  return round(y,3)
 print([find(q,j,0) for j in js])
 if js==[0,1]:
  vals=[]
  for i in range(-3,12):
   w=q.copy();w[:2]=[i,20.]
   vals.append((i,find(w,1,0)))
  print(vals)
