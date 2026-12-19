from audit import *
import fcl
g=Guard()
c=makeobj(C)
for n in ['body_L','body_R','tray_bolts','trunk']:
 i=g.names.index(n);a=g.objects[i];r=fcl.CollisionResult();fcl.collide(a,c,fcl.CollisionRequest(num_max_contacts=10000,enable_contact=True),r)
 if r.contacts:
  pos=np.array([x.pos for x in r.contacts])
  print(n,len(pos),pos.min(0),pos.max(0))
cases=json.loads(Path('dynamic.json').read_text())
for k,data in cases.items():
 q=np.load(S/(k+'.npz'))['qpos'][:,-15:];R,t=g.fk(q)
 for pair,inds in data['entries'].items():
  n=pair.split('/',1)[1];i=g.names.index(n);j=g.node[i];obj=g.objects[i]
  pos=[];axidx=2 if 'left' in pair else 12
  for ii in inds:
   obj.setTransform(fcl.Transform(R[ii,j],t[ii,j]));r=fcl.CollisionResult()
   fcl.collide(c,obj,fcl.CollisionRequest(num_max_contacts=128,enable_contact=True),r)
   pos.extend([point.pos for point in r.contacts])
  pos=np.array(pos)
  print(k,pair,len(inds),round(np.rad2deg(abs(q[inds,axidx])).min(),1),round(np.rad2deg(abs(q[inds,axidx])).max(),1),pos.min(0).round(2),pos.max(0).round(2))
