from base import *
from scipy.spatial import ConvexHull
import fcl,time
from collections import Counter
C=tm.load_mesh(D/'rear_tray.stl')
P=tm.load_mesh(D/'battery.stl');E=tm.load_mesh(D/'controller.stl')
def guarddepth():
 K=ConvexHull(C.vertices).equations
 return {n:float(np.min(-d.vertices@K[:,:3].T-K[:,3]))for n,d in [('cell',P),('controller',E)]}
def makeobj(t):return make(np.array(t.vertices,float),np.array(t.faces,np.int32))
def hit(a,b):return fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult())
def sep(a,b):return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
def install(g):
 d=makeobj(C);lo,hi=C.bounds
 fixed=[];shell={};other=[]
 for n,j,v,f in g.raw:
  if n in ('rear_tray','cargo_and_nuts'):continue
  a=make(v,f);d.setTransform(fcl.Transform())
  if (v.min(0)<hi+1).all()and(v.max(0)>lo-1).all() and hit(a,d):print('static hit',n)
  if n in ('body_L','body_R'):shell[n]=a
  elif n!='tray_bolts'and j not in range(6,11) and not n.endswith(('left_hip_yaw/fixed_negative_port_heads','left_hip_yaw/fixed_negative_port_shanks','right_hip_yaw/fixed_positive_port_heads','right_hip_yaw/fixed_positive_port_shanks'))and (v.min(0)<hi+1).all()and(v.max(0)[1:]>lo[1:]-1).all():fixed.append((n,a))
  elif n=='tray_bolts' or j in range(6,11):other.append((n,a))
 print('candidates',len(fixed),flush=True)
 log={}
 for name,z in shell.items():
  sign=1 if name=='body_L' else -1
  # shell displaced x:+1 y:100s z:+10
  hits=[]
  for i in np.arange(.05,131.01,.05):
   z.setTransform(fcl.Transform(np.array([.01,sign,.1])*i))
   if hit(z,d):hits.append(i)
  z.setTransform(fcl.Transform());print('shell',name,len(hits),hits[:2],hits[-2:])
  log[name]=dict(hits=hits)
 c=Counter()
 for x in np.arange(0,80.01,.05):
  d.setTransform(fcl.Transform(np.array([-x,0.,0.])))
  for n,a in fixed:
   if hit(d,a):c[n]+=1
 print('tray hits',c)
 log['tray']=dict(c);d.setTransform(fcl.Transform())
 for key,t in [('pack',P),('controller',E)]:
  target=makeobj(t);clash=Counter();dist=100
  for i in np.arange(0.,98.01,.1):
   target.setTransform(fcl.Transform(np.array([-i,0.,0.])))
   for n,a in [*list(shell.items()),('tray',d),*fixed,*other]:
    if hit(target,a):clash[n]+=1
   if i%1<.01:dist=min(dist,sep(target,d))
  print(key,clash,dist)
  log[key]=dict(hits=dict(clash),path_min_to_rack_mm=dist)
 return log
def dynamic(g,q,prog=True):
 R,t=g.fk(q)
 report=Counter();entries={}
 for n,j,v,f in g.raw:
  if not j:continue
  i=g.names.index(n);o=g.objects[i]
  mid=R[:,j]@g.mid[i]+t[:,j]
  h=np.abs(R[:,j])@g.half[i]
  for tag,shape in [('rack',C),('power',P),('control',E)]:
   ix=np.where((mid+h>shape.bounds[0]).all(axis=1)&(mid-h<shape.bounds[1]).all(axis=1))[0]
   if not len(ix):continue
   target=makeobj(shape)
   for k in ix:
    o.setTransform(fcl.Transform(R[k,j],t[k,j]))
    if hit(o,target):
     s=tag+'/'+n;report[s]+=1;entries.setdefault(s,[]).append(int(k))
 if prog:print(f'{len(q)} frames: {dict(report)}',flush=True)
 return dict(count=len(q),hits=dict(report),entries=entries)
if __name__=='__main__':
 print('guard',guarddepth())
 g=Guard()
 run=sys.argv[1] if len(sys.argv)>1 else 'fit'
 if run=='fit':
  dump(D/'fit.json',dict(hull_mm=guarddepth(),installation=install(g)))
 if run=='dynamic':
  cases={}
  for k in ['walk/trajectories/nominal','hop/results/raw/hold','recovery/back','recovery/prone','route/full','recovery/full_ff']:
   print(k,flush=True);q=np.load(S/(k+'.npz'))['qpos']
   cases[k]=dynamic(g,q)
  dump(D/'dynamic.json',cases)
