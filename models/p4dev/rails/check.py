from bolts import *
import fcl,sys
from collections import Counter
sys.path.insert(0,str(R/'MicroDuck_P3_Sim_R1/geom'))
from cadcheck import Guard,make
def obj(m):return make(np.array(m.vertices,float),np.array(m.faces,np.int32))
def hit(a,b):return fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult())
def sep(a,b):return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
def setup(dst):
 meshes={}
 for f in (dst/'cad').glob('*.stl'):meshes[f.stem[7:]]=tm.load(f)
 for s in 'LR':
  for key,b,d in gen():
   if d<=0:continue
   meshes[s+'_'+key]=asmesh(b if s=='L'else b.mirror([0.,1,0]))
 return meshes
def static(g,ms):
 result={};others={}
 for n,j,v,f in g.raw:
  if n in ('rear_tray','cargo_and_nuts'):continue
  m=tm.Trimesh(v,f)
  if n=='tray_bolts':m=tm.util.concatenate([sub for sub in m.split()if sub.center_mass[2]<200])
  if n.startswith(('left_hip_yaw/fixed_positive_port_','right_hip_yaw/fixed_negative_port_')):m=tm.util.concatenate([sub for sub in m.split()if abs(sub.center_mass[1])<40])
  if len(m.vertices):others[n]=m
 for n in ('rear_tray','controller','battery'):others[n]=tm.load(D.parent/'battery'/f'{n}.stl')
 for n,m in ms.items():
  a=obj(m)
  for key,o in others.items():
   if not (m.bounds[0]<o.bounds[1]+.45).all()or not (m.bounds[1]>o.bounds[0]-.45).all():continue
   b=obj(o)
   if hit(a,b):
    overlap=(shape(m)^shape(o)).volume()
    if overlap>.0002:
     result[n+' '+key]=overlap
     print('hits',n,key,round(overlap,5))
  others[n]=m
 return result
def dynamic(g,q,ms):
 rr,t=g.fk(q)
 report=Counter();entries={};d={};balls={s:tm.util.concatenate([m for n,m in ms.items() if n.startswith(s)]) for s in 'LR'}
 obs={s:obj(v)for s,v in balls.items()};closer={}
 for n,j,v,f in g.raw:
  if not j:continue
  i=g.names.index(n);o=g.objects[i]
  mid=rr[:,j]@g.mid[i]+t[:,j]
  h=np.abs(rr[:,j])@g.half[i]
  for tag,shape in balls.items():
   ix=np.where((mid+h>shape.bounds[0]).all(axis=1)&(mid-h<shape.bounds[1]).all(axis=1))[0]
   if not len(ix):continue
   target=obs[tag]
   for k in ix:
    o.setTransform(fcl.Transform(rr[k,j],t[k,j]))
    if hit(o,target):
     s=tag+'/'+n;report[s]+=1;entries.setdefault(s,[]).append(int(k))
 print(f'{len(q)} frames: {dict(report)}',flush=True)
 return dict(count=len(q),hits=dict(report),entries=entries)
if __name__=='__main__':
 g=Guard();dst=D/sys.argv[1];ms=setup(dst);a=static(g,ms);save(dst/'fit.json',a)
 if len(sys.argv)>2:
  cases={}
  for k in ['walk/trajectories/nominal','hop/results/raw/hold','recovery/back','recovery/prone','route/full','recovery/full_ff']:
   print(k,flush=True);q=np.load(R/'MicroDuck_P3_Sim_R1'/(k+'.npz'))['qpos']
   cases[k]=dynamic(g,q,ms)
  save(dst/'dynamic.json',cases)
