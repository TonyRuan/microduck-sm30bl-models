from geometry import *
import manifold3d as md
def solid(m):
 return md.Manifold(md.Mesh64(np.array(m.vertices),np.asarray(m.faces,dtype=np.uint64)))
def run(profile,s='left'):
 d=loadparts(s);side=1 if s=='left'else -1
 fn=D/profile/'cad'/(s+'_foot.stl');foot=tm.load(fn);F=obj(foot);u=solid(foot)
 fc=center('ankle',s); nonmoving=[];moving=[]
 for k,(v,q) in d.items():
  if k=='foot':continue
  if q=='ankle':moving.append((k,v))
  elif q=='knee':nonmoving.append((k,v))
 cont=[]
 for k,m in moving:
  h=0.;count=0
  for w in m.split(only_watertight=False):
   so=solid(w);count+=1
   if so.status()!=md.Error.NoError:
    if fcl.collide(F,obj(w),fcl.CollisionRequest(),fcl.CollisionResult()):raise ValueError((k,'mesh collision'))
   else:h+=max(0.,(u^so).volume())
  dist=measure(F,obj(m))[0]
  cont.append(dict(name=k,overlap_mm3=h,gap_mm=dist,submeshes=count))
  if h>1.e-4:print(k,'overlap',h)
 limit=load(P/'simulation/bounds.json')[s+'_ankle']
 state=[]
 for k,m in nonmoving:
  n=obj(m);gaps=[]
  for a in np.arange(limit[0],limit[1]+.0001,.25):
   val,p=measure(F,n,phi=-side*a,x0=fc)
   gaps.append((val,a))
  val,a=min(gaps);state.append(dict(name=k,min_gap=val,at_deg=a))
 print(profile,s,sorted(state,key=lambda z:z['min_gap'])[:2],sorted(cont,key=lambda z:z['gap_mm'])[:4],flush=True)
 z=load(D/profile/'check'/(s+'_foot.json'))
 # Insertion along the negative world Z displacement in the nominal assembly pose.
 clear=[];a,b=np.meshgrid([-5.,5.],[-6.,6.]);loc=np.column_stack([a.ravel(),b.ravel()-29.1*side,np.full(4,-27.5)])+fc
 tools=tm.util.concatenate([tm.creation.cylinder(radius=3.05,height=70,sections=64).apply_translation(c+[0,0,-35.001])for c in loc])
 assert not fcl.collide(obj(tools),F,fcl.CollisionRequest(),fcl.CollisionResult())
 for k,m in nonmoving+moving:
  if k.endswith('moving_port_heads')or k.endswith('moving_port_shanks'):continue
  n=obj(m)
  fail=[]
  for x in np.arange(.05,6,.05):
   F.setTransform(fcl.Transform(np.eye(3),np.array([0.,0.,-x])))
   if fcl.collide(F,n,fcl.CollisionRequest(),fcl.CollisionResult()):fail.append(x)
  if fail:clear.append([k,fail])
 print('insert exception',clear[:2])
 document=dict(fixed_side_samples=state,moving_mates=cont,range_deg=limit,step_deg=.25,descent_intersections=clear,tool_radius_mm=3.05,foot_bottom_seat_depth_mm=3.5,base_planar=float(z['height']-29.15),intended_contacts=['ankle/F02_moving_fork','ankle/moving_port_heads'])
 save(f'{profile}/check/{s}_interface.json',document)
if __name__=='__main__':
 for a in sys.argv[1:]:
  for s in ['left','right']:run(a,s)
