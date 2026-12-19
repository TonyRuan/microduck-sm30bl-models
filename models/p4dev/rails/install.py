from check import *
def install(g,dst):
 ms=setup(dst);others={}
 for n,j,v,f in g.raw:
  if n in ('rear_tray','cargo_and_nuts'):continue
  m=tm.Trimesh(v,f)
  if n=='tray_bolts':m=tm.util.concatenate([sub for sub in m.split()if sub.center_mass[2]<200])
  if n.startswith(('left_hip_yaw/fixed_positive_port_','right_hip_yaw/fixed_negative_port_')):m=tm.util.concatenate([sub for sub in m.split()if abs(sub.center_mass[1])<40])
  if len(m.vertices):others[n]=m
 for n in ('rear_tray','controller','battery'):others[n]=tm.load(D.parent/'battery'/f'{n}.stl')
 obj0={n:obj(v)for n,v in others.items()}
 rows={}
 for s in 'LR':
  y=ydir*(1 if s=='L'else -1)
  def path(name,dir,travel,mesh=None):
   n=s+'_'+name
   m=ms[n] if mesh is None else mesh;a=obj(m)
   lo=m.bounds[0]+np.minimum(dir*travel,0);hi=m.bounds[1]+np.maximum(dir*travel,0)
   x=[(k,o)for k,o in obj0.items()if (others[k].bounds[0]<hi).all()and(others[k].bounds[1]>lo).all()]
   clashes=Counter()
   for h in np.arange(.01,travel+.01,.1):
    a.setTransform(fcl.Transform(dir*h+(.08*xdir if name=='yoke' else -.05*y if 'nut_'in name else 0)))
    for k,o in x:
     if hit(a,o) and k!=n.replace('_20_','_nut_'):clashes[k]+=1
   if mesh is None:others[n]=m;obj0[n]=obj(m)
   rows[n]=dict(travel_mm=travel,hits=dict(clashes))
   if clashes:print(n,dict(clashes),flush=True)
  for j in range(2):path('hip_spacer_'+str(j),xdir,90.)
  path('rear_spacer',y,100.);path('yoke',y,110.)
  for j in range(2):path('hip_25_'+str(j),xdir,90.)
  path('rear_25',y,160.)
  path('rear_driver',y,5.,asmesh(axis_pin(3.0,[xb,(yb+12.7)*y[1],zb],y,0,160.)))
  for k in ('front','back'):
   path(k,y,90.)
   for i in range(3):
    path(f'{k}_nut_{i}',-zdir if i<2 else zdir,46.)
    path(f'{k}_20_{i}',y,74.)
 save(dst/'install.json',rows)
if __name__=='__main__':install(Guard(),D/sys.argv[1])
