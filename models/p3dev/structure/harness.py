"""Probe the rigid connector paths and a short lead envelope on the moving shin."""
from clear import *
def sweep(s):
 sign=1 if s=='left'else -1
 q=load(D/'m27_x0'/f'{s}_shin.json')
 off=np.array(q['shift'])
 parts=geo.loadparts(s)
 for k,(m,j)in parts.items():
  if k.startswith('ankle/'):m.apply_translation(off)
 parts['shin']=tm.load(D/'m27_x0'/f'{s}_shin.stl'),'knee'
 parts['foot']=tm.load(B/'m0/cad'/f'{s}_foot.stl').apply_translation(off),'ankle'
 ankle=geo.center('ankle',s)+off;knee=geo.center('knee',s)
 paths=[]
 for body in sorted(parts['ankle/rear_plugs'][0].split(),key=lambda t:t.centroid[0]):
  p=body.centroid+[0,-sign*8,0]
  V=body.vertices.copy()
  V=np.concatenate([V,V-[0,sign*12,0]])
  mount=geo.obj(tm.convex.convex_hull(V))
  theta=np.arange(0,91,5)*np.pi/180
  P=np.array([p+np.array([0,-sign*10*np.sin(t),10*(1-np.cos(t))]) for t in theta])
  P=np.vstack([P,P[-1]+[0,0,20]])
  # Radius encloses the circular cross section and has extra room for chord error.
  b=np.asarray(md.Manifold.sphere(2.10,32).to_mesh64().vert_properties)
  route=geo.obj(tm.util.concatenate([tm.convex.convex_hull(np.vstack((b+i,b+j)))for i,j in zip(P[:-1],P[1:])]))
  save=[]
  for n,(m,j)in parts.items():
   if j not in ['knee','hip_pitch','ankle']or n=='ankle/rear_plugs':continue
   a=geo.obj(m);t,r=(ankle,np.arange(-10,16.01,.5))if j=='ankle'else ((knee,np.arange(-53,-6.99,.5))if j=='hip_pitch'else(knee,[0]))
   modes=[('lead',route)]+([('pull',mount)] if n!='ankle/REF_SM30BL_case'else[])
   for kind,obj in modes:
    gap,ang=min((geo.measure(obj,a,phi=v,x0=t)[0],v)for v in r)
    save.append(dict(name=n,probe=kind,gap_mm=gap,angle_deg=ang))
  paths.append(dict(plug_exit_mm=p,lead_path_mm=P,distances=save))
  print(s,p,[(j['name'],j['probe'],round(j['gap_mm'],2))for j in sorted(save,key=lambda a:a['gap_mm'])[:6]],[(j['probe'],round(j['gap_mm'],2))for j in save if j['name']=='shin'])
 return paths
if __name__=='__main__':
 data={s:sweep(s)for s in ['left','right']}
 dump(D/'accepted'/'ankle_plugs.json',data)
