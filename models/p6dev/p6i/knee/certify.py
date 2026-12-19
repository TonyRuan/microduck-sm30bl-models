from geom import *
from mixed import mix
from scipy.spatial import cKDTree
from scipy.spatial.distance import directed_hausdorff
from math import sin,radians
def geomcheck(k):
 b=tr.load(basefiles[k]);c=tr.load(D/f'cad/{k}.stl');p=tr.load(D/f'print/{k}.stl')
 trans=np.array(read(L/'summary.json')[k]['print_to_assembly'])
 assert (p.is_volume and c.is_volume and p.is_watertight and c.is_watertight and p.body_count==c.body_count==1 and p.euler_number==c.euler_number==b.euler_number)
 pc=p.copy().apply_transform(trans)
 err=max(cKDTree(o.vertices).query(r.vertices)[0].max()for o,r in ((pc,c),(c,pc)))
 assert err<.0001
 data=dict(cad_sha=sha(D/f'cad/{k}.stl'),print_sha=sha(D/f'print/{k}.stl'),genus=solid(c).genus(),err=err,removed_mm3=(solid(b)-solid(c)).volume(),added_mm3=(solid(c)-solid(b)).volume(),volume_mm3=c.volume,old_volume_mm3=b.volume,print_to_assembly=trans,print_Z_mm=p.bounds[:,2],print_size_mm=p.extents,print_first_area_mm2=solid(p).slice(.1).area(),previous_first_area_mm2=solid(tr.load(L/f'print/{k}.stl')).slice(.1).area())
 assert data['added_mm3']<.003
 return [b,c,pc],data
def distances(A,B,anchor,sign,world):
 aa,bb=[make(m.vertices,m.faces)for m in (A,B)]
 req=fcl.DistanceRequest()
 def apply(deg):
  rot=Rotation.from_euler('y',-deg,degrees=True).as_matrix();t=anchor-rot@anchor
  bb.setTransform(fcl.Transform(rot,t))
  return rot,t
 def measure(deg):
  apply(deg)
  return fcl.distance(bb,aa,req,fcl.DistanceResult())
 def volume(deg):
  r,t=apply(deg);return (solid(A)^solid(B).transform(np.column_stack([r,t]))).volume()
 out=dict(limit_overlap_mm3=volume(50.),ranges=[float(sign*x)for x in [-86,50]])
 if world=='before':
  lo,hi=0.,50.
  for _ in range(30):
   mid=(lo+hi)/2
   if measure(mid)>0:lo=mid
   else:hi=mid
  out.update(contact_deg=sign*lo)
  return out,None
 step=.02
 deg=np.linspace(-86.,50.,int(round(136./step))+1);gap=np.array([measure(t)for t in deg])
 rmax=np.linalg.norm((B.vertices-anchor)[:,[0,2]],axis=1).max()
 margin=2*rmax*sin(radians(step/4.))+1e-5
 assert gap.min()-margin>.90
 out.update(minimum_sampled_mm=gap.min(),at_deg=sign*deg[gap.argmin()],samples=len(deg),step_deg=step,radius_mm=rmax,sampling_bound_mm=margin,continuous_lower_bound_mm=gap.min()-margin)
 return out,np.column_stack([sign*deg,gap])
def certify():
 doc={};ax=np.array([-57.959832,62.3,110.647952]);config=mix();config.update({k:D/f'cad/{k}.stl' for k in keys})
 g=setup(config)
 for s,j,sign in [('left',3,1),('right',13,-1)]:
  m={};spec={}
  assert np.allclose(g.anchors[j],ax*[1,sign,1]) and np.allclose(g.axes[j],[0,-sign,0])
  assert np.allclose(np.sort(sign*np.rad2deg(g.lim[j])),[-86.,50.])
  for Lk in ['thigh','shin']:
   k=s+'_'+Lk
   m[Lk],spec[k]=geomcheck(k)
   rx=g.raw[g.names.index(k)][2];assert cKDTree(m[Lk][1].vertices).query(rx)[0].max()<.0001
  for t,label in enumerate(('before','after','print')):
   info,series=distances(m['thigh'][t],m['shin'][t],g.anchors[j],sign,label)
   print(s,label,info,flush=True);spec[label]=info
   if series is not None:np.savetxt(D/f'{s}_{label}.csv',series,delimiter=',',header='joint_deg,gap_mm',comments='',fmt=['%.2f','%.9f'])
  doc[s]=spec;save(D/'clearance.json',doc)
if __name__=='__main__':certify()
