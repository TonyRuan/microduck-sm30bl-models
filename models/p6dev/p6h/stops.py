from align import *
O=G/'P6/simulation'
P=F
sys.path.insert(0,str(S.parent/'geom'))
from cadcheck import Guard,fcl,make,stl
from scipy.spatial.transform import Rotation
import trimesh as tm
def check():
 g=Guard(S/'seat.xml')
 for child,j,sg,threshold in [('left_thigh',2,-1,54.0249),('right_thigh',12,1,54.0249),('neck_front',5,-1,55.0249)]:
  fork=g.objects[g.names.index(g.joints[j]+'/F02_moving_fork')];c=g.anchors[j]
  cfg=read(O.parent/'probe'/(child+'.json'));fp=Path('probe/cad')/(child+'.stl')
  def contact(file):
   obj=make(*stl(file))
   def hit(angle):
    M=Rotation.from_rotvec(sg*np.deg2rad(angle)*g.axes[j]).as_matrix()
    obj.setTransform(fcl.Transform(M,c-M@c))
    return fcl.collide(fork,obj,fcl.CollisionRequest(),fcl.CollisionResult())
   lo=threshold-1.;hi=threshold+2.3
   assert hit(hi)and not hit(lo)
   for _ in range(26):
    mid=(lo+hi)/2
    if hit(mid):hi=mid
    else:lo=mid
   return hi
  x=S.parent/fp;old=O.parent/fp;stock=S/'assets'/x.name;pr=P/'print'/x.name
  b=contact(old);a=contact(x);z=contact(stock)
  print(child,b,a,z,flush=True)
  assert abs(a-b)<.001 and abs(a-threshold)<.002 and cfg['stock_sha256']==sha(stock)
  dest=S.parent/'probe'/(child+'.json')
  prior=tm.load(old);post=tm.load(x)
  # all vertices defining the contact wedge must survive
  from scipy.spatial import cKDTree
  T=np.array(cfg["print_transform_mm"]);V=tm.transform_points(prior.vertices,T)
  l,h=np.array(cfg['stop_bounds_print_mm']);ix=np.where(np.all((V>l-.01)&(V<h+.01),axis=1))[0]
  err=cKDTree(post.vertices).query(prior.vertices[ix])[0];print('pad',len(ix),max(err))
  assert len(ix)>2 and max(err)<.0002
  T=np.linalg.inv(read(H/'data/parts.json')[child]["print_to_mesh"])
  cfg['print_transform_mm']=T.tolist()
  tx=tm.transform_points(post.vertices,T)
  cfg.update(cad_sha256=sha(x),print_sha256=sha(pr),print_extents_mm=tm.load(pr).extents,com_cad_mm=post.center_mass,unit_inertia_m2=post.moment_inertia/post.volume*1e-6,cad_to_print_error_mm=max(cKDTree(tm.load(pr).vertices).query(tx)[0]),p6f_original_sha256=sha(old),contact_deg=a,previous_contact_deg=b,stock_contact_deg=z,pad_preserved_vertices=len(ix),max_pad_error_mm=max(err),baseline='P6F unmodified pre-stop mesh for conservative secondary contact check',relative_total_volume_mm3=post.volume-tm.load(stock).volume)
  cfg['uniform_volume_com']=cfg['com_cad_mm']
  cfg['uniform_volume_inertia_m2']=cfg['unit_inertia_m2']
  selected=next(x for x in read(S/'seat.mass.json') if x['key']==child)
  for nm in ('com_cad_mm','unit_inertia_m2','mass_g'):cfg[nm]=selected[nm]
  cfg['p6g_stop_sha256']=cfg.pop('p6f_original_sha256')
  save(dest,cfg)
if __name__=='__main__':check()
