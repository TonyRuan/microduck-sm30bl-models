"""Contact support sampling on all 16 links. Orthogonal checks for deliberate hip and neck stops."""
from validate import *
sys.path.insert(0,str(H.parent/'geom'))
from cadcheck import Guard, fcl
def surf(q):
 v=arr(q,'vertex').reshape(-1,3)*1.e3
 return v*arr(q,'scale')
def touch(g,j,k,sg,m):
 i=g.names.index(g.joints[j]+'/F02_moving_fork'); b=g.names.index(k)
 h=g.anchors[j];a=g.axes[j];x=g.objects[i];y=g.objects[b]
 def hit(t):
  r=Rotation.from_rotvec(np.radians(sg*t)*a).as_matrix();y.setTransform(fcl.Transform(r,h-r@h))
  return fcl.collide(x,y,fcl.CollisionRequest(num_max_contacts=1),fcl.CollisionResult())
 lo=m-2;hi=m+2
 assert hit(hi) and not hit(lo)
 for _ in range(30):
  p=(lo+hi)*.5
  if hit(p):hi=p
  else:lo=p
 q=read(H.parent/'probe'/(k+'.json'))if(H.parent/'probe'/(k+'.json')).exists()else{}
 assert abs(hi-(m+.025))<.003
 return dict(angle_deg=hi,solver_deg=m+.025,previous_metadata_deg=q.get('contact_deg'),current_file_in_probe_metadata=sha(H.parent/'probe/cad'/(k+'.stl'))==q.get('cad_sha256'))
def test():
 g=Guard(H/'seat.xml',exact=True)
 xml=ET.parse(H/'seat.xml');orig=ET.parse(G/'seat.xml')
 n=4096;i=np.arange(n);z=(2*i+1.)/n-1;az=np.pi*(3-5**.5)*i
 d=np.sqrt(1-z*z);U=np.column_stack((np.cos(az)*d,np.sin(az)*d,z))
 U=np.vstack((U,np.eye(3),-np.eye(3)))
 def support(v):
  return np.concatenate([(v@q.T).max(0)for q in np.array_split(U,16)])
 rows={};stops={}
 for j,k in enumerate(['torso']+[k+'_link'for k in g.joints]):
  path=f'.//asset/mesh[@name="floor_{k}"]'
  b=g.origin if not j else g.anchors[j-1]
  old=surf(orig.find(path));new=surf(xml.find(path))
  v=np.vstack([p for a,node,p,f in g.raw if node==j and a not in ['left_foot','right_foot']])-b
  v=v[ConvexHull(v).vertices]
  F=support(new);diff=F-support(v);prev=F-support(old)
  assert abs(diff).max()<2.e-6,k
  rows[k]=dict(n=len(new),peak_error_mm=abs(diff).max(),change_from_p6g_mm=[prev.min(),prev.max()],bounds_mm=[new.min(0),new.max(0)])
 for j,k,sg,m in [(2,'left_thigh',-1,54),(12,'right_thigh',1,54),(5,'neck_front',-1,55)]:
  stops[k]=touch(g,j,k,sg,m)
 cert=read(H.parent/'geom/seat_intervals.json')
 assert g.surface_sig==cert['surface_sig']
 for j in [3,13]:
  c=cert['intervals'][j]
  assert c['uncertain']==[] and np.allclose(c['covered_rad'],g.lim[j])
 checks=dict(surface_certificate_match=True,xml_sha256=sha(H/'seat.xml'),n_dr=len(U),support=rows,stop=stops,interval_sha256=sha(H.parent/'geom/seat_intervals.json'))
 save(here/'proxy.json',checks)
 print(max(r['peak_error_mm']for r in rows.values()),stops)
 print(sorted((v['change_from_p6g_mm'],k)for k,v in rows.items())[:4])
if __name__=='__main__':test()
