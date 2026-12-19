"""1-degree geometry screen for each spring, all other joints kept at zero."""
from prototype import *
import sys,fcl
p6=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else D.parent/'P6'
sys.path.insert(0,str(p6/'geom'))
from cadcheck import Guard,make
def shape(m):return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
g=Guard(p6/'simulation/balance.xml',exact=True)
heads='neck_pitch/fixed_positive_port_heads'
shanks='neck_pitch/fixed_positive_port_shanks'
bodies=[];meshes=[]
for name,node,v,f0 in g.raw:
 j=tm.Trimesh(v,f0)
 if name in (heads,shanks):
  vv=[]
  for h0 in j.split(only_watertight=False):
   if h0.center_mass[2]<225:
    if name==heads:h0.apply_translation([4,0,0])
    else:h0.vertices[h0.vertices[:,0]>74,0]+=4
   vv.append(h0)
  j=tm.util.concatenate(vv)
 bodies.append(make(j.vertices,j.faces));meshes.append(j)
trunk=shape(meshes[g.names.index('trunk')])
def check(k,label):
 h=samples[k][0]
 gs={};inter={};n=0;indent=[]
 for q,t in sequence(k,label):
  a=bumper(t[2],h,q);assert a.is_volume and a.body_count==1
  A=make(a.vertices,a.faces)
  joints=np.zeros(15);joints[5]=np.radians(q);R,T=g.fk(joints);R=R[0];T=T[0]
  centers=np.einsum('nij,nj->ni',R[g.node],g.mid)+T[g.node]
  ext=np.einsum('nij,nj->ni',np.abs(R[g.node]),g.half)
  ext[g.names.index(heads)]+=4;ext[g.names.index(shanks)]+=4
  lo,hi=a.bounds
  keep=np.all((centers+ext>lo-5)&(centers-ext<hi+5),axis=1)
  for i in np.flatnonzero(keep):
   name=g.names[i];node=g.node[i]
   if name in ('neck_front',heads):
    inter[name]=max(inter.get(name,0.),abs((shape(bumper(t[2],h))^shape(meshes[i])).volume()))
    continue
   if name=='trunk':
    common=shape(a)^trunk
    if common.volume()>1.e-6:
     bounds=asmesh(common).bounds
     assert bounds[0,0]>63.75 and bounds[1,2]<=193.20,(q,bounds)
     indent.append([q,64.-bounds[0,0]])
    continue
   B=bodies[i];B.setTransform(fcl.Transform(R[node],T[node]))
   d=float(fcl.distance(A,B,fcl.DistanceRequest(),fcl.DistanceResult()))
   if d<5:gs[name]=min(gs.get(name,(1e6,0)),(d,q))
   n+=1
 assert max(inter.values())<.001 and min(v[0] for v in gs.values())>.1,(inter,gs)
 return dict(label=label,trial=k,queries=n,min_gap_mm_deg=gs,seat_overlap_mm3=inter,max_trunk_contact_mm=max(r[1] for r in indent),contact_deg=[r[0] for r in indent])
if __name__=='__main__':
 out=[]
 for k in samples:
  for label in ('linear','TDS_fit'):
   out.append(check(k,label));print(out[-1],flush=True)
 (D/'checks/geometry.json').write_text(json.dumps(dict(surface_sha=g.surface_sig,items=out),indent=2)+'\n')
