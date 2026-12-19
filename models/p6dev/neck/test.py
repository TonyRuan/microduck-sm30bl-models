from base import *
def shape(x):return md.Manifold(md.Mesh64(np.array(x.vertices,dtype='f8'),np.array(x.faces,dtype='u8')))
def asmesh(x):
 t=x.to_mesh64()
 return tm.Trimesh(vertices=t.vert_properties[:,:3],faces=t.tri_verts)
def cutter(deg,pad):
 q=np.zeros(15);q[5]=np.deg2rad(deg);R,t=g.fk(q)
 plug=min(body('neck_pitch/rear_plugs').split(),key=lambda a:a.centroid[0])
 trans=np.eye(4);trans[:3,:3]=R[0,6];trans[:3,3]=t[0,6]+R[0,6]@plug.centroid
 return tm.creation.box(plug.extents+2*pad,trans)
if __name__=='__main__':
 a=tm.load(A);s=shape(a)
 print('origin',s.status(),s.genus())
 for ang,pad in [(17,1),(18,.7),(18,.8),(18,.9),(18,1),(19,.7),(19,.8),(19,1)]:
  cut=shape(cutter(ang,pad));c=s-cut;b=asmesh(c);rem=asmesh(s^cut)
  print(ang,pad,c.status(),c.genus(),b.body_count,np.round(rem.bounds,3),round(rem.volume,2),b.is_volume)
  if ang==18 and pad==1.:
   for x in rem.split():print('  part',np.round(x.bounds,3),x.volume)
 for i,j,v,f in g.raw:
  if j not in (0,6):continue
  if not all((v.min(0)<[39,-17,241])&(v.max(0)>[30,-38,220])):continue
  print(i, np.round(v.min(0),1),np.round(v.max(0),1))
