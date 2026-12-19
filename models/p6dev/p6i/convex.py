from align import *
import manifold3d as md
from itertools import product
def parts(name,edges):
 m=tm.load(D/'knee/cad'/f'{name}.stl')
 s=md.Manifold(md.Mesh64(np.array(m.vertices,order='C'),np.array(m.faces,dtype=np.uint64,order='C')))
 side=1 if name.startswith('left')else -1
 for lo,hi in zip(edges,edges[1:]):
  sub=s^md.Manifold.cube([400,hi-lo,400]).translate([-200,lo,-200]).scale([1,side,1])
  if sub.volume()>.001:
   pts=sub.to_mesh64().vert_properties[:,:3].copy()
   yield pts[ConvexHull(pts).vertices]
def fix(doc,edges):
 loc=locate(doc)
 for s in ['left','right']:
  name=s+'_thigh';name2=s+'_shin'
  tag=doc.find(f'.//contact/pair[@geom1="col_{name}"][@geom2="col_{name2}"]');ct=doc.find('contact')
  assert tag is not None
  ct.remove(tag)
  def geoms(k):
   geom=doc.find(f'.//body[geom][@name="{"left" if s=="left" else "right"}_{"knee" if k==name2 else "hip_pitch"}_link"]')
   assert geom is not None
   z=loc[k][0];ret=[]
   for i,pts in enumerate(parts(k,edges)):
    a=f'gap_{k}_{i}'
    et.SubElement(doc.find('asset'),'mesh',name=a,vertex=vec(np.round((pts-z)*.001,10).ravel()))
    et.SubElement(geom,'geom',attrib=dict(name=a,type='mesh',mesh=a,**{'class':'proxy'},contype='0',conaffinity='0'))
    ret.append(a)
   return ret
  for k1,k2 in product(geoms(name),geoms(name2)):
   et.SubElement(ct,'pair',attrib=dict(tag.attrib,geom1=k1,geom2=k2))
if __name__=='__main__':
 for i,edges in enumerate([[0,180],[0,87.4,180],[0,86,87.4,89,180],[0,82,85,86,87,88,89,180]]):
  doc=et.parse(S/'seat.xml');fix(doc,edges);doc.write(S/f'test{i}.xml')
