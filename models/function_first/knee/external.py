"""Full-robot sampled screen with a conservative convex envelope of the added external parts."""
from check import *
import xml.etree.ElementTree as ET
from scipy.stats import qmc
xml=ET.parse(D.parents[1]/'fit_42/training/model/robot.xml')
names=list(jj)
ranges=np.array([np.fromstring(xml.find('.//joint[@name="'+n+'"]').get('range'),sep=' ') for n in names])
points=np.vstack([np.zeros(len(names)),qmc.scale(qmc.Sobol(len(names),seed=91).random_base2(11),*ranges.T)])
source=[read(i) for i in range(len(cc))]
boxes=np.stack([m.bounding_box.vertices for m in source])
objs=[F(m) for m in source]
centers=np.array([j['center'] for j in jj.values()])
axes=np.array([j['axis'] for j in jj.values()])
index={None:0,**{n:i+1 for i,n in enumerate(names)}}
nodes=[index[c['motion']] for c in cc]
parents=[index[j['parent']] for j in jj.values()]
shape=tri(ext((tube(O,21.5)+tube(A,5)).hull(),123.9,147.7))
checks=[]
for side,sign in [('left',1),('right',-1)]:
  hull=shape.copy().apply_scale([1,sign,1]);obj=F(hull);idx=index[side+'_hip_pitch']
  mask=np.array([not c['name'].startswith(side+'_') and c['name']!='skin/'+side+'_foot' for c in cc])
  closest=50.;targets=[];hits=[];pair='';count=0
  for row,angles in enumerate(points):
    R0=R.from_rotvec(axes*angles[:,None]).as_matrix()
    delta=centers-np.einsum('ijk,ik->ij',R0,centers)
    ro=np.empty((16,3,3));ro[0]=np.eye(3);t=np.zeros((16,3))
    for m,p in enumerate(parents):
        ro[m+1]=ro[p]@R0[m];t[m+1]=ro[p]@delta[m]+t[p]
    h=hull.vertices@ro[idx].T+t[idx]
    v=np.einsum('nij,nkj->nki',ro[nodes],boxes)+t[nodes,None,:]
    dist=np.linalg.norm(np.maximum(0,np.maximum(v.min(axis=1)-h.max(axis=0),h.min(axis=0)-v.max(axis=1))),axis=1)
    for j in np.where((dist<min(closest+.005,50))&mask)[0]:
        obj.setTransform(fcl.Transform(ro[idx],t[idx]))
        q=nodes[j];objs[j].setTransform(fcl.Transform(ro[q],t[q]))
        d=gap(obj,objs[j]);count+=1
        if d<closest:closest=d;pair=cc[j]['name']
        if d<=0:hits.append([row,cc[j]['name']])
  checks.append(dict(side=side,samples=len(points),narrow_checks=count,closest_or_cap_mm=closest,pair=pair,hits=hits))
  print(side,len(hits),hits[:5],closest,pair,flush=True)
(D/'external.json').write_text(json.dumps(checks,indent=2)+'\n')
